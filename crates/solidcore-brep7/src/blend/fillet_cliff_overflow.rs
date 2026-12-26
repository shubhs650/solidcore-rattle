// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_cliff_overflow` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::blend::fillet_cliff_overflow::*;
pub(crate) use ::solidcore_brep5::blend::fillet_cliff_overflow::*;
pub(crate) use ::solidcore_brep6::blend::fillet_cliff_overflow::*;
use crate::methods::*;

use std::collections::BTreeSet;

use crate::blend::fillet_overflow::{PLANAR_NORMAL, PLANE_AXIS};
use crate::blend::ids::FilletErrorType;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::NoRoomReason;
use crate::error::blend::{BlendFailure, OverflowDrop, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::BrepFaceServices;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::{SurfaceKind, TsectCurveType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p3::{delete_face, with_kernel_callbacks, DeleteFaceOptions};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep::planar_section::face_planar_section_curves;
use crate::topology::brep_cache::CacheObject;
use crate::topology::topology_traverser::Marks;
use crate::topology::{edge, face, vertex, Brep, EdgeId, FaceId, VertexId};

// ---- CutFilletAtOpenEnd -------------------------------------------------------------------

/// The fork's `SmFilletExecutive::CutFilletAtOpenEnd`: cut the fillet off at an end its Nx1
/// corner left uncut, by the end face's surface continued.
///
/// The fillet faces of the end's solver (`faces`, one per fillet geometry, the face its
/// fillet surface is on; `None` for none) run on past the end, their rails past their side
/// edges. A planar end face (`end_surface`) continues as its plane; one that is not
/// planar is cut by `end_surface` as given where the caller has `continued` it exactly as
/// itself past the fillet (not the fork's: a cylinder, cone, sphere or torus end face,
/// [`continued_surface`]). That plane or surface sections each fillet face, its section
/// nearest the end's vertex (`vertex_point`, the end rib) splits it
/// (`MergeCurvesOnSurface` with it as the intersection surface), and of the two pieces the
/// one beyond the end is deleted: the piece kept holds the fillet's point nearest
/// `edge_mid`, the middle of the filleted edge. A kept new piece becomes the geometry's face
/// in `faces`. Refused (`NoRoom`, in `note`) for an end face that is not planar and not
/// `continued`, and for a rib that does not split a face in two or part it from its middle.
/// With `several` (not the fork's, #24779: a concave chamfer the concave overflow trim
/// builds), a continued surface that cuts a face in more than two keeps the one piece holding
/// the fillet's middle.
/// The section is fitted to `fit_tol` and merged at `tol` (the fork uses `tol` for both;
/// the crease trim fits it tighter, #17673).
///
/// # Errors
/// The refusals as [`BlendFailure::NoRoom`] (`SM_ERR`);
/// [`BlendFailure::OverflowPointDoesNotDrop`] (`SM_ERR`) for a failed drop of the edge's
/// middle; those of the section, the split, the classifications and the deletion.
#[allow(clippy::too_many_arguments)]
pub fn cut_fillet_at_open_end(
    k: &mut Kernel,
    region: &mut Brep,
    faces: &mut [Option<FaceId>],
    end_surface: &Surface,
    continued: bool,
    several: bool,
    vertex_point: Point3,
    edge_mid: Point3,
    tol: f64,
    fit_tol: f64,
    note: &mut Option<Refusal>,
) -> Result<()> {
    let planar = end_surface.is_planar(k, EFF_ZERO)?;
    // a planar end face cuts by its plane; one the caller has continued as itself past the
    // fillet by that surface
    let cut = if planar.is_planar {
        Some((
            planar.point,
            planar.normal,
            Surface::from(Plane::from_normal(planar.point, planar.normal)),
        ))
    } else if continued {
        None
    } else {
        return refuse(
            note,
            NoRoomReason::CliffEndFaceNotPlanar,
            "Fillet Error: a cliff overflow runs past a fillet end whose end face is not planar",
        );
    };
    let cut_surface = match &cut {
        Some((_, _, plane)) => plane.clone(),
        None => end_surface.clone_for_evaluation()?,
    };
    let cut_domain = cut_surface.natural_uv_domain_with_nurb(k)?;

    for slot in faces.iter_mut() {
        let Some(f) = *slot else {
            continue;
        };
        let surface = face::p2::surface(region, f)?
            .ok_or_else(|| input_missing(OverflowInput::FaceSurface))?
            .clone_for_evaluation()?;
        let uv_domain = face::p2::uv_domain(region, f)?;
        let dropped = surface.drop_point::<NoObject>(
            k,
            edge_mid,
            &uv_domain,
            &DropPointOptions::default(),
        )?;
        if !dropped.success {
            return Err(SolidError::blend(
                OP,
                BlendFailure::OverflowPointDoesNotDrop(OverflowDrop::EdgeMiddleOntoFilletFace),
            ));
        }
        let keep = surface.evaluate_point(k, dropped.result_uv)?;

        // section the face by the end's plane or surface, and split it there
        let section = if let Some((at, normal, _)) = &cut {
            let section = face_planar_section_curves(
                k,
                region,
                f,
                &surface,
                &uv_domain,
                *at,
                *normal,
                Some(fit_tol),
                None,
            )?;
            EndSection {
                curves_3d: section.curves_3d,
                uv_curves: section.uv_curves,
            }
        } else {
            // as the planar section, through the fillet face's trimmed surface services
            // (the face's own boundary edges used, the end surface's not)
            let handle = Some(CacheObject::Surface(f));
            let mut services = BrepFaceServices::new(&mut *region);
            services.surface_cache_without_get_tree(k, &surface, handle)?;
            let all = surface.global_surface_intersect_with_context(
                k,
                [handle, None],
                &mut services,
                &uv_domain,
                &cut_surface,
                &cut_domain,
                [true, false],
                Some(fit_tol),
                None,
            )?;
            let mut curves_3d = Vec::new();
            let mut uv_curves = Vec::new();
            for (i, curve) in all.curves_3d.iter().enumerate() {
                if all.curve_types.get(i) == Some(&TsectCurveType::Touching) {
                    continue;
                }
                curves_3d.push(curve.copy(k)?);
                uv_curves.push(all.surface1_uv_curves.get(i).cloned().flatten());
            }
            EndSection {
                curves_3d,
                uv_curves,
            }
        };
        if section.curves_3d.is_empty() {
            continue; // this face does not reach the end
        }
        // The end rib: the section nearest the edge's end (a fillet traced far past its end
        // can cross the plane again out there, where it is cut off anyway).
        let mut rib = 0;
        let mut nearest = BIG_DOUBLE;
        for (c, curve) in section.curves_3d.iter().enumerate() {
            let on = curve.drop_point(
                k,
                &curve.natural_interval(),
                vertex_point,
                None,
                BIG_DOUBLE,
                None,
                SolverOperation::Minimize,
            )?;
            if on.success && on.distance < nearest {
                nearest = on.distance;
                rib = c;
            }
        }
        let mut rib_3d: Vec<Curve> = section.curves_3d.get(rib).cloned().into_iter().collect();
        let rib_uv: Option<Vec<Option<Curve>>> = (section.uv_curves.len()
            == section.curves_3d.len())
        .then(|| vec![section.uv_curves.get(rib).cloned().flatten()]);
        let (new_faces, _) = with_kernel_callbacks(k, region, |k, b, env| {
            let serial = b.notify_serial();
            let curve_ref = |e: EdgeId, kind: i64| crate::geom::object::ObjectRef {
                key: match serial {
                    Some(s) => crate::topology::brep::p3::topology_ref(s, EntityRef::Edge(e)).key,
                    None => crate::topology::loopuse::notify_ref(EntityRef::Edge(e)).key,
                },
                type_code: kind,
            };
            crate::topology::brep::p10::merge_curves_on_surface_through_surface(
                k,
                b,
                env,
                &curve_ref,
                f,
                tol,
                &mut rib_3d,
                rib_uv.as_deref(),
                Some(cut_surface.clone()),
            )
        })?;
        if new_faces.is_empty() {
            continue; // the section only touches it
        }
        // Not the fork's (#24779): a continued end surface whose section touches the fillet
        // face's far side as it crosses (a concave chamfer whose far rail is tangent to the
        // end face's cylinder at one point) cuts the face in more than two: the piece holding
        // the fillet's middle is kept as below, every other lies beyond the end.
        if several && new_faces.len() > 1 && cut.is_none() {
            let mut pieces = vec![f];
            pieces.extend(new_faces.iter().copied());
            let mut kept = None;
            for &piece in &pieces {
                if holds_point(k, region, piece, keep)? {
                    if kept.is_some() {
                        kept = None;
                        break;
                    }
                    kept = Some(piece);
                }
            }
            let Some(kept) = kept else {
                return refuse(
                    note,
                    NoRoomReason::CliffEndNotCut,
                    "Fillet Error: the end face's plane does not part a fillet that overflows its end from its middle",
                );
            };
            *slot = Some(kept);
            for piece in pieces.into_iter().filter(|&p| p != kept) {
                with_kernel_callbacks(k, region, |k, b, env| {
                    let mut marks = Marks::default();
                    delete_face(
                        k,
                        b,
                        env,
                        &mut marks,
                        piece,
                        DeleteFaceOptions {
                            delete_edges_vertices: true,
                            ..DeleteFaceOptions::default()
                        },
                    )
                })?;
            }
            continue;
        }
        let [new_face] = new_faces[..] else {
            return refuse(
                note,
                NoRoomReason::CliffEndNotCut,
                "Fillet Error: the end face's plane does not cut a fillet that overflows its end in two",
            );
        };
        // keep the piece holding the fillet's middle, delete the one beyond the end
        let pieces = [f, new_face];
        let mut holds = [false, false];
        for (piece, held) in pieces.iter().zip(holds.iter_mut()) {
            let zone = face::p2::tolerance(region, *piece)?;
            let mut class = PointClassification::new(zone);
            point_3d_classify(
                k,
                region,
                *piece,
                keep,
                zone,
                true,
                &mut class,
                Point3dClassifyOptions::default(),
            )?;
            *held = class.point_class() != PointClassType::Unknown;
        }
        let [held_first, held_new] = holds;
        if held_first == held_new {
            return refuse(
                note,
                NoRoomReason::CliffEndNotCut,
                "Fillet Error: the end face's plane does not part a fillet that overflows its end from its middle",
            );
        }
        let beyond = if held_first { new_face } else { f };
        if held_new {
            // the kept piece is the fillet surface's face from here on
            *slot = Some(new_face);
        }
        with_kernel_callbacks(k, region, |k, b, env| {
            let mut marks = Marks::default();
            delete_face(
                k,
                b,
                env,
                &mut marks,
                beyond,
                DeleteFaceOptions {
                    delete_edges_vertices: true,
                    ..DeleteFaceOptions::default()
                },
            )
        })?;
    }
    Ok(())
}

/// The section's flat face of a round cut off at `end` (WR-674;
/// WR-706, the trim's): on the section's
/// plane, bounded by the lamina edge `section` of `region` (the round's section) and the lines
/// from its ends to the end's vertex (a line shorter than `on_tol` left out), added to
/// `region`.
///
/// # Errors
/// Those of the samples and the face construction.
pub fn section_end_face(
    k: &mut Kernel,
    region: &mut Brep,
    end: &SectionEnd,
    section: EdgeId,
    on_tol: f64,
) -> Result<()> {
    let line = |from: Point3, to: Point3| Curve::from(Line::from_points(from, to, 3));
    let (a, b) = edge::start_end_vertices(region, section)?;
    let a = vertex::point(
        region,
        a.ok_or_else(|| input_missing(OverflowInput::EdgeStartVertex))?,
    )?;
    let b = vertex::point(
        region,
        b.ok_or_else(|| input_missing(OverflowInput::EdgeEndVertex))?,
    )?;
    let mut lp: Vec<LoopCurve> = Vec::new();
    let section_curve = edge_curve(k, region, section)?;
    // the box starts at the section curve's first sample (`samples`' point at 0), so it is
    // never empty: adding that sample again below leaves it as it is
    let first = section_curve.evaluate_point(k, section_curve.natural_interval().evaluate(0.0))?;
    add_curve(k, &mut lp, section_curve, a, b)?;
    for (from, to) in [(b, end.at), (end.at, a)] {
        if !same(from, to, on_tol) {
            add_curve(k, &mut lp, line(from, to), from, to)?;
        }
    }
    let [_, x, y] = end.normal.make_unit_ortho_vectors(None)?;
    let in_plane = |p: Point3| {
        let d = p - end.at;
        Point2::new(d.dot(x), d.dot(y))
    };
    let mut bbox = Extent2d::from_points(in_plane(first), in_plane(first));
    for c in &lp {
        let mut points = Vec::new();
        samples(k, &c.curve, 8, &mut points)?;
        for p in points {
            bbox.add_point(in_plane(p));
        }
    }
    let margin = 0.01 * bbox.size().length() + on_tol;
    let domain = Extent2d::from_bounds(
        bbox.min().x - margin,
        bbox.min().y - margin,
        bbox.max().x + margin,
        bbox.max().y + margin,
    );
    let plane = Surface::from(Plane::new(end.at, x, y, Vec2::new(1.0, 1.0), &domain));
    face_of_loop(k, region, plane, lp)?;
    Ok(())
}
