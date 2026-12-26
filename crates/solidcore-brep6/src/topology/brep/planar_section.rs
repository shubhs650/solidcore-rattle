// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::planar_section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::brep::planar_section::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::kernel::Kernel;
use crate::math::{max2, max4, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::query::brep::BrepFaceServices;
use crate::query::face::p3::{surface_bounding_box, surface_is_planar};
use crate::surface::plane::Plane;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::brep::p1 as brep1;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge;
use crate::topology::face::{p2 as face2, p3 as face3, p4 as face4};
use crate::topology::{Brep, FaceId};

/// `SmBrep::CreatePlanarSectionCurves`: the section of `b` by the infinite plane
/// through `plane_point` with normal `plane_normal`. Every face's surface is
/// sectioned over the face's UV domain ([`surface_planar_section_curves`]); section
/// curves that are degenerate stay, those coincident with a section curve of an earlier
/// face or (on a planar face) with an embedded edge of the face are removed; with
/// `force_uv_classify` and the UV output, a curve without UV curve gets one; the curves are
/// then trimmed to the face (`CreateCurvesByTrimming`). Trimmed in 3D (without the UV
/// output), a piece that lies wholly on another piece of the same face is dropped
/// ([`distinct_pieces`]).
///
/// Note: without [`PlanarSectionOptions::force_uv_classify`], requested UV curves of
/// analytic faces (plane, cylinder, cone, sphere) are dropped; see that field.
///
/// Warning (upstream): if the plane crosses a surface seam you may get 2 sets of curves.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; `SM_ERR_NULL_POINTER` for a face without
/// surface; those of the planarity test, the embedded edge test and, with
/// `force_uv_classify`, of `DropAndTrimCurve`, the drop curve evaluations, `DropPoint`
/// and `LiftCurve` (upstream's `SER`); those of [`distinct_pieces`] on a face's 3D-trimmed
/// pieces; [`SolidError::Unported`].
pub fn create_planar_section_curves(
    k: &Kernel,
    b: &mut Brep,
    plane_point: Point3,
    plane_normal: Vec3,
    opts: &PlanarSectionOptions,
) -> Result<PlanarSection> {
    // init outputs
    let mut out_uv: Vec<Option<Curve>> = Vec::new();
    let mut out_faces: Vec<FaceId> = Vec::new();

    // the 3D section curves of the faces so far, which later section curves are checked
    // against (upstream's local array stands in when the caller asks for none, but only
    // the caller's array is appended to: without the 3D output it stays empty)
    let mut section_3d: Vec<Curve> = Vec::new();
    // Not upstream: every face's trimmed section curves, and the touch points on the faces
    // (each with its UV curve, face and tolerance), kept apart until all are found
    let mut found_3d: Vec<Curve> = Vec::new();
    let mut touches: Vec<(Curve, Option<Curve>, FaceId, f64)> = Vec::new();

    // get all faces
    let faces = brep1::faces(b, None)?;

    // the faces asked for, sorted once so each face's check is a binary search, keeping a
    // whole-body section linear in the number of faces
    let subset: Option<Vec<FaceId>> = opts.subset_faces.as_ref().map(|selected| {
        let mut sorted = selected.clone();
        sorted.sort_unstable();
        sorted.dedup();
        sorted
    });

    // for every face
    for f in faces {
        if subset
            .as_ref()
            .is_some_and(|selected| selected.binary_search(&f).is_err())
        {
            continue;
        }
        let uv_domain = face2::uv_domain(b, f)?;
        // the face's surface, as an evaluation copy (same owner and cache slot)
        let surface = face2::surface(b, f)?
            .ok_or_else(|| SolidError::topology(OP_SECTION, TopologyFailure::FaceWithoutSurface))?
            .clone_for_evaluation()?;
        let face_tol = face2::tolerance(b, f)?;

        let tol = opts.approx_tol_3d.unwrap_or(face_tol);

        let is_planar = status_free(surface_is_planar(k, b, f, &surface, tol), false)?;

        // create surface planar sections - put output curves into s3DCurves and sUVCurves
        let section = face_planar_section_curves(
            k,
            b,
            f,
            &surface,
            &uv_domain,
            plane_point,
            plane_normal,
            opts.approx_tol_3d,
            opts.ang_tol_rad,
        );
        let (mut curves_3d, mut uv_curves) = match section {
            Ok(s) => (s.curves_3d, s.uv_curves),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => continue,
        };
        // (one UV entry per 3D curve, as upstream indexes them)
        uv_curves.resize_with(curves_3d.len(), || None);

        // for every surface/plane intersection (the list grows with forced UV curves)
        let mut index = 0;
        while index < curves_3d.len() {
            let Some(curve) = curves_3d.get(index) else {
                break;
            };
            let orig_3d = curve.clone();
            let ivl = orig_3d.natural_interval();
            let param_tol = 1.0 / 100.0 * (EFF_ZERO_SQRT + ivl.length());

            // skip degenerate curves - currently they stay in the output
            if status_free(orig_3d.is_degenerate(k, EFF_ZERO, None), false)? {
                index += 1;
                continue;
            }

            // remove curves coincident with existing solutions and embedded edges on planar
            // faces
            let is_full_coincidence = |other: &Curve, other_ivl: &Extent1d| -> Result<bool> {
                // (status ignored upstream: the solutions are read as the check
                // left them)
                let (found, status) = orig_3d.global_coincidence_checker_with_partial::<NoObject>(
                    k,
                    &ivl,
                    other,
                    other_ivl,
                    tol,
                    true,
                    [None, None],
                );
                if let Err(e) = status {
                    if e.is_unported_or_cancelled() {
                        return Err(e);
                    }
                }
                let found = found.solutions;
                Ok(match found.as_slice() {
                    [s] => {
                        s.solution_type == SolutionType::RangeOfValues
                            && ivl.classify_point(s.start.param(0)?, param_tol)
                                == ExtentPointType::Start
                            && ivl.classify_point(s.end.param(0)?, param_tol)
                                == ExtentPointType::End
                    }
                    _ => false,
                })
            };

            // for all accumulated 3dSection curves - check for coincidence
            let mut coin_with_section = false;
            for other in section_3d.iter().filter(|_| !opts.shared_for_each_face) {
                if is_full_coincidence(other, &other.natural_interval())? {
                    coin_with_section = true;
                    break;
                }
            }

            // skip section curves from embedded edges on planar faces
            let mut coin_with_embedded = false;
            if !coin_with_section && is_planar {
                // for every face->Embedded edge
                for e in status_free(face4::edges(b, f, None, false, None), Vec::new())? {
                    // skip nonEmbedded edges
                    if !status_free(edge::is_embedded(k, b, e, Some(f), true), false)? {
                        continue;
                    }

                    // check for coincidence
                    let face_curve =
                        status_free(edge::curve(b, e).map(Option::<&Curve>::cloned), None)?
                            .ok_or_else(|| {
                                SolidError::topology(OP_SECTION, TopologyFailure::EdgeWithoutCurve)
                            })?;
                    let edge_ivl = status_free(edge::interval(b, e), Extent1d::new())?;
                    if is_full_coincidence(&face_curve, &edge_ivl)? {
                        coin_with_embedded = true;
                        break;
                    }
                }
            }

            if coin_with_section || coin_with_embedded {
                // remove the curve from the solution array, and move on to the next
                // solution (at the same index)
                curves_3d.remove(index);
                uv_curves.remove(index);
                continue;
            }

            // arrive here after culling duplicate and embedded solutions and skipping
            // degenerate solutions; next make sure 3DCurves have UVCurves
            if opts.force_uv_classify
                && opts.outputs.uv_curves
                && uv_curves.get(index).is_some_and(Option::is_none)
            {
                force_uv_curves(
                    k,
                    b,
                    f,
                    &surface,
                    &uv_domain,
                    face_tol,
                    index,
                    &orig_3d,
                    &mut curves_3d,
                    &mut uv_curves,
                )?;
            }
            index += 1;
        }

        // Trim curves to face (Calls SmFace::CurveOnClassify())
        // Not upstream: the touch points (degenerate section curves, a plane touching the
        // surface at a point), which the trimming skips, are kept where the point lies on
        // the face, as `FaceIntersect` keeps a touch point (docs/ssi.md, invariant 8)
        let mut touch_points: Vec<(Curve, Option<Curve>)> = Vec::new();
        for (curve, uv) in curves_3d.iter().zip(&uv_curves) {
            if !status_free(curve.is_degenerate(k, EFF_ZERO, None), false)? {
                continue;
            }
            let point = curve.evaluate_point(k, curve.natural_interval().min())?;
            // a classification that fails decides nothing: the touch point is neither kept
            // nor silently dropped, the section fails with the cause
            let class = match face3::point_3d_classify(k, b, f, point, max2(face_tol, tol)) {
                Ok(c) => c,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(e) => {
                    return Err(
                        Failure::new(OP_SECTION, TopologyFailure::TouchPointNotClassified)
                            .caused_by(e)
                            .into_error(),
                    )
                }
            };
            if matches!(
                class,
                PointClassType::Face | PointClassType::Edge | PointClassType::Vertex
            ) {
                touch_points.push((curve.clone(), uv.clone()));
            }
        }

        let to_trim_3d: Vec<Option<Curve>> = curves_3d.into_iter().map(Some).collect();
        let trimmed = match face2::create_curves_by_trimming(
            k,
            b,
            f,
            opts.approx_tol_3d,
            Some(&to_trim_3d),
            opts.outputs.uv_curves.then_some(uv_curves.as_slice()),
            true,
            true,
        ) {
            Ok(t) => t,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => continue,
        };
        let trim_3d = trimmed.curves_3d.unwrap_or_default();
        let trim_uv = trimmed.uv_curves.unwrap_or_default();
        // Trimmed in 3D, a section curve that covers itself gives each of its covers of the
        // face's pieces (see [`distinct_pieces`]): keep one of each.
        let trim_3d = if opts.outputs.uv_curves {
            trim_3d
        } else {
            distinct_pieces(k, trim_3d, tol)?
        };
        // the touch points are judged against every face's curves, once all are found
        found_3d.extend(trim_3d.iter().cloned());
        touches.extend(touch_points.into_iter().map(|(p, uv)| (p, uv, f, tol)));

        // add results to output
        if opts.outputs.faces {
            if trim_uv.is_empty() {
                // [B179] If pOptFaces but no UV curves, save faces associated with 3d
                // curves.
                out_faces.extend(std::iter::repeat_n(f, trim_3d.len()));
            } else {
                // save the face associated with each section UVcurve
                out_faces.extend(std::iter::repeat_n(f, trim_uv.len()));
            }
        }
        if opts.outputs.curves_3d {
            section_3d.extend(trim_3d);
        }
        if opts.outputs.uv_curves {
            out_uv.extend(trim_uv);
        }
    }

    // a touch point is a section of its own unless it lies on a section curve of any face
    // (a crossing curve ending on a face's boundary can leave a touch point at its end on
    // the face beside it) or on a touch point kept before it (one on an edge is found
    // from both faces)
    let mut kept: Vec<Point3> = Vec::new();
    for (curve, uv, f, tol) in touches {
        let point = curve.evaluate_point(k, curve.natural_interval().min())?;
        if kept.iter().any(|q| q.distance(point) <= tol) {
            continue;
        }
        let mut on_curve = false;
        for other in &found_3d {
            let dropped = other.drop_point(
                k,
                &other.natural_interval(),
                point,
                None,
                tol,
                None,
                SolverOperation::Intersect,
            );
            match dropped {
                Ok(d) if d.success && d.distance <= tol => {
                    on_curve = true;
                    break;
                }
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                // a drop farther than the tolerance, or a failed one (which proves
                // nothing), does not put the point on the curve
                Ok(_) | Err(_) => {}
            }
        }
        if on_curve {
            continue;
        }
        kept.push(point);
        if opts.outputs.faces {
            out_faces.push(f);
        }
        if opts.outputs.curves_3d {
            section_3d.push(curve);
        }
        if opts.outputs.uv_curves {
            out_uv.push(uv);
        }
    }

    Ok(PlanarSection {
        curves_3d: opts.outputs.curves_3d.then_some(section_3d),
        uv_curves: opts.outputs.uv_curves.then_some(out_uv),
        faces: opts.outputs.faces.then_some(out_faces),
    })
}
