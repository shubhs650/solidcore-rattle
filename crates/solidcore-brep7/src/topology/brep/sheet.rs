// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::sheet` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::topology::brep::sheet::*;
use crate::methods::*;

use std::collections::BTreeSet;

use crate::curve::curve::CurveKind;
use crate::error::topology::TopologyFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::USE_DEFAULT;
use crate::geom::tol::{context_zone_tol_3d, SmallTopoType};
use crate::kernel::Kernel;
use crate::math::{det, Point3};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::CPoint;
use crate::nurbs::srf_basic::{Direction, Surface as NurbSurface};
use crate::nurbs::srf_tool::p3::join;
use crate::primitive::api_curve_ops::make_curves_compatible;
use crate::surface::cylinder_circle::Cylinder;
use crate::surface::relief_field::CylinderPatch;
use crate::surface::side::BoxSide;
use crate::surface::surface::Surface;
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::p1::faces;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::brep::p3::new_brep;
use crate::topology::brep::p4::stitch_faces;
use crate::topology::brep::p8::{create_face_from_surface, FaceBuildEnv};
use crate::topology::edge::create_trimmed_nurbs_curve;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p1::turn_over;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p2::{loops, surface as face_surface, uv_domain};
use crate::topology::loopuse;
use crate::topology::topology_traverser::Marks;
use crate::topology::{Brep, FaceId, ShellId};
use crate::EntityRef;

/// A new body of one face on `surface` over its whole natural box, at `tolerance`, and that
/// face.
///
/// # Errors
///
/// Those of the box query, `new_brep` and `CreateFaceFromSurface`.
pub fn sheet_on(k: &mut Kernel, surface: Surface, tolerance: f64) -> Result<(Brep, FaceId)> {
    let bx = surface.natural_uv_domain_with_nurb(k)?;
    let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    b.set_tolerance(tolerance);
    let f = face_on(k, &mut b, surface, &bx)?;
    b.refresh_cached_topology();
    Ok((b, f))
}

/// `SmBrep::CreateFaceFromSurface(surface, bx, face)`: a new face of `b` on `surface` over the
/// box `bx` of its parameters, bounded by one loop of the box's sides, notifying through an
/// arena-only store (default records, no attributes, no context), the new face owning its
/// surface under its arena identity. The kernel's one such wrapper; the caller refreshes `b`'s
/// cached topology when it reads it next.
///
/// # Errors
///
/// Those of `CreateFaceFromSurface`.
pub fn face_on(k: &mut Kernel, b: &mut Brep, surface: Surface, bx: &Extent2d) -> Result<FaceId> {
    let mut state = ArenaNotifyState::new(b);
    let mut env = state.env(None);
    let key_of = env.key_of;
    let this_face = |f: FaceId| key_of(EntityRef::Face(f));
    let mut marks = Marks::default();
    let mut fenv = FaceBuildEnv {
        env: &mut env,
        marks: &mut marks,
        this_face: &this_face,
    };
    create_face_from_surface(k, b, Some(surface), bx, &mut fenv)
}

/// [`sheet_on`] with its face's loop starting at the side `first` of the box
/// ([`start_at_side`]).
///
/// # Errors
///
/// Those of [`sheet_on`] and [`start_at_side`].
pub fn sheet_on_from(
    k: &mut Kernel,
    surface: Surface,
    tolerance: f64,
    first: BoxSide,
) -> Result<(Brep, FaceId)> {
    let (mut b, f) = sheet_on(k, surface, tolerance)?;
    start_at_side(k, &mut b, f, first)?;
    Ok((b, f))
}

/// A copy of `b` with its faces merged across every edge between two faces of one surface and
/// its edges joined at every vertex between two tangent edges
/// (`SmBrep::RemoveTopologicalEdgesAndVertices`, which keeps geometry and merges the merged
/// entities' attributes): a flat sheet the skin split into plane faces becomes one plane face.
/// Each of `b`'s edges maps to the edge it is still part of: itself where it survives, else the
/// edge through its middle (within ten of the body's tolerance; a joined piece), else `None`
/// (an edge removed between two merged faces). Each face maps to the face it was merged into:
/// the one surviving face of the faces joined across removed edges. `b` is unchanged.
///
/// # Errors
///
/// Those of the copy, the merge and the edge queries;
/// [`TopologyFailure::MergedGroupNotOneFace`] for a group of merged faces that does not
/// leave exactly one face.
pub fn merged_faces(k: &mut Kernel, b: &Brep) -> Result<Merged> {
    use crate::topology::brep::p1::{edges, faces};
    use crate::topology::EdgeId;
    use std::collections::BTreeMap;

    let (mut c, map) = crate::topology::brep::p3::brep_copy_mapped(k, b)?;
    // the map holds each of `b`'s entities and its copy (source to copy)
    let copy_of = |r: EntityRef| -> Result<Option<EntityRef>> { map.get_at(Some(r)) };
    // before the merge: each edge of `b`, its copy, the copy's middle and its faces
    let mut copied_edges = Vec::new();
    for oe in edges(b, None)? {
        let Some(EntityRef::Edge(ce)) = copy_of(EntityRef::Edge(oe))? else {
            return Err(SolidError::topology(
                OP_MERGED,
                TopologyFailure::Defect {
                    why: "an edge has no copy in the copy's map, though the copy maps every \
                          entity it copies",
                },
            ));
        };
        let record = c.edge(ce)?;
        let curve = record
            .curve
            .as_ref()
            .ok_or_else(|| SolidError::topology(OP_MERGED, TopologyFailure::EdgeWithoutCurve))?;
        let middle = curve.evaluate_point(k, record.interval.mid())?;
        let mut on = Vec::new();
        for eu in crate::topology::edge::edgeuses(&c, ce, None, None)? {
            if let Some(f) = crate::topology::edgeuse::p1::face(&c, eu)? {
                if !on.contains(&f) {
                    on.push(f);
                }
            }
        }
        copied_edges.push((oe, ce, middle, on));
    }
    let mut copied_faces = Vec::new();
    for of in faces(b, None)? {
        let Some(EntityRef::Face(cf)) = copy_of(EntityRef::Face(of))? else {
            return Err(SolidError::topology(
                OP_MERGED,
                TopologyFailure::Defect {
                    why: "a face has no copy in the copy's map, though the copy maps every \
                          entity it copies",
                },
            ));
        };
        copied_faces.push((of, cf));
    }

    crate::topology::brep::p5::remove_topological_edges_and_vertices(k, &mut c, None, None)?;
    c.refresh_cached_topology();

    let live_edges = edges(&c, None)?;
    let live_faces = faces(&c, None)?;
    // A removed edge is the live edge it was joined to only within the body's tolerance. A seam
    // between two faces can lie inside the old ten-tolerance window and is not that edge (#16634).
    let near = c.tolerance().max(1e-9);
    // each edge: itself, else the edge through its middle, else gone
    let mut edge_map = Vec::new();
    let mut removed: Vec<&[FaceId]> = Vec::new();
    for (oe, ce, middle, on) in &copied_edges {
        let now = if live_edges.contains(ce) {
            Some(*ce)
        } else {
            let mut best: Option<(f64, EdgeId)> = None;
            for &e in &live_edges {
                let Ok(at) = crate::query::api_queries::edge_closest_point(k, &c, e, *middle)
                else {
                    continue;
                };
                let d = at.closest.distance;
                if d <= near && best.is_none_or(|(bd, _)| d < bd) {
                    best = Some((d, e));
                }
            }
            best.map(|(_, e)| e)
        };
        if now.is_none() {
            removed.push(on.as_slice());
        }
        edge_map.push((*oe, now));
    }
    // the faces joined across removed edges, each group one label
    let mut label: BTreeMap<FaceId, usize> = copied_faces
        .iter()
        .enumerate()
        .map(|(i, &(_, cf))| (cf, i))
        .collect();
    for on in removed {
        let mut groups: Vec<usize> = on.iter().filter_map(|f| label.get(f).copied()).collect();
        groups.sort_unstable();
        groups.dedup();
        if let Some((&keep, rest)) = groups.split_first() {
            for v in label.values_mut() {
                if rest.contains(v) {
                    *v = keep;
                }
            }
        }
    }
    let mut face_map = Vec::new();
    for &(of, cf) in &copied_faces {
        let group = label.get(&cf).copied();
        let mut survivors = live_faces
            .iter()
            .filter(|&f| label.get(f).copied() == group);
        let (Some(&now), None) = (survivors.next(), survivors.next()) else {
            return Err(SolidError::topology(
                OP_MERGED,
                TopologyFailure::MergedGroupNotOneFace,
            ));
        };
        face_map.push((of, now));
    }
    Ok(Merged {
        brep: c,
        faces: face_map,
        edges: edge_map,
    })
}

/// Face `f` of `b`, when its surface is a plane, rebuilt as a one-face sheet on the bilinear
/// Coons patch of its edges: a spline surface whose whole box is the face. The edges are taken
/// round the face's one loop as its upward use runs it, each as a B-spline copy of its curve
/// over its interval (`CreateTrimmedNURBSCurve`), and bound the patch [`coons_patch_of_loop`]
/// makes (three edges: its fourth side collapsed to the corner where the third meets the
/// first). The patch's sides are the edges themselves,
/// and each of its points is an affine combination of points of the edges, so it lies in their
/// plane; its degrees are the edges' own (a skin of two cubic sections gives (3, 1), its wall).
/// `None` for a face that is not on a plane.
///
/// # Errors
///
/// `Unsupported` for a planar face with holes or with fewer than three or more than four edges,
/// an edge with no B-spline form, or a patch that folds (its normal not the face's at every
/// point of a 5 by 5 grid inside its box and next to each of its corners: a dart-shaped
/// outline); those of the curves, the compatibility, the patch and the sheet.
pub fn face_spline_sheet(k: &mut Kernel, b: &Brep, f: FaceId) -> Result<Option<Brep>> {
    let face = b.face(f)?;
    let surface = face
        .surface
        .as_ref()
        .ok_or_else(|| SolidError::invalid_input(OP_SPLINE, "a face without a surface"))?;
    let SurfaceKind::Plane(plane) = surface.kind() else {
        return Ok(None);
    };
    let normal = plane.position().z_axis();
    if loops(b, f, false, None)?.len() != 1 {
        return Err(not_rebuilt("a planar face with holes"));
    }
    let sides = loop_sides(k, b, f)?;
    if !(3..=4).contains(&sides.len()) {
        return Err(not_rebuilt(
            "a planar face of other than three or four edges",
        ));
    }
    let tol = context_zone_tol_3d(k, None, SmallTopoType::NormalSize);
    let patch = coons_patch_of_loop(sides, tol)?;
    let patch = Surface::from(patch);
    // no fold: the patch faces the face's way inside its box, on a 5 by 5 grid and next to
    // each corner (not upstream: a dart's Coons patch folds only near its reflex corner, where
    // the bilinear Jacobian of the outline (0, 0), (4, 0), (t, t), (0, 4) is 8t - 16, and the
    // grid missed it at t = 1.95, found by SCX's truth catalogue; a corner itself, where a
    // three-sided patch collapses, has no normal to read)
    let bx = patch.natural_uv_domain_with_nurb(k)?;
    let steps = (1..=5).map(|i| f64::from(i) / 6.0);
    let grid = steps
        .clone()
        .flat_map(|fu| steps.clone().map(move |fv| (fu, fv)));
    let corners = [
        (CORNER_IN, CORNER_IN),
        (1.0 - CORNER_IN, CORNER_IN),
        (CORNER_IN, 1.0 - CORNER_IN),
        (1.0 - CORNER_IN, 1.0 - CORNER_IN),
    ];
    for (fu, fv) in grid.chain(corners) {
        let uv = bx.evaluate(fu, fv);
        let n = patch.evaluate_normal(k, uv, Side::Left, Side::Left)?;
        #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
        if !(n.dot(normal) > 0.0) {
            return Err(not_rebuilt(
                "a planar face whose Coons patch folds (its outline is not convex enough)",
            ));
        }
    }
    // the patch's v min side is the loop's first edge (`coons_patch_of_loop`): the sheet lists
    // its edges in the face's order
    let (sheet, _) = sheet_on_from(k, patch, b.tolerance(), BoxSide::VMin)?;
    Ok(Some(sheet))
}

/// Face `f` of `b` as a one-face sheet whose surface has a control net to edit, its whole box
/// the face; `None` for a face on a B-spline surface (it has one already).
/// - A plane: [`face_spline_sheet`], the Coons spline of its edges.
/// - A cone (a cylinder too), a sphere, a torus, a surface of revolution or of extrusion: its
///   surface's exact NURBS form, the B-spline the kernel keeps for it (its circles rational
///   quadratics), on a sheet over its whole box. Only for a face that is its surface's whole box,
///   bounded by the box's sides (the natural trim of
///   [`crate::topology::face::p1::trim_boundary_rectangle`], a pole a point or an edge): a face
///   trimmed inside it would lose its trims to a whole-box sheet. A closed surface's two seam
///   sides are one edge used twice and a pole is a point (`CreateFaceFromSurface` shares
///   coincident sides and drops degenerate ones).
///
/// `b` is unchanged.
///
/// # Errors
///
/// `Unsupported` for a surface of another kind (an offset, a blend, a ball patch: no exact
/// NURBS form here) and for a face that is not its surface's whole box; those of
/// [`face_spline_sheet`], the copy, the trim query and the sheet.
pub fn editable_sheet(k: &mut Kernel, b: &Brep, f: FaceId) -> Result<Option<Brep>> {
    let surface = b
        .face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| SolidError::invalid_input(OP_EDITABLE, "a face without a surface"))?;
    match surface.kind() {
        SurfaceKind::BSpline(_) => Ok(None),
        SurfaceKind::Plane(_) => face_spline_sheet(k, b, f),
        SurfaceKind::Cone(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_) => exact_form_sheet(k, b, f, surface).map(Some),
        _ => Err(SolidError::Unsupported {
            operation: OP_EDITABLE,
            reason: "a face with no exact NURBS form",
        }),
    }
}

/// The sheet on `surface`'s exact NURBS form over its whole box, when face `f` of `b` is that
/// whole box ([`editable_sheet`]).
fn exact_form_sheet(k: &mut Kernel, b: &Brep, f: FaceId, surface: &Surface) -> Result<Brep> {
    use crate::geom::attribute::ObjectKey;
    use crate::geom::object::ObjectRef;
    use crate::topology::brep::p3::{brep_copy_mapped, with_nurb};
    use crate::topology::face::p1::trim_boundary_rectangle;

    // the trim query builds the face's trim boundary: on a copy, so `b` is only read
    let (mut c, map) = brep_copy_mapped(k, b)?;
    let Some(EntityRef::Face(cf)) = map.get_at(Some(EntityRef::Face(f)))? else {
        return Err(SolidError::invalid_input(
            OP_EDITABLE,
            "a face without its copy",
        ));
    };
    let key_of = |e: EntityRef| ObjectRef {
        type_code: 0,
        key: ObjectKey(match e {
            EntityRef::Edgeuse(eu) => u64::from(eu.index()),
            _ => 0,
        }),
    };
    if !trim_boundary_rectangle(k, &mut c, cf, &key_of)?.natural {
        return Err(SolidError::Unsupported {
            operation: OP_EDITABLE,
            reason: "a face that is not its surface's whole box",
        });
    }
    let form = with_nurb(k, surface)?
        .ok_or_else(|| SolidError::invalid_input(OP_EDITABLE, "a surface with no NURBS form"))?;
    let nurb = form
        .gw_nurb()
        .ok_or_else(|| SolidError::invalid_input(OP_EDITABLE, "a surface with no NURBS form"))?;
    let (sheet, _) = sheet_on(
        k,
        Surface::from(BSplineSurface::from_gw_nurb(nurb)),
        b.tolerance(),
    )?;
    Ok(sheet)
}

/// A new sheet of `surface` cut at the u parameters `u_cuts`, then each piece at the v
/// parameters `v_cuts` (each increasing, inside the surface's box), one face a piece on its
/// whole box, stitched at `tolerance`; and each face with its box, by u interval, then by v
/// interval within it (the order [`one_surface`] gives its faces in). The pieces are cut where
/// asked and nowhere else: a knot of low continuity elsewhere (an extension's joint) stays
/// inside its face, as on a sheet of one face ([`sheet_on`]).
///
/// # Errors
///
/// `InvalidInput` for cuts not increasing or not inside the box; those of the split, the face
/// construction and the stitch.
pub fn sheet_of(
    k: &mut Kernel,
    surface: Surface,
    u_cuts: &[f64],
    v_cuts: &[f64],
    tolerance: f64,
) -> Result<(Brep, Vec<(FaceId, Extent2d)>)> {
    let bx = surface.natural_uv_domain_with_nurb(k)?;
    let inside = |cuts: &[f64], lo: f64, hi: f64| {
        cuts.iter().all(|&c| lo < c && c < hi)
            && cuts.windows(2).all(|w| matches!(w, [a, b] if a < b))
    };
    if !inside(u_cuts, bx.min().x, bx.max().x) || !inside(v_cuts, bx.min().y, bx.max().y) {
        return Err(SolidError::invalid_input(
            OP_SHEET_OF,
            "cuts not increasing inside the surface's box",
        ));
    }
    let mut columns = Vec::new();
    let mut rest = surface;
    for &u in u_cuts {
        let (left, right) = rest.split_at(k, u, SurfParamType::U)?;
        columns.push(left);
        rest = right;
    }
    columns.push(rest);
    let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    b.set_tolerance(tolerance);
    let mut made = Vec::new();
    let mut place = |k: &mut Kernel, b: &mut Brep, s: Surface| -> Result<()> {
        let bx = s.natural_uv_domain_with_nurb(k)?;
        made.push((face_on(k, b, s, &bx)?, bx));
        Ok(())
    };
    for column in columns {
        let mut rest = column;
        for &v in v_cuts {
            let (low, high) = rest.split_at(k, v, SurfParamType::V)?;
            place(k, &mut b, low)?;
            rest = high;
        }
        place(k, &mut b, rest)?;
    }
    b.refresh_cached_topology();
    if made.len() > 1 {
        stitch_faces(k, &mut b, tolerance, None, false)?;
        b.refresh_cached_topology();
    }
    Ok((b, made))
}
