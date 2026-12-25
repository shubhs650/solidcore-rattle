// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::keep_features` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use super::cliff_overflow::SOLVER_EDGE;
use super::invalid;
use super::FilletObject;
use crate::blend::chamfer_side;
use crate::blend::fillet_cliff_overflow::{distance_to_surface, edge_curve, plane_of, Refusal};
use crate::blend::fillet_geom::p1::{FilletErrorType, FilletGeomType, FilletSurfaceStorage};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, KeepStop, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ids;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::tol::leans_within;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::knots::Side;
use crate::primitive::primitive_creation::p1::PrimitiveCreation;
use crate::query::api_queries::face_internal_point;
use crate::query::face::p1::point_on_face;
use crate::query::face::p2::{curve_on_classify_cached, CurveOnClassifyCache};
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::brep::p3::{
    delete_face, orient_trimmed_surfaces, with_kernel_callbacks, DeleteFaceOptions,
};
use crate::topology::brep::planar_section::face_planar_section_curves;
use crate::topology::face::p3::{IntersectObject, IntersectObjects};
use crate::topology::topology_traverser::Marks;
use crate::topology::{edge, edgeuse::p1 as eu1, face, loopuse, Brep, EdgeId, FaceId};

const OP: &str = "blend::fillet_executive::session::keep_features";

/// A face or edge the step reads lacks `input` ([`BlendFailure::OverflowInputMissing`], the
/// cause of the overflows' helpers, which read the same bodies): the faces and edges read are
/// the caller's body's and the sheet's alike, so the failure names no entity.
pub fn input_missing(input: OverflowInput) -> SolidError {
    SolidError::blend(OP, BlendFailure::OverflowInputMissing(input))
}

/// A missing thing the executive built ([`BlendFailure::Defect`] keeping the upstream `NER`
/// status `SM_ERR_NULL_POINTER`), `why` saying why it is always there.
pub fn null_defect(why: &'static str) -> SolidError {
    Failure::new(OP, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// A kept round that is not built, for `stop` ([`BlendFailure::KeptFeatureNotBuilt`]).
pub fn not_built(stop: KeepStop) -> SolidError {
    SolidError::blend(OP, BlendFailure::KeptFeatureNotBuilt(stop))
}

/// Why the session's intermediate body is there when features are kept.
pub const INTERMEDIATE: &str = "the session has no intermediate body when features in bands are \
     kept: the step runs on the fillet body the executive has just made, before the merge \
     takes it";

pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `kf_EdgeOnSurface`: whether the edge lies on `f`'s surface: its ends and three points
/// between within `tol`.
pub fn edge_on_surface(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    surface_body: &Brep,
    f: FaceId,
    tol: f64,
) -> Result<bool> {
    let curve = edge::curve(b, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
    let ivl = edge::interval(b, e)?;
    for i in 0..=4u32 {
        let p = curve.evaluate_point(k, ivl.evaluate(f64::from(i) / 4.0))?;
        if distance_to_surface(k, surface_body, f, p)? > tol {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `kf_EdgeAlong`: whether the edge lies along one of `curves`: its ends and three points
/// between within `tol`.
pub fn edge_along(k: &Kernel, b: &Brep, e: EdgeId, curves: &[Curve], tol: f64) -> Result<bool> {
    let curve = edge::curve(b, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
    let ivl = edge::interval(b, e)?;
    for c in curves {
        let mut on = true;
        for i in 0..=4u32 {
            let p = curve.evaluate_point(k, ivl.evaluate(f64::from(i) / 4.0))?;
            let dropped = c.drop_point(
                k,
                &c.natural_interval(),
                p,
                None,
                BIG_DOUBLE,
                None,
                SolverOperation::Minimize,
            )?;
            if !(dropped.success && dropped.distance <= tol) {
                on = false;
                break;
            }
        }
        if on {
            return Ok(true);
        }
    }
    Ok(false)
}

/// `kf_Creases`: the curves where the sheet face's surface meets the wall's: a planar wall
/// sections it exactly, any other wall meets it by the surface intersection over both faces'
/// domains (within `tol`), its touching points left out.
pub fn creases(
    k: &Kernel,
    sheet: &mut Brep,
    sheet_face: FaceId,
    wall_body: &Brep,
    wall: FaceId,
    tol: f64,
) -> Result<Vec<Curve>> {
    k.work_counters.add_keep_feature_crease();
    // Copies without an owner: the pieces are classified in both faces below, so the
    // intersection needs no trimmed cache of the faces.
    let mut sheet_surface = face::p2::surface(sheet, sheet_face)?
        .ok_or_else(|| input_missing(OverflowInput::FaceSurface))?
        .clone_for_evaluation()?;
    sheet_surface.set_owner(None);
    let mut wall_surface = face::p2::surface(wall_body, wall)?
        .ok_or_else(|| input_missing(OverflowInput::FaceSurface))?
        .clone_for_evaluation()?;
    wall_surface.set_owner(None);
    let sheet_domain = face::p2::uv_domain(sheet, sheet_face)?;
    if let Some(frame) = plane_of(k, &wall_surface)? {
        let section = face_planar_section_curves(
            k,
            sheet,
            sheet_face,
            &sheet_surface,
            &sheet_domain,
            frame.origin,
            frame.z,
            Some(tol),
            None,
        )?;
        return Ok(section.curves_3d);
    }
    let wall_domain = face::p2::uv_domain(wall_body, wall)?;
    let section = sheet_surface.global_surface_intersect(
        k,
        &sheet_domain,
        &wall_surface,
        &wall_domain,
        [true, true],
        Some(tol),
        None,
    )?;
    Ok(section
        .curves_3d
        .into_iter()
        .zip(section.curve_types)
        .filter(|(_, kind)| *kind != TsectCurveType::Touching)
        .map(|(curve, _)| curve)
        .collect())
}

/// `kf_PiecesInFace`: the pieces of `curve` that lie inside the face (its runs classified in
/// the face), as trimmed copies. Runs along the face's boundary, or outside it, are left out.
/// The classification runs on `cache`'s copy of `b`, made on first use: callers whose `b` does
/// not change between calls share one, so the body is copied once, not once per curve.
pub fn pieces_in_face(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    curve: &Curve,
    tol: f64,
    cache: &mut CurveOnClassifyCache,
) -> Result<Vec<Curve>> {
    let natural = curve.natural_interval();
    let curves = [curve.copy(k)?];
    let objects = IntersectObjects {
        b,
        other: b,
        side: false,
        curves_3d: &curves,
        uv1: &[],
        uv2: &[],
    };
    let mut class = CurveClassification::new(k);
    class.reset(
        k,
        &ResetOptions {
            curve: Some(IntersectObject::Curve(0)),
            interval: Some(natural),
            zone_tol_3d: tol,
            ..ResetOptions::default()
        },
    )?;
    curve_on_classify_cached(
        k, b, f, &objects, true, &mut class, true, false, true, cache,
    )?;
    let closed = curve.is_closed(k, &natural, tol)?;
    let mut out = Vec::new();
    for (j, interval) in class.intervals().iter().enumerate() {
        if interval.mid.point_class() != PointClassType::Face {
            continue;
        }
        let mut run = class.sub_interval(j)?;
        let a = curve.evaluate_point(k, run.min())?;
        let c = curve.evaluate_point(k, run.max())?;
        if (a - c).length() <= tol && !closed {
            continue;
        }
        let mut piece = curve.copy(k)?;
        if run != piece.natural_interval() {
            piece.trim(k, &mut run, TrimMode::Notify)?;
        }
        out.push(piece);
    }
    Ok(out)
}

/// The side of planar support face `support` (unit normal `normal`) a boss rises to: the side
/// its outward normal at the middle of the first edge of footprint `rim` points to. A boss's
/// rim edges are concave, so each wall leaves the support on its outward side.
///
/// # Errors
/// A [`BlendFailure::Defect`] (`SM_ERR_NULL_POINTER`) for an empty rim, or when no use of its
/// first edge bounds `support`; those of [`chamfer_side::outward`] on that use (the walls' uses
/// are not evaluated).
pub fn rising(k: &Kernel, b: &mut Brep, rim: &[EdgeId], support: FaceId, normal: Vec3) -> Result<Vec3> {
    let &first = rim
        .first()
        .ok_or_else(|| null_defect("a boss's rim is not empty: empty rims are skipped"))?;
    let t = b.edge(first)?.interval.evaluate(0.5);
    for u in b.edge(first)?.edgeuses.clone() {
        let face = match eu1::faceuse(b, u)? {
            Some(fu) => b.faceuse(fu)?.face,
            None => None,
        };
        if face == Some(support) {
            let (_, outward) = chamfer_side::outward(k, b, u, t)?;
            return Ok(if outward.dot(normal) >= 0.0 {
                normal
            } else {
                -normal
            });
        }
    }
    Err(null_defect(
        "a boss's rim edge is in an inner loop of the support face, so one of its uses bounds it",
    ))
}

/// `kf_Upright`'s grid: how far the face leans off upright to a plane square to `up`, the largest
/// sine of the angle by which a normal of it at a 5 x 5 grid over its domain is off square to
/// `up` (0 for a wall made of lines along `up`: a prism's side, a cylinder about `up`).
///
/// Not the fork's: the fork took the face as upright within the solvers' angular tolerance (half
/// a degree), at any height. A boss's walls are continued straight down along `up` as far as the
/// round lies below the footprint, so a wall leaning by `s` puts its continuation `depth s` off
/// the wall's own: half a degree is 8.7 mm a metre down. Upright now means within the length
/// tolerance over that depth ([`leans_within`]).
pub fn lean(k: &Kernel, b: &Brep, f: FaceId, up: Vec3) -> Result<f64> {
    let surface =
        face::p2::surface(b, f)?.ok_or_else(|| input_missing(OverflowInput::FaceSurface))?;
    let domain = face::p2::uv_domain(b, f)?;
    let size = domain.size();
    let min = domain.min();
    let mut most: f64 = 0.0;
    for i in 0..=4u32 {
        for j in 0..=4u32 {
            let uv = crate::math::Point2::new(
                min.x + size.x * f64::from(i) / 4.0,
                min.y + size.y * f64::from(j) / 4.0,
            );
            let normal = surface.evaluate_normal(k, uv, Side::Right, Side::Right)?;
            // (a normal that is no number is passed over, as the fork's test passes it)
            most = most.max(normal.dot(up).abs());
        }
    }
    Ok(most)
}

/// `kf_Feature`: a feature on a face a round rolls on: its footprint (an inner loop of the
/// face) and its walls.
#[allow(clippy::struct_excessive_bools)] // independent facts of the one feature
pub struct Feature {
    /// The face the footprint is an inner loop of.
    pub support: FaceId,
    /// Copies of the footprint's edges.
    pub rim_curves: Vec<Curve>,
    /// Its walls are continued from its footprint to the round: a boss's down to a round that
    /// takes material off, a cut's up to one that adds it (`fills`). Otherwise its own walls
    /// meet the round.
    pub continued: bool,
    /// It stands in the band of concave rounds, which add material over it: only their faces
    /// can reach it. Otherwise only the others can.
    pub fills: bool,
    /// A boss on a face that is not planar: its walls are not continued down (none in `walls`);
    /// its own walls are in `tilted_walls`.
    pub on_curved_face: bool,
    /// The faces carried to the round: its own walls in the target, or its continued walls in
    /// the sheet.
    pub walls: Vec<FaceId>,
    /// Where its walls meet the round.
    pub creases: Vec<Curve>,
    /// A boss whose walls are not upright: its own walls in the target, which the band
    /// reaches only where the round crosses one of them (nothing is continued from it).
    pub tilted_walls: Vec<FaceId>,
    /// A boss whose walls lean past the length tolerance over the depth they are continued but
    /// within the solvers' angular tolerance, the fork's test: where the band would refuse it as
    /// leaning, its walls are continued straight down as the fork continues them (`depth` times
    /// the lean off the walls' own continuation) rather than refused, until leaning walls are
    /// continued along their own lean.
    pub upright_by_angle: bool,
    /// A hole a concave round fills over: a point of the plane it opens in, and that plane's
    /// normal out of the body.
    pub opens: Option<(Point3, Vec3)>,
}

impl Feature {
    /// Not the fork's: whether the piece `piece` of a concave round's sheet lies where this
    /// feature stands: inside the pin (in `target`'s material), or straight over the hole (in its
    /// void just below the face it opens in). Read at a point inside the piece.
    pub fn covers(&self, k: &Kernel, target: &Brep, sheet: &mut Brep, piece: FaceId) -> Result<bool> {
        let edges = face::p4::edges(sheet, piece, None, false, None)?;
        let mut cut = false;
        for e in edges {
            if edge_along(k, sheet, e, &self.creases, target.tolerance() * 10.0)? {
                cut = true;
                break;
            }
        }
        if !cut {
            return Ok(false);
        }
        let mut p = face_internal_point(k, sheet, piece)?;
        if let Some((at, up)) = self.opens {
            p += up * ((at - p).dot(up) - UNDER_MOUTH * target.tolerance());
        }
        let inside = crate::blend::band_islands::in_material(k, target, &[p])?;
        Ok(inside.first() == Some(&Some(self.opens.is_none())))
    }
}

/// Not the fork's: how far under the face a hole opens in [`Feature::covers`] looks for its void,
/// in the body's tolerances: clear of the zone in which a point reads as on that face.
const UNDER_MOUTH: f64 = 100.0;

/// Not the fork's (#26006): the footprint of a boss on a curved face, whose walls are not
/// continued down.
pub struct Footprint<'a> {
    /// The body the boss stands on.
    pub target: &'a Brep,
    /// The face the footprint is an inner loop of.
    pub support: FaceId,
    /// Copies of the footprint's edges.
    pub rim_curves: &'a [Curve],
    /// Points along them, nine to a curve, their ends among them.
    pub rim_points: &'a [Point3],
}

impl Footprint<'_> {
    /// Whether `sheet_face` reaches the footprint: a point of its rim lies within `tol` of the
    /// face itself (its trimmed area, not its surface continued past its edges), or the face's
    /// rail on the support (an edge of it lying on the support's surface) meets the rim within
    /// `tol`. Run once the face's box meets the rim's.
    pub fn reached_by(
        &self,
        k: &Kernel,
        sheet: &mut Brep,
        sheet_face: FaceId,
        tol: f64,
    ) -> Result<bool> {
        for &p in self.rim_points {
            if point_on_face(k, sheet, sheet_face, p, tol)?.is_some() {
                return Ok(true);
            }
        }
        for e in face::p4::edges(sheet, sheet_face, None, false, None)? {
            if !edge_on_surface(k, sheet, e, self.target, self.support, tol)? {
                continue;
            }
            let rail = edge::curve(sheet, e)?
                .ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?
                .clone_for_evaluation()?;
            let rail_ivl = edge::interval(sheet, e)?;
            for rim in self.rim_curves {
                let crossings = rail.global_curve_intersect::<NoObject>(
                    k,
                    &rail_ivl,
                    rim,
                    &rim.natural_interval(),
                    tol,
                    &CurveIntersectOptions::default(),
                )?;
                if !crossings.as_slice().is_empty() {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }
}

/// Not the fork's (#22144): per sheet face, the faces its round rolls on. A round is the
/// sheet's faces joined by edges to a solver's own faces, and rolls on the faces that solver's
/// rails lie on (on every such solver's, where one round holds several). A round's faces are left
/// out where it holds no solver's own face, or a solver none of whose rails is known (no
/// constant-section geometry): what it rolls on is not known, so every feature may reach it,
/// as in the fork.
pub fn round_supports(
    sheet: &Brep,
    rounds: &[(Vec<FaceId>, Vec<FaceId>)],
) -> Result<BTreeMap<FaceId, Vec<FaceId>>> {
    let mut component: BTreeMap<FaceId, usize> = BTreeMap::new();
    let mut count = 0usize;
    for start in crate::topology::brep::p1::faces(sheet, None)? {
        if component.contains_key(&start) {
            continue;
        }
        component.insert(start, count);
        let mut front = vec![start];
        while let Some(f) = front.pop() {
            for e in face::p4::edges(sheet, f, None, false, None)? {
                for other in edge::faces(sheet, e, None)? {
                    if let std::collections::btree_map::Entry::Vacant(slot) = component.entry(other)
                    {
                        slot.insert(count);
                        front.push(other);
                    }
                }
            }
        }
        count += 1;
    }
    let mut rolls_on: BTreeMap<usize, Vec<FaceId>> = BTreeMap::new();
    let mut unknown: BTreeSet<usize> = BTreeSet::new();
    for (own, supports) in rounds {
        for f in own {
            let Some(&c) = component.get(f) else {
                continue;
            };
            if supports.is_empty() {
                unknown.insert(c);
                continue;
            }
            let on = rolls_on.entry(c).or_default();
            for &s in supports {
                if !on.contains(&s) {
                    on.push(s);
                }
            }
        }
    }
    Ok(component
        .into_iter()
        .filter(|(_, c)| !unknown.contains(c))
        .filter_map(|(f, c)| rolls_on.get(&c).map(|on| (f, on.clone())))
        .collect())
}

/// Not the fork's: the sheet's faces in the rounds that add material: those joined by edges to
/// the own faces of solvers whose edges are `concave`, and to no other solver's. `rounds` as
/// [`round_supports`] takes them.
pub fn filling_faces(
    sheet: &Brep,
    rounds: &[(Vec<FaceId>, Vec<FaceId>)],
    concave: &[bool],
) -> Result<BTreeSet<FaceId>> {
    let mut filling: BTreeSet<FaceId> = BTreeSet::new();
    if !concave.contains(&true) {
        return Ok(filling);
    }
    // the convex rounds' own faces last, so a round of both kinds is taken as before
    for adds in [true, false] {
        for ((own, _), _) in rounds.iter().zip(concave).filter(|(_, c)| **c == adds) {
            let mut front = own.clone();
            let mut seen: BTreeSet<FaceId> = own.iter().copied().collect();
            while let Some(f) = front.pop() {
                if adds {
                    filling.insert(f);
                } else {
                    filling.remove(&f);
                }
                for e in face::p4::edges(sheet, f, None, false, None)? {
                    for other in edge::faces(sheet, e, None)? {
                        if seen.insert(other) {
                            front.push(other);
                        }
                    }
                }
            }
        }
    }
    Ok(filling)
}

/// Not the fork's: within this angle (radians, half a degree, the solvers' angular tolerance) of
/// each other's normals two faces meet smoothly.
const SMOOTH: f64 = crate::math::PI / 360.0;

/// Not the fork's: whether a face of the feature meets its support smoothly somewhere along
/// `rim` (a pin with a rounded foot, a hole with a rounded mouth): its rim then tells neither a
/// boss from a cut nor which way its walls go.
pub fn smooth_rim(k: &Kernel, b: &mut Brep, rim: &[EdgeId]) -> Result<bool> {
    for &e in rim {
        if chamfer_side::wedge_at_middle(k, b, e)? <= SMOOTH {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Not the fork's: the most faces a boss inside a concave round's band has cut the round: a
/// small feature's. One of more is cut by the faces at its foot alone.
const MOST_FEATURE_FACES: usize = 64;

/// Not the fork's: every face of the feature standing on `support` whose faces at its foot are
/// `walls` (its sides and its top), or `walls` alone where it has more than
/// [`MOST_FEATURE_FACES`] or runs on into the rest of the body.
pub fn feature_faces(b: &Brep, support: FaceId, walls: &[FaceId]) -> Result<Vec<FaceId>> {
    let mut found = walls.to_vec();
    let mut next = 0;
    while let Some(&f) = found.get(next) {
        next += 1;
        for e in face::p4::edges(b, f, None, false, None)? {
            for other in edge::faces(b, e, None)? {
                if other != support && !found.contains(&other) {
                    found.push(other);
                }
            }
        }
        if found.len() > MOST_FEATURE_FACES {
            return Ok(walls.to_vec());
        }
    }
    Ok(found)
}

/// Whether `sheet_face` can reach a feature on `support`: its round rolls on `support`, or it is
/// in no solver's round ([`round_supports`]). A feature stands in a round's band only on a face
/// that round rolls on; a boss's walls continued down through the body meet the rounds of other
/// chains too, where no band of theirs is (#22144).
pub fn reaches(supports: &BTreeMap<FaceId, Vec<FaceId>>, sheet_face: FaceId, support: FaceId) -> bool {
    supports
        .get(&sheet_face)
        .is_none_or(|on| on.contains(&support))
}

/// Whether `sheet_face`'s round rolls on `wall`, a face of the target ([`round_supports`]).
/// A round is tangent to each face it rolls on along its rail and lies on the ball's side of
/// it: the two surfaces touch along the rail and cross nowhere in the band, so the round makes
/// no crease on such a wall. A cut whose wall the round rolls on (the far rim of a hole drilled
/// through a cylinder, the round on its near rim) is not in the band; intersecting the round
/// with that wall is the tangent surface intersection, whose whole result is the rail.
pub fn rolls_on(supports: &BTreeMap<FaceId, Vec<FaceId>>, sheet_face: FaceId, wall: FaceId) -> bool {
    supports
        .get(&sheet_face)
        .is_some_and(|on| on.contains(&wall))
}

/// The edit-notification reference of a new edge's curve in `b`.
fn curve_ref_of(serial: Option<u64>) -> impl Fn(EdgeId, i64) -> ObjectRef {
    move |e: EdgeId, kind: i64| ObjectRef {
        key: match serial {
            Some(s) => crate::topology::brep::p3::topology_ref(s, EntityRef::Edge(e)).key,
            None => loopuse::notify_ref(EntityRef::Edge(e)).key,
        },
        type_code: kind,
    }
}

/// `MergeCurvesOnSurface` of `curves` on the face: the new faces and the curves' edges.
pub fn merge_on_face(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    tol: f64,
    curves: &[Curve],
    through: Option<Surface>,
) -> Result<(Vec<FaceId>, Vec<EdgeId>)> {
    let mut owned = curves.to_vec();
    with_kernel_callbacks(k, b, |k, b, env| {
        let curve_ref = curve_ref_of(b.notify_serial());
        crate::topology::brep::p10::merge_curves_on_surface_through_surface(
            k, b, env, &curve_ref, f, tol, &mut owned, None, through,
        )
    })
}

/// A boss's walls continued down: `profile` (its footprint's rim curves, in halves) swept by
/// `distance` along `direction`, as faces of `sheet`; the new faces.
///
/// Not the fork's (#2404): the fork sweeps them in the sheet itself. The sweep ends by
/// stitching the body it builds in (`StitchAndOrient`, whose second pass runs at twenty
/// times the first while laminar edges are left), so there it also glued the sheet's own
/// edges to the walls': the round's rail to a wall's top edge, the footprint, where the rail
/// ran within that of it (a round leaving a 0.001 wide annulus of top round a boss, #2404).
/// When the band did not reach the boss, the walls were deleted and the rail with them. Here
/// the walls are swept in a body of their own, at the sheet's tolerance, so the sweep
/// stitches only them, and are copied into the sheet with the topology between them.
pub fn sweep_walls(
    k: &mut Kernel,
    sheet: &mut Brep,
    profile: Vec<Curve>,
    direction: Vec3,
    distance: f64,
) -> Result<Vec<FaceId>> {
    let mut walls = crate::topology::brep::p3::new_brep(
        k,
        crate::geom::tol::USE_DEFAULT,
        crate::geom::tol::USE_DEFAULT,
    )?;
    crate::topology::brep::p2::set_tolerance(k, &mut walls, sheet.tolerance(), false, true)?;
    let mut sweep = PrimitiveCreation::new(walls.infinite_region(), 0, true);
    sweep.create_linear_sweep(k, &mut walls, profile, direction, distance, false)?;
    let faces = crate::topology::brep::p1::faces(&walls, None)?;
    // the copy leaves the sheet open to editing as it was: it is edited on below
    let editing = sheet.editing_enabled();
    let copied =
        crate::blend::feature_executive::copy_faces_carrying(k, &mut walls, &faces, sheet, true);
    sheet.set_editing_enabled(editing);
    let (made, all) = copied?;
    if !all || made.len() != faces.len() {
        return Err(not_built(KeepStop::WallsNotAllCopied));
    }
    Ok(made)
}

/// `DeleteFace(face, TRUE)`.
pub fn delete(k: &mut Kernel, b: &mut Brep, f: FaceId) -> Result<()> {
    with_kernel_callbacks(k, b, |k, b, env| {
        let mut marks = Marks::default();
        delete_face(
            k,
            b,
            env,
            &mut marks,
            f,
            DeleteFaceOptions {
                delete_edges_vertices: true,
                ..DeleteFaceOptions::default()
            },
        )
    })
    .map(drop)
}

/// The face's domain from its trim curves (`CalculateUVDomainFromUVTrimCurves`, `SetUVDomain`).
pub fn domain_from_trims(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<()> {
    let found = face::p1::calculate_uv_domain_from_uv_trim_curves(k, b, f, true, false, false)?;
    face::p2::set_uv_domain(b, f, &found.domain)
}

/// The owner of each face's surface, edge's curve and edge use's UV trim curve in `b`, with
/// the producer key recorded for it.
pub type GeometryOwners = Vec<(EntityRef, Option<ObjectRef>, Option<ObjectRef>)>;

/// [`GeometryOwners`] of `b`.
pub fn geometry_owners(b: &Brep) -> Result<GeometryOwners> {
    let mut out = Vec::new();
    for f in b.faces().ids() {
        let owner = b.face(f)?.surface.as_ref().and_then(Surface::owner);
        let e = EntityRef::Face(f);
        out.push((e, owner, b.geometry_owner_key(e)));
    }
    for x in b.edges().ids() {
        let owner = b.edge(x)?.curve.as_ref().and_then(Curve::owner);
        let e = EntityRef::Edge(x);
        out.push((e, owner, b.geometry_owner_key(e)));
    }
    for eu in b.edgeuses().ids() {
        let owner = b.edgeuse(eu)?.uv_trim_curve.as_ref().and_then(Curve::owner);
        let e = EntityRef::Edgeuse(eu);
        out.push((e, owner, b.geometry_owner_key(e)));
    }
    Ok(out)
}

/// Gives the geometry of `b`'s entities that are still there the owners `built` recorded
/// (not in the fork, whose owners are pointers): the edits of a step that kept nothing (a
/// boss's walls swept into the sheet and deleted) rebind the sheet's geometry to the owners
/// its naming scheme gives (`kernel_named_edit`), which a target named the same way also
/// gives its own, and the merge refuses an owner two bodies resolve (#2370).
pub fn restore_geometry_owners(b: &mut Brep, built: &GeometryOwners) -> Result<()> {
    for &(e, owner, key) in built {
        match e {
            EntityRef::Face(f) => {
                let Ok(face) = b.face_mut(f) else { continue };
                let Some(surface) = face.surface.as_mut() else {
                    continue;
                };
                if surface.owner() == owner {
                    continue;
                }
                surface.set_owner(owner);
                b.set_geometry_owner_key(e, key);
                b.sync_face_surface_tolerance(f)?;
            }
            EntityRef::Edge(x) => {
                let Ok(edge) = b.edge_mut(x) else { continue };
                let Some(curve) = edge.curve.as_mut() else {
                    continue;
                };
                if curve.owner() == owner {
                    continue;
                }
                curve.set_owner(owner, None);
                b.set_geometry_owner_key(e, key);
            }
            EntityRef::Edgeuse(eu) => {
                let Ok(edgeuse) = b.edgeuse_mut(eu) else {
                    continue;
                };
                let Some(curve) = edgeuse.uv_trim_curve.as_mut() else {
                    continue;
                };
                if curve.owner() == owner {
                    continue;
                }
                curve.set_owner(owner, None);
                b.set_geometry_owner_key(e, key);
            }
            _ => {}
        }
    }
    Ok(())
}

/// What the refusals say.
pub const NOT_UPRIGHT: &str = "Fillet Error: a boss inside a round's band, kept, whose walls are not upright to a planar face it stands on (its walls continued are not built yet)";
pub const ON_CURVED_FACE: &str = "Fillet Error: a boss inside a round's band, kept, standing on a curved face (its walls continued down a curved face are not built yet)";
pub const NO_ROUND: &str = "Fillet Error: a kept boss's wall continued down meets no round";
pub const NOT_CLOSED: &str = "Fillet Error: a round kept round a feature does not close on the body (its rails and creases enclose no part of it)";
pub const NOT_SEWN: &str =
    "Fillet Error: a round kept round a feature does not sew into the body along its rails and creases";
