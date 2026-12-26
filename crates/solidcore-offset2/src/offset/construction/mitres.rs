// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction::mitres` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset1::offset::construction::mitres::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

use std::collections::{BTreeMap, BTreeSet};

use solidcore_kernel::curve::curve::{Curve, CurveKind};
use solidcore_kernel::curve::ellipse::{Ellipse, EllipseOptions};
use solidcore_kernel::curve::line::Line;
use solidcore_kernel::error::offset::OffsetFailure;
use solidcore_kernel::error::{
    ErrorKind, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT,
};
use solidcore_kernel::geom::extent1d::Extent1d;
use solidcore_kernel::geom::extent2d::Extent2d;
use solidcore_kernel::geom::geom_utility::p2::ContinuityType;
use solidcore_kernel::geom::global_solver::{SolutionRequested, SolverOperation};
use solidcore_kernel::geom::vector2d::Point2;
use solidcore_kernel::geom::vector3d::{Point3, Vec3};
use solidcore_kernel::kernel::Kernel;
use solidcore_kernel::math::{EFF_ZERO_SQRT, PI};
use solidcore_kernel::nurbs::crv_adv::p1::CurveEnd;
use solidcore_kernel::nurbs::knots::Side;
use solidcore_kernel::offset::construction::sheets::SheetClass;
use solidcore_kernel::surface::surface::p2::{Surface, SurfaceKind};
use solidcore_kernel::surface::surface::p4::NoObject;
use solidcore_kernel::topology::brep::p1 as bp1;
use solidcore_kernel::topology::{
    edge, edgeuse::p1 as eu1, loopuse, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId,
};

use self::edges::{
    build_step_wall_surface, classify_edge_pair, edgeuse_vertices, expected_edge_midpoint,
    expected_edge_point, is_lamina_edge, offset_edge_curve, orient_trimmed_curve,
    select_curve_for_endpoints, sharp_edge_tangent_line, sharp_mitre_curves,
    trim_curve_between_points, StepWallSurface,
};
use self::sheets::{build_offset_sheets, PreparedSheet, SheetPlan};
use self::vertices::solve_vertex_mitre;

pub(crate) use self::verify::{ClosednessDefect, ClosednessReport};

/// The operation S2's own failures name (the joined sheet offset names a lamina corner's cause
/// by it too).
pub const OP: &str = "offset::construction::mitres";

pub fn failed(reason: OffsetFailure) -> SolidError {
    Failure::new(OP, reason).with_status(SM_ERR).into_error()
}

/// Extends exact analytic [`CurveKind::Line`] segments by `reach` at both ends and promotes
/// partial circular arcs to full `0..360°` circles so candidate curves reach shifted corner
/// vertices prior to [`select_curve_for_endpoints`] and [`trim_curve_between_points`].
pub fn extend_offset_candidate(
    k: &Kernel,
    curve: &Curve,
    ivl: Extent1d,
    reach: f64,
) -> Result<(Curve, Extent1d)> {
    match curve.kind() {
        CurveKind::Line(_) => {
            let p0 = curve.evaluate_point(k, ivl.min())?;
            let p1 = curve.evaluate_point(k, ivl.max())?;
            if let Ok(dir) = (p1 - p0).unitize() {
                let ext = Curve::from(Line::from_points(p0 - dir * reach, p1 + dir * reach, 3));
                let ext_ivl = ext.natural_interval();
                return Ok((ext, ext_ivl));
            }
            Ok((curve.clone(), ivl))
        }
        CurveKind::Ellipse(ell)
            if ell.is_circle_class() && ivl.length() < 360.0 - EFF_ZERO_SQRT =>
        {
            let full = Curve::from(Ellipse::new_circle(
                k,
                ell.position().origin(),
                ell.position().x_axis(),
                ell.position().y_axis(),
                Extent1d::from_min_max(0.0, 360.0),
                ell.radius_x,
                &EllipseOptions::default(),
            )?);
            let full_ivl = full.natural_interval();
            Ok((full, full_ivl))
        }
        _ => Ok((curve.clone(), ivl)),
    }
}

/// A step wall's rail, `curve` over `ivl`, reaching `reach` past each end so it reaches the
/// mitre vertices it is trimmed to (taken as S2 solved them, never solved again here):
/// [`extend_offset_candidate`]'s lines and circles, and an open B-spline rail (a curved face's
/// free edge, #32027) that runs over its whole curve, continued along its end tangents (G1).
/// The sheet the rail lies on is extended ruled, along the same tangents where the rail
/// crosses its domain's edge, so the continued rail runs on into the extension where the mitre
/// meets it. A rail over part of its curve (the curve goes on past the edge, not along the
/// sheet) or a closed one (ends within `tol`) is left as it is; so is one whose extension the
/// B-spline refuses. The closedness check reports a rail that then falls short of its vertex,
/// and the joined offset says so; a cancellation stops.
///
/// # Errors
///
/// Those of [`extend_offset_candidate`] and of evaluating the rail.
pub fn extend_step_rail(
    k: &Kernel,
    curve: &Curve,
    ivl: Extent1d,
    reach: f64,
    tol: f64,
) -> Result<(Curve, Extent1d)> {
    let CurveKind::BSpline(bsp) = curve.kind() else {
        return extend_offset_candidate(k, curve, ivl, reach);
    };
    let natural = curve.natural_interval();
    let slack = natural.length().abs() * 1e-9;
    let whole =
        (ivl.min() - natural.min()).abs() <= slack && (ivl.max() - natural.max()).abs() <= slack;
    let start = curve.evaluate_point(k, ivl.min())?;
    let end = curve.evaluate_point(k, ivl.max())?;
    let reaches = reach.is_finite() && reach > 0.0;
    if !(whole && reaches) || start.distance(end) <= tol {
        return Ok((curve.clone(), ivl));
    }
    let both = bsp
        .create_extended_curve_by_distance(reach, CurveEnd::Start, ContinuityType::G1)
        .and_then(|grown| match grown {
            Some(grown) => {
                grown.create_extended_curve_by_distance(reach, CurveEnd::End, ContinuityType::G1)
            }
            None => Ok(None),
        });
    match both {
        Ok(Some(grown)) => {
            let grown = Curve::from(grown);
            let grown_ivl = grown.natural_interval();
            Ok((grown, grown_ivl))
        }
        Err(e @ SolidError::Cancelled { .. }) => Err(e),
        Ok(None) | Err(_) => Ok((curve.clone(), ivl)),
    }
}

/// Union-Find over input vertices used when contracting `SheetClass::Spine` faces per side.
pub struct VertexUnion {
    parent: BTreeMap<VertexId, VertexId>,
}

impl VertexUnion {
    fn new() -> Self {
        Self {
            parent: BTreeMap::new(),
        }
    }

    fn find(&mut self, v: VertexId) -> VertexId {
        let mut cur = v;
        let mut steps = 0usize;
        while let Some(&p) = self.parent.get(&cur) {
            if p == cur || steps > 4096 {
                break;
            }
            cur = p;
            steps += 1;
        }
        if cur != v {
            self.parent.insert(v, cur);
        }
        cur
    }

    fn union(&mut self, a: VertexId, b: VertexId) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            if ra < rb {
                self.parent.insert(rb, ra);
            } else {
                self.parent.insert(ra, rb);
            }
        }
    }
}

pub fn uf_find(ufs: &mut BTreeMap<SheetSide, VertexUnion>, side: SheetSide, v: VertexId) -> VertexId {
    ufs.entry(side).or_insert_with(VertexUnion::new).find(v)
}

fn uf_union(ufs: &mut BTreeMap<SheetSide, VertexUnion>, side: SheetSide, a: VertexId, b: VertexId) {
    ufs.entry(side).or_insert_with(VertexUnion::new).union(a, b);
}

/// Registers displacement `d` in the vertex's side-specific tolerance-merged cluster list and
/// returns its cluster index.
pub fn register_disp_cluster(clusters: &mut Vec<f64>, d: f64, tol: f64) -> usize {
    for (idx, &rep) in clusters.iter().enumerate() {
        if (d - rep).abs() <= tol {
            return idx;
        }
    }
    let idx = clusters.len();
    clusters.push(d);
    idx
}

/// Finds the displacement cluster index matching `d` within `tol`, if any.
pub fn find_disp_cluster(clusters: &[f64], d: f64, tol: f64) -> Option<usize> {
    let mut best: Option<(f64, usize)> = None;
    for (idx, &rep) in clusters.iter().enumerate() {
        let gap = (d - rep).abs();
        if gap <= tol && best.is_none_or(|(bg, _)| gap < bg) {
            best = Some((gap, idx));
        }
    }
    best.map(|(_, idx)| idx)
}

/// Key identifying a vertex corner cluster in `Σ`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct CornerKey {
    pub vertex: VertexId,
    pub side: SheetSide,
    pub disp_cluster: Option<usize>,
}

/// Pending edgeuse binding for constructing sheet loops once vertices and curves are settled.
#[derive(Debug, Clone)]
pub struct PendingSharedEdge {
    pub mitre_id: MitreEdgeId,
    pub kind: MitreKind,
    pub sheet_a: SheetId,
    pub sheet_b: SheetId,
    pub v_start_key: CornerKey,
    pub v_end_key: CornerKey,
    pub expected_mid: Point3,
    pub expected_quarter: Point3,
    pub expected_tangent_line: Option<(Point3, Vec3)>,
    pub edge_tol: f64,
    pub candidates: Vec<(Curve, Extent1d)>,
}

/// Pending step wall connecting two rails (`sheet_a` and `sheet_b`) along an original edge.
#[derive(Debug, Clone)]
pub struct PendingStepWall {
    pub edge: EdgeId,
    pub sheet_a: SheetId,
    pub sheet_b: SheetId,
    pub d_a: f64,
    pub d_b: f64,
    pub rail_a_id: MitreEdgeId,
    pub rail_b_id: MitreEdgeId,
    pub rail_a_curve: Curve,
    pub rail_a_ivl: Extent1d,
    pub rail_a_mid: Point3,
    pub rail_a_tol: f64,
    pub rail_b_curve: Curve,
    pub rail_b_ivl: Extent1d,
    pub rail_b_mid: Point3,
    pub rail_b_tol: f64,
    pub va_start_key: CornerKey,
    pub va_end_key: CornerKey,
    pub vb_start_key: CornerKey,
    pub vb_end_key: CornerKey,
}

/// Contracts `SheetClass::Spine` faces per `(FaceId, SheetSide)`, extracting surviving
/// across-spine partner edgeuses, collapsed cross-section edgeuses, and per-side vertex unions.
pub struct SpineContraction {
    pub ufs: BTreeMap<SheetSide, VertexUnion>,
    pub across_partner: BTreeMap<(SheetSide, EdgeuseId), EdgeuseId>,
    pub collapsed_eus: BTreeSet<(SheetSide, EdgeuseId)>,
}

pub fn contract_spine_faces(brep: &Brep, plan: &SheetPlan) -> Result<SpineContraction> {
    let mut ufs: BTreeMap<SheetSide, VertexUnion> = BTreeMap::new();
    let mut across_partner: BTreeMap<(SheetSide, EdgeuseId), EdgeuseId> = BTreeMap::new();
    let mut collapsed_eus: BTreeSet<(SheetSide, EdgeuseId)> = BTreeSet::new();

    for &(spine_face, side) in &plan.spine_faces {
        let Some(fu) = solidcore_kernel::topology::face::p2::outer_faceuse(brep, spine_face)?
            .or(brep.face(spine_face)?.faceuse)
        else {
            continue;
        };
        let spine_axis = brep.face(spine_face)?.surface.as_ref().and_then(|s| {
            if let SurfaceKind::Cone(cone) = s.kind() {
                cone.rev.position.z_axis().unitize().ok()
            } else {
                None
            }
        });

        let mut surviving_rails: Vec<(EdgeuseId, FaceId)> = Vec::new();
        let loopuses = brep.faceuse(fu)?.loopuses.clone();
        for lu in loopuses {
            if !loopuse::is_edge_loopuse(brep, lu)? {
                continue;
            }
            for eu in eu1::loopuse_edgeuses(brep, lu)? {
                let Some(rad) = eu1::radial(brep, eu)? else {
                    continue;
                };
                let Some(other_face) = eu1::face(brep, rad)? else {
                    continue;
                };
                let (vs, ve) = edgeuse_vertices(brep, eu)?;
                let is_cross_section_arc = if plan.spine_faces.contains(&(other_face, side)) {
                    true
                } else if let Some(axis) = spine_axis {
                    let p0 = brep.vertex(vs)?.point;
                    let p1 = brep.vertex(ve)?.point;
                    let chord = p1 - p0;
                    let chord_len = chord.length();
                    chord_len > 1e-12 && chord.dot(axis).abs() < 0.1 * chord_len
                } else {
                    false
                };

                if is_cross_section_arc {
                    uf_union(&mut ufs, side, vs, ve);
                    collapsed_eus.insert((side, eu));
                    collapsed_eus.insert((side, rad));
                    if let Some(m) = eu1::mate(brep, rad)? {
                        collapsed_eus.insert((side, m));
                    }
                } else if other_face != spine_face {
                    surviving_rails.push((rad, other_face));
                }
            }
        }

        if surviving_rails.len() == 2 {
            if let (Some(&(rad_a, _)), Some(&(rad_b, _))) =
                (surviving_rails.first(), surviving_rails.get(1))
            {
                let (a0, a1) = edgeuse_vertices(brep, rad_a)?;
                let (b0, b1) = edgeuse_vertices(brep, rad_b)?;
                let pa0 = brep.vertex(a0)?.point;
                let pa1 = brep.vertex(a1)?.point;
                let pb0 = brep.vertex(b0)?.point;
                let pb1 = brep.vertex(b1)?.point;
                if pa0.distance(pb1) + pa1.distance(pb0) <= pa0.distance(pb0) + pa1.distance(pb1) {
                    uf_union(&mut ufs, side, a0, b1);
                    uf_union(&mut ufs, side, a1, b0);
                } else {
                    uf_union(&mut ufs, side, a0, b0);
                    uf_union(&mut ufs, side, a1, b1);
                }
                across_partner.insert((side, rad_a), rad_b);
                across_partner.insert((side, rad_b), rad_a);
            }
        }
    }

    Ok(SpineContraction {
        ufs,
        across_partner,
        collapsed_eus,
    })
}

pub type SheetSpliceAdj = BTreeMap<(SheetId, MitreVertexId), Vec<(MitreVertexId, OrientedEdge)>>;

pub fn add_sheet_splice(
    adj: &mut SheetSpliceAdj,
    sid: SheetId,
    from: MitreVertexId,
    to: MitreVertexId,
    oe: OrientedEdge,
) {
    let entries = adj.entry((sid, from)).or_default();
    if !entries.contains(&(to, oe)) {
        entries.push((to, oe));
    }
}

pub fn find_unique_splice_path(
    k: &Kernel,
    adj: &SheetSpliceAdj,
    sid: SheetId,
    start: MitreVertexId,
    goal: MitreVertexId,
) -> Result<Vec<OrientedEdge>> {
    const MAX_SPLICE_PATH_LEN: usize = 64;
    const MAX_SPLICE_SEARCH_STEPS: usize = 1024;

    if start == goal {
        return Ok(Vec::new());
    }

    let mut visited: BTreeSet<MitreVertexId> = BTreeSet::new();
    visited.insert(start);
    let mut stack: Vec<(MitreVertexId, usize)> = vec![(start, 0)];
    let mut current: Vec<OrientedEdge> = Vec::new();
    let mut found: Option<Vec<OrientedEdge>> = None;
    let mut steps: usize = 0;

    while let Some(&(u, ni)) = stack.last() {
        k.check_cancelled(OP)?;
        let neighbors = adj.get(&(sid, u)).map_or(&[][..], Vec::as_slice);
        if let Some(&(w, oe)) = neighbors.get(ni) {
            if let Some(top) = stack.last_mut() {
                top.1 += 1;
            }
            steps = steps.saturating_add(1);
            if steps > MAX_SPLICE_SEARCH_STEPS {
                return Err(failed(OffsetFailure::Defect {
                    why: "vertex-graph splice path search exceeded step budget",
                }));
            }
            if w == goal {
                if found.is_some() {
                    return Err(failed(OffsetFailure::Defect {
                        why: "ambiguous vertex-graph splice path in offset sheet loop",
                    }));
                }
                let mut path = current.clone();
                path.push(oe);
                found = Some(path);
            } else if !visited.contains(&w) && current.len() + 1 < MAX_SPLICE_PATH_LEN {
                visited.insert(w);
                current.push(oe);
                stack.push((w, 0));
            }
        } else {
            stack.pop();
            visited.remove(&u);
            current.pop();
        }
    }

    found.ok_or_else(|| {
        failed(OffsetFailure::Defect {
            why: "missing vertex-graph splice path in offset sheet loop",
        })
    })
}

pub fn step_wall_outward_reversed(
    k: &Kernel,
    wall_surf: &Surface,
    wall_dom: &Extent2d,
    ra_c: &Curve,
    ra_ivl: Extent1d,
    rb_c: &Curve,
    rb_ivl: Extent1d,
    tol: f64,
) -> Result<bool> {
    let ra_lo = ra_c.evaluate_point(k, ra_ivl.evaluate(0.45))?;
    let ra_hi = ra_c.evaluate_point(k, ra_ivl.evaluate(0.55))?;
    let ra_mid = ra_c.evaluate_point(k, ra_ivl.evaluate(0.5))?;
    let rb_mid = rb_c.evaluate_point(k, rb_ivl.evaluate(0.5))?;
    // The step wall's loop traverses `rail_a(Reversed)` then `r_start` toward `rail_b`,
    // so `e_along x e_into` gives the loop's coherent outward normal.
    let e_along = ra_lo - ra_hi;
    let e_into = rb_mid - ra_mid;
    let loop_outward_n = e_along.cross(e_into);
    let wall_mid = Point3::new(
        0.5 * (ra_mid.x + rb_mid.x),
        0.5 * (ra_mid.y + rb_mid.y),
        0.5 * (ra_mid.z + rb_mid.z),
    );
    let surf_nat_n = surface_normal_near(k, wall_surf, wall_dom, wall_mid, tol)?;
    Ok(surf_nat_n.dot(loop_outward_n) < 0.0)
}

/// The natural unit normal of `surf` at the point of `dom` nearest `p` (a plane's own normal).
pub fn surface_normal_near(
    k: &Kernel,
    surf: &Surface,
    dom: &Extent2d,
    p: Point3,
    tol: f64,
) -> Result<Vec3> {
    if let SurfaceKind::Plane(plane) = surf.kind() {
        let (_, n, _) = plane.is_planar();
        return n.unitize();
    }
    let sols = surf.global_point_solve::<NoObject>(
        k,
        None,
        dom,
        SolverOperation::Minimize,
        p,
        tol.max(1e-6),
        None,
        SolutionRequested::Single,
    )?;
    let sol = sols.as_slice().first().ok_or_else(|| {
        failed(OffsetFailure::Defect {
            why: "step-wall midpoint did not solve onto step-wall surface",
        })
    })?;
    let uv = Point2::new(sol.start.param(0)?, sol.start.param(1)?);
    surf.evaluate_normal(k, uv, Side::Right, Side::Right)?
        .unitize()
}

/// Whether two faces of the sheet `brep` meet across an edge Stage S2 classifies sharp for the
/// thicken from `0` to `distance` (tangency-labs/solidcraft#32027): the edges' fast sampled
/// test ([`edges::brep_turns_sharply`]) is a witness when it finds one, and an edge it passes
/// is classified as S2 classifies it ([`classify_edge_pair`], whose whole-edge tangency proof
/// catches a face that tilts between the samples) on the `distance` side's sheets. A sheet with
/// such an edge is one the joined sheet offset joins; one without offsets face by face.
///
/// # Errors
///
/// S1's refusals for the faces at `distance` (`Folds`, `NotCertified`, ...), kernel
/// cancellation and topology errors.
pub fn sheet_meets_sharply(
    k: &Kernel,
    brep: &mut Brep,
    distance: f64,
    options: &MitreOptions,
) -> Result<bool> {
    if edges::brep_turns_sharply(k, brep, options.tangency_tol_rad)? {
        return Ok(true);
    }
    // No edge two faces share (a single face): nothing to prove, and no sheets to build.
    let mut shared = false;
    for e in bp1::edges(brep, None)? {
        if edge::faces(brep, e, None)?.len() >= 2 {
            shared = true;
            break;
        }
    }
    if !shared {
        return Ok(false);
    }
    let tol = brep.tolerance();
    let spec = OffsetSpec::Thicken {
        d1: 0.0,
        d2: distance,
    };
    let plan = build_offset_sheets(k, brep, &spec, options)?;
    let side = if distance > 0.0 {
        SheetSide::Forward
    } else {
        SheetSide::Reversed
    };
    let mut seen = BTreeSet::new();
    for sheet_a in plan.sheets.iter().filter(|s| s.side == side) {
        k.check_cancelled(OP)?;
        for lu in brep.faceuse(sheet_a.source_faceuse)?.loopuses.clone() {
            if !loopuse::is_edge_loopuse(brep, lu)? {
                continue;
            }
            for eu_a in eu1::loopuse_edgeuses(brep, lu)? {
                let (Some(e), Some(eu_b)) = (eu1::edge(brep, eu_a)?, eu1::radial(brep, eu_a)?)
                else {
                    continue;
                };
                let Some(fb) = eu1::face(brep, eu_b)? else {
                    continue;
                };
                if fb == sheet_a.source_face || !seen.insert(e) {
                    continue;
                }
                let Some(sheet_b) = plan
                    .by_face
                    .get(&(fb, side))
                    .and_then(|id| plan.sheets.get(id.0))
                else {
                    continue;
                };
                let eu_b = if eu1::faceuse(brep, eu_b)? == Some(sheet_b.source_faceuse) {
                    eu_b
                } else {
                    eu1::mate(brep, eu_b)?.unwrap_or(eu_b)
                };
                let kind = classify_edge_pair(k, brep, eu_a, eu_b, sheet_a, sheet_b, tol, options)?;
                if matches!(kind, MitreKind::Sharp | MitreKind::AcrossSpine) {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}
