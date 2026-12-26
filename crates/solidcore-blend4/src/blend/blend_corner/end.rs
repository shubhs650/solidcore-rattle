// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The blend corner's End (the fork's `SmBlendCornerEnd.cpp`): the End at a smooth vertex,
//! the End's edges, and the refusal of a rail that runs past its side edge.
//!
//! Upstream: none. The fork's `source/SMLib/src/SmBlendCornerEnd.cpp`,
//! `source/SMLib/inc/SmBlendCorner.h` (tangency-labs/smlib `41a39ec`, `54a4ee7`, `63c7962`, smlib#124).
//!
//! | Rust                              | Fork                                      |
//! |-----------------------------------|-------------------------------------------|
//! | [`end_at_smooth_vertex`], [`continuing_edges`] | `SmBlendCorner::EndAtSmoothVertex` (its test, with every edge it finds: solidcore's) |
//! | [`calc_end_edge_geom`]            | `SmBlendCorner::CalcEndEdgeGeom` (before the base `CalcCornerEdgeGeom`) |
//! | `calc_end_cap_edges` (private)    | `SmBlendCorner::CalcEndCapEdges`          |
//! | `ball_touching_at` (private)      | `SmBlendCorner::BallTouchingAt` (54a4ee7 splits it out of 41a39ec's `RadiusReachingSideEdgeEnd`), G's surface continued exactly (#17780) and `on_g` tested to G's zone tolerance (#21938; not the fork's) |
//! | `radius_reaching_side_edge_end`, `max_ball_over_side_edge` (private) | `SmBlendCorner::RadiusReachingSideEdgeEnd`; interior peak when the side edge's far end lies back on G (#21938; not the fork's) |
//! | `refuse_end_past_side_edge` (private) | `SmBlendCorner::RefuseEndPastSideEdge` |
//! | `cap_end_whose_rail_misses_side_edge`, `MissedEnd`, `SweptEdgeContext`, `rail_edge_at` (private) | none (a rail that never reaches its side edge, which turns back short of it, ends the round run on past the vertex square to its centre line where the side edge is nearest the rail, with the smooth End's cap; at the vertex where the edge does not dip) |
//! | `blend_face_closes_at` (private) | none (a face of the blended edge closes to a point at the vertex, as a chamfer narrowing to nothing where its top edge runs tangent into a cone's circle: no End at a smooth vertex; the rail on that face crosses onto the face beyond, which meets the blend's other face there too, where the End is) |
//! | `side_edgeuse_at_vertex` (private) | none (the side edge at the vertex of an End whose rail's end was last looked for past the side edge's far end) |
//! | `end_rail_on_rolled_edge_end` (private) | none (#24374: a rail rolled onto a sharp edge ends where that edge ends on the end face; asked before `RefuseEndOverflowingSideEdge` too) |
//! | `blend_runs_out_past_vertex` (private) | none (a round run on past a smooth vertex keeps going past its side edge's end) |
//! | [`describe_end_past_side_edge`]   | `SmBlendCorner::DescribeEndPastSideEdge`  |
//! | `refuse_end_overflowing_side_edge` (private), [`describe_end_overflowing_side_edge`] | `SmBlendCorner::RefuseEndOverflowingSideEdge` (54a4ee7, 63c7962) |
//! | [`side_edgeuse_across_seam_vertex`] | `sm_SideEdgeuseAcrossSeamVertex` (`SmBlendCorner.cpp`, 63c7962) |
//! | [`side_edge_chain_to`]            | `SmBlendCorner::SideEdgeChainTo` (63c7962) |
//! | [`fit_of_end_past_side_edges`]    | `SmBlendCorner::FitOfEndPastSideEdges`    |
//! | [`create_end_cap_patch`]          | `SmBlendCorner::CreateEndPatchOfEnd`'s `SM_BEND_AT_SMOOTH` branch |
//! | [`end_awaits_rollover`], [`end_can_await_rollover`], [`end_past_tangent_edge`], `end_rolls_over`, `ends_in_tangent_edge` (private) | none (#2406: the End's rail rolls over a tangent edge first) |
//! | [`side_edgeuse_across_rolled_edge`] | none (solidcore-native tangent rollover: a rail rolled over a tangent edge the whole length ends on the next side edge) |
//! | `rail_rolls_on_past_side_edge` (private) | none (#15767: a rail past a side edge's end that rolls on over a smooth edge there) |
//! | `end_section_rolls_over` (private) | none (#15767: the roll-over lies wholly before the end face) |
//! | [`place_rolled_rail_end`]         | none (#2406: a rail end not reached on the End's plane before the rollover) |
//! | `side_edge_in_cap` (private)      | none (#2406: a cap edge along a side edge in the cap's plane) |
//! | [`EndEdges`], `end_face_runs_on_past_side_edge`, `rail_face` (private) | none: an end face running on tangentially past the side edge is the global merge's, not refused |
//! | `classify_rail_end` (private), `rail_end_on_surfaces` (crate) | none (an End's rail end off its side face at the face's zone solved on the faces, and classified there) |
//! | `run_on_leaves_the_part` (private) | none (#2656: a blend run on past a smooth vertex that runs out of the part ends on the end face, not capped) |
//! | `depth_under_edge_continued` (private) | none (a bend at the smooth vertex that takes the continuing edge to the far side of the blended edge continued: the part stands across the blend run on, which is capped) |
//! | `runs_on_across_seam` (private), [`RUNS_ON_ACROSS_SEAM`] | none (#2864: a round does not end at a seam's vertex; a variable round's End there is refused, every other blend runs on across it) |
//! | [`largest_ball_ending_on_end_face`], [`describe_end_passing_over_end_face`], `ball_touching_on` (crate) | none (SolidCraft #19454: an End on its end face whose contact line passes over that face, which falls away under the round, is refused naming the largest ball whose rail still ends on it; asked only after the End failed) |
//!
//! Deviations: the fork's `NoteError(SM_FILERR_NO_ROOM, ...)` and `NoteFitRadius` before
//! `SM_ERR` are returned ([`EndRefusal`]) for the executive's caller to note, which then
//! returns `SM_ERR`. Solvers come through [`SweptSolvers`]. The bisection runs at most
//! 100 steps and the golden section 200, as the fork's; the side edge's chain at most
//! [`SIDE_EDGE_CHAIN_STEPS`] (the fork's 64) and `CalcRailIntEdgeuse`'s continuation along
//! it the same (the fork's recursion there has no bound). No recursion (WR-697).
pub(crate) use ::solidcore_blend1::blend::blend_corner::end::*;
pub(crate) use ::solidcore_blend2::blend::blend_corner::end::*;
pub(crate) use ::solidcore_blend3::blend::blend_corner::end::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::swept::SweptSolvers;
use super::{
    bad_input, bad_input_with, bad_setup, edge_use_without_edge, edge_use_without_face,
    edge_without_curve, face_without_surface, missing_defect, solver_input, unbuildable,
    unbuildable_with,
};
use crate::blend::fillet_cliff_overflow::distance_to_surface;
use crate::blend::fillet_corner::p3::CornerPatchEnv;
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_corner::topology::new_corner_vertex;
use crate::blend::fillet_corner::topology::same_convexity_edges_round_vertex;
use crate::blend::fillet_corner::topology::{
    check_tangential_edgeuse_at_vertex, find_side_edgeuse, same_convexity_edges,
};
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p2::{srf_srf_intersection, SrfSrfOptions};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolver, OffsetSurfaceSlot};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerShape, CornerStep, FilletSetUp, SolverFailure,
};
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::c_general;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::zone_tol3d;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, FaceCaches};
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// The solver's edge use `index` (0 or 1); [`SolverFailure::SolverEdgeUseMissing`] without
/// it.
fn solver_edgeuse(fs: &FilletSolver, index: usize) -> Result<EdgeuseId> {
    fs.edgeuse(index)?
        .ok_or_else(|| solver_input(OP, SolverFailure::SolverEdgeUseMissing { index }, None))
}

/// The solver's offset surface `index` (0 or 1); [`FilletSetUp::SolverOffsetSurface`]
/// without it.
fn solver_surface(fs: &FilletSolver, index: usize) -> Result<&OffsetSurfaceSlot> {
    fs.surface(index)?
        .ok_or_else(|| bad_setup(OP, FilletSetUp::SolverOffsetSurface, None))
}

/// The fork's `SmBlendCorner::BallTouchingAt` (54a4ee7; 41a39ec's
/// `RadiusReachingSideEdgeEnd` body): the ball touching the fillet's side face F at its
/// point `p` (F the solver's face that the side edge of `side_eu` bounds) and the fillet's
/// other face G (`other_face`): its radius rho, the root of `dist(p + rho n_F, G) - rho`
/// (its centre `p` offset along F's normal the way the solver offsets F), by bisection on
/// `(0, r]`, r the fillet's radius. Returns `(on_g, within, rho)`: `on_g` where `p` lies on
/// G (rho 0); `within` where the root lies below r (else rho is r).
///
/// Not the fork's (#17780): G is G's surface continued as far as it continues exactly
/// ([`distance_to_surface`]: a plane whole, a cylinder, cone, sphere or torus continued as
/// itself), the surface the solver offsets, not G's surface over its face's own domain. The
/// ball touching F at P, past the corner's vertex, touches G's surface beyond the face's
/// end: dropped on the face's own domain, the centre's foot stopped at the domain's side
/// (the vertex), so the ball came out larger than the round's and a rail that does run past
/// P was found not to.
///
/// # Errors
/// `SM_ERR` when no solver face is F, or a point does not drop on F or G;
/// `SM_ERR_NULL_POINTER` without solver, offset surface or G's surface; those of the drops
/// and the normal.
fn ball_touching_at(
    k: &Kernel,
    target: &Brep,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    side_eu: EdgeuseId,
    other_face: FaceId,
    p: Point3,
) -> Result<(bool, bool, f64)> {
    let fs = solvers.solver_of_edgeuse(fil_eu)?;
    ball_touching_with(k, target, fs, side_eu, other_face, p, None)
}

/// [`ball_touching_at`] for the solver `fs`: the ball touching F (the solver's face that
/// the side edge of `side_eu` bounds) at its point `p` and the solver's other face G
/// (`other_face`), its radius looked for on `(0, cap]`, `cap` the solver's radius where
/// `None`. Returns `(on_g, within, rho)` as [`ball_touching_at`] does, `rho` being `cap`
/// where the root lies past it.
///
/// # Errors
/// As [`ball_touching_at`].
pub fn ball_touching_with(
    k: &Kernel,
    target: &Brep,
    fs: &FilletSolver,
    side_eu: EdgeuseId,
    other_face: FaceId,
    p: Point3,
    cap: Option<f64>,
) -> Result<(bool, bool, f64)> {
    let side_faces = [face_of(target, side_eu)?, radial_face(target, side_eu)?];
    let mut f_index = 2;
    for ii in 0..2 {
        let eu = solver_edgeuse(fs, ii)?;
        let face = face_of(target, eu)?;
        if face != other_face && side_faces.contains(&face) {
            f_index = ii;
        }
    }
    if f_index > 1 {
        return Err(unbuildable(OP, CornerStep::SideEdgeOffSolverFaces));
    }
    ball_touching_on(k, target, fs, f_index, other_face, p, cap)
}

/// [`ball_touching_with`] where F is the solver's side `f_index` (0 or 1): the ball touching
/// that side's surface at its point `p` and the solver's other face G (`other_face`).
///
/// # Errors
/// As [`ball_touching_at`], but for the side, which is given.
pub fn ball_touching_on(
    k: &Kernel,
    target: &Brep,
    fs: &FilletSolver,
    f_index: usize,
    other_face: FaceId,
    p: Point3,
    cap: Option<f64>,
) -> Result<(bool, bool, f64)> {
    let offset_f = &solver_surface(fs, f_index)?.surface;
    let f = offset_f.base_surface();
    let radius = cap.unwrap_or_else(|| offset_f.offset_distance().abs());
    let sign = if offset_f.offset_distance() < 0.0 {
        -1.0
    } else {
        1.0
    };
    let dropped = f.drop_point::<NoObject>(
        k,
        p,
        &f.natural_uv_domain_with_nurb(k)?,
        &DropPointOptions::default(),
    )?;
    if !dropped.success {
        return Err(unbuildable(OP, CornerStep::EndPointOffBaseSurface));
    }
    let normal = f.evaluate_normal(k, dropped.result_uv, Side::Left, Side::Left)?;
    let distance = |rho: f64| -> Result<f64> {
        let centre = p + normal * (sign * rho);
        let gap = distance_to_surface(k, target, other_face, centre)?;
        if gap >= BIG_DOUBLE {
            return Err(unbuildable(OP, CornerStep::EndCentreOffOtherFace));
        }
        Ok(gap - rho)
    };
    // Not upstream (T-7073): a chamfer held at every station is judged by the setback its ball
    // holds where it touches F at `p` and G, against the setback asked (or the cap, scaled from
    // the solver's offsets to the setback), not by its radius against the offset its solver
    // was last set to; the size returned is that setback
    if let Some([d, d2]) = fs.station_setbacks() {
        if d == d2 && offset_f.offset_distance() != 0.0 {
            let limit = cap.map_or(d, |c| d * c / offset_f.offset_distance().abs());
            let on_g_tol =
                zone_tol3d(k, target.face(other_face)?.tolerance).max(target.tolerance());
            let on_g = distance(0.0)? <= on_g_tol;
            if on_g {
                return Ok((true, false, 0.0));
            }
            // the ball touching G: grown until it meets it, up to twenty setbacks
            let reach = 20.0 * d;
            if distance(reach)? > 0.0 {
                return Ok((false, false, f64::INFINITY));
            }
            let (mut lo, mut hi) = (0.0, reach);
            let mut it = 0;
            while it < 100 && hi - lo > EFF_ZERO * (1.0 + reach) {
                let mid = 0.5 * (lo + hi);
                if distance(mid)? > 0.0 {
                    lo = mid;
                } else {
                    hi = mid;
                }
                it += 1;
            }
            let rho = 0.5 * (lo + hi);
            // its foot on G: from its centre down G's distance gradient
            let centre = p + normal * (sign * rho);
            let h = 1e-6 * (1.0 + rho);
            let mut grad = Vec3::ZERO;
            for (axis, e) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                let plus = distance_to_surface(k, target, other_face, centre + e * h)?;
                let minus = distance_to_surface(k, target, other_face, centre - e * h)?;
                let slope = (plus - minus) / (2.0 * h);
                match axis {
                    0 => grad.x = slope,
                    1 => grad.y = slope,
                    _ => grad.z = slope,
                }
            }
            let Ok(grad) = grad.unitize() else {
                return Ok((false, false, f64::INFINITY));
            };
            let foot = centre - grad * rho;
            let c = p.distance(foot) / (2.0 * rho);
            let s2 = 1.0 - c * c;
            if !(rho > 0.0 && c > 0.0 && s2 > 0.0) {
                return Ok((false, false, f64::INFINITY));
            }
            let held = rho * c / s2.sqrt();
            return Ok((false, held < limit, held));
        }
    }
    let mut lo = 0.0;
    let mut hi = radius;
    let at_lo = distance(lo)?;
    let at_hi = distance(hi)?;
    let on_g_tol = zone_tol3d(k, target.face(other_face)?.tolerance).max(target.tolerance());
    let on_g = at_lo <= on_g_tol;
    let within = at_hi < 0.0;
    let mut rho = if on_g { 0.0 } else { radius };
    if on_g || !within {
        return Ok((on_g, within, rho));
    }
    let mut it = 0;
    while it < 100 && hi - lo > EFF_ZERO * (1.0 + radius) {
        let mid = 0.5 * (lo + hi);
        if distance(mid)? > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
        it += 1;
    }
    rho = 0.5 * (lo + hi);
    Ok((on_g, within, rho))
}

/// Not the fork's (#21938): when both ends of a side edge lie on G (`other_face`), the ball
/// radius `rho(t)` touching F along the side edge and G is 0 at both ends and rises to an
/// interior maximum. Where every point along the side edge has a ball smaller than the
/// round's radius (`within` or `on_g`), the round's rail misses the side edge completely,
/// and the largest ball along the edge (less the open margin) is the largest radius whose
/// rail still reaches it. Returns `Ok(None)` if any probe reaches the round's radius (the
/// rail does not pass over the edge) or if no positive ball is found along the edge; when
/// the margin exhausts the peak (`most <= margin`), returns `Ok(Some(0.0))` so the
/// rail-miss verdict is preserved as `NoRoom` with no fitting radius.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without solver, side edge or curve; those of the evaluations and
/// [`ball_touching_with`].
fn max_ball_over_side_edge(
    k: &Kernel,
    target: &Brep,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    side_eu: EdgeuseId,
    other_face: FaceId,
) -> Result<Option<f64>> {
    let fs = solvers.solver_of_edgeuse(fil_eu)?;
    let side_edge = edge_of(target, side_eu)?;
    let curve = curve_of(target, side_edge)?;
    let ivl = edge::interval(target, side_edge)?;
    let probe = |t: f64| -> Result<Option<f64>> {
        let p = curve.evaluate_point(k, t)?;
        let (on_g, within, rho) = ball_touching_with(k, target, fs, side_eu, other_face, p, None)?;
        Ok(if on_g {
            Some(0.0)
        } else if within {
            Some(rho)
        } else {
            None
        })
    };
    let mut best_i = 0_u32;
    let mut best_rho = 0.0_f64;
    for i in 1..SIDE_EDGE_BALL_SAMPLES {
        let t = ivl.evaluate(f64::from(i) / f64::from(SIDE_EDGE_BALL_SAMPLES));
        let Some(rho) = probe(t)? else {
            return Ok(None);
        };
        if rho > best_rho {
            best_rho = rho;
            best_i = i;
        }
    }
    if best_i == 0 || best_rho <= 0.0 {
        return Ok(None);
    }
    let gold = 0.5 * (5.0_f64.sqrt() - 1.0);
    let mut a =
        ivl.evaluate(f64::from(best_i.saturating_sub(1)) / f64::from(SIDE_EDGE_BALL_SAMPLES));
    let mut b = ivl.evaluate(f64::from(best_i + 1) / f64::from(SIDE_EDGE_BALL_SAMPLES));
    let mut c = b - gold * (b - a);
    let mut d = a + gold * (b - a);
    let (Some(mut at_c), Some(mut at_d)) = (probe(c)?, probe(d)?) else {
        return Ok(None);
    };
    let mut most = best_rho.max(at_c).max(at_d);
    let mut it = 0;
    while it < 200 && b - a > EFF_ZERO * (1.0 + ivl.length()) {
        if at_c >= at_d {
            b = d;
            d = c;
            at_d = at_c;
            c = b - gold * (b - a);
            let Some(rho) = probe(c)? else {
                return Ok(None);
            };
            at_c = rho;
        } else {
            a = c;
            c = d;
            at_c = at_d;
            d = a + gold * (b - a);
            let Some(rho) = probe(d)? else {
                return Ok(None);
            };
            at_d = rho;
        }
        most = most.max(at_c).max(at_d);
        it += 1;
    }
    let Some(mid_rho) = probe(0.5 * (a + b))? else {
        return Ok(None);
    };
    most = most.max(mid_rho);
    // FitMargin: a thousand of the blended edge's tolerances, matching open end-face fits
    let margin = match eu1::edge(target, fil_eu)? {
        Some(e) => 1000.0 * edge::tolerance(target, e)?,
        None => target.tolerance(),
    };
    let fit = (most - margin).max(0.0);
    Ok(Some(fit))
}

/// The fork's `SmBlendCorner::RadiusReachingSideEdgeEnd` (41a39ec, 54a4ee7): whether the
/// rail at the fillet's radius runs past the far end P of the side edge of `side_eu` (away
/// from the corner's vertex), and the radius at which the rail reaches P (0 when not).
///
/// Not the fork's (#21938): where P itself lies on the fillet's other face G (topologically
/// or within G's zone tolerance), the side edge starts and ends on G; the rail misses it
/// when the largest ball touching F along the side edge and G ([`max_ball_over_side_edge`])
/// stays below the round's radius, instead of treating P's floating-point distance to G as
/// a near-zero root.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without side edge or far vertex; those of `ball_touching_at`.
#[allow(clippy::too_many_arguments)]
fn radius_reaching_side_edge_end(
    k: &Kernel,
    target: &Brep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    side_eu: EdgeuseId,
    other_face: FaceId,
) -> Result<(bool, f64)> {
    let side_edge = edge_of(target, side_eu)?;
    let far = if edge::start_vertex(target, side_edge)? == corner.vertex {
        edge::end_vertex(target, side_edge)?
    } else {
        edge::start_vertex(target, side_edge)?
    }
    .ok_or_else(|| edge_without_vertex(side_edge))?;
    // A closed side edge has no separate far end.
    if Some(far) == corner.vertex {
        return Ok((false, 0.0));
    }
    let far_on_g = vertex::faces(target, far)?.contains(&other_face);
    let (on, within, fit) = if far_on_g {
        (true, false, 0.0)
    } else {
        ball_touching_at(
            k,
            target,
            solvers,
            fil_eu,
            side_eu,
            other_face,
            vertex::point(target, far)?,
        )?
    };
    if on {
        return match max_ball_over_side_edge(k, target, solvers, fil_eu, side_eu, other_face)? {
            Some(fit) => Ok((true, fit)),
            None => Ok((false, 0.0)),
        };
    }
    let past = within;
    Ok((past, if past { fit } else { 0.0 }))
}

/// Not the fork's (#15767): whether the cross-section of the round at its other rail's end
/// (`g_end`, the rail end on the fillet's other face G at the end face) has already rolled
/// over the tangent edge the rail on F (`rail_face`) runs on past: the ball of the round's
/// radius touching G at that point (its centre offset along G's normal as the solver offsets
/// G) touches F's surface off the face F. Only then does the whole roll-over lie before the
/// end face, so the rolled rail ends on the edge beyond (`rail_rolls_on_past_side_edge`) and
/// the fillet's pieces each keep four sides. Where that ball still touches F inside the
/// face, the section through the roll-over point square to the edge meets G past the end
/// face, the seam between the round's pieces crosses the end face and the piece rolled over
/// is three-sided, which the corner's pieces do not represent: the End is then refused as
/// one whose rail runs past its side edge.
///
/// `true` only where the roll-over is proven: G's rail end is solved, the solver's two
/// surfaces are G's and F's, both drops succeed and the foot lies off F. Anything that
/// proves nothing (an unsolved rail end, a solver whose faces are not G and F, a drop that
/// fails, or a failure of the test itself, [`proven_or_main`]) is `false`, and the End is
/// refused as on main, naming the radius at which the rail reaches the side edge's end.
///
/// `g_end` is `None` where G's rail end missed its own side edge too (a second miss on a
/// non-cliff End: its rail end was found on the side edge's line continued past the edge's
/// end, or not at all). That rail end is not a point of the round at the end face, so the
/// section through it proves nothing, and nothing proves the second miss rolls over either:
/// `false`, before any lookup, and the End is refused as before #20757.
///
/// # Errors
/// Those `SolidError::is_unported_or_cancelled` passes on (cancellation, unported callees,
/// unavailable face trims, a spent certificate budget) only.
#[allow(clippy::too_many_arguments)]
pub fn end_section_rolls_over(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    other_face: FaceId,
    rail_face: FaceId,
    g_end: Option<VertexId>,
) -> Result<bool> {
    let Some(g_end) = g_end else {
        return Ok(false);
    };
    proven_or_main(end_section_rolled_over_at(
        k, target, pseudo, solvers, fil_eu, other_face, rail_face, g_end,
    ))
}

/// The test of [`end_section_rolls_over`], `false` where it proves nothing.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without solver surface; those of the drops and the classification.
#[allow(clippy::too_many_arguments)]
fn end_section_rolled_over_at(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    other_face: FaceId,
    rail_face: FaceId,
    g_end: VertexId,
) -> Result<bool> {
    if !pseudo.fillet_vertex(g_end)?.is_processed() {
        return Ok(false);
    }
    let fs = solvers.solver_of_edgeuse(fil_eu)?;
    let mut g_index = 2;
    let mut f_index = 2;
    for ii in 0..2 {
        let face = face_of(target, solver_edgeuse(fs, ii)?)?;
        if face == other_face {
            g_index = ii;
        } else if face == rail_face {
            f_index = ii;
        }
    }
    if g_index > 1 || f_index > 1 {
        return Ok(false);
    }
    let offset_g = &solver_surface(fs, g_index)?.surface;
    let g = offset_g.base_surface();
    let sign = if offset_g.offset_distance() < 0.0 {
        -1.0
    } else {
        1.0
    };
    let p = pseudo.vertex_point(g_end)?;
    let on_g = g.drop_point::<NoObject>(
        k,
        p,
        &g.natural_uv_domain_with_nurb(k)?,
        &DropPointOptions::default(),
    )?;
    if !on_g.success {
        return Ok(false);
    }
    let normal = g.evaluate_normal(k, on_g.result_uv, Side::Left, Side::Left)?;
    let centre = p + normal * (sign * offset_g.offset_distance().abs());
    let f = solver_surface(fs, f_index)?.surface.base_surface();
    let on_f = f.drop_point::<NoObject>(
        k,
        centre,
        &f.natural_uv_domain_with_nurb(k)?,
        &DropPointOptions::default(),
    )?;
    if !on_f.success {
        return Ok(false);
    }
    let foot = f.evaluate_point(k, on_f.result_uv)?;
    let zone = zone_tol3d(k, target.face(rail_face)?.tolerance);
    let mut class = PointClassification::new(zone);
    point_3d_classify(
        k,
        target,
        rail_face,
        foot,
        zone,
        true,
        &mut class,
        Point3dClassifyOptions::default(),
    )?;
    Ok(class.point_class() != PointClassType::Face)
}

/// Not the fork's (#21936): where the End's blend runs on past the vertex (its rail past the
/// far end of its side edge, [`blend_runs_out_past_vertex`]) into the part rather than out of
/// it, the fork's refusal of a rail past its side edge's end
/// (`SmBlendCorner::RefuseEndPastSideEdge`). The side edge is followed along the rail's face F
/// across the vertices where F's next edge goes on from it smoothly (within the corner's
/// tangency tolerance), to its end P. Where F's edge leaving P is concave (F meets a face
/// standing over it there, as a slot's wall meets the slot's end wall), the rail past P runs
/// into the material behind that face: the blend run on cannot leave the part there, and
/// nothing else ends it. The fit is the ball touching F at P and the fillet's other face G
/// ([`ball_touching_at`]), the largest whose rail still reaches P (a chamfer's by the ball
/// whose chord it is). `None` where F's edge at P is not concave, the walk finds no single
/// next edge of F, P lies on G, or the blend's own ball does not reach P.
///
/// # Errors
/// Those of the topology walks, the convexity test and [`ball_touching_at`].
#[allow(clippy::too_many_arguments)]
fn run_on_into_the_part(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    side_eu: EdgeuseId,
    other_face: FaceId,
    rail_face: FaceId,
) -> Result<Option<EndRefusal>> {
    let Some(far) = side_edges_end_into_the_part(k, target, corner, side_eu, rail_face)? else {
        return Ok(None);
    };
    let (on_g, within, fit) = ball_touching_at(
        k,
        target,
        solvers,
        fil_eu,
        side_eu,
        other_face,
        vertex::point(target, far)?,
    )?;
    if on_g || !within {
        return Ok(None);
    }
    Ok(Some(EndRefusal {
        comment: describe_end_past_side_edge(fit),
        fit,
        edge: eu1::edge(target, fil_eu)?,
        reason: None,
    }))
}

/// Not the fork's (#21936): at an End on its end face whose blend runs on past the vertex
/// ([`blend_runs_out_past_vertex`]), the radius of the ball touching the rail's face F at the
/// end P of its side edges, where a rail on F past P would run into the part
/// ([`side_edges_end_into_the_part`]), and the fillet's other face G: the size at which the
/// rail reaches P, the bound [`run_on_into_the_part`] refuses past (a chamfer's by the ball
/// whose chord it is). F is the face the blended edge shares with the edge it runs on into
/// ([`continuing_edges`], without the run-out test). Looked for up to `cap`. With the blended
/// edge; `None` where any of that does not apply or the ball is larger than `cap`.
///
/// # Errors
/// Those of the topology walks, [`continuing_edges`] and the ball.
pub fn fit_of_end_into_the_part(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    cap: f64,
) -> Result<Option<(f64, EdgeId)>> {
    let on_end_face = corner
        .blend
        .is_some_and(super::BlendCorner::is_end_on_end_face);
    let (true, Some(&[fil_eu]), Some(all)) = (
        on_end_face,
        corner.solver_eus.as_deref(),
        corner.all_eus.as_deref(),
    ) else {
        return Ok(None);
    };
    if !blend_runs_out_past_vertex(k, target, corner)? {
        return Ok(None);
    }
    let vertex = corner_vertex(corner)?;
    let tol = rad_to_deg(corner.tangency_tol_radians);
    let continues = continuing_edges(k, target, vertex, fil_eu, all, tol, &[], true, false)?;
    let Some(&next) = continues.first() else {
        return Ok(None);
    };
    let fil_faces = [face_of(target, fil_eu)?, radial_face(target, fil_eu)?];
    let mut side = None;
    for eu in edge::edgeuses(target, next, None, None)? {
        if fil_faces.contains(&face_of(target, eu)?) {
            side = Some(eu);
        }
    }
    let Some(side_eu) = side else {
        return Ok(None);
    };
    let rail = face_of(target, side_eu)?;
    let other_face = if fil_faces[0] == rail {
        fil_faces[1]
    } else {
        fil_faces[0]
    };
    let Some(far) = side_edges_end_into_the_part(k, target, corner, side_eu, rail)? else {
        return Ok(None);
    };
    let fs = solvers.solver_of_edgeuse(fil_eu)?;
    let (on_g, within, fit) = ball_touching_with(
        k,
        target,
        fs,
        side_eu,
        other_face,
        vertex::point(target, far)?,
        Some(cap),
    )?;
    if on_g || !within {
        return Ok(None);
    }
    Ok(Some((fit, edge_of(target, fil_eu)?)))
}

/// The fork's `SmBlendCorner::RefuseEndOverflowingSideEdge` (54a4ee7, 63c7962): a concave
/// round's End of mixed convexity whose rail misses the side edge E of the other convexity
/// (the rail passes over it) is refused, naming the largest radius whose rail still ends
/// on E: the most, over E's pieces `side_eus` (E from the vertex on, continued across
/// seams' vertices), of the radius of the ball touching F on E that also touches G
/// (`ball_touching_at`), found by golden section over each piece's interval (at most 200
/// steps), less the part's own tolerance (the bound is open).
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without a piece, its edge or curve; those of the evaluations and
/// `ball_touching_at`.
#[allow(clippy::too_many_arguments)]
fn refuse_end_overflowing_side_edge(
    k: &Kernel,
    target: &Brep,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    side_eus: &[EdgeuseId],
    other_face: FaceId,
) -> Result<EndRefusal> {
    let mut most: f64 = 0.0;
    for &side_eu in side_eus {
        let side_edge = edge_of(target, side_eu)?;
        let curve = curve_of(target, side_edge)?;
        let ivl = edge::interval(target, side_edge)?;
        let rho = |t: f64| -> Result<f64> {
            let p = curve.evaluate_point(k, t)?;
            let (_, _, rho) = ball_touching_at(k, target, solvers, fil_eu, side_eu, other_face, p)?;
            Ok(rho)
        };
        let gold = 0.5 * (5.0_f64.sqrt() - 1.0);
        let mut a = ivl.min();
        let mut b = ivl.max();
        let mut c = b - gold * (b - a);
        let mut d = a + gold * (b - a);
        let mut at_c = rho(c)?;
        let mut at_d = rho(d)?;
        let mut it = 0;
        while it < 200 && b - a > EFF_ZERO * (1.0 + ivl.length()) {
            if at_c >= at_d {
                b = d;
                d = c;
                at_d = at_c;
                c = b - gold * (b - a);
                at_c = rho(c)?;
            } else {
                a = c;
                c = d;
                at_c = at_d;
                d = a + gold * (b - a);
                at_d = rho(d)?;
            }
            it += 1;
        }
        let piece_most = rho(0.5 * (a + b))?;
        most = most.max(piece_most);
    }
    // the margin under the open bound: the part's own tolerance (the input's)
    let fit = (most - target.tolerance()).max(0.0);
    Ok(EndRefusal {
        comment: describe_end_overflowing_side_edge(fit),
        fit,
        edge: eu1::edge(target, fil_eu)?,
        reason: Some(crate::blend::fillet_executive::NoRoomReason::EndOverflowsSideEdge),
    })
}

/// Not the fork's (SolidCraft #19454): why an End on its end face E was not built, asked
/// only after its vertices or its edges failed. Its rail on a face F of the blended edge
/// ends where it crosses E's surface, continued or as it is
/// (`FilletBrep::calc_rail_int_end_surface`). The ball of the round that touches F there
/// touches F on the curve C in which E's surface crosses F, which leaves the corner's vertex
/// along the blended edge's side: the side edge between F and E run on past the vertex. So
/// the rail of a round of radius r ends on E's surface only where a ball touching F on C,
/// and the round's other face G, has radius r. Where E falls away under the round (a ridge
/// between G and E, E the shallower), those balls stay small: the largest of them, over C
/// as far as it lies on F, is the largest round whose rail still ends on E. A larger round
/// passes over E whole, and no section of E ends it.
///
/// C is walked from the vertex in steps of a forty-eighth of the blended edge's length, at
/// most [`END_FACE_WALK_STEPS`], each point solved on both surfaces. A rail is judged only
/// where the walk comes to C's end on F: C leaves F across F's rim (the last point on F found
/// by bisection, and classified on the rim) or comes back onto the blended edge. Where the
/// ball at a point is the round's (its rail does end on E), the steps run out, or a solve
/// fails inside F, the walk has not seen all of C and its largest ball so far is no bound:
/// nothing is judged of that rail. The largest ball walked is refined by golden section over
/// the two steps about it, on points of F only. Between the points walked the ball is not
/// enclosed: a larger ball between two of them, away from the largest walked, is not seen,
/// which can only make the size named smaller than the largest that ends on E.
///
/// With `missed`, only a rail is judged for which the corner's vertices' own search, run
/// again here (the rail curve's crossings with that surface, `rail_crossing_nearest`), finds
/// no end on E's surface: that the round's rail misses E is then that search's finding, not
/// this walk's, and not a status another failure may have left.
///
/// `Some(largest)` of a constant round where a rail's largest ball is smaller than the round
/// and `margin` together (a round within `margin` of that ball ends on E only where its rail
/// does, so it is judged with the larger ones): the least over the rails judged. `None` where
/// nothing is judged: not an End on its end face, capped at a smooth vertex, a solver whose
/// offsets change along the blend or differ, or no rail judged whose balls all stay below
/// that.
///
/// Since it is asked only on the failure path, an End that builds is never refused by it.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without the solver's edge uses, surfaces or the faces' surfaces;
/// those of the topology walks, the classification and the evaluations. A solve that fails
/// ends its rail's walk.
#[allow(clippy::too_many_lines)] // one judgement: the lookups, the walk, the two refinements
pub fn largest_ball_ending_on_end_face(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    extended_surfaces: &std::collections::BTreeMap<FaceId, crate::surface::surface::Surface>,
    margin: f64,
    missed: bool,
) -> Result<Option<f64>> {
    if !corner
        .blend
        .is_some_and(super::BlendCorner::is_end_on_end_face)
        || corner.end_cap.is_some()
    {
        return Ok(None);
    }
    let (Some(vertex), Some(&fil_eu)) = (
        corner.filleted_vertex(),
        corner.solver_eus.as_deref().and_then(<[_]>::first),
    ) else {
        return Ok(None);
    };
    let Some(fil_edge) = eu1::edge(target, fil_eu)? else {
        return Ok(None);
    };
    let Some(edge_curve) = edge::curve(target, fil_edge)?.cloned() else {
        return Ok(None);
    };
    let start = vertex::point(target, vertex)?;
    // the blended edge: its length (a polygon of sixteen chords) and its way from the vertex
    let ivl = edge::interval(target, fil_edge)?;
    let mut length = 0.0;
    let mut previous = edge_curve.evaluate_point(k, ivl.min())?;
    let first = previous;
    for i in 1..=16 {
        let at = edge_curve.evaluate_point(k, ivl.evaluate(f64::from(i) / 16.0))?;
        length += at.distance(previous);
        previous = at;
    }
    if length <= 0.0 {
        return Ok(None);
    }
    let from_start = first.distance(start) <= previous.distance(start);
    let inward = edge_curve.evaluate_point(
        k,
        ivl.evaluate(if from_start { 1.0e-3 } else { 1.0 - 1.0e-3 }),
    )? - start;
    let step = length / 48.0;
    let tol = 1.0e-3 * target.tolerance();

    let mut fit: Option<f64> = None;
    for &fv in &corner.vertices {
        if pseudo.fillet_vertex(fv)?.fillet_vertex_type() != FilletVertexType::RailXExtendedEdgeuse
        {
            continue;
        }
        // the end rib at this rail end and its rail, its geometry and solver
        let mut rib = None;
        let mut rail = None;
        for e in vertex::edges(pseudo.brep(), fv, None)? {
            let edge_type = pseudo.fillet_edge(e)?.fillet_edge_type();
            if edge_type == FilletEdgeType::FilletXSideFace && rib.is_none() {
                rib = Some(e);
            } else if edge_type == FilletEdgeType::Rail && rail.is_none() {
                rail = Some(e);
            }
        }
        let Some(rib) = rib else {
            continue;
        };
        let geom = match eu1::primary_edgeuse(pseudo.brep(), rib)? {
            Some(eu) => pseudo.fillet_edgeuse(eu)?.fillet_geom(),
            None => None,
        };
        let Some(geom) = geom else {
            continue;
        };
        let Some(solver) = pseudo.geom(geom)?.fillet_solver() else {
            continue;
        };
        // a round: one fixed offset on both sides
        let Some(offsets) = solvers.constant_offsets(solver)? else {
            continue;
        };
        let side = pseudo.rail_index_of_vertex(geom, Some(fv))?;
        let other = usize::from(side == 0);
        // the rail index is 0 or 1
        let [o0, o1] = offsets;
        let (radius, other_radius) = if side == 0 { (o0, o1) } else { (o1, o0) };
        let (radius, other_radius) = (radius.abs(), other_radius.abs());
        if radius <= 0.0 || (radius - other_radius).abs() > EFF_ZERO * (1.0 + radius) {
            continue;
        }
        let fs = solvers.solver(solver)?;
        let f_face = face_of(target, solver_edgeuse(fs, side)?)?;
        let g_face = face_of(target, solver_edgeuse(fs, other)?)?;
        let Some(end_face) = pseudo.fillet_edge(rib)?.original_face() else {
            continue;
        };
        if end_face == f_face || end_face == g_face {
            continue;
        }
        let f = solver_surface(fs, side)?
            .surface
            .base_surface()
            .clone_for_evaluation()?;
        // E's surface as the rail's end is looked for on it: continued, or as it is
        let end_surface = match extended_surfaces.get(&end_face) {
            Some(extended) => extended.clone_for_evaluation()?,
            None => target
                .face(end_face)?
                .surface
                .as_ref()
                .ok_or_else(|| face_without_surface(OP, end_face))?
                .clone_for_evaluation()?,
        };
        if missed {
            // the corner's vertices' own search, run again: the rail curve's crossings with
            // E's surface. A rail it finds an end for on E is not judged, nor one without a
            // curve to search
            let Some(rail_curve) = rail.and_then(|e| pseudo.brep().edge(e).ok()?.curve.clone())
            else {
                continue;
            };
            let found = crate::blend::fillet_geom::p4::rail_crossing_nearest(
                k,
                &rail_curve,
                &end_surface,
                start,
                fs.this_approx_tol_3d(),
            )?;
            if found.is_some() {
                continue;
            }
        }
        let f_domain = f.natural_uv_domain_with_nurb(k)?;
        let e_domain = end_surface.natural_uv_domain_with_nurb(k)?;
        let zone = zone_tol3d(k, target.face(f_face)?.tolerance);

        // the point of C nearest `guess`, on F's surface, and C's direction there
        let on_both = |guess: Point3| -> Result<Option<(Point3, Vec3)>> {
            let mut p = guess;
            for _ in 0..END_FACE_SOLVE_STEPS {
                let on_f =
                    f.drop_point::<NoObject>(k, p, &f_domain, &DropPointOptions::default())?;
                let on_e = end_surface.drop_point::<NoObject>(
                    k,
                    p,
                    &e_domain,
                    &DropPointOptions::default(),
                )?;
                if !on_f.success || !on_e.success {
                    return Ok(None);
                }
                let a = f.evaluate_point(k, on_f.result_uv)?;
                let b = end_surface.evaluate_point(k, on_e.result_uv)?;
                let n_f = f.evaluate_normal(k, on_f.result_uv, Side::Left, Side::Left)?;
                let n_e = end_surface.evaluate_normal(k, on_e.result_uv, Side::Left, Side::Left)?;
                let along = n_f.cross(n_e);
                if a.distance(p) <= tol && b.distance(p) <= tol {
                    return Ok(Some((a, along)));
                }
                // the point of both tangent planes nearest p
                let c = n_f.dot(n_e);
                let det = 1.0 - c * c;
                if det <= EFF_ZERO {
                    return Ok(None);
                }
                let to_f = (a - p).dot(n_f);
                let to_e = (b - p).dot(n_e);
                p = p + n_f * ((to_f - c * to_e) / det) + n_e * ((to_e - c * to_f) / det);
            }
            Ok(None)
        };
        // where a point of F's surface lies on the face F: `None` off it, `Some(true)` on
        // its rim (an edge or a vertex of it), `Some(false)` inside it
        let on_f_face = |target: &mut Brep, p: Point3| -> Result<Option<bool>> {
            let mut class = PointClassification::new(zone);
            point_3d_classify(
                k,
                target,
                f_face,
                p,
                zone,
                true,
                &mut class,
                Point3dClassifyOptions::default(),
            )?;
            Ok(match class.point_class() {
                PointClassType::Face => Some(false),
                PointClassType::Edge | PointClassType::Edgeuse | PointClassType::Vertex => {
                    Some(true)
                }
                _ => None,
            })
        };
        // the ball touching F at a point of C and G, judged up to the round's and the margin
        let most_judged = radius + margin;
        let ball = |target: &Brep, p: Point3| -> Result<CrossingBall> {
            match ball_touching_on(k, target, fs, side, g_face, p, Some(most_judged)) {
                Ok((true, _, _)) => Ok(CrossingBall::OnOtherFace),
                Ok((false, false, _)) => Ok(CrossingBall::Reaches),
                Ok((false, true, rho)) => Ok(CrossingBall::Radius(rho)),
                Err(e) if e.is_unported_or_cancelled() => Err(e),
                Err(_) => Ok(CrossingBall::Unknown),
            }
        };

        let Some((mut p, along)) = on_both(start)? else {
            continue;
        };
        let Some((_, mut d)) = along.length_and_unit() else {
            continue;
        };
        if d.dot(inward) < 0.0 {
            d *= -1.0;
        }
        let mut walked = vec![(p, 0.0_f64)];
        // how the walk stopped: the round's rail reaches C; or C came to its end on F
        let mut reached = false;
        let mut ended = false;
        // the step that left F, or that no point of C was solved at
        let mut left: Option<Point3> = None;
        for _ in 0..END_FACE_WALK_STEPS {
            let ahead = p + d * step;
            let Some((q, along)) = on_both(ahead)? else {
                left = Some(ahead);
                break;
            };
            if on_f_face(target, q)?.is_none() {
                left = Some(q);
                break;
            }
            match ball(target, q)? {
                CrossingBall::Reaches => {
                    reached = true;
                    break;
                }
                CrossingBall::OnOtherFace => {
                    ended = true;
                    break;
                }
                CrossingBall::Unknown => break,
                CrossingBall::Radius(rho) => walked.push((q, rho)),
            }
            let Some((_, mut u)) = along.length_and_unit() else {
                break;
            };
            if u.dot(d) < 0.0 {
                u *= -1.0;
            }
            p = q;
            d = u;
        }
        if reached {
            continue;
        }
        // the last point of C on F before the step past it. C ends there only where that
        // point lies on F's rim: a step that no point was solved at inside F shows nothing
        if let Some(off) = left {
            let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
            let mut last = None;
            for _ in 0..END_FACE_SOLVE_STEPS {
                let mid = 0.5 * (lo + hi);
                let on = match on_both(p + (off - p) * mid)? {
                    Some((q, _)) => on_f_face(target, q)?.map(|rim| (q, rim)),
                    None => None,
                };
                if on.is_some() {
                    lo = mid;
                    last = on;
                } else {
                    hi = mid;
                }
            }
            match last {
                Some((q, rim)) => match ball(target, q)? {
                    CrossingBall::Reaches => continue,
                    CrossingBall::Radius(rho) => {
                        walked.push((q, rho));
                        ended = rim;
                    }
                    CrossingBall::OnOtherFace => ended = true,
                    CrossingBall::Unknown => {}
                },
                // no point of C past the last one walked: it is C's end where it is on the rim
                None => ended = on_f_face(target, p)? == Some(true),
            }
        }
        // a walk that ran out of steps, or stopped inside F, has not seen all of C: its
        // largest ball so far bounds nothing
        if !ended || walked.len() < 2 {
            continue;
        }
        let mut at = 0;
        let mut most = 0.0;
        for (i, &(_, rho)) in walked.iter().enumerate() {
            if rho > most {
                most = rho;
                at = i;
            }
        }
        // an inner largest ball: golden section over the two chords about it
        if let (Some(&(before, _)), Some(&(here, _)), Some(&(after, _))) = (
            at.checked_sub(1).and_then(|i| walked.get(i)),
            walked.get(at),
            walked.get(at + 1),
        ) {
            // (a probe off F, or with no ball solved, ends the search and adds nothing; a
            // probe whose ball is the round's is kept whatever the other probe gives)
            let probe_reaches = std::cell::Cell::new(false);
            let rho_at = |target: &mut Brep, x: f64| -> Result<Option<f64>> {
                let guess = if x < 0.0 {
                    here + (before - here) * -x
                } else {
                    here + (after - here) * x
                };
                let Some((q, _)) = on_both(guess)? else {
                    return Ok(None);
                };
                if on_f_face(target, q)?.is_none() {
                    return Ok(None);
                }
                Ok(match ball(target, q)? {
                    CrossingBall::Reaches => {
                        probe_reaches.set(true);
                        Some(most_judged)
                    }
                    CrossingBall::Radius(rho) => Some(rho),
                    CrossingBall::OnOtherFace | CrossingBall::Unknown => None,
                })
            };
            let gold = 0.5 * (5.0_f64.sqrt() - 1.0);
            let (mut a, mut b) = (-1.0_f64, 1.0_f64);
            let mut c = b - gold * (b - a);
            let mut e = a + gold * (b - a);
            let (mut at_c, mut at_e) = (rho_at(target, c)?, rho_at(target, e)?);
            for _ in 0..END_FACE_SOLVE_STEPS {
                let (Some(rho_c), Some(rho_e)) = (at_c, at_e) else {
                    break;
                };
                most = most.max(rho_c).max(rho_e);
                if rho_c >= rho_e {
                    b = e;
                    e = c;
                    at_e = at_c;
                    c = b - gold * (b - a);
                    at_c = rho_at(target, c)?;
                } else {
                    a = c;
                    c = e;
                    at_c = at_e;
                    e = a + gold * (b - a);
                    at_e = rho_at(target, e)?;
                }
            }
            // the round's rail reaches C at a probe: nothing is judged of this rail
            if probe_reaches.get() {
                continue;
            }
        }
        if most >= most_judged {
            continue;
        }
        fit = Some(fit.map_or(most, |least| least.min(most)));
    }
    Ok(fit)
}

/// The fork's `SmBlendCorner::RefuseEndPastSideEdge` (41a39ec): an End whose rail runs
/// past its side edge's far end P, refused naming the radius at which the rail reaches P.
/// `None` where the rail does not run past P.
///
/// # Errors
/// Those of `radius_reaching_side_edge_end`.
#[allow(clippy::too_many_arguments)]
fn end_refusal_past_side_edge(
    k: &Kernel,
    target: &Brep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    side_eu: EdgeuseId,
    other_face: FaceId,
) -> Result<Option<EndRefusal>> {
    let (past, fit) =
        radius_reaching_side_edge_end(k, target, corner, solvers, fil_eu, side_eu, other_face)?;
    if !past {
        return Ok(None);
    }
    Ok(Some(EndRefusal {
        comment: describe_end_past_side_edge(fit),
        fit,
        edge: eu1::edge(target, fil_eu)?,
        reason: None,
    }))
}

/// [`end_refusal_past_side_edge`] as an error where the rail does not run past P.
///
/// # Errors
/// `SM_ERR` when the rail does not run past P; those of `radius_reaching_side_edge_end`.
#[allow(clippy::too_many_arguments)]
fn refuse_end_past_side_edge(
    k: &Kernel,
    target: &Brep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    side_eu: EdgeuseId,
    other_face: FaceId,
) -> Result<EndRefusal> {
    end_refusal_past_side_edge(k, target, corner, solvers, fil_eu, side_eu, other_face)?
        .ok_or_else(|| unbuildable(OP, CornerStep::EndRailNotPastSideEdge))
}

/// The fork's `SmBlendCorner::FitOfEndPastSideEdges` (41a39ec): before the corner is
/// built, at an End on its end face of a constant round (`const_radius`: the solver's
/// type is `SM_FS_CONST_RADIUS` or `SM_FS_CONST_RADIUS_ASSISTED`), the least radius at
/// which a rail reaches its side edge's far end, over the side edges the rail at the
/// round's radius runs past; with the blended edge. Side edges of the other convexity or
/// tangent at the vertex, and a closed side edge, are not sized.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without solver, side edge use or other face; those of the
/// convexity, tangency and ball computations.
pub fn fit_of_end_past_side_edges(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    const_radius: impl FnOnce() -> Result<bool>,
) -> Result<Option<(f64, EdgeId)>> {
    let on_end_face = corner
        .blend
        .is_some_and(super::BlendCorner::is_end_on_end_face);
    let (Some(solver_eus), Some(all_eus)) =
        (corner.solver_eus.as_deref(), corner.all_eus.as_deref())
    else {
        return Ok(None);
    };
    let (true, &[fil_eu]) = (on_end_face, solver_eus) else {
        return Ok(None);
    };
    solvers.solver_of_edgeuse(fil_eu)?;
    if !const_radius()? {
        return Ok(None);
    }
    let Some(fil) = all_eus.iter().position(|&eu| eu == fil_eu) else {
        return Ok(None);
    };
    // the ring from the blended edge use: its neighbours, of at least three
    let mut ring = all_eus.to_vec();
    ring.rotate_left(fil);
    let &[_, next, .., prev] = ring.as_slice() else {
        return Ok(None);
    };
    let eus = [prev, next];
    if eus[0] == eus[1] {
        return Ok(None);
    }
    let vertex = corner_vertex(corner)?;
    let tan_tol_deg = rad_to_deg(corner.tangency_tol_radians);
    for &eu in &eus {
        if !same_convexity_edges(k, target, fil_eu, eu, vertex)?
            || check_tangential_edgeuse_at_vertex(k, target, eu, vertex, tan_tol_deg)?
        {
            return Ok(None);
        }
    }
    let mut found: Option<(f64, EdgeId)> = None;
    for &eu in &eus {
        let side_eu = find_side_edgeuse(target, fil_eu, eu)?.ok_or_else(|| {
            SolidError::blend(
                OP,
                BlendFailure::CornerShapeNotBuilt(CornerShape::RingEdgesShareNoFace),
            )
        })?;
        let side_faces = [face_of(target, side_eu)?, radial_face(target, side_eu)?];
        let mut other_face = face_of(target, fil_eu)?;
        if side_faces.contains(&other_face) {
            other_face = radial_face(target, fil_eu)?;
        }
        let (past, fit) =
            radius_reaching_side_edge_end(k, target, corner, solvers, fil_eu, side_eu, other_face)?;
        // Not the fork's: past an end face that runs on tangentially the global merge cuts
        // the round (`end_face_runs_on_past_side_edge`), so the rail's run past is no reason
        // to refuse.
        let fil_faces = [face_of(target, fil_eu)?, radial_face(target, fil_eu)?];
        let rail = rail_face(fil_faces, side_faces);
        if past && end_face_runs_on_past_side_edge(k, target, corner, side_eu, rail)? {
            continue;
        }
        // Not the fork's (#15767): past a tangent edge of the rail's face the rail rolls on
        // onto the face beyond (`rail_rolls_on_past_side_edge`)
        if past && rail_rolls_on_past_side_edge(k, target, corner, side_eu, rail)? {
            continue;
        }
        if past && found.is_none_or(|(least, _)| fit < least) {
            found = Some((fit, edge_of(target, fil_eu)?));
        }
    }
    Ok(found)
}

/// Not the fork's: an End's rail end `point` classified on its side face `face` (F), at F's
/// zone. The rail end is the rail curve's crossing with the End's plane, and the rail is the
/// trace's Hermite approximation of the contact line: its span is accepted by a check at
/// sample points, so the rail end carries no bound and can lie off F's surface by more than
/// F's zone while the ball does touch F there. A rail end off F at F's zone (unknown) is
/// therefore solved on the faces ([`rail_end_on_surfaces`]: the point of F's surface on the
/// plane where the ball touches F, offset from F by the solver's distance on the rail's side
/// and from G, the solver's other side, by its distance there) and that point is classified
/// at F's zone instead. It lies on F's surface, so its class is F's trim boundary's: on F
/// where the ball touches F inside it, unknown where it touches F's surface past its tangent
/// edge (the rail rolled over) or past F's surface. The ball's offsets are the solver's radii
/// times its orientations (signed, as the solver offsets its surfaces), so only a
/// constant-radius solver is solved: one whose offsets change along the blend (constant
/// distance, variable radius) leaves the rail end unknown, as does a solve that finds no
/// point. Unknown is refused, or awaits the rollover, as before.
/// A rail end on F at F's zone is classified as before.
///
/// # Errors
/// Those of the classification (a face without surface is refused there); `SM_ERR_NULL_POINTER`
/// for a corner without cap or rib edge, a solver without the other side's surface or a face
/// without surface, and those of the corner's lookups (the rail end at neither of its
/// geometry's rails); an unported or cancelled solve. A failure of the solve's own
/// evaluations and drops keeps the rail end unknown.
fn classify_rail_end(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    face: FaceId,
    rail_end: VertexId,
) -> Result<PointClassification<EntityRef>> {
    let point = pseudo.vertex_point(rail_end)?;
    let zone = zone_tol3d(k, target.face(face)?.tolerance);
    let mut on = PointClassification::new(zone);
    point_3d_classify(
        k,
        target,
        face,
        point,
        zone,
        true,
        &mut on,
        Point3dClassifyOptions::default(),
    )?;
    if on.point_class() != PointClassType::Unknown {
        return Ok(on);
    }
    // the corner's data the solve reads. A missing piece is the caller's corner input, and
    // its error propagates as `calc_end_cap_edges`' does; a corner without a constant-radius
    // solver has nothing to solve with
    let cap = corner
        .end_cap
        .as_ref()
        .ok_or_else(|| bad_input(OP, CornerInput::EventNotSet, None))?;
    let crate::surface::surface::p2::SurfaceKind::Plane(plane) = cap.kind() else {
        return Ok(on);
    };
    let rib = first_edge(corner)?;
    let geom = match eu1::primary_edgeuse(pseudo.brep(), rib)? {
        Some(eu) => pseudo.fillet_edgeuse(eu)?.fillet_geom(),
        None => None,
    };
    let Some(geom) = geom else {
        return Ok(on);
    };
    let Some(solver) = pseudo.geom(geom)?.fillet_solver() else {
        return Ok(on);
    };
    // the offsets are the solver's radii times its orientations, its fixed data: the offset
    // surfaces' own distances are working state its solves overwrite. A solver whose
    // offsets change along the blend (constant distance, variable radius) is not solved
    let Some(offsets) = solvers.constant_offsets(solver)? else {
        return Ok(on);
    };
    // the rail end's rail is the solver's side on F; the other side is G
    let side = pseudo.rail_index_of_vertex(geom, Some(rail_end))?;
    let other = usize::from(side == 0);
    // the rail index is 0 or 1
    let [o0, o1] = offsets;
    let (f_distance, g_offset) = if side == 0 { (o0, o1) } else { (o1, o0) };
    let f_distance = f_distance.abs();
    let fs = solvers.solver(solver)?;
    let g = solver_surface(fs, other)?.surface.base_surface();
    // F is solved on the face's own surface (after a rollover the rail lies on the face
    // rolled onto, which need not be one of the solver's faces), offset by the solver's
    // distance on its side, towards the centre that lies the solver's signed offset from G
    let f = crate::topology::face::p2::surface(target, face)?
        .ok_or_else(|| face_without_surface(OP, face))?
        .clone_for_evaluation()?;
    // the solve's own evaluations and drops: one that fails proves nothing about the
    // point, so the rail end keeps its class (unknown, the conservative side)
    let solved = || -> Result<Option<Point3>> {
        let f_domain = f.natural_uv_domain_with_nurb(k)?;
        let g_domain = g.natural_uv_domain_with_nurb(k)?;
        let foot = f.drop_point::<NoObject>(k, point, &f_domain, &DropPointOptions::default())?;
        if !foot.success {
            return Ok(None);
        }
        let at = f.evaluate_point(k, foot.result_uv)?;
        let n = f.evaluate_normal(k, foot.result_uv, Side::Left, Side::Left)?;
        let mut sign = None;
        let mut best = BIG_DOUBLE;
        for s in [1.0, -1.0] {
            let centre = at + n * (s * f_distance);
            let on_g =
                g.drop_point::<NoObject>(k, centre, &g_domain, &DropPointOptions::default())?;
            if !on_g.success {
                continue;
            }
            let q = g.evaluate_point(k, on_g.result_uv)?;
            let n_g = g.evaluate_normal(k, on_g.result_uv, Side::Left, Side::Left)?;
            let miss = ((centre - q).dot(n_g) - g_offset).abs();
            if miss < best {
                best = miss;
                sign = Some(s);
            }
        }
        let Some(sign) = sign else {
            return Ok(None);
        };
        rail_end_on_surfaces(
            k,
            &f,
            sign * f_distance,
            g,
            g_offset,
            plane.is_planar().0,
            plane.evaluate_normal(),
            point,
            zone,
        )
    };
    let at = match solved() {
        Ok(Some(at)) => at,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Ok(None) | Err(_) => return Ok(on),
    };
    let mut on_solved = PointClassification::new(zone);
    point_3d_classify(
        k,
        target,
        face,
        at,
        zone,
        true,
        &mut on_solved,
        Point3dClassifyOptions::default(),
    )?;
    Ok(on_solved)
}

/// The fork's `SmBlendCorner::CalcEndCapEdges` (41a39ec): an End at a smooth vertex's
/// cap edges on the side faces, each the face's intersection with the cap's plane
/// between the rail's end and the vertex. A rail ending off its side face (rolling over
/// the face's tangent edge into the End) is refused, no radius building it.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without cap, edge, face, vertex, solver or curve; `SM_ERR` for an
/// unprocessed vertex; those of the classification, of the cap edge's heading
/// ([`cap_edge_heading`]) and of the intersection, among them
/// [`BlendFailure::SrfSrfHeadingNotFollowed`] where no curve leaves the vertex on the
/// heading's side.
fn calc_end_cap_edges(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &mut FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
) -> Result<Option<EndRefusal>> {
    let cap = corner
        .end_cap
        .as_ref()
        .ok_or_else(|| bad_input(OP, CornerInput::EventNotSet, None))?;
    for &fe in corner.edges.iter().skip(1) {
        if pseudo.fillet_edge(fe)?.fillet_edge_type() != FilletEdgeType::Precomputed
            || edge::curve(pseudo.brep(), fe)?.is_some()
        {
            continue;
        }
        let face = original_face(pseudo, fe)?;
        let (start, end) = edge_ends(pseudo, fe)?;
        if !pseudo.fillet_vertex(start)?.is_processed()
            || !pseudo.fillet_vertex(end)?.is_processed()
        {
            return Err(bad_input(
                OP,
                CornerInput::VertexNotProcessed,
                Some(EntityRef::Edge(fe)),
            ));
        }
        // The rail's end must lie on the side face (a side face ending tangentially at the
        // vertex, as a round at its contact line, can have the rail roll over onto the face
        // beyond).
        let rail_end =
            if pseudo.fillet_vertex(start)?.fillet_vertex_type() == FilletVertexType::OnVertex {
                end
            } else {
                start
            };
        let on = classify_rail_end(k, target, pseudo, corner, solvers, face, rail_end)?;
        if on.point_class() == PointClassType::Unknown {
            // The rail ends off its side face, past the face's tangent edge at the vertex:
            // it rolls over into the End, which is not built. That edge runs through the
            // vertex, on the cap's plane, so the ball touching the side face on it at the
            // plane is the vertex itself: no radius keeps the rail on its face up to the
            // plane.
            let rib = first_edge(corner)?;
            let fs = solvers.solver(rib_solver(pseudo, rib)?)?;
            let blended = solver_edgeuse(fs, 0)?;
            return Ok(Some(EndRefusal {
                comment: ROLLS_INTO_SMOOTH_END.to_string(),
                fit: 0.0,
                edge: eu1::edge(target, blended)?,
                reason: None,
            }));
        }
        // Not the fork's (#2406): the rail's end on the side face's own edge at the
        // vertex, that edge lying on the cap's plane up to the vertex (the ball touching
        // the face on its boundary there): the cap's edge on the face is that edge's piece
        // (`SM_FE_ON_EDGE`, as an End's edges along its side edges), not a second curve
        // laid on it.
        if let Some(side) = side_edge_in_cap(
            k,
            target,
            corner,
            face,
            &on,
            pseudo.vertex_point(rail_end)?,
            cap,
        )? {
            let cap_edge = pseudo.fillet_edge_mut(fe)?;
            cap_edge.set_fillet_edge_type(FilletEdgeType::OnEdge);
            cap_edge.set_original_edge(Some(side));
            continue;
        }
        let start_pt = pseudo.vertex_point(start)?;
        let end_pt = pseudo.vertex_point(end)?;
        let surface = crate::topology::face::p2::surface(target, face)?
            .ok_or_else(|| face_without_surface(OP, face))?
            .clone_for_evaluation()?;
        // Not the fork's (tangency-labs/solidcraft#21941): the cap's edge is the curve that
        // leaves the vertex into the side face ([`cap_edge_heading`]), not the chord's span,
        // which on a closed curve runs the long way round from a vertex at its closure.
        let vertex_at_start = rail_end == end;
        let heading = cap_edge_heading(k, target, pseudo, corner, solvers, face, cap)?;
        let curve = if let Some(mut heading) = heading {
            let (from, to) = if vertex_at_start {
                (start_pt, end_pt)
            } else {
                (end_pt, start_pt)
            };
            let mut curve = srf_srf_intersection(
                k,
                Some(from),
                Some(to),
                Some(&mut heading),
                None,
                &surface,
                cap,
                corner.approx_tol_3d,
                corner.tangency_tol_radians,
                SrfSrfOptions {
                    closed_by_start_direction: true,
                    heading_side_only: true,
                    ..SrfSrfOptions::default()
                },
            )?
            .curve_3d;
            if !vertex_at_start {
                if let Some(c) = curve.as_mut() {
                    let span = c.natural_interval();
                    let _ = c.reverse_parameterization(k, &span)?;
                }
            }
            curve
        } else {
            let mut dir = end_pt - start_pt;
            srf_srf_intersection(
                k,
                Some(start_pt),
                Some(end_pt),
                Some(&mut dir),
                None,
                &surface,
                cap,
                corner.approx_tol_3d,
                corner.tangency_tol_radians,
                SrfSrfOptions::default(),
            )?
            .curve_3d
        };
        let curve = curve.ok_or_else(|| {
            unbuildable_with(OP, CornerStep::EndSideFaceMissesCap, SM_ERR_NULL_POINTER)
        })?;
        set_edge_curve(pseudo.brep_mut(), fe, Some(curve))?;
    }
    Ok(None)
}

/// Not the fork's (tangency-labs/solidcraft#21941): the direction an End's cap edge on the side
/// face `face` (F) leaves the corner's vertex, where F meets the cap's plane: square to F's
/// normal and to the plane's there, turned into F (along the blended edge use's binormal on
/// F, which points into the face). The cap's edge on F is the curve from the vertex to the
/// rail's end that leaves this way: where F meets the plane in a closed curve (a sphere's
/// equator), the span between the parameters the two points drop to runs the long way round
/// from a vertex at the curve's closure (on the sphere's seam), out of F, and left the strip
/// the round takes off F open ("the trim leaks"). `None` where the direction is not defined: a
/// cap that is not a plane, a blended edge with no use on F, or F tangent to the plane at the
/// vertex; the chord is used there, as the fork does.
///
/// # Errors
/// Those of the corner's vertex, rib, solver and blended edge use lookups (no vertex given, a
/// solver missing its edge use); those of the topology queries and of the binormal at the
/// vertex.
fn cap_edge_heading(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    face: FaceId,
    cap: &crate::surface::surface::Surface,
) -> Result<Option<Vec3>> {
    use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
    let crate::surface::surface::p2::SurfaceKind::Plane(plane) = cap.kind() else {
        return Ok(None);
    };
    let vertex = corner_vertex(corner)?;
    let rib = first_edge(corner)?;
    let fs = solvers.solver(rib_solver(pseudo, rib)?)?;
    let fil_eu = solver_edgeuse(fs, 0)?;
    let eu = if face_of(target, fil_eu)? == face {
        fil_eu
    } else {
        match eu1::radial(target, fil_eu)? {
            Some(radial) if face_of(target, radial)? == face => radial,
            _ => return Ok(None),
        }
    };
    let blended = edge_of(target, eu)?;
    let ivl = edge::interval(target, blended)?;
    let at = if edge::start_vertex(target, blended)? == Some(vertex) {
        ivl.min()
    } else {
        ivl.max()
    };
    let into = evaluate_binormal(k, target, eu, at, true, &BinormalOptions::default())?;
    let along = into.face_normal.cross(plane.evaluate_normal());
    let Ok(along) = along.unitize() else {
        return Ok(None);
    };
    Ok(Some(if along.dot(into.binormal) < 0.0 {
        -along
    } else {
        along
    }))
}

/// Not the fork's (#2406): whether an End at a smooth
/// vertex waits for its rails' rollover. A rail that ends on the cap's plane off its side
/// face F, F being a face of the blended edge whose edge T at the vertex is tangent to the
/// face G beyond, has left F across T: the ball rolls over T onto G before the plane. The
/// rails' rollover (`TestRollOver`, run after the corners' edges) splits the blend where
/// the rail crosses T, traces the rest on G, ends both rails on the plane again and puts
/// the cap's edge there on G: the End's edges are built then, in the adjusted corner's
/// pass, and not now (on F's surface, which does not run on past T). Only while the rails
/// are still to be rolled over (`rolls_over`: the executive classifies them, not in a cliff
/// overflow); a rail ending off a face of any other kind is refused as the fork refuses it
/// ([`ROLLS_INTO_SMOOTH_END`]).
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without cap, edge, face, vertex, solver or blended edge use;
/// those of the classification and the tangency test.
pub fn end_awaits_rollover(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    rolls_over: bool,
) -> Result<bool> {
    end_rolls_over(k, target, pseudo, corner, solvers, rolls_over, true)
}

/// Not the fork's (#2406): whether an End at a smooth vertex
/// can wait for its rails' rollover, before its rail ends are found
/// ([`end_awaits_rollover`] without its rail end off the side face): F, a face of the
/// blended edge that a cap edge lies on, has its other edge at the vertex tangent to the
/// face beyond. Then a rail that does not reach the End's plane on F's surface run on
/// past that edge is given its traced end for now ([`place_rolled_rail_end`]): the rails'
/// rollover traces it again on the face beyond, up to the plane.
///
/// # Errors
/// As [`end_awaits_rollover`].
pub fn end_can_await_rollover(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    rolls_over: bool,
) -> Result<bool> {
    end_rolls_over(k, target, pseudo, corner, solvers, rolls_over, false)
}

fn end_rolls_over(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    rolls_over: bool,
    rail_end_off_face: bool,
) -> Result<bool> {
    if !rolls_over || corner.blend.map(|b| b.end).unwrap_or_default() != super::BlendEnd::AtSmooth {
        return Ok(false);
    }
    let vertex = corner_vertex(corner)?;
    for &fe in corner.edges.iter().skip(1) {
        if pseudo.fillet_edge(fe)?.fillet_edge_type() != FilletEdgeType::Precomputed
            || edge::curve(pseudo.brep(), fe)?.is_some()
        {
            continue;
        }
        let face = original_face(pseudo, fe)?;
        let (start, end) = edge_ends(pseudo, fe)?;
        let rail_end =
            if pseudo.fillet_vertex(start)?.fillet_vertex_type() == FilletVertexType::OnVertex {
                end
            } else {
                start
            };
        if rail_end_off_face {
            if !pseudo.fillet_vertex(rail_end)?.is_processed() {
                continue;
            }
            let on = classify_rail_end(k, target, pseudo, corner, solvers, face, rail_end)?;
            if on.point_class() != PointClassType::Unknown {
                continue;
            }
        }
        let rib = first_edge(corner)?;
        let fs = solvers.solver(rib_solver(pseudo, rib)?)?;
        let fil_eu = solver_edgeuse(fs, 0)?;
        if ends_in_tangent_edge(k, target, fil_eu, face, vertex, fs.tangency_tolerance)? {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The fork's `SmBlendCorner::CalcEndEdgeGeom` (41a39ec) before its closing
/// `SmFilletCorner::CalcCornerEdgeGeom`, which the caller runs: an End at a smooth vertex
/// computes its cap's edges ([`calc_end_cap_edges`]), unless its edge runs on there across a
/// seam's vertex (refused, `runs_on_across_seam`; not the fork's); an End's end rib (or, on more than
/// one end face, its two rail ends) whose rail misses its side edge — its end found on the
/// side edge's line past the edge's end, or, in a cliff overflow (`cliff_overflow`), off
/// the fillet — is, in a cliff overflow, left open (`note_open_end`, the end rib deleted),
/// else refused naming the radius at which the rail reaches the side edge's far end
/// ([`EndRefusal`]). Not the fork's (#24779): a concave round's End of mixed convexity whose
/// side edge is one of `concave_rims`, the rims of a cliff overflow's concave overflow trim
/// (whose walls continued trim the blend over them), is left open the same way, whether its
/// rail passes over that edge or touches it, not refused.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` for missing vertices, edge uses, faces, surfaces or curves;
/// `SM_ERR` for an open end whose end face is a face of the blended edge, or a refusal
/// whose rail does not run past its side edge; those of the drops, the coincidence test,
/// the deletion and the cap's edges.
#[allow(clippy::too_many_lines)] // one fork routine
pub fn calc_end_edge_geom(
    k: &mut Kernel,
    target: &mut Brep,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    solvers: &dyn SweptSolvers,
    cliff_overflow: bool,
    concave_rims: &[EdgeId],
    note_open_end: &mut dyn FnMut(EdgeuseId, VertexId, FaceId, bool) -> Result<()>,
) -> Result<EndEdges> {
    let end = corner.blend.map(|b| b.end).unwrap_or_default();
    if end == super::BlendEnd::AtSmooth {
        // a round never ends at a seam's vertex (#2864): where the edge it runs on into is
        // its own curve continued across one, the End is refused
        if let Some(refusal) = runs_on_across_seam(k, target, corner)? {
            return Ok(EndEdges::Refused(refusal));
        }
    }
    if end == super::BlendEnd::Met {
        // (asked again, in the adjusted corners' pass) its ribs are its edges
        return Ok(EndEdges::Built);
    }
    if end == super::BlendEnd::AtSmooth || end == super::BlendEnd::Capped {
        // the cap's edges on the side faces (they need only the vertices), then the end rib
        // (a capped End asked again, in the adjusted corners' pass, has them already)
        return Ok(EndEdges::of(calc_end_cap_edges(
            k, target, pseudo, corner, solvers,
        )?));
    }
    // A concave round's End of mixed convexity (its end rib, then the cap's two edges): a
    // rail that misses the side edge of the other convexity passes over it, and the round
    // would run on past the end face, adding material over it: refused, naming the largest
    // radius whose rail still ends on that edge (54a4ee7, RefuseEndOverflowingSideEdge).
    // Not the fork's (#24779): where that side edge is a rim of the concave overflow trim
    // (`concave_rims`: the rail runs off its face across it into the void, or touches it), the
    // end face continued cuts the blend there and the trim at creases keeps what lies inside
    // the body: left open below as a convex blend's mixed rib is.
    let mut concave_passes_over = false;
    let first_is_side = match corner.edges.first() {
        Some(&e) => pseudo.fillet_edge(e)?.fillet_edge_type() == FilletEdgeType::FilletXSideFace,
        None => false,
    };
    if end == super::BlendEnd::OnEndFace
        && corner.edges.len() == 3
        && first_is_side
        && corner.vertices.len() >= 2
    {
        let fil_eu = corner
            .solver_eus
            .as_ref()
            .and_then(|eus| eus.first().copied())
            .ok_or_else(|| filleted_eus_not_given(corner))?;
        let fil_edge = edge_of(target, fil_eu)?;
        let concave = is_concave_edge(k, target, fil_edge)?;
        let vertex = corner_vertex(corner)?;
        for kk in 0..2 {
            if !concave {
                break;
            }
            let Some(&fv) = corner.vertices.get(kk) else {
                continue;
            };
            let record = pseudo.fillet_vertex(fv)?;
            if on_concave_rim(target, record, concave_rims)? {
                concave_passes_over = true;
                break;
            }
            if record.status() != FilStatus::NoIntRailEu
                || record.point_class() != PointClassType::Edgeuse
            {
                continue;
            }
            let Some(EntityRef::Edgeuse(looked_on)) = record.point_class_object() else {
                return Err(not_on_side_edge_use(fv));
            };
            // the side edge from the vertex, continued across seams' vertices up to where
            // the rail's end was last looked for (CalcRailIntEdgeuse; 63c7962)
            let chain = side_edge_chain_to(k, target, corner, looked_on)?;
            let side_eu = *chain.first().ok_or_else(|| {
                missing_defect(
                    OP,
                    "the side edge's chain, which holds at least the edge use it is walked back from, is empty",
                )
            })?;
            if same_convexity_edges(k, target, fil_eu, side_eu, vertex)? {
                continue;
            }
            // Not the fork's (#24374): a rail rolled onto a sharp edge R of its face (#24403's
            // edge contact) does not pass over its side edge: it runs on R to R's end P, the
            // side edge's far end, and misses the side edge there by its fit only
            // (`end_rail_on_rolled_edge_end`), where it is ended. The refusal below would
            // judge it with F's offset surface, R's pipe, and name the round's own radius less
            // the part's tolerance (2.99999 for a 3 round, 7.99999 for an 8).
            if end_rail_on_rolled_edge_end(
                k, target, pseudo, corner, solvers, fil_eu, fv, looked_on,
            )? {
                continue;
            }
            let side_faces = [face_of(target, side_eu)?, radial_face(target, side_eu)?];
            let mut other_face = face_of(target, fil_eu)?;
            if side_faces.contains(&other_face) {
                other_face = radial_face(target, fil_eu)?;
            }
            return refuse_end_overflowing_side_edge(
                k, target, solvers, fil_eu, &chain, other_face,
            )
            .map(EndEdges::Refused);
        }
    }
    // Not the fork's (SolidCraft #27668): a convex blend's End of mixed convexity (its rib
    // across the end face continued and the cap's two edges), in a cliff overflow, where a
    // rail ran off its face into the body's material before its side edge ended it: left
    // open below as a single-rib End is, its cap with it; so is a concave one whose rail
    // passes over its side edge (#24779, above)
    let mixed_rib = match corner.edges.first().copied() {
        Some(rib)
            if cliff_overflow
                && end == super::BlendEnd::OnEndFace
                && corner.edges.len() == 3
                && first_is_side
                && (concave_passes_over
                    || mixed_end_rail_in_material(k, target, pseudo, corner, rib)?) =>
        {
            Some(rib)
        }
        _ => None,
    };
    // Not the fork's (T-6526): a round's End of mixed convexity whose rail on F missed a side
    // edge along which F runs on tangentially into the end face (a rim round running into its
    // end face: the edge its circle of contact). The rail meets such an edge only where the
    // ball touching F on it also touches the other face G; past the largest such ball no
    // round of the size reaches the edge, and the End is refused, naming that ball's radius.
    if mixed_rib.is_none() && !cliff_overflow {
        if let Some(refusal) =
            refuse_mixed_end_past_smooth_side_edge(k, target, pseudo, corner, solvers, end)?
        {
            return Ok(EndEdges::Refused(refusal));
        }
    }
    let end_rib = if corner.edges.len() == 1 {
        corner.edges.first().copied()
    } else {
        mixed_rib
    };
    // An end on more than one end face (MakeEndOnEndFace: a corner of more than three
    // edges of one convexity) has its two rail ends and no end rib: the global merge cuts
    // the fillet off where it meets those faces, which holds only where both rails reach
    // their side edges.
    let on_end_faces =
        end == super::BlendEnd::OnEndFace && corner.edges.is_empty() && corner.vertices.len() == 2;
    let rib_is_side = match end_rib {
        Some(rib) => pseudo.fillet_edge(rib)?.fillet_edge_type() == FilletEdgeType::FilletXSideFace,
        None => false,
    };
    // on end faces, the two rail ends; else the end rib's ends, a side edge's rib
    let (start_fv, end_fv) = match (on_end_faces, corner.vertices.as_slice(), end_rib) {
        (true, &[start, end], _) => (start, end),
        (false, _, Some(rib)) if rib_is_side => edge_ends(pseudo, rib)?,
        _ => return Ok(EndEdges::Built),
    };
    // on end faces there is no end rib, which the open end and the merge delete
    let rib_of = |end_rib: Option<EdgeId>| {
        end_rib.ok_or_else(|| {
            bad_input_with(OP, CornerInput::TopologyMismatch, None, SM_ERR_NULL_POINTER)
        })
    };
    let missed = |miss: VertexId, other: VertexId| -> Result<bool> {
        Ok(
            pseudo.fillet_vertex(miss)?.status() == FilStatus::NoIntRailEu
                && pseudo.fillet_vertex(other)?.is_processed(),
        )
    };
    let mut miss_fv = if missed(start_fv, end_fv)? {
        Some(start_fv)
    } else if missed(end_fv, start_fv)? {
        Some(end_fv)
    } else {
        None
    };
    let mut misses = [
        pseudo.fillet_vertex(start_fv)?.status() == FilStatus::NoIntRailEu,
        pseudo.fillet_vertex(end_fv)?.status() == FilStatus::NoIntRailEu,
    ];
    // A rail's end found on the side edge's line continued past the edge's end
    // (SmFilletSolver::RailEdgeuseIntersect continues a straight side edge) misses the side
    // edge itself, however close past the end. In a cliff overflow a rail can also miss its
    // side edge with the intersection clamped to the side edge's far vertex, off the
    // fillet; and both rails can miss there.
    let fillet_surface = if cliff_overflow {
        let rib = rib_of(end_rib)?;
        let rib_eu = eu1::primary_edgeuse(pseudo.brep(), rib)?.ok_or_else(|| {
            bad_setup(OP, FilletSetUp::PrimaryEdgeUse, Some(EntityRef::Edge(rib)))
        })?;
        let rib_geom = pseudo
            .fillet_edgeuse(rib_eu)?
            .fillet_geom()
            .ok_or_else(|| {
                bad_input(
                    OP,
                    CornerInput::EdgeUseWithoutFilletGeometry,
                    Some(EntityRef::Edgeuse(rib_eu)),
                )
            })?;
        Some(
            pseudo
                .geom(rib_geom)?
                .fillet_surface(None)?
                .cloned()
                .ok_or_else(|| {
                    solver_input(
                        OP,
                        SolverFailure::FilletGeomWithoutSurface {
                            fillet_geom: rib_geom,
                        },
                        None,
                    )
                })?,
        )
    } else {
        None
    };
    for (miss, fv) in misses.iter_mut().zip([start_fv, end_fv]) {
        if *miss || !pseudo.fillet_vertex(fv)?.is_processed() {
            continue;
        }
        let point = pseudo.vertex_point(fv)?;
        let mut off = false;
        if let Some(surface) = fillet_surface.as_ref() {
            let dropped = surface.drop_point::<NoObject>(
                k,
                point,
                &surface.natural_uv_domain_with_nurb(k)?,
                &DropPointOptions::default(),
            )?;
            off = !dropped.success || dropped.gap > 10.0 * corner.approx_tol_3d;
        }
        let record = pseudo.fillet_vertex(fv)?;
        if !off && record.point_class() == PointClassType::Edgeuse {
            let Some(EntityRef::Edgeuse(side_eu)) = record.point_class_object() else {
                return Err(not_on_side_edge_use(fv));
            };
            let side_edge = edge_of(target, side_eu)?;
            let curve = curve_of(target, side_edge)?;
            let on_side = curve.drop_point(
                k,
                &edge::interval(target, side_edge)?,
                point,
                None,
                BIG_DOUBLE,
                None,
                SolverOperation::Minimize,
            )?;
            off = !on_side.success || on_side.distance > corner.approx_tol_3d;
        }
        // (#24779) a rail end on a rim of the concave overflow trim (a touch where the rail
        // is nowhere on its face): the wall continued trims the blend there instead
        if !off && concave_passes_over && on_concave_rim(target, record, concave_rims)? {
            off = true;
        }
        if off {
            *miss = true;
            if cliff_overflow {
                // its rail is not trimmed there
                pseudo
                    .fillet_vertex_mut(fv)?
                    .set_status(FilStatus::NoIntRailEu);
            }
        }
    }
    if (cliff_overflow || miss_fv.is_none()) && (misses[0] || misses[1]) {
        miss_fv = Some(if misses[0] { start_fv } else { end_fv });
    }
    let both_miss = cliff_overflow && misses[0] && misses[1];
    // Not the fork's (#23834): a rail whose end lies on the edge beyond its side edge, across
    // the side edge's far end where the end face G runs on tangentially into a face H
    // ([`side_edgeuse_across_end_face_run_on`]), ends where the round meets G and H, which
    // are one smooth surface there: no single end face holds the End's rib. The end rib is
    // deleted and the global merge cuts the round on G and H, as where the end face runs on
    // past a side edge the rail runs past (below). Only where the rail's search took that
    // step (`FilletVertex::end_face_run_on`): a rail end reached on such an edge another way
    // (a half-arc rim's halves across their seam) keeps its End.
    if !cliff_overflow && miss_fv.is_none() && end_rib.is_some() {
        for fv in [start_fv, end_fv] {
            let record = pseudo.fillet_vertex(fv)?;
            let on = match record.point_class_object() {
                Some(EntityRef::Edgeuse(on)) => Some(on),
                _ => None,
            };
            if record.point_class() == PointClassType::Edgeuse
                && on.is_some()
                && record.end_face_run_on() == on
            {
                let rib = rib_of(end_rib)?;
                pseudo.delete_wire_fillet_edge(k, rib)?;
                corner.edges.clear();
                return Ok(EndEdges::GlobalMerge);
            }
        }
    }
    let Some(miss_fv) = miss_fv else {
        return Ok(EndEdges::Built);
    };
    let other_end = other_rail_end(miss_fv, start_fv, end_fv, misses);
    let record = pseudo.fillet_vertex(miss_fv)?;
    if record.point_class() != PointClassType::Edgeuse {
        return Ok(EndEdges::Built);
    }
    // The side edge the rail missed, and the fillet's side face it does not bound.
    let Some(EntityRef::Edgeuse(looked_on)) = record.point_class_object() else {
        return Err(not_on_side_edge_use(miss_fv));
    };
    let side_eu = side_edgeuse_at_vertex(target, corner, looked_on)?;
    let fil_eu = corner
        .solver_eus
        .as_ref()
        .and_then(|eus| eus.first().copied())
        .ok_or_else(|| filleted_eus_not_given(corner))?;
    let side_faces = [face_of(target, side_eu)?, radial_face(target, side_eu)?];
    let fil_faces = [face_of(target, fil_eu)?, radial_face(target, fil_eu)?];
    let mut other_face = fil_faces[0];
    if side_faces.contains(&other_face) {
        other_face = fil_faces[1];
    }
    let surface = crate::topology::face::p2::surface(target, other_face)?
        .ok_or_else(|| face_without_surface(OP, other_face))?
        .clone_for_evaluation()?;
    let side_edge = edge_of(target, side_eu)?;
    let curve = curve_of(target, side_edge)?.clone_for_evaluation()?;
    let interval = edge::interval(target, side_edge)?;
    // the face's own surface: its trimmed-surface services come from the B-rep
    let mut services = BrepFaceServices::with_caches(target, FaceCaches::new());
    let runs_on = surface
        .simple_coincidence_checker_with_context(
            k,
            &surface.natural_uv_domain_with_nurb(k)?,
            &curve,
            &interval,
            corner.approx_tol_3d,
            false,
            [
                Some(CacheObject::Curve(side_edge)),
                Some(CacheObject::Surface(other_face)),
            ],
            None,
            &mut services,
        )?
        .is_some();
    if !runs_on && cliff_overflow {
        // The end face: the side edge's face that is neither of the fillet's side faces.
        let [first, second] = side_faces;
        let end_face = if first == other_face || fil_faces.contains(&first) {
            second
        } else {
            first
        };
        if fil_faces.contains(&end_face) {
            return Err(SolidError::blend(
                OP,
                BlendFailure::CornerShapeNotBuilt(CornerShape::EndFaceIsBlendFace),
            ));
        }
        solvers.solver_of_edgeuse(fil_eu)?;
        let vertex = corner_vertex(corner)?;
        note_open_end(fil_eu, vertex, end_face, false)?;
        if mixed_rib.is_some() {
            // the cap goes with its rib: the open end's cut bounds the blend instead
            for e in corner.edges.clone() {
                pseudo.delete_wire_fillet_edge(k, e)?;
            }
        } else {
            let rib = rib_of(end_rib)?;
            pseudo.delete_wire_fillet_edge(k, rib)?;
        }
        corner.edges.clear();
    } else if !runs_on
        && !both_miss
        && (blend_runs_out_past_vertex(k, target, corner)?
            || (end_face_runs_on_past_side_edge(
                k,
                target,
                corner,
                side_eu,
                rail_face(fil_faces, side_faces),
            )? && radius_reaching_side_edge_end(
                k, target, corner, solvers, fil_eu, side_eu, other_face,
            )?
            .0))
    {
        // Not the fork's: the end face runs on tangentially past the side edge's far end
        // (`end_face_runs_on_past_side_edge`) and the rail runs past that end
        // (`radius_reaching_side_edge_end`; a rail that misses its side edge short of it
        // ends at the vertex, `cap_end_whose_rail_misses_side_edge`): the end rib is
        // deleted and the global merge cuts the round where it meets the end face and its
        // continuation, as WR-303's did.
        // Not where the rail, run on past the end of its side edges, runs into the part
        // (#21936): nothing ends the blend there, and it is refused as the fork refuses a
        // rail past its side edge's end.
        if let Some(refusal) = run_on_into_the_part(
            k,
            target,
            corner,
            solvers,
            fil_eu,
            side_eu,
            other_face,
            rail_face(fil_faces, side_faces),
        )? {
            return Ok(EndEdges::Refused(refusal));
        }
        let rib = rib_of(end_rib)?;
        pseudo.delete_wire_fillet_edge(k, rib)?;
        corner.edges.clear();
        return Ok(EndEdges::GlobalMerge);
    } else if !runs_on
        && !both_miss
        && rail_rolls_on_past_side_edge(
            k,
            target,
            corner,
            side_eu,
            rail_face(fil_faces, side_faces),
        )?
        && end_section_rolls_over(
            k,
            target,
            pseudo,
            solvers,
            fil_eu,
            other_face,
            rail_face(fil_faces, side_faces),
            other_end,
        )?
    {
        // Not the fork's (#15767): the rail runs past P because the rail's face runs on
        // tangentially there; it rolls over that edge onto the face beyond and ends on its
        // edge with the end face, which `ProcessRollOver` solves after the corners' edges
        // (the TangentRollover corner vertex, recomputed there)
        return Ok(EndEdges::Built);
    } else if !runs_on && !both_miss {
        // Not the fork's (#24374): a rail rolled onto a sharp edge R of its face (#24403's
        // edge contact) ends where R ends on the end face, at the side edge's far end P
        // (`end_rail_on_rolled_edge_end`): the End is on its end face as usual. Only an End with
        // its one end rib, as the cap there was (not an end on more than one end face)
        if !(misses[0] && misses[1])
            && end_rib.is_some()
            && !on_end_faces
            && end_rail_on_rolled_edge_end(
                k, target, pseudo, corner, solvers, fil_eu, miss_fv, side_eu,
            )?
        {
            return Ok(EndEdges::Built);
        }
        // The rail runs past its side edge's far end P onto the faces beyond (or misses a
        // side edge whose far end lies back on G). Refused, naming the largest radius whose
        // rail still reaches its side edge; when both rails missed their side edges, take
        // the smaller limit of the two.
        let first =
            end_refusal_past_side_edge(k, target, corner, solvers, fil_eu, side_eu, other_face);
        if matches!(first, Ok(None)) && !(misses[0] && misses[1]) {
            // Not the fork's: the rail misses its side edge without
            // running past its far end: the side edge dips towards the round and turns back
            // short of the rail, so the round run on past the vertex never leaves the part
            // through the end face. The End is cut square to its edge at the vertex or at the
            // side edge's nearest approach instead.
            match cap_end_whose_rail_misses_side_edge(
                k, target, pseudo, corner, solvers, fil_eu, miss_fv, side_eu,
            )? {
                MissedEnd::Capped => {
                    return Ok(EndEdges::of(calc_end_cap_edges(
                        k, target, pseudo, corner, solvers,
                    )?));
                }
                MissedEnd::Snapped => return Ok(EndEdges::Built),
                MissedEnd::Refused(refusal) => return Ok(EndEdges::Refused(refusal)),
                MissedEnd::NotTaken => {}
            }
        }
        let mut refusal = first.and_then(|found| {
            found.ok_or_else(|| unbuildable(OP, CornerStep::EndRailNotPastSideEdge))
        });
        if refusal
            .as_ref()
            .err()
            .is_some_and(SolidError::is_unported_or_cancelled)
        {
            return refusal.map(EndEdges::Refused);
        }
        if misses[0] && misses[1] {
            let second_fv = if miss_fv == start_fv {
                end_fv
            } else {
                start_fv
            };
            let second_record = pseudo.fillet_vertex(second_fv)?;
            if second_record.point_class() == PointClassType::Edgeuse {
                if let Some(EntityRef::Edgeuse(second_eu)) = second_record.point_class_object() {
                    let second_side_faces =
                        [face_of(target, second_eu)?, radial_face(target, second_eu)?];
                    let second_other = if second_side_faces.contains(&fil_faces[0]) {
                        fil_faces[1]
                    } else {
                        fil_faces[0]
                    };
                    let second_rail = rail_face(fil_faces, second_side_faces);
                    let second_continues =
                        end_face_runs_on_past_side_edge(k, target, corner, second_eu, second_rail)?;
                    if !second_continues {
                        match refuse_end_past_side_edge(
                            k,
                            target,
                            corner,
                            solvers,
                            fil_eu,
                            second_eu,
                            second_other,
                        ) {
                            Ok(second) => {
                                if !refusal.as_ref().is_ok_and(|first| first.fit <= second.fit) {
                                    refusal = Ok(second);
                                }
                            }
                            Err(e) if e.is_unported_or_cancelled() => return Err(e),
                            Err(_) => {}
                        }
                    }
                }
            }
        }
        return refusal.map(EndEdges::Refused);
    }
    Ok(EndEdges::Built)
}

/// Not the fork's (T-6526): the refusal of [`calc_end_edge_geom`]'s End of mixed convexity (an
/// end rib that is a side face's, then the cap's two edges) outside a cliff overflow, where a
/// rail end of the rib missed its side edge and that side edge is smooth at the corner's vertex
/// (the rail's face F runs on tangentially into the end face across it). The ball touching F
/// at a point of that edge and touching the fillet's other face G is the round there; the
/// largest along the edge ([`max_ball_over_side_edge`], less the open margin) is the largest
/// radius whose rail still reaches the edge. `None` where the End is not of that kind, no rail
/// end missed, the side edge is not smooth there, or no ball along the edge is smaller than
/// the round (the rail does not miss it for its size).
///
/// # Errors
/// Those of the lookups, the tangency test and [`max_ball_over_side_edge`].
fn refuse_mixed_end_past_smooth_side_edge(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    end: super::BlendEnd,
) -> Result<Option<EndRefusal>> {
    let (Some(&rib), Some(vertex)) = (corner.edges.first(), corner.vertex) else {
        return Ok(None);
    };
    if end != super::BlendEnd::OnEndFace
        || corner.edges.len() != 3
        || pseudo.fillet_edge(rib)?.fillet_edge_type() != FilletEdgeType::FilletXSideFace
    {
        return Ok(None);
    }
    let Some(fil_eu) = corner.solver_eus.as_deref().and_then(<[_]>::first).copied() else {
        return Ok(None);
    };
    let (start, finish) = edge_ends(pseudo, rib)?;
    for fv in [start, finish] {
        let record = pseudo.fillet_vertex(fv)?;
        if record.status() != FilStatus::NoIntRailEu
            || record.point_class() != PointClassType::Edgeuse
        {
            continue;
        }
        let Some(EntityRef::Edgeuse(looked_on)) = record.point_class_object() else {
            continue;
        };
        let side_eu = side_edgeuse_at_vertex(target, corner, looked_on)?;
        let tol_deg = rad_to_deg(corner.tangency_tol_radians);
        if !check_tangential_edgeuse_at_vertex(k, target, side_eu, vertex, tol_deg)? {
            continue;
        }
        let side_faces = [face_of(target, side_eu)?, radial_face(target, side_eu)?];
        let mut other_face = face_of(target, fil_eu)?;
        if side_faces.contains(&other_face) {
            other_face = radial_face(target, fil_eu)?;
        }
        let Some(fit) = max_ball_over_side_edge(k, target, solvers, fil_eu, side_eu, other_face)?
        else {
            continue;
        };
        return Ok(Some(EndRefusal {
            comment: describe_end_past_smooth_side_edge(fit),
            fit,
            edge: eu1::edge(target, fil_eu)?,
            reason: None,
        }));
    }
    Ok(None)
}

/// Not the fork's (#24374): an End on its end face E whose rail on F rolled off F onto a sharp
/// convex edge R of F (#24403's edge contact, [`FilletSolver::rolled_edges`]: the ball rolls on
/// R itself) and was found nowhere on F's side edge (`miss_fv`, `side_eu`). The round's
/// contact line on that side is R, so the round passes through R; where R ends at the side
/// edge's far end P, which lies on E as the side edge does, the round meets E at P and the
/// rail ends there. Its end is placed at P (on the side edge, at P's parameter), as an end the
/// side edge touches is (`MissedEnd::Snapped`), and the End is on E as usual: its rib S ∩ E
/// runs from the other rail's end to P.
///
/// The rail's end is looked for as the ball's contact on the side edge, which a contact held
/// on R meets only at the side edge's end, where R's support ends; and the tests that follow
/// judge the rail from that support, whose point is R's at every angle of its fan, so a ball
/// dropped at P takes whichever normal of the fan the drop gives: the rail was taken as
/// running past P (the fan's normal F's) or as grazing the side edge (the round through P, a
/// cap of no depth), and refused both ways. A concave round's End of mixed convexity (its end
/// rib and the cap's two edges: the round on the L wall, the strip, the lobes) asks it first,
/// before the refusal of a rail passing over its side edge of the other convexity, which judges
/// the ball by F's offset surface (R's pipe) and names the round's own radius less the part's
/// tolerance; the End is then built as one whose rail reaches its side edge.
///
/// Placed only where the traced rail comes to P within the bound the roll-over proves a rail
/// on the edge it rolled onto by (the solver's tolerance and twice R's zone, as its
/// `rail_on_edge` does): a rail ending short of P is left to the tests that follow. Returns
/// whether it was placed; not where no rail of the solver rolled onto an edge or this one did
/// not, the rail's end was not looked for on its side edge, F is not bounded by both R and the
/// side edge, R does not end at the side edge's end away from the corner's vertex, or the rail
/// does not come to it.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without the solver, its edge use, the rail's edge or curve or the side
/// edge's curve; those of the topology lookups and the drops.
#[allow(clippy::too_many_arguments)]
fn end_rail_on_rolled_edge_end(
    k: &Kernel,
    target: &Brep,
    pseudo: &mut FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    miss_fv: VertexId,
    side_eu: EdgeuseId,
) -> Result<bool> {
    use crate::blend::fillet_geom::p4::set_vertex_point;

    let fs = solvers.solver_of_edgeuse(fil_eu)?;
    if fs.rolled_edges.iter().all(Option::is_none)
        || pseudo.fillet_vertex(miss_fv)?.fillet_vertex_type() != FilletVertexType::RailXEdgeuse
    {
        return Ok(false);
    }
    let rail_index = match pseudo.rail_index_of_vertex(fs.first_fillet_geom()?, Some(miss_fv)) {
        Ok(index) => index,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(false),
    };
    let Some(rolled) = fs.rolled_edges.get(rail_index).copied().flatten() else {
        return Ok(false);
    };
    // F, the face the rail rolled off: bounded by R and by the side edge
    let rail_face = face_of(target, solver_edgeuse(fs, rail_index)?)?;
    let side_edge = edge_of(target, side_eu)?;
    if rolled.edge == side_edge
        || !edge::faces(target, side_edge, None)?.contains(&rail_face)
        || !edge::faces(target, rolled.edge, None)?.contains(&rail_face)
    {
        return Ok(false);
    }
    // P: the side edge's end away from the corner's vertex, an end of R
    let rolled_ends = [
        edge::start_vertex(target, rolled.edge)?,
        edge::end_vertex(target, rolled.edge)?,
    ];
    // without the corner's vertex, the far end can't be told from the near one
    if corner.vertex.is_none() {
        return Ok(false);
    }
    let Some(far) = [
        edge::start_vertex(target, side_edge)?,
        edge::end_vertex(target, side_edge)?,
    ]
    .into_iter()
    .flatten()
    .find(|&v| Some(v) != corner.vertex && rolled_ends.contains(&Some(v))) else {
        return Ok(false);
    };
    let p = vertex::point(target, far)?;
    // the traced rail comes to P
    let rail = rail_edge_at(pseudo, miss_fv)?;
    let rail_curve = edge::curve(pseudo.brep(), rail)?.ok_or_else(nul)?;
    let on_rail = rail_curve.drop_point(
        k,
        &rail_curve.natural_interval(),
        p,
        None,
        BIG_DOUBLE,
        None,
        SolverOperation::Minimize,
    )?;
    let tolerance = target.tolerance();
    let zone = tolerance.max(edge::tolerance(target, rolled.edge)?);
    // rounded up: the sum and the product, gamma_2
    let reach =
        (fs.approx_tol_3d.max(tolerance) + 2.0 * zone) * (1.0 + crate::nurbs::math::gamma(2));
    if !on_rail.success
        || !reach.is_finite()
        || on_rail.distance.is_nan()
        || on_rail.distance > reach
    {
        return Ok(false);
    }
    // P's parameter on the side edge
    let on_side = curve_of(target, side_edge)?.drop_point(
        k,
        &edge::interval(target, side_edge)?,
        p,
        None,
        BIG_DOUBLE,
        None,
        SolverOperation::Minimize,
    )?;
    if !on_side.success {
        return Ok(false);
    }
    set_vertex_point(pseudo.brep_mut(), miss_fv, p)?;
    let record = pseudo.fillet_vertex_mut(miss_fv)?;
    record.set_original_t_param(on_side.parameter);
    record.set_status(FilStatus::Processed);
    Ok(true)
}

/// The solvers of a corner's End as the fillet edges' context: a solver by its id, no
/// extended surfaces (a capped End's rib on the end face meets that face as it is), and no
/// rail/rail solve.
pub struct SweptEdgeContext<'a>(&'a dyn SweptSolvers);

impl crate::blend::fillet_geom::p5::FilletEdgeContext for SweptEdgeContext<'_> {
    fn solver(&self, id: FilletSolverId) -> Result<&FilletSolver> {
        self.0.solver(id)
    }
    fn extended_surface(
        &self,
        _corner: &FilletCorner,
        _face: FaceId,
    ) -> Result<Option<&crate::surface::surface::Surface>> {
        Ok(None)
    }
    fn solver_pair_ops_mut(
        &mut self,
        _id1: FilletSolverId,
        _id2: FilletSolverId,
    ) -> Result<(
        &mut dyn crate::blend::fillet_solver::p1::FilletSolverOps,
        &mut dyn crate::blend::fillet_solver::p1::FilletSolverOps,
    )> {
        Err(SolidError::invalid_input(
            OP,
            "an End's edges make no rail/rail solve",
        ))
    }
}

/// Not the fork's: an End on its end face, of one convexity, whose
/// rail on a face F was looked for on F's side edge and found nowhere on it (`miss_fv`, the
/// fork's `SM_FV_NO_INT_RAIL_EU`), the rail not running past the side edge's far end either
/// (`radius_reaching_side_edge_end`). The side edge then leaves the vertex towards the round
/// (a lobe's spline dipping inside its arc's circle) and turns back before it reaches the
/// rail, so the round run on past the vertex, trimmed by the end face E along S ∩ E as an End
/// on its end face is (`docs/generic-blend.md` §3.4: the blend kept, trimmed at the face
/// beyond), never leaves the part through E: S ∩ E is an arch from the other rail's end A
/// that rises towards F's rail and falls back without reaching it, and the trim never closes.
///
/// The End is the same run-on, closed where the arch is nearest the rail: at the station T
/// of F's rail nearest the side edge the round is cut square to its centre line, by the plane
/// P through T. The rail ends at T, S ∩ E ends at the arch's crest D = S ∩ E ∩ P, and the cap
/// is the planar face D, T, Q (Q the side edge's crossing with P): its edges S ∩ P, F ∩ P and
/// E ∩ P. All exact or certified: the fillet surface's sections and traces. The volume
/// removed is continuous with the End on its end face: as the side edge dips to the rail the
/// cap shrinks to nothing and the rail's end goes to Q. Where the side edge touches the rail
/// within the corner's tolerance the rail ends there (`MissedEnd::Snapped`); where it misses
/// by more but the round dips under the edge by less than the tolerance at the crest (the
/// cap would be thinner than the kernel builds; a band of the edge's position as wide as the
/// square root of twice the radius times the tolerance), the End is refused naming the
/// radius whose rail the edge reaches (`MissedEnd::Refused`). Where the side edge is nearest the rail at the
/// vertex itself (it does not dip), P is the plane through the vertex square to the edge and
/// the cap is the smooth End's (`FilletCorner::make_end_at_smooth_vertex`): both rails end on
/// P and the cap's edges run to the vertex.
///
/// The corner's topology is remade here, after its vertices' pass; the End becomes
/// [`super::BlendEnd::Capped`], the caller computes the cap's edges (`calc_end_cap_edges`),
/// and the ribs are the round's sections (`CalcFilletIntSideFace`: S ∩ E, computed here
/// before the cap is the corner's, and S ∩ P on `end_cap`).
///
/// [`MissedEnd::NotTaken`], the corner untouched, where the construction does not apply or
/// is not proved right: an End of mixed convexity or on more than one end face; a side edge
/// the blended edge runs on into tangentially (the smooth End's); a rail end placed
/// elsewhere than on its side edge; the traced rail meeting the side edge after all (the
/// rail's solve missed a crossing the exact curves have: a defect, not this construction's
/// case); or a crest, a crossing or a section that is not found.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without the corner's vertex, solver, faces, rails or curves; those
/// of the convexity test, the curve intersections, the drops, the cap's construction and the
/// pseudo-topology operations.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one construction, its cases in order
fn cap_end_whose_rail_misses_side_edge(
    k: &mut Kernel,
    target: &mut Brep,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    solvers: &dyn SweptSolvers,
    fil_eu: EdgeuseId,
    miss_fv: VertexId,
    side_eu: EdgeuseId,
) -> Result<MissedEnd> {
    use crate::blend::fillet_corner::topology::end_smooth::{cap_plane_through, end_cap_surface};
    use crate::blend::fillet_geom::p1::{CliffHandle, CornerLookup};
    use crate::blend::fillet_geom::p4::{rail_crossing_nearest, set_vertex_point};
    use crate::curve::curve::p8::CurveIntersectOptions;
    use crate::intersect::api_intersectors::intersect_curve_surface;

    // the same-convexity End on one end face: its rib between its two rail ends
    if corner.edges.len() != 1 || corner.vertices.len() != 2 {
        return Ok(MissedEnd::NotTaken);
    }
    let vertex = corner.vertex.ok_or_else(nul)?;
    if !same_convexity_edges(k, target, fil_eu, side_eu, vertex)? {
        return Ok(MissedEnd::NotTaken);
    }
    // not an edge the blended edge runs on into: that End's rail is expected on it, unless
    // a face of the blended edge closes to a point at the vertex (the other rail crosses
    // that face's edge onto the end face first)
    let mut closes = false;
    if let Some(all) = corner.all_eus.as_deref() {
        let tol = rad_to_deg(corner.tangency_tol_radians);
        closes = blend_face_closes_at(k, target, vertex, fil_eu, all, tol)?;
        if !closes
            && !continuing_edges(k, target, vertex, fil_eu, all, tol, &[], true, false)?.is_empty()
        {
            return Ok(MissedEnd::NotTaken);
        }
    }
    // a rail end looked for on its side edge, not one placed on an extended edge or a seam
    if pseudo.fillet_vertex(miss_fv)?.fillet_vertex_type() != FilletVertexType::RailXEdgeuse {
        return Ok(MissedEnd::NotTaken);
    }
    let solver = solvers.solver_of_edgeuse(fil_eu)?;
    let faces = [face_of(target, fil_eu)?, radial_face(target, fil_eu)?];
    let side_faces = [face_of(target, side_eu)?, radial_face(target, side_eu)?];
    // F, the missed rail's face (the side edge bounds it), and E, the end face
    let Some(&rail_face) = faces.iter().find(|f| side_faces.contains(f)) else {
        return Ok(MissedEnd::NotTaken);
    };
    let Some(&end_face) = side_faces.iter().find(|&&f| f != rail_face) else {
        return Ok(MissedEnd::NotTaken);
    };
    let tol = corner.approx_tol_3d;

    // the miss is the geometry's: the traced rail and the side edge do not meet
    let rail = rail_edge_at(pseudo, miss_fv)?;
    let rail_curve = edge::curve(pseudo.brep(), rail)?.ok_or_else(nul)?.clone();
    // the End at the side edge's other end, whose blend this one may meet (#32020)
    let facing = pseudo.fillet_vertex(miss_fv)?.facing_end;
    let pieces = if facing.is_some() {
        side_edge_pieces(k, target, corner, side_eu)?
    } else {
        vec![eu1::edge(target, side_eu)?.ok_or_else(nul)?]
    };
    // Q, the side edge's point nearest the rail, over all its pieces: where a seam lies beside
    // it, the pieces on both sides of the seam have the seam's vertex as their nearest sample
    let mut nearest: Option<(f64, f64, EdgeId)> = None;
    for piece in pieces {
        let curve = edge::evaluation_curve(target, piece)?.ok_or_else(nul)?;
        let ivl = edge::interval(target, piece)?;
        if let Some((gap, t)) = nearest_approach(k, &rail_curve, &curve, &ivl)? {
            if nearest.is_none_or(|(least, _, _)| gap < least) {
                nearest = Some((gap, t, piece));
            }
        }
    }
    let Some((_, t_q, side_edge)) = nearest else {
        return Ok(MissedEnd::NotTaken);
    };
    let side_curve = edge::evaluation_curve(target, side_edge)?.ok_or_else(nul)?;
    let side_ivl = edge::interval(target, side_edge)?;
    let crossings = rail_curve.global_curve_intersect::<NoObject>(
        k,
        &rail_curve.natural_interval(),
        &side_curve,
        &side_ivl,
        tol,
        &CurveIntersectOptions::default(),
    )?;
    if !crossings.as_slice().is_empty() {
        return Ok(MissedEnd::NotTaken);
    }

    // and T, its foot on the rail
    let q = side_curve.evaluate_point(k, t_q)?;
    let (gap, t_t) = rail_gap(k, &rail_curve, q)?;
    let t_pt = rail_curve.evaluate_point(k, t_t)?;
    let at_vertex = vertex::point(target, vertex)?;
    let corner_id = pseudo
        .fillet_vertex(miss_fv)?
        .fillet_corner()
        .ok_or_else(nul)?;
    let geom = solver.first_fillet_geom()?;

    // the side edge touches the rail, to the corner's tolerance: the rail ends there
    if gap <= tol {
        set_vertex_point(pseudo.brep_mut(), miss_fv, q)?;
        let record = pseudo.fillet_vertex_mut(miss_fv)?;
        record.set_original_t_param(t_q);
        record.set_status(FilStatus::Processed);
        return Ok(MissedEnd::Snapped);
    }

    // the side edge is nearest the rail at the vertex: the smooth End's cap, both rails
    // ending on the plane through the vertex square to the edge, its edges to the vertex;
    // where a face of the blended edge closes there, its rail ends on its edge with E and
    // the rib S ∩ E rises from there to the crest on that plane
    if q.distance(at_vertex) <= tol && !closes {
        let cap = end_cap_surface(k, target, corner, solver, fil_eu, vertex, faces)?;
        let rib = *corner.edges.first().ok_or_else(nul)?;
        let rib_start = edge::vertex(pseudo.brep(), rib)?.ok_or_else(nul)?;
        let rib_end = edge::other_vertex(pseudo.brep(), rib, Some(rib_start))?.ok_or_else(nul)?;
        if rib_start == rib_end {
            return Ok(MissedEnd::NotTaken);
        }
        let mut ends: [Option<(Point3, FaceId)>; 2] = [None, None];
        for (slot, &fv) in ends.iter_mut().zip(&[rib_start, rib_end]) {
            let rail_index = pseudo.rail_index_of_vertex(geom, Some(fv))?;
            let mut on_face = None;
            for &face in &faces {
                if solver.find_index_of_rail_on_face(target, Some(face))? == rail_index {
                    on_face = Some(face);
                }
            }
            let face = on_face.ok_or_else(nul)?;
            let curve = edge::curve(pseudo.brep(), rail_edge_at(pseudo, fv)?)?.ok_or_else(nul)?;
            let Some((_, at)) =
                rail_crossing_nearest(k, curve, &cap, at_vertex, solver.approx_tol_3d)?
            else {
                return Ok(MissedEnd::NotTaken);
            };
            *slot = Some((at, face));
        }
        let [Some((at0, face0)), Some((at1, face1))] = ends else {
            return Ok(MissedEnd::NotTaken);
        };
        if face0 == face1 {
            return Ok(MissedEnd::NotTaken);
        }
        // the end rib lies on the cap now, not on the end face (`CalcFilletIntSideFace`
        // lays its UV curve on the rib's original face)
        corner.end_cap = Some(cap);
        pseudo.fillet_edge_mut(rib)?.set_original_face(None);
        for (fv, at, face) in [(rib_start, at0, face0), (rib_end, at1, face1)] {
            set_vertex_point(pseudo.brep_mut(), fv, at)?;
            let record = pseudo.fillet_vertex_mut(fv)?;
            record.set_point_class(PointClassType::Face, Some(EntityRef::Face(face)));
            record.set_fillet_vertex_type(FilletVertexType::RailXExtendedEdgeuse);
            record.set_status(FilStatus::Processed);
        }
        let on_vertex = corner.push_end_cap_loop(
            k,
            pseudo,
            corner_id,
            vertex,
            [rib_start, rib_end],
            [face0, face1],
        )?;
        pseudo.calc_vert_on_vert(on_vertex, target)?;
        if let Some(blend) = corner.blend.as_mut() {
            blend.end = super::BlendEnd::Capped;
        }
        return Ok(MissedEnd::Capped);
    }

    // P: through T, square to the rail there (the round's section plane at T's station: on a
    // surface of revolution the rail's tangent is the centre line's)
    let normal = rail_curve
        .evaluate(k, t_t, 1, true, true)?
        .get(1)
        .copied()
        .ok_or_else(nul)?
        .unitize()?;
    let cap = cap_plane_through(k, target, faces, t_pt, normal)?;
    // Q on P: the side edge's crossing with P nearest its nearest approach
    let cap_domain = cap.natural_uv_domain_with_nurb(k)?;
    let on_cap = cap.global_curve_intersect(
        k,
        [CliffHandle::Curve(&side_curve), CliffHandle::Surface(&cap)],
        &cap_domain,
        &side_curve,
        &side_ivl,
        tol,
    )?;
    let mut q_on_p: Option<(f64, Point3)> = None;
    for sol in on_cap.as_slice() {
        let t = sol.start.param(0)?;
        let p = side_curve.evaluate_point(k, t)?;
        if q_on_p.is_none_or(|(_, best)| p.distance(q) < best.distance(q)) {
            q_on_p = Some((t, p));
        }
    }
    let Some((t_q, q)) = q_on_p else {
        return Ok(MissedEnd::NotTaken);
    };
    // E ∩ P from Q into the round, and D where it meets the round's surface
    let fillet_surface = pseudo
        .geom(geom)?
        .fillet_surface(None)?
        .ok_or_else(nul)?
        .clone();
    let e_surface = crate::topology::face::p2::surface(target, end_face)?
        .ok_or_else(nul)?
        .clone_for_evaluation()?;
    let e_domain = e_surface.natural_uv_domain_with_nurb(k)?;
    let on_e = e_surface.drop_point::<NoObject>(k, q, &e_domain, &DropPointOptions::default())?;
    if !on_e.success {
        return Ok(MissedEnd::NotTaken);
    }
    let n_e = e_surface.evaluate_normal(k, on_e.result_uv, Side::Left, Side::Left)?;
    let mut dir = n_e.cross(normal).unitize()?;
    let s_domain = fillet_surface.natural_uv_domain_with_nurb(k)?;
    let on_s =
        fillet_surface.drop_point::<NoObject>(k, q, &s_domain, &DropPointOptions::default())?;
    if !on_s.success {
        return Ok(MissedEnd::NotTaken);
    }
    let towards = fillet_surface.evaluate_point(k, on_s.result_uv)? - q;
    if dir.dot(towards) < 0.0 {
        dir = -dir;
    }
    let trace = srf_srf_intersection(
        k,
        Some(q),
        None,
        Some(&mut dir),
        None,
        &e_surface,
        &cap,
        tol,
        corner.tangency_tol_radians,
        SrfSrfOptions::default(),
    );
    let trace = match trace {
        Ok(curves) => curves.curve_3d,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => None,
    };
    let Some(trace) = trace else {
        return Ok(MissedEnd::NotTaken);
    };
    let hits = match intersect_curve_surface(k, &trace, &fillet_surface) {
        Ok(hits) => hits,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(MissedEnd::NotTaken),
    };
    let mut d_pt: Option<Point3> = None;
    for &p in &hits.points {
        if d_pt.is_none_or(|best| p.distance(q) < best.distance(q)) {
            d_pt = Some(p);
        }
    }
    let Some(d_pt) = d_pt else {
        return Ok(MissedEnd::NotTaken);
    };
    // the cap's depth (Q to D, how far the round dips under E's edge at the crest) within
    // the tolerance: the cap has no extent, and the rail ends at Q, the side edge's point
    // nearest it, with a tolerance that covers the gap between them (the cap's width, at
    // most the gap whose square is the tolerance's share of the round: the rail's end
    // moved by what the kernel's tolerances allow, not a face too thin to build)
    let depth = d_pt.distance(q);
    let width = q.distance(t_pt);
    if depth <= tol || width <= tol {
        // the rail's own radius: the offset of the solver's surface on its side
        let rail_index = pseudo.rail_index_of_vertex(geom, Some(miss_fv))?;
        let radius = solver
            .surface(rail_index)?
            .ok_or_else(nul)?
            .surface
            .offset_distance()
            .abs();
        return Ok(MissedEnd::Refused(EndRefusal {
            comment: describe_end_edge_grazing_rail(width, radius - width),
            fit: radius - width,
            edge: eu1::edge(target, fil_eu)?,
            reason: None,
        }));
    }

    // the corner remade: the rib A to D on E, the rib D to T on P, the cap's edges T to Q
    // on F and Q to D on E
    let old_rib = *corner.edges.first().ok_or_else(nul)?;
    let a_fv = edge::other_vertex(pseudo.brep(), old_rib, Some(miss_fv))?.ok_or_else(nul)?;
    pseudo.delete_wire_fillet_edge(k, old_rib)?;
    corner.edges.clear();
    set_vertex_point(pseudo.brep_mut(), miss_fv, t_pt)?;
    let record = pseudo.fillet_vertex_mut(miss_fv)?;
    record.set_point_class(PointClassType::Face, Some(EntityRef::Face(rail_face)));
    record.set_fillet_vertex_type(FilletVertexType::RailXExtendedEdgeuse);
    record.set_status(FilStatus::Processed);
    if facing.is_some() {
        corner.met_at = Some([t_pt, d_pt]);
    }
    let d_fv = new_corner_vertex(k, pseudo, corner_id)?;
    set_vertex_point(pseudo.brep_mut(), d_fv, d_pt)?;
    let record = pseudo.fillet_vertex_mut(d_fv)?;
    record.set_point_class(PointClassType::Face, Some(EntityRef::Face(end_face)));
    record.set_fillet_vertex_type(FilletVertexType::Precomputed);
    record.set_status(FilStatus::Processed);
    corner.vertices.push(d_fv);
    let rib_on = |pseudo: &mut FilletBrep,
                  from: VertexId,
                  to: VertexId,
                  face: Option<FaceId>|
     -> Result<EdgeId> {
        let rib = pseudo.make_fillet_edge(Some(from), Some(to), Some(corner_id))?;
        let fe = pseudo.fillet_edge_mut(rib)?;
        fe.set_fillet_edge_type(FilletEdgeType::FilletXSideFace);
        fe.set_original_face(face);
        let prim = eu1::primary_edgeuse(pseudo.brep(), rib)?.ok_or_else(nul)?;
        pseudo.set_edgeuse_fillet_geom(prim, Some(geom))?;
        Ok(rib)
    };
    let rib_e = rib_on(pseudo, a_fv, d_fv, Some(end_face))?;
    let rib_p = rib_on(pseudo, d_fv, miss_fv, None)?;
    corner.edges.push(rib_e);
    corner.edges.push(rib_p);
    // no cap where the blend of the End facing this one goes on from the rib on P
    if facing.is_none() {
        let q_fv = new_corner_vertex(k, pseudo, corner_id)?;
        set_vertex_point(pseudo.brep_mut(), q_fv, q)?;
        let record = pseudo.fillet_vertex_mut(q_fv)?;
        record.set_point_class(PointClassType::Edgeuse, Some(EntityRef::Edgeuse(side_eu)));
        record.set_original_t_param(t_q);
        record.set_fillet_vertex_type(FilletVertexType::Precomputed);
        record.set_status(FilStatus::Processed);
        corner.vertices.push(q_fv);
        for (from, to, face) in [(miss_fv, q_fv, rail_face), (q_fv, d_fv, end_face)] {
            let fe_id = pseudo.make_fillet_edge(Some(from), Some(to), Some(corner_id))?;
            let fe = pseudo.fillet_edge_mut(fe_id)?;
            fe.set_fillet_edge_type(FilletEdgeType::Precomputed);
            fe.set_original_face(Some(face));
            corner.edges.push(fe_id);
        }
    }
    // the rib on E, computed while the end face is still the corner's side face
    {
        let lookup = CornerLookup {
            this: Some((Some(corner_id), &*corner)),
            ..Default::default()
        };
        let context = SweptEdgeContext(solvers);
        pseudo.calc_fillet_int_side_face_with_context_and_error_info(
            k,
            rib_e,
            Some(corner_id),
            lookup,
            &context,
            target,
            None,
        )?;
    }
    corner.end_cap = Some(cap);
    if let Some(blend) = corner.blend.as_mut() {
        blend.end = if facing.is_some() {
            super::BlendEnd::Met
        } else {
            super::BlendEnd::Capped
        };
    }
    Ok(MissedEnd::Capped)
}

/// The fork's `SmBlendCorner::CreateEndPatchOfEnd`'s branch for an End at a smooth vertex
/// (41a39ec): its cap (a copy of the plane with its analytics) is the corner's surface,
/// and its face is made (`MakeFaceBrep`). Returns `false` where the face fails, for the
/// caller to note `SM_FILERR_VERTEX_PROBLEM` ([`SMOOTH_END_CAP_FAILED`]) and return
/// `SM_ERR`.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without cap; those of the copy.
pub fn create_end_cap_patch(
    corner: &mut FilletCorner,
    env: &mut CornerPatchEnv<'_, '_>,
) -> Result<bool> {
    let cap = corner
        .end_cap
        .as_ref()
        .ok_or_else(|| bad_input(OP, CornerInput::EventNotSet, None))?
        .copy_and_add_analytics(env.k)?;
    corner.surfaces.push(cap);
    // a capped End past its vertex has its rib on the end face first: the cap's loop
    // is the rest (the rib on the cap and the cap's two edges)
    let all = corner.edges.clone();
    if all.len() == 4 {
        corner.edges = all.iter().skip(1).copied().collect();
    }
    let made = corner.make_face_brep_with(env);
    corner.edges = all;
    match made {
        Ok(()) => Ok(true),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(false),
    }
}
