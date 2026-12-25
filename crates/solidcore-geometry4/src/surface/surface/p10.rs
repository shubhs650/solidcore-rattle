// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p10` has in this crate, besides all that the crates below have under this name.


use core::cell::RefCell;
use std::sync::Arc;

use super::certified_line;
use super::p1::is_surface_cache_owner;
use super::p1::surface_to_evaluate;
use super::p2::original_surface;
use super::p2::TsectCurveType;
use super::p4;
use super::p6::{CurveIntersection, RangeTangentPoint};
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::line::Line;
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::LineHit as BoxHit;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::SolverOperation;
use crate::geom::pseudo_box::LineHit as PseudoHit;
use crate::geom::solution_array::{
    Contact, SideRecord, Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
    SortKey,
};
use crate::geom::tol::{are_same, scaled_zero2};
use crate::geom::tree::{AuxDataType, NodeId, Tree};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::Point3;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::topology::ObjectHandle;

pub const OP_LSI: &str = "surface::surface::p10::LsiGlobalSolver::local_solve_branch";
pub const OP_COMBINE: &str = "surface::surface::p10::global_curve_intersect_combine_solutions";

/// `SM_BIG_ULONG`: no solution index yet.
pub const NO_INDEX: usize = usize::MAX;

/// Upstream's guess arrays (`SmPoint2d sUVGuesses[6]`).
pub const MAX_GUESSES: usize = 6;

/// The outputs of `sm_ClassifyCurveSurfaceXSectPoint`.
pub struct XsectPointClass {
    /// `bFoundGuess`, `rsNewUVGuess`, `rdNewTGuess`.
    pub guess: Option<(Point2, f64)>,
    /// `rePointType`.
    pub point_type: TsectCurveType,
}

/// The outputs of `SmSurface::DropPoint` used here: `rbSuccess` and `rdGap`.
pub struct DroppedPoint {
    pub success: bool,
    pub gap: f64,
}

// ---- helpers -----------------------------------------------------------------------------------

/// `SM_IS_BETWEEN(c, a, b)`: `c` strictly inside the open interval between `a` and
/// `b` shrunk by their scaled zero.
pub fn is_between(c: f64, a: f64, b: f64) -> bool {
    let z = scaled_zero2(&a, &b);
    ((a + z) < c && c < (b - z)) || ((b + z) < c && c < (a - z))
}

/// `continuity <= SM_CT_C0`.
pub fn at_most_c0(c: ContinuityType) -> bool {
    (c as i32) <= ContinuityType::C0 as i32
}

/// Parameter `i` of a solution end (`m_adParameters[i]`).
pub fn p(end: &SolutionEnd, i: usize) -> Result<f64> {
    end.param(i)
}

/// Sets parameter `i` of a solution end.
pub fn set_p(end: &mut SolutionEnd, i: usize, v: f64) -> Result<()> {
    *end.param_mut(i)? = v;
    Ok(())
}

/// The count and parameters of an `IntersectLine` whose status upstream ignores (an
/// invalid input leaves the count at zero).
pub fn box_hit(hit: &Result<BoxHit>) -> Option<(f64, f64)> {
    match *hit {
        Ok(BoxHit::Touch { t }) => Some((t, t)),
        Ok(BoxHit::Through { enter, exit }) => Some((enter, exit)),
        Ok(BoxHit::Miss) | Err(_) => None,
    }
}

/// [`box_hit`] for a pseudo box.
pub fn pseudo_hit(hit: &Result<PseudoHit>) -> Option<(u32, f64, f64)> {
    match *hit {
        Ok(PseudoHit::Graze(t)) => Some((1, t, t)),
        Ok(PseudoHit::Segment(enter, exit)) => Some((2, enter, exit)),
        Ok(PseudoHit::Miss) | Err(_) => None,
    }
}

// ---- SmLSIGlobalSolver::LocalSolve -------------------------------------------------------------

/// The seeds a side of a leaf's grid with "Certify geometry" off
/// ([`LsiGlobalSolver::add_sampled_roots`]).
pub const SAMPLED_SEEDS: usize = 3;

/// The least sine of the angle between the line and the surface's tangent plane at a
/// crossing [`LsiGlobalSolver::add_sampled_roots`] adds.
pub const SAMPLED_MIN_SINE: f64 = 1.0e-3;

/// A leaf whose guesses ran, kept for [`CertifiedLsi::certified_pass`]: what
/// [`LsiGlobalSolver::local_solve_branch`] had made of the leaf when it started its
/// guesses (not upstream).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CertifiedLeaf<O> {
    pub owner: Option<crate::geom::tree::TreeOwner>,
    pub parent: O,
    pub domain: Extent2d,
    pub interval: Extent1d,
    pub conts: [[ContinuityType; 2]; 3],
    pub nodes: [Option<NodeId>; 2],
    /// Whether the leaf lies wholly inside the face
    /// ([`super::p1::is_node_inside`]).
    pub inside: bool,
    /// Whether a guess's crossing passed the filter and the patch's normal map shows no
    /// other (the leaf solve's own "no further intersection" decision): read only with
    /// "Certify geometry" off ([`LsiGlobalSolver::add_sampled_roots`]), which searches
    /// no such leaf again.
    pub single: bool,
}

/// What the traversal of a solve with the certified pass keeps (not upstream): the leaves
/// whose guesses ran, and the strips of the leaves and subtrees it culled by the line's
/// distance or parameter (a slab or sphere test of boxes, no proof), each the culled
/// domain met with the solve's, for [`certified_line::enclose_strip`]. A leaf outside the
/// face or the solve's domain is no cull here: no hit there counts.
#[derive(Debug, Clone, PartialEq)]
pub struct Kept<O> {
    pub leaves: Vec<CertifiedLeaf<O>>,
    /// The culled strips.
    pub strips: Vec<Extent2d>,
    /// Culls whose domain could not be placed (a subtree's node with no domain in the
    /// cache): nothing encloses them, and the whole line is undecided.
    pub unplaced: usize,
}

impl<O> Default for Kept<O> {
    fn default() -> Self {
        Self {
            leaves: Vec::new(),
            strips: Vec::new(),
            unplaced: 0,
        }
    }
}

/// Keeps the culled leaf `domain` (already met with the solve's) as a strip of `keep`
/// (when kept).
pub fn keep_strip<O>(keep: &mut Option<&mut Kept<O>>, domain: Extent2d) {
    if let Some(kept) = keep.as_deref_mut() {
        kept.strips.push(domain);
    }
}

/// Where a culled subtree's strip lies (not upstream).
pub enum CullStrip {
    /// Its node's domain met with the solve's.
    At(Extent2d),
    /// Outside the solve's domain, or a sliver of it, as a leaf there is: no cull.
    Outside,
    /// Its node has no domain in the cache.
    Unplaced,
}

/// (Not upstream) The curve parameter spans `[lo, hi]` of the solutions the combination
/// replaces by the curve's drop onto the surface (those not `carried` over: a range, or a
/// point tangent to the surface) that carry a limit root mark ([`Solution::limit_root`]):
/// what they stood for may hold one of two crossings whose other is unreported.
pub fn replaced_limit_spans<O>(solutions: &[Solution<O>], carried: &[bool]) -> Vec<[f64; 2]> {
    solutions
        .iter()
        .zip(carried.iter().copied().chain(core::iter::repeat(false)))
        .filter(|(s, kept)| s.limit_root && !kept)
        .map(|(s, _)| {
            let t0 = s.start.parameters.first().copied().unwrap_or(f64::NAN);
            let t1 = if s.solution_type == SolutionType::RangeOfValues {
                s.end.parameters.first().copied().unwrap_or(t0)
            } else {
                t0
            };
            [t0.min(t1), t0.max(t1)]
        })
        .collect()
}

/// (Not upstream) Whether a range of the drop over the curve parameters `[t0, t1]` takes the
/// limit root mark of the replaced marked `spans`: with `widen` (the tolerance as a stretch
/// of the curve's parameter, exact where the curve's speed is constant), where it meets one
/// of them widened by it; without (a curve whose speed varies, where no single stretch of
/// parameter holds the tolerance everywhere), wherever any span is marked. A span or a range
/// that is not finite meets everything.
pub fn drop_range_marked(spans: &[[f64; 2]], t0: f64, t1: f64, widen: Option<f64>) -> bool {
    let Some(widen) = widen else {
        return !spans.is_empty();
    };
    let (lo, hi) = (t0.min(t1), t0.max(t1));
    spans.iter().any(|&[a, b]| {
        let finite = [a, b, lo, hi, widen].iter().all(|x| x.is_finite());
        !finite || (lo <= b + widen && a - widen <= hi)
    })
}

/// (Not upstream) The limit root marks ([`Solution::limit_root`]) of the solutions of the
/// combination's second phase once its culls are made: `marks` before them, and each cull as
/// `(culled, the solution it was culled for)`. The solutions the culls join (culled ones and
/// what they were culled for, through chains) share one mark, the OR of theirs, so that a
/// survivor carries every mark that reached it whatever order the culls were made in.
pub fn absorbed_marks(marks: &[bool], absorbed: &[(usize, usize)]) -> Vec<bool> {
    let n = marks.len();
    let mut parent: Vec<usize> = (0..n).collect();
    let root = |parent: &mut Vec<usize>, mut i: usize| {
        while let Some(&up) = parent.get(i) {
            if up == i {
                break;
            }
            // (path halving)
            let grand = parent.get(up).copied().unwrap_or(up);
            if let Some(slot) = parent.get_mut(i) {
                *slot = grand;
            }
            i = grand;
        }
        i
    };
    for &(a, b) in absorbed {
        if a >= n || b >= n {
            continue;
        }
        let (ra, rb) = (root(&mut parent, a), root(&mut parent, b));
        if let Some(slot) = parent.get_mut(ra) {
            *slot = rb;
        }
    }
    let mut set_mark = vec![false; n];
    for (i, &m) in marks.iter().enumerate() {
        let r = root(&mut parent, i);
        if let Some(slot) = set_mark.get_mut(r) {
            *slot |= m;
        }
    }
    (0..n)
        .map(|i| {
            let r = root(&mut parent, i);
            set_mark.get(r).copied().unwrap_or(false)
        })
        .collect()
}
