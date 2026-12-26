// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p8` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p8::*;
pub(crate) use ::solidcore_geometry5::curve::curve::p8::*;
use crate::methods::*;

use crate::curve::curve::p2::at;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p4::AnalyticOperand;
use crate::curve::curve::p5::memoized_cache_top_box;
use crate::curve::curve_cache::CurveCache;
use crate::error::curve::CurveFailure;
use crate::error::{native_failure, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolveRequest;
use crate::geom::global_solver::SolverOperation;
use crate::geom::global_solver::MAX_SOLVER_TREES;
use crate::geom::solution_array::{
    OperandObject, Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_parallel, are_same, scaled_zero2, ScaledZero};
use crate::geom::tree::Tree;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::{max2, min2, min4, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, ProjectionType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{gamma, NOZ};
use crate::nurbs::nurbs_crv::{crv_accel_bound, crv_point_error, crv_speed_bound};
use crate::profile::profile_scope;

/// The curves a solution object can name (see the module deviations).
pub struct Named<'a, O> {
    pub handles: [Option<O>; 2],
    pub curves: [&'a Curve; 2],
    pub analytic_handles: [Option<O>; 2],
    pub analytic: [Option<&'a Curve>; 2],
}

impl<'a, O: SolutionObject> Named<'a, O> {
    /// The curve named by `obj`, if any.
    pub fn curve_of(&self, obj: Option<O>) -> Option<&'a Curve> {
        if obj == self.handles[0] {
            return Some(self.curves[0]);
        }
        if obj == self.handles[1] {
            return Some(self.curves[1]);
        }
        for (h, c) in self.analytic_handles.iter().zip(self.analytic) {
            if let Some(c) = c {
                if obj == *h {
                    return Some(c);
                }
            }
        }
        None
    }
}

impl Curve {
    /// Not upstream: an upper bound on the speed `|c'(t)|` of [`Curve::evaluate_point`]
    /// for every `t` in `interval`, from the curve's own data (no sampling): the control
    /// points of a B-spline and of the kinds evaluated through one (ellipse, circle,
    /// hyperbola, parabola; [`crv_speed_bound`](crate::nurbs::nurbs_crv)), the power basis
    /// of a Hermite curve, the affine map of a line. `None`, meaning no certified bound,
    /// for the other kinds and where those bounds give none.
    #[must_use]
    pub fn speed_bound(&self, interval: &Extent1d) -> Option<f64> {
        match self.kind() {
            CurveKind::BSpline(c) => b_spline_speed_bound(c, interval),
            CurveKind::Ellipse(c) => b_spline_speed_bound(c.base(), interval),
            CurveKind::Hyperbola(c) => b_spline_speed_bound(c.base(), interval),
            CurveKind::Parabola(c) => b_spline_speed_bound(c.base(), interval),
            CurveKind::Hermite(c) => c.speed_bound(interval),
            CurveKind::Line(c) => c.speed_bound(),
            _ => None,
        }
    }

    /// Not upstream: an upper bound on the acceleration `|c''(t)|` of
    /// [`Curve::evaluate_point`] wherever it exists in `interval`, for a curve whose
    /// derivative is continuous over `interval` (no sampling): the control points of a
    /// B-spline and of the kinds evaluated through one, polynomial or rational
    /// ([`crv_accel_bound`](crate::nurbs::nurbs_crv)), the power basis of a Hermite
    /// curve, and `0` for a line (affine in its parameter, see [`Line`]'s speed bound).
    /// `None`, meaning no certified bound (in particular a curve that is not C1 over
    /// `interval`), for the other kinds and where those bounds give none.
    #[must_use]
    pub fn accel_bound(&self, interval: &Extent1d) -> Option<f64> {
        let spline = |c: &BSplineCurve| crv_accel_bound(c.nurb_ref().ok()?, interval);
        match self.kind() {
            CurveKind::BSpline(c) => spline(c),
            CurveKind::Ellipse(c) => spline(c.base()),
            CurveKind::Hyperbola(c) => spline(c.base()),
            CurveKind::Parabola(c) => spline(c.base()),
            CurveKind::Hermite(c) => c.accel_bound(interval),
            CurveKind::Line(_) => Some(0.0),
            _ => None,
        }
    }

    /// Not upstream: a bound on the error of each coordinate of the point
    /// [`Curve::evaluate_point`] returns at `t`, for the kinds [`Curve::speed_bound`]
    /// bounds; `None` for the others.
    #[must_use]
    pub fn point_error_bound(&self, t: f64) -> Option<f64> {
        let spline = |c: &BSplineCurve| crv_point_error(c.nurb_ref().ok()?);
        match self.kind() {
            CurveKind::BSpline(c) => spline(c),
            CurveKind::Ellipse(c) => spline(c.base()),
            CurveKind::Hyperbola(c) => spline(c.base()),
            CurveKind::Parabola(c) => spline(c.base()),
            CurveKind::Hermite(c) => c.point_error(t),
            CurveKind::Line(c) => c.point_error(t),
            _ => None,
        }
    }
}

/// The top box of the tree of the cache [`build_cache`] would return for `curve` at
/// `zone_tol_3d`, read from the curve's memo when it holds that build (not upstream,
/// #14453); `None` when it does not, or the tree has no top node. A memo hit copies the
/// tree with every box as it is ([`crate::geom::tree::Tree::retag_curve_tree`]), so this
/// is the box the tree of that cache has.
pub fn memoized_top_box(k: &Kernel, curve: &Curve, zone_tol_3d: Option<f64>) -> Option<Extent3d> {
    memoized_cache_top_box(k, curve, zone_tol_3d.or_else(|| curve.owner_zone_tol_3d()))
}

/// The cache tree (`GetTree`, `NER`).
pub fn cache_tree<O: SolutionObject>(cache: &CurveCache<O>) -> Result<&Tree<O>> {
    cache.tree().ok_or_else(built_cache_defect)
}

/// The stand-in objects of a curve/curve solve whose caller names none: this curve,
/// the other curve (the same object when `other` is this curve, as upstream's
/// pointers) and their caches' analytic replacements (reporting the natural
/// interval of the curve they replace).
pub fn operand_handles(this: &Curve, other: &Curve) -> [OperandObject; 4] {
    let this_ivl = this.natural_interval();
    let other_ivl = other.natural_interval();
    if core::ptr::eq(core::ptr::from_ref(this), core::ptr::from_ref(other)) {
        [
            OperandObject::Curve(0, this_ivl),
            OperandObject::Curve(0, this_ivl),
            OperandObject::Curve(2, this_ivl),
            OperandObject::Curve(2, this_ivl),
        ]
    } else {
        [
            OperandObject::Curve(0, this_ivl),
            OperandObject::Curve(1, other_ivl),
            OperandObject::Curve(2, this_ivl),
            OperandObject::Curve(3, other_ivl),
        ]
    }
}

impl Curve {

    /// Phase 2 of [`Curve::global_curve_intersect`]: marks every range solution next
    /// to or containing a point solution (by the point's subdivision spans) for
    /// removal when short (else marks the point when it is inside the range, or close
    /// to an end and twice worse), then compresses the array, turning culled ranges
    /// with exact ends into point solutions.
    pub fn cull_ranges_near_points<O: SolutionObject>(
        sols: &mut SolutionArray<O>,
        tree1: &Tree<O>,
        tree2: &Tree<O>,
        interval: &Extent1d,
    ) -> Result<()> {
        let num_sols = sols.len();
        let mut cull = vec![false; num_sols];
        let mut compress = false;

        // search for interval solutions
        for ii in 0..num_sols {
            let inv_sol = sol_at(sols, ii)?;

            // skip point-solutions solutions
            if inv_sol.solution_type != SolutionType::RangeOfValues {
                continue;
            }

            let inv_start = inv_sol.start;
            let inv_end = inv_sol.end;
            let mut inv_span1 = Extent1d::new();
            inv_span1.add_value(inv_start.parameters[0]);
            inv_span1.add_value(inv_end.parameters[0]);
            let mut inv_span2 = Extent1d::new();
            inv_span2.add_value(inv_start.parameters[1]);
            inv_span2.add_value(inv_end.parameters[1]);

            // search for point solutions within or adjacent to this interval solution
            for jj in 0..num_sols {
                if ii == jj {
                    continue;
                }

                let pt_sol = sol_at(sols, jj)?;

                // skip interval solutions
                if pt_sol.solution_type != SolutionType::SingleValue {
                    continue;
                }

                let pt_start = pt_sol.start;

                // Get the cache subdivision intervals containing this point if
                // available
                let pt_ivl1 = match pt_sol.nodes[0] {
                    Some(n) => tree1.curve_aux(tree1.node(n)?)?.interval,
                    None => Extent1d::from_min_max(pt_start.parameters[0], pt_start.parameters[0]),
                };
                let pt_ivl2 = match pt_sol.nodes[1] {
                    Some(n) => tree2.curve_aux(tree2.node(n)?)?.interval,
                    None => Extent1d::from_min_max(pt_start.parameters[1], pt_start.parameters[1]),
                };

                // check for overlap between Interval SolSpan and Point SubDivisionSpan
                // (a disjoint intersection is Init())
                let xsect1 = pt_ivl1
                    .intersect(&inv_span1)
                    .unwrap_or_else(|_| Extent1d::new());
                let xsect2 = pt_ivl2
                    .intersect(&inv_span2)
                    .unwrap_or_else(|_| Extent1d::new());

                if xsect1.is_init() || xsect2.is_init() {
                    continue;
                }

                // Now InvSpan is adjacent to or contains solution or its sub-division
                // end-points. Delete the range interval only if it's 'short': 1/1000
                // of the whole domain.
                let close_param = interval.length() / 1000.0;

                if inv_span1.length() < close_param {
                    // Delete the range interval.
                    if let Some(c) = cull.get_mut(ii) {
                        *c = true;
                    }
                    compress = true;
                } else {
                    // Range is long enough. See about deleting the point solution.
                    let pt_param1 = pt_sol.start.parameters[0];
                    let delete_point = if pt_param1 < inv_span1.min() {
                        let dist = inv_span1.min() - pt_param1;
                        dist < close_param
                            && pt_sol.start.solution_value > 2.0 * inv_start.solution_value
                    } else if pt_param1 > inv_span1.max() {
                        let dist = pt_param1 - inv_span1.max();
                        dist < close_param
                            && pt_sol.start.solution_value > 2.0 * inv_end.solution_value
                    } else {
                        // Point sol is inside the range sol: delete it.
                        true
                    };
                    if delete_point {
                        if let Some(c) = cull.get_mut(jj) {
                            *c = true;
                        }
                        compress = true;
                    }
                }

                if cull.get(ii).copied().unwrap_or(false) {
                    break;
                }

                // quit searching when point solutions get past interval solutions
                if pt_start.parameters[0] > inv_span1.max()
                    || pt_start.parameters[1] > inv_span2.max()
                {
                    break;
                }
            }
        }

        // compress the solutions array to remove all unwanted interval solutions;
        // culled ranges with very accurate ends become point solutions.
        if compress {
            let mut next_index = 0;
            let mut ii = 0;
            while ii < sols.len() {
                // omit solutions to drop
                if cull.get(ii).copied().unwrap_or(false) {
                    let mut sol = sol_at(sols, ii)?;
                    // except when endPoints are good enough to keep
                    if sol.solution_type == SolutionType::RangeOfValues {
                        let start_dev = sol.start.solution_value;
                        let end_dev = sol.end.solution_value;

                        if start_dev < EFF_ZERO && end_dev < EFF_ZERO {
                            // change range solution into 2 point solutions
                            let mut first = sol;
                            first.solution_type = SolutionType::SingleValue;
                            sol.solution_type = SolutionType::SingleValue;
                            sol.start = sol.end;
                            put_at(sols, ii, &sol)?;
                            sols.insert_at(ii + 1, &first, 1);
                            if let Some(c) = cull.get_mut(ii) {
                                *c = false;
                            }
                            let at = (ii + 1).min(cull.len());
                            cull.insert(at, false);
                        } else if start_dev < EFF_ZERO {
                            // change range solution into point solution
                            sol.solution_type = SolutionType::SingleValue;
                            put_at(sols, ii, &sol)?;
                            if let Some(c) = cull.get_mut(ii) {
                                *c = false;
                            }
                        } else if end_dev < EFF_ZERO {
                            // change range solution into point solution
                            sol.solution_type = SolutionType::SingleValue;
                            sol.start = sol.end;
                            put_at(sols, ii, &sol)?;
                            if let Some(c) = cull.get_mut(ii) {
                                *c = false;
                            }
                        } else {
                            // all done with this solution - omit it
                            ii += 1;
                            continue;
                        }
                    } else {
                        // all done with this solution - omit it
                        ii += 1;
                        continue;
                    }
                }

                // move current solution to next open array spot
                if ii != next_index {
                    let s = sol_at(sols, ii)?;
                    put_at(sols, next_index, &s)?;
                }
                next_index += 1;
                ii += 1;
            }

            // Set the array size after discarding unwanted interval solutions.
            if !sols.is_empty() {
                sols.set_size(next_index);
            }
        }
        Ok(())
    }
}

/// Methods of [`StretchSpline`] that need more than its own crate has.
pub trait StretchSplineInGeometry6: Sized {
    fn of(curve: &Curve, lo: f64, hi: f64, projected: bool) -> Option<Self>;
    fn of_up_to(curve: &Curve, lo: f64, hi: f64, projected: bool, most: usize) -> Option<Self>;
}

impl StretchSplineInGeometry6 for StretchSpline {
    /// The spline of `curve` over `[lo, hi]`, or `None` (no certificate) for other curve
    /// kinds (offset, on-surface, composite, perspective or rotation projections, a
    /// projection of a projection), a stretch outside the curve's knots, more than
    /// [`MAX_STRETCH_POINTS`] points, a 2D curve, or anything not finite or a weight not
    /// positive.
    fn of(curve: &Curve, lo: f64, hi: f64, projected: bool) -> Option<Self> {
        Self::of_up_to(curve, lo, hi, projected, MAX_STRETCH_POINTS)
    }

    /// [`StretchSpline::of`] with at most `most` control points in place of
    /// [`MAX_STRETCH_POINTS`] (for a certificate whose work grows only with their count).
    fn of_up_to(curve: &Curve, lo: f64, hi: f64, projected: bool, most: usize) -> Option<Self> {
        if !(lo.is_finite() && hi.is_finite() && lo <= hi) {
            return None;
        }
        let spline = match curve.kind() {
            CurveKind::BSpline(c) => Self::of_nurb(c.nurb_ref().ok()?, lo, hi, most)?,
            CurveKind::Ellipse(c) => Self::of_nurb(c.base().nurb_ref().ok()?, lo, hi, most)?,
            CurveKind::Parabola(c) => Self::of_nurb(c.base().nurb_ref().ok()?, lo, hi, most)?,
            CurveKind::Hyperbola(c) => Self::of_nurb(c.base().nurb_ref().ok()?, lo, hi, most)?,
            CurveKind::Line(l) => {
                // affine in the parameter: the segment between its points at the ends of
                // the stretch, each computed from `point + s vector scale` (a few
                // rounded operations on each coordinate)
                if lo >= hi {
                    return None;
                }
                let anchor = l.line_point().length();
                let end = |t: f64| -> Option<(Vec3, f64, f64)> {
                    let p = *l.evaluate(t, 0).first()?;
                    Some((p, 1.0, 4.0 * gamma(16) * (anchor + p.length())))
                };
                Self {
                    knots: vec![lo, lo, hi, hi],
                    degree: 1,
                    points: vec![end(lo)?, end(hi)?],
                    rational: false,
                }
            }
            CurveKind::Hermite(h) => {
                // the power basis `P1 + t (D1 + t (C + t D))` in Bernstein form on [0, 1]
                if !(0.0 <= lo && hi <= 1.0) {
                    return None;
                }
                let (p, d1) = (h.start_point(), h.start_derivative());
                let (c, d) = h.power_basis();
                let err = 4.0 * gamma(6) * (p.length() + d1.length() + c.length() + d.length());
                let bezier = [
                    p,
                    p + d1 * (1.0 / 3.0),
                    p + (d1 * 2.0 + c) * (1.0 / 3.0),
                    p + d1 + c + d,
                ];
                Self {
                    knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                    degree: 3,
                    points: bezier.iter().map(|&b| (b, 1.0, err)).collect(),
                    rational: false,
                }
            }
            CurveKind::Projected(pc)
                if pc.proj_type() == ProjectionType::Parallel && !projected =>
            {
                // `x - n ((x - o) . n)` is affine: the control points map by it (in
                // homogeneous form, `x w - n ((x w - o w) . n)`)
                let base = Self::of_up_to(pc.curve(), lo, hi, true, most)?;
                let (n, o) = (pc.proj_vec(), pc.proj_point());
                let stretch = 1.0 + n.dot(n);
                let points = base
                    .points
                    .iter()
                    .map(|&(x, w, err)| {
                        let y = x - n * (x - o * w).dot(n);
                        let size = x.length() + w * o.length();
                        (y, w, (2.0 * err + 8.0 * gamma(8) * size) * stretch)
                    })
                    .collect();
                Self { points, ..base }
            }
            _ => return None,
        };
        let finite = spline.points.iter().all(|&(x, w, err)| {
            x.x.is_finite()
                && x.y.is_finite()
                && x.z.is_finite()
                && w.is_finite()
                && w > 0.0
                && err.is_finite()
        });
        finite.then_some(spline)
    }
}

/// The quadratic `G(x) = ((x - c) . X)² + ((x - c) . Y)² - 1` that an ellipse (or its
/// parallel projection) lies on, as three linear forms of the homogeneous point
/// `(x w, w)`: `l1 = (x w - c w) . X`, `l2 = (x w - c w) . Y`, `l3 = w`, and
/// `w² G = l1² + l2² - l3²`. `X` and `Y` are the axes over the radii; for a projection along `n` the point
/// is first moved along `n` into the ellipse's plane (normal `N`), which folds into the
/// axes: `X - N (n . X) / (n . N)`. Any computed `c`, `X`, `Y` serve: the certificate
/// bounds `G` over the conic's own stretch rather than assuming it vanishes there.
fn conic_forms(curve: &Curve) -> Option<(Vec3, Vec3, Vec3)> {
    let (ellipse, along) = match curve.kind() {
        CurveKind::Ellipse(e) => (e, None),
        CurveKind::Projected(pc) if pc.proj_type() == ProjectionType::Parallel => {
            match pc.curve().kind() {
                CurveKind::Ellipse(e) => (e, Some(pc.proj_vec())),
                _ => return None,
            }
        }
        _ => return None,
    };
    let place = ellipse.position();
    let (c, x_axis, y_axis) = (place.origin(), place.x_axis(), place.y_axis());
    let (rx, ry) = (ellipse.x_radius(), ellipse.y_radius());
    if !(above(rx, 0.0) && above(ry, 0.0)) {
        return None;
    }
    let (mut x, mut y) = (x_axis * (1.0 / rx), y_axis * (1.0 / ry));
    if let Some(n) = along {
        let normal = x_axis.cross(y_axis);
        let d = n.dot(normal);
        if !above(d.abs(), 1e-3 * n.length() * normal.length()) {
            return None;
        }
        x = x - normal * (n.dot(x) / d);
        y = y - normal * (n.dot(y) / d);
    }
    let finite = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
    (finite(c) && finite(x) && finite(y)).then_some((c, x, y))
}

/// Not upstream (WR-647): the third certificate of [`curves_meet_at_most_once`], for a
/// conic `a` (an ellipse or its parallel projection) against `b` (two equal circles a
/// little apart cross at a small angle, too small against their turning over the stretch
/// for cones or slopes). Every point of `a` over its stretch has `|G| <= eps` (the bound
/// of `w² G`'s Bezier coefficients over its pieces, over the least weight squared); a
/// meeting is a point of `b` with `|G| <= eps`, so `|w² G(b(u))| <= eps w_max²`. When the
/// Bezier coefficients of `w² G(b)` over every piece of `b`'s stretch strictly increase (or
/// strictly decrease) in turn, `w² G(b)` is strictly monotone over it and the meetings lie
/// in one interval of `b`'s parameter where it is within `eps w_max²` of zero: one contact.
/// Each span's part of `b`'s stretch is cut into 1, 2, 4, ... pieces, up to
/// [`MAX_SLOPE_PIECES`] in all.
pub fn conic_parts(a: &Curve, a_stretch: (f64, f64), b: &Curve, b_stretch: (f64, f64)) -> bool {
    let Some(forms) = conic_forms(a) else {
        return false;
    };
    let (Some(sa), Some(sb)) = (
        StretchSpline::of(a, a_stretch.0, a_stretch.1, false),
        StretchSpline::of(b, b_stretch.0, b_stretch.1, false),
    ) else {
        return false;
    };
    // eps: |G| over a's stretch (its curve lies in the hull of its Bezier coefficients)
    let Some(pieces_a) = sa.homogeneous_pieces(a_stretch.0, a_stretch.1, 1) else {
        return false;
    };
    let mut bound: f64 = 0.0;
    let mut least_w = f64::INFINITY;
    for piece in &pieces_a {
        let Some(coef) = conic_coefficients(forms, piece) else {
            return false;
        };
        for (v, e) in coef {
            bound = max2(bound, v.abs() + e);
        }
        for &(_, w, _, ew) in piece {
            least_w = min2(least_w, w - ew);
        }
    }
    if !(above(least_w, 0.0) && bound.is_finite()) {
        return false;
    }
    let spans = sb.spans(b_stretch.0, b_stretch.1).len();
    let mut m = 1;
    while spans * m <= MAX_SLOPE_PIECES {
        let monotone = sb
            .homogeneous_pieces(b_stretch.0, b_stretch.1, m)
            .and_then(|pieces| {
                let mut side = 0.0;
                for piece in &pieces {
                    let coef = conic_coefficients(forms, piece)?;
                    for pair in coef.windows(2) {
                        let [(v0, e0), (v1, e1)] = pair else {
                            return None;
                        };
                        let step = v1 - v0;
                        let err = (e0 + e1 + gamma(1) * step.abs()) * (1.0 + gamma(1));
                        let sign = if above(step, err) {
                            1.0
                        } else if above(-step, err) {
                            -1.0
                        } else {
                            return None;
                        };
                        if side != 0.0 && sign != side {
                            return None;
                        }
                        side = sign;
                    }
                }
                Some(())
            })
            .is_some();
        if monotone {
            return true;
        }
        m *= 2;
    }
    false
}
