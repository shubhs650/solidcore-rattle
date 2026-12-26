// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! (not upstream) Whether one curve stays within a distance of another over an interval of
//! each, certified: an enclosure of the two curves as defined, rounding included, never
//! samples.
//!
//! Upstream: none. `SmTools::FindCoincidentEdge` ([`crate::geom::tools::find_coincident_edge`])
//! samples the distance at 30 points; a decision that two curves are one edge needs every
//! point of each within the tolerance of the other (docs/booleans.md, "One edge or two").
//!
//! | Rust                       | Kind                                                    |
//! |----------------------------|---------------------------------------------------------|
//! | [`Curve::proved_near`]     | a line, a B-spline, and a conic by its rational B-spline |
//! | [`Curve::proved_together`] | both ways                                               |
//! | [`Curve::proved_overlap`]  | where two curves run together, the run proved both ways |
//!
//! **A tube.** A piece of a curve is enclosed by its chord and a radius `rho`: every point
//! of the piece lies within `rho` of the chord's segment. A line's piece is its segment,
//! `rho` the rounding of its ends ([`Line::segment_over`](crate::curve::line::Line::segment_over)).
//! A B-spline's piece within a knot span lies in the convex hull of its Bezier control
//! points (positive weights; Piegl and Tiller, *The NURBS Book*, 2nd ed., §4.4), read off
//! the span by blossoming on the piece's own interval with a derived rounding bound
//! ([`Span::hull`]); the distance to a segment is convex, so `rho` is the largest distance
//! of a control point from the chord, plus the points' rounding. A piece over several knot
//! spans takes the points of each span's part against the one chord between its ends.
//!
//! At a full-multiplicity interior knot, the one-sided endpoints must coincide for a
//! piece touching the knot to receive a tube.
//!
//! The converse holds too: the piece is a continuous path between the chord's ends (to
//! their rounding `e`) within `rho` of the chord, so its projection onto the chord's line
//! covers the chord but for `e` at each end, and the point of the piece above a point of
//! the chord is within `rho` of it. Every point of the chord is within `rho` of the piece,
//! `rho` taken at least `2e`.
//!
//! **The bound.** For a piece of `A` with tube `(S_A, rho_A)` and a piece of `B` with tube
//! `(S_B, rho_B)`: a point of the piece of `A` is within `rho_A` of `S_A`; a point of `S_A`
//! is no farther from `S_B` than the farther of its two ends (convexity again); a point of
//! `S_B` is within `rho_B` of the piece of `B`. So the piece of `A` lies within
//! `rho_A + max(d(a_0, S_B), d(a_1, S_B)) + rho_B` of `B`, each distance an upper bound
//! (the foot's parameter is clamped to the segment, so its rounding only moves the foot
//! along the segment; the difference and the norm round by `gamma_4`).
//!
//! **The search.** `A`'s interval is cut at its knots, and each piece is tried against the
//! piece of `B` between the feet of its two ends (`B`'s own point drop: only a guess of
//! where to look, any piece of `B` inside its interval gives a true bound). A piece whose
//! bound exceeds the radius is halved, at most [`DEPTH`] times and [`MAX_PIECES`] pieces
//! in all; past that nothing is proved. A tube's radius falls with the square of its
//! length (the sagitta), so pieces whose curves run `d` apart are proved within any radius
//! above `d` once they are about `sqrt(8 R (radius - d))` long, `R` their radius of
//! curvature.
//!
//! **A seam.** A closed curve's two ends are one point, its seam, and a point about the seam
//! drops on either end of its interval. Where the other curve is closed within the radius
//! (its ends within the radius of each other), the piece of it between two feet may run
//! either way round: between the feet, or from the higher foot to the interval's end and
//! from its start to the lower one. Each of those parts is a piece of the other curve, so
//! each gives a true bound and the least is kept. This curve is cut where the other's seam
//! drops on it, so that no piece of it runs past the other's seam and the pieces on either
//! side are each faced by one of those parts (#18163).
//!
//! **The run.** Two curves that run together over part of each (two sheets' edges along one
//! seam, one shorter or shifted along the other) meet over a run whose ends are ends of the
//! curves: at each end of the run, one curve ends on the other. [`Curve::proved_overlap`] drops
//! each curve's two ends on the other; the ends that land within the radius bound the run
//! (on this curve, the first and last of them by its parameter), and the run is then proved by
//! [`Curve::proved_together`] over its two intervals. The drops only find where to look: a run
//! is reported only as proved, or as found and not proved.
//!
//! **A loop.** Where the first and last of those ends lie within the radius of each other, the
//! run's two ends are one point. Between them this curve either stays at that point (the
//! curves touch) or goes round a loop back to it: the whole of a closed curve, whose two ends
//! are its seam (#18163). Its parameters alone cannot tell which: two closed curves that touch
//! where both their seams are have both of each curve's ends at the point of contact, as two
//! coincident ones do. The middle of the run's interval tells: a loop leaves the ball of the
//! radius about its ends there, and runs along the other curve only if the middle lies within
//! the radius of it. The run then spans the ends' parameters on each curve (on a closed curve
//! the seam's foot may fall at either end of its interval, so the first and last ends by this
//! curve's parameter need not hold the other's), and the other runs the loop's way where their
//! tangents at the middle and its foot agree.
//!
//! Deviations: not a port. Curves of other kinds (offset, composite, iso, projected and
//! curve-on-surface curves, a Hermite curve, a conic without its B-spline) have no hull
//! here, and nothing is proved for them. No recursion: the pieces wait on a stack bounded
//! by [`MAX_PIECES`].
pub(crate) use ::solidcore_geometry4::curve::proximity::*;
pub(crate) use ::solidcore_geometry5::curve::proximity::*;
pub(crate) use ::solidcore_geometry6::curve::proximity::*;
pub(crate) use ::solidcore_geometry7::curve::proximity::*;
pub(crate) use ::solidcore_geometry8::curve::proximity::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::length_bound::Span;
use crate::error::Result;
use crate::geom::certified::{next_down, next_up};
use crate::geom::context::ProofWork;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::gamma;

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part14: Sized {
    fn crossing_reach(
        &self,
        k: &Kernel,
        t: f64,
        edge: &Self,
        s: f64,
        p: Vec3,
        tolerance: f64,
    ) -> Result<Option<f64>>;
    #[allow(clippy::too_many_arguments)]
    fn crossing_reach_within(
        &self,
        k: &Kernel,
        t: f64,
        edge: &Self,
        s: f64,
        p: Vec3,
        tolerance: f64,
        self_domain: Option<Extent1d>,
    ) -> Result<Option<f64>>;
    #[allow(clippy::too_many_arguments)]
    fn crossing_reach_by_exit(
        &self,
        k: &Kernel,
        t: f64,
        edge: &Self,
        s: f64,
        p: Vec3,
        tolerance: f64,
        domains: [Extent1d; 2],
        speeds: [f64; 2],
        dirs: [Vec3; 2],
    ) -> Result<Option<f64>>;
    fn stray_from_line(
        &self,
        k: &Kernel,
        s: f64,
        along: Vec3,
        p: Vec3,
        reach: f64,
    ) -> Result<Option<f64>>;
    fn proved_together_with_work(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: (&Self, &Extent1d),
        radius: f64,
        ends: &[(Vec3, f64)],
        work: &ProofWork,
    ) -> Result<bool>;
    fn proved_together(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        radius: f64,
        ends: &[(Vec3, f64)],
    ) -> Result<bool>;
    fn proved_overlap(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        radius: f64,
    ) -> Result<Overlap>;
    fn loop_along(
        &self,
        k: &Kernel,
        mine: &Extent1d,
        other: &Self,
        theirs: &Extent1d,
        at: Vec3,
        radius: f64,
    ) -> Result<Option<bool>>;
}

impl CurveInGeometry9Part14 for Curve {
    /// How far along `edge` the crossing of this curve with it is known, enclosed: this
    /// curve at parameter `t` and `edge` at `s` meet at `p`, each known to `tolerance`
    /// across itself. Over a stretch about `p` on which every tangent of this curve makes
    /// at least the angle `theta` with every tangent of `edge`, a curve moved by
    /// `tolerance` moves the crossing by at most `tolerance / sin theta` along the edge.
    /// The stretch is a parameter window about `t` and `s`, widened until the reach
    /// `tolerance / sin theta` lies inside what both windows cover (a curve whose tangents
    /// stay in a cone of half angle `alpha` about an axis leaves its window no nearer `p`
    /// than its window's end times `cos alpha`; an end of the curve's own domain covers
    /// everything). `theta` is the angle between the two cones' axes (as lines) less both
    /// half angles ([`Curve::tangent_cone`]).
    ///
    /// When the symmetric tangent-cone window does not prove a reach (for instance a curved
    /// arc crossing a line at a shallow angle whose bite past the line exceeds `tolerance`
    /// but is near `2 * tolerance`, where a symmetric cone's worst tangent angle drops by
    /// twice the chord's angle drop), [`Curve::crossing_reach_by_exit`] proves a reach
    /// independently on each side of `(t, s)` by bracketing a strictly transverse
    /// `[t0, t1] x [s0, s1]` rectangle whose non-open boundary ends are certified strictly
    /// farther than `tolerance` from the opposite curve interval. Returns the reach; `None`
    /// where no window proves one: the curves may run along or graze each other within
    /// `tolerance`, or have no hull. How far `edge` strays from its tangent line within the
    /// reach is [`Curve::stray_from_line`].
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    fn crossing_reach(
        &self,
        k: &Kernel,
        t: f64,
        edge: &Self,
        s: f64,
        p: Vec3,
        tolerance: f64,
    ) -> Result<Option<f64>> {
        self.crossing_reach_within(k, t, edge, s, p, tolerance, None)
    }

    /// [`Curve::crossing_reach`] restricted to `self_domain` on `self` when given (intersected
    /// with `self`'s natural interval): used when an intersection curve continues past a face's
    /// boundary edge only because that face's padded UV domain extends outside its trim loop.
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    #[allow(clippy::too_many_arguments)]
    fn crossing_reach_within(
        &self,
        k: &Kernel,
        t: f64,
        edge: &Self,
        s: f64,
        p: Vec3,
        tolerance: f64,
        self_domain: Option<Extent1d>,
    ) -> Result<Option<f64>> {
        if !(tolerance > 0.0 && tolerance.is_finite() && t.is_finite() && s.is_finite()) {
            return Ok(None);
        }
        if form(self).is_none() || form(edge).is_none() {
            return Ok(None);
        }
        let natural_self = self.natural_interval();
        let dom_self = match self_domain {
            Some(bound) => {
                let lo = natural_self.min().max(bound.min());
                let hi = natural_self.max().min(bound.max());
                if !(lo.is_finite() && hi.is_finite() && lo < hi) {
                    return Ok(None);
                }
                Extent1d::from_min_max(lo, hi)
            }
            None => natural_self,
        };
        let domains = [dom_self, edge.natural_interval()];
        // the window's first half width on each curve: a few tolerances of length
        let deriv = |c: &Self, at: f64, dom: Extent1d| -> Result<Option<(Vec3, f64)>> {
            Ok(soft(c.evaluate(k, at, 1, at < dom.max(), false))?
                .and_then(|d| d.get(1).copied())
                .and_then(|v| {
                    let len = v.length();
                    (len.is_finite() && len > 0.0).then_some((v / len, len))
                }))
        };
        let (Some((dir_c, v_c)), Some((dir_e, v_e))) =
            (deriv(self, t, domains[0])?, deriv(edge, s, domains[1])?)
        else {
            return Ok(None);
        };
        let mut width = 4.0 * tolerance;
        'symmetric: for _ in 0..CROSSING_WINDOWS {
            k.check_cancelled(OP)?;
            let mut cones = Vec::new();
            for (c, at, v, domain) in [(self, t, v_c, domains[0]), (edge, s, v_e, domains[1])] {
                let h = width / v;
                let (lo, hi) = ((at - h).max(domain.min()), (at + h).min(domain.max()));
                let Some(cone) = c.tangent_cone(lo, hi)? else {
                    break 'symmetric;
                };
                // how far from `p` the window is sure to hold the curve
                let cos = det::cos(cone.half_angle);
                let mut covered = f64::INFINITY;
                for (end, limit, bound) in [
                    (cone.ends[0], lo, domain.min()),
                    (cone.ends[1], hi, domain.max()),
                ] {
                    if (limit - bound).abs() > 0.0 {
                        let reach = ((end - p).length() - cone.rounding) * cos * (1.0 - gamma(8));
                        covered = covered.min(reach);
                    }
                }
                cones.push((cone, covered));
            }
            let [(cone_c, covered_c), (cone_e, covered_e)] = cones.as_slice() else {
                break;
            };
            // the angle between the two axes as lines, less both cones
            let between = angle(cone_c.axis, cone_e.axis);
            let acute = between.min(std::f64::consts::PI - between);
            let theta = acute * (1.0 - gamma(8)) - cone_c.half_angle - cone_e.half_angle;
            if theta > 0.0 {
                let reach = tolerance / det::sin(theta) * (1.0 + gamma(8));
                if reach <= covered_c.min(*covered_e) {
                    return Ok(Some(reach));
                }
            }
            width *= 4.0;
        }
        self.crossing_reach_by_exit(
            k,
            t,
            edge,
            s,
            p,
            tolerance,
            domains,
            [v_c, v_e],
            [dir_c, dir_e],
        )
    }

    /// One-sided certified rectangle-exit fallback for [`Curve::crossing_reach`]: finds
    /// `[t0, t1]` about `t` and `[s0, s1]` about `s` such that each side stays strictly
    /// transverse (never reaching a parallel turn) and every non-open boundary of
    /// `[t0, t1] x [s0, s1]` is certified strictly farther than `2 * tolerance` (the combined
    /// band of two curves each known to `tolerance`, matching `xsect_tol_3d_from_zones`) from
    /// the opposing curve interval. By connectedness, the local crossing component
    /// `||self(u) - edge(v)|| <= 2 * tolerance` stays inside `[t0, t1] x [s0, s1]`, so
    /// `max_{v in [s0, s1]} ||edge(v) - p||` (enclosed by [`Curve::piece_tube`]) bounds the
    /// reach along `edge`.
    #[allow(clippy::too_many_arguments)]
    fn crossing_reach_by_exit(
        &self,
        k: &Kernel,
        t: f64,
        edge: &Self,
        s: f64,
        p: Vec3,
        tolerance: f64,
        domains: [Extent1d; 2],
        speeds: [f64; 2],
        dirs: [Vec3; 2],
    ) -> Result<Option<f64>> {
        let [dom_c, dom_e] = domains;
        let [v_c, v_e] = speeds;
        if !(dom_c.min() <= t && t <= dom_c.max() && dom_e.min() <= s && s <= dom_e.max()) {
            return Ok(None);
        }
        let exit_tol = 2.0 * tolerance;
        let c_open = self.has_open_domain(k, dom_c, tolerance)?;
        let e_open = edge.has_open_domain(k, dom_e, tolerance)?;
        let same_dir = dirs[0].dot(dirs[1]) >= 0.0;

        let probe_side = |upper: bool, edge_upper: bool, w: f64| -> Result<SideProbe> {
            let h_c = w / v_c;
            let h_e = w / v_e;
            let (t_lo, t_hi) = if upper {
                (t, (t + h_c).min(dom_c.max()))
            } else {
                ((t - h_c).max(dom_c.min()), t)
            };
            let (s_lo, s_hi) = if edge_upper {
                (s, (s + h_e).min(dom_e.max()))
            } else {
                ((s - h_e).max(dom_e.min()), s)
            };
            let c_open_end =
                c_open && ((upper && t_hi >= dom_c.max()) || (!upper && t_lo <= dom_c.min()));
            let e_open_end = e_open
                && ((edge_upper && s_hi >= dom_e.max()) || (!edge_upper && s_lo <= dom_e.min()));

            if t_lo >= t_hi {
                if !c_open_end {
                    return Ok(SideProbe::NotTransverse);
                }
                if s_lo >= s_hi {
                    if !e_open_end {
                        return Ok(SideProbe::NotTransverse);
                    }
                    return Ok(SideProbe::Exited(SideExit {
                        t_end: t,
                        q_c: p,
                        err_c: 0.0,
                        c_open_end: true,
                        s_end: s,
                        q_e: p,
                        err_e: 0.0,
                        e_open_end: true,
                    }));
                }
                let Some(cone_e) = edge.tangent_cone(s_lo, s_hi)? else {
                    return Ok(SideProbe::NotTransverse);
                };
                let (s_end, q_e) = if edge_upper {
                    (s_hi, cone_e.ends[1])
                } else {
                    (s_lo, cone_e.ends[0])
                };
                return Ok(SideProbe::Exited(SideExit {
                    t_end: t,
                    q_c: p,
                    err_c: 0.0,
                    c_open_end: true,
                    s_end,
                    q_e,
                    err_e: cone_e.rounding,
                    e_open_end,
                }));
            }
            if s_lo >= s_hi {
                if !e_open_end {
                    return Ok(SideProbe::NotTransverse);
                }
                let Some(cone_c) = self.tangent_cone(t_lo, t_hi)? else {
                    return Ok(SideProbe::NotTransverse);
                };
                let (t_end, q_c) = if upper {
                    (t_hi, cone_c.ends[1])
                } else {
                    (t_lo, cone_c.ends[0])
                };
                return Ok(SideProbe::Exited(SideExit {
                    t_end,
                    q_c,
                    err_c: cone_c.rounding,
                    c_open_end,
                    s_end: s,
                    q_e: p,
                    err_e: 0.0,
                    e_open_end: true,
                }));
            }

            let (Some(cone_c), Some(cone_e)) = (
                self.tangent_cone(t_lo, t_hi)?,
                edge.tangent_cone(s_lo, s_hi)?,
            ) else {
                return Ok(SideProbe::NotTransverse);
            };
            let between = angle(cone_c.axis, cone_e.axis);
            let acute = between.min(std::f64::consts::PI - between);
            let theta = acute * (1.0 - gamma(8)) - cone_c.half_angle - cone_e.half_angle;
            if !(theta.is_finite() && theta > 0.0) {
                return Ok(SideProbe::NotTransverse);
            }
            let (t_end, q_c) = if upper {
                (t_hi, cone_c.ends[1])
            } else {
                (t_lo, cone_c.ends[0])
            };
            let (s_end, q_e) = if edge_upper {
                (s_hi, cone_e.ends[1])
            } else {
                (s_lo, cone_e.ends[0])
            };
            let c_exited = c_open_end
                || point_past_curve(k, q_c, cone_c.rounding, edge, s_lo, s_hi, exit_tol)?;
            if !c_exited {
                return Ok(SideProbe::Transverse);
            }
            let e_exited = e_open_end
                || point_past_curve(k, q_e, cone_e.rounding, self, t_lo, t_hi, exit_tol)?;
            if !e_exited {
                return Ok(SideProbe::Transverse);
            }
            Ok(SideProbe::Exited(SideExit {
                t_end,
                q_c,
                err_c: cone_c.rounding,
                c_open_end,
                s_end,
                q_e,
                err_e: cone_e.rounding,
                e_open_end,
            }))
        };

        let find_side = |upper: bool| -> Result<Option<SideExit>> {
            let edge_upper = if same_dir { upper } else { !upper };
            let mut w = 2.0 * tolerance;
            let mut last_transverse: Option<f64> = None;
            for _ in 0..EXIT_WIDTH_STEPS {
                k.check_cancelled(OP)?;
                match probe_side(upper, edge_upper, w)? {
                    SideProbe::Exited(exit) => return Ok(Some(exit)),
                    SideProbe::Transverse => {
                        last_transverse = Some(w);
                        w *= 1.5;
                    }
                    SideProbe::NotTransverse => {
                        if let Some(mut lo_w) = last_transverse {
                            let mut hi_w = w;
                            for _ in 0..EXIT_BISECT_STEPS {
                                k.check_cancelled(OP)?;
                                let mid_w = 0.5 * (lo_w + hi_w);
                                match probe_side(upper, edge_upper, mid_w)? {
                                    SideProbe::Exited(exit) => return Ok(Some(exit)),
                                    SideProbe::Transverse => lo_w = mid_w,
                                    SideProbe::NotTransverse => hi_w = mid_w,
                                }
                            }
                        }
                        break;
                    }
                }
            }
            Ok(None)
        };

        let (Some(lo_side), Some(hi_side)) = (find_side(false)?, find_side(true)?) else {
            return Ok(None);
        };
        let (t0, t1) = (lo_side.t_end, hi_side.t_end);
        let (s0, q_s0, err_s0, s0_open, s1, q_s1, err_s1, s1_open) = if same_dir {
            (
                lo_side.s_end,
                lo_side.q_e,
                lo_side.err_e,
                lo_side.e_open_end,
                hi_side.s_end,
                hi_side.q_e,
                hi_side.err_e,
                hi_side.e_open_end,
            )
        } else {
            (
                hi_side.s_end,
                hi_side.q_e,
                hi_side.err_e,
                hi_side.e_open_end,
                lo_side.s_end,
                lo_side.q_e,
                lo_side.err_e,
                lo_side.e_open_end,
            )
        };
        if !(t0 < t1 && s0 < s1) {
            return Ok(None);
        }

        // Certify all four non-open rectangle boundaries against the full opposing intervals.
        if !lo_side.c_open_end
            && !point_past_curve(k, lo_side.q_c, lo_side.err_c, edge, s0, s1, exit_tol)?
        {
            return Ok(None);
        }
        if !hi_side.c_open_end
            && !point_past_curve(k, hi_side.q_c, hi_side.err_c, edge, s0, s1, exit_tol)?
        {
            return Ok(None);
        }
        if !s0_open && !point_past_curve(k, q_s0, err_s0, self, t0, t1, exit_tol)? {
            return Ok(None);
        }
        if !s1_open && !point_past_curve(k, q_s1, err_s1, self, t0, t1, exit_tol)? {
            return Ok(None);
        }

        // Every point of the crossing component on `edge` lies in `[s0, s1]`.
        let mut reach = 0.0_f64;
        for (a, b) in [(s0, s), (s, s1)] {
            if a < b {
                let Some(([u0, u1], rho)) = edge.piece_tube(a, b)? else {
                    return Ok(None);
                };
                let d = (u0 - p).length().max((u1 - p).length());
                let bound = (d + rho) * (1.0 + gamma(4));
                if !bound.is_finite() {
                    return Ok(None);
                }
                reach = reach.max(bound);
            }
        }
        Ok((reach > 0.0 && reach.is_finite()).then_some(reach))
    }

    /// How far this curve strays from the line through `p` along `along` (a tangent of the
    /// curve at parameter `s`, `p` a point near the curve there), enclosed over the curve
    /// from `s` out to `reach` from `p` either way. On each side of `s` a parameter window
    /// is widened until it is sure to hold the curve out to `reach` from `p` (its far end
    /// times the cosine of its cone, as [`Curve::crossing_reach`]) or ends at the end of
    /// the domain. Every tangent over the window lies in its cone of half angle `alpha`
    /// about the axis ([`Curve::tangent_cone`]), so every point `q` of the window lies in
    /// that cone from the curve's point `c` at `s` (the window's end there, within the
    /// cone's rounding), and `q - c` makes at most `phi`, the angle between the axis and
    /// `along` as lines plus `alpha`, with the line. A point within `reach` of `p` is
    /// within `reach + |c - p|` of `c`, so within `|c - p| + (reach + |c - p|) sin phi` of
    /// the line. `None` where a window has no cone, none holds the reach, or `phi` reaches
    /// a quarter turn: nothing is enclosed.
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    fn stray_from_line(
        &self,
        k: &Kernel,
        s: f64,
        along: Vec3,
        p: Vec3,
        reach: f64,
    ) -> Result<Option<f64>> {
        let finite = [s, reach, along.x, along.y, along.z, p.x, p.y, p.z]
            .iter()
            .all(|v| v.is_finite());
        if !(finite && reach > 0.0 && along.length() > 0.0) {
            return Ok(None);
        }
        let domain = self.natural_interval();
        let Some(speed) = soft(self.evaluate(k, s, 1, true, false))?
            .and_then(|d| d.get(1).map(|v| v.length()))
            .filter(|v| v.is_finite() && *v > 0.0)
        else {
            return Ok(None);
        };
        let mut stray = 0.0_f64;
        for upper in [false, true] {
            let mut width = 1.25 * reach;
            let mut held = None;
            for _ in 0..CROSSING_WINDOWS {
                k.check_cancelled(OP)?;
                let h = width / speed;
                let (lo, hi) = if upper {
                    (s, (s + h).min(domain.max()))
                } else {
                    ((s - h).max(domain.min()), s)
                };
                if lo >= hi {
                    if (upper && s >= domain.max()) || (!upper && s <= domain.min()) {
                        // `s` is the domain's end on this side: no curve beyond it
                        held = Some(None);
                        break;
                    }
                    width *= 4.0;
                    continue;
                }
                let Some(cone) = self.tangent_cone(lo, hi)? else {
                    return Ok(None);
                };
                let (near, far, far_t, bound) = if upper {
                    (cone.ends[0], cone.ends[1], hi, domain.max())
                } else {
                    (cone.ends[1], cone.ends[0], lo, domain.min())
                };
                let covered = if (far_t - bound).abs() > 0.0 {
                    ((far - p).length() - cone.rounding)
                        * det::cos(cone.half_angle)
                        * (1.0 - gamma(8))
                } else {
                    f64::INFINITY
                };
                if covered >= reach {
                    held = Some(Some((cone, near)));
                    break;
                }
                width *= 4.0;
            }
            let Some(window) = held else {
                return Ok(None);
            };
            let Some((cone, near)) = window else {
                continue;
            };
            let between = angle(cone.axis, along);
            let acute = between.min(std::f64::consts::PI - between);
            let phi = (acute + cone.half_angle) * (1.0 + gamma(8)) + gamma(8);
            if phi.is_nan() || phi >= 0.5 * std::f64::consts::PI {
                return Ok(None);
            }
            let off = ((near - p).length() + cone.rounding) * (1.0 + gamma(4));
            let side = (off + (reach + off) * det::sin(phi)) * (1.0 + gamma(4)) + gamma(4) * reach;
            stray = stray.max(side);
        }
        Ok((!stray.is_nan()).then_some(stray))
    }

    /// The same finite proof on query-owned copies with one optional allowance.
    /// A proof-work stop is caught here only; actual Boolean geometry is untouched.
    fn proved_together_with_work(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: (&Self, &Extent1d),
        radius: f64,
        ends: &[(Vec3, f64)],
        work: &ProofWork,
    ) -> Result<bool> {
        const OP_WORK: &str = "curve::proximity::proved_together_with_work";
        k.check_real_cancelled(OP_WORK)?;
        let result = (|| {
            let Some(query) = k.optional_proof_view(work) else {
                return Ok(false);
            };
            let Some(mine) = self.clone_for_optional_proof(work)? else {
                return Ok(false);
            };
            let Some(theirs) = other.0.clone_for_optional_proof(work)? else {
                return Ok(false);
            };
            mine.proved_together(&query, interval, &theirs, other.1, radius, ends)
        })();
        k.check_real_cancelled(OP_WORK)?;
        match result {
            Err(error @ crate::error::SolidError::Cancelled { .. }) => Err(error),
            _ if work.is_disabled() => Ok(false),
            other => other,
        }
    }

    /// Whether the two curves are proved to stay within `radius` of each other over their
    /// intervals: every point of each within `radius` of the other or in one of the balls
    /// `ends` ([`Curve::proved_near`] both ways).
    ///
    /// # Errors
    ///
    /// Those of [`Curve::proved_near`].
    fn proved_together(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        radius: f64,
        ends: &[(Vec3, f64)],
    ) -> Result<bool> {
        Ok(
            self.proved_near(k, interval, other, other_interval, radius, ends)?
                && other.proved_near(k, other_interval, self, interval, radius, ends)?,
        )
    }

    /// Where this curve over `interval` and `other` over `other_interval` run together within
    /// `radius` (module docs, "The run"): each curve's two ends dropped on the other, those
    /// within `radius` bounding the run, and the run proved by [`Curve::proved_together`].
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`](crate::error::SolidError::InvalidInput) for a radius not finite
    /// and positive or an interval not finite or reversed; the evaluations' errors and those
    /// of the proof (its cancellation).
    fn proved_overlap(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        radius: f64,
    ) -> Result<Overlap> {
        let bounds = [
            interval.min(),
            interval.max(),
            other_interval.min(),
            other_interval.max(),
        ];
        if !(bounds.iter().all(|v| v.is_finite())
            && interval.min() <= interval.max()
            && other_interval.min() <= other_interval.max()
            && radius.is_finite()
            && radius > 0.0)
        {
            return Err(crate::error::SolidError::invalid_input(
                "curve::proximity::proved_overlap",
                "a radius not finite and positive, or an interval not finite or reversed",
            ));
        }
        // each end within the radius of the other curve: (this curve's parameter, the
        // other's, the point)
        let mut ends: Vec<(f64, f64, Vec3)> = Vec::new();
        for t in [interval.min(), interval.max()] {
            let p = self.evaluate_point(k, t)?;
            if let Some((s, d)) = foot_on(k, other, other_interval, p)? {
                if d <= radius {
                    ends.push((t, s, p));
                }
            }
        }
        for s in [other_interval.min(), other_interval.max()] {
            let q = other.evaluate_point(k, s)?;
            if let Some((t, d)) = foot_on(k, self, interval, q)? {
                if d <= radius {
                    ends.push((t, s, q));
                }
            }
        }
        let first = ends.iter().min_by(|a, b| a.0.total_cmp(&b.0));
        let last = ends.iter().max_by(|a, b| a.0.total_cmp(&b.0));
        let (Some(&(t0, s0, p0)), Some(&(t1, s1, p1))) = (first, last) else {
            return Ok(Overlap::Apart);
        };
        let (mine, theirs, same_sense) = if (p1 - p0).length() > radius {
            // the run lies between its two ends
            (
                Extent1d::from_min_max(t0, t1),
                Extent1d::from_min_max(s0.min(s1), s0.max(s1)),
                s0 <= s1,
            )
        } else {
            // its ends are one point: a point of contact, or a loop through it
            let span = |pick: fn(&(f64, f64, Vec3)) -> f64| {
                ends.iter()
                    .map(pick)
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                        (lo.min(v), hi.max(v))
                    })
            };
            let (t_lo, t_hi) = span(|e| e.0);
            let (s_lo, s_hi) = span(|e| e.1);
            let mine = Extent1d::from_min_max(t_lo, t_hi);
            let theirs = Extent1d::from_min_max(s_lo, s_hi);
            match self.loop_along(k, &mine, other, &theirs, p0, radius)? {
                Some(same_sense) => (mine, theirs, same_sense),
                None => return Ok(Overlap::Apart),
            }
        };
        let fraction = |ivl: &Extent1d, v: f64| ivl.inversion(v).parameter;
        let (Some(a0), Some(a1), Some(b0), Some(b1)) = (
            fraction(interval, mine.min()),
            fraction(interval, mine.max()),
            fraction(other_interval, theirs.min()),
            fraction(other_interval, theirs.max()),
        ) else {
            return Ok(Overlap::Apart);
        };
        let run = Run {
            intervals: [mine, theirs],
            fractions: [[a0, a1], [b0, b1]],
            same_sense,
        };
        Ok(
            if self.proved_together(k, &mine, other, &theirs, radius, &[])? {
                Overlap::Proved(run)
            } else {
                Overlap::Unproved(run)
            },
        )
    }

    /// Whether this curve over `mine`, whose ends both lie at `at` (to `radius`), is a loop
    /// along `other` over `theirs` (module docs, "A loop"): its middle leaves the ball of
    /// radius `radius` about `at` and lies within `radius` of `other`. `Some` with whether
    /// `other` runs the loop's way there (their tangents at the middle and its foot), `None`
    /// for a point of contact, a loop away from `other` or a failed evaluation. The drop only
    /// finds where to look.
    fn loop_along(
        &self,
        k: &Kernel,
        mine: &Extent1d,
        other: &Self,
        theirs: &Extent1d,
        at: Vec3,
        radius: f64,
    ) -> Result<Option<bool>> {
        let middle = 0.5 * (mine.min() + mine.max());
        let Some(at_middle) = soft(self.evaluate(k, middle, 1, false, false))? else {
            return Ok(None);
        };
        let &[p, dp, ..] = at_middle.as_slice() else {
            return Ok(None);
        };
        if (p - at).length() <= radius {
            return Ok(None);
        }
        let Some((s, d)) = foot_on(k, other, theirs, p)? else {
            return Ok(None);
        };
        if d > radius {
            return Ok(None);
        }
        let Some(at_foot) = soft(other.evaluate(k, s, 1, false, false))? else {
            return Ok(None);
        };
        let &[_, dq, ..] = at_foot.as_slice() else {
            return Ok(None);
        };
        Ok(Some(dp.dot(dq) > 0.0))
    }
}
