// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::trace_refit` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_drop_lib::boundary_moves::SpeedRefusal;
use crate::math::det;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::crv_fit::shared::{fit_shared_knots_spaced, HeldKnot};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW, NOZ};

pub const OP: &str = "intersect::trace_refit::refit_trace";

/// The share of a UV member's extent its span boxes grow by (`g` of the module docs).
pub const GROW_SHARE: f64 = 0.01;

/// A relative jump in a member's first derivative across a knot past which the knot is a corner
/// of the trace (held as the source holds it). A trace's Hermite pieces share their tangent at a
/// station exactly up to the rounding of `d h / 3` and back; a corner turns by a visible angle.
const CORNER_JUMP: f64 = 1e-6;

/// Why [`refit_trace_or_skip`] left a family as it is (`member` the index in `members`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TraceSkip {
    /// A member is not a B-spline, or is rational with weights other than 1.
    NotPolynomial {
        /// The member.
        member: usize,
    },
    /// The members are not of one degree on one knot vector.
    KnotsDiffer,
    /// A UV member's surface has no certified partials: neither a plane, a B-spline surface nor
    /// an offset of one, or one with a procedural definition.
    SurfaceUnbounded {
        /// The member.
        member: usize,
    },
    /// A UV member's control points leave its surface's domain.
    OffDomain {
        /// The member.
        member: usize,
    },
    /// A UV member has no extent (all its control points at one point).
    NoExtent {
        /// The member.
        member: usize,
    },
    /// A UV member's surface's partials are not proved over the box of one of its spans (an
    /// offset's box past its net's domain or holding a C0 knot line of it, weights or `|N|` not
    /// proved positive).
    SpeedUnproved {
        /// The member.
        member: usize,
        /// The box `[u0, u1, v0, v1]`.
        boxed: [f64; 4],
        /// The part of the box whose bound failed: `0` the whole box on the surface's net, `1`
        /// its part inside an extended offset's base, `2` a strip of it on the extension.
        part: u8,
        /// Why that part's bound failed.
        why: SpeedRefusal,
    },
    /// The fit would not have fewer control points.
    NotFewer,
    /// A member's fit is past its budget (the bound is the member's, in its own coordinates).
    PastBudget {
        /// The member.
        member: usize,
        /// Its bound.
        bound: f64,
        /// Its budget.
        budget: f64,
    },
    /// A UV member's fit leaves its surface's domain, or crosses a crease of an offset's net
    /// its source keeps to one side of.
    FitOffDomain {
        /// The member.
        member: usize,
    },
}

/// A family's members as polynomial NLib curves with their dimensions.
pub type Family = Vec<(NlCurve, u64)>;

/// The first maximal run `[a, b]` of spans under `min_span` of the clamped knot vector
/// `knots` starting at `from` or later, but for one that is the whole domain.
pub fn short_run(knots: &[f64], min_span: f64, from: f64) -> Option<[f64; 2]> {
    let mut breaks = knots.to_vec();
    breaks.dedup();
    let (&lo, &hi) = (breaks.first()?, breaks.last()?);
    let mut run: Option<[f64; 2]> = None;
    for w in breaks.windows(2) {
        let [a, b] = *w else {
            continue;
        };
        if a < from {
            continue;
        }
        if b - a < min_span {
            run = Some(match run {
                Some([x, _]) => [x, b],
                None => [a, b],
            });
        } else if run.is_some() {
            break;
        }
    }
    run.filter(|r| !(r[0] == lo && r[1] == hi))
}

/// The part of the clamped curve `c` over `[x, y]`, each a knot it holds `p` times or an end
/// of it: its own control points and knots there, the ends clamped (exact, no knot inserted);
/// `None` for any other cut.
pub fn slice(c: &NlCurve, x: f64, y: f64) -> Option<NlCurve> {
    let (p, kv, pts) = (c.degree(), c.knots(), c.cpts());
    let n = pts.len();
    let clamped = |r: &[f64]| r.iter().all(|&q| Some(&q) == r.first());
    if !(x < y && kv.len() == n + p + 1 && clamped(kv.get(..=p)?) && clamped(kv.get(n..)?)) {
        return None;
    }
    // (f: the knot index after which the part's inner knots start, s its first point)
    let (s, inner_from) = if Some(&x) == kv.first() {
        (0, p + 1)
    } else {
        let f = kv.iter().position(|&q| q == x)?;
        if kv.iter().filter(|&&q| q == x).count() != p {
            return None;
        }
        (f.checked_sub(1)?, f + p)
    };
    let (e, inner_to) = if Some(&y) == kv.last() {
        (n - 1, n)
    } else {
        let g = kv.iter().position(|&q| q == y)?;
        if kv.iter().filter(|&&q| q == y).count() != p {
            return None;
        }
        (g.checked_sub(1)?, g)
    };
    if !(s < e && inner_from <= inner_to) {
        return None;
    }
    let mut knots = vec![x; p + 1];
    knots.extend_from_slice(kv.get(inner_from..inner_to)?);
    knots.extend(core::iter::repeat_n(y, p + 1));
    NlCurve::new(pts.get(s..=e)?.to_vec(), p, knots).ok()
}

/// Whether `f` runs over the same parameters as `src`, from the same point to the same point.
pub fn same_ends(f: &NlCurve, src: &NlCurve) -> bool {
    f.degree() == src.degree()
        && f.knots().first() == src.knots().first()
        && f.knots().last() == src.knots().last()
        && f.cpts().first() == src.cpts().first()
        && f.cpts().last() == src.cpts().last()
}

/// `a` then `b` (both clamped, of one degree, `b` starting where `a` ends, at the same point) as
/// one curve, the joint held `p` times; `None` where they do not meet so.
pub fn join(a: &NlCurve, b: &NlCurve) -> Option<NlCurve> {
    let p = a.degree();
    let (ka, kb) = (a.knots(), b.knots());
    let (Some(&ya), Some(&xb), Some(&qa), Some(qb)) =
        (ka.last(), kb.first(), a.cpts().last(), b.cpts().first())
    else {
        return None;
    };
    if b.degree() != p || ya != xb || qa != *qb {
        return None;
    }
    let mut pts = a.cpts().to_vec();
    pts.extend_from_slice(b.cpts().get(1..)?);
    let mut knots = ka.get(..ka.len().checked_sub(1)?)?.to_vec();
    knots.extend_from_slice(kb.get(p + 1..)?);
    NlCurve::new(pts, p, knots).ok()
}

/// `x` rounded up by a few units in its last place (a product's and a square root's rounding).
pub fn up(x: f64) -> f64 {
    x * (1.0 + 4.0 * f64::EPSILON)
}

/// A side of a crease of an offset's net that a source span keeps to ([`uv_budget`]): its fit
/// must keep to it too over the span's parameters (its box's bound holds there only).
#[derive(Clone, Copy, Debug)]
pub struct CreaseSide {
    /// The source span's parameters.
    pub span: [f64; 2],
    /// The crease's direction (0 a line of constant u) and knot.
    pub dir: usize,
    pub kn: f64,
    /// Whether the span keeps to the side past the knot (else before it).
    pub above: bool,
}

impl CreaseSide {
    /// Whether the polygon `poly` keeps to the side strictly, but for the curve's own end
    /// points (`ends`, kept exactly by the fit), which may lie on the crease: then the curve
    /// off its ends is strictly on the side (a convex combination with a share of a point
    /// strictly there), where the offset reads that side's net alone; on the crease itself it
    /// is only at an end, where the fit and its source are one point.
    pub fn holds(&self, poly: &[CPoint], ends: [Option<CPoint>; 2]) -> bool {
        poly.iter().all(|q| {
            let x = if self.dir == 0 { q.x } else { q.y };
            let strictly = if self.above { x > self.kn } else { x < self.kn };
            strictly || (x == self.kn && ends.iter().any(|e| e.is_some_and(|e| e == *q)))
        })
    }
}

/// A UV member's budget in UV, its surface's speed bound, its domain and the sides of creases
/// its spans keep to ([`uv_budget`]).
pub struct UvBudget {
    /// A source past the domain of an offset that clamps there: its control points clamped
    /// into the domain (the curve fitted in its place), and the 3D charge of that move.
    pub clamped: Option<(NlCurve, f64)>,
    pub uv: f64,
    pub speed: f64,
    pub domain: Extent2d,
    pub sides: Vec<CreaseSide>,
    /// The spans (their parameters) whose polygons lie on both sides of a crease, unbounded,
    /// with the refusal each box's bound gave: the family is fitted round them or not at all.
    pub kept_spans: Vec<(f64, f64, TraceSkip)>,
}

/// Whether the fit `c` keeps to each side over its span: the control points of every fit span
/// meeting the span's parameters (the fit there lies in their hull) on that side.
pub fn keeps_sides(c: &NlCurve, sides: &[CreaseSide]) -> bool {
    let p = c.degree();
    let (knots, pts) = (c.knots(), c.cpts());
    let ends = [pts.first().copied(), pts.last().copied()];
    sides.iter().all(|sd| {
        (p..pts.len()).all(|i| {
            let (Some(&a), Some(&b)) = (knots.get(i), knots.get(i + 1)) else {
                return true;
            };
            if a >= b || b <= sd.span[0] || a >= sd.span[1] {
                return true;
            }
            i.checked_sub(p)
                .and_then(|j| pts.get(j..=i))
                .is_some_and(|poly| sd.holds(poly, ends))
        })
    })
}

/// Whether every control point of the 2D curve `c` lies in `domain` (then the curve does: the
/// domain is a rectangle, convex).
pub fn inside(c: &NlCurve, domain: &Extent2d) -> bool {
    c.cpts().iter().all(|q| {
        q.x >= domain.u_min()
            && q.x <= domain.u_max()
            && q.y >= domain.v_min()
            && q.y <= domain.v_max()
    })
}

/// The source's inner knots where a member's first derivative jumps (by more than
/// [`CORNER_JUMP`] of its size), held as often as the source holds them.
pub fn corners(members: &[NlCurve]) -> Result<Vec<HeldKnot>> {
    let Some(first) = members.first() else {
        return Ok(Vec::new());
    };
    let knots = first.knots();
    let (Some(&lo), Some(&hi)) = (knots.first(), knots.last()) else {
        return Ok(Vec::new());
    };
    let mut inner: Vec<(f64, usize)> = Vec::new();
    for &u in knots.iter().filter(|u| **u > lo && **u < hi) {
        match inner.last_mut() {
            Some((v, m)) if *v == u => *m += 1,
            _ => inner.push((u, 1)),
        }
    }
    let lifted: Vec<NlCurve> = members
        .iter()
        .map(|c| {
            let pw = c
                .cpts()
                .iter()
                .map(|q| CPoint::new(q.x, q.y, if q.z == NOZ { 0.0 } else { q.z }, NOW))
                .collect();
            NlCurve::new(pw, c.degree(), c.knots().to_vec())
        })
        .collect::<Result<_>>()?;
    let mut held = Vec::new();
    for &(u, m) in &inner {
        let mut corner = false;
        for c in &lifted {
            let l = c.derivs(u, Side::Left, 1)?;
            let r = c.derivs(u, Side::Right, 1)?;
            if let (Some(dl), Some(dr)) = (l.get(1), r.get(1)) {
                let size = dl.length().max(dr.length());
                if (*dl - *dr).length() > CORNER_JUMP * size {
                    corner = true;
                }
            }
        }
        if corner {
            held.push(HeldKnot {
                at: u,
                multiplicity: m,
            });
        }
    }
    Ok(held)
}
