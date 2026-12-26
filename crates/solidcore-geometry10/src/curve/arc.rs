// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::arc` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::arc::*;
pub(crate) use ::solidcore_geometry9::curve::arc::*;
use crate::methods::*;

use crate::math::det;
use std::f64::consts::{PI, TAU};

use crate::curve::curve::Curve;
use crate::curve::ellipse::Ellipse;
use crate::curve::path::PathPiece;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{
    difference, distance, dot, gamma, scaled, unit, unit_error, Bounded, Verdict,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::crv_common::DEFAULT_ANGLE_TOL;

/// Whether the end of curve `a` meets the start of curve `b` to `tol`: the distance
/// between their stored end points, certified.
///
/// # Errors
///
/// Those of [`Curve::ends`].
pub fn curves_meet(k: &Kernel, a: &Curve, b: &Curve, tol: f64) -> Result<Verdict> {
    let (ea, eb) = (a.ends(k)?, b.ends(k)?);
    Ok(distance(ea.end, eb.start).at_most(tol))
}

/// The one arc of a run of arcs on one circle, end to end, on the first piece's circle
/// (its definition, turned to the run's start): open from the first piece's start
/// through the sum of their sweeps, or the full circle with its seam as `join` says.
/// The circle of [`Ellipse::arc`]. Returns the definition and its curve.
///
/// Every piece is compared with the first, so nothing drifts along the run: each on
/// the first's circle ([`arcs_on_one_circle`]) and each piece's end at the first's
/// circle's point at the running angle ([`at_angle`]), both to `tol`; consecutive
/// pieces (round the run for a closed join) end to end ([`curves_meet`]). A closed run
/// turns once: the sum of its sweeps is proved within half a turn of a whole turn.
/// TODO(d0b44726f): the joined arc's bound 0 rests on [`Ellipse::arc`]'s label until
/// the rebase onto d0b44726f.
///
/// # Errors
///
/// `InvalidInput` for an empty run, a piece without an arc's definition, or a run not
/// proved as above; those of [`Ellipse::arc`].
pub fn join_arcs(
    k: &Kernel,
    run: &[PathPiece],
    join: Join,
    tol: f64,
) -> Result<(ArcDefinition, Ellipse)> {
    let refuse = |why| Err(SolidError::invalid_input(OP_JOIN, why));
    let mut arcs = Vec::new();
    for p in run {
        let Some(a) = p.arc() else {
            return refuse("a piece without an arc's definition");
        };
        arcs.push(a);
    }
    let Some(&first) = arcs.first() else {
        return refuse("an empty run");
    };
    let angles = running(&arcs, first.start);
    for (i, (p, a)) in run.iter().zip(&arcs).enumerate() {
        let Some(&(t, t_bound)) = angles.get(i) else {
            return refuse("a run out of range");
        };
        let end = p.curve().ends(k)?.end;
        let on = arcs_on_one_circle(first, a, tol)?.circle;
        if !(on.is_yes() && at_angle(first, t, t_bound, end, tol)?.is_yes()) {
            return refuse("a piece not proved on the first's circle where the run reaches");
        }
        // The next piece round the run (the first after the last, for a closed join).
        let next = if i + 1 < run.len() {
            run.get(i + 1)
        } else if join != Join::Open {
            run.first()
        } else {
            None
        };
        if let Some(q) = next {
            if !curves_meet(k, p.curve(), q.curve(), tol)?.is_yes() {
                return refuse("pieces not proved end to end");
            }
        }
    }
    let Some(&(total, total_bound)) = angles.last() else {
        return refuse("an empty run");
    };
    let sweep = total - first.start;
    if join != Join::Open {
        let turn = Bounded {
            value: (sweep - TAU).abs(),
            bound: total_bound + gamma(2) * (total.abs() + first.start.abs() + TAU),
        };
        if !turn.at_most(PI).is_yes() {
            return refuse("a closed run that does not turn once");
        }
    }
    let (start, end) = match join {
        Join::Open => (first.start, total),
        Join::ClosedAtFrameStart => (0.0, TAU),
        Join::ClosedAtMiddleOfLongest => {
            // The first piece unless another is proved longer at the rim than the
            // tolerance: pieces equal to within it keep the earliest.
            let mut longest = 0;
            for (i, a) in arcs.iter().enumerate() {
                let Some(l) = arcs.get(longest) else {
                    return refuse("a run out of range");
                };
                let longer = Bounded {
                    value: a.sweep() - l.sweep(),
                    bound: gamma(2) * (a.sweep().abs() + l.sweep().abs()),
                };
                if scaled(longer, first.radius).above(tol).is_yes() {
                    longest = i;
                }
            }
            let (Some(l), before) = (arcs.get(longest), longest.checked_sub(1)) else {
                return refuse("a run out of range");
            };
            let from = match before.and_then(|j| angles.get(j)) {
                Some(&(t, _)) => t,
                None => first.start,
            };
            let seam = from + 0.5 * l.sweep();
            (seam, seam + TAU)
        }
    };
    let joined = ArcDefinition {
        start,
        end,
        ..*first
    };
    let joined = match (join, run.first(), run.last()) {
        (Join::Open, Some(a), Some(z)) => {
            let (s, e) = (a.curve().ends(k)?.start, z.curve().ends(k)?.end);
            // Proved apart from one of the run's ends, beyond the running angle's error and
            // the point's rounding ([`at_angle`] at no tolerance): moved to meet both.
            let apart = at_angle(&joined, start, 0.0, s, 0.0)? == Verdict::No
                || at_angle(&joined, end, total_bound, e, 0.0)? == Verdict::No;
            if apart {
                through_ends(&joined, s, e, &arcs, tol)?.unwrap_or(joined)
            } else {
                joined
            }
        }
        _ => joined,
    };
    let curve = Ellipse::arc(k, &joined)?;
    Ok((joined, curve))
}
