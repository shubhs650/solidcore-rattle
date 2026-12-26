// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::api_brep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::boolean::api_brep::*;

use crate::boolean::merge::MergeOptions;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{Result, SolidError};
use crate::geom::a_object::BooleanOperation;
use crate::kernel::Kernel;
use crate::surface::surface::Surface;
use crate::topology::brep::p1::{self as brep_p1, BoundaryTessellation};
use crate::topology::brep::p2::CopyNotifyState;
use crate::topology::{Brep, EdgeId};

/// The planar 2D boolean operations of [`boolean_2d`] (`Sm2DBooleanOperationType`).
pub(crate) use crate::primitive::primitive_creation::p1::Boolean2d;

/// The outputs of [`boolean_lists`].
pub(crate) use crate::boolean::merge::p3::BooleanListsResult;

/// Not upstream: a bound `d` such that every point of curve `a` over `ia` is within `d` of a
/// point of curve `b` over `ib` and every point of `b` over `ib` within `d` of a point of `a`
/// over `ia` (their Hausdorff distance), every rounding of computing it included; `None` when
/// no bound is certain for the pair, which then is not glued.
///
/// - Two lines: each edge is the segment between its curve's points at its interval's ends
///   ([`Line::segment_over`](crate::curve::line::Line::segment_over), each end with the error
///   bound of its coordinates). With the ends paired either way round, the distance between
///   `(1 - s) a0 + s a1` and `(1 - s) b0 + s b1` is at most `(1 - s)|a0 - b0| + s|a1 - b1|`
///   (the triangle inequality), so at most the larger end distance at every `s`: both
///   segments lie within it of each other. The pairing with the smaller bound is taken; each
///   end's coordinate error `e` moves it by at most `sqrt(3) e < 2 e`.
/// - Two B-splines (no other kind: their evaluation is their NURB's), each interval inside its
///   NURB's domain: [`certified_hausdorff`](crate::nurbs::crv_deviation::certified_hausdorff)
///   of the NURBs over the two intervals, which need not be equal (two edges computed apart
///   end at parameters that differ in the last bits, #11652). Intervals that share no more
///   than a point (two edges along one curve written over unrelated parameter ranges) are
///   bounded by [`certified_chain_hausdorff`](crate::nurbs::crv_deviation::certified_chain_hausdorff)
///   instead, whatever the parameterisations; 2D NURBs have no bound. A rational NURB (positive weights) is bounded
///   through its non-rational twin, the bound grown by how far the two are apart
///   ([`unweighted`](crate::nurbs::crv_deviation::unweighted)): a STEP part's straight edge
///   written as a rational spline with weights a hair off 1 lies along a line edge beside it.
/// - An ellipse and a B-spline or another ellipse (#21801): their NURBs (the ellipse's rational
///   quadratic one) over the two intervals, bounded through the circle of the (first)
///   ellipse's center, axes and X radius
///   ([`hausdorff_about_circle`](crate::nurbs::circle_deviation::hausdorff_about_circle)),
///   whatever their parameterisations: a circular arc and a curve computed along it (an
///   intersection's section curve) are parameterised apart. A pair not running along that
///   circle, or turning half of it or more, has no bound.
/// - A line and a B-spline (either way round): the line's segment over its interval (each end
///   with its coordinates' error bound, as for two lines) against the B-spline's NURB over its
///   interval ([`certified_segment_hausdorff`](crate::nurbs::crv_deviation::certified_segment_hausdorff)),
///   whatever their parameterisations: a line edge and a curve an intersection computed
///   along it run at different speeds. A rational NURB is bounded through its non-rational
///   twin, as for two B-splines; a 2D NURB has no bound.
/// - Every other pair: no bound.
pub fn coincidence_bound(
    a: &crate::curve::curve::p2::Curve,
    ia: &crate::geom::extent1d::Extent1d,
    b: &crate::curve::curve::p2::Curve,
    ib: &crate::geom::extent1d::Extent1d,
) -> Option<f64> {
    use crate::curve::curve::p2::CurveKind;
    use crate::nurbs::crv_deviation::{certified_chain_hausdorff, certified_hausdorff, norm_up};
    use crate::nurbs::math::gamma;

    match (a.kind(), b.kind()) {
        (CurveKind::Line(la), CurveKind::Line(lb)) => {
            let [(a0, ea0), (a1, ea1)] = la.segment_over(ia)?;
            let [(b0, eb0), (b1, eb1)] = lb.segment_over(ib)?;
            let dist =
                |p: crate::Point3, q: crate::Point3| norm_up(p.x - q.x, p.y - q.y, p.z - q.z);
            let along = dist(a0, b0)?.max(dist(a1, b1)?);
            let across = dist(a0, b1)?.max(dist(a1, b0)?);
            let err = 2.0 * (ea0.max(ea1) + eb0.max(eb1));
            let bound = (along.min(across) + err) * (1.0 + gamma(2));
            bound.is_finite().then_some(bound)
        }
        (CurveKind::BSpline(ca), CurveKind::BSpline(cb)) => {
            let ((na, da), (nb, db)) = (plain_nurb(ca)?, plain_nurb(cb)?);
            let (ra, rb) = ([ia.min(), ia.max()], [ib.min(), ib.max()]);
            // intervals that overlap are bounded over their common part; ones that share no
            // more than a point, along one curve written over unrelated ranges, as a chain
            let h = if ra[0].max(rb[0]) < ra[1].min(rb[1]) {
                certified_hausdorff(&na, ra, &nb, rb).ok()?
            } else {
                certified_chain_hausdorff(&na, ra, &nb, rb).ok()?
            };
            grown(h, da + db)
        }
        (CurveKind::Line(la), CurveKind::BSpline(cb)) => line_and_spline(la, ia, cb, ib),
        (CurveKind::BSpline(ca), CurveKind::Line(lb)) => line_and_spline(lb, ib, ca, ia),
        (CurveKind::Ellipse(e), CurveKind::BSpline(cb)) => about_circle(e, e.base(), ia, cb, ib),
        (CurveKind::BSpline(ca), CurveKind::Ellipse(e)) => about_circle(e, ca, ia, e.base(), ib),
        (CurveKind::Ellipse(e), CurveKind::Ellipse(f)) => {
            about_circle(e, e.base(), ia, f.base(), ib)
        }
        _ => None,
    }
}

/// [`coincidence_bound`] of the line `l` over `il` and the B-spline `b` over `ib`; `None`
/// without one.
fn line_and_spline(
    l: &crate::curve::line::Line,
    il: &crate::geom::extent1d::Extent1d,
    b: &crate::nurbs::b_spline_curve::BSplineCurve,
    ib: &crate::geom::extent1d::Extent1d,
) -> Option<f64> {
    use crate::nurbs::crv_deviation::certified_segment_hausdorff;
    let [(a0, e0), (a1, e1)] = l.segment_over(il)?;
    let (nb, db) = plain_nurb(b)?;
    let h = certified_segment_hausdorff([a0, a1], e0.max(e1), &nb, [ib.min(), ib.max()]).ok()?;
    grown(h, db)
}
