// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::turning` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::turning::*;
pub(crate) use ::solidcore_geometry6::curve::curve::turning::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry8Part18: Sized {
    fn add_turning_points(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        pt: &mut Point3,
        add: &mut dyn FnMut(Point3),
    ) -> Result<()>;
}

impl CurveInGeometry8Part18 for Curve {
    /// (Not upstream, #17685) Adds to `add` the points of this curve over `interval`
    /// where a coordinate may stop changing, for [`Curve::calculate_tight_bounding_box`].
    ///
    /// A coordinate of the curve is greatest or least at an end, at a tangent
    /// discontinuous knot, or where `C' . e = 0`. The perpendicular analyses find the
    /// third kind only where `|C'|^2 >= SM_EFF_ZERO`; where the curve stops or nearly
    /// stops (the u = 0 side of a patch whose first row of control points all lie on one
    /// axis rises and turns back), they refuse to evaluate. So for each axis `e`, the
    /// roots of `C'_e` are isolated directly, with no normalisation by `|C'|` and no
    /// speed minimisation. The numerator of `C'_e` (that of the rational derivative for
    /// a rational curve) is taken in Bernstein form per Bezier segment, and sub-intervals
    /// are dropped where the convex hull of its coefficients, widened by their rounding
    /// bounds (which count each segment's own extraction), excludes zero. This misses no
    /// root of the stored curve's numerator. The curve's points at both ends of each kept
    /// range are added. On a kept range the coordinate's exact value at either end is
    /// within the following of its extreme over the range (before the map from `s` to
    /// `t`, and the evaluation, round):
    ///
    /// - `EPSILON * scale` where its change is bounded by that;
    /// - `4 p + EPSILON * scale` where the numerator is zero to within its rounding and
    ///   the hull is that narrow (a constant or nearly constant stretch). `p` bounds the
    ///   rounding of the range's control points. Their homogeneous values are off by at
    ///   most `14 deg u A` from their segment's extraction ([`bezier_points`]; `A` the
    ///   largest `|X|`, or weight, of the segment's `deg + 1` stored points) plus
    ///   `d u A` from `d` halvings, to first order. With `M` the largest `|x|` of those
    ///   stored points and `rho` the ratio of their largest to smallest weight (every
    ///   value is a convex combination of theirs, so `|X| <= M w_max` and
    ///   `w >= w_min`), `p <= 2 (14 deg + d) u M rho + u M` to first order, so this bound is at
    ///   most `8 (14 deg + d) u M rho + 3 EPSILON M`, `d <=` [`MAX_DEPTH`]. Both factors
    ///   are the segment's own: weights and values elsewhere on the curve do not enter;
    /// - `|C'|` times one ulp of `t`, where no double lies strictly inside the range.
    ///
    /// Kinds: the B-spline kinds ([`Curve::b_spline_base`], a curve with its NURB) and
    /// the cubic Hermite curve, over any `interval` (a Hermite curve's cubic is
    /// extrapolated past its natural domain, as it evaluates). The other kinds
    /// (procedural, offset, on-surface, composite, iso, projected) add nothing; their box
    /// is upstream's. A B-spline with out-of-bounds evaluation enabled is also searched
    /// over the part of `interval` past its knots, where its evaluation extends its first
    /// or last span's polynomial (#17987); without it, evaluation clamps past `[U_0, U_m]`.
    /// The ends of an unclamped curve's `[U_0, U_m]` outside its domain `[U_p, U_{n+1}]`
    /// are not searched.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a non-finite interval, a non-finite control point or weight, a
    /// weight that is not positive (also a weight of a rational B-spline's extension past
    /// its knots that is not certified positive: it may run through a pole), or when
    /// isolation needs more than [`MAX_DEPTH`] levels or [`MAX_NODES`] subdivisions;
    /// those of `find_span`, clamping, extraction and evaluation. An inverted (empty)
    /// interval adds nothing.
    fn add_turning_points(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        pt: &mut Point3,
        add: &mut dyn FnMut(Point3),
    ) -> Result<()> {
        let (lo, hi) = (interval.min(), interval.max());
        if !(lo.is_finite() && hi.is_finite()) {
            return Err(SolidError::invalid_input(OP, "the interval is not finite"));
        }
        if lo > hi {
            return Ok(());
        }
        let mut ranges = Vec::new();
        for axis in 0..3 {
            let pieces = match self.kind() {
                CurveKind::Hermite(h) => {
                    let (c, d) = h.power_basis();
                    let (a, b) = (h.start_point(), h.start_derivative());
                    let pick = |v: Vec3| match axis {
                        0 => v.x,
                        1 => v.y,
                        _ => v.z,
                    };
                    hermite_pieces([pick(a), pick(b), pick(c), pick(d)], [0.0; 3], lo, hi)
                }
                _ => match self.b_spline_base() {
                    Some(b) => match b.nurb.as_ref() {
                        Some(nl) => {
                            let past = b.is_out_of_bounds_enabled().then_some((lo, hi));
                            bspline_pieces(nl, past, |p| coordinate(p, axis))?
                        }
                        None => None,
                    },
                    None => None,
                },
            };
            let mut nodes = 0;
            for piece in pieces.iter().flatten() {
                isolate(k, piece, lo, hi, &mut nodes, &mut ranges)?;
            }
        }
        for (a, b) in ranges {
            for t in [a, b] {
                *pt = self.evaluate_point(k, t)?;
                add(*pt);
            }
        }
        Ok(())
    }
}
