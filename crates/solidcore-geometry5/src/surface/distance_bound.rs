// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Not upstream: a certified lower bound of the distance from a point to a surface, by the
//! convex hull property of its NURBS form's Bézier patches (Piegl and Tiller, *The NURBS
//! Book*, 2nd ed., §4.4: with positive weights a rational patch lies in the convex hull of
//! its Euclidean control points), tightened by de Casteljau subdivision (Farouki and Rajan
//! 1987) on the Bernstein algebra of [`crate::offset::construction::bernstein`].
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`surface_distance_lower_bound`] | none |
//!
//! The face is bounded by its surface over the face's UV box (its trims lie inside it), so
//! the bound is the distance to a superset of the face: never more than the face's
//! distance. Rounding is carried as a derived absolute error on every homogeneous
//! coefficient (`gamma_k` of Higham, *Accuracy and Stability of Numerical Algorithms*,
//! 2nd ed., §3.1, for the translation to the point and each de Casteljau level), so each
//! patch's box is widened by the error its Euclidean points can carry, and the box's
//! distance is rounded down. No tolerance of its own: the bound is what the arithmetic
//! proves.
//!
//! Deviations: none (no upstream counterpart). No recursion: the patches wait on a heap,
//! at most [`MAX_PATCHES`] of them.
pub(crate) use ::solidcore_geometry4::surface::distance_bound::*;

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use cad_geom::interval::norm3_upper;

use crate::blend::fillet_section::interval::{round_down, round_up, Ivl};
use crate::error::query::QueryFailure;
use crate::geom::certified::above;
use crate::geom::extent2d::Extent2d;
use crate::math::Point3;
use crate::nurbs::knots::BEZIER_POLL_MASK;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::nurbs::srf_tool::p1::decompose_to_bez_with_poll;
use crate::offset::construction::bernstein::Bernstein2;
use crate::{Result, SolidError};

/// The distance to the whole affine plane is a lower bound for any of its domains.
/// For its axes x,y and origin o the exact bound is |(p-o).(x cross y)|/|x cross y|.
/// With `S` bounding the largest component of `p-o`, the six triple products of the
/// difference, cross and dot round by at most `gamma_10 * 6 S X Y` in total.
/// The denominator is bounded above by its rounded length plus cross-product error.
/// `None` when the axes are not proved independent or the bound is not finite.
#[must_use]
pub fn plane_distance_lower_bound(plane: &crate::surface::plane::Plane, p: Point3) -> Option<f64> {
    let at = plane.position();
    let (o, x, y) = (at.origin(), at.x_axis(), at.y_axis());
    let (xs, ys) = (x.max_dimension(), y.max_dimension());
    let offset = p - o;
    // Each stored coordinate difference rounds once. Widen its magnitude to bound
    // the exact displacement, even when both world coordinates are large.
    let size = round_up(offset.max_dimension());
    let n = x.cross(y);
    let n_err = gamma(2) * 2.0 * xs * ys * 3.0_f64.sqrt();
    let n_lo = n.length() * (1.0 - gamma(4)) - n_err;
    if n_lo.is_nan() || n_lo <= 0.0 {
        return None;
    }
    let n_hi = round_up(n.length() * (1.0 + gamma(4)) + n_err);
    let dot = offset.dot(n).abs();
    let err = gamma(10) * 6.0 * size * xs * ys;
    let lo = round_down(round_down(dot - err) / n_hi * (1.0 - gamma(1)));
    lo.is_finite().then_some(lo.max(0.0))
}

/// A certified lower bound on positive depth along the plane's normal, or against it
/// when `reverse` is set. Zero when no positive depth on that side is proved.
/// The cross and dot products are enclosed component by component. Exact zero
/// components of the normal contribute zero even for a distant tangent origin.
/// The upper norm bound scales before squaring to enclose subnormal products.
/// `None` when the axes are not proved independent or the bound is not finite.
#[must_use]
pub fn plane_side_distance_lower_bound(
    plane: &crate::surface::plane::Plane,
    p: Point3,
    reverse: bool,
) -> Option<f64> {
    let at = plane.position();
    let [x0, x1, x2] = at.x_axis().to_array().map(Ivl::from);
    let [y0, y1, y2] = at.y_axis().to_array().map(Ivl::from);
    let normal = [
        x1.mul_ulp(y2).sub_ulp(x2.mul_ulp(y1)),
        x2.mul_ulp(y0).sub_ulp(x0.mul_ulp(y2)),
        x0.mul_ulp(y1).sub_ulp(x1.mul_ulp(y0)),
    ];
    if !normal.iter().all(|n| n.is_finite()) || normal.iter().all(|n| n.mig() == 0.0) {
        return None;
    }
    let n_hi = norm3_upper(normal.map(Ivl::mag));
    let dot = p
        .to_array()
        .into_iter()
        .zip(at.origin().to_array())
        .zip(normal)
        .fold(Ivl::from(0.0), |sum, ((p, o), n)| {
            sum.add_ulp(Ivl::from(p).sub_ulp(Ivl::from(o)).mul_ulp(n))
        });
    if !dot.is_finite() {
        return None;
    }
    let projection = if reverse { -dot.hi } else { dot.lo };
    let lo = Ivl::from(projection.max(0.0)).div_ulp(Ivl::from(n_hi)).lo;
    lo.is_finite().then_some(lo.max(0.0))
}

/// A surface's NURBS form decomposed into its Bézier patches once, with what every piece made
/// from them carries (the form's error and the slack of the net from its definition), for a
/// caller that takes the pieces of many boxes of one surface ([`BezierPatches::pieces_about`]
/// gives each box's pieces exactly as [`pieces_about`] does, without decomposing the whole
/// surface again for each).
#[derive(Debug, Clone)]
pub struct BezierPatches {
    /// The Bézier decomposition of the form, as [`decompose_to_bez`] gives it.
    pub patches: Vec<Vec<crate::nurbs::srf_basic::Surface>>,
    /// The error of the form's coefficients against its definition (module docs).
    pub form_err: f64,
    /// The slack every distance from the pieces is to lose.
    pub slack: f64,
    /// The patches' knot range: `[ulo, uhi, vlo, vhi]`.
    pub range: [f64; 4],
}

impl BezierPatches {

    /// [`surface_distance_lower_bound`] on these patches: the same bound, for a caller that
    /// bounds the distance from many points to one surface without decomposing it for each.
    ///
    /// # Errors
    ///
    /// As [`surface_distance_lower_bound`]'s, but for making the patches.
    pub fn distance_lower_bound(
        &self,
        uv_box: Option<&Extent2d>,
        p: Point3,
        want: f64,
    ) -> Result<f64> {
        validate_distance_request(p, want)?;
        let (pieces, slack) = self.pieces_about(uv_box, p)?;
        let want_net = want + slack;
        let mut made = pieces.len();
        let mut heap: BinaryHeap<Piece> = pieces.into_iter().collect();
        let off = |lower: f64| (lower - slack).max(0.0);
        loop {
            // (empty only at the start, for a box within the range's rounding but past every
            // patch, or a decomposition with no patch: each piece popped later is bounded or
            // replaced by its quarters)
            let nearest = heap
                .pop()
                .ok_or_else(|| SolidError::query(OP, QueryFailure::NoPatchInBox))?;
            if nearest.lower >= want_net || made >= MAX_PATCHES {
                return Ok(off(nearest.lower));
            }
            // the piece's centre is a point of the net over the box: nearer than the target,
            // no bound reaches it
            let (centre, _) = nearest.centre();
            if (centre[0] * centre[0] + centre[1] * centre[1] + centre[2] * centre[2]).sqrt()
                < want_net
            {
                return Ok(off(nearest.lower));
            }
            for q in nearest.quarters()? {
                heap.push(q);
            }
            made += 4;
        }
    }

    /// The pieces of the surface over `uv_box` about `p`, and the slack, exactly as
    /// [`pieces_about`] gives them.
    ///
    /// # Errors
    ///
    /// As [`pieces_about`]'s for the box and the point.
    pub fn pieces_about(&self, uv_box: Option<&Extent2d>, p: Point3) -> Result<(Vec<Piece>, f64)> {
        self.pieces_about_with_poll(uv_box, p, || Ok(()))
    }

    /// Also poll the caller's work limit before reading each patch.
    pub fn pieces_about_with_poll(
        &self,
        uv_box: Option<&Extent2d>,
        p: Point3,
        mut poll: impl FnMut() -> Result<()>,
    ) -> Result<(Vec<Piece>, f64)> {
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return Err(SolidError::invalid_input(OP, "point not finite"));
        }
        let Self {
            patches,
            slack,
            range: [ulo, uhi, vlo, vhi],
            ..
        } = self;
        let (slack, ulo, uhi, vlo, vhi) = (*slack, *ulo, *uhi, *vlo, *vhi);
        let dom = uv_box.filter(|d| {
            let (lo, hi) = (d.min(), d.max());
            lo.x < hi.x && lo.y < hi.y
        });
        if let Some(d) = dom {
            let (lo, hi) = (d.min(), d.max());
            // the box's ends within the rounding of the knots they were made from
            let du = 8.0 * f64::EPSILON * (ulo.abs() + uhi.abs());
            let dv = 8.0 * f64::EPSILON * (vlo.abs() + vhi.abs());
            if !(lo.x >= ulo - du && hi.x <= uhi + du && lo.y >= vlo - dv && hi.y <= vhi + dv) {
                return Err(SolidError::invalid_input(
                    OP,
                    "a UV box outside its surface's patches",
                ));
            }
        }
        // (the room is only asked for once: a failed reservation leaves the pushes to grow it)
        let mut pieces = Vec::new();
        let _ = pieces.try_reserve_exact(patches.iter().map(Vec::len).sum());
        for patch in patches.iter().flatten() {
            poll()?;
            let [u0, u1, v0, v1] = knots_of(patch)?;
            // the part of the patch inside the UV box, in the patch's [0, 1]^2
            let mut part = WHOLE;
            if let Some(d) = dom {
                let (dlo, dhi) = (d.min(), d.max());
                if dhi.x <= u0 || dlo.x >= u1 || dhi.y <= v0 || dlo.y >= v1 {
                    continue;
                }
                let a0 = ((dlo.x - u0) / (u1 - u0)).max(0.0);
                let a1 = ((dhi.x - u0) / (u1 - u0)).min(1.0);
                let b0 = ((dlo.y - v0) / (v1 - v0)).max(0.0);
                let b1 = ((dhi.y - v0) / (v1 - v0)).min(1.0);
                // each end and the restriction's own split parameters ((u1 - u0) / (1 - u0))
                // round within 3 u of the unit interval: 8 EPSILON (16 u) each way covers them
                part = [
                    (a0 - 8.0 * f64::EPSILON).max(0.0),
                    (a1 + 8.0 * f64::EPSILON).min(1.0),
                    (b0 - 8.0 * f64::EPSILON).max(0.0),
                    (b1 + 8.0 * f64::EPSILON).min(1.0),
                ];
            }
            pieces.push(self.piece(patch, [u0, u1, v0, v1], part, p)?);
        }
        Ok((pieces, slack))
    }

    /// Every patch's rectangle in the surface's parameters, in the order of the patches, as the
    /// piece of the whole patch carries it ([`Self::piece_about`], and [`Self::pieces_about`]
    /// without a box): the patches' knot lines, without translating a patch.
    ///
    /// # Errors
    ///
    /// A defect for a patch without its knots.
    pub fn rectangles(&self) -> Result<Vec<[f64; 4]>> {
        self.patches
            .iter()
            .flatten()
            .map(|patch| Ok(rectangle(knots_of(patch)?, WHOLE)))
            .collect()
    }

    /// The piece of the whole patch `index` (in the order of [`Self::rectangles`]) about `p`,
    /// exactly as [`Self::pieces_about`] without a box gives it: for a caller that reads a few
    /// patches of a surface of many.
    ///
    /// # Errors
    ///
    /// As [`Self::pieces_about`]'s for the point and the patch; a defect for an index past the
    /// patches (the callers take it from [`Self::rectangles`]).
    pub fn piece_about(&self, index: usize, p: Point3) -> Result<Piece> {
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return Err(SolidError::invalid_input(OP, "point not finite"));
        }
        let patch = self
            .patches
            .iter()
            .flatten()
            .nth(index)
            .ok_or_else(|| {
                SolidError::query(OP, QueryFailure::Defect { why: "a patch index past the patches, though the index is a rectangle's of the same patches" })
            })?;
        self.piece(patch, knots_of(patch)?, WHOLE, p)
    }

    /// The slack every distance from the pieces is to lose (as [`Self::pieces_about`] returns
    /// it).
    #[must_use]
    pub fn slack(&self) -> f64 {
        self.slack
    }

    /// `patch`'s piece about `p`, restricted to `part` of its `[0, 1]^2` (`[a0, a1, b0, b1]`;
    /// [`WHOLE`] for all of it); `knots` its knot ranges ([`knots_of`]).
    fn piece(
        &self,
        patch: &crate::nurbs::srf_basic::Surface,
        knots: [f64; 4],
        part: [f64; 4],
        p: Point3,
    ) -> Result<Piece> {
        let [a0, a1, b0, b1] = part;
        let (pu, pv) = patch.degrees();
        let mut c = [Vec::new(), Vec::new(), Vec::new(), Vec::new()];
        let count = patch.rows().map(<[_]>::len).sum();
        for v in &mut c {
            let _ = v.try_reserve_exact(count);
        }
        let mut err = 0.0_f64;
        let p_size = p.x.abs().max(p.y.abs()).max(p.z.abs());
        for prow in patch.rows() {
            for q in prow {
                if q.z == NOZ {
                    return Err(SolidError::Unsupported {
                        operation: OP,
                        reason: "a 2D form",
                    });
                }
                let w = if q.w == NOW { 1.0 } else { q.w };
                // H - p W, each rounded within gamma_2 of its terms
                let t = [q.x - p.x * w, q.y - p.y * w, q.z - p.z * w];
                for (h, o) in [q.x, q.y, q.z].into_iter().zip([p.x, p.y, p.z]) {
                    err = err.max(gamma(2) * (h.abs() + (o * w).abs()));
                }
                for (dst, v) in c.iter_mut().zip([t[0], t[1], t[2], w]) {
                    dst.push(v);
                }
            }
        }
        // the form's error in H and in W, carried through the translation
        err += self.form_err * (1.0 + p_size) * (1.0 + gamma(2));
        let [cx, cy, cz, cw] = c;
        let h = [
            Bernstein2::new(pu, pv, cx)?,
            Bernstein2::new(pu, pv, cy)?,
            Bernstein2::new(pu, pv, cz)?,
            Bernstein2::new(pu, pv, cw)?,
        ];
        let h = if part == WHOLE {
            h
        } else {
            // four de Casteljau levels at most, on the coefficients before them
            let largest = h
                .iter()
                .map(Bernstein2::max_abs_coefficient)
                .fold(0.0_f64, f64::max);
            err += gamma(4 * (2 * (pu + pv) + 4)) * (largest + err);
            h.map(|x| x.restrict(a0, a1, b0, b1))
        };
        Piece::new(h, err, 0, rectangle(knots, part))
    }
}
