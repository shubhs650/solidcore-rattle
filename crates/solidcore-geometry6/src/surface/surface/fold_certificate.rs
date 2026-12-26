// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::fold_certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::fold_certificate::*;
pub(crate) use ::solidcore_geometry5::surface::surface::fold_certificate::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::geom::certified::above;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::Vec3;
use crate::nurbs::b_spline_surface::p1::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::Surface as NlSurface;
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::offset::construction::bernstein::{Bernstein2, Binomials, MAX_DEGREE};
use crate::surface::surface::{Surface, SurfaceKind};

/// A B-spline net's normals `Du x Dv` in cones, piece by piece, for the angle between them
/// and a direction (`query::face_normal_angle`). The net is first scaled by a power of two
/// to its largest magnitude in `[1, 2)`: exact, a rational net's surface is unchanged and a
/// polynomial net is scaled about the origin, so every normal keeps its direction and sense;
/// a net stored far below or above 1 (a homogeneous net scaled by a tiny weight) then has no
/// normal coefficient that underflows or overflows. On a piece, the normal's components are
/// the polynomials [`normal_on`] gives, each coefficient within its bound `E`
/// ([`Net::bounds`]) of the exact one. With `a` the unit direction of the computed normal at
/// the piece's centre, every exact normal `N` of the piece has `N . a >= m` (the least
/// coefficient of `N . a` less its `E`) and `|N x a| <= P` (each component of `N x a` is `N`
/// dotted with a vector of `a`'s components, bounded by its largest coefficient magnitude
/// plus its `E`; their length taken as the largest times the length of the quotients, so no
/// square underflows), so it lies within `h = atan(P / m)` of `a` when `m > 0` (the tangent
/// of the angle between `N` and `a` is `|N x a| / N . a`). A normal that vanishes on a piece
/// (a pole, a collapsed side) has no such `m`: no cone, nothing proved.
pub struct NetNormals {
    form: Form,
}

impl NetNormals {
    /// The normals of the NURBS net `nurb` ([`NetNormals`]); `extra` bounds, per coefficient,
    /// how far the net may be from the exact net of the surface (as in [`net_certificate`]),
    /// `split_v` whether the normal depends on `v` ([`Form::split_v`]). `None` where the net
    /// has no form here ([`form_of`]): a 2D net, a weight not positive, degrees too high, a
    /// coefficient not finite or of no size.
    ///
    /// # Errors
    ///
    /// Those of the scaled net's construction and the Bezier extraction.
    pub fn of(nurb: &NlSurface, extra: f64, split_v: bool) -> Result<Option<Self>> {
        let mut size = 0.0_f64;
        for row in nurb.rows() {
            for c in row {
                if c.z == NOZ {
                    return Ok(None);
                }
                let w = if c.w == NOW { 0.0 } else { c.w.abs() };
                size = size.max(c.x.abs()).max(c.y.abs()).max(c.z.abs()).max(w);
            }
        }
        // `2^-e` for `size` in `[2^e, 2^(e + 1))`, from the biased exponent
        let biased = (size.to_bits() >> 52) & 0x7ff;
        if !(size.is_finite() && (1..=2045).contains(&biased) && extra.is_finite()) {
            return Ok(None);
        }
        let scale = f64::from_bits((2046 - biased) << 52);
        let rows = nurb
            .rows()
            .map(|row| {
                row.iter()
                    .map(|c| {
                        let w = if c.w == NOW { NOW } else { c.w * scale };
                        CPoint::new(c.x * scale, c.y * scale, c.z * scale, w)
                    })
                    .collect()
            })
            .collect();
        let scaled = NlSurface::new(
            rows,
            nurb.p(),
            nurb.q(),
            nurb.u_knots().to_vec(),
            nurb.v_knots().to_vec(),
        )?;
        // the scaling is exact but for a coefficient it takes below the normal range
        let extra = extra * scale + f64::MIN_POSITIVE;
        Ok(form_of(&scaled, extra, split_v)?
            .ok()
            .map(|form| Self { form }))
    }

    /// Whether the unit `outward` runs against `Du x Dv` at `uv`, a point of `domain`
    /// (`outward` the face's outward normal there, up to its rounding): the piece of
    /// `domain` that holds `uv`, quartered towards it until its cone is no wider than
    /// [`FINE_ANGLE`], at most [`ANGLE_SPLITS`] times, holds `Du x Dv` at `uv` within its
    /// half angle of its axis `a`, so `outward . a` is near `+1` or `-1`: its sign is the
    /// sense. `None` where no cone is proved there, or `|outward . a|` is not above a half.
    ///
    /// # Errors
    ///
    /// Cancellation, and those of the pieces' constructions.
    pub fn reversed_at(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        uv: Point2,
        outward: Vec3,
    ) -> Result<Option<bool>> {
        let b = Binomials::new();
        let spans = Spans::of(&self.form);
        let Some(mut r) = spans.rects(domain).into_iter().find(|r| r.holds(uv)) else {
            return Ok(None);
        };
        for depth in 0..=ANGLE_SPLITS {
            k.check_cancelled(OP_ANGLE)?;
            if let Some((a, h)) = spans.cone(&self.form, &r, &b)? {
                if h <= FINE_ANGLE || depth == ANGLE_SPLITS {
                    let along = a.dot(outward);
                    return Ok((along.is_finite() && along.abs() > 0.5).then_some(along < 0.0));
                }
            }
            let Some(next) = r.splits(true).into_iter().find(|q| q.holds(uv)) else {
                return Ok(None);
            };
            r = next;
        }
        Ok(None)
    }

    /// A proved interval `[lo, hi]` (radians, within `0..=pi`) of the angle between the
    /// unit `d` and the normal `Du x Dv` (its opposite when `reversed`) at every point of
    /// `domain`: the hull of the pieces' intervals, each the angle between the piece's axis
    /// (in that sense) and `d`, rounded down and up, less and plus its half angle. The domain
    /// is cut at the patches' spans; a piece is split (quartered, or halved across the
    /// generator where the normal does not depend on `v`) while no cone is proved, or while
    /// its half angle is above [`FINE_ANGLE`] and its interval would widen the hull so far,
    /// at most [`ANGLE_SPLITS`] times. `None` for a domain or direction not finite, a piece
    /// of the last split without a cone, or past the work bound.
    ///
    /// # Errors
    ///
    /// Cancellation, and those of the pieces' constructions.
    pub fn interval(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        reversed: bool,
        d: Vec3,
    ) -> Result<Option<[f64; 2]>> {
        if !(d.x.is_finite() && d.y.is_finite() && d.z.is_finite()) {
            return Ok(None);
        }
        let form = &self.form;
        let b = Binomials::new();
        let spans = Spans::of(form);
        let mut stack: Vec<(Rect, usize)> =
            spans.rects(domain).into_iter().map(|r| (r, 0)).collect();
        if stack.is_empty() {
            return Ok(None);
        }
        let pi = core::f64::consts::PI;
        let (mut lo, mut hi) = (pi, 0.0_f64);
        let mut work = 0_usize;
        while let Some((r, depth)) = stack.pop() {
            k.check_cancelled(OP_ANGLE)?;
            work = work.saturating_add(1);
            if work > form.max_pieces {
                return Ok(None);
            }
            let last = depth >= ANGLE_SPLITS;
            match spans.cone(form, &r, &b)? {
                Some((a, h)) => {
                    let a = if reversed { a * -1.0 } else { a };
                    let theta = det::atan2(a.cross(d).length(), a.dot(d));
                    if !theta.is_finite() {
                        return Ok(None);
                    }
                    let up = theta * (1.0 + gamma(8)) + gamma(8) + h;
                    let down = theta * (1.0 - gamma(8)) - gamma(8) - h;
                    // a piece that can widen neither end is not split
                    if last || h <= FINE_ANGLE || (up <= hi && down >= lo) {
                        hi = hi.max(up);
                        lo = lo.min(down);
                    } else {
                        stack.extend(r.splits(form.split_v).into_iter().map(|q| (q, depth + 1)));
                    }
                }
                None if last => return Ok(None),
                None => {
                    stack.extend(r.splits(form.split_v).into_iter().map(|q| (q, depth + 1)));
                }
            }
        }
        Ok(Some([lo.max(0.0), hi.min(pi)]))
    }

    /// Whether the normal `Du x Dv` (its opposite when `reversed`) turns more than `angle`
    /// (radians, within `0..=pi`) from the direction `d` anywhere on `domain`
    /// ([`NetPast`]). Unlike [`NetNormals::interval`], which bounds the normals in round
    /// cones, a piece is judged by `N . d` itself against `cos(angle) |N| |d|`: `N . d` from
    /// its coefficients and their bounds, `|N|` between `N . a` and the length of `(N . a,
    /// |N x a|)` ([`PieceFrame`]). So normals that spread square to `d` (a wall along `d`)
    /// cost nothing, where a cone would reach past a quarter turn by its half angle. A piece
    /// neither within the angle nor past it everywhere is split (as in
    /// [`NetNormals::interval`]), at most [`PAST_SPLITS`] times and [`PAST_PIECES`] pieces in
    /// all. A piece past it everywhere gives a witness only at a point `on_face` takes (the
    /// domain may be larger than the face): its centre and its quarters' centres, breadth first
    /// ([`witness_in_box`]), at most [`PIECE_TRIES`] points for a piece and [`PAST_TRIES`] in
    /// all. `d` need not be unit: it is scaled exactly ([`scaled_direction`]).
    ///
    /// # Errors
    ///
    /// Cancellation, those of the pieces' constructions, and those of `on_face`.
    pub fn past(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        reversed: bool,
        d: Vec3,
        angle: f64,
        on_face: &mut dyn FnMut(Point2) -> Result<bool>,
    ) -> Result<NetPast> {
        let Some(d) = scaled_direction(d) else {
            return Ok(NetPast::Unknown);
        };
        let len = d.length();
        if !(len.is_finite()
            && above(len, 0.0)
            && angle.is_finite()
            && (0.0..=core::f64::consts::PI).contains(&angle))
        {
            return Ok(NetPast::Unknown);
        }
        let form = &self.form;
        let b = Binomials::new();
        let spans = Spans::of(form);
        // (rect, splits so far)
        let mut stack: Vec<(Rect, usize)> =
            spans.rects(domain).into_iter().map(|r| (r, 0)).collect();
        if stack.is_empty() {
            return Ok(NetPast::Unknown);
        }
        let d = if reversed { d * -1.0 } else { d };
        let c = det::cos(angle);
        let cos = [c - gamma(4), c + gamma(4)];
        let len = [len * (1.0 - gamma(4)), len * (1.0 + gamma(4))];
        let mut work = 0_usize;
        let mut tries = 0_usize;
        let mut open = false;
        while let Some((r, depth)) = stack.pop() {
            k.check_cancelled(OP_PAST)?;
            work = work.saturating_add(1);
            if work > form.max_pieces.min(PAST_PIECES) {
                return Ok(NetPast::Unknown);
            }
            match spans.side(form, &r, &b, d, cos, len)? {
                Some(Side::Within) => {}
                Some(Side::Past) => {
                    // its own share of the tries, so a piece mostly off the face (the box can
                    // hold more of the surface than the face) leaves some for the others
                    let share = PIECE_TRIES.min(PAST_TRIES.saturating_sub(tries));
                    let (found, used) = witness_in(k, r, share, on_face)?;
                    tries = tries.saturating_add(used);
                    if let Some(uv) = found {
                        return Ok(NetPast::Somewhere(uv));
                    }
                    open = true;
                    // no more points to offer: neither answer can be proved now
                    if tries >= PAST_TRIES {
                        return Ok(NetPast::Unknown);
                    }
                }
                Some(Side::Open) | None => {
                    if depth >= PAST_SPLITS {
                        open = true;
                    } else {
                        stack.extend(r.splits(form.split_v).into_iter().map(|q| (q, depth + 1)));
                    }
                }
            }
        }
        Ok(if open {
            NetPast::Unknown
        } else {
            NetPast::Nowhere
        })
    }
}

/// [`witness_in_box`] over the piece `r`.
pub fn witness_in(
    k: &Kernel,
    r: Rect,
    budget: usize,
    on_face: &mut dyn FnMut(Point2) -> Result<bool>,
) -> Result<(Option<Point2>, usize)> {
    let mut queue = std::collections::VecDeque::from([r]);
    let mut used = 0_usize;
    while used < budget {
        let Some(r) = queue.pop_front() else { break };
        k.check_cancelled(OP_PAST)?;
        used += 1;
        let uv = r.centre();
        if on_face(uv)? {
            return Ok((Some(uv), used));
        }
        queue.extend(r.splits(true));
    }
    Ok((None, used))
}
