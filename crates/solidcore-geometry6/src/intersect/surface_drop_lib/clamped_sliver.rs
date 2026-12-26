// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::clamped_sliver` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::clamped_sliver::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::clamped_sliver::*;

use core::cmp::Ordering;

use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::is_dog_leg;
use crate::geom::tol::is_zero;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::mass::enclosure::partials_over;
use crate::surface::surface::p2::{Surface, SurfaceKind};

use super::p1::DropPt;

/// Whether the span from `start` to `end` is a clamped sliver (module docs): its polygon
/// leaves `uv_domain`, clamped into it spans at most `uv_tol_x` by `uv_tol_y`, and the curve piece
/// over it is proved within `tol_3d` across. `false` for a span of no length, a span with
/// an end on a pole, and a curve with no certified box, or whose box fails with any
/// error but a cancellation: the span is then added as before, so input main traces
/// still traces.
///
/// # Errors
///
/// [`SolidError::Cancelled`](crate::error::SolidError::Cancelled) from the curve's
/// certified box.
#[allow(clippy::too_many_arguments)] // the span, the domain and the drop's tolerances
pub fn is_clamped_sliver(
    k: &Kernel,
    curve: &Curve,
    uv_domain: &Extent2d,
    start: &DropPt,
    end: &DropPt,
    uv_tol_x: f64,
    uv_tol_y: f64,
    tol_3d: f64,
) -> Result<bool> {
    if start.on_pole != Some(false) || end.on_pole != Some(false) {
        return Ok(false);
    }
    let Some(polygon) = polygon(start, end, end.t - start.t) else {
        return Ok(false);
    };
    if !polygon.iter().any(|&p| uv_domain.clamp_point(p) != p) {
        return Ok(false);
    }
    if !clamped_box_within(uv_domain, polygon, uv_tol_x, uv_tol_y) {
        return Ok(false);
    }
    curve_piece_within(k, curve, start.t, end.t, tol_3d)
}

/// Whether the first (`at_start`) or last (`!at_start`) span from `start` to `end` is a
/// micro-span split off at a surface `C0` knot line whose UV polygon collapses inside
/// `uv_tol_x` by `uv_tol_y` and whose 3D curve piece is proved within `tol_3d` across.
///
/// Leaving out such a sliver and stretching its interior neighbour over its range (only
/// where [`Span::stretch`] certifies the stretched span within `tol_3d`) avoids emitting a
/// sub-tolerance end span on an extended surface's strip past its original boundary knot
/// whose collapsed control points fail check test #15 or bend sharply across the knot.
///
/// # Errors
///
/// [`SolidError::Cancelled`](crate::error::SolidError::Cancelled) from the curve's
/// certified box.
#[allow(clippy::too_many_arguments)] // the span, its position, the domain and tolerances
pub fn is_knot_line_pole_sliver(
    k: &Kernel,
    curve: &Curve,
    uv_domain: &Extent2d,
    start: &DropPt,
    end: &DropPt,
    at_start: bool,
    uv_tol_x: f64,
    uv_tol_y: f64,
    tol_3d: f64,
) -> Result<bool> {
    if start.on_pole != Some(false) || end.on_pole != Some(false) {
        return Ok(false);
    }
    let start_on_knot = start.on_knot_line[0] || start.on_knot_line[1];
    let end_on_knot = end.on_knot_line[0] || end.on_knot_line[1];
    let split_at_knot = if at_start {
        !start_on_knot && end_on_knot
    } else {
        start_on_knot && !end_on_knot
    };
    if !split_at_knot {
        return Ok(false);
    }
    let Some(polygon) = polygon(start, end, end.t - start.t) else {
        return Ok(false);
    };
    if !clamped_box_within(uv_domain, polygon, uv_tol_x, uv_tol_y) {
        return Ok(false);
    }
    curve_piece_within(k, curve, start.t, end.t, tol_3d)
}

/// Whether the piece of `curve` over `from..to` lies in a certified bounding box whose
/// diagonal, rounded up, is at most `tol_3d`.
fn curve_piece_within(k: &Kernel, curve: &Curve, from: f64, to: f64, tol_3d: f64) -> Result<bool> {
    // an optional test: any failure of the box but a cancellation leaves the span to
    // main's path
    let piece = match curve.certified_bounding_box(k, &Extent1d::from_min_max(from, to)) {
        Ok(Some(piece)) => piece,
        Err(e) if e.is_cancelled() => return Err(e),
        Ok(None) | Err(_) => return Ok(false),
    };
    // the box's diagonal in rounded interval arithmetic: its upper end bounds the length
    let (lo, hi) = (piece.min(), piece.max());
    let side = |a: f64, b: f64| {
        let d = Ivl::from(b) - Ivl::from(a);
        d * d
    };
    let diagonal = (side(lo.x, hi.x) + side(lo.y, hi.y) + side(lo.z, hi.z)).sqrt();
    Ok(diagonal.is_finite() && diagonal.mag() <= tol_3d)
}

/// A span the drop added, kept so that a clamped sliver next to it can be stretched over
/// (module docs): its ends and the tangent scale of the polygon
/// [`add_span_with_policy`](super::p2::add_span_with_policy) makes of it (its length,
/// or the length of the span it was stretched from, so a stretched span's polygon is
/// that span's, made by the same operations from the same values, bit for bit).
#[derive(Clone, Copy, Debug)]
pub struct Span {
    /// The span's start.
    pub start: DropPt,
    /// The span's end.
    pub end: DropPt,
    /// The polygon's tangent scale.
    pub tangent_scale: f64,
    /// A straightened pole polygon checked against the input curve.
    pub pole_polygon: Option<[Point2; 4]>,
    /// Whether the span was stretched ([`Span::stretch`]): a stretched span's range
    /// moves only where the stretch is proved over the new range.
    pub stretched: bool,
}

impl Span {
    /// The span from `start` to `end`.
    pub fn new(start: DropPt, end: DropPt) -> Self {
        Self {
            start,
            end,
            tangent_scale: end.t - start.t,
            pole_polygon: None,
            stretched: false,
        }
    }
}

/// The surface as [`gap_within`] encloses it: a plane's affine map, or the net it is
/// evaluated on.
pub enum SurfaceNet {
    /// `origin + u su X + v sv Y`.
    Plane {
        /// The origin.
        o: Vec3,
        /// The x axis times the u scale.
        x: Vec3,
        /// The y axis times the v scale.
        y: Vec3,
        /// The u and v scales.
        scale: (f64, f64),
    },
    /// A rational net.
    Net(Nurbs),
}

impl SurfaceNet {

    /// The net, where no interior knot of it repeats more than its degree in either
    /// direction: the surface is then continuous, as the centred form needs; `None`
    /// otherwise (the proof is not made).
    pub fn continuous(net: Nurbs) -> Option<Self> {
        (interior_knots_continuous(&net.u, net.p, net.nu)
            && interior_knots_continuous(&net.v, net.q, net.nv))
        .then_some(Self::Net(net))
    }

    /// The point and first partials at every point of the box `(u, v)`, enclosed; `None`
    /// where they are not proved.
    pub fn partials(&self, u: Ivl, v: Ivl) -> Option<[IV3; 3]> {
        match self {
            Self::Plane { o, x, y, scale } => {
                let (su, sv) = (Ivl::from(scale.0), Ivl::from(scale.1));
                let (us, vs) = (u * su, v * sv);
                let at =
                    |o: f64, x: f64, y: f64| Ivl::from(o) + us * Ivl::from(x) + vs * Ivl::from(y);
                let point = V3 {
                    x: at(o.x, x.x, y.x),
                    y: at(o.y, x.y, y.y),
                    z: at(o.z, x.z, y.z),
                };
                let times = |a: Vec3, s: Ivl| V3 {
                    x: Ivl::from(a.x) * s,
                    y: Ivl::from(a.y) * s,
                    z: Ivl::from(a.z) * s,
                };
                Some([point, times(*x, su), times(*y, sv)])
            }
            Self::Net(net) => {
                let p = partials_over(net, u, v, 1).ok().flatten()?;
                Some([p.at(0, 0), p.at(1, 0), p.at(0, 1)])
            }
        }
    }
}

/// The curve as [`gap_within`] encloses it: a B-spline's rational net, or a line, whose
/// point is affine in its NURB parameter.
pub enum CurveNet<'a> {
    /// A B-spline's net.
    Net(NurbsCurve),
    /// A line.
    Line(&'a Line),
}

impl<'a> CurveNet<'a> {
    /// Enclose the same parameters the evaluator uses. An ellipse uses
    /// its rational spline in this parameterization. Read its stored
    /// homogeneous controls and knots without grouping or rescaling.
    pub fn of(curve: &'a Curve, from: f64, to: f64) -> Option<Self> {
        use crate::surface::surface::exact_pieces::exact_nurbs_curve_data;
        let spline = match curve.kind() {
            CurveKind::BSpline(b) => b,
            CurveKind::Ellipse(e) => e.base(),
            CurveKind::Line(line) => return Some(Self::Line(line)),
            _ => return None,
        };
        let (cn, range, ..) = exact_nurbs_curve_data(spline, false).ok()?;
        (range.min() <= from
            && from < to
            && to <= range.max()
            && cn.u.first() == cn.u.get(cn.p)
            && cn.u.last() == cn.u.get(cn.n)
            && interior_knots_continuous(&cn.u, cn.p, cn.n))
        .then_some(Self::Net(cn))
    }

    /// The point at every parameter of `t`, enclosed.
    pub fn point(&self, t: Ivl) -> Option<IV3> {
        match self {
            Self::Net(cn) => curve_derivs_over(cn, t, 0, None).ok()?.first().copied(),
            Self::Line(line) => {
                // affine in t: every point over t lies between the end points, each within
                // its proved error of the computed one
                let near = |t: f64| -> Option<IV3> {
                    let q = line.evaluate_point(t);
                    let e = line.point_error(t)?;
                    let at = |c: f64| Ivl::from(c) + Ivl::new(-e, e);
                    Some(V3 {
                        x: at(q.x),
                        y: at(q.y),
                        z: at(q.z),
                    })
                };
                let (a, b) = (near(t.lo)?, near(t.hi)?);
                Some(V3 {
                    x: a.x.hull(b.x),
                    y: a.y.hull(b.y),
                    z: a.z.hull(b.z),
                })
            }
        }
    }

    /// The first derivative at every parameter of `t`, enclosed.
    pub fn derivative(&self, t: Ivl) -> Option<IV3> {
        match self {
            Self::Net(cn) => curve_derivs_over(cn, t, 1, None).ok()?.get(1).copied(),
            Self::Line(line) => {
                // P + s(t) scale V with s affine in t (`ConvertTFromNURBSToSTEP`): its
                // slope A / L, -A / L inside out, on a bounded line with L not zero; 1 on
                // a bounded line with L zero (s(t) = t); 1, -1 inside out, on an
                // unbounded line
                let nurb_ivl = line.natural_interval();
                let sign = if line.inside_out() { -1.0 } else { 1.0 };
                let slope = if line.is_bounded() {
                    if is_zero(nurb_ivl.length()) {
                        Ivl::from(1.0)
                    } else {
                        let a = Ivl::from(line.step_interval().max())
                            - Ivl::from(line.step_interval().min());
                        let l = Ivl::from(nurb_ivl.max()) - Ivl::from(nurb_ivl.min());
                        Ivl::from(sign) * a / l
                    }
                } else {
                    Ivl::from(sign)
                };
                let v = line.line_vector();
                let f = Ivl::from(line.line_scale()) * slope;
                Some(V3 {
                    x: Ivl::from(v.x) * f,
                    y: Ivl::from(v.y) * f,
                    z: Ivl::from(v.z) * f,
                })
            }
        }
    }
}
