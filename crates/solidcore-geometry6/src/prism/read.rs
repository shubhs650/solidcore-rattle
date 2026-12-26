// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::read` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry4::prism::read::*;
pub(crate) use ::solidcore_geometry5::prism::read::*;
 // NaN-refusing tests, kept as written

use crate::math::det;
use std::f64::consts::{PI, TAU};

use super::profile::{cross2, derivative, halves, point_of, product, Seg2, H2};
use super::profile::{height, to_local, MAX_BEZIER_DEGREE};
use crate::curve::curve::{Curve, CurveKind};
use crate::eval::Frame;
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec2};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{NOW, NOZ};
use crate::topology::{edge, Brep, EdgeId};

/// A curve over `interval` (its own parameter), run from `ends[0]` to `ends[1]`: from the
/// interval's min to its max when `forward`, back otherwise. The ends are the points it must
/// reach there (an edge's vertices).
#[derive(Clone, Copy, Debug)]
pub struct Run<'a> {
    /// The curve.
    pub curve: &'a Curve,
    /// Its interval.
    pub interval: Extent1d,
    /// Whether it runs from the interval's min.
    pub forward: bool,
    /// The points it starts and ends at.
    pub ends: [Point3; 2],
}

impl Run<'_> {
    /// The parameters it runs from and to.
    pub fn ends_along(&self) -> (f64, f64) {
        let (t0, t1) = (self.interval.min(), self.interval.max());
        if self.forward {
            (t0, t1)
        } else {
            (t1, t0)
        }
    }
}

/// The curve's net (`SmBSplineCurve`) when its kind has one.
pub fn net(curve: &Curve) -> Option<&BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Ellipse(e) => Some(&e.base),
        CurveKind::Hyperbola(h) => Some(&h.base),
        _ => None,
    }
}

/// The circle a circle kind is labelled with: its centre, its plane's unit normal and radius.
pub fn circle_label(curve: &Curve) -> Option<(Point3, Vec3, f64)> {
    match curve.kind() {
        CurveKind::Ellipse(e) if e.circle && e.radius_x == e.radius_y => {
            let n = e.position.x_axis().cross(e.position.y_axis());
            Some((e.position.origin(), n, e.radius_x))
        }
        _ => None,
    }
}

/// Edge `e` of `b` run forward (from its start vertex) or back, its vertices' points its ends.
#[must_use]
pub fn edge_run(b: &Brep, e: EdgeId, forward: bool) -> Option<Run<'_>> {
    let ed = b.edge(e).ok()?;
    let curve = ed.curve.as_ref()?;
    let v0 = edge::start_vertex(b, e).ok()??;
    let v1 = edge::end_vertex(b, e).ok()??;
    let (p0, p1) = (b.vertex(v0).ok()?.point, b.vertex(v1).ok()?.point);
    Some(Run {
        curve,
        interval: ed.interval,
        forward,
        ends: if forward { [p0, p1] } else { [p1, p0] },
    })
}
