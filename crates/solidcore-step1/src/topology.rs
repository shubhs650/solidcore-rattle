// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::vec::Vec3Geom as _;
use std::cell::OnceCell;
use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;

pub use crate::assembly::Solid;
use crate::assembly::Bound;
use crate::assembly::EdgeB;
use crate::assembly::Kind;
use crate::assembly::MAX_SPLINE_DEGREE;
use crate::assembly::MAX_SPLINE_POINTS;
use crate::assembly::MAX_TOLERANCE;
use crate::assembly::VERTEX_GAP_MARGIN;
use crate::assembly::index;
use crate::assembly::reverse;
use crate::assembly::spline_curve;
use crate::assembly::spline_surface;
use crate::assembly::transposed;
use crate::assembly::unsupported;
use crate::assembly::v3;
use crate::kernel::{CurveEval, SurfaceEval};
use solidcore_ops::pcurve::{KernelTrims, TrimFace, Trims};
use solidcore_record::Vec3;
use solidcore_record::brep::{self, Brep, Curve as BCurve, Curve2, Frame, Natural, Surface as BSurface, Vertex};

use crate::geom::{BSplineCurve, BSplineSurface, Curve, P3, Placement, Transform, cross, dot, norm, scale, sub};
use crate::p21::{Entity, Exchange, Param};
use crate::read::{R, Reader};
use crate::units;
use solidcore::math::det;

pub mod swept;
/// Deepest nesting of ORIENTED_EDGE in ORIENTED_EDGE, ORIENTED_FACE in ORIENTED_FACE.
pub const MAX_NESTING: usize = 4;

pub fn frame(p: &Placement) -> Frame {
    Frame { origin: p.origin, x_axis: p.ref_direction, y_axis: p.y() }
}

/// A CURVE_REPLICA's curve: the parent (under its SURFACE_CURVE and TRIMMED_CURVE wrappers)
/// moved by `t`, as the same kind of curve, with the parent's parameter. A mirroring operator
/// would turn a conic over, so it is not supported.
pub fn replicate(parent: &Curve, t: &Transform, depth: usize) -> R<Curve> {
    if depth > MAX_NESTING {
        return Err("curve replicas nested too deeply".into());
    }
    if !t.is_proper() {
        return Err(unsupported("a CURVE_REPLICA that mirrors"));
    }
    let place = |p: &Placement| Placement { origin: t.point(p.origin), axis: t.direction(p.axis), ref_direction: t.direction(p.ref_direction) };
    let k = t.scale;
    Ok(match parent {
        Curve::Line { origin, direction, magnitude } => {
            Curve::Line { origin: t.point(*origin), direction: t.direction(*direction), magnitude: magnitude * k }
        }
        Curve::Circle { position, radius } => Curve::Circle { position: place(position), radius: radius * k },
        Curve::Ellipse { position, semi_axis_1, semi_axis_2 } => {
            Curve::Ellipse { position: place(position), semi_axis_1: semi_axis_1 * k, semi_axis_2: semi_axis_2 * k }
        }
        Curve::Hyperbola { position, semi_axis, semi_imag_axis } => {
            Curve::Hyperbola { position: place(position), semi_axis: semi_axis * k, semi_imag_axis: semi_imag_axis * k }
        }
        Curve::Parabola { position, focal_dist } => Curve::Parabola { position: place(position), focal_dist: focal_dist * k },
        Curve::BSpline(b) => {
            let mut moved = (**b).clone();
            moved.points = b.points.iter().map(|p| t.point(*p)).collect();
            Curve::BSpline(Box::new(moved))
        }
        Curve::Polyline(points) => Curve::Polyline(points.iter().map(|p| t.point(*p)).collect()),
        Curve::SurfaceCurve { curve_3d: inner, .. } | Curve::Trimmed { basis: inner, .. } => replicate(inner, t, depth + 1)?,
        Curve::Replica { parent, transform } => replicate(&replicate(parent, transform, depth + 1)?, t, depth + 1)?,
        Curve::OffsetCurve3d { .. } => return Err(unsupported("a CURVE_REPLICA of an OFFSET_CURVE_3D")),
    })
}
