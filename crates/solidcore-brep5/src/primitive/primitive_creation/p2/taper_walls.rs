// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p2::taper_walls` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]


use crate::curve::composite_curve::{CompositeCurve, OffsetDirection};
use crate::curve::curve::p2::{CIRCLE_TYPE, LINE_TYPE};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::primitive::PrimitiveFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::gamma;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, rad_to_deg, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::NOW;
use crate::surface::cone::Cone;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::FaceCurvesInput;
use crate::topology::BrepId;

/// One profile curve, as its wall reads it (`sm_DraftWall`).
#[derive(Debug, Clone, Default)]
pub struct Wall {
    /// An arc of a circle, else a line.
    pub arc: bool,
    /// A line of no length on the profile: an arc's tangent plane at a corner.
    pub point: bool,
    /// Where the profile runs along it from.
    pub start: Point3,
    /// And to.
    pub end: Point3,
    // line
    /// Unit direction of travel.
    pub dir: Vec3,
    /// The offset at the far end, in the profile's plane.
    pub offset: Vec3,
    // arc
    pub center: Point3,
    /// The profile runs counterclockwise about it.
    pub axis: Vec3,
    pub x: Vec3,
    /// `axis x x`.
    pub y: Vec3,
    pub radius: f64,
    /// The radius at a fraction f of the height is `radius - f * shrink`.
    pub shrink: f64,
    /// Angles about `axis` from `x`, `end_ang > start_ang`.
    pub start_ang: f64,
    pub end_ang: f64,
    // the wall
    /// The parameter range its surface covers.
    pub lo: f64,
    pub hi: f64,
    /// Arc: the span ends, `lo` to `hi`.
    pub breaks: Vec<f64>,
}

/// A corner (or smooth joint) between the curve before and the curve after it
/// (`sm_DraftSeam`); with WR-571, a seam between
/// two walls next to each other over a stretch of the height: a corner of the profile,
/// or one where two walls meet once a wall between them has closed.
#[derive(Debug, Clone, Copy, Default)]
pub struct Seam {
    /// The seam's control points: the corner (its low end), its shoulder, the far end
    /// (its high end).
    pub p: Point3,
    pub s: Point3,
    pub x: Point3,
    /// The shoulder's weight.
    pub weight: f64,
    /// WR-571: the fractions of the height at `p` and at `x`.
    pub f0: f64,
    pub f1: f64,
}
