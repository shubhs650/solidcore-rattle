// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p1` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::{CIRCLE_TYPE, LINE_TYPE};
use crate::curve::ellipse::EllipseOptions;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::next_up;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::are_same;
use crate::geom::tol::are_same_to_tol;
use crate::geom::tol::is_zero;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{
    max3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, INFINITE_PARAMETER, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, IsoCurveOptions, LocationType, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::surface::surface::p2::{scale_step_angular_derivatives, CONE_TYPE, CYLINDER_TYPE};
use crate::topology::database_io::{DatabaseReader, FileType};

pub const OP_CANONICAL: &str = "surface::cone::p1::Cone::create_canonical";
pub const OP_CYL_CANONICAL: &str = "surface::cone::p1::Cone::create_canonical_cylinder";
pub const OP_CYL_BOUNDED_CANONICAL: &str = "surface::cone::p1::Cone::create_canonical_bounded_cylinder";
pub const OP_ADJUST: &str = "surface::cone::p1::Cone::adjust_step_uv_domain";
pub const OP_ISO: &str = "surface::cone::p1::Cone::create_iso_parametric_curve";
pub const OP_TO_NURBS: &str = "surface::cone::p1::Cone::convert_uv_from_step_to_nurbs";
pub const OP_TO_STEP: &str = "surface::cone::p1::Cone::convert_uv_from_nurbs_to_step";
pub const OP_EVAL: &str = "surface::cone::p1::Cone::evaluate";
pub const OP_EVAL_STEP: &str = "surface::cone::p1::Cone::evaluate_step";
pub const OP_GEN: &str = "surface::cone::p1::Cone::gen_curve";
pub const OP_NEW_UNBOUNDED: &str = "surface::cone::p1::Cone::new_unbounded";
pub const OP_TRANSFORM: &str = "surface::cone::p1::Cone::transform";

use crate::error::surface::SurfaceFailure;

/// `SM_DEG2RAD(a)` = `a * (SM_PI / 180.0)`.
pub fn deg2rad(a: f64) -> f64 {
    a * (PI / 180.0)
}

/// The apex of a cone ([`Cone::apex`], `GetApex`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Apex {
    /// The shape is a cylinder (`bIsCylinder`): no apex, `point` is the origin and
    /// `param` is `0` (upstream returns `SM_ERR` with these outputs).
    pub is_cylinder: bool,
    /// The apex point, or the cylinder's origin (`rApexPoint`).
    pub point: Point3,
    /// The STEP (height) parameter of `point` (`dApexParam`).
    pub param: f64,
}

/// The canonical data of a cone ([`Cone::canonical`], `GetCanonical`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConeCanonical {
    /// The placement: origin on the axis (bottom circle centre), 0 and 90 degree axes.
    pub origin: Axis2Placement,
    /// The radius at the origin (`rdRadius`).
    pub radius: f64,
    /// The semi-angle in degrees (`rdSemiAngleDeg`; `0` for a cylinder).
    pub semi_angle_deg: f64,
    /// The NURB's u is the linear direction (`pOptSwapUV`).
    pub swap_uv: bool,
    /// The NURB's linear direction runs from the top (`pOptInsideOut`).
    pub inside_out: bool,
}

/// A point mirrored through the apex ([`Cone::positive_point`], `GetPositivePoint`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PositivePoint {
    /// The point was on the far side of the apex and has been reflected (the return
    /// value).
    pub negated: bool,
    /// The point, or its reflection through the apex (`rPositivePoint`).
    pub point: Point3,
    /// The apex parameter (`dApexParam`).
    pub apex_param: f64,
}

/// The STEP parameters of a point on the cone ([`Cone::step_inversion`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConeStepInversion {
    /// STEP parameters: angle in degrees, height (`rdAnalUVParameter`).
    pub uv: Point2,
    /// The point's location (`reLocation`).
    pub location: LocationType,
    /// The angle is inside the sweep (upstream returns `SM_ERR` with these outputs
    /// otherwise).
    pub inside: bool,
}

/// The result of [`total_coincidence_checker`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Coincidence {
    /// The curves coincide (`rbAreCoinc`).
    pub coincident: bool,
    /// Their senses are opposite (`rbReversed`); `None` is `UNSURE`.
    pub reversed: Option<bool>,
}

/// Whether an unbounded cone's height maps onto its NURB's linear interval as a bounded
/// cone's does (reversed when inside out) instead of upstream's negation (WR-713, #2313):
/// when inside out and the negated STEP height interval is not the NURB's. An inside-out
/// unbounded cone's NURB runs over the STEP heights reversed, so negation holds only for
/// an interval symmetric about 0 (the infinite cylinder's), where it is kept. Upstream
/// negates every inside-out unbounded height, which names another height on the NURB.
pub fn unbounded_maps_linearly(
    inside_out: bool,
    step_ivl: &Extent1d,
    nurb_ivl: &Extent1d,
) -> bool {
    inside_out
        && (nurb_ivl.min().to_bits() != (-step_ivl.max()).to_bits()
            || nurb_ivl.max().to_bits() != (-step_ivl.min()).to_bits())
}
