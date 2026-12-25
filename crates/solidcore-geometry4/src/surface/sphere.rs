// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::sphere` has in this crate, besides all that the crates below have under this name.


use crate::curve::ellipse::EllipseOptions;
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_coplanar_circle_intersect, point_project_to_plane,
    shell_sort_double_array, triangle_decomposition,
};
use crate::geom::geom_utility::p2::{
    sphere_circle_sphere_circle_intersect, ContinuityType, CurveIntersection,
};
use crate::geom::tol::{are_same, are_same_to_tol, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::math::det;
use crate::math::{
    max2, min2, rad_to_deg, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_PARAM, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, IsoCurveOptions, LocationType, SurfParamType,
};
use crate::nurbs::math::gamma;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::nurbs_srf::copy_nurb_surface;
use crate::surface::surf_of_revolution::IsoCircles;
use crate::surface::surface::p1::convert_domain_from_nurbs_to_step_with;
use crate::surface::surface::p2::scale_step_angular_derivatives;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p2::SPHERE_TYPE;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

pub const OP_NEW: &str = "surface::sphere::Sphere::new";
pub const OP_SPHERE_STEP_INV: &str = "surface::sphere::Sphere::step_inversion";
pub const OP_CANONICAL: &str = "surface::sphere::Sphere::create_canonical";
pub const OP_CONVERT: &str = "surface::sphere::Sphere::convert_uv";
pub const OP_EVAL_STEP: &str = "surface::sphere::Sphere::evaluate_step";
pub const OP_REBUILD: &str = "surface::sphere::Sphere::rebuild_step_from_nurb_parameters";
pub const OP_TRANSFORM: &str = "surface::sphere::Sphere::transform";
pub const OP_OFFSET: &str = "surface::sphere::Sphere::create_offset_surface";
pub const OP_NURB_SPHERE: &str = "surface::sphere::Sphere::is_nurb_surface_sphere";
pub const OP_PLANE: &str = "surface::sphere::Sphere::intersect_with_plane";
pub const OP_CONE: &str = "surface::sphere::Sphere::intersect_with_cone";
pub const OP_TRIM: &str = "surface::sphere::Sphere::create_trimmed_circle_segments";

/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
pub const ANALYTIC_TOL_SCALE: f64 = 100.0;

/// The sphere's own data, captured for the iso curves the base class makes.
#[derive(Debug, Clone, Copy)]
pub struct Shape {
    pub radius: f64,
    pub inside_out: bool,
}

/// The result of [`Sphere::step_inversion`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SphereStepInversion {
    /// `rdAnalUVParameter`: the STEP parameters of the point, degrees about the axis
    /// and degrees of latitude.
    pub uv: Point2,
    /// `reLocation`: [`LocationType::Pole`], [`LocationType::USeam`],
    /// [`LocationType::Interior`] or [`LocationType::Exterior`].
    pub location: LocationType,
    /// The status was `SM_SUCCESS`: the point is within the tolerance of the
    /// surface (`SM_ERR` for a point farther, or at the sphere's centre, where the
    /// outputs are `(0, 0)` and exterior).
    pub on_surface: bool,
    /// The inversion answered (`SmSurface::STEPInversionAnswered` of the SolidCraft
    /// fork's status, tangency-labs/smlib dfc7cb6): `false` only for the centre of a
    /// sphere no larger than the tolerance, which is on it but has no parameters
    /// (`SM_ERR`); a point off the sphere is an answer
    /// (`SM_ERR_NOT_WITHIN_TOLERANCE`, with the dropped point's parameters).
    pub answered: bool,
}

/// `is >> value` of a double: stores the extracted value unless the stream's sentry
/// fails.
pub fn extract(s: &mut InputStream, slot: &mut f64) {
    if let Some(v) = s.extract_double() {
        *slot = v;
    }
}

/// `SM_ARE_SAME_TO_TOL(len, full, tol)` of the closed tests, `tol` in degrees.
pub fn closed_tol_deg(radius: f64) -> f64 {
    EFF_ZERO / max2(1.0, radius) * 180.0 / PI
}

/// `SM_DEG2RAD(a)` = `a * (SM_PI / 180.0)`.
pub fn deg2rad(a: f64) -> f64 {
    a * (PI / 180.0)
}

/// Not upstream: whether a parallel of radius `near` on a sphere of radius `radius`, the points'
/// coordinates up to `size`, is too narrow for the sphere's frame and sweep angles to be read
/// off it.
///
/// The parallel's normal, fitted to its points, carries their rounding over its radius
/// (`EPSILON * size / near`). An axis turned that much puts the parallel's centre, `radius` from
/// the sphere's, that many times `radius` off, so the angles measured about it are off by that
/// over `near` once more. At the equator they move a point by
/// `EPSILON * size * (radius / near)^2`. Lost is where that passes the analytic checks'
/// tolerance there, `10 * EFF_ZERO * (1 + size)` (test 8 of a surface of revolution,
/// [`crate::surface::surface::assert_valid`]).
pub fn parallel_is_lost(near: f64, radius: f64, size: f64) -> bool {
    let reach = radius / near;
    near < radius && f64::EPSILON * size * reach * reach > 10.0 * EFF_ZERO * (1.0 + size)
}

/// Not upstream: the rounding, in degrees, of the length of the half meridian (or of a
/// circle's STEP interval) that [`Sphere::is_nurb_surface_sphere`] and
/// [`Sphere::rebuild_step_from_nurb_parameters`] read off a form of degrees `(p, q)` whose
/// corner points are at most `corners` from the origin, its circle of radius `radius` and
/// its end angle of conditioning `conditioning`
/// ([`end_angle_conditioning`](crate::surface::surf_of_revolution::p1::end_angle_conditioning)); 0 without a
/// radius or a conditioning, or where the count below does not hold (upstream's fixed
/// tolerance alone then).
///
/// The length is `IsArc`'s end angle (its start is 0 by construction: the frame's X axis is
/// through the first sample), counted as definitions-and-certificates.md §4.4 counts
/// (#15039). With `|P| = 1 + |corners| + 2 r` (a point of the sphere is at most its diameter
/// from a corner) and `1.75 >= √3` turning a coordinate's bound into a point's:
///
/// | term | count | what it bounds |
/// |---|---|---|
/// | the points, through the fit | `S · 1.75 (γ_K + γ_33) \|P\|` | each sample and the end evaluated within `γ_K \|P\|` (`K = 16 (p + q + 2)`, the rational evaluation's operations); the fit's own roundings as moves of its points: the samples less the first (1), dropped into the plane (3 for the dot product, 21 for the plane's unit axes from two cross products and three units), and Cramer's rule for the centre (8; forward stable for 2 × 2, so its error is the conditioning's, `S`) |
/// | the centre put back | `2 · 1.75 γ_4 \|P\|` | `origin + u X + v Y` at the points' size (3), then `p - c` for the first sample and the end (1); a centre moved `δ` moves the end angle by `\|t_1 - t_e\| δ / r <= 2 δ / r` |
/// | the angle read | `γ_31 π r` | the final frame (21), the projected cross products and `angle_between` (9), `π` (1) |
/// | the degrees | `× (1 + γ_16)` | the sum, the division by `r` and the conversion, rounded outward |
///
/// `S` is the end angle's first-order sensitivity; its second-order remainder is at most `S
/// δ / r` of the first, so the allowance is widened by `1e-3` and the count is taken to hold
/// only where `S δ / r < 1e-3` (`δ` the first row's move). Upstream's `4 γ_K |P|` took the
/// fitted centre's error equal to a point's, which a half turn's fit does not keep: its end
/// angle moves `6.02 δ / r` (sampled uniformly) or `5.98 δ / r` (two rational quarter turns)
/// for points moved `δ`, not `4 δ / r` (`far_sphere_recognised.rs`,
/// `the_meridian_allowance_bounds_its_fit`).
pub fn meridian_rounding(
    p: usize,
    q: usize,
    corners: f64,
    radius: Option<f64>,
    conditioning: Option<f64>,
) -> f64 {
    let (Some(r), Some(s)) = (radius, conditioning) else {
        return 0.0;
    };
    if r.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) || !s.is_finite() {
        return 0.0;
    }
    let size = 1.0 + corners + 2.0 * r;
    let moved = 1.75 * (gamma(16 * (p + q + 2)) + gamma(33)) * size;
    if s * moved / r >= 1e-3 {
        return 0.0;
    }
    let position = s * moved + 2.0 * 1.75 * gamma(4) * size;
    let radians = (position / r + gamma(31) * PI) * (1.0 + 1e-3);
    rad_to_deg(radians) * (1.0 + gamma(16))
}
