// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::ball_patch` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::eval;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::p2::ControlPointForm;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

pub const OP_CREATE: &str = "surface::ball_patch::BallPatch::create";
pub const OP_OFFSET: &str = "surface::ball_patch::BallPatch::create_offset_surface";
pub const OP_TRANSFORM: &str = "surface::ball_patch::BallPatch::transform";
pub const OP_CURVE_ON_SPHERE: &str = "surface::ball_patch::BallPatch::is_curve_on_sphere";
pub const OP_CERTIFIED: &str = "surface::ball_patch::BallPatch::create_certified";
pub const OP_READ: &str = "surface::ball_patch::BallPatch::read_from_db";

/// `SURF_BASE_TYPE` (`SmTypes.h`).
const SURF_BASE_TYPE: i64 = 15000;

/// `SmBallPatch_TYPE` (`SURF_BASE_TYPE + 42`, the fork's `SmSurfTypes.h`).
pub const BALL_PATCH_TYPE: i64 = SURF_BASE_TYPE + 42;

/// `kBallPatchRelTol` (the fork's capi `smlib_flat.cpp`, bc814a5): a net is on its
/// definition's sphere when `|X - C W|^2 - R^2 W^2` is zero to this much of the sphere's
/// size squared, `(R max W)^2`, past the rounding of computing it
/// ([`BallPatch::is_on_sphere`]).
pub const ON_SPHERE_REL_TOL: f64 = eval::sphere::ON_SPHERE_REL_TOL;

/// A point's coordinates.
pub const fn xyz(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// A NURBS surface's form for the evaluator: its knots and homogeneous control points as
/// stored (weight 1 where it is not rational); `None` without NURB data.
pub fn surface_form(net: &BSplineSurface) -> Option<eval::Surface> {
    let n = net.gw_nurb()?;
    let w = |c: &CPoint| if c.w == NOW { 1.0 } else { c.w };
    Some(eval::Surface::RationalSpline {
        u_knots: n.u_knots().to_vec(),
        v_knots: n.v_knots().to_vec(),
        homogeneous: n
            .rows()
            .map(|r| r.iter().map(|c| [c.x, c.y, c.z, w(c)]).collect())
            .collect(),
    })
}

/// A NURBS curve's form for the evaluator, as [`surface_form`] (z 0 for a 2D curve).
pub fn curve_form(c: &BSplineCurve) -> Option<eval::Curve> {
    let n = c.nurb.as_ref()?;
    Some(eval::Curve::RationalSpline {
        knots: n.knots().to_vec(),
        homogeneous: n
            .cpts()
            .iter()
            .map(|p| {
                let w = if p.w == NOW { 1.0 } else { p.w };
                [p.x, p.y, if p.z == NOZ { 0.0 } else { p.z }, w]
            })
            .collect(),
    })
}

/// `true` when `x > 0` (`false` for NaN), the fork's `!( x > 0.0 )` refusals negated.
pub fn positive(x: f64) -> bool {
    x.partial_cmp(&0.0) == Some(std::cmp::Ordering::Greater)
}
