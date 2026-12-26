// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface_n_lib::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p2::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::p2::*;

use crate::curve::curve::p1::{SpanAccuracy, MAX_APPROX_SPANS};
use crate::curve::curve::p2::Curve as SmCurve;
use crate::curve::curve::p2::add_to_curve;
use crate::curve::curve::p2::flush_crv;
use crate::curve::curve::p2::pop_stack;
use crate::curve::curve::p2::push_point;
use crate::curve::curve::p2::stack_look;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::tangent_field::CurveEnd as TangentFieldEnd;
use crate::curve::tangent_field::TangentDirType;
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignored, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::certified::{next_down, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::acos;
use crate::geom::vector3d::Point3;
use crate::geom::vector3d::Vec3;
use crate::math::det;
use crate::math::{
    max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, BSplineCurveForm, BoundingBoxRequest, CanonicalData, ControlPointForm, KnotType,
};
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use crate::nurbs::crv_basic::Boundary;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_tool::p2::KnotMap;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::index::at;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, srf_power_basis_eval_derivs, MAX_DERIVATIVE, UNIT};
use crate::nurbs::srf_adv::p1::{create_skin_spine, SkinDerivs, SkinSpineOptions, SpineAlignment};
use crate::nurbs::srf_adv::p5::{
    create_skin_srf_boundary_continuity_mapped, BoundaryContinuity, SkinBoundaryOptions,
};
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_tool::p1::extract_patch;
use crate::surface::surface::Surface as SmSurface;

use super::p1::create_nlib_curve;
use super::p1::create_nlib_surface;
use super::p1::make_knots;
use super::p1::COONS_FACE_BOTTOM;
use super::p1::COONS_FACE_LEFT;
use super::p1::COONS_FACE_RIGHT;
use super::p1::COONS_FACE_TOP;

/// A neighbour surface of [`BSplineSurface::create_corner_blend`] (upstream's
/// `SmSurface*`).
#[derive(Debug, Clone, Copy)]
pub struct BlendNeighbour<'a> {
    /// The surface itself, with its kind and owner: `sm_CreateNonRationalCurve`
    /// drops rational curves onto it through the virtual `SmSurface::DropCurve`, and
    /// the cross-tangent construction evaluates it through the virtual
    /// `SmSurface` evaluators.
    pub surface: &'a SmSurface,
}

// ---- tangent-field callees --------------------------------------------------------------

/// `curve` as an `SmCurve` (the same object upstream: the NURB and flags as they are,
/// without the copy constructor's knot fix-up).
pub fn as_sm_curve(curve: &BSplineCurve) -> SmCurve {
    SmCurve::from(BSplineCurve {
        dim: curve.dim,
        nurb: curve.nurb.clone(),
        nurb_is_borrowed: curve.nurb_is_borrowed,
        out_of_bounds_enabled: curve.out_of_bounds_enabled,
        knot_type: curve.knot_type,
        form: curve.form,
    })
}

/// Side `ii`'s UV curve and surface, `None` when either is missing.
pub fn coons_side<'a>(
    uv_curves: &'a [Option<BSplineCurve>],
    surfaces: &[Option<&'a SmSurface>],
    ii: usize,
) -> Option<(&'a BSplineCurve, &'a SmSurface)> {
    let uv = uv_curves.get(ii)?.as_ref()?;
    let srf = (*surfaces.get(ii)?)?;
    Some((uv, srf))
}

/// Whether each end (start, end) of side `ii` is a corner whose normal the loop curves
/// fix, for [`coons_corner_stations`]: not where the side it meets there has no surface.
/// `create_corner_blend` refuses a side without a surface unless its curve is degenerate,
/// so such a side is a single point and both its ends are a collapsed corner (the apex of
/// a three-sided corner), where the patch normal has no value to approach.
pub fn coons_fixed_corners(surfaces: &[Option<&SmSurface>], ii: usize) -> [bool; 2] {
    let has = |side: usize| surfaces.get(side).copied().flatten().is_some();
    let (start, end) = if ii == BOT || ii == TOP {
        (LEFT, RIGHT)
    } else {
        (BOT, TOP)
    };
    [has(start), has(end)]
}

/// A Coons corner patch's sides (left, bottom, right, top): each side's 3D curve, UV curve
/// and surface, and which sides lie on faces of the body (bit `i` for side `i`; WR-613).
pub struct CoonsSides<'c, 's> {
    /// Each side's 3D curve as `CreateCornerBlend` was given it: the curve the body's edge
    /// at that side runs along (not its non-rational approximation the patch interpolates).
    pub curves: &'c [SmCurve],
    /// Each side's UV curve on its surface.
    pub uv_curves: &'c [Option<BSplineCurve>],
    /// Each side's surface.
    pub surfaces: &'c [Option<&'s SmSurface>],
    /// The sides on faces of the body.
    pub face_sides: u32,
}
