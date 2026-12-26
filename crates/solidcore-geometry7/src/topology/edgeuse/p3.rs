// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::edgeuse::p3::*;
pub(crate) use ::solidcore_geometry6::topology::edgeuse::p3::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::content::{Content, ContentId, Digest};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::vec_lin_comb_two_vectors;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::ObjectKind;
use crate::geom::tol::{
    approx_tol_3d, are_same, brep_calc_edge_zone_tol_3d, context_xsect_tol_3d, gap_gain,
    xsect_tol_3d_from_zones, zone_tol3d, SmallTopoType,
};
use crate::geom::vector2d::Vec2;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::query::brep::LazyBrep;
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFail, DropCurveFailArgs, DropOutcome,
};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1::are_seam_curves;
use crate::topology::edgeuse::p1::brep_handle;
use crate::topology::edgeuse::p1::delete_uv_trim_curve;
use crate::topology::edgeuse::p1::drop_curve_fail;
use crate::topology::edgeuse::p1::edge;
use crate::topology::edgeuse::p1::faceuse;
use crate::topology::edgeuse::p1::faceuse_face;
use crate::topology::edgeuse::p1::mate;
use crate::topology::edgeuse::p1::orientation;
use crate::topology::edgeuse::p1::primary_edgeuse;
use crate::topology::edgeuse::p1::set_uv_trim_curve;
use crate::topology::edgeuse::p1::tolerance;
use crate::topology::edgeuse::p1::uv_trim_curve;
use crate::topology::edgeuse::p1::uv_trim_curve_pointer;
use crate::topology::edgeuse::p1::UvTrimCurveArg;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, ObjectHandle};

// `UNSURE` of `SmBoolean`.
use crate::error::SM_UNSURE as UNSURE;

/// `SM_SET_CREATE_UVTRIMCURVE_FAIL(SM_SUCCESS, path)`.
pub fn set_create_fail(
    k: &Kernel,
    fail: &mut DropCurveFail<ObjectHandle>,
    path: CreateUvTrimCurvePathType,
    surface: &Surface,
    curve: &Curve,
    surface_handle: ObjectHandle,
    curve_handle: ObjectHandle,
) {
    fail.set(&DropCurveFailArgs {
        outcome: DropOutcome::Dropped,
        from_call: 3,
        create_path_type: path,
        has_context: true,
        // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
        uv_domain: surface.natural_uv_domain_if_built(),
        surface: Some(surface_handle),
        curve: Some(curve_handle),
        interval: curve.natural_interval(),
        approx_tol_3d: approx_tol_3d(k, SmallTopoType::NormalSize),
        max_drop_to_surf_arg: 0.0,
        max_approx_dev: 0.0,
        uv_curves_arg: None,
        keep_all_drop_curves: UNSURE,
        degen_curve: UNSURE,
        degen_surf_u: UNSURE,
        degen_surf_v: UNSURE,
        drop_domain_is_contained: UNSURE,
        max_drop_to_surf: 0.0,
        ..DropCurveFailArgs::default()
    });
}
