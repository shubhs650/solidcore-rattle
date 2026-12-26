// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::edgeuse::p3::*;
pub(crate) use ::solidcore_geometry6::topology::edgeuse::p3::*;
pub(crate) use ::solidcore_geometry7::topology::edgeuse::p3::*;
pub(crate) use ::solidcore_geometry8::topology::edgeuse::p3::*;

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
use crate::topology::edgeuse::p1::{
    are_seam_curves, brep_handle, calc_dist_and_dev, delete_uv_trim_curve, drop_curve_fail, edge,
    faceuse, faceuse_face, mate, max_edge_face_gap, orientation, primary_edgeuse,
    set_uv_trim_curve, tolerance, uv_trim_curve, uv_trim_curve_pointer, UvTrimCurveArg,
};
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, ObjectHandle};

// `UNSURE` of `SmBoolean`.
use crate::error::SM_UNSURE as UNSURE;

/// [`gap_sample_key`] of `curve` over `interval` on `surface`, the edge's curve and interval
/// and the face's surface as the B-rep holds them (or evaluation copies of them,
/// [`Curve::clone_for_evaluation`], [`Surface::clone_for_evaluation`], which keep every part the
/// key reads): the same key.
pub(crate) fn gap_sample_key_of(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    surface: &Surface,
) -> Option<ContentId> {
    let mut d = fit_gap_edge_digest_of(k, curve, interval)?;
    d.tag(0x5A_3D1E);
    fit_gap_surface_key_of(d, surface)
}
