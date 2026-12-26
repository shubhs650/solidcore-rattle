// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry5::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry9::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_brep1::intersect::curve_class::p7::*;

use std::borrow::Cow;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_box, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::{span, Nurbs};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::native_affine::{exact_four_products_zero, of_line};
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::expansion;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::{eff_zero_ang_rad, scaled_zero, xsect_tol_3d_from_zones, ScaledZero};
use crate::intersect::curve_class::p3::{curve_is_degenerate, straight_run_on_line};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification, Precedence,
};
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p1 as qf1;
use crate::query::face::p2 as qf2;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};

use super::p1::{
    get_curve_curve_angle, missing_defect, src_zone_tol_3d_of,
    xsect_tol_2d_or_3d_for_classify_pair, CurveClassification, CurveInterval, IntervalPosition,
    TouchData, PC_NO_OBJECT,
};

/// [`crate::topology::face::p4::find_vertex_sector`] of face `f` of `b`.
#[allow(clippy::too_many_arguments)]
pub fn find_vertex_sector_in(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    v: VertexId,
    curve: &Curve,
    uv_curve: Option<&Curve>,
    from: f64,
    to: f64,
    direction: OrientType,
    src_zone_tol_3d: f64,
    uv_space_okay: bool,
) -> Result<EndInside> {
    let sector = crate::topology::face::p4::find_vertex_sector(
        k,
        b,
        f,
        crate::topology::face::p4::FindVertexSectorArgs {
            vertex: v,
            curve,
            uv_curve,
            param_at_vertex: from,
            param_ivl_end: to,
            orientation: direction,
            zone_tol_3d: src_zone_tol_3d,
            validate_sector: true,
            uv_space_okay,
        },
    )?;
    Ok(EndInside {
        inside: sector.vertexuse.is_some(),
        possible_problem: sector.possible_problem,
    })
}
