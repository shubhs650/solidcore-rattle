// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p9` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use super::p1::src_zone_tol_3d_of;
use super::p1::SourceReach;
use super::p5::insert_solutions;
use super::CurveClassification;
use crate::curve::contact::NativeSupport;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p5::make_curve_cache;
use crate::curve::curve::p6::DroppedPoint;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::curve_cache::CurveCache;
use crate::error::{ignored, Result, SolidError};
use crate::geom::context::ALL_MARKS;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{
    coincidence_tol_3d, contact_tol_3d, within_coincidence_tol, xsect_tol3d,
    xsect_tol_3d_from_zones,
};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::surface::surface::p1::{map_to_2d, map_to_2d_on_curve};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::p1::FaceContainment;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::{Brep, BrepId};
use crate::EntityRef;
use std::cell::OnceCell;

use super::p1::missing_defect;
use crate::error::intersect::IntersectFailure;
use crate::error::Failure;
pub fn lifted(k: &Kernel, uv: &Curve, surface: &Surface) -> Result<Curve> {
    Ok(Curve::from(CrvOnSurf::new(
        k,
        uv.clone_for_evaluation()?,
        surface.clone_for_evaluation()?,
        Some(surface.natural_uv_domain_with_nurb(k)?),
        0,
    )?))
}
