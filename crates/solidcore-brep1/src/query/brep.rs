// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::brep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::query::brep::*;
pub(crate) use ::solidcore_geometry4::query::brep::*;
pub(crate) use ::solidcore_geometry6::query::brep::*;
use crate::methods::*;

pub mod ray;
pub(crate) use ray::PreparationRequest;
pub(crate) use ray::RayPreparation;
pub use ray::RaySurfaceContext;

use core::cell::OnceCell;

use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::query::QueryFailure;
use crate::error::{native_failure, EntityRef, Result, SolidError};
use crate::geom::attribute::{Attribute, AttributeValue, Behavior};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::api_intersectors::CURVE_TOLERANCE;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::{Counted, Kernel};
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::knots::Side;
use crate::primitive::api_curves::create_line_segment;
use crate::query::api_queries::surface_closest_point;
use crate::query::edge as qe;
use crate::query::face::{p1 as qf1, p3 as qf3};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::{p1 as bp1, p2 as bp2};
use crate::topology::brep_cache::arena_identity;
use crate::topology::brep_cache::CacheObject;
use crate::topology::{edge, face, vertex, Brep, BrepEdit, BrepId, FaceId, NamingScheme, RegionId};
const OP_EVAL_NORMAL: &str = "query::brep::evaluate_surface_normal";

// ---- SM_API surface evaluation ------------------------------------------------------

/// The input checks the three evaluation entry points share: a surface, and a
/// parameter inside its natural domain (bounds included; `GetNaturalUVDomain`, which
/// makes a lazy analytic's missing NURB).
pub fn checked_surface<'s>(
    k: &Kernel,
    surface: Option<&'s Surface>,
    uv: Point2,
    op: &'static str,
) -> Result<&'s Surface> {
    let Some(surface) = surface else {
        return Err(SolidError::invalid_input(op, "no surface"));
    };

    // Negated in-range test so a NaN parameter is rejected too.
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let (lo, hi) = (domain.min(), domain.max());
    if !(uv.x >= lo.x && uv.x <= hi.x && uv.y >= lo.y && uv.y <= hi.y) {
        return Err(SolidError::invalid_input(
            op,
            "parameter outside the natural domain",
        ));
    }
    Ok(surface)
}

/// `SmApiEvaluateSurfaceNormal`: the unit normal of `surface` at `uv`, from the upper
/// interval in both directions on a knot (`EvaluateNormal(uv, TRUE, TRUE)`).
///
/// # Errors
///
/// Those of [`evaluate_surface_point`]'s input checks; those of
/// [`Surface::evaluate_normal`].
pub fn evaluate_surface_normal(k: &Kernel, surface: Option<&Surface>, uv: Point2) -> Result<Vec3> {
    checked_surface(k, surface, uv, OP_EVAL_NORMAL)?.evaluate_normal(k, uv, Side::Left, Side::Left)
}
