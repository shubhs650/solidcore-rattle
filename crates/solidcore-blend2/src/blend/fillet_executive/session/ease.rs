// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::ease` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use crate::blend::blend_setback::{ease_surface_of, interval_in, uv_at, EaseRamp};
use crate::blend::fillet_geom::p1::{FilletGeomId, FilletVertexType, SurfaceHandle};
use crate::blend::fillet_section::section::{GnFaces, GnSectionFsg};
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, EaseGeometry, EaseInput, EaseStop};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::{approx_tol3d, zone_tol3d};
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, EdgeId, VertexId};

use super::FilletObject;

const OP: &str = "blend::fillet_executive::session::ease";

/// `SM_ERR`: the ease stops at `stop` ([`BlendFailure::EaseNotBuilt`]).
pub fn stop(stop: EaseStop) -> SolidError {
    SolidError::blend(OP, BlendFailure::EaseNotBuilt(stop))
}

/// `SM_ERR_NULL_POINTER` (`NER`): a thing the ease reads lacks `input`
/// ([`BlendFailure::EaseInputMissing`]).
pub fn missing(input: EaseInput) -> SolidError {
    SolidError::blend(OP, BlendFailure::EaseInputMissing(input))
}

/// [`missing`] at the entity `at`.
pub fn missing_at(input: EaseInput, at: EntityRef) -> SolidError {
    SolidError::blend_at(OP, BlendFailure::EaseInputMissing(input), at)
}

/// `SM_ERR_NULL_POINTER` (`NER` of the cast): `geometry` has no B-spline form
/// ([`BlendFailure::EaseGeometryNotBSpline`]).
pub fn not_bspline(geometry: EaseGeometry) -> SolidError {
    SolidError::blend(OP, BlendFailure::EaseGeometryNotBSpline(geometry))
}

/// A step that cannot fail did ([`BlendFailure::Defect`], status `SM_ERR`), `why` saying
/// why it is the kernel's fault.
pub fn defect(why: &'static str) -> SolidError {
    SolidError::blend(OP, BlendFailure::Defect { why })
}

/// A missing thing the executive built ([`BlendFailure::Defect`] keeping the upstream `NER`
/// status `SM_ERR_NULL_POINTER`), `why` saying why it is always there.
pub fn null_defect(why: &'static str) -> SolidError {
    Failure::new(OP, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// Why a round solver's edge uses and their edges are there.
pub const SOLVER_EDGES: &str = "a round solver lacks an edge use, or its edge use an edge: a \
     solver is set up on the two edge uses of the edge it rolls along";

/// Why a curve's evaluation gives its point and first derivative.
pub const EVALUATED: &str = "the filleted edge's curve evaluated with one derivative gives no \
     point or tangent: a curve's evaluation returns its point and each derivative asked for";

/// The B-spline part of a curve (`SM_CAST_PTR(SmBSplineCurve, ..)`): the kinds derived from
/// `SmBSplineCurve`; `NULL` (`None`) for the others.
pub fn bspline_curve(curve: &Curve) -> Option<&BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(c) => Some(c),
        CurveKind::Line(c) => Some(c.base()),
        CurveKind::Ellipse(c) => Some(c.base()),
        CurveKind::Hyperbola(c) => Some(c.base()),
        CurveKind::Parabola(c) => Some(c.base()),
        _ => None,
    }
}

/// `FindParameterAtArcLength` under `SER` (`SM_ERR_NOT_CONVERGING` is an error), with the
/// edge's tolerance as the curve owner's.
pub fn arc_length_param(
    k: &Kernel,
    curve: &Curve,
    start: f64,
    length: f64,
    owner_zone_tol_3d: Option<f64>,
) -> Result<f64> {
    let r =
        curve.find_parameter_at_arc_length_with_zone_tol(k, start, length, owner_zone_tol_3d)?;
    if r.converged {
        Ok(r.end_param)
    } else {
        // the cause's status is `r.status()` of an unconverged search, `SM_ERR_NOT_CONVERGING`
        Err(SolidError::blend(
            OP,
            BlendFailure::ArcLengthNotConverged {
                start,
                length,
                stopped_at: r.end_param,
            },
        ))
    }
}
