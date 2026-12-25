// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::mixed` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub use solidcore_kernel::blend::blend_corner::mixed::algebra;

use crate::math::det;
use algebra::{Crv, Side, TwistTerm, V4};
use crate::blend::fillet_corner::p1::test_g1_continuity;
use crate::blend::fillet_corner::topology::check_tangential_edgeuse_at_vertex;
use crate::blend::fillet_geom::p1::FilStatus;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{
    BlendFailure, CornerInput, CornerStep, FilletSetUp, MixedStep, SolverFailure,
};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_adv::p1::CurveEnd;
use crate::nurbs::knots::Side as KnotSide;
use crate::query::edge_turn::{leaving_tangent, Leaving};
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// A defect of `op`: a step the Mixed corner's own checks or constructions promise did
/// not hold (`why`).
#[track_caller]
pub fn defect(op: &'static str, why: &'static str) -> SolidError {
    SolidError::blend(op, BlendFailure::Defect { why })
}

/// Invalid input to `op`: the caller's corner, fillet B-rep or body is not what the corner's
/// construction reads (`input`), about `entity` where the check reads one, with the status
/// the site returned before ([`CornerInput::upstream_status`]). The entry points are public
/// and take a caller's corner.
#[track_caller]
pub fn bad_input(op: &'static str, input: CornerInput, entity: Option<EntityRef>) -> SolidError {
    corner_input(op, input, entity).into_error()
}

/// The [`Failure`] of [`bad_input`], located at `entity` where there is one.
#[track_caller]
pub fn corner_input(op: &'static str, input: CornerInput, entity: Option<EntityRef>) -> Failure {
    let failure = Failure::new(op, BlendFailure::CornerInputInvalid { input, entity });
    match entity {
        Some(at) => failure.at(at),
        None => failure,
    }
}

/// An edge of the caller's body that the corner reads, `edge`, has no curve: the caller's
/// input, [`BlendFailure::EdgeWithoutCurve`] at the edge, status `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn edge_without_curve(op: &'static str, edge: EdgeId) -> SolidError {
    SolidError::blend_at(op, BlendFailure::EdgeWithoutCurve, EntityRef::Edge(edge))
}

/// `sm_MixedLeaving`: the unit tangent of an edge leaving a vertex.
///
/// An edge's start vertex is its curve's start (its interval's least parameter), so the
/// curve's derivative taken inside the edge points into it at its start and out of it at
/// its end, where it is turned. Inside the edge means one-sided: from the interval above
/// the start (`from_left` true) and from the interval below the end (`from_left` false);
/// [`edge::end_tangent`] takes both from above, which at the end reads past the edge. A
/// closed edge leaves its vertex at its start (fork b785227). The evaluation is
/// [`crate::query::edge_turn::leaving_derivative`]'s ([`crate::query::edge_turn::leaving_tangent`]);
/// this adds the closed edge's start and
/// this module's errors (a vertex the edge does not meet, no curve, a tangent of no length).
pub fn leaving(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    vertex: VertexId,
    op: &'static str,
) -> Result<Vec3> {
    let at_start = edge::start_vertex(b, e)? == Some(vertex);
    if !at_start && edge::end_vertex(b, e)? != Some(vertex) {
        return Err(bad_input(
            op,
            CornerInput::EdgeOffVertex,
            Some(EntityRef::Edge(e)),
        ));
    }
    // the one evaluation, inside the edge and turned away from the vertex
    let d = match leaving_tangent(k, b, e, at_start)? {
        Leaving::NoCurve => {
            return Err(edge_without_curve(op, e))
        }
        Leaving::NoTangent => {
            return Err(defect(
                op,
                "the curve's evaluation at the vertex returned no first derivative, though one was asked for",
            ))
        }
        Leaving::Tangent(d) => d,
    };
    d.unitize()
}
