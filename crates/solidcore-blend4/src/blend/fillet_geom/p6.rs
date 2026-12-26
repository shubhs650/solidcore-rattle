// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_geom::p6::*;
pub(crate) use ::solidcore_blend3::blend::fillet_geom::p6::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::SplitHints;
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverOps, RolloverGuesses};
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::line::Line;
use crate::error::blend::{BlendFailure, FilletSetUp};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::context::{MarkLock, MarkType};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::geom::tol::zone_tol3d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::BrepFaceServices;
use crate::surface::surface::p1::map_to_2d_dir;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::face::p2 as face2;
use crate::topology::topology_traverser::{collect_faces, Entity, FaceTraversalMarks};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId, VertexuseId};

use super::p1::{
    classify_face_point_in, interpolate_endpts_and_tangents, is_order_correct, set_rail_curve,
    FilStatus, FilletBrep, FilletCornerId, FilletCornerType, FilletEdgeType, FilletErrorType,
    FilletGeomId, FilletGeomType, FilletSolverId, FilletVertexType,
};
use super::p4::solver_of;

/// `JoinTwoFilletVertsByCurves`: appends to the ordered curve lists the curves of a
/// chain of `side_eus` edges that leads from `start_fv` to `end_fv`, each with its UV
/// trim curve (`GetUVTrimCurve`: the use's or its mate's) and its orientation along
/// the chain. When every UV curve of the lists is present the chain is tested in UV
/// space: a side edge whose UV start is more than `uv_tol` from the chain's end is
/// skipped when the gap is too large in UV, or when the fillet surface puts the two
/// points more than ten times the solver's tolerance apart. Returns `rbMadeConnection`:
/// whether the chain reached `end_fv`. `g` is the fillet geometry (`fb`'s), `solvers`
/// resolves its solver.
///
/// `uv_tol` is the caller's 3D tolerance mapped to the fillet surface's parameters along
/// u, at the middle of the surface. Too large in UV is more than 20 times that tolerance
/// turned to the gap's own direction ([`uv_tol_towards`]; not upstream, #18204: upstream
/// skips beyond `20 * uv_tol` in every direction, so a gap across the round, where a
/// parameter step covers far less length than along it, was skipped while inside the
/// tolerance in 3D). Along u, for a gap of no length and for a geometry without fillet
/// surface, that is `20 * uv_tol`. Every gap over `uv_tol` that is kept has passed the 3D
/// test.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for empty curve lists or a geometry without solver
/// (upstream reads `GetLast()` of an empty array, dereferences `NULL`);
/// `SM_ERR_NULL_POINTER` for a missing last curve, side edge or fillet surface; those
/// of the curve and surface evaluations.
#[allow(clippy::too_many_arguments)]
pub fn join_two_fillet_verts_by_curves(
    k: &Kernel,
    fb: &FilletBrep,
    g: FilletGeomId,
    start_fv: Option<VertexId>,
    end_fv: Option<VertexId>,
    side_eus: &[EdgeuseId],
    uv_tol: f64,
    curves_3d: &mut Vec<Option<Curve>>,
    uv_curves: &mut Vec<Option<Curve>>,
    curve_orients: &mut Vec<OrientType>,
    solvers: &[FilletSolver],
) -> Result<bool> {
    join_two_fillet_verts_by_curves_resolved(
        k,
        fb,
        g,
        start_fv,
        end_fv,
        side_eus,
        uv_tol,
        curves_3d,
        uv_curves,
        curve_orients,
        &|id, op| solver_of(solvers, id, op),
    )
}
