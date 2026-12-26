// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_geom::p2::*;
pub(crate) use ::solidcore_blend3::blend::fillet_geom::p2::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::borrow::Cow;

use super::p1::SplitHints;
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_custom_solver::ConstantRadiusAssistedFs;
use crate::blend::fillet_solver::edge_section::edge_section;
use crate::blend::fillet_solver::p1::{
    FilletSolver, FilletSolverOps, FilletSolverType, FilletSurfaceGeneratorType,
};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::{approx_tol3d, zone_tol3d, ANG_TOL_RAD};
use crate::geom::vector2d::Point2;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::nurbs::math::gamma;
use crate::query::brep::BrepFaceServices;
use crate::surface::normal_cone::{crossing_line_in_ball, CrossingLine};
use crate::surface::plane::p2::stop_on_warning;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled_in_place;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::edgeuse::p3::{
    evaluate_binormal, get_or_create_uv_trim_curve, BinormalOptions,
};
use crate::topology::face::p2 as face2;
use crate::topology::vertex;
use crate::topology::vertexuse as vertexuse_unit;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, FaceId, ObjectHandle, VertexId, VertexuseId};

use super::p1::{
    adjust_uv_on_seam, create_cubic_rail_rail_interpolant, evaluate_mate,
    interpolate_endpts_and_tangents, two_pnts_intersection, CornerLookup, FilStatus, FilletBrep,
    FilletCornerId, FilletCornerType, FilletEdgeType, FilletGeomId, FilletSolverId,
    FilletVertexType, SurfaceHandle,
};
use super::p4::{set_edge_curve, set_vertex_point};
use super::surface_plane_curve::{ends_on_both, surface_plane_curve};

/// Whether the rails of two rounds on the face they share (`face`; `pairs`: each round's
/// solver and its rail on that face) cross beside the vertex `vertex` their edges meet at,
/// ahead of it along both rails: on each round's own side of the vertex, where neither round
/// has run off its edge. Judged to second order at the vertex ([`rails_crossing`]'s rails,
/// exact for straight and circular edges on a plane): rails that run side by side (the edges
/// running on into each other), rails that cross only past the vertex along one of them
/// (one round too wide for the other) or behind it along both (the face turning back at the
/// vertex), and a rail its offset shrinks to a point, do not.
///
/// # Errors
/// [`SolverFailure::SolverEdgeUseMissing`] and the set-up causes of a solver without its
/// edge use, edge, vertex use or offset surface; those of [`second_order_rail_guess`].
pub fn rails_cross_beside_vertex(
    k: &Kernel,
    target: &Brep,
    face: FaceId,
    pairs: [(&FilletSolver, usize); 2],
    vertex: VertexId,
) -> Result<bool> {
    const OP: &str = "blend::fillet_geom::p2::rails_cross_beside_vertex";
    let mut ends: [Option<(EdgeId, f64, bool)>; 2] = [None, None];
    for (end, (fs, index)) in ends.iter_mut().zip(pairs) {
        let eu = solver_edgeuse(fs, index, OP)?;
        let e = eu1::edge(target, eu)?.ok_or_else(|| edge_use_without_edge(OP, eu))?;
        let ivl = edge::interval(target, e)?;
        *end = Some(rail_end_at_vertex(target, eu, e, &ivl, Some(vertex), OP)?);
    }
    let common = face_surface(target, Some(face), OP)?;
    let rails = rails_at_vertex(k, target, common, pairs, ends, OP)?;
    Ok(crossings_ahead(rails).is_some_and(|ahead| ahead.iter().any(Option::is_some)))
}
