// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_solver::p2::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_exact::class::curves_cross;
pub(crate) use crate::blend::fillet_exact::rational::FilletGeomParts;
use crate::blend::fillet_exact::{circle_spine_station, BlendQuadric, ExactBlend, QuadricKind};
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_geom::p1::{
    FilletBrep, FilletCornerId, FilletEdgeType, FilletErrorType, FilletGeom, FilletGeomId,
    FilletGeomType, FilletSolverId, FilletVertex, FilletVertexType, FilletVertexuse,
};
use crate::blend::fillet_geom::p2::{srf_srf_intersection, SrfSrfOptions};
use crate::blend::fillet_geom::p4::{set_edge_curve, set_vertex_point};
use crate::blend::fillet_solver::p1::check_edge_curve_domains;
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover;
use crate::blend::fillet_solver::p1::test_side_edge_convexity;
use crate::blend::fillet_solver::p1::wrap_closed_directions;
use crate::blend::fillet_solver::p1::FilStatus;
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_solver::p1::SeamDomain;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::{AnalyticShape, BlendFailure, SolverFailure};
use crate::error::{ignore_status, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::{BoundaryHandler, EvalNFunctions, LocalSolveNd};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::ANG_TOL_RAD;
use crate::geom::vector2d::Point2;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::{
    IntersectionPointType, SrfIndex, TsectPnt, MAX_USER_DOUBLES,
};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::NurbCircleParam;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p3::get_or_create_uv_trim_curve;
use crate::topology::face::p2 as face_p2;
use crate::topology::{edge, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, VertexId};
use crate::topology::{vertex, Vertexuse};
use crate::EntityRef;

/// `pFilletGeom->GetRail(i)`, dereferenced (`NULL` is `SM_ERR_NULL_POINTER`).
pub fn geom_rail(pseudo: &FilletBrep, g: FilletGeomId, i: usize) -> Result<EdgeId> {
    pseudo.geom(g)?.rail(i).ok_or_else(|| {
        SolidError::blend_null_defect(
            OP,
            "the fillet geometry has no rail at this index, though the solver gives each \
                 fillet geometry both rails when it creates it",
        )
    })
}

/// Not upstream (#17263): the section of a round whose spine `class` classifies as a circle,
/// in the half-plane through the axis and `centre`: the ball's centre on the class's centre
/// circle there ([`circle_spine_station`]) and its feet on the two faces' quadrics, as
/// `(centre, rail 0 point, rail 1 point)`.
///
/// # Errors
///
/// `SM_ERR` for a centre on the axis, offsets whose meridians do not cross there, and a face
/// with no foot.
pub fn class_section(class: &ExactBlend, centre: Point3) -> Result<(Point3, Point3, Point3)> {
    let c = circle_spine_station(class, centre)
        .ok_or_else(|| fail(SolverFailure::SpineStationNotFound))?;
    let [face0, face1] = &class.faces;
    let foot = |q: &BlendQuadric, side: usize| {
        q.foot(c)
            .ok_or_else(|| fail(SolverFailure::FootNotFound { side }))
    };
    Ok((c, foot(face0, 0)?, foot(face1, 1)?))
}

/// The first 'support' edge (`SM_FE_ON_EXTEND_EDGE` or `SM_FE_SPLIT_FACE`) at fillet
/// vertex `v` in `GetEdges` order and its other vertex.
pub fn support_edge_at(pseudo: &FilletBrep, v: VertexId) -> Result<Option<(EdgeId, VertexId)>> {
    for fe in vertex::edges(pseudo.brep(), v, None)? {
        let t = pseudo.fillet_edge(fe)?.fillet_edge_type();
        if t == FilletEdgeType::OnExtendEdge || t == FilletEdgeType::SplitFace {
            let other = edge::other_vertex(pseudo.brep(), fe, Some(v))?
                .ok_or_else(|| invalid("support edge without other vertex"))?;
            return Ok(Some((fe, other)));
        }
    }
    Ok(None)
}

/// `sm_FindRolloverSideEdge(pCC, rlCurrIndx, pRail, pOrigRailCurve, pOrigRailUVCurve,
/// pOrigFillet, bConvexFillet, rpSideEdge, rbIsTangentialSideEdge, rbTrimSideFaces,
/// rbOppositeNormals, rpRolloverCornerEU, rpRolloverCornerV, dTangencyTolRad,
/// iDebugLevel)`: walks the classified rail intervals from `io.curr_index` to the side
/// edge the rail runs into, telling a crash (trim the side faces) from a cliff (roll
/// over, possibly at a corner). `io` holds the reference arguments: upstream writes
/// only some of them on each path, the rest keep the caller's values. `pseudo` is the
/// pseudo B-rep holding the rail (its original face) and its fillet vertices (their
/// status); `b` is the B-rep being filleted (the side edges, their edge uses and
/// faces; the tangency test may build UV trim curves on it); `edge_of` maps a
/// classification object to its edge (`(SmEdge*)GetObject()`). `pOrigRailCurve` is
/// unused upstream.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` (`NER`) without original face; `SM_ERR` for an end class that
/// is not an edge before the last interval, or a start class that is not an edge on
/// it; those of the evaluations, the angle and the tangency and convexity tests;
/// [`SolidError::NotFound`] for a rail or vertex that is not a fillet edge or vertex of
/// `pseudo`; [`SolidError::InvalidInput`] where upstream dereferences `NULL` or indexes
/// past the classification.
///
/// Not upstream (tangency-labs/solidcraft#30375): a first interval off the face at a start
/// vertex no corner has processed is skipped, left to the corner there to cut, as a last
/// interval off the face at such an end vertex is. Where that leaves only the last interval
/// and the rail lies on its face there, the edge at its start is where the rail comes back
/// onto its face, not one it rolls over: no side edge is found, as for the rail run the other
/// way (upstream reports that edge as a rollover, so the same round builds or fails by the
/// direction of its edge).
pub fn find_rollover_side_edge<O: ClassObject + 'static>(
    k: &Kernel,
    pseudo: &FilletBrep,
    b: &mut Brep,
    cc: &CurveClassification<O>,
    rail: EdgeId,
    orig_rail_uv_curve: &Curve,
    orig_fillet: &Surface,
    convex_fillet: bool,
    tangency_tol_rad: f64,
    edge_of: &dyn Fn(O) -> Option<EdgeId>,
    io: &mut RolloverSideEdge,
) -> Result<()> {
    const OP_R: &str = "blend::fillet_solver::p2::find_rollover_side_edge";
    let total_intervals = cc.intervals().len();
    let start_v = edge::vertex(pseudo.brep(), rail)?;
    let end_v = edge::other_vertex(pseudo.brep(), rail, start_v)?;
    let orig_face = pseudo.fillet_edge(rail)?.original_face().ok_or_else(|| {
        SolidError::blend_null_defect(
            OP_R,
            "the rail's fillet edge has no original face, though each rail is created on \
                 its face",
        )
    })?;
    // pStartV->IsProcessed(), pEndV->IsProcessed() (a NULL vertex is dereferenced)
    let is_processed = |v: Option<VertexId>| -> Result<bool> {
        let v = v.ok_or_else(|| invalid("rail without vertex"))?;
        Ok(pseudo.fillet_vertex(v)?.is_processed())
    };

    io.trim_side_faces = false;
    // whether this pass skipped the first interval, off the face at an unprocessed start
    let mut skipped_start = false;
    // Every pass that does not return advances `curr_index`, so the walk ends within
    // the classification's length (module notes).
    loop {
        let ivl = interval_at(cc, io.curr_index)?;

        if io.curr_index == 0
            && !is_processed(start_v)?
            && ivl.start.point_class() == PointClassType::Unknown
        {
            io.curr_index += 1; // Skip this interval, move on to next.
            skipped_start = true;
            continue;
        }

        let start_pc = &ivl.start;
        let end_pc = &ivl.end;
        if io.curr_index + 1 < total_intervals {
            if ivl.end.point_class() != PointClassType::Edge {
                // Unknown case
                return Err(SolidError::blend_solver(
                    OP_R,
                    SolverFailure::RolloverIntervalNotAtEdge {
                        index: io.curr_index,
                    },
                ));
            }
            let side_edge = edge_object(&ivl.end, edge_of)?;

            // Check whether the side edge we hit is a tangent edge, and whether it's
            // convex.
            let (tangent, opposite) = super::p1::test_manifold_tangent_rollover_at(
                k,
                b,
                side_edge,
                end_pc.t_param(),
                tangency_tol_rad,
            )?;
            io.is_tangential_side_edge = tangent;
            io.opposite_normals = opposite;
            let convex_side_edge =
                test_side_edge_convexity(k, b, side_edge, io.is_tangential_side_edge)?;

            // Same convexity: the fillet crashes into the adjoining face (trim it);
            // otherwise it hangs over a cliff.
            if convex_fillet == convex_side_edge && !rolls_over_tangent_edge(io) {
                // Trimming process
                io.trim_side_faces = true;
                io.curr_index += 1;
                continue;
            }

            if start_pc.point_class() == PointClassType::Edge
                && end_pc.point_class() == PointClassType::Edge
                && ivl.mid.point_class() == PointClassType::Unknown
            {
                let e1 = edge_object(start_pc, edge_of)?;
                let e2 = edge_object(end_pc, edge_of)?;
                let mut eu_on_orig_face =
                    eu::primary_edgeuse(b, e1)?.ok_or_else(|| invalid("edge without edge use"))?;
                if eu::face(b, eu_on_orig_face)? != Some(orig_face) {
                    eu_on_orig_face = eu::radial(b, eu_on_orig_face)?
                        .ok_or_else(|| invalid("edge use without radial"))?;
                }

                let start_param = start_pc.t_param();
                let end_param = end_pc.t_param();
                let e1_curve = edge::curve(b, e1)?.ok_or_else(|| invalid("edge without curve"))?;
                let (_, tangent_vec) = curve_pv(k, e1_curve, start_param)?;
                // Compute 'binormal' of rail curve
                let rail_param = ivl.interval.min();
                let pnt = orig_rail_uv_curve.evaluate_point(k, rail_param)?;
                let uv = Point2::new(pnt.x, pnt.y);
                let flags = crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags {
                    only_upper_half: true,
                    ..Default::default()
                };
                let pvv = orig_fillet.evaluate(k, uv, 1, 1, flags)?;
                let mut bin_vec = pvv
                    .first()
                    .and_then(|row| row.get(1))
                    .copied()
                    .ok_or_else(|| invalid("short surface evaluation"))?;
                let center_uv = orig_fillet
                    .natural_uv_domain_with_nurb(k)?
                    .evaluate(0.5, 0.5);
                if uv.y > center_uv.y {
                    bin_vec = -bin_vec;
                }

                let angle = bin_vec.angle_between(tangent_vec)?;
                let eu_orient = if angle < PI / 2.0 {
                    OrientType::Same
                } else {
                    OrientType::Opposite
                };

                if let Some(corner_eu) = io.rollover_corner_eu {
                    let radial_eu = eu::radial(b, corner_eu)?
                        .ok_or_else(|| invalid("edge use without radial"))?;
                    let cw = eu::cw_edgeuse(b, radial_eu)?
                        .ok_or_else(|| invalid("edge use without CW edge use"))?;
                    let cw_edge = eu::edge(b, cw)?;
                    if io.is_tangential_side_edge {
                        let cw_edge = cw_edge.ok_or_else(|| invalid("edge use without edge"))?;
                        // rbOppositeNormals only; the tangency result is dropped
                        let (_, opposite) =
                            test_manifold_tangent_rollover(k, b, cw_edge, tangency_tol_rad)?;
                        io.opposite_normals = opposite;
                    }
                    if cw_edge != Some(e2) {
                        io.rollover_corner_v = eu_vertex(b, cw)?;
                        io.rollover_corner_eu = eu::cw_edgeuse(b, cw)?;
                        io.side_edge = cw_edge;
                        return Ok(());
                    }
                    io.rollover_corner_eu = None;
                    io.rollover_corner_v = None;
                } else {
                    if eu::orientation(b, eu_on_orig_face)? != eu_orient {
                        eu_on_orig_face = eu::mate(b, eu_on_orig_face)?
                            .ok_or_else(|| invalid("edge use without mate"))?;
                    }
                    let eu_r = eu::radial(b, eu_on_orig_face)?
                        .ok_or_else(|| invalid("edge use without radial"))?;
                    let mut rollover_corner = e1 != e2;
                    if e1 == e2
                        && edge::is_closed(b, e1)?
                        && ((start_param < end_param && eu_orient == OrientType::Opposite)
                            || (start_param > end_param && eu_orient == OrientType::Same))
                    {
                        rollover_corner = true;
                    }
                    if rollover_corner {
                        let eu_r_edge =
                            eu::edge(b, eu_r)?.ok_or_else(|| invalid("edge use without edge"))?;
                        let (tangent, opposite) =
                            test_manifold_tangent_rollover(k, b, eu_r_edge, tangency_tol_rad)?;
                        io.is_tangential_side_edge = tangent;
                        io.opposite_normals = opposite;
                        io.rollover_corner_v = eu_vertex(b, eu_r)?;
                        io.rollover_corner_eu = eu::cw_edgeuse(b, eu_r)?;
                        io.side_edge = if io.is_tangential_side_edge {
                            let corner_eu = io
                                .rollover_corner_eu
                                .ok_or_else(|| invalid("edge use without CW edge use"))?;
                            eu::edge(b, corner_eu)?
                        } else {
                            Some(eu_r_edge)
                        };
                        return Ok(());
                    }
                }
            }

            // If this is the one before the very last segment, do the following check
            if io.curr_index + 2 == total_intervals {
                let next_ivl = interval_at(cc, io.curr_index + 1)?;
                if next_ivl.end.point_class() == PointClassType::Unknown && !is_processed(end_v)? {
                    io.curr_index += 1;
                    return Ok(());
                }
            }
            io.rollover_corner_eu = None;
            io.side_edge = Some(side_edge);
            return Ok(());
        }

        // Process the very last segment
        if ivl.start.point_class() != PointClassType::Edge {
            // Unknown case
            return Err(SolidError::blend_solver(
                OP_R,
                SolverFailure::RolloverIntervalNotAtEdge {
                    index: io.curr_index,
                },
            ));
        }
        if ivl.end.point_class() == PointClassType::Unknown && !is_processed(end_v)? {
            return Ok(());
        }
        // not upstream (#30375): the rail comes back onto its face here from the skipped
        // first interval, which the corner at the start cuts off (see above)
        if skipped_start && ivl.mid.point_class() != PointClassType::Unknown {
            return Ok(());
        }
        let side_edge = edge_object(&ivl.start, edge_of)?;

        // Check whether the side edge we hit is tangent, or concave/convex.
        let (tangent, opposite) = super::p1::test_manifold_tangent_rollover_at(
            k,
            b,
            side_edge,
            start_pc.t_param(),
            tangency_tol_rad,
        )?;
        io.is_tangential_side_edge = tangent;
        io.opposite_normals = opposite;
        let convex_side_edge =
            test_side_edge_convexity(k, b, side_edge, io.is_tangential_side_edge)?;

        // Cliff or crash (comment above).
        if convex_fillet == convex_side_edge && !rolls_over_tangent_edge(io) {
            // Trimming process
            io.trim_side_faces = true;
            return Ok(());
        }
        io.side_edge = Some(side_edge);
        return Ok(());
    }
}
