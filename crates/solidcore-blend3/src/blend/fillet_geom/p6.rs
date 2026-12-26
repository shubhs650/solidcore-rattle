// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_geom::p6::*;
use crate::methods::*;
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

/// The corner `id` of the caller's table.
pub(crate) fn corner_of<'c>(
    corners: &'c [FilletCorner],
    id: FilletCornerId,
    op: &'static str,
) -> Result<&'c FilletCorner> {
    usize::try_from(id.0)
        .ok()
        .and_then(|i| corners.get(i))
        .ok_or_else(|| invalid(op, "fillet corner id not in the corner table"))
}

#[allow(clippy::too_many_arguments)]
pub fn join_two_fillet_verts_by_curves_resolved<'s>(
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
    resolve: &impl Fn(FilletSolverId, &'static str) -> Result<&'s FilletSolver>,
) -> Result<bool> {
    // locals
    let geom = fb.geom(g)?;
    let fillet_surface = geom.fillet_surface(None)?;
    let solver_id = geom
        .fillet_solver()
        .ok_or_else(|| invalid(OP_JOIN, "fillet geometry without solver"))?;
    let d3d_tolerance = resolve(solver_id, OP_JOIN)?.approx_tol_3d;

    // when all UVTrimCurves are present - do 2D testing else do more expensive 3D testing
    let do_2d_test = uv_curves.iter().all(Option::is_some);

    // Find the 3d or UV point at the end of the input OrderedEdge List
    let last_curve_orient = *curve_orients
        .last()
        .ok_or_else(|| invalid(OP_JOIN, "empty orientation list"))?;
    let last_curve = if do_2d_test {
        uv_curves.last()
    } else {
        curves_3d.last()
    }
    .ok_or_else(|| invalid(OP_JOIN, "empty curve list"))?
    .as_ref()
    .ok_or_else(|| broken_link(OP_JOIN, LAST_CURVE_NONE))?;
    let ivl = last_curve.natural_interval();
    let param = if last_curve_orient == OrientType::Same {
        ivl.max()
    } else {
        ivl.min()
    };
    let mut end_pnt = last_curve.evaluate_point(k, param)?;

    // Make a copy of side-EUs array
    let mut copy_side_eus = side_eus.to_vec();

    // until we connect to target EndFilletVertex
    let mut curr_fv = start_fv;
    let mut made_connection = true;
    while curr_fv != end_fv && made_connection {
        made_connection = false;

        // for every SideEdgeuse: try direct UV-tolerance matches first; only fall back to a
        // same-degenerate-pole match (e.g. a collapsed ball-patch pole) if no direct match exists.
        for allow_pole_jump in [false, true] {
            let mut ii = 0;
            while ii < copy_side_eus.len() {
                let side_eu = *copy_side_eus
                    .get(ii)
                    .ok_or_else(|| broken_link(OP_JOIN, SIDE_EU_PAST_LIST))?;
                let curr_edge = eu1::edge(fb.brep(), side_eu)?
                    .ok_or_else(|| broken_link(OP_JOIN, EU_NO_EDGE))?;
                let curve = fb.brep().edge(curr_edge)?.curve.as_ref();
                let edge_start = edge::vertex(fb.brep(), curr_edge)?;
                let edge_end = edge::other_vertex(fb.brep(), curr_edge, edge_start)?;
                let side_uv_curve = eu1::uv_trim_curve(fb.brep(), side_eu)?.0;

                // skip edges not connected to the current FilletVertex
                if edge_start != curr_fv && edge_end != curr_fv {
                    ii += 1;
                    continue;
                }

                // Found 'NEXT' curve
                let side_ivl = side_uv_curve.map(Curve::natural_interval);
                let (orient, next_fv) = if edge_start == curr_fv {
                    (OrientType::Same, edge_end)
                } else {
                    (OrientType::Opposite, edge_start)
                };

                // when testing in 2D with UVTrimCurves - skip Curves with bad gaps - no
                // skips in 3D
                if let (true, Some(side_uv), Some(side_ivl)) = (do_2d_test, side_uv_curve, side_ivl)
                {
                    // get ordered endParameters
                    let mut start_param = side_ivl.min();
                    let mut end_param = side_ivl.max();
                    if orient == OrientType::Opposite {
                        core::mem::swap(&mut end_param, &mut start_param);
                    }

                    // when distance between last and current curve endPoints is out of
                    // tolerance
                    let start_pnt = side_uv.evaluate_point(k, start_param)?;
                    let uv_dist = start_pnt.distance(end_pnt);

                    if uv_dist > uv_tol {
                        // (not upstream; #18204) `uv_tol` is the tolerance of a gap along
                        // u; the gap is too large by the tolerance in its own direction
                        let gap_tol = match fillet_surface {
                            Some(surface) if uv_dist > 0.0 => {
                                let dir = Vec2::new(
                                    (start_pnt.x - end_pnt.x) / uv_dist,
                                    (start_pnt.y - end_pnt.y) / uv_dist,
                                );
                                let tol_3d = crate::geom::tol::approx_tol3d(k, d3d_tolerance);
                                uv_tol_towards(k, surface, tol_3d, uv_tol, dir)?
                            }
                            _ => uv_tol,
                        };

                        // skip curves with large gaps, unless we are in the fallback pass and
                        // both UVs sit on the same open degenerate boundary side where arbitrary
                        // parameter values along that side name one 3D point.
                        if uv_dist > 20.0 * gap_tol {
                            let on_same_pole = allow_pole_jump
                                && match fillet_surface {
                                    Some(surface) => same_degenerate_boundary(
                                        k,
                                        surface,
                                        Point2::new(start_pnt.x, start_pnt.y),
                                        Point2::new(end_pnt.x, end_pnt.y),
                                    )?,
                                    None => false,
                                };
                            if !on_same_pole {
                                ii += 1;
                                continue; // Too much of a gap
                            }
                        }

                        // for slightly out of tolerance gaps - test 3D distance between
                        // endPoints
                        let surface =
                            fillet_surface.ok_or_else(|| broken_link(OP_JOIN, GEOM_NO_SURFACE))?;
                        let uv_start = Point2::new(start_pnt.x, start_pnt.y);
                        let uv_end = Point2::new(end_pnt.x, end_pnt.y);
                        let s3d_start_pnt = surface.evaluate_point(k, uv_start)?;
                        let s3d_end_pnt = surface.evaluate_point(k, uv_end)?;
                        let gap = s3d_start_pnt.distance(s3d_end_pnt);

                        // reject gaps larger than 10*tolerance
                        if gap > 10.0 * d3d_tolerance {
                            ii += 1;
                            continue;
                        }
                    } // end 2D gap larger than tolerance check

                    // found a keeper edge -increment EndPoint
                    end_pnt = side_uv.evaluate_point(k, end_param)?;
                } // end 2DTest check

                // Add Edge to Arrays - prepare for next iteration
                curves_3d.push(curve.cloned());
                uv_curves.push(side_uv_curve.cloned());
                curve_orients.push(orient);
                copy_side_eus.remove(ii);
                curr_fv = next_fv;
                made_connection = true;
                break;
            } // end iter every sideEdgeuse
            if made_connection || !do_2d_test {
                break;
            }
        }
    } // end while trying to connect to target endFilletVertex

    Ok(curr_fv == end_fv)
}

/// Methods of [`FilletBrep`] that need more than its own crate has.
pub trait FilletBrepInBlend3Part5: Sized {
    #[allow(clippy::too_many_lines)]
    fn calc_fillet_end(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        target: &Brep,
        corner: Option<&FilletCorner>,
        solvers: &[FilletSolver],
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_fillet_end_with_lookup<'solver>(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        target: &Brep,
        corner: Option<&FilletCorner>,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_set_back_rail(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        target: &Brep,
        opt_corner: Option<&FilletCorner>,
        solvers: &[FilletSolver],
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_set_back_rail_with_lookup<'solver>(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        target: &Brep,
        opt_corner: Option<&FilletCorner>,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
    ) -> Result<()>;
    fn should_swap_faces(
        &self,
        k: &Kernel,
        e: EdgeId,
        orig_face: FaceId,
        new_face: FaceId,
        target: &mut Brep,
        corners: &[FilletCorner],
    ) -> Result<bool>;
    fn should_swap_faces_apart_from(
        &self,
        k: &Kernel,
        e: EdgeId,
        orig_face: FaceId,
        new_face: FaceId,
        target: &mut Brep,
        corners: &[FilletCorner],
        split: SplitHints<'_>,
    ) -> Result<bool>;
    fn copy_geom(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        other: FilletGeomId,
        solvers: &[FilletSolver],
    ) -> Result<()>;
    fn copy_geom_with_solver(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        other: FilletGeomId,
        solver: &FilletSolver,
    ) -> Result<()>;
    fn rail_index_of_side_eu(
        &self,
        g: FilletGeomId,
        eu: EdgeuseId,
        target: &Brep,
        solvers: &[FilletSolver],
    ) -> Result<usize>;
    fn rail_index_of_side_eu_resolved<'s>(
        &self,
        g: FilletGeomId,
        eu: EdgeuseId,
        target: &Brep,
        resolve: &impl Fn(FilletSolverId) -> Result<&'s FilletSolver>,
    ) -> Result<usize>;
    #[allow(clippy::too_many_arguments)]
    fn rail_edgeuse_intersect(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &mut FilletSolver,
        target: &mut Brep,
        rail_index: usize,
        edgeuse: EdgeuseId,
        guess_edge_parameter: f64,
        tsect: &mut TsectPnt,
    ) -> Result<Option<f64>>;
    #[allow(clippy::too_many_arguments)]
    fn rail_edgeuse_intersect_with_solver_ops(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &mut dyn FilletSolverOps,
        target: &mut Brep,
        rail_index: usize,
        edgeuse: EdgeuseId,
        guess_edge_parameter: f64,
        tsect: &mut TsectPnt,
    ) -> Result<Option<f64>>;
    #[allow(clippy::too_many_arguments)]
    fn rail_edgeuse_intersect_with_geometry(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &mut dyn FilletSolverOps,
        target: &mut Brep,
        rail_index: usize,
        edgeuse: EdgeuseId,
        guess: f64,
        tsect: &mut TsectPnt,
    ) -> Result<Option<f64>>;
    #[allow(clippy::too_many_arguments)]
    fn trim_original_surfaces_with_solver(
        &self,
        k: &Kernel,
        g: FilletGeomId,
        fillet_brep: &mut Brep,
        target: &mut Brep,
        marks: &mut impl TrimOriginalSurfacesMarks,
        kept: &mut Vec<FaceId>,
        deleted: &mut Vec<FaceId>,
        mark_locks: &[MarkLock],
        env: &TrimOriginalSurfacesEnv<'_>,
        solver_id: FilletSolverId,
        solver: &FilletSolver,
    ) -> Result<bool>;
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn trim_original_surfaces_resolved<'s>(
        &self,
        k: &Kernel,
        g: FilletGeomId,
        fillet_brep: &mut Brep,
        target: &mut Brep,
        marks: &mut impl TrimOriginalSurfacesMarks,
        kept: &mut Vec<FaceId>,
        deleted: &mut Vec<FaceId>,
        mark_locks: &[MarkLock],
        env: &TrimOriginalSurfacesEnv<'_>,
        solver: impl FnOnce(FilletSolverId) -> Result<&'s FilletSolver>,
    ) -> Result<bool>;
    #[allow(clippy::too_many_arguments)]
    fn record_fillet_error(
        &self,
        g: FilletGeomId,
        error_type: FilletErrorType,
        filleted_edge: Option<EdgeId>,
        target_face: Option<FaceId>,
        rail: Option<EdgeId>,
        fillet_surface: Option<&Surface>,
        comment: Option<&str>,
        solvers: &[FilletSolver],
    ) -> Result<()>;
    #[allow(clippy::too_many_arguments)]
    fn record_fillet_error_in(
        &self,
        g: FilletGeomId,
        error_type: FilletErrorType,
        filleted_edge: Option<EdgeId>,
        target_face: Option<FaceId>,
        rail: Option<EdgeId>,
        fillet_surface: Option<GeomErrorObject>,
        comment: Option<&str>,
        solvers: &[FilletSolver],
        error_info: Option<&mut ErrorInfo<GeomErrorObject>>,
    ) -> Result<()>;
}

impl FilletBrepInBlend3Part5 for FilletBrep {
    /// `SmFilletEdge::CalcFilletEnd(crContext, pCorner)`: the edge across the end of a
    /// fillet surface between its two processed end vertices on the corner's side
    /// edges: both end points are dropped onto the fillet surface of the primary edge
    /// use's geometry, the side edges' tangents there (oriented away from the corner's
    /// vertex) are dropped into UV space, the UV curve interpolating ends and tangents
    /// is lifted to 3D with a tenth of the solver's tolerance, and the primary edge
    /// use (the UV curve's owner) becomes a side edge use of the geometry.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without corner, geometry, fillet surface, side edge use
    /// curve or primary edge use / vertices; `SM_ERR` for an unprocessed end vertex,
    /// an end vertex not classified to an edge use, a zero side tangent, or (status
    /// `SM_FE_END_PNT_DROP_FAILURE`) a point that does not drop;
    /// [`SolidError::InvalidInput`] for a classification object that is not an edge
    /// use, an edge use without edge or a solver missing from `solvers`; those of the
    /// solves, evaluations, the interpolation and `LiftCurve`.
    #[allow(clippy::too_many_lines)]
    fn calc_fillet_end(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        target: &Brep,
        corner: Option<&FilletCorner>,
        solvers: &[FilletSolver],
    ) -> Result<()> {
        self.calc_fillet_end_with_lookup(k, e, target, corner, &|id| solver_of(solvers, id, OP_END))
    }

    /// [`Self::calc_fillet_end`] resolving the geometry's solver through `resolve`
    /// (the live session's solver store) instead of an indexed table.
    ///
    /// # Errors
    ///
    /// As [`Self::calc_fillet_end`]; those of `resolve`.
    #[allow(clippy::too_many_lines)]
    fn calc_fillet_end_with_lookup<'solver>(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        target: &Brep,
        corner: Option<&FilletCorner>,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
    ) -> Result<()> {
        let corner = corner.ok_or_else(|| broken_link(OP_END, END_NO_CORNER))?;

        // Gather info.
        let cp_vertex = corner.vertex;

        let (start_fv, end_fv) = self.edge_end_vertices(e, OP_END)?;
        if !self.fillet_vertex(start_fv)?.is_processed()
            || !self.fillet_vertex(end_fv)?.is_processed()
        {
            return Err(defect(OP_END, END_NOT_PROCESSED));
        }

        let prim_eu = primary_edgeuse(self.brep(), e)?
            .ok_or_else(|| broken_link(OP_END, FE_NO_PRIMARY_EU))?;
        let fillet_geom1 = self
            .fillet_edgeuse(prim_eu)?
            .fillet_geom()
            .ok_or_else(|| broken_link(OP_END, FEU_NO_GEOM))?;
        let solver_id = self.geom(fillet_geom1)?.fillet_solver();

        let fillet_surface = self
            .geom(fillet_geom1)?
            .fillet_surface(None)?
            .ok_or_else(|| broken_link(OP_END, GEOM_NO_SURFACE))?
            .clone();

        // Drop two end points to fillet
        let uv_domain = fillet_surface.natural_uv_domain_with_nurb(k)?;

        let p1 = self.vertex_point(start_fv)?;
        let solutions1 = fillet_surface.global_point_solve::<NoObject>(
            k,
            None,
            &uv_domain,
            SolverOperation::Minimize,
            p1,
            EFF_ZERO,
            None,
            SolutionRequested::All,
        )?;
        if solutions1.is_empty() {
            self.fillet_edge_mut(e)?
                .set_status(FilStatus::EndPntDropFailure);
            return Err(defect(OP_END, END_NO_FOOT_ON_FILLET));
        }
        let start_uv = first_uv(&solutions1, OP_END)?;

        let p2 = self.vertex_point(end_fv)?;
        let solutions2 = fillet_surface.global_point_solve::<NoObject>(
            k,
            None,
            &uv_domain,
            SolverOperation::Minimize,
            p2,
            EFF_ZERO,
            None,
            SolutionRequested::All,
        )?;
        if solutions2.is_empty() {
            self.fillet_edge_mut(e)?
                .set_status(FilStatus::EndPntDropFailure);
            return Err(defect(OP_END, END_NO_FOOT_ON_FILLET));
        }
        let end_uv = first_uv(&solutions2, OP_END)?;

        // Calc tangents along two side edges
        for (fv, at_end) in [(start_fv, false), (end_fv, true)] {
            let record = self.fillet_vertex(fv)?;
            let class = record.point_class();
            if class != PointClassType::Edgeuse {
                let failure = Failure::new(
                    OP_END,
                    BlendFailure::FilletEndVertexOffSideEdge { at_end, class },
                );
                return Err(match record.point_class_object() {
                    Some(object) => failure.at(object),
                    None => failure,
                }
                .into_error());
            }
        }

        // Start:
        let tan1 = self.side_edge_tangent(k, start_fv, target, cp_vertex, true)?;
        // End:
        let tan2 = self.side_edge_tangent(k, end_fv, target, cp_vertex, false)?;

        let uv_tan1 = drop_vector(k, &fillet_surface, start_uv, tan1, OP_END)?;
        let uv_tan2 = drop_vector(k, &fillet_surface, end_uv, tan2, OP_END)?;

        // Create a UV-space curve.
        let start_pnt = Point3::new(start_uv.x, start_uv.y, 0.0);
        let mut start_vec = Vec3::new(uv_tan1.x, uv_tan1.y, 0.0);
        let end_pnt = Point3::new(end_uv.x, end_uv.y, 0.0);
        let mut end_vec = Vec3::new(uv_tan2.x, uv_tan2.y, 0.0);
        let dimension = 2;
        let uv_curve = Curve::from(interpolate_endpts_and_tangents(
            start_pnt,
            end_pnt,
            &mut start_vec,
            &mut end_vec,
            dimension,
        )?);

        let solver_id =
            solver_id.ok_or_else(|| invalid(OP_END, "fillet geometry without solver"))?;
        let approx_tol = resolve(solver_id)?.approx_tol_3d / 10.0;
        let lifted = fillet_surface.lift_curve(
            k,
            &uv_domain,
            &uv_curve,
            &uv_curve.natural_interval(),
            approx_tol,
            false,
        )?;

        // side effect: delete current this->UVTrimCurves
        set_rail_curve(self.brep_mut(), e, lifted.curve)?;
        self.set_edgeuse_uv_curve(prim_eu, Some(uv_curve), false, true)?;
        self.geom_mut(fillet_geom1)?
            .add_side_fillet_edgeuse(prim_eu);
        Ok(())
    }

    /// `SmFilletEdge::CalcSetBackRail(crContext, pOptCorner)`: edge `e` (a set-back rail
    /// or rail extension, without geometry) gets a trimmed copy of its geometry's rail
    /// on the edge's original face: the rail curve between the edge's end points
    /// dropped onto it, with a copy of the rail's primary UV trim curve (or the
    /// fillet surface iso line the rail runs along) for its primary use and of the
    /// rail mate's UV curve for its mate, all reversed when the end points come in
    /// descending order. For an `SM_FCR_N_x_2` corner an edge shorter than the
    /// corner's tolerance is marked to be squeezed (its rail-by-edge-use end vertex to
    /// be deleted); otherwise the primary use becomes a side edge use of the geometry.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without original face, geometry, rail, B-spline rail
    /// curve or copy, fillet surface (when the rail has no UV curve), primary edge use /
    /// mate / vertices; `SM_ERR` when the rail runs along neither iso line, for an
    /// unprocessed end vertex, a squeezed edge whose end is not a rail/edge-use vertex,
    /// or (status `SM_FE_END_PNT_DROP_FAILURE`) when an end point does not drop;
    /// [`SolidError::InvalidInput`] for a solver missing from `solvers`; those of the
    /// evaluations, `Trim`, `ReverseParameterization` and `EditParameterization`.
    #[allow(clippy::too_many_lines)]
    fn calc_set_back_rail(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        target: &Brep,
        opt_corner: Option<&FilletCorner>,
        solvers: &[FilletSolver],
    ) -> Result<()> {
        self.calc_set_back_rail_with_lookup(k, e, target, opt_corner, &|id| {
            solver_of(solvers, id, OP_SETBACK)
        })
    }

    /// [`Self::calc_set_back_rail`] resolving the geometry's solver through `resolve`
    /// (the live session's solver store) instead of an indexed table.
    ///
    /// # Errors
    ///
    /// As [`Self::calc_set_back_rail`]; those of `resolve`.
    #[allow(clippy::too_many_lines)]
    fn calc_set_back_rail_with_lookup<'solver>(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        target: &Brep,
        opt_corner: Option<&FilletCorner>,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
    ) -> Result<()> {
        // locals
        let face = self
            .fillet_edge(e)?
            .original_face()
            .ok_or_else(|| broken_link(OP_SETBACK, FE_NO_ORIGINAL_FACE))?;
        let prim_eu = primary_edgeuse(self.brep(), e)?
            .ok_or_else(|| broken_link(OP_SETBACK, FE_NO_PRIMARY_EU))?;
        let mate_eu =
            eu1::mate(self.brep(), prim_eu)?.ok_or_else(|| broken_link(OP_SETBACK, EU_NO_MATE))?;
        let fillet_geom = self
            .fillet_edgeuse(prim_eu)?
            .fillet_geom()
            .ok_or_else(|| broken_link(OP_SETBACK, FEU_NO_GEOM))?;

        let solver_id = self
            .geom(fillet_geom)?
            .fillet_solver()
            .ok_or_else(|| invalid(OP_SETBACK, "fillet geometry without solver"))?;
        let fil_solver1 = resolve(solver_id)?;
        let approx_tol = fil_solver1.approx_tol_3d;
        let rail_index = fil_solver1.find_index_of_rail_on_face(target, Some(face))?;
        let rail = self
            .geom(fillet_geom)?
            .rail(rail_index)
            .ok_or_else(|| invalid(OP_SETBACK, "fillet geometry without rail"))?;

        let rail_curve = self
            .brep()
            .edge(rail)?
            .curve
            .as_ref()
            .filter(|c| c.is_kind_of(BSPLINE_CURVE_TYPE))
            .ok_or_else(|| broken_link(OP_SETBACK, RAIL_NO_B_SPLINE))?;

        let mut trim_ivl = rail_curve.natural_interval();

        let rail_prim_eu = primary_edgeuse(self.brep(), rail)?
            .ok_or_else(|| broken_link(OP_SETBACK, FE_NO_PRIMARY_EU))?;
        let rail_mate_eu = eu1::mate(self.brep(), rail_prim_eu)?
            .ok_or_else(|| broken_link(OP_SETBACK, EU_NO_MATE))?;
        let rail_uv_curve = eu1::uv_trim_curve_pointer(self.brep(), rail_prim_eu)?;
        let orig_uv_curve = eu1::uv_trim_curve_pointer(self.brep(), rail_mate_eu)?;

        // Copy original curves
        // GWC: Stop Fillets from switching SmCurve objects to SmBSplineCurve objs
        let mut new_rail_curve = copy_as_b_spline(k, rail_curve)?
            .ok_or_else(|| broken_link(OP_SETBACK, COPY_NOT_A_B_SPLINE))?;

        let mut new_orig_uv_curve = orig_uv_curve.cloned();
        let mut new_rail_uv_curve = if let Some(c) = rail_uv_curve {
            c.clone()
        } else {
            // RailUVCurve as the appropriate FilletSurface IsoParameterCurve
            let surface = self
                .geom(fillet_geom)?
                .fillet_surface(None)?
                .ok_or_else(|| broken_link(OP_SETBACK, GEOM_NO_SURFACE))?;
            let uv_domain = surface.natural_uv_domain_with_nurb(k)?;

            // compare RailPoint to a FilletSurface Point to see if rail runs along
            // sUVDomain.MinY IsoParamCurve
            let param = trim_ivl.evaluate(0.34567);
            let iso_v = uv_domain.min().y;
            let mut test_uv = Point2::new(param, iso_v);

            // evaluate a RailCurve point and a FilletSurface MinY point
            let curve_pnt = new_rail_curve.evaluate_point(k, param)?;
            let surf_pnt = surface.evaluate_point(k, test_uv)?;

            // Compare RailCurve point to FilletSurface MinY point
            if curve_pnt.distance(surf_pnt) > approx_tol {
                // evaluate FilletSurface MaxY point
                let iso_v = uv_domain.max().y;
                test_uv.y = iso_v;
                let surf_pnt = surface.evaluate_point(k, test_uv)?;

                // Compare RailCurve point to FilletSurface MaxY point
                if curve_pnt.distance(surf_pnt) > approx_tol {
                    // Rail is not syncronizing with the parametrization of the fillet
                    // surface
                    return Err(defect(OP_SETBACK, RAIL_NOT_ISO));
                }
            }

            // FilletSurface IsoParamCurve end points
            let start_uv = Point2::new(trim_ivl.min(), test_uv.y);
            let end_uv = Point2::new(trim_ivl.max(), test_uv.y);

            // Create UV-curve on fillet for this rail
            let mut c = Curve::from(BSplineCurve::create_line_segment(
                2,
                Point3::new(start_uv.x, start_uv.y, 0.0),
                Point3::new(end_uv.x, end_uv.y, 0.0),
            )?);
            c.edit_parameterization(k, &trim_ivl)?;
            c
        };

        // End FilletVertices for the FilletEdge
        let (v0, v1) = self.edge_end_vertices(e, OP_SETBACK)?;

        // check state - FilletVertices should be processed so that their Vertex->Points
        // are set
        if !self.fillet_vertex(v0)?.is_processed() {
            return Err(defect(OP_SETBACK, END_NOT_PROCESSED));
        }
        if !self.fillet_vertex(v1)?.is_processed() {
            return Err(defect(OP_SETBACK, END_NOT_PROCESSED));
        }

        // End FilletVertex Points
        let pnt0 = self.vertex_point(v0)?;
        let pnt1 = self.vertex_point(v1)?;

        // Drop Vertex0 Point to RailCurve
        let param1 = match drop_param(k, &new_rail_curve, &trim_ivl, pnt0, approx_tol * 10.0) {
            Ok(Some(t)) => t,
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            failed => {
                self.fillet_edge_mut(e)?
                    .set_status(FilStatus::EndPntDropFailure);
                return Err(defect_after(OP_SETBACK, SET_BACK_END_NO_DROP, failed.err()));
            }
        };

        // Drop Vertex1 Point to RailCurve
        let param2 = match drop_param(k, &new_rail_curve, &trim_ivl, pnt1, approx_tol * 10.0) {
            Ok(Some(t)) => t,
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            failed => {
                self.fillet_edge_mut(e)?
                    .set_status(FilStatus::EndPntDropFailure);
                return Err(defect_after(OP_SETBACK, SET_BACK_END_NO_DROP, failed.err()));
            }
        };

        // set Rail NewCurve and UVTrimCurve and NewOrigUVCurve TrimIvls to found
        // DropParam values
        let reverse_curves = param1 > param2;
        if reverse_curves {
            let _ = trim_ivl.set_min_max(param2, param1);
        } else {
            let _ = trim_ivl.set_min_max(param1, param2);
        }
        new_rail_curve.trim(k, &mut trim_ivl, TrimMode::Notify)?;
        new_rail_uv_curve.trim(k, &mut trim_ivl, TrimMode::Notify)?;
        if let Some(c) = new_orig_uv_curve.as_mut() {
            c.trim(k, &mut trim_ivl, TrimMode::Notify)?;
        }

        // when needed - reverse curve parameterizations
        if reverse_curves {
            let ivl = new_rail_curve.natural_interval();
            new_rail_curve.reverse_parameterization(k, &ivl)?;
            new_rail_uv_curve.reverse_parameterization(k, &ivl)?;
            if let Some(c) = new_orig_uv_curve.as_mut() {
                c.reverse_parameterization(k, &ivl)?;
            }
        }

        // Set this FilletEdge->Curve and UVCurve values (side effect: delete current
        // this->UVTrimCurves)
        set_rail_curve(self.brep_mut(), e, new_rail_curve)?;
        self.set_edgeuse_uv_curve(prim_eu, Some(new_rail_uv_curve), false, true)?;
        self.set_edgeuse_uv_curve(mate_eu, new_orig_uv_curve, false, true)?;

        // for Corner of type = SM_FCR_N_x_2,
        if let Some(corner) = opt_corner.filter(|c| c.corner_type() == FilletCornerType::NByTwo) {
            let len = self
                .brep()
                .edge(e)?
                .curve
                .as_ref()
                .ok_or_else(|| broken_link(OP_SETBACK, SET_CURVE_GONE))?
                .approximate_length(k, &trim_ivl, 5, false)?
                .0;
            if len < corner.approx_tol_3d {
                // The edge is too small, try to squeeze it (later)
                let mut delete_fv = v0;
                if self.fillet_vertex(delete_fv)?.fillet_vertex_type()
                    == FilletVertexType::FilletXFillet
                {
                    delete_fv = v1;
                }
                let vertex_type = self.fillet_vertex(delete_fv)?.fillet_vertex_type();
                if vertex_type != FilletVertexType::RailXEdgeuse {
                    return Err(SolidError::blend(
                        OP_SETBACK,
                        BlendFailure::SqueezeEndNotRailEdgeuse { vertex_type },
                    ));
                }
                self.fillet_vertex_mut(delete_fv)?
                    .set_status(FilStatus::ToBeDeleted);
                self.fillet_edge_mut(e)?.set_status(FilStatus::ToBeSqueezed);

                // all done
                return Ok(());
            }
        }

        // add the PrimEU to the m_vSideEUs array
        self.geom_mut(fillet_geom)?.add_side_fillet_edgeuse(prim_eu);
        Ok(())
    }

    /// `SmFilletEdge::ShouldSwapFaces(pOrigFace, pNewFace)`: whether fillet edge `e`
    /// lies on `new_face` and not `orig_face` (both of `target`), by classifying a
    /// point of it (`sm_ClassifyFacePoint`): its curve at the middle of its interval
    /// (or of its curve classification), then at the start and end while the point is
    /// on neither face; without either, the vertex of its fillet corner (resolved in
    /// `corners`). `false` when the point is on the original face, on both, or
    /// unclassified, and for an edge with neither interval, classification nor corner.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without a curve to evaluate or a corner vertex;
    /// [`SolidError::InvalidInput`] for a corner missing from `corners`; those of
    /// `sm_ClassifyFacePoint` ([`SolidError::Unported`] propagates; the curve
    /// evaluation's status is ignored as upstream).
    fn should_swap_faces(
        &self,
        k: &Kernel,
        e: EdgeId,
        orig_face: FaceId,
        new_face: FaceId,
        target: &mut Brep,
        corners: &[FilletCorner],
    ) -> Result<bool> {
        self.should_swap_faces_apart_from(
            k,
            e,
            orig_face,
            new_face,
            target,
            corners,
            SplitHints::default(),
        )
    }

    /// [`Self::should_swap_faces`] with a proved box holding `new_face` (grown by its
    /// tolerances): a rail whose curve lies farther than the classification's zone
    /// tolerance from it cannot be on `new_face`, so it stays on `orig_face` without
    /// classifying a point. A saving only; not upstream (#2811).
    fn should_swap_faces_apart_from(
        &self,
        k: &Kernel,
        e: EdgeId,
        orig_face: FaceId,
        new_face: FaceId,
        target: &mut Brep,
        corners: &[FilletCorner],
        split: SplitHints<'_>,
    ) -> Result<bool> {
        if let Some(new_box) = split.new_face_box {
            if self.rail_is_apart_from(k, e, target, orig_face, new_box)? {
                return Ok(false);
            }
        }
        let fe = self.fillet_edge(e)?;
        let interval = self.brep().edge(e)?.interval;

        // Find a point to drop (SmPoint3d(): SM_UNDEF_DOUBLE coordinates).
        let mut test_pt = Point3::UNDEF;
        let mut which_try = 1;
        loop {
            let pick = |ivl: &Extent1d, which: i32| match which {
                1 => ivl.mid(),
                2 => ivl.min(),
                _ => ivl.max(),
            };
            if !(interval.is_init() || interval.has_negative_length()) {
                let param = pick(&interval, which_try);
                let curve = self
                    .brep()
                    .edge(e)?
                    .curve
                    .as_ref()
                    .ok_or_else(|| broken_link(OP_SWAP, FE_NO_CURVE))?;
                if let Some(p) = ignored(curve.evaluate_point(k, param))? {
                    test_pt = p;
                }
            } else if let Some(cc) = fe.curve_class() {
                let edge_domain = cc.interval();
                let param = pick(&edge_domain, which_try);
                let curve = self
                    .brep()
                    .edge(e)?
                    .curve
                    .as_ref()
                    .ok_or_else(|| broken_link(OP_SWAP, FE_NO_CURVE))?;
                if let Some(p) = ignored(curve.evaluate_point(k, param))? {
                    test_pt = p;
                }
            } else if let Some(corner) = fe.fillet_corner() {
                let base_vtx = corner_of(corners, corner, OP_SWAP)?
                    .vertex
                    .ok_or_else(|| broken_link(OP_SWAP, CORNER_NO_VERTEX))?;
                test_pt = target.vertex(base_vtx)?.point;

                // We have no curve, only one point, so only one try:
                which_try = 3;
            } else {
                // Shouldn't happen
                return Ok(false);
            }

            let which_face =
                classify_face_point_in(k, target, test_pt, orig_face, new_face, split.domains)?;

            if which_face == 1 {
                return Ok(false);
            }
            if which_face == 2 {
                return Ok(true);
            }
            if which_face == 3 {
                return Ok(false); // If in both, we don't have to switch m_pOrigFace.
            }

            // the point does not classify to its own Face: try different points on the
            // curve.
            if which_face == 0 {
                which_try += 1;
                if which_try <= 3 {
                    continue;
                }
            }
            return Ok(false);
        }
    }

    /// `SmFilletGeom::Copy(pFilletGeomToCopy)`: geometry `g` takes copies of `other`'s
    /// fillet surface and centre line, offset surfaces (`GetOffsetSurface`, falling
    /// back to the solver's) and deviations; each of its rails takes the type,
    /// original face and edge of `other`'s rail, a copy of its B-spline curve (with
    /// that interval) and copies of the UV trim curves of its primary edge use and of
    /// that use's mate (`GetUVTrimCurve`: each use's or its mate's). `solvers`
    /// resolves the geometries' (common) solver.
    ///
    /// # Errors
    ///
    /// [`FilletSetUp::CopySourceSolver`] (`SM_ERR`) when the geometries have different
    /// solvers; [`FilletSetUp::CopySourceSurface`] or [`FilletSetUp::CopySourceCentreLine`]
    /// (`SM_ERR_NULL_POINTER`, leaving the copies made so far) when `other` has no B-spline
    /// fillet surface or centre line; a defect (`SM_ERR_NULL_POINTER`) when a rail curve
    /// copy is not a B-spline;
    /// [`SolidError::InvalidInput`] without solver, rails or a solver missing from
    /// `solvers` (upstream dereferences `NULL`); those of the rail edits.
    fn copy_geom(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        other: FilletGeomId,
        solvers: &[FilletSolver],
    ) -> Result<()> {
        // check state
        if self.geom(g)?.fillet_solver() != self.geom(other)?.fillet_solver() {
            return Err(copy_other_solver());
        }
        let solver_id = self
            .geom(g)?
            .fillet_solver()
            .ok_or_else(|| invalid(OP_COPY, "fillet geometry without solver"))?;
        let solver = solver_of(solvers, solver_id, OP_COPY)?;
        self.copy_geom_with_solver(k, g, other, solver)
    }

    /// [`FilletBrep::copy_geom`] with the geometries' (common) solver `solver`.
    ///
    /// # Errors
    /// As [`FilletBrep::copy_geom`].
    fn copy_geom_with_solver(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        other: FilletGeomId,
        solver: &FilletSolver,
    ) -> Result<()> {
        // check state
        if self.geom(g)?.fillet_solver() != self.geom(other)?.fillet_solver() {
            return Err(copy_other_solver());
        }
        // locals: m_pFilletSolver->m_crContext
        if self.geom(g)?.fillet_solver().is_none() {
            return Err(invalid(OP_COPY, "fillet geometry without solver"));
        }

        // copy FilletSurface and CenterLineCurve
        let to_copy = self.geom(other)?;
        let copy_surface = match to_copy.fillet_surface(None)? {
            Some(s) => copy_as_b_spline_surface(k, s)?,
            None => None,
        };
        let copy_curve = match to_copy.center_line_geometry() {
            Some(curve) => copy_as_b_spline(k, curve)?,
            None => None,
        };
        let has_surface = copy_surface.is_some();
        self.geom_mut(g)?.set_fillet_surface(copy_surface);
        if !has_surface {
            return Err(copy_source_lacks(FilletSetUp::CopySourceSurface));
        }
        let has_curve = copy_curve.is_some();
        self.geom_mut(g)?.center_line_curve = copy_curve;
        if !has_curve {
            return Err(copy_source_lacks(FilletSetUp::CopySourceCentreLine));
        }

        // for both offset surfaces
        for i in 0..2usize {
            // Offset surfaces.  Base surfaces are not owned.
            let to_copy = self.geom(other)?;
            let other_off_surf = match to_copy.off_surfs.get(i).and_then(Option::as_ref) {
                Some(s) => Some(s),
                None => solver.surface(i)?.map(|slot| &slot.surface),
            };

            // when given an OffsetSurface to copy - copy it
            if let Some(off) = other_off_surf {
                // SmOffsetSurface::Copy(); upstream ignores a failed copy (the slot is
                // left unchanged); fork 9b7cd48 passes it on (SER), as does this
                let new_off = OffsetSurface {
                    surface: off.surface.copy(k)?,
                    base_id: off.base_id,
                };
                if let Some(slot) = self.geom_mut(g)?.off_surfs.get_mut(i) {
                    *slot = Some(new_off);
                }
            }

            let deviation = self
                .geom(other)?
                .deviations
                .get(i)
                .copied()
                .ok_or_else(|| invalid(OP_COPY, "rail index past 1"))?;
            if let Some(d) = self.geom_mut(g)?.deviations.get_mut(i) {
                *d = deviation;
            }

            // rails
            let rail_to_copy = self
                .geom(other)?
                .rail(i)
                .ok_or_else(|| invalid(OP_COPY, "fillet geometry without rail"))?;
            let rail = self
                .geom(g)?
                .rail(i)
                .ok_or_else(|| invalid(OP_COPY, "fillet geometry without rail"))?;

            // Copy Rail parameters
            let src = self.fillet_edge(rail_to_copy)?;
            let (edge_type, orig_face, orig_edge) = (
                src.fillet_edge_type(),
                src.original_face(),
                src.original_edge(),
            );
            let dst = self.fillet_edge_mut(rail)?;
            dst.set_fillet_edge_type(edge_type);
            dst.set_original_face(orig_face);
            dst.set_original_edge(orig_edge);

            // Copy 3D curve for new rail
            let orig_3d_curve = self
                .brep()
                .edge(rail_to_copy)?
                .curve
                .as_ref()
                .filter(|c| c.is_kind_of(BSPLINE_CURVE_TYPE));
            if let Some(orig) = orig_3d_curve {
                let curve_3d = copy_as_b_spline(k, orig)?
                    .ok_or_else(|| broken_link(OP_COPY, COPY_NOT_A_B_SPLINE))?;
                let crv_ivl = curve_3d.natural_interval();
                // side effect: delete current pEdge->UVTrimCurves
                set_rail_curve(self.brep_mut(), rail, curve_3d)?;
                edge::set_interval(self.brep_mut(), rail, &crv_ivl)?;
            }

            // Copy UV curves for new rail
            let eu_orig = primary_edgeuse(self.brep(), rail_to_copy)?
                .ok_or_else(|| invalid(OP_COPY, "rail without primary edge use"))?;
            let orig_uv_curve = eu1::uv_trim_curve(self.brep(), eu_orig)?.0.cloned();
            if let Some(uv) = orig_uv_curve {
                if let Some(eu) = primary_edgeuse(self.brep(), rail)? {
                    self.set_edgeuse_uv_curve(eu, Some(uv), true, true)?;
                }
            }

            let eu_orig_mate = eu1::mate(self.brep(), eu_orig)?
                .ok_or_else(|| invalid(OP_COPY, "rail edge use without mate"))?;
            let orig_uv_curve = eu1::uv_trim_curve(self.brep(), eu_orig_mate)?.0.cloned();
            if let Some(uv) = orig_uv_curve {
                let prim = primary_edgeuse(self.brep(), rail)?
                    .ok_or_else(|| invalid(OP_COPY, "rail without primary edge use"))?;
                if let Some(eu) = eu1::mate(self.brep(), prim)? {
                    self.set_edgeuse_uv_curve(eu, Some(uv), true, true)?;
                }
            }
        }
        Ok(())
    }

    /// `SmFilletGeom::GetRailIndexOfSideEU(pEU)`: the rail of geometry `g` on the face
    /// of target edge use `eu` (or of its radial use); without both rails, the
    /// solver's `FindIndexOfRailXSideEdgeuse`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` (upstream: `lIdx = 0`) when neither face is a rail's original face;
    /// `SM_ERR_NULL_POINTER` without radial use; [`SolidError::InvalidInput`] without
    /// a solver (upstream dereferences `NULL`) or one missing from `solvers`; those of
    /// `FindIndexOfRailXSideEdgeuse`.
    fn rail_index_of_side_eu(
        &self,
        g: FilletGeomId,
        eu: EdgeuseId,
        target: &Brep,
        solvers: &[FilletSolver],
    ) -> Result<usize> {
        self.rail_index_of_side_eu_resolved(g, eu, target, &|id| solver_of(solvers, id, OP_SIDE_EU))
    }

    /// Shared indexed-table and live-solver implementation; resolution stays at
    /// the upstream lookup, after the complete-rail shortcut.
    fn rail_index_of_side_eu_resolved<'s>(
        &self,
        g: FilletGeomId,
        eu: EdgeuseId,
        target: &Brep,
        resolve: &impl Fn(FilletSolverId) -> Result<&'s FilletSolver>,
    ) -> Result<usize> {
        let geom = self.geom(g)?;
        let (Some(rail0), Some(rail1)) = (geom.rail(0), geom.rail(1)) else {
            let solver_id = geom
                .fillet_solver()
                .ok_or_else(|| invalid(OP_SIDE_EU, "fillet geometry without solver"))?;
            return resolve(solver_id)?.find_index_of_rail_x_side_edgeuse(target, eu);
        };

        let face0 = self.fillet_edge(rail0)?.original_face();
        let face1 = self.fillet_edge(rail1)?.original_face();

        let mut idx = 2; // error condition, locally

        let side_face = eu1::face(target, eu)?;
        if face0 == side_face {
            idx = 0;
        } else if face1 == side_face {
            idx = 1;
        }

        if idx < 2 {
            return Ok(idx);
        }

        // Be nice: allow the other side of the given edgeuse
        let radial_eu =
            eu1::radial(target, eu)?.ok_or_else(|| broken_link(OP_SIDE_EU, EU_NO_RADIAL))?;

        let side_face = eu1::face(target, radial_eu)?;
        if face0 == side_face {
            idx = 0;
        } else if face1 == side_face {
            idx = 1;
        }

        if idx > 1 {
            // Not upstream (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): a rail rolled over a smooth far
            // edge of its solver's face, the whole length, lies on the face beyond; the side
            // edge use of the face it rolled off is still its side
            if let Some(solver_id) = geom.fillet_solver() {
                let solver = resolve(solver_id)?;
                for (rail, rolled) in solver.rolled_faces.iter().enumerate() {
                    let Some(rolled) = rolled else {
                        continue;
                    };
                    let Some(own) = solver.edgeuse(rail)? else {
                        continue;
                    };
                    let rail_face = if rail == 0 { face0 } else { face1 };
                    let own_face = eu1::face(target, own)?;
                    if rail_face == Some(*rolled)
                        && (own_face == eu1::face(target, eu)?
                            || own_face == eu1::face(target, radial_eu)?)
                    {
                        return Ok(rail);
                    }
                }
            }
            return Err(defect(OP_SIDE_EU, SIDE_EU_OFF_RAILS));
        }
        Ok(idx)
    }

    /// `SmFilletGeom::RailEdgeuseIntersect(lRailIndex, pEdgeuse, dGuessEdgeParameter,
    /// ...)`: the solver's rail/edge-use intersection evaluated on this geometry's
    /// surfaces: the solver's geometry for surfaces is `g` during the call and restored
    /// after it (also on a failure). `tsect` is `rTsectPnt` (written in place, as
    /// upstream, also on a failure); returns `rdEdgeuseParameter` when an intersection
    /// was found (`rbFoundIntersection`), else `None`. `target` is mutable because the
    /// solver may build the edge use's UV trim curve.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for a geometry without solver (upstream's `NER(pFS)`);
    /// those of the solver's call ([`FilletSolver::rail_edgeuse_intersect`]).
    #[allow(clippy::too_many_arguments)]
    fn rail_edgeuse_intersect(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &mut FilletSolver,
        target: &mut Brep,
        rail_index: usize,
        edgeuse: EdgeuseId,
        guess_edge_parameter: f64,
        tsect: &mut TsectPnt,
    ) -> Result<Option<f64>> {
        self.rail_edgeuse_intersect_with_solver_ops(
            k,
            g,
            solver,
            target,
            rail_index,
            edgeuse,
            guess_edge_parameter,
            tsect,
        )
    }

    /// Intersect using the actual derived solver, restoring its surface geometry
    /// after either success or failure.
    ///
    /// # Errors
    /// As [`Self::rail_edgeuse_intersect`].
    #[allow(clippy::too_many_arguments)]
    fn rail_edgeuse_intersect_with_solver_ops(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &mut dyn FilletSolverOps,
        target: &mut Brep,
        rail_index: usize,
        edgeuse: EdgeuseId,
        guess_edge_parameter: f64,
        tsect: &mut TsectPnt,
    ) -> Result<Option<f64>> {
        let rollover = self.rollover_guesses(g)?;
        let geometry = self.geom_mut(g)?;
        // NER( pFS )
        if geometry.fillet_solver().is_none() {
            return Err(broken_link(OP_RAIL_EU, GEOM_NO_SOLVER));
        }

        // Tell our FilletSolver to use our surfaces.
        // If there's anything there already, restore it when we're done.
        let saved_fg =
            solver
                .solver_mut()
                .lend_geometry_surfaces(g, rollover, &mut geometry.off_surfs);

        let stat = FilletSolver::rail_edgeuse_intersect(
            solver,
            k,
            target,
            rail_index,
            edgeuse,
            guess_edge_parameter,
            tsect,
        );

        solver
            .solver_mut()
            .return_geometry_surfaces(saved_fg, &mut geometry.off_surfs);

        stat
    }

    /// Intersect with access to the actual geometry's mutable offset objects.
    ///
    /// # Errors
    /// As [`Self::rail_edgeuse_intersect_with_solver_ops`].
    #[allow(clippy::too_many_arguments)]
    fn rail_edgeuse_intersect_with_geometry(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &mut dyn FilletSolverOps,
        target: &mut Brep,
        rail_index: usize,
        edgeuse: EdgeuseId,
        guess: f64,
        tsect: &mut TsectPnt,
    ) -> Result<Option<f64>> {
        let rollover = self.rollover_guesses(g)?;
        let geometry = self.geom_mut(g)?;
        if geometry.fillet_solver().is_none() {
            return Err(broken_link(OP_RAIL_EU, GEOM_NO_SOLVER));
        }
        // pFS->SetFilletGeomForSurfaces(this), its surfaces lent to the solver
        let saved =
            solver
                .solver_mut()
                .lend_geometry_surfaces(g, rollover, &mut geometry.off_surfs);
        let result = solver.rail_edgeuse_intersect_on_geometry(
            k, geometry, target, rail_index, edgeuse, guess, tsect,
        );
        solver
            .solver_mut()
            .return_geometry_surfaces(saved, &mut geometry.off_surfs);
        result
    }

    /// `SmFilletGeom::TrimOriginalSurfaces(rFilletBrepFacesKept, rOriginalFacesDelete,
    /// rMarkLocks)`: for each rail (and other rail) of geometry `g` of type
    /// `SM_FE_RAIL` whose fillet B-rep edge is mated to a target edge with two faces:
    /// collects the fillet B-rep faces connected to that edge's face (marked with the
    /// first lock's mark) into `kept`; then of the edge uses of the target edge on the
    /// rail's original face (or one split from it), every second one, takes the one whose
    /// binormal (reversed for a reverse-trim solver) points most the way of the fillet's
    /// side at the rail ([`fillet_side_at_rail`], [`inside_piece`]) and collects the
    /// target faces reachable from its face without crossing marked edges (marked
    /// with the target context's mark). Unless one of those faces is the use's
    /// radial face (the trim leaked), they are added to `deleted`. Faces are added
    /// once each. The geometry's solver is the retained `solver`, whose id is
    /// `solver_id`; the marks are body-qualified (`marks`).
    /// Returns whether the trim leaked (`bBadTrim`: a collected face is the rail's
    /// face on its other side; nothing was accumulated into `deleted` then), which
    /// the fork (smlib d657afa) makes an error the caller notes.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the fillet edge's midpoint does not drop onto the target edge;
    /// `SM_ERR_NULL_POINTER` without the target edge's curve;
    /// [`SolidError::InvalidInput`] without solver, rails, mark locks, the target
    /// context's mark lock, or a fillet edge without primary edge use or curve
    /// (upstream dereferences `NULL`), or when the geometry's solver id is not
    /// `solver_id`; those of the traversals, binormal evaluations and `DropPoint`.
    #[allow(clippy::too_many_arguments)]
    fn trim_original_surfaces_with_solver(
        &self,
        k: &Kernel,
        g: FilletGeomId,
        fillet_brep: &mut Brep,
        target: &mut Brep,
        marks: &mut impl TrimOriginalSurfacesMarks,
        kept: &mut Vec<FaceId>,
        deleted: &mut Vec<FaceId>,
        mark_locks: &[MarkLock],
        env: &TrimOriginalSurfacesEnv<'_>,
        solver_id: FilletSolverId,
        solver: &FilletSolver,
    ) -> Result<bool> {
        self.trim_original_surfaces_resolved(
            k,
            g,
            fillet_brep,
            target,
            marks,
            kept,
            deleted,
            mark_locks,
            env,
            |id| {
                if id == solver_id {
                    Ok(solver)
                } else {
                    Err(invalid(
                        OP_TRIM,
                        "fillet geometry solver does not match retained solver",
                    ))
                }
            },
        )
    }

    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn trim_original_surfaces_resolved<'s>(
        &self,
        k: &Kernel,
        g: FilletGeomId,
        fillet_brep: &mut Brep,
        target: &mut Brep,
        marks: &mut impl TrimOriginalSurfacesMarks,
        kept: &mut Vec<FaceId>,
        deleted: &mut Vec<FaceId>,
        mark_locks: &[MarkLock],
        env: &TrimOriginalSurfacesEnv<'_>,
        solver: impl FnOnce(FilletSolverId) -> Result<&'s FilletSolver>,
    ) -> Result<bool> {
        // locals
        let geom = self.geom(g)?;
        let solver_id = geom
            .fillet_solver()
            .ok_or_else(|| invalid(OP_TRIM, "fillet geometry without solver"))?;
        let fs = solver(solver_id)?;
        let fillet_mark_type = mark_locks
            .first()
            .ok_or_else(|| invalid(OP_TRIM, "no mark locks"))?
            .mark_type();
        let mut bad_trim = false;

        let mut del_faces: Vec<FaceId> = Vec::new();
        let mut collected_faces: Vec<FaceId> = Vec::new();

        // For both Fillet sides (both rails):
        for ii in 0..2usize {
            // get sAllRails on this side. Usually just m_vRails[ii], but also
            // m_vOtherRails if original rail was split into multiple segments by
            // rollover
            let main_rail = geom
                .rail(ii)
                .ok_or_else(|| invalid(OP_TRIM, "fillet geometry without rail"))?;
            let mut all_rails = vec![main_rail];
            all_rails.extend_from_slice(if ii == 0 {
                &geom.other_rails1
            } else {
                &geom.other_rails2
            });

            // Get the surface which the rail curve is on.
            let orig_face = self.fillet_edge(main_rail)?.original_face();
            let splt_faces = self.fillet_edge(main_rail)?.split_faces().to_vec();

            // for every rail on this fillet side - usually 1 sometimes more
            for rail in all_rails {
                let rail_rec = self.fillet_edge(rail)?;

                // skip rails not attached to OrigBrep faces
                if rail_rec.fillet_edge_type() != FilletEdgeType::Rail {
                    continue;
                }

                // get the m_pFilletBrep->Edge mapped to this m_pPseudoBrep->pRail
                let Some(fb_edge) = rail_rec.fillet_brep_edge1 else {
                    continue;
                };

                // Get mated m_pTargetBrep->Edge for this m_pFilletBrep->Edge
                let mut brep_edge = (env.brep_mate)(fb_edge);

                // when FilletBrep->Edge is not mated to an OrigBrep->Edge
                if brep_edge.is_none() {
                    let brep_edge_curve = fillet_brep
                        .edge(fb_edge)?
                        .curve
                        .as_ref()
                        .ok_or_else(|| invalid(OP_TRIM, "fillet B-rep edge without curve"))?;

                    // skip FilletBrep->Edge->Curves owned by the FilletBrepEdge
                    if brep_edge_curve.owner() == Some((env.fillet_edge_key)(fb_edge)) {
                        continue;
                    }
                    // (composite edges were removed upstream)
                    brep_edge = None;
                }

                // skip m_pFilletBrep->Edges not mated to an Orig m_pTargetBrep->Edge
                let Some(brep_edge) = brep_edge else {
                    continue;
                };

                let mut prim_eu = primary_edgeuse(fillet_brep, fb_edge)?
                    .ok_or_else(|| invalid(OP_TRIM, "fillet B-rep edge without edge use"))?;
                // The fork's (WR-697, 794946e): the edge use on this fillet's own face
                // (its surface). Where two blends' contact lines meet, their rails are
                // one edge of the fillet B-rep between both fillets' faces, and its primary
                // edge use can be the other's: this fillet's face was then never collected
                // to be kept. A rail edge on one face only has the one.
                let prim_face = eu1::face(fillet_brep, prim_eu)?;
                let own = own_fillet_face(geom, fillet_brep);
                let mut own_eu = None;
                let mut two_faces = false;
                for eu in edge::edgeuses(fillet_brep, fb_edge, None, None)? {
                    let face = eu1::face(fillet_brep, eu)?;
                    if face != prim_face {
                        two_faces = true;
                    }
                    if own_eu.is_none() && same_surface(fillet_brep, face, own)? {
                        own_eu = Some(eu);
                    }
                }
                if let Some(eu) = own_eu {
                    prim_eu = eu;
                } else if two_faces {
                    // SER_MSG: a rail's edge lies between two faces, neither the
                    // fillet's own
                    return Err(defect(OP_TRIM, RAIL_EDGE_NOT_OWN));
                }
                let fb_face = eu1::face(fillet_brep, prim_eu)?;

                // Collect all faces reachable from pFBFace in m_pFilletBrep -- all new
                // Fillet faces.
                collect_faces(
                    k,
                    fillet_brep,
                    &mut TrimTraversalMarks {
                        marks,
                        body: TrimOriginalBody::Fillet,
                    },
                    fb_face,
                    fillet_mark_type,
                    &mut collected_faces,
                    None,
                    None,
                )?;

                // accumulate output rFilletBrepFacesKept array += unique
                // m_pFilletBrep->sCollectedFaces
                for &f in &collected_faces {
                    if !kept.contains(&f) {
                        kept.push(f);
                    }
                }

                // get Orig m_pTargetBrep->Faces connected to the mated Orig
                // m_pTargetBrep->Edge
                let faces1 = edge::faces(target, brep_edge, None)?;

                // skip nonManifold orig m_pTargetBrep >Edges
                if faces1.len() != 2 {
                    continue;
                }

                // Get the m_pFilletBrep->Edge binormal pointing into the fillet
                let ivl = edge::interval(fillet_brep, fb_edge)?;
                let fillet_eval = evaluate_binormal(
                    k,
                    fillet_brep,
                    prim_eu,
                    ivl.evaluate(0.5),
                    false,
                    &BinormalOptions::default(),
                )?;
                let mid_pnt = fillet_eval.point;

                // Drop the m_pFilletBrep->Edge->MidPoint onto the Orig
                // m_pTargetBrep->Edge->Curve
                let ivl2 = edge::interval(target, brep_edge)?;
                let dist_tol =
                    edge::tolerance(fillet_brep, fb_edge)? + edge::tolerance(target, brep_edge)?;
                let brep_edge_curve = target
                    .edge(brep_edge)?
                    .curve
                    .as_ref()
                    .ok_or_else(|| broken_link(OP_TRIM, MATED_EDGE_NO_CURVE))?;
                let dropped = brep_edge_curve.drop_point(
                    k,
                    &ivl2,
                    mid_pnt,
                    None,
                    dist_tol,
                    None,
                    SolverOperation::Minimize,
                )?;
                if !dropped.success {
                    return Err(defect(OP_TRIM, MID_POINT_NO_DROP));
                }
                let dropped_parameter = dropped.parameter;

                // for every Orig m_pTargetBrep->pBrepEdge->Edgeuse - find the Face
                // connected to the edgeuse no longer needed
                let edgeuses = edge::edgeuses(target, brep_edge, None, None)?;
                // Not upstream (WR-611, the fork's de4dae6; #15129): of the original face's
                // pieces along the rail (the edge uses on the original face or its split
                // faces), the one 'inside' the closed loop of common edges is the one whose
                // binormal points most the way of the fillet's side, above
                // `SM_EFF_ZERO_SQRT` ([`inside_piece`]). Upstream took any piece whose dot
                // with the fillet face's binormal passed a fixed 0.2, which refused every
                // fillet meeting its face at more than 78 degrees.
                let mut pieces = Vec::new();
                for (index, &eu) in edgeuses.iter().enumerate().step_by(2) {
                    let eu_face = eu1::face(target, eu)?;
                    if !(eu_face == orig_face || eu_face.is_some_and(|f| splt_faces.contains(&f))) {
                        continue;
                    }
                    // Get OrigBrep->Edge->Binormal evaluation
                    let mut bin2 = evaluate_binormal(
                        k,
                        target,
                        eu,
                        dropped_parameter,
                        false,
                        &BinormalOptions::default(),
                    )?
                    .binormal;
                    // when asked - reverse the binormal direction
                    if fs.reverse_trim {
                        bin2 = -bin2;
                    }
                    pieces.push((index, bin2));
                }
                // The fillet's side at the rail is the chord to the other rail, square to
                // this one ([`fillet_side_at_rail`]); where the chord has no side, the
                // fillet face's binormal as before ([`chosen_piece`]).
                let inside = chosen_piece(&pieces, fillet_eval.binormal, || {
                    // On an acute edge the chord may point into the retained face. Its
                    // projection towards the piece to remove has the sign of the opposite
                    // offset (see fillet_side_at_rail). The selected edge bounds that piece.
                    if let Some(chamfer) = fs.chamfer {
                        let [r0, r1] = chamfer.offsets()?;
                        let opposite = if ii == 0 { r1 } else { r0 };
                        if opposite <= 0.0 {
                            let seed_use = fs.edgeuse(ii)?.ok_or_else(|| {
                                invalid(OP_TRIM, "a chamfer rail has no selected edge use")
                            })?;
                            let seed = eu1::edge(target, seed_use)?.ok_or_else(|| {
                                invalid(OP_TRIM, "the chamfer's selected edge use has no edge")
                            })?;
                            let nearest = crate::query::api_queries::edge_closest_point(
                                k, target, seed, mid_pnt,
                            )?;
                            return Ok(fillet_side_at_rail(
                                mid_pnt,
                                fillet_eval.tangent,
                                nearest.closest.point,
                            ));
                        }
                    }
                    let other = if let Some(p) = self.same_station_other_rail_point(
                        k,
                        fillet_brep,
                        fb_face,
                        geom,
                        ii,
                        mid_pnt,
                        fillet_eval.uv,
                        fillet_eval.tangent,
                    )? {
                        Some(p)
                    } else {
                        self.other_rail_point(k, geom, ii, mid_pnt)?
                    };
                    Ok(other.and_then(|o| fillet_side_at_rail(mid_pnt, fillet_eval.tangent, o)))
                })?;
                // (a loop, not a lookup, so the marking below keeps upstream's shape)
                for (index, &eu) in edgeuses.iter().enumerate().step_by(2) {
                    // The inside piece (and all Faces connected to it) get marked for
                    // deletion.
                    if inside == Some(index) {
                        let matched_orig_face = eu1::face(target, eu)?;
                        let radial = eu1::radial(target, eu)?
                            .ok_or_else(|| invalid(OP_TRIM, "edge use without radial"))?;
                        let adj_orig_face = eu1::face(target, radial)?;

                        let faces2 = edge::faces(target, brep_edge, None)?;
                        if faces2.len() == 1 {
                            continue;
                        }

                        // get MarkType for MatchedOrigFace->Context
                        let lock = mark_locks
                            .iter()
                            .find(|l| l.context() == env.target_context)
                            .ok_or_else(|| invalid(OP_TRIM, "no mark lock for the context"))?;
                        let orig_mark_type = lock.mark_type();

                        // collect all faces connected to pMatchedOrigFace without stepping
                        // over marked vertices and edges
                        collect_faces(
                            k,
                            target,
                            &mut TrimTraversalMarks {
                                marks,
                                body: TrimOriginalBody::Target,
                            },
                            matched_orig_face,
                            orig_mark_type,
                            &mut collected_faces,
                            None,
                            None,
                        )?;

                        // for every sCollectedFaces, mark and add unique faces to
                        // sDelFaces list
                        for &f in &collected_faces {
                            // check for faces that 'leaked out' of the closed loop
                            if Some(f) == adj_orig_face {
                                bad_trim = true;
                            }

                            if !del_faces.contains(&f) {
                                del_faces.push(f);
                            }
                            marks.mark(
                                k,
                                TrimOriginalBody::Target,
                                Entity::Face(f),
                                orig_mark_type,
                            );
                        }
                    }
                } // end iter kk, every RailEdge->Edgeuse
            } // end iter jj, every RailEdge on this fillet side
        } // end iter ii, both fillet sides (both rails)

        // when no connected OrigFaces 'leaked' outside the fillet boundaries
        if !bad_trim {
            // accumulate output, rOriginalFacesDelete += unique sDelFaces
            for f in del_faces {
                if !deleted.contains(&f) {
                    deleted.push(f);
                }
            }
        }
        // The fork's (smlib d657afa) leaking trim is
        // an error noted by the caller, which holds the executive's error info; the
        // faces are not accumulated then either (the fork returns before).
        Ok(bad_trim)
    }

    /// `SmFilletGeom::RecordFilletError(eType, pFilletedEdge, pTargetFace, pRail,
    /// pFilletSurface, cComment)`: passes the error, with geometry `g`'s status, to its
    /// solver's fillet executive (`NoteFilletError`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without solver or executive (upstream dereferences
    /// `NULL`) or a solver missing from `solvers`.
    #[allow(clippy::too_many_arguments)]
    fn record_fillet_error(
        &self,
        g: FilletGeomId,
        error_type: FilletErrorType,
        filleted_edge: Option<EdgeId>,
        target_face: Option<FaceId>,
        rail: Option<EdgeId>,
        fillet_surface: Option<&Surface>,
        comment: Option<&str>,
        solvers: &[FilletSolver],
    ) -> Result<()> {
        self.record_fillet_error_in(
            g,
            error_type,
            filleted_edge,
            target_face,
            rail,
            fillet_surface.map(|_| GeomErrorObject::FilletSurface(g)),
            comment,
            solvers,
            None,
        )
    }

    /// [`Self::record_fillet_error`] writing into the executive's [`ErrorInfo`]
    /// (`SmFilletExecutive::NoteFilletError` -> `SmFilletErrorInfo::NoteError`).
    ///
    /// # Errors
    ///
    /// As [`Self::record_fillet_error`].
    #[allow(clippy::too_many_arguments)]
    fn record_fillet_error_in(
        &self,
        g: FilletGeomId,
        error_type: FilletErrorType,
        filleted_edge: Option<EdgeId>,
        target_face: Option<FaceId>,
        rail: Option<EdgeId>,
        fillet_surface: Option<GeomErrorObject>,
        comment: Option<&str>,
        solvers: &[FilletSolver],
        error_info: Option<&mut ErrorInfo<GeomErrorObject>>,
    ) -> Result<()> {
        let geom = self.geom(g)?;
        let solver_id = geom
            .fillet_solver()
            .ok_or_else(|| invalid(OP_ERROR, "fillet geometry without solver"))?;
        let _executive = solver_of(solvers, solver_id, OP_ERROR)?
            .executive
            .ok_or_else(|| invalid(OP_ERROR, "solver without fillet executive"))?;

        // pass the call along to the FilletExecutive
        if let Some(info) = error_info {
            info.note_merge_error(
                error_type,
                geom.status(),
                filleted_edge.map(GeomErrorObject::FilletedEdge),
                target_face.map(GeomErrorObject::SideFace),
                rail.map(GeomErrorObject::FilletEdge),
                fillet_surface,
                comment,
            );
        }
        Ok(())
    }
}
