// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::nx1_end` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::nx1_end::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
pub mod reach;

use std::collections::BTreeMap;

use super::shape_not_built;
use crate::blend::fillet_cliff_overflow::continued_surface;
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_executive::session::{FilletBody, FilletObject, SolverObject};
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletGeomId, FilletVertex,
    FilletVertexType,
};
use crate::blend::fillet_solver::edge_section::edge_section;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverOps};
use crate::blend::fillet_standard_solver::p1::VariableRadiusFs;
use crate::blend::fillet_tangent_rollover::planar_section;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, CornerInput, CornerShape, CornerStep};
use crate::error::{EntityRef, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{BrepFaceServices, FaceCaches};
use crate::surface::implicit::{lies_on, Implicit};
use crate::surface::procedural_blend::exact::revolved_circle_torus;
use crate::surface::side::BoxSide;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge;
use crate::topology::edgeuse::{p1 as eu1, p3 as eu3};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, Vertex, VertexId};

impl FilletCorner {
    /// Places this corner's [`RunsIntoEndFace`], if it has one, once the rails' ends are:
    /// its corner on E's edge on W and its two straight edges.
    ///
    /// # Errors
    /// [`SolidError::InvalidInput`] where E is not a plane, the run never meets it ahead, or
    /// meets it off E's edge on W; those of the topology and curve operations.
    pub fn place_run_into_end_face(
        &self,
        target: &Brep,
        pseudo: &mut FilletBrep,
    ) -> Result<()> {
        let Some(run) = self.runs_into_end_face else {
            return Ok(());
        };
        let from = pseudo.vertex_point(run.wall_end)?;
        let surface = target.face(run.end_face)?.surface.as_ref().ok_or_else(|| {
            SolidError::blend(OP, BlendFailure::FaceWithoutSurface { face: run.end_face })
        })?;
        let SurfaceKind::Plane(plane) = surface.kind() else {
            return Err(run_into(CornerStep::EndFaceRunIntoNotPlane));
        };
        let origin = plane.evaluate_point(crate::math::Point2::new(0.0, 0.0));
        let normal = plane.evaluate_normal();
        let along = normal.dot(run.outward);
        if along.abs() <= EFF_ZERO {
            return Err(run_into(CornerStep::EndFaceRunIntoParallel));
        }
        let reach = normal.dot(origin - from) / along;
        if reach.is_nan() || reach <= EFF_ZERO {
            return Err(run_into(CornerStep::EndFaceRunIntoNeverMeets));
        }
        let corner_point = from + run.outward * reach;
        // on E's edge on W, between its ends
        let (Some(a), Some(b)) = (
            edge::start_vertex(target, run.middle)?,
            edge::end_vertex(target, run.middle)?,
        ) else {
            return Err(without_vertex(run.middle));
        };
        let (a, b) = (target.vertex(a)?.point, target.vertex(b)?.point);
        let span = b - a;
        let t = (corner_point - a).dot(span) / span.dot(span);
        let off = (a + span * t).distance(corner_point);
        // within the body's tolerance of the edge, plus the rounding of the projection: the
        // corner, the quotient and the foot each carry a few units in the last place of the
        // largest coordinate involved
        let size = [a, b, corner_point]
            .iter()
            .flat_map(|p| [p.x.abs(), p.y.abs(), p.z.abs()])
            .fold(0.0_f64, f64::max);
        let reach = target.tolerance() + crate::nurbs::math::gamma(16) * size;
        if t.is_nan() || !(0.0..=1.0).contains(&t) || off > reach {
            return Err(run_into(CornerStep::EndFaceRunIntoMeetsOffEdge));
        }
        pseudo.set_vertex_point(run.on_edge, corner_point)?;
        pseudo
            .fillet_vertex_mut(run.on_edge)?
            .set_status(FilStatus::Processed);
        for e in [run.on_wall, run.on_end_face] {
            let (Some(s), Some(t)) = (
                edge::start_vertex(pseudo.brep(), e)?,
                edge::end_vertex(pseudo.brep(), e)?,
            ) else {
                return Err(without_vertex(e));
            };
            let line = crate::curve::line::Line::create_line_segment(
                3,
                pseudo.vertex_point(s)?,
                pseudo.vertex_point(t)?,
                None,
            )?;
            let curve = Curve::from(line);
            let ivl = curve.natural_interval();
            crate::blend::fillet_geom::p4::set_edge_curve(pseudo.brep_mut(), e, Some(curve))?;
            edge::set_interval(pseudo.brep_mut(), e, &ivl)?;
            pseudo.fillet_edge_mut(e)?.set_status(FilStatus::Processed);
        }
        Ok(())
    }
}
