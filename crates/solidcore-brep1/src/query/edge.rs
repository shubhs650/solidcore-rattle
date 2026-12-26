// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::edge` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::edge::*;
pub(crate) use ::solidcore_geometry6::query::edge::*;
pub(crate) use ::solidcore_geometry8::query::edge::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::euclidian_step_off;
use crate::curve::curve::Curve;
use crate::error::query::QueryFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BoundingBoxRequest, BoundingBoxes};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::surface::surface::SurfaceKind;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::{evaluate_binormal_step_off_into, BinormalEval, StepOffOptions};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// The handle naming an edge's curve (`id` 0) or its cache's analytic replacement
/// (`id` 1) in point solutions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle {
    pub id: u8,
    pub ivl: Extent1d,
}

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.ivl)
    }
}

/// `SmEdge::GetFaces` (CO-PORTED from unit `topology.edge`): the distinct faces of the
/// edge's loop edge uses, in edge use list order (a loop edge use without face is
/// skipped).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`eu1::face`].
pub fn edge_faces(brep: &Brep, edge: EdgeId) -> Result<Vec<FaceId>> {
    let mut faces: Vec<FaceId> = Vec::new();
    for &eu in &brep.edge(edge)?.edgeuses {
        if eu1::is_loop_edgeuse(brep, eu)? {
            let Some(face) = eu1::face(brep, eu)? else {
                continue;
            };
            if !faces.contains(&face) {
                faces.push(face);
            }
        }
    }
    Ok(faces)
}

pub use super::curve::RayClosestPoint;
