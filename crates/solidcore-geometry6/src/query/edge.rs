// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::edge` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::edge::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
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
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId};

// ---- co-ported from topology.edge -------------------------------------------------------

/// `SmEdge::GetVertices` (array form, CO-PORTED from unit `topology.edge`): the start
/// vertex, then the end vertex when it differs; empty without primary edge use. The
/// start is the primary edge use's vertex when it runs with the curve
/// ([`OrientType::Same`]), else its mate's.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a
/// missing vertex use, mate or vertex (upstream dereferences or returns it).
pub fn edge_vertices(brep: &Brep, edge: EdgeId) -> Result<Vec<VertexId>> {
    let mut out = Vec::new();
    let Some(prim) = eu1::primary_edgeuse(brep, edge)? else {
        return Ok(out);
    };
    let vertex_of = |eu: EdgeuseId| -> Result<Option<VertexId>> {
        let vu = eu1::vertexuse(brep, eu)?
            .ok_or_else(|| null(OP_VERTICES, "edge use without vertex use"))?;
        Ok(brep.vertexuse(vu)?.vertex)
    };
    let mate = eu1::mate(brep, prim)?.ok_or_else(|| null(OP_VERTICES, "edge use without mate"))?;
    let (v1, v2) = if eu1::orientation(brep, prim)? == OrientType::Same {
        (vertex_of(prim)?, vertex_of(mate)?)
    } else {
        (vertex_of(mate)?, vertex_of(prim)?)
    };
    // upstream adds a NULL start vertex, which every caller dereferences
    let v1 = v1.ok_or_else(|| null(OP_VERTICES, "vertex use without vertex"))?;
    out.push(v1);
    if let Some(v2) = v2 {
        if v2 != v1 {
            out.push(v2);
        }
    }
    Ok(out)
}
