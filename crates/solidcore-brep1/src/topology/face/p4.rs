// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::face::p4::*;
pub(crate) use ::solidcore_geometry6::topology::face::p4::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{self, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::heal::face_props::LoopObject;
use crate::intersect::curve_class::p1::{CrvDirOnFaceType, CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::profile::profile_scope;
use crate::query::face::p2::face_cache_tree;
use crate::query::face::p2::face_surface_cache;
use crate::query::face::p2::point_classify;
use crate::query::face::p2::BrepCacheFace;
use crate::query::face::p2::FaceSurfaceCache;
use crate::query::face::p2::PointClassifyOptions;
use crate::surface::surface::p5::{within_a_pole, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::surface::surface::p8::{FaceSolveCache, HeldSolveCache};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::SurfaceCache;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::loopuse::{self, AttributeFilter};
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseId, VertexId, VertexuseId};

/// `GetUpwardVertexuses`: the vertex uses of each selected loop use
/// ([`loopuse::vertexuses`]) appended loop by loop; none without face use.
///
/// # Errors
///
/// Those of [`eu1::faceuse_loopuses`] and [`loopuse::vertexuses`];
/// [`SolidError::InvalidInput`] for an edge use without vertex use.
pub fn upward_vertexuses(
    b: &Brep,
    f: FaceId,
    tgt_loops_only: bool,
    tgt_loops: Option<&[LoopId]>,
) -> Result<Vec<VertexuseId>> {
    // init output
    let mut out = Vec::new();

    // for every upwardFaceuse->Loopuse
    for lu in selected_loopuses(b, f, tgt_loops_only, tgt_loops)? {
        // accumulate vertices
        for vu in loopuse::vertexuses(b, lu, None)? {
            out.push(vu.ok_or_else(|| null("GetUpwardVertexuses: edge use without vertex use"))?);
        }
    }
    Ok(out)
}

/// `GetUpwardEdgeuses`: the edge uses of each selected loop use
/// ([`loopuse::edgeuses`], CCW order) appended loop by loop; none without face use.
///
/// # Errors
///
/// Those of [`eu1::faceuse_loopuses`] and [`loopuse::edgeuses`].
pub fn upward_edgeuses(
    b: &Brep,
    f: FaceId,
    tgt_loops_only: bool,
    tgt_loops: Option<&[LoopId]>,
) -> Result<Vec<EdgeuseId>> {
    // init output
    let mut out = Vec::new();

    // for every upwardFaceuse->Loopuse
    for lu in selected_loopuses(b, f, tgt_loops_only, tgt_loops)? {
        // accumulate edgeuses
        out.extend(loopuse::edgeuses(b, lu, None, None)?);
    }
    Ok(out)
}

// ---- vertex sector ---------------------------------------------------------------------

/// `SmClassifyProblem` (`SmCurveClass.h`), co-ported by `query.face_p1`.
pub(crate) use crate::query::face::p1::ClassifyProblem;
