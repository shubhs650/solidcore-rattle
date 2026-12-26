// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::brep::p1::*;
pub(crate) use ::solidcore_geometry6::topology::brep::p1::*;
pub(crate) use ::solidcore_brep1::topology::brep::p1::*;
pub(crate) use ::solidcore_brep2::topology::brep::p1::*;

use std::collections::BTreeMap;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::{SideOpen, TopologyFailure};
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::sag_is_kind_of;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::{with_mark_lock, MarkType, ALL_MARKS};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::heal::face_props::{HealerOpType, LoopObject};
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::nurbs::knots::Side;
use crate::query::brep::BrepFaceServices;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::p2::{BlendEndType, CurvatureType, DerivSurfDefinition};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, AttributeFilter};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse;
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{
    Brep, BrepEdit, EdgeId, EdgeuseId, FaceId, LoopId, RegionId, ShellId, VertexId, VertexuseId,
};

// `SmBoolean` `TRUE` / `FALSE`.
use crate::error::SM_FALSE as FALSE;
use crate::error::SM_TRUE as TRUE;

// ---- face UV swap (sm_SwapFaceUV) --------------------------------------------------------

/// `sm_SwapFaceUV`: flips the face's normal (`SmFace::SwapUV`) unless its `mark` is
/// set, and sets the mark. `SwapUV`'s failing status is ignored (upstream's release
/// `SE`), so the face is marked whatever the swap did. The face's and its surface's
/// edit notifications go through `env`
/// ([`face1::swap_uv_with_notifications`]).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling face; [`SolidError::Unported`] from
/// `SwapUV`'s unported callees; [`SolidError::InvalidInput`] where `SwapUV`
/// dereferences null upstream (a face without surface or face use).
pub fn swap_face_uv(
    k: &Kernel,
    b: &mut Brep,
    marks: &mut Marks,
    face: FaceId,
    mark: MarkType,
    env: &mut edge::NotifyEnv<'_>,
) -> Result<()> {
    b.face(face)?;
    // skip faces already marked
    if marks.is_marked(k, Entity::Face(face), mark) {
        return Ok(());
    }
    // swap and mark the face (SE: the status is ignored). The port's InvalidInput marks
    // a null pointer upstream's SwapUV dereferences (undefined there, not a status): it
    // propagates, as this unit's own null dereferences.
    match face1::swap_uv_with_notifications(k, b, face, env) {
        // face_p1's own InvalidInput is its null-dereference marker; a callee's
        // InvalidInput is that callee's SM_ERR_INVALID_INPUT status, ignored as SE
        Err(SolidError::InvalidInput {
            operation: "topology::face::p1",
            ..
        }) => {
            return Err(SolidError::invalid_input(
                OP,
                "sm_SwapFaceUV: SmFace::SwapUV dereferences a null pointer",
            ));
        }
        r => ignore_status(r)?,
    }
    marks.mark(k, Entity::Face(face), mark);
    Ok(())
}
