// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::stitch::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::heal::stitch::p1::*;
pub(crate) use ::solidcore_brep3::heal::stitch::p1::*;
pub(crate) use ::solidcore_brep4::heal::stitch::p1::*;
pub(crate) use ::solidcore_brep5::heal::stitch::p1::*;
pub(crate) use ::solidcore_brep6::heal::stitch::p1::*;

use crate::boolean::merge::p1::MergeState;
use crate::boolean::merge::p2::MergeOperand;
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::heal::HealFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::{with_mark_lock, Context, ALL_MARKS};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{self, TopologyToUpdate};
use crate::geom::tree::{NodeGeomType, Tree};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p6::InfiniteHalf;
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as fp1;
use crate::topology::face::p2 as fp2;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{
    edge, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, VertexId,
};
use crate::{Result, SolidError};

use super::p2::{ClosedGap, ClosedGapKind};

/// `SmApiStitch(SmBrep*, SmFace*)`: merges the face into the B-rep
/// (`SmMerge::MergeAddedFace` with the API context), through a merge with a null other
/// B-rep and the default tolerance, which upstream dereferences (UB-167).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a null B-rep or face, and from the merge
/// constructor for the null other B-rep (after the primary's
/// `SmBrep::GetMinEdgeBBoxSize`).
pub fn api_stitch_face(k: &mut Kernel, b: Option<&mut Brep>, face: Option<FaceId>) -> Result<()> {
    let (Some(b), Some(face)) = (b, face) else {
        return Err(SolidError::invalid_input(
            API_OP,
            "no B-rep or face to stitch",
        ));
    };
    // SmMerge sMerge(*pContext, pBrep, NULL): the default tolerance 0 is computed from
    // both B-reps, and upstream dereferences the null other B-rep there (UB-167). The
    // constructor returns that error (after the primary's GetMinEdgeBBoxSize), so the
    // MergeAddedFace that follows upstream is never reached.
    let merge = MergeState::<TopologyIntersector<MergeOperand>>::with_breps(
        k,
        (&*b, MergeOperand::Primary),
        None,
        0.0,
        0.0,
        None,
    )?;
    let _ = (k, merge, face);
    Err(SolidError::invalid_input(
        API_OP,
        "the face stitch has no other B-rep to merge with",
    ))
}
