// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::topology::brep::p2::*;
pub(crate) use ::solidcore_brep2::topology::brep::p2::*;

use std::collections::BTreeMap;

use crate::curve::curve::p2::is_curve_class;
use crate::curve::curve::{p8::CurveIntersectOptions, Curve, CurveKind};
use crate::error::query::QueryFailure;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, native_failure, EntityRef, Failure, Result, SolidError, SM_ERR,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::{self, BREP_TYPE};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::{MarkLock, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::Solution;
use crate::geom::tol::{zone_tol3d, ZONE_TOL_3D};
use crate::geom::tree::NodeGeomType;
use crate::heal::gap::{EdgeEdgeGap, VertexEdgeGap};
use crate::intersect::curve_class::p1::{CurveClassification, IntervalPosition};
use crate::intersect::curve_class::p7::CoincidentMaybe;
use crate::intersect::curve_class::ClassificationInit;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::query::edge as qedge;
use crate::query::face::p1 as qface1;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::brep::p1;
use crate::topology::brep_cache::{self, BrepCache, CacheObject, CacheSource};
use crate::topology::edge::{
    self, AttributeFilter, NotificationStores, NotifyEnv, NotifyState, SetCurveOptions,
};
use crate::topology::edgeuse::p1::{self as eu1, UvTrimCurveArg};
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::face::p3 as face3;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::Marks;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    vertex, Brep, BrepEdit, BrepId, Edge, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, FaceId,
    ObjectHandle, RegionId, Shell, ShellId, Vertex, VertexId, Vertexuse, VertexuseId,
    VertexuseOwner,
};

/// `SwapUV`: claims an unlocked mark and swaps the UV parameterisation of every face
/// (`sm_SwapFaceUV`, which skips faces already marked). Each face's and surface's
/// edit notifications go through `env` ([`p1::swap_face_uv`]).
///
/// # Errors
///
/// [`SolidError::Unported`] from `sm_SwapFaceUV` (`SmFace::SwapUV`,
/// `topology.face_p1`).
pub fn swap_uv(
    k: &mut Kernel,
    b: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyEnv<'_>,
) -> Result<()> {
    let faces = brep_faces(b)?;

    // increment and lock an unlocked mark
    let mut lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
    let mark = lock.mark_type();

    // for every face
    let mut res = Ok(());
    for f in faces {
        // swap the face's orientation - watch for composites (sm_SwapFaceUV is void:
        // only an unported callee stops the loop)
        if let Err(e) = p1::swap_face_uv(k, b, marks, f, mark, env) {
            if e.is_unported_or_cancelled() {
                res = Err(e);
                break;
            }
        }
    }
    lock.release(std::slice::from_mut(&mut k.context))?;
    res
}
