// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::point_class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::point_class::*;

use crate::error::intersect::IntersectFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::{FACE_TYPE, SPACE_BEND_TYPE, SPACE_UNBEND_TYPE};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{self, ObjectRef};
use crate::geom::solution_array::{ObjectKind, SolutionEnd, SolutionObject};
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::UNINIT_TOL;
use crate::geom::tol::ZONE_TOL_3D;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::knots::Side;
use crate::topology::edge;
use crate::topology::face;
use crate::topology::vertex;
use crate::topology::BrepId;
use crate::topology::EdgeId;
use crate::topology::FaceId;

/// What a classification object is: the `GetType` / `IsKindOf` families this unit
/// tests.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ClassObjectKind {
    /// An `SmCurve` (any curve type).
    Curve,
    /// An `SmSurface` (any surface type).
    Surface,
    /// An `SmVolume`.
    Volume,
    /// An `SmPoint3d` (stored by `SM_PC_POINT` classifications).
    Point,
    /// An `SmVertex`.
    Vertex,
    /// An `SmEdge`.
    Edge,
    /// An `SmFace`.
    Face,
    /// An `SmLoop`.
    Loop,
    /// An `SmRegion`.
    Region,
    /// An `SmVertexuse`.
    Vertexuse,
    /// An `SmEdgeuse`.
    Edgeuse,
    /// An `SmFaceuse`.
    Faceuse,
    /// An `SmLoopuse`.
    Loopuse,
    /// Any other object.
    Other,
}

/// A handle to a classification object (upstream `SmObject*`). Two handles are the
/// same object when they compare equal.
pub trait ClassObject: Copy + PartialEq {
    /// The object's kind.
    fn class_kind(&self) -> ClassObjectKind;

    /// The handle naming the `index`-th temporary object of `kind` (a boundary
    /// curve or plane) that a classification builds and records as an interval end
    /// object (upstream stores the temporary's pointer). Handles for distinct
    /// indices must differ from each other and from the caller's objects. `None`
    /// (the default): the handle type cannot name temporaries, and an insertion
    /// that needs one returns an invalid-input error.
    fn temporary(index: usize, kind: ClassObjectKind) -> Option<Self> {
        let _ = (index, kind);
        None
    }
}
