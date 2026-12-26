// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p5::recovery` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend2::blend::fillet_solver::p5::recovery::*;
pub use ::solidcore_blend4::blend::fillet_solver::p5::recovery::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

pub(super) use super::super::p1::rails::SupportIntersection;
use super::{
    edge, eu, ignored, p2, Brep, CurveClassification, EdgeId, EdgeuseId, EntityRef, FilletBrep,
    FilletCornerId, FilletCornerType, FilletGeomId, FilletGeomType, Kernel, PointClassType, Result,
    RolloverOwnership, SolidError, SurfOfRevolution, OP,
};
use crate::blend::fillet_classification::FilletClassObject;
use crate::blend::fillet_custom_solver::{OffsetSurface, SurfaceId};
use crate::blend::fillet_geom::p1::{
    CliffHandle, FilStatus, FilletEdgeType, FilletVertex, FilletVertexType,
};
use crate::blend::fillet_geom::p1::{CornerLookup, FilletSolverId};
use crate::blend::fillet_geom::p3::SplitCorners;
use crate::blend::fillet_geom::p5::FilletEdgeContext;
use crate::blend::fillet_solver::p1::{FilletSolverOffsetsData, OffsetSurfaceSlot};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CrossingInput, FilletSetUp, SolverFailure as Solver};
use crate::error::{Failure, SM_ERR_NULL_POINTER};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::math::{Point3, Vec3, EFF_ZERO_SQRT};
use crate::surface::surface::Surface;
use crate::topology::{FaceId, Vertex, VertexId};

#[cfg(test)]
#[path = "tests.rs"]
pub mod tests;
