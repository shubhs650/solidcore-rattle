// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod insertion;

use std::collections::{BTreeMap, BTreeSet};

use super::p1::CornerCreation;
use super::p1::ExecutiveObjects;
use super::p2::FilletParameters;
use super::p2::RunOn;
use super::p2::SolverSpec;
use super::p3::BandFit;
use super::p3::CornerView;
use super::p3::ErrorInfo;
use super::p3::FilletExecutive;
use super::p3::OpenEnd;
use super::p3::StitchAttempt;
use super::p3::VertexEntry;
use crate::blend::fillet_corner::p1::{EndRibDrop, LawIntervalSolvers};
use crate::blend::fillet_corner::p3::{
    CornerFilletBrep, CornerPatchEnv, CornerSolverStore, ExecutiveErrorObject, FilletCorner,
    FilletCornerKind, Nx2AdjustContext, MIXED_CORNER_OF_FOUR_EDGES,
};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletBrep, FilletCornerId, FilletCornerType, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p3::SplitCorners;
use crate::blend::fillet_geom::p4::rail_crossing_nearest;
use crate::blend::fillet_geom::p5::FilletEdgeContext;
use crate::blend::fillet_section::section::OperationScope;
use crate::blend::fillet_solver::curve_blend_sih::MakeCurveBlendSih;
use crate::blend::fillet_solver::p1::{
    FilletSolver, FilletSolverOps, FilletSurfaceGenerator, MakeSurfaceBlendSih,
};
use crate::blend::fillet_solver::p4::FilletGeometryContext;
use crate::blend::fillet_standard_solver::p1::{
    constant_radius_from_edgeuse, ConstantDistanceFs, ConstantRadiusFs, FilletLaw,
    FilletSolverType, FilletSurfaceGeneratorType, SurfaceSurfaceFs, VariableRadiusFs,
};
use crate::curve::curve_cache::CurveCache;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeHandle, AttributeStore, Behavior};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::heal::stitch::p1::{
    select_topology_to_keep, DefaultStitchCallback, KeepChoice, StitchCallback,
};
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::surface::surface::Surface;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub mod ball_regular;
pub(crate) mod classification {
    pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::classification::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::classification::*;
}
pub(crate) mod cliff_overflow {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::cliff_overflow::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::cliff_overflow::*;
}
pub mod support_plan;
pub mod tangent_rollover;
pub mod trace_reach;
pub(crate) use trim_at_creases::straight_seam;
pub(crate) use original_trim::{OriginalSurfaceDeletion, OriginalSurfaceSelection};

pub(crate) use crate::blend::fillet_classification::FilletBody;
use crate::error::{TargetEdge, TargetFace, TargetVertex};
