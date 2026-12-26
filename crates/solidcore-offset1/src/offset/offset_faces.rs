// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_faces` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

#[allow(unused_imports)]
use ::solidcore_blend::methods::*;


use crate::blend::band_islands::{holds_more, lost_island, watch_islands, WatchedIsland};
use crate::blend::feature_executive::{
    defeature_and_rebuild, is_open_base_refusal, remove_patch_rims, FeatureExecutive,
    RebuildBrepType,
};
use crate::blend::fillet_executive::p1::is_radius_supported;
use crate::blend::fillet_executive::session::FilletSession;
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::blend::fillet_removal::ring::RingFilletRemoval;
use crate::blend::fillet_removal::FilletRemoval;
use crate::blend::fillet_section::station::as_b_spline;
use crate::blend::fillet_solver::p1::FilletSolverType;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::identify_fillet::{identify_fillet, IdentifyFilletOptions};
use crate::boolean::api_brep::boolean_union;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::CurveKind;
use crate::error::offset::OffsetFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT, SM_ERR_NULL_POINTER,
};
use crate::query::api_queries::face_get_boundary_loops;
use std::collections::{BTreeMap, BTreeSet};

use crate::geom::attribute::{
    ids, ApplicationValue, Attribute, AttributeHandle, AttributeHandlers, AttributeValue,
    AttributeView, Behavior, ObjectKey, Placement,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::knots::Side;
use crate::nurbs::math::gamma;
use crate::nurbs::srf_tool::p1::extract_patch;
use crate::offset::offset_executive::consumed;
use crate::offset::offset_geometry_creation::{FaceOffsetBrep, OffsetGeometryCreation};
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::offset_definition::sheet_bound;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p5::{
    remove_splits_of_one_surface, remove_topological_edges_and_vertices, stitch_and_orient,
    StitchAndOrientOptions,
};
use crate::topology::brep::validation::assert_valid;
use crate::topology::edgeuse::p1::primary_edgeuse;
use crate::topology::edgeuse::p3::normalized_evaluate;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, VertexId};
pub mod lumps;

pub(crate) use crate::error::offset::OffsetFacesRefusal;

/// `s_dTangencyTolDeg`: the tangency tolerance the removals judge rails by
/// (`SmFilletRemoval::CollectFilletTopology`).
pub const TANGENCY_TOL_DEG: f64 = 2.0;
