// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curves, surfaces and volumes, their evaluation, projection and intersection.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_geom::*;

pub mod kernel;
pub mod topology;
pub mod beside;
pub mod blend;
pub mod curve;
pub mod eval;
pub mod geom;
pub mod heal;
pub mod intersect;
pub mod mass;
pub mod nurbs;
pub mod offset;
pub mod primitive;
pub mod prism;
pub mod query;
pub mod surface;
pub mod sweep;

pub use beside::{count_apart, work_out_beside, works_alone, Beside};
pub use error::EntityRef;
pub use error::Result;
pub use error::SolidError;
pub use kernel::Caches;
pub use kernel::CancelToken;
pub use kernel::Kernel;
pub use kernel::KernelOptions;
pub use kernel::Rng;
pub use kernel::Tolerances;
pub use math::Point2;
pub use math::Point3;
pub use math::Transform;
pub use math::Vec2;
pub use math::Vec3;
pub use topology::Brep;
pub use topology::BrepId;
pub use topology::EdgeId;
pub use topology::FaceId;
pub use topology::LoopId;
pub use topology::ShellId;
pub use topology::VertexId;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_geom::methods::*;
    pub use crate::blend::fillet_section::station::NurbsInGeometry;
    pub use crate::curve::curve_cache::BezierAux1dInGeometry;
    pub use crate::geom::attribute::AttributeStoreInGeometry;
    pub use crate::geom::certificates::RigorInGeometry;
    pub use crate::geom::check_memo::StarsInGeometry;
    pub use crate::geom::context::ContextInGeometry;
    pub use crate::geom::datum::TolerancesInGeometry;
    pub use crate::geom::global_solver::GlobalSolverInGeometry;
    pub use crate::geom::grid::SurfaceGridElementInGeometry;
    pub use crate::geom::grid::SurfaceGridElementInGeometry2;
    pub use crate::geom::grid::GridInGeometry;
    pub use crate::geom::hash_table::ObjsInVoxelsInGeometry;
    pub use crate::geom::transform::TransformInGeometry;
}
