// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curves, surfaces and volumes, their evaluation, projection and intersection. Part 7 of 10, mostly `surface` and `nurbs`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_geometry6::*;

pub mod topology;
pub mod blend;
pub mod curve;
pub mod eval;
pub mod geom;
pub mod heal;
pub mod intersect;
pub mod nurbs;
pub mod offset;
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
    pub use ::solidcore_geometry6::methods::*;
    pub use crate::geom::context::ContextInGeometry7;
    pub use crate::geom::datum::TolerancesInGeometry7;
    pub use crate::geom::hash_table::ObjsInVoxelsInGeometry7;
    pub use crate::intersect::curve_class::p1::CurveClassificationInGeometry7;
    pub use crate::query::curve_surface_gap::StackAheadInGeometry7;
    pub use crate::surface::cone::p2::ConeInGeometry7;
    pub use crate::surface::normal_cone::SurfaceInGeometry7;
    pub use crate::surface::surf_of_extrusion::plane_patch::PlaneInGeometry7;
}
