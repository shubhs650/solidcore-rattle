// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curves, surfaces and volumes, their evaluation, projection and intersection. Part 2 of 10, mostly `nurbs` and `surface`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_geometry1::*;

pub mod blend;
pub mod curve;
pub mod eval;
pub mod geom;
pub mod mass;
pub mod nurbs;
pub mod offset;
pub mod prism;
pub mod surface;
pub use error::EntityRef;
pub use error::Result;
pub use error::SolidError;
pub use kernel::CancelToken;
pub use kernel::KernelOptions;
pub use kernel::Rng;
pub use kernel::Tolerances;
pub use math::Point2;
pub use math::Point3;
pub use math::Transform;
pub use math::Vec2;
pub use math::Vec3;
pub use topology::BrepId;
pub use topology::EdgeId;
pub use topology::FaceId;
pub use topology::LoopId;
pub use topology::ShellId;
pub use topology::VertexId;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_geometry1::methods::*;
    pub use crate::nurbs::srf_offset::SurfaceInGeometry2;
}
