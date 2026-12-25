// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Intersections of surfaces that need no topology.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_geometry10::*;

pub mod intersect;
pub mod surface;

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
    pub use ::solidcore_geometry10::methods::*;
    pub use crate::intersect::surface_drop_lib::knot_lines::KnotLinesInIntersect;
    pub use crate::intersect::surface_drop_lib::p3::SurfaceInIntersect;
    pub use crate::intersect::surface_intersector::p1::TsectPntInIntersect;
    pub use crate::surface::sphere::SphereInIntersect;
    pub use crate::surface::surf_of_extrusion::p2::SurfOfExtrusionInIntersect;
    pub use crate::surface::surf_of_revolution::p2::SurfOfRevolutionInIntersect;
    pub use crate::surface::surface::p2::SurfaceInIntersectPart2;
    pub use crate::surface::surface::p7::SurfaceInIntersectPart3;
}
