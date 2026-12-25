// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Bodies: topology, queries, healing, mass properties, primitives, sweeps and booleans. Part 3 of 8, mostly `topology` and `mass`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_brep2::*;

pub mod topology;
pub mod blend;
pub mod boolean;
pub mod heal;
pub mod intersect;
pub mod mass;
pub mod primitive;
pub mod query;
pub mod surface;
pub mod sweep;

pub use beside::{count_apart, work_out_beside, works_alone, Beside};
pub use error::EntityRef;
pub use error::Result;
pub use error::SolidError;
pub use heal::face_props::Tri;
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
    pub use ::solidcore_brep2::methods::*;
    pub use crate::intersect::curve_class::p2::CurveClassificationInBrep3;
    pub use crate::intersect::curve_class::p4::CurveClassificationInBrep3Part2;
    pub use crate::intersect::point_class::PointClassificationInBrep3;
    pub use crate::query::face::p2::FaceVertexIndexInBrep3;
    pub use crate::surface::surface::p2::SurfaceInBrep3;
    pub use crate::topology::brep::p3::BrepInBrep3;
    pub use crate::topology::shell::RegionInBrep3;
}
