// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Bodies: topology, queries, healing, mass properties, primitives, sweeps and booleans. Part 1 of 8, mostly `topology` and `query`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_intersect::*;

pub mod topology;
pub mod blend;
pub mod boolean;
pub mod geom;
pub mod heal;
pub mod intersect;
pub mod mass;
pub mod query;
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
    pub use ::solidcore_intersect::methods::*;
    pub use crate::blend::blend_corner::tight_spec::TightCornerSpecInBrep1;
    pub use crate::heal::gap::GapInBrep1;
    pub use crate::heal::gap::GapFunctionInBrep1;
    pub use crate::intersect::curve_class::p1::CurveClassificationInBrep1;
    pub use crate::intersect::curve_class::p3::CurveClassificationInBrep1Part2;
    pub use crate::intersect::curve_class::p3::CurveClassificationInBrep1Part3;
    pub use crate::intersect::curve_class::p7::CurveClassificationInBrep1Part4;
    pub use crate::intersect::curve_class::p9::CurveClassificationInBrep1Part5;
    pub use crate::query::brep::ray::RayPreparationInBrep1;
    pub use crate::query::curve_surface_gap::NetSurfaceInBrep1;
    pub use crate::surface::procedural_blend::corner::TightCornerDefinitionInBrep1;
    pub use crate::surface::procedural_blend::corner::CornerDefinitionInBrep1;
    pub use crate::topology::BrepInBrep1;
    pub use crate::topology::BrepInBrep1Part2;
    pub use crate::topology::brep::validation::spatial::SpatialIndexInBrep1;
    pub use crate::topology::shell::ShellInBrep1;
    pub use crate::topology::topology::NotifyRecordsInBrep1;
}
