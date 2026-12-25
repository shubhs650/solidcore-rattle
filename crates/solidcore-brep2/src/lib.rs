// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Bodies: topology, queries, healing, mass properties, primitives, sweeps and booleans. Part 2 of 8, mostly `topology` and `query`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_brep1::*;

pub mod topology;

pub mod attempts;
pub mod blend;
pub mod boolean;
pub mod geom;
pub mod heal;
pub mod intersect;
pub mod mass;
pub mod nurbs;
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
    pub use ::solidcore_brep1::methods::*;
    pub use crate::intersect::curve_class::p1::CurveClassificationInBrep2;
    pub use crate::intersect::curve_class::p5::CurveClassificationInBrep2Part2;
    pub use crate::intersect::curve_class::p6::CurveClassificationInBrep2Part3;
    pub use crate::intersect::point_class::PointClassificationInBrep2;
    pub use crate::mass::integrator::OdeIntegratorInBrep2;
    pub use crate::nurbs::b_spline_surface_n_lib::p2::BSplineSurfaceInBrep2;
    pub use crate::query::curve_surface_gap::screw_cylinder_section::SurfaceInBrep2;
    pub use crate::surface::surface::assert_valid::SurfaceInBrep2Part2;
}
