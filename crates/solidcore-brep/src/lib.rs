// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Bodies: topology, queries, healing, mass properties, primitives, sweeps and booleans.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_intersect::*;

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
    pub use ::solidcore_intersect::methods::*;
    pub use crate::blend::blend_corner::tight_spec::TightCornerSpecInBrep;
    pub use crate::blend::definition_check::CornerKindInBrep;
    pub use crate::blend::foot_blend::FootBlendDefinitionInBrep;
    pub use crate::geom::object::ShapeInBrep;
    pub use crate::heal::gap::GapInBrep;
    pub use crate::heal::gap::GapFunctionInBrep;
    pub use crate::intersect::curve_class::p1::CurveClassificationInBrep;
    pub use crate::intersect::curve_class::p2::CurveClassificationInBrep2;
    pub use crate::intersect::curve_class::p3::CurveClassificationInBrep3;
    pub use crate::intersect::curve_class::p3::CurveClassificationInBrep4;
    pub use crate::intersect::curve_class::p4::CurveClassificationInBrep5;
    pub use crate::intersect::curve_class::p5::CurveClassificationInBrep6;
    pub use crate::intersect::curve_class::p6::CurveClassificationInBrep7;
    pub use crate::intersect::curve_class::p7::CurveClassificationInBrep8;
    pub use crate::intersect::curve_class::p9::CurveClassificationInBrep9;
    pub use crate::intersect::point_class::PointClassificationInBrep;
    pub use crate::mass::integrator::OdeIntegratorInBrep;
    pub use crate::nurbs::b_spline_surface_n_lib::p2::BSplineSurfaceInBrep;
    pub use crate::query::brep::ray::RayPreparationInBrep;
    pub use crate::query::curve_surface_gap::NetSurfaceInBrep;
    pub use crate::query::curve_surface_gap::screw_cylinder_section::SurfaceInBrep;
    pub use crate::query::face::p2::FaceVertexIndexInBrep;
    pub use crate::surface::offset_surface::OffsetSurfaceInBrep;
    pub use crate::surface::procedural_blend::BlendRefInBrep;
    pub use crate::surface::procedural_blend::corner::TightCornerDefinitionInBrep;
    pub use crate::surface::procedural_blend::corner::CornerDefinitionInBrep;
    pub use crate::surface::surface::assert_valid::SurfaceInBrep2;
    pub use crate::surface::surface::p1::SurfaceInBrep3;
    pub use crate::surface::surface::p2::SurfaceInBrep4;
    pub use crate::topology::BrepInBrep;
    pub use crate::topology::BrepInBrep2;
    pub use crate::topology::brep::p3::BrepInBrep3;
    pub use crate::topology::brep::validation::spatial::SpatialIndexInBrep;
    pub use crate::topology::shell::ShellInBrep;
    pub use crate::topology::shell::RegionInBrep;
    pub use crate::topology::topology::NotifyRecordsInBrep;
}
