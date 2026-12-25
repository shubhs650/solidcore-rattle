// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curves, surfaces and volumes, their evaluation, projection and intersection. Part 10 of 10, mostly `surface` and `blend`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_geometry9::*;

pub mod topology;
pub mod blend;
pub mod curve;
pub mod eval;
pub mod geom;
pub mod intersect;
pub mod nurbs;
pub mod offset;
pub mod primitive;
pub mod prism;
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
    pub use ::solidcore_geometry9::methods::*;
    pub use crate::blend::fillet_law::arc_length::ArcLengthMapInGeometry10;
    pub use crate::blend::fillet_law::arc_length::FilletLawInGeometry10;
    pub use crate::blend::fillet_section::section::GnSectionFsgInGeometry10;
    pub use crate::geom::grid::SurfaceGridElementInGeometry10;
    pub use crate::geom::grid::SurfaceGridElementInGeometry10Part2;
    pub use crate::geom::grid::GridInGeometry10;
    pub use crate::offset::draft::definition::ConeInGeometry10;
    pub use crate::surface::cone::continued::ConeInGeometry10Part2;
    pub use crate::surface::cone::p2::ConeInGeometry10Part3;
    pub use crate::surface::cone::p3::ConeInGeometry10Part4;
    pub use crate::surface::cone::p3::ConeInGeometry10Part5;
    pub use crate::surface::continued::SurfaceInGeometry10;
    pub use crate::surface::extend::SurfaceInGeometry10Part2;
    pub use crate::surface::extend::sides::SurfaceInGeometry10Part3;
    pub use crate::surface::extend::uniform::SurfaceInGeometry10Part4;
    pub use crate::surface::offset_surface::OffsetSurfaceInGeometry10;
    pub use crate::surface::procedural_blend::ProceduralBlendInGeometry10;
    pub use crate::surface::procedural_blend::corner::SetbackFillInGeometry10;
    pub use crate::surface::procedural_blend::corner::SetbackDefinitionInGeometry10;
    pub use crate::surface::srf_in_volume::SrfInVolumeInGeometry10;
    pub use crate::surface::surf_of_extrusion::p2::SurfOfExtrusionInGeometry10;
    pub use crate::surface::surf_of_revolution::p2::SurfOfRevolutionInGeometry10;
    pub use crate::surface::surface::p1::SurfaceInGeometry10Part5;
    pub use crate::surface::surface::p2::SurfaceInGeometry10Part6;
    pub use crate::surface::surface::p3::SurfaceInGeometry10Part7;
    pub use crate::surface::surface::p5::SurfaceInGeometry10Part8;
}
