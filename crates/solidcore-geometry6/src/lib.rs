// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curves, surfaces and volumes, their evaluation, projection and intersection. Part 6 of 10, mostly `surface` and `curve`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_geometry5::*;

pub mod kernel;
pub mod topology;
pub mod beside;
pub mod blend;
pub mod curve;
pub mod geom;
pub mod heal;
pub mod intersect;
pub mod mass;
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
    pub use ::solidcore_geometry5::methods::*;
    pub use crate::blend::fillet_section::certificate::EndContinuationInGeometry6;
    pub use crate::curve::curve::p5::CurveMemoKeyInGeometry6;
    pub use crate::curve::curve::p8::StretchSplineInGeometry6;
    pub use crate::curve::curve::projected_pair::DefinitionInGeometry6;
    pub use crate::curve::curve::turning::Curve2InGeometry6;
    pub use crate::curve::line::LineInGeometry6;
    pub use crate::curve::proximity::PieceBallPrepInGeometry6;
    pub use crate::geom::attribute::AttributeStoreInGeometry6;
    pub use crate::geom::certificates::RigorInGeometry6;
    pub use crate::geom::check_memo::StarsInGeometry6;
    pub use crate::geom::context::ContextInGeometry6;
    pub use crate::geom::global_solver::GlobalSolverInGeometry6;
    pub use crate::intersect::surface_drop_lib::boundary_moves::MoveBoundInGeometry6;
    pub use crate::intersect::surface_drop_lib::cylinder_section::SectionInGeometry6;
    pub use crate::nurbs::b_spline_curve::p1::BSplineCurveInGeometry6;
    pub use crate::nurbs::b_spline_curve::p2::BSplineCurveInGeometry6Part2;
    pub use crate::nurbs::b_spline_curve::p3::BSplineCurveInGeometry6Part3;
    pub use crate::nurbs::b_spline_curve_n_lib::BSplineCurveInGeometry6Part4;
    pub use crate::nurbs::b_spline_surface::p2::BSplineSurfaceInGeometry6;
    pub use crate::surface::b_spline_volume::BSplineVolumeInGeometry6;
    pub use crate::surface::implicit::RoundingInGeometry6;
    pub use crate::surface::plane::p1::PlaneInGeometry6;
    pub use crate::surface::plane::p2::PlaneInGeometry6Part2;
    pub use crate::surface::procedural_sweep::ProceduralSweepInGeometry6;
    pub use crate::surface::surface::certified_line::RevolvedInGeometry6;
    pub use crate::surface::surface::exact_pieces::LiftCurveInGeometry6;
    pub use crate::surface::surface::p8::RevolvedInGeometry6Part2;
    pub use crate::surface::volume::p1::VolumeInGeometry6;
    pub use crate::sweep::section_blend::SectionBlendDefinitionInGeometry6;
}
