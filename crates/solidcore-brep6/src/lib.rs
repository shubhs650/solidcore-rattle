// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Bodies: topology, queries, healing, mass properties, primitives, sweeps and booleans. Part 6 of 8, mostly `topology` and `intersect`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_brep5::*;

pub mod topology;
pub mod blend;
pub mod boolean;
pub mod geom;
pub mod heal;
pub mod intersect;
pub mod query;
pub mod surface;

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
    pub use ::solidcore_brep5::methods::*;
    pub use crate::blend::foot_blend::FootBlendInBrep6;
    pub use crate::blend::foot_blend::FootBlendInBrep6Part2;
    pub use crate::blend::hcr::HcrInBrep6;
    pub use crate::heal::face_props::FacePropsInBrep6;
    pub use crate::heal::heal_data::p1::HealDataInBrep6;
    pub use crate::heal::heal_data::p2::HealDataInBrep6Part2;
    pub use crate::heal::heal_data::p3::HealDataInBrep6Part3;
    pub use crate::heal::heal_data::p3::HealDataInBrep6Part4;
    pub use crate::heal::stitch::p1::StitchInBrep6;
    pub use crate::heal::stitch::p2::StitchInBrep6Part2;
    pub use crate::intersect::curve_class::p1::CurveClassificationInBrep6;
    pub use crate::intersect::curve_class::p3::CurveClassificationInBrep6Part2;
    pub use crate::intersect::curve_class::p4::CurveClassificationInBrep6Part3;
    pub use crate::intersect::curve_class::p5::CurveClassificationInBrep6Part4;
    pub use crate::intersect::curve_class::p6::CurveClassificationInBrep6Part5;
    pub use crate::intersect::curve_class::p7::CurveClassificationInBrep6Part6;
    pub use crate::intersect::curve_class::p9::CurveClassificationInBrep6Part7;
    pub use crate::intersect::point_class::PointClassificationInBrep6;
    pub use crate::topology::brep::cutting::PlaneCutterInBrep6;
    pub use crate::topology::brep_constructor::BrepConstructorInBrep6;
    pub use crate::topology::face::p4::TrimmedFaceInBrep6;
    pub use crate::topology::proto_topology::p1::proto::EdgeDefinitionInBrep6;
    pub use crate::topology::proto_topology::p1::proto::ProtoTopologyManagerInBrep6;
    pub use crate::topology::proto_topology::p2::ProtoTopologyManagerInBrep6Part2;
    pub use crate::topology::proto_topology::p2::imprint_ends::ProtoTopologyManagerInBrep6Part3;
    pub use crate::topology::proto_topology::p3::ProtoTopologyManagerInBrep6Part4;
    pub use crate::topology::proto_topology::p3::ProtoTopologyManagerInBrep6Part5;
    pub use crate::topology::shell::ShellInBrep6;
    pub use crate::topology::shell::ShellRayTargetInBrep6;
}
