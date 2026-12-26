// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! solidcore's blend layer: fillets, chamfers, rounds, their corners and setbacks. Part 4 of 8, mostly `blend`.
//!
//! A part of `solidcore-blend`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub(crate) use ::solidcore_blend1::*;
pub(crate) use ::solidcore_blend2::*;
pub(crate) use ::solidcore_blend3::*;

pub mod blend;

pub(crate) use solidcore_kernel::{
    boolean, curve, error, eval, geom, heal, intersect, kernel, mass, math, nurbs, offset,
    primitive, profile, query, surface, topology,
};
pub(crate) use solidcore_kernel::{Brep, EntityRef, Kernel, Point3, Result, SolidError, Vec3};
pub(crate) use solidcore_sweep::{prism, sweep};

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub(crate) use ::solidcore_blend1::methods::*;
    pub(crate) use ::solidcore_blend2::methods::*;
    pub(crate) use ::solidcore_blend3::methods::*;
    pub use crate::blend::blend_corner::support_ball::FilletCornerInBlend4;
    pub use crate::blend::feature_executive::FeatureExecutiveInBlend4;
    pub use crate::blend::fillet_corner::p1::FilletCornerInBlend4Part2;
    pub use crate::blend::fillet_corner::p1::FilletCornerInBlend4Part3;
    pub use crate::blend::fillet_corner::p2::FilletCornerInBlend4Part4;
    pub use crate::blend::fillet_corner::p3::FilletCornerInBlend4Part5;
    pub use crate::blend::fillet_corner::topology::FilletCornerInBlend4Part6;
    pub use crate::blend::fillet_corner::topology::FilletCornerInBlend4Part7;
    pub use crate::blend::fillet_corner::topology::ball::FilletCornerInBlend4Part8;
    pub use crate::blend::fillet_corner::topology::closed_turn::FilletCornerInBlend4Part9;
    pub use crate::blend::fillet_corner::topology::concave_4x2::FilletCornerInBlend4Part10;
    pub use crate::blend::fillet_corner::topology::concave_nxn::FilletCornerInBlend4Part11;
    pub use crate::blend::fillet_corner::topology::end_corners::FilletCornerInBlend4Part12;
    pub use crate::blend::fillet_corner::topology::end_face_mitre::FilletCornerInBlend4Part13;
    pub use crate::blend::fillet_corner::topology::join::FilletCornerInBlend4Part14;
    pub use crate::blend::fillet_corner::topology::mixed::FilletCornerInBlend4Part15;
    pub use crate::blend::fillet_corner::topology::mixed_3x2::FilletCornerInBlend4Part16;
    pub use crate::blend::fillet_corner::topology::nx1_end::FilletCornerInBlend4Part17;
    pub use crate::blend::fillet_corner::topology::swept_turn::FilletCornerInBlend4Part18;
    pub use crate::blend::fillet_executive::session::ball_regular::SymmetryDomainsInBlend4;
    pub use crate::blend::fillet_executive::topology_changes::FilletExecutiveInBlend4;
    pub use crate::blend::fillet_geom::p3::FilletBrepInBlend4;
    pub use crate::blend::fillet_geom::p4::FilletBrepInBlend4Part2;
    pub use crate::blend::fillet_solver::p4::FilletSolverInBlend4;
    pub use crate::blend::fillet_solver::p5::FilletSolverInBlend4Part2;
    pub use crate::blend::fillet_solver::p5::end_sections_fit::FilletSolverInBlend4Part3;
}
