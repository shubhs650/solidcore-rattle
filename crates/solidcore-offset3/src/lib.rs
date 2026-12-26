// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! solidcore's offset layer: offsetting, shelling, thickening and the local operation. Part 3 of 3, mostly `offset` and `topology`.
//!
//! A part of `solidcore-offset`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub(crate) use ::solidcore_offset1::*;
pub(crate) use ::solidcore_offset2::*;

pub mod offset;
pub mod topology;

pub(crate) use solidcore_blend::blend;
pub(crate) use solidcore_kernel::{
    boolean, curve, error, geom, heal, intersect, kernel, mass, math, nurbs, primitive, profile,
    query, surface, Result, SolidError,
};
pub(crate) use solidcore_sweep::sweep;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub(crate) use ::solidcore_offset1::methods::*;
    pub(crate) use ::solidcore_offset2::methods::*;
    pub use crate::offset::offset_executive::open_step::OffsetExecutiveInOffset3;
    pub use crate::offset::offset_executive::p1::OffsetExecutiveInOffset3Part2;
    pub use crate::offset::offset_executive::p2::OffsetExecutiveInOffset3Part3;
    pub use crate::offset::offset_faces::OffsetFacesExecutiveInOffset3;
    pub use crate::offset::offset_faces::OffsetFacesExecutiveInOffset3Part2;
    pub use crate::offset::offset_faces::OffsetFacesExecutiveInOffset3Part3;
    pub use crate::offset::offset_faces::holes::OffsetFacesExecutiveInOffset3Part4;
    pub use crate::offset::offset_faces::pockets::OffsetFacesExecutiveInOffset3Part5;
}
