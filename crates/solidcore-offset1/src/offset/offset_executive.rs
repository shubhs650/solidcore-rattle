// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Topological offset executive, split by callgraph ownership.
//!
//! Upstream: `source/SMLib/inc/SmOffsetExecutive.h`,
//! `source/SMLib/src/SmOffsetExecutive.cpp`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`p1::OffsetExecutive`] | `SmOffsetExecutive` |
//!
//! Deviations: typed arena ids replace pointers; each part documents its dependency boundaries.

pub mod attributes;
pub mod cancel;
pub mod clip;
pub mod consumed;
pub mod eliminated_strip;
pub mod extinct_branches;
pub mod face;
pub mod overhang;
pub mod p1;
pub mod past_axis;
pub mod reach;
pub mod short_wall;
pub mod vertex;
