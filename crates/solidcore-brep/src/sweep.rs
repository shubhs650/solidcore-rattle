// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry::sweep::*;

pub mod analytic_revolution;
pub mod rotational_sweep_geometry;
pub mod skin_ends;
pub mod topology_sweep;
pub mod trans_sweep_geometry;
