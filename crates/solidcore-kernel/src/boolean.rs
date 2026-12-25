// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep8::boolean::*;

pub mod api_brep;
pub mod edge_history;
pub mod merge;
pub mod operand_tolerances;
pub mod screw_edge_run;
pub mod topology_intersector;
