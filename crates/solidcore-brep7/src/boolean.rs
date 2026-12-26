// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::boolean::*;
pub(crate) use ::solidcore_brep2::boolean::*;
pub(crate) use ::solidcore_brep3::boolean::*;
pub(crate) use ::solidcore_brep4::boolean::*;
pub(crate) use ::solidcore_brep5::boolean::*;
pub(crate) use ::solidcore_brep6::boolean::*;

pub mod apart;
pub mod api_brep;
pub mod merge;
pub mod operand_tolerances;
pub mod topology_intersector;
