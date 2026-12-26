// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep1::boolean::*;
pub use ::solidcore_brep2::boolean::*;
pub use ::solidcore_brep3::boolean::*;
pub use ::solidcore_brep4::boolean::*;
pub use ::solidcore_brep5::boolean::*;
pub use ::solidcore_brep6::boolean::*;
pub use ::solidcore_brep7::boolean::*;
pub use ::solidcore_brep8::boolean::*;

pub mod apart {
    pub use ::solidcore_brep5::boolean::apart::*;
    pub use ::solidcore_brep7::boolean::apart::*;
}
pub mod api_brep;
pub mod edge_history;
pub mod merge;
pub mod operand_tolerances;
pub mod screw_edge_run;
pub mod topology_intersector;
