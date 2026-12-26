// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::brep::*;
pub(crate) use ::solidcore_geom::topology::brep::*;
pub(crate) use ::solidcore_geometry1::topology::brep::*;
pub(crate) use ::solidcore_geometry4::topology::brep::*;
pub(crate) use ::solidcore_geometry6::topology::brep::*;
pub(crate) use ::solidcore_geometry10::topology::brep::*;

pub(crate) mod dome {
    pub(crate) use ::solidcore_base::topology::brep::dome::*;
    pub(crate) use crate::error::dome::DomeRefusal;
    pub(crate) use crate::error::dome::DomeShape;
}
pub mod outer_shells;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod validation;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::edges;
pub use p1::faces;
pub use p1::regions;
pub use p1::ParallelProjectionOptions;
