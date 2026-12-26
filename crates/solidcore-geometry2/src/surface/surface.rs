// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::surface::*;
pub(crate) use ::solidcore_geom::surface::surface::*;

pub mod assert_valid;
pub mod certified_line;
