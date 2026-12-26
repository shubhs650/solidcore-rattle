// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::offset::*;
pub(crate) use ::solidcore_geometry2::offset::*;
pub(crate) use ::solidcore_geometry3::offset::*;
pub(crate) use ::solidcore_geometry4::offset::*;
pub(crate) use ::solidcore_geometry5::offset::*;
pub(crate) use ::solidcore_geometry6::offset::*;

pub mod construction;
pub(crate) mod draft {
    pub(crate) use ::solidcore_geometry4::offset::draft::*;
    pub(crate) use ::solidcore_geometry6::offset::draft::*;
    pub(crate) mod definition {
        pub(crate) use ::solidcore_geometry4::offset::draft::definition::*;
        pub(crate) use ::solidcore_geometry6::offset::draft::definition::*;
    }
}
