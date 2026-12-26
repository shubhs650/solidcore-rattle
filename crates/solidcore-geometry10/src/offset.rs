// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::offset::*;
pub(crate) use ::solidcore_geometry2::offset::*;
pub(crate) use ::solidcore_geometry3::offset::*;
pub(crate) use ::solidcore_geometry4::offset::*;
pub(crate) use ::solidcore_geometry5::offset::*;
pub(crate) use ::solidcore_geometry6::offset::*;
pub(crate) use ::solidcore_geometry7::offset::*;
pub(crate) use ::solidcore_geometry8::offset::*;
pub(crate) use ::solidcore_geometry9::offset::*;

pub(crate) mod construction {
    pub(crate) use ::solidcore_geometry1::offset::construction::*;
    pub(crate) use ::solidcore_geometry2::offset::construction::*;
    pub(crate) use ::solidcore_geometry3::offset::construction::*;
    pub(crate) use ::solidcore_geometry5::offset::construction::*;
    pub(crate) use ::solidcore_geometry6::offset::construction::*;
    pub(crate) use ::solidcore_geometry7::offset::construction::*;
    pub(crate) mod sheets {
        pub(crate) use ::solidcore_geometry2::offset::construction::sheets::*;
        pub(crate) use ::solidcore_geometry3::offset::construction::sheets::*;
        pub(crate) use ::solidcore_geometry5::offset::construction::sheets::*;
        pub(crate) use ::solidcore_geometry6::offset::construction::sheets::*;
        pub(crate) use ::solidcore_geometry7::offset::construction::sheets::*;
        pub(crate) mod revolution {
            pub(crate) use ::solidcore_geometry2::offset::construction::sheets::revolution::*;
            pub(crate) use ::solidcore_geometry5::offset::construction::sheets::revolution::*;
            pub(crate) use ::solidcore_geometry7::offset::construction::sheets::revolution::*;
        }
    }
}
pub mod draft;
