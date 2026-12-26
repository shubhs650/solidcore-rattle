// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::boolean::merge::*;
pub(crate) use ::solidcore_brep4::boolean::merge::*;
pub(crate) use ::solidcore_brep5::boolean::merge::*;
pub(crate) use ::solidcore_brep6::boolean::merge::*;
pub(crate) use ::solidcore_brep7::boolean::merge::*;

pub(crate) mod p1 {
    pub(crate) use ::solidcore_brep4::boolean::merge::p1::*;
    pub(crate) use ::solidcore_brep5::boolean::merge::p1::*;
    pub(crate) use ::solidcore_brep6::boolean::merge::p1::*;
    pub(crate) use ::solidcore_brep7::boolean::merge::p1::*;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_brep4::boolean::merge::p2::*;
    pub(crate) use ::solidcore_brep5::boolean::merge::p2::*;
    pub(crate) use ::solidcore_brep7::boolean::merge::p2::*;
}
pub mod p3;
pub(crate) mod p4 {
    pub(crate) use ::solidcore_brep3::boolean::merge::p4::*;
    pub(crate) use ::solidcore_brep4::boolean::merge::p4::*;
    pub(crate) use ::solidcore_brep5::boolean::merge::p4::*;
    pub(crate) use ::solidcore_brep6::boolean::merge::p4::*;
    pub(crate) use ::solidcore_brep7::boolean::merge::p4::*;
    pub(crate) mod arena_pair {
        pub(crate) use ::solidcore_brep3::boolean::merge::p4::arena_pair::*;
        pub(crate) use ::solidcore_brep5::boolean::merge::p4::arena_pair::*;
        pub(crate) use ::solidcore_brep6::boolean::merge::p4::arena_pair::*;
    }
    pub(crate) mod kernel_adapter {
        pub(crate) use ::solidcore_brep3::boolean::merge::p4::kernel_adapter::*;
        pub(crate) use ::solidcore_brep4::boolean::merge::p4::kernel_adapter::*;
        pub(crate) use ::solidcore_brep5::boolean::merge::p4::kernel_adapter::*;
        pub(crate) use ::solidcore_brep7::boolean::merge::p4::kernel_adapter::*;
    }
}
pub(crate) mod p5 {
    pub(crate) use ::solidcore_brep5::boolean::merge::p5::*;
    pub(crate) use ::solidcore_brep7::boolean::merge::p5::*;
}

pub(crate) use p1::MergeOptions;
