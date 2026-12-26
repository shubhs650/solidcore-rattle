// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::prism::*;
pub(crate) use ::solidcore_geometry2::prism::*;
pub(crate) use ::solidcore_geometry3::prism::*;
pub(crate) use ::solidcore_geometry4::prism::*;
pub(crate) use ::solidcore_geometry5::prism::*;
pub(crate) use ::solidcore_geometry6::prism::*;
pub(crate) use ::solidcore_geometry7::prism::*;
pub(crate) use ::solidcore_geometry9::prism::*;
pub(crate) use ::solidcore_geometry10::prism::*;
pub(crate) use ::solidcore_brep2::prism::*;
pub(crate) use ::solidcore_brep5::prism::*;

pub mod measure;
pub(crate) mod profile {
    pub(crate) use ::solidcore_base::prism::profile::*;
    pub(crate) use ::solidcore_geometry2::prism::profile::*;
    pub(crate) use ::solidcore_geometry3::prism::profile::*;
    pub(crate) use ::solidcore_geometry4::prism::profile::*;
    pub(crate) use ::solidcore_geometry5::prism::profile::*;
    pub(crate) use ::solidcore_geometry6::prism::profile::*;
    pub(crate) use ::solidcore_geometry7::prism::profile::*;
    pub(crate) use ::solidcore_geometry9::prism::profile::*;
    pub(crate) use ::solidcore_geometry10::prism::profile::*;
    pub(crate) mod line_family {
        pub(crate) use ::solidcore_geometry2::prism::profile::line_family::*;
        pub(crate) use ::solidcore_geometry3::prism::profile::line_family::*;
        pub(crate) use ::solidcore_geometry4::prism::profile::line_family::*;
        pub(crate) use ::solidcore_geometry5::prism::profile::line_family::*;
        pub(crate) use ::solidcore_geometry7::prism::profile::line_family::*;
        pub(crate) use ::solidcore_geometry9::prism::profile::line_family::*;
        pub(crate) use ::solidcore_geometry10::prism::profile::line_family::*;
        pub(crate) mod clip {
            pub(crate) use ::solidcore_geometry5::prism::profile::line_family::clip::*;
            pub(crate) use ::solidcore_geometry7::prism::profile::line_family::clip::*;
            pub(crate) use ::solidcore_geometry9::prism::profile::line_family::clip::*;
            pub(crate) use ::solidcore_geometry10::prism::profile::line_family::clip::*;
        }
    }
}
pub(crate) mod read {
    pub(crate) use ::solidcore_geometry4::prism::read::*;
    pub(crate) use ::solidcore_geometry5::prism::read::*;
    pub(crate) use ::solidcore_geometry6::prism::read::*;
    pub(crate) use ::solidcore_geometry10::prism::read::*;
}
