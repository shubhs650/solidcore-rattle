// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::primitive::primitive_creation::*;
pub(crate) use ::solidcore_brep3::primitive::primitive_creation::*;
pub(crate) use ::solidcore_brep4::primitive::primitive_creation::*;
pub(crate) use ::solidcore_brep5::primitive::primitive_creation::*;

pub(crate) mod model {
    pub(crate) use ::solidcore_brep4::primitive::primitive_creation::model::*;
    pub(crate) use ::solidcore_brep5::primitive::primitive_creation::model::*;
}
pub(crate) mod p1 {
    pub(crate) use ::solidcore_brep4::primitive::primitive_creation::p1::*;
    pub(crate) use ::solidcore_brep5::primitive::primitive_creation::p1::*;
}
pub mod p2;
pub mod p3;

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::Boolean2d;
