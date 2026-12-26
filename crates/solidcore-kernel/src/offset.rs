// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::offset::*;
pub use ::solidcore_geometry2::offset::*;
pub use ::solidcore_geometry3::offset::*;
pub use ::solidcore_geometry4::offset::*;
pub use ::solidcore_geometry5::offset::*;
pub use ::solidcore_geometry6::offset::*;
pub use ::solidcore_geometry7::offset::*;
pub use ::solidcore_geometry8::offset::*;
pub use ::solidcore_geometry9::offset::*;
pub use ::solidcore_geometry10::offset::*;

pub mod construction;
pub mod draft {
    pub use ::solidcore_geometry4::offset::draft::*;
    pub use ::solidcore_geometry6::offset::draft::*;
    pub use ::solidcore_geometry8::offset::draft::*;
    pub use ::solidcore_geometry9::offset::draft::*;
    pub use ::solidcore_geometry10::offset::draft::*;
    pub mod definition {
        pub use ::solidcore_geometry4::offset::draft::definition::*;
        pub use ::solidcore_geometry6::offset::draft::definition::*;
        pub use ::solidcore_geometry8::offset::draft::definition::*;
        pub use ::solidcore_geometry9::offset::draft::definition::*;
        pub use ::solidcore_geometry10::offset::draft::definition::*;
    }
}
