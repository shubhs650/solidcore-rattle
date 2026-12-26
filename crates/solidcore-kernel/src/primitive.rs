// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::primitive::*;
pub use ::solidcore_geometry5::primitive::*;
pub use ::solidcore_geometry10::primitive::*;
pub use ::solidcore_brep2::primitive::*;
pub use ::solidcore_brep3::primitive::*;
pub use ::solidcore_brep4::primitive::*;
pub use ::solidcore_brep5::primitive::*;
pub use ::solidcore_brep7::primitive::*;
pub use ::solidcore_brep8::primitive::*;

pub mod api_curve_ops;
pub mod api_curves;
pub mod api_primitives;
pub mod api_surface_ops;
pub mod api_trim_ops {
    pub use ::solidcore_brep5::primitive::api_trim_ops::*;
    pub use ::solidcore_brep8::primitive::api_trim_ops::*;
}
pub mod primitive_creation;
