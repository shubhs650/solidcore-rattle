// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry2::surface::surface_point_solve::*;
pub use ::solidcore_geometry4::surface::surface_point_solve::*;
pub use ::solidcore_geometry6::surface::surface_point_solve::*;
pub use ::solidcore_geometry7::surface::surface_point_solve::*;
pub use ::solidcore_geometry8::surface::surface_point_solve::*;
pub use ::solidcore_geometry9::surface::surface_point_solve::*;

pub mod p1;
pub mod p2;
pub mod p3;

pub use p1::{SurfPtGlobalSolver, SurfPtSolveStepper, SurfacePointSolver};
