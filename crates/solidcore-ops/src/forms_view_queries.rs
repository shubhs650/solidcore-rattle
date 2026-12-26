// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `forms_view_queries` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::forms_view_queries::*;
pub use ::solidcore_ops6::forms_view_queries::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


/// Raw topology and stored trims for native face selection.
pub mod native_face;

use solidcore::eval::forms_view_queries as kernel;
use solidcore_convert::{record_vec3, vec3};
use solidcore_record::Vec3;

pub use kernel::{Projection, MAX_CURVES};

pub use kernel::{pixel_component, pixel_distance, pixel_segment_distance};

/// Native UV Bernstein restrictions retaining the source coefficient enclosures.
pub use kernel::native_face::TrimPiece;

/// Precomputed ray for watertight triangle picking on a display mesh (`cad_geom::ray_frame`).
pub use cad_geom::ray_frame::RayFrame;
