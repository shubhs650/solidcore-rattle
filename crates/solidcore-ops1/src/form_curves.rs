// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `form_curves` has in this crate, besides all that the crates below have under this name.

use crate::affine::Matrix;
use solidcore::{form_curves as kernel, Transform};
use solidcore_convert::{record_list, record_vec3, vec3};
use solidcore_record::{Plane, Vec3};

pub use kernel::RimPhase;
