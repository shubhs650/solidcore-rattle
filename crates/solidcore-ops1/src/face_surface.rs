// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `face_surface` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::kernel::Kernel;
use solidcore::surface::face_evaluation as fe;
use solidcore::surface::face_surface::{face_surface, FaceSurface as KernelFace};
use solidcore::surface::procedural_blend::convert::definition_surface;
use solidcore_record::brep::{Brep, Loop, Surface};

use crate::error::{Error, Result};

/// A sphere, cone, torus, cylinder or plane given by its numbers, as a reader's label names it.
pub(crate) use solidcore::surface::implicit::AnalyticSupport;

use solidcore::query::walls_square::Wall;

pub(crate) use solidcore::query::walls_square::Draft;
