// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mid_sheet` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::surface::face_pair::OutwardPlane as KernelPlane;
use solidcore::surface::mid_sheet::{
    eroding_copies as kernel_eroding_copies, from_frame as kernel_from_frame,
    in_frame as kernel_in_frame, onto_plane as kernel_onto_plane,
    polygon_area as kernel_polygon_area, wall_holds as kernel_wall_holds, Frame as KernelFrame,
    Wall as KernelWall,
};
use solidcore::Vec3;

use solidcore_convert as convert;
use solidcore_record::Region2;
use crate::face_pair::OutwardPlane;
use crate::session::{run, Answer};
use crate::Result;

/// Plane coordinates are no refusal.
impl Answer for [f64; 2] {}
