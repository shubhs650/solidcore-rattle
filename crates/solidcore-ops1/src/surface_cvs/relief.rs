// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface_cvs::relief` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::query::moved_face::moved_face_meets;
use solidcore::surface::cylinder_circle::Cylinder;
pub use solidcore::surface::relief_field::MIN_SPANS;
use solidcore::surface::relief_field::{
    outline, relief, Ground, Outline, OutlineSide, Relief, ReliefBase, ReliefFit,
};
use solidcore::surface::side::BoxSide;
use solidcore::topology::brep::seam_turn::turn_seam_away;
use solidcore::topology::brep::sheet::cylinder_patch;
use solidcore::topology::FaceId;
use solidcore::Vec3;
use solidcore_record::brep::{Brep, Curve as Edge, Face, Loop, Surface};

use super::{control_net, face_sheet, kernel_surface, splice, untrimmed, Edit};
use crate::body::Body;
use crate::error::status;
use crate::order::Order;
use crate::session::{read_body, run, with_body, Answer};
use crate::surface::{record, sheet_starting};
use crate::sweep::Curve;
use crate::Error;

/// What is not raised is an answer, told apart by [`raise`].
impl Answer for Relief {}
