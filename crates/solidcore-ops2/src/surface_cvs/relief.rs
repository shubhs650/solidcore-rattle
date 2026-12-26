// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface_cvs::relief` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::surface_cvs::relief::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::query::moved_face::moved_face_meets;
use solidcore::surface::cylinder_circle::Cylinder;
pub(crate) use solidcore::surface::relief_field::MIN_SPANS;
use solidcore::surface::relief_field::{
    outline, relief, Ground, Outline, OutlineSide, Relief, ReliefBase, ReliefFit,
};
use solidcore::surface::side::BoxSide;
use solidcore::topology::brep::seam_turn::turn_seam_away;
use solidcore::topology::brep::sheet::cylinder_patch;
use solidcore::topology::FaceId;
use solidcore::Vec3;
use solidcore_record::brep::{Brep, Curve as Edge, Face, Loop, Surface};
use crate::body::Body;
use crate::error::status;
use crate::order::Order;
use crate::session::{read_body, run, with_body, Answer};
use crate::Error;

/// What is not raised is an answer, told apart by [`raise`].
impl Answer for Relief {}
