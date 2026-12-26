// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::exact_round` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::blend::exact_round::*;
pub use ::solidcore_ops5::blend::exact_round::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::blend::exact_round::{
    self as x, arc, ball_centre, corner_face, curve_points, grown, interval_has_length,
    keep_definitions, line_parameter, overlap, plane_loops_hold, plane_pcurve, round_face,
    same_point, surface_points, End, KeptCorner, KeptRound, PlaneEdge, Round, RoundFace, Side,
};
use solidcore::eval as k;
use solidcore::topology::brep::p3::brep_copy;
use solidcore::topology::{EdgeId, FaceId, VertexId};
use solidcore::{Brep, EntityRef, Kernel};
use solidcore_convert::brep::{to_kernel_with_bare_uses, to_record, Unsupported};
use solidcore_convert::{record_curve, record_curve2, record_surface};
use solidcore_record::brep::{self as r, Curve2, Loop, OrientedEdge, OrientedFace, Shell};

pub mod chain;
#[cfg(test)]
pub mod tests;
