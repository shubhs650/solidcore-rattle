// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `forms_view_queries::native_face` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;

use super::pcurve_pieces;
pub(crate) use solidcore::eval::forms_view_queries::native_face::{
    contains, project_hull, segment_touches_box, visibility_outside, PreparedFace, QueryError,
    Region, RegionBoundary, CANCELLED,
};
use solidcore::eval::{forms_view_queries::native_face::FaceBuilder, SurfaceEval};
/// Homogeneous coefficients of a surface visibility hull.
pub(crate) use solidcore::nurbs::math::CPoint as Control;
use solidcore_convert::vec3;
use solidcore_record::brep::{Brep, Loop, Surface};
