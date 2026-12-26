// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface_cvs` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::surface_cvs::*;
pub(crate) use ::solidcore_ops2::surface_cvs::*;
pub(crate) use ::solidcore_ops4::surface_cvs::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::crv_basic::Boundary;
use solidcore::nurbs::geom::Rectangle;
use solidcore::nurbs::knots::is_periodic;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::net_check::check_net;
pub(crate) use solidcore::nurbs::net_check::{
    CreaseRun, GapLaw, GapOutlier, GapTrend, NearPair, NetFindings, RunGap,
};
pub(crate) use solidcore::nurbs::srf_basic::Direction;
use solidcore::nurbs::srf_basic::{
    falloff_weight as kernel_falloff, FalloffShape, Surface as NurbSurface,
};
use solidcore::nurbs::srf_deviation::{
    certified_distance, certified_distance_in, certified_rational_distance_in,
};
use solidcore::nurbs::srf_match::{match_boundary, match_plane as kernel_match_plane};
pub(crate) use solidcore::nurbs::srf_match::{MatchOrder, MatchRows, SeamBounds};
use solidcore::nurbs::srf_rebuild::{refit, refit_budget, refit_certificate};
pub(crate) use solidcore::nurbs::srf_seam::SeamMismatch;
use solidcore::nurbs::srf_seam::{seam_twins, Seam};
use solidcore::nurbs::srf_tool::p3::remove_all_knots;
use solidcore::SolidError;
use solidcore::Vec3;
use solidcore_record::brep::{
    knot_domain, Brep, Curve, Curve2, Face, Loop, Natural, OrientedEdge, Shell, Surface,
    MAX_SPLINE_DEGREE,
};

use std::borrow::Cow;
use std::collections::btree_map::Entry;
use std::collections::BTreeMap;

use solidcore::topology::brep::sheet::editable_sheet;
use solidcore::topology::face::p1::calculate_uv_domain_from_uv_trim_curves;

use crate::body::Body;
use crate::error::status;
use crate::session::with_body;
use crate::session::{read_body, run};
use crate::surface::{record, sheet_starting};
use crate::sweep::coord_ok;
use crate::{Error, Result};
use solidcore::surface::side::BoxSide;

pub mod edit;
pub mod field;
pub(crate) mod relief {
    pub(crate) use ::solidcore_ops1::surface_cvs::relief::*;
    pub(crate) use ::solidcore_ops2::surface_cvs::relief::*;
    pub(crate) use ::solidcore_ops4::surface_cvs::relief::*;
    pub(crate) use solidcore::surface::relief_field::MIN_SPANS;
}
pub use edit::{
    edit_faces, EdgeEdited, EdgeKind, EditLimits, EditRefusal, EditReport, FaceEdited, FaceRebuild,
    NetShape, EDIT_MAX_SAMPLES,
};
pub use field::{field_face, field_of_moves, offset_field};
pub(crate) use solidcore::nurbs::offset_field::{Lock as FieldLock, Locks as FieldLocks, OffsetField};
