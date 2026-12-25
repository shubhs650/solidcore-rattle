// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `extend` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::geom::extent2d::Extent2d;
use solidcore::kernel::Kernel;
use solidcore::query::api_queries::edge_closest_point;
use solidcore::query::edge_turn::past_corner;
pub use solidcore::query::edge_turn::PastCorner;
/// Why the kernel refuses an extension as too far ([`Error::TooFar`]).
pub use solidcore::surface::extend::ExtendRefusal;
use solidcore::surface::extend::{Continuity, Extended};
use solidcore::surface::side::BoxSide;
use solidcore::surface::surface::Surface;
use solidcore::topology::brep::p1 as brep_p1;
use solidcore::topology::brep::sheet::{merged_faces, one_surface, sheet_of, sheet_on, Pieces};
use solidcore::topology::brep::side_extend::extended_side;
use solidcore::topology::brep::trim_extend::corner::corner_distances;
use solidcore::topology::brep::trim_extend::curved::extend_trim_on_surface;
use solidcore::topology::brep::trim_extend::extend_trim;
use solidcore::topology::face::{p1 as face_p1, p2 as face_p2, p4 as face_p4};
use solidcore::topology::{Brep, EdgeId, FaceId};
use solidcore::{EntityRef, SolidError};
use solidcore_convert::brep::Order;

use crate::body::{copy_attributes, finish, upward, Body, Expect};
use crate::error::status;
use crate::session::{read_body, with_body};
use crate::{Error, Result};
