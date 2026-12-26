// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops2::offset::*;
pub use ::solidcore_ops4::offset::*;
pub use ::solidcore_ops6::offset::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::error::offset::OffsetFailure;
use solidcore::error::{ErrorKind, Reason};
use solidcore::geom::attribute::{ids, Attribute, Behavior};
use solidcore::offset::construction::extract::ConstructionOptions;
use solidcore::offset::construction::extract_sheet::construct_offset_sheet;
use solidcore::offset::construction::mitres::sheet_meets_sharply;
use solidcore::offset::draft::{draft_surfaces, Draft, DraftRefusal};
use solidcore::offset::offset_executive::by_shell::{offset_by_shell, shell_by_shell};
use solidcore::offset::offset_executive::closed_thicken::{
    orient_closed_sheet_outward, thicken_closed_symmetric,
};
use solidcore::offset::offset_executive::p1::certified_offset_surface_with_joints;
use solidcore::offset::offset_executive::p2::{
    inset_cutting_necks, local_operation_simple, offset_brep_simple, shell_brep_simple,
    OffsetOptions, ShellOptions,
};
use solidcore::offset::offset_executive::past_axis::torus_grown_past_its_hole;
use solidcore::offset::offset_executive::tube_pinch::offset_with_pinched_rims;
use solidcore::offset::offset_faces::{OffsetFacesExecutive, OffsetFacesRefusal};
use solidcore::offset::thin_features::shell_brep_with_walls;
use solidcore::offset::wall_room::{
    face_offset_room_of_proved, shell_wall_room, shell_wall_room_of_proved, WallRoom,
};
use solidcore::surface::surface::{Surface, SurfaceKind};
use solidcore::topology::brep::local_events::{
    classify_planar, Decision, EventKind as LocalKind, EventReport,
    Unclassified as LocalUnclassified,
};
use solidcore::topology::brep::local_operation::{transformed_face_surface, FaceMotion};
use solidcore::topology::brep::p2::is_manifold_solid;
use solidcore::topology::brep::sheet::turn_over_sheet;
use solidcore::{Brep, EntityRef, FaceId, Kernel, SolidError, Vec3};

use crate::body::{finish_closed, finish_proved, finish_under, Body, Contract, Expect, Proof};
use crate::error::status as kernel_status;
use crate::order::{self, Order};
use crate::session::{read_body, with_body, with_body_proof};
use crate::{Error, OffsetRefusal, RecordEntity, Result, Unsoundness};

use solidcore::offset::draft::drafted_through;
pub use surface::offset_surface;

#[cfg(test)]
pub mod tests;
