// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::{HashMap, HashSet};

use solidcore::blend::blend_corner::crossing_ends::{plan as crossing_end_plan, CrossingEndPlan};
use solidcore::blend::blend_corner::mixed_saddle::{
    curved_rim_plan, mixed_saddle_plan, MixedSaddlePlan,
};
use solidcore::blend::blend_corner::rollover::{
    chain_off_seams, concave_chain, concave_chain_ends, has_end_arc, is_concave_chain,
    notch_chain_rolls_over, RollOver, RollOverKind,
};
use solidcore::blend::blend_corner::separate_ends::{
    plan as separate_end_plan, SectionKind, SeparateEndPlan,
};
use solidcore::blend::blend_corner::{BlendCornerEvent, TurnChoice};
use solidcore::blend::blend_refusal::{
    chain_continuation, chains_among, law_corner_where_it_closes, swallowed_tangent_bridges,
    BlendRefusal, NotBlendable, SetbackTooShortWhy,
};
use solidcore::blend::chain_seams::{
    seam_turns_for_open_round, seam_turns_off_chain, seams_back, sphere_seam_turns_off_chain,
    sphere_seam_turns_off_corners, turn_seams, TurnedSeam,
};
use solidcore::blend::chamfer_side::{
    faces_along, sides_kept_along_chains, sides_kept_along_chains_tied, wedge_at_middle,
};
use solidcore::blend::contact_crossings::{may_cross_seams, split_at_contact_crossings};
use solidcore::blend::definition_check::{BlendFaceKind, BlendFaceLog, MadeBlendFace};
use solidcore::blend::fillet_executive::p3::{
    ErrorInfo, FitKind as KernelFit, FitSize as KernelFitSize, NoRoomReason,
};
use solidcore::blend::fillet_executive::session::{
    runs_on_across_seams, FilletObject, FilletSession, BAND_CHAIN_TANGENCY,
};
use solidcore::blend::fillet_executive::FilletLaw;
use solidcore::blend::fillet_geom::p1::{FilletCornerType, FilletErrorType};
pub use solidcore::blend::fillet_law::RoundSection;
use solidcore::blend::fillet_section::section::GN_THUMBWEIGHT_EQUAL_AREA;
use solidcore::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use solidcore::blend::fillet_solver::p5::is_concave_edge;
use solidcore::blend::fit_search::candidate_under;
use solidcore::blend::pinched_wall::{
    plan as pinched_wall_plan, plan_run_on as run_on_step_plan, PinchedWall,
};
use solidcore::blend::round_room::rounds_cross;
use solidcore::blend::rounds_run_into::rounds_run_into;
use solidcore::blend::seam_pieces::{
    chain_off_short_seam_pieces, short_seam_piece_faces, swept_walls, with_swept_walls, PieceLength,
};
use solidcore::blend::touching_faces::{plan as touching_plan, round_face, TouchingRound};
use solidcore::error::blend::BlendFailure;
use solidcore::geom::attribute::{ids, Attribute, AttributeHandle, AttributeHandlers, Behavior};
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::query::api_queries::point_distance;
use solidcore::query::edge::edge_faces;
use solidcore::surface::procedural_blend::chamfer::ChamferSize;
use solidcore::surface::procedural_blend::convert::{definition_surface_afresh, face_definition};
use solidcore::topology::brep::p2::{is_manifold_solid, ArenaNotifyState};
use solidcore::topology::brep::p3::{brep_copy, brep_copy_mapped, delete_face, DeleteFaceOptions};
use solidcore::topology::brep::p5::{stitch_and_orient, StitchAndOrientOptions};
use solidcore::topology::brep::seam_turn::{join_across_seam, swept_ruling_split};
use solidcore::topology::edgeuse::p1 as eu1;
use solidcore::topology::face::p2::outer_faceuse;
use solidcore::topology::face::p4 as face4;
use solidcore::topology::topology_traverser::Marks;
use solidcore::topology::Snapshot;
use solidcore::topology::{edge, vertex, EdgeId, FaceId, VertexId};
use solidcore::{Brep, EntityRef, Kernel, SolidError, Vec3};

use crate::body::{
    finish, finish_under, judged_between_calls, Body, Contract, Expect, FinishJudge, Proof,
};
use crate::error::{reads_alike, status};
use crate::session::{answer, measure_body, read_body, with_body};
use crate::tangent::Chain;
use crate::{Error, FitKind, Result, RoomReason, Unblendable};
pub mod band_features;
pub mod exact_round;
pub mod room;
pub use band_features::BandFeatureKind;
pub use room::{band_room, BandRoom, EndRoom, Room};
pub use solidcore::blend::fit_search::{
    fit_step, largest_that_fits, FitRefusal, FitSearch, FIT_CANDIDATES,
};

/// The parameter half way between `lo` and `hi`: the sample position ops chooses.
#[allow(
    clippy::float_arithmetic,
    reason = "a sample parameter ops chooses, not a geometric quantity (docs/layers.md)"
)]
pub fn middle(lo: f64, hi: f64) -> f64 {
    0.5 * (lo + hi)
}

/// A kernel error as ops' blend failure, for a caller that runs the kernel's blend itself: a
/// failure the kernel states in words where it replaced a bare status (its `BlendFailure`), as
/// [`Error::BlendFailed`] with its class, its status and the kernel's statement; a surface not
/// certified within its tolerance in its certificate's work budget as
/// [`Error::BlendNotCertified`], the refusal [`status`] gives it; `None` for any other error.
#[must_use]
pub fn failure(e: &SolidError) -> Option<Error> {
    let b = e.blend_failure().filter(|b| b.replaces_upstream_status())?;
    if let BlendFailure::NotCertified { halvings, stations } = *b {
        return Some(Error::BlendNotCertified { halvings, stations });
    }
    Some(Error::BlendFailed {
        class: b.class(),
        status: e.sm_status().unwrap_or(solidcore::error::SM_ERR),
        phrase: b.to_string(),
    })
}
