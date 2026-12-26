// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The modelling operations applications built on solidcore call: each a sequence of kernel calls, converting through solidcore-convert, computing no geometry of its own. Part 5 of 6, mostly `blend` and `heal`.
//!
//! A part of `solidcore-ops`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_ops4::*;

pub mod blend;
pub mod emboss;
pub mod heal;
/// The log of the construction paths each blend tries (feature `attempts`; off, nothing).
pub use solidcore::attempts;
#[doc(hidden)]
pub use solidcore::eval::ray_spline;
#[doc(hidden)]
pub use solidcore::eval::ray_tensor;
/// The controls of a cage made symmetric, on the record's points.
pub use solidcore::form_symmetry;

pub use blend::band_room;
pub use blend::blend;
pub use blend::blend_ordered;
pub use blend::blend_ordered_with_turns;
pub use blend::blend_with;
pub use blend::blend_with_turns;
pub use blend::carried_faces;
pub use blend::carried_faces_ordered;
pub use blend::carried_loop_ordered;
pub use blend::chamfer_first_faces_ordered;
pub use blend::chamfer_sides;
pub use blend::chamfer_sides_facing;
pub use blend::chamfer_sides_facing_each;
pub use blend::chamfer_sides_facing_with;
pub use blend::chamfer_sides_ordered;
pub use blend::chamfer_sides_ordered_with;
pub use blend::chamfer_sides_with;
pub use blend::edge_faces_along;
pub use blend::edge_faces_along_ordered;
pub use blend::edges_kept;
pub use blend::edges_share_wedge;
pub use blend::fill_past_rim_ordered;
pub use blend::fillet_variable;
pub use blend::fillet_variable_chain_from;
pub use blend::fillet_variable_chain_from_section;
pub use blend::fillet_variable_from;
pub use blend::fillet_variable_from_section;
pub use blend::fillet_variable_from_with;
pub use blend::fillet_variable_ordered;
pub use blend::fillet_variable_ordered_with;
pub use blend::fillet_variable_with;
pub use blend::fit_step;
pub use blend::largest_that_fits;
pub use blend::plane_face_survives;
pub use blend::rolled_off_other_face;
pub use blend::tangent_chain;
pub use blend::tangent_chain_with;
pub use blend::with_estimated_sizes;
pub use blend::with_voids_kept;
pub use blend::BandRoom;
pub use blend::Blend;
pub use blend::BlendOptions;
pub use blend::Blended;
pub use blend::CarriedFace;
pub use blend::CarriedLoop;
pub use blend::ChamferCorner;
pub use blend::ChamferSecond;
pub use blend::Corners;
pub use blend::EdgeOverflow;
pub use blend::EdgeTurn;
pub use blend::EndRoom;
pub use blend::FillPastRim;
pub use blend::FitRefusal;
pub use blend::FitSearch;
pub use blend::Hole;
pub use blend::HoleEdge;
pub use blend::RimBound;
pub use blend::Room;
pub use blend::RoundSection;
pub use blend::SetBack;
pub use blend::Turn;
pub use blend::FIT_CANDIDATES;
pub use blend::{chamfers_as_before, ChamfersAsBeforeScope};
pub use body::backward_sheet_faces;
pub use body::make_box;
pub use body::make_cone;
pub use body::make_cylinder;
pub use body::make_point;
pub use body::make_sphere;
pub use body::make_torus;
pub use body::make_wedge;
pub use body::make_wire;
pub use body::Body;
pub use body::Contract;
pub use body::TurnedOver;
pub use boolean::BooleanOp;
pub use check::CheckLevel;
pub use check::CheckReport;
pub use contact::bodies_touch_along_line;
pub use contact::flush_contact_points;
pub use contact::Gap;
pub use error::Error;
pub use error::ErrorClass;
pub use error::FailureCode;
pub use error::FitKind;
pub use error::OffsetRefusal;
pub use error::OpenLoop;
pub use error::RecordEntity;
pub use error::Result;
pub use error::RoomReason;
pub use error::SolidTest;
pub use error::Unblendable;
pub use error::Unsoundness;
pub use faceted::faceted_volume;
pub use foot_blend::foot_blend_body;
pub use measure::centroid_and_mean_radius;
pub use measure::distance_across_surface;
pub use measure::nearer_line_meeting;
pub use measure::point_along_line;
pub use measure::point_displacement;
pub use measure::point_distance;
pub use measure::points_meet;
pub use measure::unit_direction;
pub use measure::ClassifiedPoint;
pub use measure::Distance;
pub use measure::EdgeBox;
pub use measure::EdgeCurve;
pub use measure::EdgePoint;
pub use measure::EdgeRayPoint;
pub use measure::FaceCentroid;
pub use measure::FaceIn;
pub use measure::FaceRayHit;
pub use measure::GapSample;
pub use measure::MassPropertiesEstimate;
pub use measure::MaterialSides;
pub use measure::MembersClosest;
pub use measure::Normal;
pub use measure::PointClass;
pub use measure::PointLocation;
pub use measure::PointNormalFace;
pub use measure::PointSetSummary;
pub use measure::RayEntity;
pub use measure::RayHit;
pub use measure::RimCircle;
pub use measure::SquareFaceLevel;
pub use measure::EDGE_POINTS_MAX;
pub use offset::draft;
pub use offset::offset_faces;
pub use offset::offset_sheet;
pub use offset::shell;
pub use offset::thicken;
pub use offset::thicken_closed;
pub use order::Order;
pub use solidcore::mesh_reduce::ReducedMesh;
pub use step_assembly::placed_bodies;
pub use step_assembly::PlacedBody;
pub use tangent::ChainAngles;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_ops4::methods::*;
}
