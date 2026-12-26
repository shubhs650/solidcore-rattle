// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! # solidcore-ops
//!
//! The modelling operations applications built on solidcore call: each a sequence of kernel
//! calls, with the record converted through `solidcore-convert` (docs/layers.md). Ops chooses
//! (entities, parameters, defaults), sequences kernel calls, converts, and compares the numbers
//! the kernel returns with tolerances. It computes no geometric quantity of its own: no square
//! root, trigonometry, product, normalising or solve (clippy `disallowed-methods`, this crate's
//! `clippy.toml`). Arithmetic operators cannot be banned by clippy: review is the guard.
//!
//! What every family shares:
//! - [`session`]: the one process kernel, the fixes the application names, the panic guard, the
//!   call running now and the failure callback;
//! - [`cancel`]: stopping the calls of work nobody waits for any more ([`Error::Cancelled`]);
//! - [`fuel`]: a deterministic work budget per call, so a call going nowhere stops early
//!   ([`Error::OutOfFuel`]);
//! - [`Error`]: why an operation failed, as data (the application words it);
//! - [`Body`]: a kernel body, with primitives, copy and transform, counts and volume, `.smb`
//!   bytes ([`file`]) and the validity check ([`check`]), and the record both ways
//!   ([`Body::from_record`], [`Body::to_record`]) with the [`Order`] that takes record indices to
//!   the kernel's entities;
//! - `finish`: the result contract, from what the input was (crate-internal: the families use it);
//! - [`provenance`]: the hook an application's construction history rides on.
//! - [`affine`]: the maps a body or a curve is moved by, from an application's numbers.
//!
//! The families: [`measure`] (mass properties, area, box, point class, gap samples, the picks'
//! distances and normals), [`contact`] (whether bodies meet, their boundary distance),
//! [`pick`] (the edge or vertex nearest a point), [`boolean`], [`stitch`], [`prism`] (planar
//! region booleans and extrusion, prism sections),
//! [`cell_grid`] (the cells of a grid over a profile), [`profile`] (line families clipped to a
//! region), [`lines`] (where two lines come closest, where a line crosses a plane),
//! [`shaft_spline`] (the outlines of a splined shaft and its hub from plain numbers).
//!
//! Operations change the body they are given, as the kernel does. An application that keeps
//! its input copies it first ([`Body::copy`]).
#![forbid(unsafe_code)]
#![deny(clippy::disallowed_methods)]
#![cfg_attr(not(test), deny(clippy::float_arithmetic))]
#![allow(unused_imports)]

pub use ::solidcore_ops6::*;

#[cfg(any(test, feature = "test-support"))]
pub mod affine;
#[cfg(any(test, feature = "test-support"))]
pub mod axial_section;
#[cfg(any(test, feature = "test-support"))]
pub mod bead;
#[cfg(any(test, feature = "test-support"))]
pub mod blend;
#[cfg(any(test, feature = "test-support"))]
pub mod body;
#[cfg(any(test, feature = "test-support"))]
pub mod boolean;
#[cfg(any(test, feature = "test-support"))]
pub mod bspline;
#[cfg(any(test, feature = "test-support"))]
pub mod cancel;
#[cfg(any(test, feature = "test-support"))]
pub mod cap;
#[cfg(any(test, feature = "test-support"))]
pub mod conic_projection;
#[cfg(any(test, feature = "test-support"))]
pub mod contact;
#[cfg(any(test, feature = "test-support"))]
pub mod continuity;
#[cfg(any(test, feature = "test-support"))]
pub mod curve;
#[cfg(any(test, feature = "test-support"))]
pub mod curve_fit;
#[cfg(any(test, feature = "test-support"))]
pub mod curve_knots;
#[cfg(any(test, feature = "test-support"))]
pub mod curve_plane;
#[cfg(any(test, feature = "test-support"))]
pub mod cylinder_wall;
#[cfg(any(test, feature = "test-support"))]
pub mod datum;
#[cfg(any(test, feature = "test-support"))]
pub mod develop;
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
pub mod dome_tests;
#[cfg(any(test, feature = "test-support"))]
pub mod edge_contacts;
#[cfg(any(test, feature = "test-support"))]
pub mod error;
#[cfg(any(test, feature = "test-support"))]
pub mod eval_surface;
#[cfg(any(test, feature = "test-support"))]
pub mod extend;
#[cfg(any(test, feature = "test-support"))]
pub mod face_pair;
#[cfg(any(test, feature = "test-support"))]
pub mod faceted;
#[cfg(any(test, feature = "test-support"))]
pub mod faceted_exchange;
#[cfg(any(test, feature = "test-support"))]
pub mod foot_blend;
#[cfg(any(test, feature = "test-support"))]
pub mod form_clearance;
#[cfg(any(test, feature = "test-support"))]
pub mod form_pipe;
#[cfg(any(test, feature = "test-support"))]
pub mod forms_view_queries;
#[cfg(any(test, feature = "test-support"))]
pub mod fuel;
#[cfg(any(test, feature = "test-support"))]
pub mod heal;
#[cfg(any(test, feature = "test-support"))]
pub mod hlr;
#[cfg(any(test, feature = "test-support"))]
pub mod joint_offset;
#[cfg(any(test, feature = "test-support"))]
pub mod like_features;
#[cfg(any(test, feature = "test-support"))]
pub mod lump;
#[cfg(any(test, feature = "test-support"))]
pub mod measure;
#[cfg(any(test, feature = "test-support"))]
pub mod mesh_fit;
#[cfg(any(test, feature = "test-support"))]
pub mod mid_joint;
#[cfg(any(test, feature = "test-support"))]
pub mod mid_sheet;
#[cfg(any(test, feature = "test-support"))]
pub mod net_sheet;
#[cfg(any(test, feature = "test-support"))]
pub mod network;
#[cfg(any(test, feature = "test-support"))]
pub mod offset;
#[cfg(any(test, feature = "test-support"))]
pub mod pick;
#[cfg(any(test, feature = "test-support"))]
pub mod prism;
#[cfg(any(test, feature = "test-support"))]
pub mod profile;
#[cfg(any(test, feature = "test-support"))]
pub mod query;
#[cfg(any(test, feature = "test-support"))]
pub mod rational_rim;
/// The log of the construction paths each blend tries (feature `attempts`; off, nothing).
pub use solidcore::attempts;
#[doc(hidden)]
pub use solidcore::eval::ray_spline;
#[doc(hidden)]
pub use solidcore::eval::ray_tensor;
/// The controls of a cage made symmetric, on the record's points.
pub use solidcore::form_symmetry;
#[cfg(any(test, feature = "test-support"))]
pub mod ruled_strip;
#[cfg(any(test, feature = "test-support"))]
pub mod seam_ends;
#[cfg(any(test, feature = "test-support"))]
pub mod session;
#[cfg(any(test, feature = "test-support"))]
pub mod sketch_arc;
#[cfg(any(test, feature = "test-support"))]
pub mod spline;
#[cfg(any(test, feature = "test-support"))]
pub mod spline_projection;
#[cfg(any(test, feature = "test-support"))]
pub mod split;
#[cfg(any(test, feature = "test-support"))]
pub mod step_assembly;
#[cfg(any(test, feature = "test-support"))]
pub mod stitch;
#[cfg(any(test, feature = "test-support"))]
pub mod stop;
#[cfg(any(test, feature = "test-support"))]
pub mod surface;
#[cfg(any(test, feature = "test-support"))]
pub mod surface_cvs;
#[cfg(any(test, feature = "test-support"))]
pub mod sweep;
#[cfg(any(test, feature = "test-support"))]
pub mod tangent;
#[cfg(any(test, feature = "test-support"))]
pub mod threads;
#[cfg(any(test, feature = "test-support"))]
pub mod untrim;
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
pub mod wall_scan_tests;

pub use blend::band_room;
pub use blend::blend;
pub use blend::blend_ordered;
pub use blend::blend_ordered_with_turns;
pub use blend::blend_with;
pub use blend::blend_with_turns;
pub use blend::carried_faces;
pub use blend::carried_faces_ordered;
pub use blend::carried_loop_ordered;
pub use blend::carry_on;
pub use blend::carry_on_loop;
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
pub use blend::fill_past_rim;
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
pub use blend::Carried;
pub use blend::CarriedFace;
pub use blend::CarriedLoop;
pub use blend::CarryOnBool;
pub use blend::CarryOnOps;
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
pub use blend::StepCause;
pub use blend::StepFailure;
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
pub use offset::offset_surface;
pub use offset::shell;
pub use offset::thicken;
pub use offset::thicken_closed;
pub use order::Order;
pub use solidcore::mesh_reduce::ReducedMesh;
pub use step_assembly::placed_bodies;
pub use step_assembly::PlacedBody;
pub use tangent::ChainAngles;

#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
pub mod ball_corner_tests;
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
pub mod noisy_round_tests;
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
pub mod test_corpus;
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
pub mod tests;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_ops6::methods::*;
}
