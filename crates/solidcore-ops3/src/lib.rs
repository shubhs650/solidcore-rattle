// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The modelling operations applications built on solidcore call: each a sequence of kernel calls, converting through solidcore-convert, computing no geometry of its own. Part 3 of 6, mostly `sweep` and `prism`.
//!
//! A part of `solidcore-ops`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_ops2::*;

pub mod affine;
pub mod blend;
pub mod body;
pub mod boolean;
pub mod cap;
pub mod cone_gap;
pub mod curve_gap;
pub mod curve_knots;
pub mod develop;
pub mod error;
pub mod fit_projection;
pub mod mesh_fit;
pub mod mid_joint;
pub mod mid_sheet;
pub mod offset_wall;
pub mod pick;
pub mod prism;
/// The log of the construction paths each blend tries (feature `attempts`; off, nothing).
pub use solidcore::attempts;
#[doc(hidden)]
pub use solidcore::eval::ray_spline;
#[doc(hidden)]
pub use solidcore::eval::ray_tensor;
/// The controls of a cage made symmetric, on the record's points.
pub use solidcore::form_symmetry;
pub mod spline;
pub mod surface;
pub mod sweep;
pub mod tangent;

pub use blend::band_room;
pub use blend::fit_step;
pub use blend::largest_that_fits;
pub use blend::BandRoom;
pub use blend::EndRoom;
pub use blend::FitRefusal;
pub use blend::FitSearch;
pub use blend::Room;
pub use blend::RoundSection;
pub use blend::FIT_CANDIDATES;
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
pub use order::Order;
pub use solidcore::mesh_reduce::ReducedMesh;
pub use step_assembly::placed_bodies;
pub use step_assembly::PlacedBody;
pub use tangent::ChainAngles;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_ops2::methods::*;
    pub use crate::curve_gap::BodyInOps3;
}
