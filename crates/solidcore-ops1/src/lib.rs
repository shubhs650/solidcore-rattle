// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The modelling operations applications built on solidcore call: each a sequence of kernel calls, converting through solidcore-convert, computing no geometry of its own. Part 1 of 2, mostly `measure` and `sweep`.
//!
//! A part of `solidcore-ops`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]


pub mod affine;
pub mod axial_section;
pub mod bead;
pub mod blend;
pub mod blend_definition;
pub mod body;
pub mod boolean;
pub mod bspline;
pub mod cancel;
pub mod cap;
pub mod check;
pub mod cone_gap;
pub mod cone_plug;
pub mod conic_projection;
pub mod constraint;
pub mod contact;
pub mod continuity;
pub mod curve;
pub mod curve_fit;
pub mod curve_gap;
pub mod curve_knots;
pub mod curve_plane;
pub mod curve_sweep;
pub mod cylinder_circle;
pub mod cylinder_wall;
pub mod datum;
pub mod develop;
pub mod dome;
pub mod dxf;
pub mod edge_contacts;
pub mod emboss;
pub mod endpoint_incidence;
pub mod error;
pub mod eval_curve;
pub mod eval_surface;
pub mod extend;
pub mod extended_levels;
pub mod face_pair;
pub mod face_surface;
pub mod faceted;
pub mod faceted_exchange;
pub mod facing_trough;
pub mod file;
pub mod fit_projection;
pub mod footprint;
pub mod form_cage;
pub mod form_clearance;
pub mod form_curves;
pub mod form_fill;
pub mod form_guide_curves;
pub mod form_match;
pub mod form_pipe;
pub mod form_subdivision;
pub mod form_surface_replace;
pub mod form_transform;
pub mod forms_view_queries;
pub mod fuel;
pub mod gap_wedge;
pub mod history;
pub mod hlr;
pub mod label;
pub mod like_features;
pub mod line_split;
pub mod lines;
pub mod lump;
pub mod measure;
pub mod mesh_edit;
pub mod mesh_fit;
pub mod mid_joint;
pub mod mid_sheet;
pub mod network;
pub mod offset;
pub mod offset_wall;
pub mod order;
pub mod ordered_solve;
pub mod outline;
pub mod parameter_line;
pub mod path_plane;
pub mod pcurve;
pub mod pick;
pub mod prism;
pub mod probe;
pub mod profile;
pub mod provenance;
pub mod pull_side;
pub mod query;
pub mod rational_rim;
/// The log of the construction paths each blend tries (feature `attempts`; off, nothing).
pub use solidcore::attempts;
#[doc(hidden)]
pub use solidcore::eval::ray_spline;
#[doc(hidden)]
pub use solidcore::eval::ray_tensor;
/// The controls of a cage made symmetric, on the record's points.
pub use solidcore::form_symmetry;
pub mod record_check;
pub mod revolve_plane;
pub mod round_end;
pub mod ruled_strip;
pub mod section_corners;
pub mod session;
pub mod sketch_arc;
pub mod spline;
pub mod spline_projection;
pub mod spline_space;
pub mod split;
pub mod step_assembly;
pub mod stitch;
pub mod surface;
pub mod surface_cvs;
pub mod surface_intersection;
pub mod sweep;
pub mod swept_volume;
pub mod tangent;
pub mod threads;
pub mod trim;
pub mod vertex_chamfer;
pub mod vertex_meet;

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
pub use faceted::faceted_volume;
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

/// Reduce a mesh under the current cooperative cancellation context.
pub fn reduce_mesh(
    positions: &[[f64; 3]],
    indices: &[u32],
    corner_normals: Option<&[[f64; 3]]>,
    target_triangles: usize,
) -> Result<ReducedMesh> {
    solidcore::mesh_reduce::reduce_mesh_normalized_outward_with_cancel(
        positions,
        indices,
        corner_normals,
        target_triangles,
        cancel::is_cancelled,
    )
    .map_err(error::status)
}

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
}
