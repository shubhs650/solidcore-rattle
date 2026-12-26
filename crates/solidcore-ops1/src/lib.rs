// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The modelling operations applications built on solidcore call: each a sequence of kernel calls, converting through solidcore-convert, computing no geometry of its own. Part 1 of 6, mostly `error` and `blend`.
//!
//! A part of `solidcore-ops`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]


pub mod axial_section;
pub mod bead;
pub mod blend;
pub mod body;
pub mod bspline;
pub mod cancel;
pub mod check;
pub mod cone_plug;
pub mod conic_projection;
pub mod constraint;
pub mod curve;
pub mod curve_fit;
pub mod curve_sweep;
pub mod cylinder_circle;
pub mod cylinder_wall;
pub mod datum;
pub mod develop;
pub mod dome;
pub mod dxf;
pub mod emboss;
pub mod endpoint_incidence;
pub mod error;
pub mod eval_curve;
pub mod eval_surface;
pub mod extend;
pub mod extended_levels;
pub mod face_surface;
pub mod faceted_exchange;
pub mod facing_trough;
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
pub mod hlr;
pub mod label;
pub mod line_split;
pub mod lines;
pub mod lump;
pub mod measure;
pub mod mesh_edit;
pub mod mesh_fit;
pub mod mid_joint;
pub mod network;
pub mod order;
pub mod ordered_solve;
pub mod outline;
pub mod parameter_line;
pub mod path_plane;
pub mod pcurve;
pub mod prism;
pub mod profile;
pub mod provenance;
pub mod pull_side;
pub mod query;
pub mod rational_rim;
/// The log of the construction paths each blend tries (feature `attempts`; off, nothing).
pub(crate) use solidcore::attempts;
#[doc(hidden)]
pub(crate) use solidcore::eval::ray_spline;
#[doc(hidden)]
pub(crate) use solidcore::eval::ray_tensor;
/// The controls of a cage made symmetric, on the record's points.
pub(crate) use solidcore::form_symmetry;
pub mod record_check;
pub mod revolve_plane;
pub mod ruled_strip;
pub mod session;
pub mod sketch_arc;
pub mod spline_projection;
pub mod spline_space;
pub mod split;
pub mod step_assembly;
pub mod surface_cvs;
pub mod surface_intersection;
pub mod sweep;
pub mod swept_volume;
pub mod tangent;
pub mod threads;
pub mod vertex_chamfer;
pub mod vertex_meet;
pub(crate) use blend::fit_step;
pub(crate) use blend::largest_that_fits;
pub(crate) use blend::FitRefusal;
pub(crate) use blend::FitSearch;
pub(crate) use blend::RoundSection;
pub(crate) use blend::FIT_CANDIDATES;
pub(crate) use body::backward_sheet_faces;
pub use error::Error;
pub(crate) use error::ErrorClass;
pub(crate) use error::FailureCode;
pub use error::FitKind;
pub use error::OffsetRefusal;
pub use error::OpenLoop;
pub use error::RecordEntity;
pub use error::Result;
pub use error::RoomReason;
pub(crate) use error::SolidTest;
pub use error::Unblendable;
pub use error::Unsoundness;
pub(crate) use order::Order;
pub(crate) use solidcore::mesh_reduce::ReducedMesh;
pub use step_assembly::placed_bodies;
pub use step_assembly::PlacedBody;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
}
