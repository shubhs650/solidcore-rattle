// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The modelling operations applications built on solidcore call: each a sequence of kernel calls, converting through solidcore-convert, computing no geometry of its own. Part 2 of 6, mostly `measure` and `body`.
//!
//! A part of `solidcore-ops`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub(crate) use ::solidcore_ops1::*;

pub mod affine;
pub(crate) mod axial_section {
    pub(crate) use ::solidcore_ops1::axial_section::*;
    pub(crate) use solidcore::geom::axial_section::AxisSpread;
}
pub(crate) mod bead {
    pub(crate) use ::solidcore_ops1::bead::*;
    pub(crate) use solidcore::blend::weld_bead::OutsideCorner;
    pub(crate) use solidcore::blend::weld_bead::OutsideCorners;
    pub(crate) use solidcore::blend::weld_bead::BeadStop;
    pub(crate) use solidcore::blend::weld_bead::BeadStretch;
    pub(crate) use solidcore::blend::weld_bead::StopCause;
}
pub mod blend;
pub mod blend_definition;
pub mod body;
pub(crate) mod bspline {
    pub(crate) use ::solidcore_ops1::bspline::*;
    pub(crate) use solidcore::eval::plan::MAX_SPLINE_DEGREE;
    pub(crate) use solidcore::eval::plan::MAX_EVAL_KNOTS;
    pub(crate) use solidcore::eval::plan::MAX_EVAL_POINTS;
    pub(crate) use solidcore::eval::plan::EvalCurve;
    pub(crate) use solidcore::eval::plan::EvalSurface;
    pub(crate) use solidcore::eval::plan::span_of;
    pub(crate) use solidcore::eval::plan::basis_ders;
    pub(crate) mod basis {
        pub(crate) use ::solidcore_ops1::bspline::basis::*;
        pub(crate) use solidcore::eval::plan::basis::Side;
        pub(crate) use solidcore::eval::plan::basis::local_basis;
        pub(crate) use solidcore::eval::plan::basis::local_basis_array;
        pub(crate) use solidcore::eval::plan::basis::basis_derivatives;
        pub(crate) use solidcore::eval::plan::basis::binomial;
    }
    pub(crate) mod partials {
        pub(crate) use ::solidcore_ops1::bspline::partials::*;
        pub(crate) use solidcore::eval::plan::partials::MAX_PARTIAL_ORDER;
        pub(crate) use solidcore::eval::plan::partials::Partials;
        pub(crate) use solidcore::eval::plan::partials::orders;
        pub(crate) use solidcore::eval::plan::partials::tabulate;
        pub(crate) use solidcore::eval::plan::partials::trig_derivative;
    }
    pub(crate) mod uv {
        pub(crate) use ::solidcore_ops1::bspline::uv::*;
        pub(crate) use solidcore::eval::plan::uv::Domain;
        pub(crate) use solidcore::eval::plan::uv::domain;
        pub(crate) use solidcore::eval::plan::uv::closed;
        pub(crate) use solidcore::eval::plan::uv::closed_curve;
        pub(crate) use solidcore::eval::plan::uv::Starts;
        pub(crate) use solidcore::eval::plan::uv::project;
        pub(crate) use solidcore::eval::plan::uv::project_with;
        pub(crate) use solidcore::eval::plan::uv::unwrap;
        pub(crate) use solidcore::eval::plan::uv::collapsed;
    }
}
pub(crate) mod cancel {
    pub(crate) use ::solidcore_ops1::cancel::*;
    pub(crate) use solidcore::kernel::CancelToken;
}
pub mod check;
pub(crate) mod constraint {
    pub(crate) use ::solidcore_ops1::constraint::*;
    pub(crate) use solidcore::eval::constraint::circumcenter;
    pub(crate) use solidcore::eval::constraint::circumradius;
    pub(crate) use solidcore::eval::constraint::plane_angle;
    pub(crate) use solidcore::eval::constraint::plane_angle_residual;
    pub(crate) use solidcore::eval::constraint::plane_distance;
    pub(crate) use solidcore::eval::constraint::plane_reversed;
    pub(crate) use solidcore::eval::constraint::size;
    pub(crate) use solidcore::eval::constraint::unit;
    pub(crate) use solidcore::eval::constraint::weight;
    pub(crate) use solidcore::eval::constraint::Dual;
    pub(crate) use solidcore::eval::constraint::NoCorner;
    pub(crate) use solidcore::eval::constraint::Num;
    pub(crate) use solidcore::eval::constraint::N;
    pub(crate) use solidcore::eval::constraint::V;
}
pub mod contact;
pub mod continuity;
pub mod curve;
pub mod curve_fit;
pub mod curve_plane;
pub(crate) mod curve_sweep {
    pub(crate) use ::solidcore_ops1::curve_sweep::*;
    pub(crate) use solidcore::geom::curve_sweep::SweepRefusal;
    pub(crate) use solidcore::geom::curve_sweep::ALONG_FACE;
}
pub(crate) mod cylinder_wall {
    pub(crate) use ::solidcore_ops1::cylinder_wall::*;
    pub(crate) use solidcore::surface::cylinder_wall::WallFrame;
}
pub mod datum;
pub mod develop;
pub(crate) mod dome {
    pub(crate) use ::solidcore_ops1::dome::*;
    pub(crate) use solidcore::error::dome::DomeRefusal;
    pub(crate) use solidcore::error::dome::DomeShape;
}
pub(crate) mod dxf {
    pub(crate) use ::solidcore_ops1::dxf::*;
    pub(crate) mod export {
        pub(crate) use ::solidcore_ops1::dxf::export::*;
        pub(crate) use solidcore::prism::arc_conversion::arc_fields_finite;
        pub(crate) use solidcore::prism::arc_conversion::distinct_degrees;
        pub(crate) use solidcore::prism::arc_conversion::finite_degrees;
        pub(crate) use solidcore::prism::arc_conversion::finite_span;
        pub(crate) use solidcore::prism::arc_conversion::PathRefusal;
        pub(crate) use solidcore::prism::arc_conversion::PathShape;
        pub(crate) use solidcore::prism::arc_conversion::PathStyle;
        pub(crate) use solidcore::prism::arc_conversion::ScalarEncoding;
        pub(crate) use solidcore::prism::arc_conversion::Vertex;
        pub(crate) use solidcore::prism::arc_conversion::MAX_PATH_ITEMS;
        pub(crate) use solidcore::prism::transform::scaled_positive;
    }
    pub(crate) mod import {
        pub(crate) use ::solidcore_ops1::dxf::import::*;
        pub(crate) use solidcore::prism::arc_conversion::finite_degrees;
        pub(crate) use solidcore::prism::arc_conversion::EllipseSupport;
        pub(crate) use solidcore::prism::transform::scale_value;
    }
}
pub mod edge_contacts;
pub(crate) mod error {
    pub(crate) use ::solidcore_ops1::error::*;
    pub(crate) use solidcore::error::dome::DomeRefusal;
    pub(crate) use solidcore::error::dome::DomeShape;
    pub(crate) use solidcore::error::ErrorClass;
    pub(crate) use solidcore::error::FailureCode;
    pub(crate) use solidcore::topology::brep::SolidTest;
}
pub(crate) mod eval_surface {
    pub(crate) use ::solidcore_ops1::eval_surface::*;
    pub(crate) use solidcore::eval::normal_section::SectionJet;
    pub(crate) use solidcore::eval::Domain;
    pub(crate) use solidcore::eval::EvalError;
    pub(crate) use solidcore::eval::MatchSide;
    pub(crate) use solidcore::eval::MatchSideError;
    pub(crate) use solidcore::eval::Starts;
    pub(crate) use solidcore::eval::MAX_PARTIAL_ORDER;
}
pub(crate) mod extend {
    pub(crate) use ::solidcore_ops1::extend::*;
    pub(crate) use solidcore::query::edge_turn::PastCorner;
    pub(crate) use solidcore::surface::extend::ExtendRefusal;
}
pub mod face_pair;
pub mod face_surface;
pub(crate) mod faceted_exchange {
    pub(crate) use ::solidcore_ops1::faceted_exchange::*;
    pub(crate) use solidcore::faceted_exchange::*;
}
pub mod file;
pub(crate) mod form_cage {
    pub(crate) use ::solidcore_ops1::form_cage::*;
    pub(crate) mod pull {
        pub(crate) use ::solidcore_ops1::form_cage::pull::*;
        pub(crate) use solidcore::form_cage::pull::Side;
        pub(crate) use solidcore::form_cage::pull::MAX_OFFSET;
    }
    pub(crate) use solidcore::form_cage::extrusion::Selection as ExtrusionSelection;
    pub(crate) use solidcore::form_cage::extrusion::Wall as ExtrusionWall;
    pub(crate) use solidcore::form_cage::projection::Projection;
    pub(crate) use solidcore::form_cage::smooth::SmoothLevel;
    pub(crate) use solidcore::form_cage::smooth::Smoothing;
    pub(crate) use solidcore::form_cage::Primitive;
    pub(crate) use solidcore::form_cage::MAX_FACES;
    pub(crate) use solidcore::form_cage::MAX_POINTS;
    pub(crate) use solidcore::geom::regularized_fit::solve as fit_displacements;
    pub(crate) use solidcore::geom::spline_interpolation::closed_curve as interpolate_closed_curve;
    pub(crate) use solidcore::geom::spline_interpolation::curve as interpolate_curve;
}
pub mod form_clearance;
pub(crate) mod form_curves {
    pub(crate) use ::solidcore_ops1::form_curves::*;
    pub(crate) use solidcore::form_curves::RimPhase;
}
pub(crate) mod form_fill {
    pub(crate) use ::solidcore_ops1::form_fill::*;
    pub(crate) mod quad_cap {
        pub(crate) use ::solidcore_ops1::form_fill::quad_cap::*;
        pub(crate) use solidcore::geom::form_fill::quad_cap::support;
        pub(crate) use solidcore::geom::form_fill::quad_cap::CapSupport;
        pub(crate) use solidcore::geom::form_fill::quad_cap::Piece;
        pub(crate) use solidcore::geom::form_fill::quad_cap::MAX_PIECES;
    }
    pub(crate) mod rechart {
        pub(crate) use ::solidcore_ops1::form_fill::rechart::*;
        pub(crate) use super::Tensor;
        pub(crate) use solidcore::geom::form_fill::rechart::chart::atlas_domains;
        pub(crate) use solidcore::geom::form_fill::rechart::chart::quarters;
        pub(crate) use solidcore::geom::form_fill::rechart::chart::rectangle;
        pub(crate) use solidcore::geom::form_fill::rechart::chart::restricted;
        pub(crate) use solidcore::geom::form_fill::rechart::chart::singular_corner;
        pub(crate) use solidcore::geom::form_fill::rechart::chart::trim;
        pub(crate) use solidcore::geom::form_fill::rechart::chart::Trim;
    }
    pub(crate) use solidcore::geom::form_fill::rechart::Tensor;
}
pub(crate) mod form_guide_curves {
    pub(crate) use ::solidcore_ops1::form_guide_curves::*;
    pub(crate) use solidcore::eval::form_guide_curves::bezier_pieces;
    pub(crate) use solidcore::eval::form_guide_curves::BezierPiece;
    pub(crate) use solidcore::eval::form_guide_curves::MAX_CONTROLS;
}
pub(crate) mod form_match {
    pub(crate) use ::solidcore_ops1::form_match::*;
    pub(crate) use solidcore::form_match::MirrorColumns;
    pub(crate) use solidcore::form_match::Station;
}
pub(crate) mod form_pipe {
    pub(crate) use ::solidcore_ops1::form_pipe::*;
    pub(crate) use solidcore::form_pipe::JOIN_TOLERANCE;
    pub(crate) use solidcore::form_pipe::MAX_PATHS;
    pub(crate) use solidcore::form_pipe::MAX_PATH_SAMPLES;
}
pub(crate) mod form_subdivision {
    pub(crate) use ::solidcore_ops1::form_subdivision::*;
    pub(crate) use solidcore::form_subdivision::regular_net;
    pub(crate) use solidcore::form_subdivision::step_faces;
    pub(crate) use solidcore::form_subdivision::StepEdge;
}
pub(crate) mod form_transform {
    pub(crate) use ::solidcore_ops1::form_transform::*;
    pub(crate) use solidcore::eval::form_transform::WeightError;
    pub(crate) use solidcore::eval::form_transform::MAX_WEIGHT_POINTS;
}
pub(crate) mod forms_view_queries {
    pub(crate) use ::solidcore_ops1::forms_view_queries::*;
    pub(crate) mod native_face {
        pub(crate) use ::solidcore_ops1::forms_view_queries::native_face::*;
        pub(crate) use solidcore::eval::forms_view_queries::native_face::contains;
        pub(crate) use solidcore::eval::forms_view_queries::native_face::project_hull;
        pub(crate) use solidcore::eval::forms_view_queries::native_face::segment_touches_box;
        pub(crate) use solidcore::eval::forms_view_queries::native_face::visibility_outside;
        pub(crate) use solidcore::eval::forms_view_queries::native_face::PreparedFace;
        pub(crate) use solidcore::eval::forms_view_queries::native_face::QueryError;
        pub(crate) use solidcore::eval::forms_view_queries::native_face::Region;
        pub(crate) use solidcore::eval::forms_view_queries::native_face::RegionBoundary;
        pub(crate) use solidcore::eval::forms_view_queries::native_face::CANCELLED;
        pub(crate) use solidcore::nurbs::math::CPoint as Control;
    }
    pub(crate) use solidcore::eval::forms_view_queries::Projection;
    pub(crate) use solidcore::eval::forms_view_queries::MAX_CURVES;
    pub(crate) use solidcore::eval::forms_view_queries::pixel_component;
    pub(crate) use solidcore::eval::forms_view_queries::pixel_distance;
    pub(crate) use solidcore::eval::forms_view_queries::pixel_segment_distance;
    pub(crate) use solidcore::eval::forms_view_queries::native_face::TrimPiece;
}
pub mod history;
pub(crate) mod hlr {
    pub(crate) use ::solidcore_ops1::hlr::*;
    pub(crate) use solidcore::hlr::EdgeKind;
    pub(crate) use solidcore::hlr::HlrError;
    pub(crate) use solidcore::hlr::Options;
    pub(crate) use solidcore::hlr::PrepareReport;
    pub(crate) use solidcore::hlr::Prepared;
    pub(crate) use solidcore::hlr::Serial;
    pub(crate) use solidcore::hlr::Source;
    pub(crate) use solidcore::hlr::Stats;
    pub(crate) use solidcore::hlr::Unsupported;
    pub(crate) use solidcore::hlr::Visibility;
    pub(crate) use solidcore::hlr::Workers;
    pub(crate) use solidcore::hlr::MAX_COORDINATE;
    pub(crate) use solidcore::hlr::MAX_ITEMS;
    pub(crate) use solidcore::hlr::MAX_THREADS;
    pub(crate) use solidcore::hlr::MAX_TRIM_SAMPLES;
}
pub mod measure;
pub(crate) mod mesh_edit {
    pub(crate) use ::solidcore_ops1::mesh_edit::*;
    pub(crate) use solidcore::geom::mesh_edit::crossing;
    pub(crate) use solidcore::geom::mesh_edit::mirror;
    pub(crate) use solidcore::geom::mesh_edit::snap_to_plane;
}
pub(crate) mod mesh_fit {
    pub(crate) use ::solidcore_ops1::mesh_fit::*;
    pub(crate) use solidcore::mesh_reconstruction::ReconstructionKind;
    pub(crate) use solidcore::mesh_reconstruction::FACE_ORDER_VERSION;
}
pub mod mid_joint;
pub mod mid_sheet;
pub(crate) mod network {
    pub(crate) use ::solidcore_ops1::network::*;
    pub(crate) use solidcore::nurbs::network::sources::SourceRefusal;
    pub(crate) use solidcore::nurbs::network::Continuity;
    pub(crate) use solidcore::nurbs::network::CurveId;
    pub(crate) use solidcore::nurbs::network::Family;
    pub(crate) use solidcore::nurbs::network::Fitted;
    pub(crate) use solidcore::nurbs::network::NetworkSides;
    pub(crate) use solidcore::nurbs::network::NetworkSurfaceRefusal;
    pub(crate) use solidcore::nurbs::network::MAX_STRENGTH;
    pub(crate) use solidcore::nurbs::network::MIN_STRENGTH;
}
pub mod offset;
pub mod offset_wall;
pub(crate) mod ordered_solve {
    pub(crate) use ::solidcore_ops1::ordered_solve::*;
    pub(crate) use solidcore::geom::ordered_solve::MAX_SHARED_UNKNOWNS;
}
pub(crate) mod path_plane {
    pub(crate) use ::solidcore_ops1::path_plane::*;
    pub(crate) use solidcore::query::path_plane::PathPlanePiece;
    pub(crate) use solidcore::query::path_plane::PieceFit;
}
pub mod pcurve;
pub mod pick;
pub mod prism;
pub mod probe;
pub(crate) mod profile {
    pub(crate) use ::solidcore_ops1::profile::*;
    pub(crate) use solidcore::prism::profile::line_family::MAX_FAMILIES;
}
pub mod provenance;
pub mod pull_side;
pub(crate) mod query {
    pub(crate) use ::solidcore_ops1::query::*;
    pub(crate) use solidcore::eval::query::AxialExtent;
}
pub(crate) mod rational_rim {
    pub(crate) use ::solidcore_ops1::rational_rim::*;
    pub(crate) use solidcore::geom::rim_coincidence::Curve;
}
/// The log of the construction paths each blend tries (feature `attempts`; off, nothing).
pub(crate) use solidcore::attempts;
#[doc(hidden)]
pub(crate) use solidcore::eval::ray_spline;
#[doc(hidden)]
pub(crate) use solidcore::eval::ray_tensor;
/// The controls of a cage made symmetric, on the record's points.
pub(crate) use solidcore::form_symmetry;
pub(crate) mod record_check {
    pub(crate) use ::solidcore_ops1::record_check::*;
    pub(crate) use solidcore::eval::agreement::Mismatch;
    pub(crate) use solidcore::eval::agreement::Problem;
    pub(crate) use solidcore::eval::agreement::Record;
    pub(crate) use solidcore::eval::agreement::AREA_SAMPLES;
    pub(crate) use solidcore::eval::agreement::Gap;
}
pub(crate) mod ruled_strip {
    pub(crate) use ::solidcore_ops1::ruled_strip::*;
    pub(crate) use solidcore::surface::ruled_strip::ANGLE_LIMIT;
    pub(crate) use solidcore::surface::ruled_strip::MAX_HALVINGS;
}
pub mod session;
pub(crate) mod spline_projection {
    pub(crate) use ::solidcore_ops1::spline_projection::*;
    pub(crate) use crate::prism::PlanarPiece;
    pub(crate) use crate::prism::PlanarSpline;
}
pub mod split;
pub mod surface_cvs;
pub mod surface_intersection;
pub mod sweep;
pub(crate) mod swept_volume {
    pub(crate) use ::solidcore_ops1::swept_volume::*;
    pub(crate) use solidcore::sweep::swept_volume::moves::Moves;
    pub(crate) use solidcore::sweep::swept_volume::Motion;
}
pub(crate) use blend::fit_step;
pub(crate) use blend::largest_that_fits;
pub(crate) use blend::FitRefusal;
pub(crate) use blend::FitSearch;
pub(crate) use blend::RoundSection;
pub(crate) use blend::FIT_CANDIDATES;
pub(crate) use body::backward_sheet_faces;
pub use body::make_box;
pub use body::make_cone;
pub use body::make_cylinder;
pub use body::make_point;
pub use body::make_sphere;
pub use body::make_torus;
pub use body::make_wedge;
pub use body::Body;
pub use body::Contract;
pub use body::TurnedOver;
pub use check::CheckLevel;
pub use check::CheckReport;
pub use contact::bodies_touch_along_line;
pub use contact::flush_contact_points;
pub use contact::Gap;
pub(crate) use error::Error;
pub(crate) use error::ErrorClass;
pub(crate) use error::FailureCode;
pub(crate) use error::FitKind;
pub(crate) use error::OffsetRefusal;
pub(crate) use error::OpenLoop;
pub(crate) use error::RecordEntity;
pub(crate) use error::Result;
pub(crate) use error::RoomReason;
pub(crate) use error::SolidTest;
pub(crate) use error::Unblendable;
pub(crate) use error::Unsoundness;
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
pub(crate) use order::Order;
pub(crate) use solidcore::mesh_reduce::ReducedMesh;
pub(crate) use step_assembly::placed_bodies;
pub(crate) use step_assembly::PlacedBody;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub(crate) use ::solidcore_ops1::methods::*;
}
