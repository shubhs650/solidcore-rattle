// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The modelling operations applications built on solidcore call: each a sequence of kernel calls, converting through solidcore-convert, computing no geometry of its own. Part 5 of 6, mostly `blend` and `heal`.
//!
//! A part of `solidcore-ops`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub(crate) use ::solidcore_ops1::*;
pub(crate) use ::solidcore_ops2::*;
pub(crate) use ::solidcore_ops3::*;
pub(crate) use ::solidcore_ops4::*;

pub(crate) mod affine {
    pub(crate) use ::solidcore_ops2::affine::*;
    pub(crate) use ::solidcore_ops3::affine::*;
}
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
pub(crate) mod body {
    pub(crate) use ::solidcore_ops1::body::*;
    pub(crate) use ::solidcore_ops2::body::*;
    pub(crate) use ::solidcore_ops3::body::*;
}
pub(crate) mod boolean {
    pub(crate) use ::solidcore_ops3::boolean::*;
    pub(crate) use ::solidcore_ops4::boolean::*;
}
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
pub(crate) mod check {
    pub(crate) use ::solidcore_ops1::check::*;
    pub(crate) use ::solidcore_ops2::check::*;
    pub(crate) use solidcore::topology::brep::validation::ValidityScope;
}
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
pub(crate) mod curve {
    pub(crate) use ::solidcore_ops1::curve::*;
    pub(crate) use ::solidcore_ops2::curve::*;
    pub(crate) use ::solidcore_ops4::curve::*;
    pub(crate) use solidcore::curve::blend::Contact;
    pub(crate) use solidcore::curve::blend::End;
    pub(crate) use solidcore::curve::stretch::Stretch;
}
pub(crate) mod curve_fit {
    pub(crate) use ::solidcore_ops1::curve_fit::*;
    pub(crate) use ::solidcore_ops2::curve_fit::*;
    pub(crate) use ::solidcore_ops4::curve_fit::*;
}
pub(crate) mod curve_sweep {
    pub(crate) use ::solidcore_ops1::curve_sweep::*;
    pub(crate) use solidcore::geom::curve_sweep::SweepRefusal;
    pub(crate) use solidcore::geom::curve_sweep::ALONG_FACE;
}
pub(crate) mod cylinder_wall {
    pub(crate) use ::solidcore_ops1::cylinder_wall::*;
    pub(crate) use solidcore::surface::cylinder_wall::WallFrame;
}
pub(crate) mod datum {
    pub(crate) use ::solidcore_ops1::datum::*;
    pub(crate) use ::solidcore_ops2::datum::*;
}
pub(crate) mod develop {
    pub(crate) use ::solidcore_ops1::develop::*;
    pub(crate) use ::solidcore_ops2::develop::*;
    pub(crate) use ::solidcore_ops3::develop::*;
    pub(crate) use ::solidcore_ops4::develop::*;
    pub(crate) use solidcore::develop::tangent::AxisSide;
    pub(crate) use solidcore::develop::DevelopFailure;
}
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
pub mod emboss;
pub(crate) mod error {
    pub(crate) use ::solidcore_ops1::error::*;
    pub(crate) use ::solidcore_ops3::error::*;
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
    pub(crate) use ::solidcore_ops4::extend::*;
    pub(crate) use solidcore::query::edge_turn::PastCorner;
    pub(crate) use solidcore::surface::extend::ExtendRefusal;
}
pub(crate) mod face_surface {
    pub(crate) use ::solidcore_ops1::face_surface::*;
    pub(crate) use ::solidcore_ops2::face_surface::*;
    pub(crate) use solidcore::surface::implicit::AnalyticSupport;
    pub(crate) use solidcore::query::walls_square::Draft;
}
pub(crate) mod faceted_exchange {
    pub(crate) use ::solidcore_ops1::faceted_exchange::*;
    pub(crate) use solidcore::faceted_exchange::*;
}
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
pub(crate) mod form_clearance {
    pub(crate) use ::solidcore_ops1::form_clearance::*;
    pub(crate) use ::solidcore_ops2::form_clearance::*;
    pub(crate) use solidcore::form_clearance::raise::Raises;
    pub(crate) use solidcore::form_clearance::Answer;
    pub(crate) use solidcore::form_clearance::Want;
    pub(crate) use solidcore::form_clearance::Why;
    pub(crate) use solidcore::form_clearance::MAX_LOOKS;
}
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
pub mod heal;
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
pub(crate) mod measure {
    pub(crate) use ::solidcore_ops1::measure::*;
    pub(crate) use ::solidcore_ops2::measure::*;
    pub(crate) use solidcore::prism::measure::FaceRun;
    pub(crate) use solidcore::prism::measure::StraightBy;
}
pub(crate) mod mesh_edit {
    pub(crate) use ::solidcore_ops1::mesh_edit::*;
    pub(crate) use solidcore::geom::mesh_edit::crossing;
    pub(crate) use solidcore::geom::mesh_edit::mirror;
    pub(crate) use solidcore::geom::mesh_edit::snap_to_plane;
}
pub(crate) mod mesh_fit {
    pub(crate) use ::solidcore_ops1::mesh_fit::*;
    pub(crate) use ::solidcore_ops3::mesh_fit::*;
    pub(crate) use solidcore::mesh_reconstruction::ReconstructionKind;
    pub(crate) use solidcore::mesh_reconstruction::FACE_ORDER_VERSION;
}
pub(crate) mod mid_joint {
    pub(crate) use ::solidcore_ops1::mid_joint::*;
    pub(crate) use ::solidcore_ops2::mid_joint::*;
    pub(crate) use ::solidcore_ops3::mid_joint::*;
    pub(crate) use solidcore::surface::mid_joint::WallsMeet;
}
pub(crate) mod mid_sheet {
    pub(crate) use ::solidcore_ops2::mid_sheet::*;
    pub(crate) use ::solidcore_ops3::mid_sheet::*;
}
pub(crate) mod network {
    pub(crate) use ::solidcore_ops1::network::*;
    pub(crate) use ::solidcore_ops4::network::*;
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
pub(crate) mod offset {
    pub(crate) use ::solidcore_ops2::offset::*;
    pub(crate) use ::solidcore_ops4::offset::*;
}
pub(crate) mod offset_wall {
    pub(crate) use ::solidcore_ops2::offset_wall::*;
    pub(crate) use ::solidcore_ops3::offset_wall::*;
}
pub(crate) mod ordered_solve {
    pub(crate) use ::solidcore_ops1::ordered_solve::*;
    pub(crate) use solidcore::geom::ordered_solve::MAX_SHARED_UNKNOWNS;
}
pub(crate) mod path_plane {
    pub(crate) use ::solidcore_ops1::path_plane::*;
    pub(crate) use solidcore::query::path_plane::PathPlanePiece;
    pub(crate) use solidcore::query::path_plane::PieceFit;
}
pub(crate) mod pcurve {
    pub(crate) use ::solidcore_ops1::pcurve::*;
    pub(crate) use ::solidcore_ops2::pcurve::*;
    pub(crate) use solidcore::eval::pcurve::drop_unsupported_knots;
    pub(crate) use solidcore::eval::pcurve::Error;
    pub(crate) use solidcore::eval::pcurve::SURFACE_GAP_MARGIN;
}
pub(crate) mod pick {
    pub(crate) use ::solidcore_ops2::pick::*;
    pub(crate) use ::solidcore_ops3::pick::*;
}
pub(crate) mod prism {
    pub(crate) use ::solidcore_ops1::prism::*;
    pub(crate) use ::solidcore_ops2::prism::*;
    pub(crate) use ::solidcore_ops3::prism::*;
    pub(crate) use solidcore::error::fill::FillFailure;
    pub(crate) use solidcore::error::fill::FillSide;
    pub(crate) use solidcore::prism::fill::Contour;
    pub(crate) use solidcore::prism::fill::FillNote;
    pub(crate) use solidcore::prism::fill::FillOptions;
    pub(crate) use solidcore::prism::measure::Interval;
    pub(crate) use solidcore::prism::placement::LoopPlacement;
    pub(crate) use solidcore::prism::profile::ProfileRefusal;
}
pub(crate) mod profile {
    pub(crate) use ::solidcore_ops1::profile::*;
    pub(crate) use solidcore::prism::profile::line_family::MAX_FAMILIES;
}
pub(crate) mod provenance {
    pub(crate) use ::solidcore_ops1::provenance::*;
    pub(crate) use ::solidcore_ops2::provenance::*;
}
pub(crate) mod pull_side {
    pub(crate) use ::solidcore_ops1::pull_side::*;
    pub(crate) use ::solidcore_ops2::pull_side::*;
    pub(crate) use solidcore::query::pull_side::Catch;
    pub(crate) use solidcore::query::pull_side::FaceFacts;
    pub(crate) use solidcore::query::pull_side::InPlane;
    pub(crate) use solidcore::query::pull_side::Lie;
    pub(crate) use solidcore::query::pull_side::Shape;
    pub(crate) use solidcore::query::pull_side::Tangent;
}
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
pub(crate) mod session {
    pub(crate) use ::solidcore_ops1::session::*;
    pub(crate) use ::solidcore_ops2::session::*;
    pub(crate) use solidcore::kernel::SharedMemos;
}
pub(crate) mod spline_projection {
    pub(crate) use ::solidcore_ops1::spline_projection::*;
    pub(crate) use ::solidcore_ops4::spline_projection::*;
    pub(crate) use crate::prism::PlanarPiece;
    pub(crate) use crate::prism::PlanarSpline;
}
pub(crate) mod split {
    pub(crate) use ::solidcore_ops1::split::*;
    pub(crate) use ::solidcore_ops2::split::*;
    pub(crate) use solidcore::surface::reach::NotContinued;
}
pub(crate) mod surface_cvs {
    pub(crate) use ::solidcore_ops1::surface_cvs::*;
    pub(crate) use ::solidcore_ops2::surface_cvs::*;
    pub(crate) use ::solidcore_ops4::surface_cvs::*;
    pub(crate) use solidcore::nurbs::net_check::CreaseRun;
    pub(crate) use solidcore::nurbs::net_check::GapLaw;
    pub(crate) use solidcore::nurbs::net_check::GapOutlier;
    pub(crate) use solidcore::nurbs::net_check::GapTrend;
    pub(crate) use solidcore::nurbs::net_check::NearPair;
    pub(crate) use solidcore::nurbs::net_check::NetFindings;
    pub(crate) use solidcore::nurbs::net_check::RunGap;
    pub(crate) use solidcore::nurbs::srf_basic::Direction;
    pub(crate) use solidcore::nurbs::srf_match::MatchOrder;
    pub(crate) use solidcore::nurbs::srf_match::MatchRows;
    pub(crate) use solidcore::nurbs::srf_match::SeamBounds;
    pub(crate) use solidcore::nurbs::srf_seam::SeamMismatch;
    pub(crate) mod relief {
        pub(crate) use ::solidcore_ops1::surface_cvs::relief::*;
        pub(crate) use ::solidcore_ops2::surface_cvs::relief::*;
        pub(crate) use ::solidcore_ops4::surface_cvs::relief::*;
        pub(crate) use solidcore::surface::relief_field::MIN_SPANS;
    }
    pub(crate) use solidcore::nurbs::offset_field::Lock as FieldLock;
    pub(crate) use solidcore::nurbs::offset_field::Locks as FieldLocks;
    pub(crate) use solidcore::nurbs::offset_field::OffsetField;
}
pub(crate) mod surface_intersection {
    pub(crate) use ::solidcore_ops1::surface_intersection::*;
    pub(crate) use ::solidcore_ops2::surface_intersection::*;
    pub(crate) use solidcore::intersect::patch::Method;
    pub(crate) use solidcore::intersect::patch::PatchSpec;
    pub(crate) use solidcore::intersect::patch::TouchPoint;
}
pub(crate) mod sweep {
    pub(crate) use ::solidcore_ops1::sweep::*;
    pub(crate) use ::solidcore_ops2::sweep::*;
    pub(crate) use ::solidcore_ops3::sweep::*;
    pub(crate) use ::solidcore_ops4::sweep::*;
    pub(crate) use solidcore::curve::arc::Join;
    pub(crate) use solidcore::curve::arc::OnOneCircle;
    pub(crate) use solidcore::curve::path::PathCheck;
    pub(crate) use solidcore::geom::certified::Verdict;
    pub(crate) use solidcore::sweep::api_brep::TaperCornerRefusal as CornerRefusal;
    pub(crate) use solidcore::sweep::skin_round_walls::StationMap;
    pub(crate) mod railed {
        pub(crate) use ::solidcore_ops1::sweep::railed::*;
        pub(crate) use ::solidcore_ops4::sweep::railed::*;
        pub(crate) use solidcore::sweep::loft_rails::Tolerance;
    }
    pub(crate) use solidcore::sweep::loft_sections::SectionPoint as LoftSectionPoint;
    pub(crate) use solidcore::sweep::loft_sections::ShownConnector as LoftShownConnector;
    pub(crate) use solidcore::sweep::loft_sections::open::SpaceLoftMatch as LoftSpaceMatch;
    pub(crate) use solidcore::sweep::loft_sections::open::SpaceMatchedSection as LoftSpaceMatchedSection;
    pub(crate) use solidcore::sweep::loft_sections::open::SpaceSection as LoftSpaceSection;
    pub(crate) use solidcore::sweep::loft_sections::handles::EndArrows as LoftEndArrows;
    pub(crate) use solidcore::sweep::loft_sections::handles::EndArrowsGiven as LoftEndArrowsGiven;
    pub(crate) use solidcore::sweep::loft_sections::runs::RunSection as LoftRunSection;
    pub(crate) use solidcore::sweep::loft_sections::runs::SectionCurve as LoftCurve;
    pub(crate) use solidcore::sweep::loft_sections::runs::SectionRun as LoftRun;
    pub(crate) use solidcore::sweep::skin_ends::Leave as LoftLeave;
}
pub(crate) mod swept_volume {
    pub(crate) use ::solidcore_ops1::swept_volume::*;
    pub(crate) use solidcore::sweep::swept_volume::moves::Moves;
    pub(crate) use solidcore::sweep::swept_volume::Motion;
}
pub(crate) mod tangent {
    pub(crate) use ::solidcore_ops1::tangent::*;
    pub(crate) use ::solidcore_ops3::tangent::*;
}

pub(crate) use blend::band_room;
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
pub(crate) use blend::fit_step;
pub(crate) use blend::largest_that_fits;
pub use blend::plane_face_survives;
pub use blend::rolled_off_other_face;
pub use blend::tangent_chain;
pub use blend::tangent_chain_with;
pub use blend::with_estimated_sizes;
pub use blend::with_voids_kept;
pub(crate) use blend::BandRoom;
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
pub(crate) use blend::EndRoom;
pub use blend::FillPastRim;
pub(crate) use blend::FitRefusal;
pub(crate) use blend::FitSearch;
pub use blend::Hole;
pub use blend::HoleEdge;
pub use blend::RimBound;
pub(crate) use blend::Room;
pub(crate) use blend::RoundSection;
pub use blend::SetBack;
pub use blend::Turn;
pub(crate) use blend::FIT_CANDIDATES;
pub use blend::{chamfers_as_before, ChamfersAsBeforeScope};
pub(crate) use body::backward_sheet_faces;
pub(crate) use body::make_box;
pub(crate) use body::make_cone;
pub(crate) use body::make_cylinder;
pub(crate) use body::make_point;
pub(crate) use body::make_sphere;
pub(crate) use body::make_torus;
pub(crate) use body::make_wedge;
pub(crate) use body::make_wire;
pub(crate) use body::Body;
pub(crate) use body::Contract;
pub(crate) use body::TurnedOver;
pub(crate) use boolean::BooleanOp;
pub(crate) use check::CheckLevel;
pub(crate) use check::CheckReport;
pub(crate) use contact::bodies_touch_along_line;
pub(crate) use contact::flush_contact_points;
pub(crate) use contact::Gap;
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
pub(crate) use faceted::faceted_volume;
pub(crate) use foot_blend::foot_blend_body;
pub(crate) use measure::centroid_and_mean_radius;
pub(crate) use measure::distance_across_surface;
pub(crate) use measure::nearer_line_meeting;
pub(crate) use measure::point_along_line;
pub(crate) use measure::point_displacement;
pub(crate) use measure::point_distance;
pub(crate) use measure::points_meet;
pub(crate) use measure::unit_direction;
pub(crate) use measure::ClassifiedPoint;
pub(crate) use measure::Distance;
pub(crate) use measure::EdgeBox;
pub(crate) use measure::EdgeCurve;
pub(crate) use measure::EdgePoint;
pub(crate) use measure::EdgeRayPoint;
pub(crate) use measure::FaceCentroid;
pub(crate) use measure::FaceIn;
pub(crate) use measure::FaceRayHit;
pub(crate) use measure::GapSample;
pub(crate) use measure::MassPropertiesEstimate;
pub(crate) use measure::MaterialSides;
pub(crate) use measure::MembersClosest;
pub(crate) use measure::Normal;
pub(crate) use measure::PointClass;
pub(crate) use measure::PointLocation;
pub(crate) use measure::PointNormalFace;
pub(crate) use measure::PointSetSummary;
pub(crate) use measure::RayEntity;
pub(crate) use measure::RayHit;
pub(crate) use measure::RimCircle;
pub(crate) use measure::SquareFaceLevel;
pub(crate) use measure::EDGE_POINTS_MAX;
pub(crate) use offset::draft;
pub(crate) use offset::offset_faces;
pub(crate) use offset::offset_sheet;
pub(crate) use offset::shell;
pub(crate) use offset::thicken;
pub(crate) use offset::thicken_closed;
pub(crate) use order::Order;
pub(crate) use solidcore::mesh_reduce::ReducedMesh;
pub(crate) use step_assembly::placed_bodies;
pub(crate) use step_assembly::PlacedBody;
pub(crate) use tangent::ChainAngles;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub(crate) use ::solidcore_ops1::methods::*;
    pub(crate) use ::solidcore_ops2::methods::*;
    pub(crate) use ::solidcore_ops3::methods::*;
    pub(crate) use ::solidcore_ops4::methods::*;
}
