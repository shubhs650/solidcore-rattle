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

pub use ::solidcore_ops1::*;
pub use ::solidcore_ops2::*;
pub use ::solidcore_ops3::*;
pub use ::solidcore_ops4::*;
pub use ::solidcore_ops5::*;
pub use ::solidcore_ops6::*;

#[cfg(any(test, feature = "test-support"))]
pub mod affine;
#[cfg(not(any(test, feature = "test-support")))]
pub mod affine {
    pub use ::solidcore_ops2::affine::*;
    pub use ::solidcore_ops3::affine::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod axial_section;
#[cfg(not(any(test, feature = "test-support")))]
pub mod axial_section {
    pub use ::solidcore_ops1::axial_section::*;
    pub use solidcore::geom::axial_section::AxisSpread;
}
#[cfg(any(test, feature = "test-support"))]
pub mod bead;
#[cfg(not(any(test, feature = "test-support")))]
pub mod bead {
    pub use ::solidcore_ops1::bead::*;
    pub use ::solidcore_ops6::bead::*;
    pub use solidcore::blend::weld_bead::OutsideCorner;
    pub use solidcore::blend::weld_bead::OutsideCorners;
    pub use solidcore::blend::weld_bead::BeadStop;
    pub use solidcore::blend::weld_bead::BeadStretch;
    pub use solidcore::blend::weld_bead::StopCause;
}
#[cfg(any(test, feature = "test-support"))]
pub mod blend;
#[cfg(not(any(test, feature = "test-support")))]
pub mod blend {
    pub use ::solidcore_ops1::blend::*;
    pub use ::solidcore_ops2::blend::*;
    pub use ::solidcore_ops3::blend::*;
    pub use ::solidcore_ops5::blend::*;
    pub use ::solidcore_ops6::blend::*;
    pub use solidcore::blend::fillet_law::RoundSection;
    pub mod band_features {
        pub use ::solidcore_ops1::blend::band_features::*;
        pub use ::solidcore_ops5::blend::band_features::*;
    }
    pub mod exact_round {
        pub use ::solidcore_ops1::blend::exact_round::*;
        pub use ::solidcore_ops5::blend::exact_round::*;
    }
    pub use solidcore::blend::fit_search::fit_step;
    pub use solidcore::blend::fit_search::largest_that_fits;
    pub use solidcore::blend::fit_search::FitRefusal;
    pub use solidcore::blend::fit_search::FitSearch;
    pub use solidcore::blend::fit_search::FIT_CANDIDATES;
}
#[cfg(any(test, feature = "test-support"))]
pub mod body;
#[cfg(not(any(test, feature = "test-support")))]
pub mod body {
    pub use ::solidcore_ops1::body::*;
    pub use ::solidcore_ops2::body::*;
    pub use ::solidcore_ops3::body::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod boolean;
#[cfg(not(any(test, feature = "test-support")))]
pub mod boolean {
    pub use ::solidcore_ops3::boolean::*;
    pub use ::solidcore_ops4::boolean::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod bspline;
#[cfg(not(any(test, feature = "test-support")))]
pub mod bspline {
    pub use ::solidcore_ops1::bspline::*;
    pub use solidcore::eval::plan::MAX_SPLINE_DEGREE;
    pub use solidcore::eval::plan::MAX_EVAL_KNOTS;
    pub use solidcore::eval::plan::MAX_EVAL_POINTS;
    pub use solidcore::eval::plan::EvalCurve;
    pub use solidcore::eval::plan::EvalSurface;
    pub use solidcore::eval::plan::span_of;
    pub use solidcore::eval::plan::basis_ders;
    pub mod basis {
        pub use ::solidcore_ops1::bspline::basis::*;
        pub use solidcore::eval::plan::basis::Side;
        pub use solidcore::eval::plan::basis::local_basis;
        pub use solidcore::eval::plan::basis::local_basis_array;
        pub use solidcore::eval::plan::basis::basis_derivatives;
        pub use solidcore::eval::plan::basis::binomial;
    }
    pub mod partials {
        pub use ::solidcore_ops1::bspline::partials::*;
        pub use solidcore::eval::plan::partials::MAX_PARTIAL_ORDER;
        pub use solidcore::eval::plan::partials::Partials;
        pub use solidcore::eval::plan::partials::orders;
        pub use solidcore::eval::plan::partials::tabulate;
        pub use solidcore::eval::plan::partials::trig_derivative;
    }
    pub mod uv {
        pub use ::solidcore_ops1::bspline::uv::*;
        pub use solidcore::eval::plan::uv::Domain;
        pub use solidcore::eval::plan::uv::domain;
        pub use solidcore::eval::plan::uv::closed;
        pub use solidcore::eval::plan::uv::closed_curve;
        pub use solidcore::eval::plan::uv::Starts;
        pub use solidcore::eval::plan::uv::project;
        pub use solidcore::eval::plan::uv::project_with;
        pub use solidcore::eval::plan::uv::unwrap;
        pub use solidcore::eval::plan::uv::collapsed;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod cancel;
#[cfg(not(any(test, feature = "test-support")))]
pub mod cancel {
    pub use ::solidcore_ops1::cancel::*;
    pub use solidcore::kernel::CancelToken;
}
#[cfg(any(test, feature = "test-support"))]
pub mod cap;
pub mod check {
    pub use ::solidcore_ops1::check::*;
    pub use ::solidcore_ops2::check::*;
    pub use solidcore::topology::brep::validation::ValidityScope;
}
#[cfg(any(test, feature = "test-support"))]
pub mod conic_projection;
pub mod constraint {
    pub use ::solidcore_ops1::constraint::*;
    pub use solidcore::eval::constraint::circumcenter;
    pub use solidcore::eval::constraint::circumradius;
    pub use solidcore::eval::constraint::plane_angle;
    pub use solidcore::eval::constraint::plane_angle_residual;
    pub use solidcore::eval::constraint::plane_distance;
    pub use solidcore::eval::constraint::plane_reversed;
    pub use solidcore::eval::constraint::size;
    pub use solidcore::eval::constraint::unit;
    pub use solidcore::eval::constraint::weight;
    pub use solidcore::eval::constraint::Dual;
    pub use solidcore::eval::constraint::NoCorner;
    pub use solidcore::eval::constraint::Num;
    pub use solidcore::eval::constraint::N;
    pub use solidcore::eval::constraint::V;
}
#[cfg(any(test, feature = "test-support"))]
pub mod contact;
#[cfg(any(test, feature = "test-support"))]
pub mod continuity;
#[cfg(any(test, feature = "test-support"))]
pub mod curve;
#[cfg(not(any(test, feature = "test-support")))]
pub mod curve {
    pub use ::solidcore_ops1::curve::*;
    pub use ::solidcore_ops2::curve::*;
    pub use ::solidcore_ops4::curve::*;
    pub use solidcore::curve::blend::Contact;
    pub use solidcore::curve::blend::End;
    pub use solidcore::curve::stretch::Stretch;
}
#[cfg(any(test, feature = "test-support"))]
pub mod curve_fit;
#[cfg(not(any(test, feature = "test-support")))]
pub mod curve_fit {
    pub use ::solidcore_ops1::curve_fit::*;
    pub use ::solidcore_ops2::curve_fit::*;
    pub use ::solidcore_ops4::curve_fit::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod curve_knots;
#[cfg(any(test, feature = "test-support"))]
pub mod curve_plane;
pub mod curve_sweep {
    pub use ::solidcore_ops1::curve_sweep::*;
    pub use solidcore::geom::curve_sweep::SweepRefusal;
    pub use solidcore::geom::curve_sweep::ALONG_FACE;
}
#[cfg(any(test, feature = "test-support"))]
pub mod cylinder_wall;
#[cfg(not(any(test, feature = "test-support")))]
pub mod cylinder_wall {
    pub use ::solidcore_ops1::cylinder_wall::*;
    pub use solidcore::surface::cylinder_wall::WallFrame;
}
#[cfg(any(test, feature = "test-support"))]
pub mod datum;
#[cfg(not(any(test, feature = "test-support")))]
pub mod datum {
    pub use ::solidcore_ops1::datum::*;
    pub use ::solidcore_ops2::datum::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod develop;
#[cfg(not(any(test, feature = "test-support")))]
pub mod develop {
    pub use ::solidcore_ops1::develop::*;
    pub use ::solidcore_ops2::develop::*;
    pub use ::solidcore_ops3::develop::*;
    pub use ::solidcore_ops4::develop::*;
    pub use solidcore::develop::tangent::AxisSide;
    pub use solidcore::develop::DevelopFailure;
}
pub mod dome {
    pub use ::solidcore_ops1::dome::*;
    pub use ::solidcore_ops6::dome::*;
    pub use solidcore::error::dome::DomeRefusal;
    pub use solidcore::error::dome::DomeShape;
}
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
pub mod dome_tests;
pub mod dxf {
    pub use ::solidcore_ops1::dxf::*;
    pub use ::solidcore_ops6::dxf::*;
    pub mod export {
        pub use ::solidcore_ops1::dxf::export::*;
        pub use ::solidcore_ops6::dxf::export::*;
        pub use solidcore::prism::arc_conversion::arc_fields_finite;
        pub use solidcore::prism::arc_conversion::distinct_degrees;
        pub use solidcore::prism::arc_conversion::finite_degrees;
        pub use solidcore::prism::arc_conversion::finite_span;
        pub use solidcore::prism::arc_conversion::PathRefusal;
        pub use solidcore::prism::arc_conversion::PathShape;
        pub use solidcore::prism::arc_conversion::PathStyle;
        pub use solidcore::prism::arc_conversion::ScalarEncoding;
        pub use solidcore::prism::arc_conversion::Vertex;
        pub use solidcore::prism::arc_conversion::MAX_PATH_ITEMS;
        pub use solidcore::prism::transform::scaled_positive;
    }
    pub mod import {
        pub use ::solidcore_ops1::dxf::import::*;
        pub use solidcore::prism::arc_conversion::finite_degrees;
        pub use solidcore::prism::arc_conversion::EllipseSupport;
        pub use solidcore::prism::transform::scale_value;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod edge_contacts;
pub mod emboss {
    pub use ::solidcore_ops1::emboss::*;
    pub use ::solidcore_ops5::emboss::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod error;
#[cfg(not(any(test, feature = "test-support")))]
pub mod error {
    pub use ::solidcore_ops1::error::*;
    pub use ::solidcore_ops3::error::*;
    pub use solidcore::error::dome::DomeRefusal;
    pub use solidcore::error::dome::DomeShape;
    pub use solidcore::error::ErrorClass;
    pub use solidcore::error::FailureCode;
    pub use solidcore::topology::brep::SolidTest;
}
#[cfg(any(test, feature = "test-support"))]
pub mod eval_surface;
#[cfg(not(any(test, feature = "test-support")))]
pub mod eval_surface {
    pub use ::solidcore_ops1::eval_surface::*;
    pub use solidcore::eval::normal_section::SectionJet;
    pub use solidcore::eval::Domain;
    pub use solidcore::eval::EvalError;
    pub use solidcore::eval::MatchSide;
    pub use solidcore::eval::MatchSideError;
    pub use solidcore::eval::Starts;
    pub use solidcore::eval::MAX_PARTIAL_ORDER;
}
#[cfg(any(test, feature = "test-support"))]
pub mod extend;
#[cfg(not(any(test, feature = "test-support")))]
pub mod extend {
    pub use ::solidcore_ops1::extend::*;
    pub use ::solidcore_ops4::extend::*;
    pub use solidcore::query::edge_turn::PastCorner;
    pub use solidcore::surface::extend::ExtendRefusal;
}
#[cfg(any(test, feature = "test-support"))]
pub mod face_pair;
pub mod face_surface {
    pub use ::solidcore_ops1::face_surface::*;
    pub use ::solidcore_ops2::face_surface::*;
    pub use solidcore::surface::implicit::AnalyticSupport;
    pub use solidcore::query::walls_square::Draft;
}
#[cfg(any(test, feature = "test-support"))]
pub mod faceted;
#[cfg(any(test, feature = "test-support"))]
pub mod faceted_exchange;
#[cfg(not(any(test, feature = "test-support")))]
pub mod faceted_exchange {
    pub use ::solidcore_ops1::faceted_exchange::*;
    pub use solidcore::faceted_exchange::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod foot_blend;
pub mod form_cage {
    pub use ::solidcore_ops1::form_cage::*;
    pub mod pull {
        pub use ::solidcore_ops1::form_cage::pull::*;
        pub use solidcore::form_cage::pull::Side;
        pub use solidcore::form_cage::pull::MAX_OFFSET;
    }
    pub use solidcore::form_cage::extrusion::Selection as ExtrusionSelection;
    pub use solidcore::form_cage::extrusion::Wall as ExtrusionWall;
    pub use solidcore::form_cage::projection::Projection;
    pub use solidcore::form_cage::smooth::SmoothLevel;
    pub use solidcore::form_cage::smooth::Smoothing;
    pub use solidcore::form_cage::Primitive;
    pub use solidcore::form_cage::MAX_FACES;
    pub use solidcore::form_cage::MAX_POINTS;
    pub use solidcore::geom::regularized_fit::solve as fit_displacements;
    pub use solidcore::geom::spline_interpolation::closed_curve as interpolate_closed_curve;
    pub use solidcore::geom::spline_interpolation::curve as interpolate_curve;
}
#[cfg(any(test, feature = "test-support"))]
pub mod form_clearance;
#[cfg(not(any(test, feature = "test-support")))]
pub mod form_clearance {
    pub use ::solidcore_ops1::form_clearance::*;
    pub use ::solidcore_ops2::form_clearance::*;
    pub use solidcore::form_clearance::raise::Raises;
    pub use solidcore::form_clearance::Answer;
    pub use solidcore::form_clearance::Want;
    pub use solidcore::form_clearance::Why;
    pub use solidcore::form_clearance::MAX_LOOKS;
}
pub mod form_curves {
    pub use ::solidcore_ops1::form_curves::*;
    pub use ::solidcore_ops6::form_curves::*;
    pub use solidcore::form_curves::RimPhase;
}
pub mod form_fill {
    pub use ::solidcore_ops1::form_fill::*;
    pub mod quad_cap {
        pub use ::solidcore_ops1::form_fill::quad_cap::*;
        pub use solidcore::geom::form_fill::quad_cap::support;
        pub use solidcore::geom::form_fill::quad_cap::CapSupport;
        pub use solidcore::geom::form_fill::quad_cap::Piece;
        pub use solidcore::geom::form_fill::quad_cap::MAX_PIECES;
    }
    pub mod rechart {
        pub use ::solidcore_ops1::form_fill::rechart::*;
        pub use super::Tensor;
        pub use solidcore::geom::form_fill::rechart::chart::atlas_domains;
        pub use solidcore::geom::form_fill::rechart::chart::quarters;
        pub use solidcore::geom::form_fill::rechart::chart::rectangle;
        pub use solidcore::geom::form_fill::rechart::chart::restricted;
        pub use solidcore::geom::form_fill::rechart::chart::singular_corner;
        pub use solidcore::geom::form_fill::rechart::chart::trim;
        pub use solidcore::geom::form_fill::rechart::chart::Trim;
    }
    pub use solidcore::geom::form_fill::rechart::Tensor;
}
pub mod form_guide_curves {
    pub use ::solidcore_ops1::form_guide_curves::*;
    pub use solidcore::eval::form_guide_curves::bezier_pieces;
    pub use solidcore::eval::form_guide_curves::BezierPiece;
    pub use solidcore::eval::form_guide_curves::MAX_CONTROLS;
}
pub mod form_match {
    pub use ::solidcore_ops1::form_match::*;
    pub use solidcore::form_match::MirrorColumns;
    pub use solidcore::form_match::Station;
}
#[cfg(any(test, feature = "test-support"))]
pub mod form_pipe;
#[cfg(not(any(test, feature = "test-support")))]
pub mod form_pipe {
    pub use ::solidcore_ops1::form_pipe::*;
    pub use ::solidcore_ops6::form_pipe::*;
    pub use solidcore::form_pipe::JOIN_TOLERANCE;
    pub use solidcore::form_pipe::MAX_PATHS;
    pub use solidcore::form_pipe::MAX_PATH_SAMPLES;
}
pub mod form_subdivision {
    pub use ::solidcore_ops1::form_subdivision::*;
    pub use solidcore::form_subdivision::regular_net;
    pub use solidcore::form_subdivision::step_faces;
    pub use solidcore::form_subdivision::StepEdge;
}
pub mod form_transform {
    pub use ::solidcore_ops1::form_transform::*;
    pub use solidcore::eval::form_transform::WeightError;
    pub use solidcore::eval::form_transform::MAX_WEIGHT_POINTS;
}
#[cfg(any(test, feature = "test-support"))]
pub mod forms_view_queries;
#[cfg(not(any(test, feature = "test-support")))]
pub mod forms_view_queries {
    pub use ::solidcore_ops1::forms_view_queries::*;
    pub use ::solidcore_ops6::forms_view_queries::*;
    pub mod native_face {
        pub use ::solidcore_ops1::forms_view_queries::native_face::*;
        pub use ::solidcore_ops6::forms_view_queries::native_face::*;
        pub use solidcore::eval::forms_view_queries::native_face::contains;
        pub use solidcore::eval::forms_view_queries::native_face::project_hull;
        pub use solidcore::eval::forms_view_queries::native_face::segment_touches_box;
        pub use solidcore::eval::forms_view_queries::native_face::visibility_outside;
        pub use solidcore::eval::forms_view_queries::native_face::PreparedFace;
        pub use solidcore::eval::forms_view_queries::native_face::QueryError;
        pub use solidcore::eval::forms_view_queries::native_face::Region;
        pub use solidcore::eval::forms_view_queries::native_face::RegionBoundary;
        pub use solidcore::eval::forms_view_queries::native_face::CANCELLED;
        pub use solidcore::nurbs::math::CPoint as Control;
    }
    pub use solidcore::eval::forms_view_queries::Projection;
    pub use solidcore::eval::forms_view_queries::MAX_CURVES;
    pub use solidcore::eval::forms_view_queries::pixel_component;
    pub use solidcore::eval::forms_view_queries::pixel_distance;
    pub use solidcore::eval::forms_view_queries::pixel_segment_distance;
    pub use solidcore::eval::forms_view_queries::native_face::TrimPiece;
}
#[cfg(any(test, feature = "test-support"))]
pub mod fuel;
#[cfg(any(test, feature = "test-support"))]
pub mod heal;
#[cfg(not(any(test, feature = "test-support")))]
pub mod heal {
    pub use ::solidcore_ops5::heal::*;
    pub use ::solidcore_ops6::heal::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod hlr;
#[cfg(not(any(test, feature = "test-support")))]
pub mod hlr {
    pub use ::solidcore_ops1::hlr::*;
    pub use ::solidcore_ops6::hlr::*;
    pub use solidcore::hlr::EdgeKind;
    pub use solidcore::hlr::HlrError;
    pub use solidcore::hlr::Options;
    pub use solidcore::hlr::PrepareReport;
    pub use solidcore::hlr::Prepared;
    pub use solidcore::hlr::Serial;
    pub use solidcore::hlr::Source;
    pub use solidcore::hlr::Stats;
    pub use solidcore::hlr::Unsupported;
    pub use solidcore::hlr::Visibility;
    pub use solidcore::hlr::Workers;
    pub use solidcore::hlr::MAX_COORDINATE;
    pub use solidcore::hlr::MAX_ITEMS;
    pub use solidcore::hlr::MAX_THREADS;
    pub use solidcore::hlr::MAX_TRIM_SAMPLES;
}
#[cfg(any(test, feature = "test-support"))]
pub mod joint_offset;
#[cfg(any(test, feature = "test-support"))]
pub mod like_features;
#[cfg(any(test, feature = "test-support"))]
pub mod lump;
#[cfg(any(test, feature = "test-support"))]
pub mod measure;
#[cfg(not(any(test, feature = "test-support")))]
pub mod measure {
    pub use ::solidcore_ops1::measure::*;
    pub use ::solidcore_ops2::measure::*;
    pub use solidcore::prism::measure::FaceRun;
    pub use solidcore::prism::measure::StraightBy;
}
pub mod mesh_edit {
    pub use ::solidcore_ops1::mesh_edit::*;
    pub use ::solidcore_ops6::mesh_edit::*;
    pub use solidcore::geom::mesh_edit::crossing;
    pub use solidcore::geom::mesh_edit::mirror;
    pub use solidcore::geom::mesh_edit::snap_to_plane;
}
#[cfg(any(test, feature = "test-support"))]
pub mod mesh_fit;
#[cfg(not(any(test, feature = "test-support")))]
pub mod mesh_fit {
    pub use ::solidcore_ops1::mesh_fit::*;
    pub use ::solidcore_ops3::mesh_fit::*;
    pub use solidcore::mesh_reconstruction::ReconstructionKind;
    pub use solidcore::mesh_reconstruction::FACE_ORDER_VERSION;
}
#[cfg(any(test, feature = "test-support"))]
pub mod mid_joint;
#[cfg(not(any(test, feature = "test-support")))]
pub mod mid_joint {
    pub use ::solidcore_ops1::mid_joint::*;
    pub use ::solidcore_ops2::mid_joint::*;
    pub use ::solidcore_ops3::mid_joint::*;
    pub use solidcore::surface::mid_joint::WallsMeet;
}
#[cfg(any(test, feature = "test-support"))]
pub mod mid_sheet;
#[cfg(not(any(test, feature = "test-support")))]
pub mod mid_sheet {
    pub use ::solidcore_ops2::mid_sheet::*;
    pub use ::solidcore_ops3::mid_sheet::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod net_sheet;
#[cfg(any(test, feature = "test-support"))]
pub mod network;
#[cfg(not(any(test, feature = "test-support")))]
pub mod network {
    pub use ::solidcore_ops1::network::*;
    pub use ::solidcore_ops4::network::*;
    pub use solidcore::nurbs::network::sources::SourceRefusal;
    pub use solidcore::nurbs::network::Continuity;
    pub use solidcore::nurbs::network::CurveId;
    pub use solidcore::nurbs::network::Family;
    pub use solidcore::nurbs::network::Fitted;
    pub use solidcore::nurbs::network::NetworkSides;
    pub use solidcore::nurbs::network::NetworkSurfaceRefusal;
    pub use solidcore::nurbs::network::MAX_STRENGTH;
    pub use solidcore::nurbs::network::MIN_STRENGTH;
}
#[cfg(any(test, feature = "test-support"))]
pub mod offset;
#[cfg(not(any(test, feature = "test-support")))]
pub mod offset {
    pub use ::solidcore_ops2::offset::*;
    pub use ::solidcore_ops4::offset::*;
    pub use ::solidcore_ops6::offset::*;
}
pub mod offset_wall {
    pub use ::solidcore_ops2::offset_wall::*;
    pub use ::solidcore_ops3::offset_wall::*;
}
pub mod ordered_solve {
    pub use ::solidcore_ops1::ordered_solve::*;
    pub use solidcore::geom::ordered_solve::MAX_SHARED_UNKNOWNS;
}
pub mod path_plane {
    pub use ::solidcore_ops1::path_plane::*;
    pub use solidcore::query::path_plane::PathPlanePiece;
    pub use solidcore::query::path_plane::PieceFit;
}
pub mod pcurve {
    pub use ::solidcore_ops1::pcurve::*;
    pub use ::solidcore_ops2::pcurve::*;
    pub use solidcore::eval::pcurve::drop_unsupported_knots;
    pub use solidcore::eval::pcurve::Error;
    pub use solidcore::eval::pcurve::SURFACE_GAP_MARGIN;
}
#[cfg(any(test, feature = "test-support"))]
pub mod pick;
#[cfg(not(any(test, feature = "test-support")))]
pub mod pick {
    pub use ::solidcore_ops2::pick::*;
    pub use ::solidcore_ops3::pick::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod prism;
#[cfg(not(any(test, feature = "test-support")))]
pub mod prism {
    pub use ::solidcore_ops1::prism::*;
    pub use ::solidcore_ops2::prism::*;
    pub use ::solidcore_ops3::prism::*;
    pub use solidcore::error::fill::FillFailure;
    pub use solidcore::error::fill::FillSide;
    pub use solidcore::prism::fill::Contour;
    pub use solidcore::prism::fill::FillNote;
    pub use solidcore::prism::fill::FillOptions;
    pub use solidcore::prism::measure::Interval;
    pub use solidcore::prism::placement::LoopPlacement;
    pub use solidcore::prism::profile::ProfileRefusal;
}
#[cfg(any(test, feature = "test-support"))]
pub mod profile;
#[cfg(not(any(test, feature = "test-support")))]
pub mod profile {
    pub use ::solidcore_ops1::profile::*;
    pub use solidcore::prism::profile::line_family::MAX_FAMILIES;
}
pub mod provenance {
    pub use ::solidcore_ops1::provenance::*;
    pub use ::solidcore_ops2::provenance::*;
}
pub mod pull_side {
    pub use ::solidcore_ops1::pull_side::*;
    pub use ::solidcore_ops2::pull_side::*;
    pub use solidcore::query::pull_side::Catch;
    pub use solidcore::query::pull_side::FaceFacts;
    pub use solidcore::query::pull_side::InPlane;
    pub use solidcore::query::pull_side::Lie;
    pub use solidcore::query::pull_side::Shape;
    pub use solidcore::query::pull_side::Tangent;
}
#[cfg(any(test, feature = "test-support"))]
pub mod query;
#[cfg(not(any(test, feature = "test-support")))]
pub mod query {
    pub use ::solidcore_ops1::query::*;
    pub use solidcore::eval::query::AxialExtent;
}
#[cfg(any(test, feature = "test-support"))]
pub mod rational_rim;
#[cfg(not(any(test, feature = "test-support")))]
pub mod rational_rim {
    pub use ::solidcore_ops1::rational_rim::*;
    pub use solidcore::geom::rim_coincidence::Curve;
}
/// The log of the construction paths each blend tries (feature `attempts`; off, nothing).
pub use solidcore::attempts;
#[doc(hidden)]
pub use solidcore::eval::ray_spline;
#[doc(hidden)]
pub use solidcore::eval::ray_tensor;
/// The controls of a cage made symmetric, on the record's points.
pub use solidcore::form_symmetry;
pub mod record_check {
    pub use ::solidcore_ops1::record_check::*;
    pub use solidcore::eval::agreement::Mismatch;
    pub use solidcore::eval::agreement::Problem;
    pub use solidcore::eval::agreement::Record;
    pub use solidcore::eval::agreement::AREA_SAMPLES;
    pub use solidcore::eval::agreement::Gap;
}
#[cfg(any(test, feature = "test-support"))]
pub mod ruled_strip;
#[cfg(not(any(test, feature = "test-support")))]
pub mod ruled_strip {
    pub use ::solidcore_ops1::ruled_strip::*;
    pub use solidcore::surface::ruled_strip::ANGLE_LIMIT;
    pub use solidcore::surface::ruled_strip::MAX_HALVINGS;
}
#[cfg(any(test, feature = "test-support"))]
pub mod seam_ends;
#[cfg(any(test, feature = "test-support"))]
pub mod session;
#[cfg(not(any(test, feature = "test-support")))]
pub mod session {
    pub use ::solidcore_ops1::session::*;
    pub use ::solidcore_ops2::session::*;
    pub use solidcore::kernel::SharedMemos;
}
#[cfg(any(test, feature = "test-support"))]
pub mod sketch_arc;
#[cfg(any(test, feature = "test-support"))]
pub mod spline;
#[cfg(any(test, feature = "test-support"))]
pub mod spline_projection;
#[cfg(not(any(test, feature = "test-support")))]
pub mod spline_projection {
    pub use ::solidcore_ops1::spline_projection::*;
    pub use ::solidcore_ops4::spline_projection::*;
    pub use crate::prism::PlanarPiece;
    pub use crate::prism::PlanarSpline;
}
#[cfg(any(test, feature = "test-support"))]
pub mod split;
#[cfg(not(any(test, feature = "test-support")))]
pub mod split {
    pub use ::solidcore_ops1::split::*;
    pub use ::solidcore_ops2::split::*;
    pub use solidcore::surface::reach::NotContinued;
}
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
#[cfg(not(any(test, feature = "test-support")))]
pub mod surface_cvs {
    pub use ::solidcore_ops1::surface_cvs::*;
    pub use ::solidcore_ops2::surface_cvs::*;
    pub use ::solidcore_ops4::surface_cvs::*;
    pub use ::solidcore_ops6::surface_cvs::*;
    pub use solidcore::nurbs::net_check::CreaseRun;
    pub use solidcore::nurbs::net_check::GapLaw;
    pub use solidcore::nurbs::net_check::GapOutlier;
    pub use solidcore::nurbs::net_check::GapTrend;
    pub use solidcore::nurbs::net_check::NearPair;
    pub use solidcore::nurbs::net_check::NetFindings;
    pub use solidcore::nurbs::net_check::RunGap;
    pub use solidcore::nurbs::srf_basic::Direction;
    pub use solidcore::nurbs::srf_match::MatchOrder;
    pub use solidcore::nurbs::srf_match::MatchRows;
    pub use solidcore::nurbs::srf_match::SeamBounds;
    pub use solidcore::nurbs::srf_seam::SeamMismatch;
    pub mod relief {
        pub use ::solidcore_ops1::surface_cvs::relief::*;
        pub use ::solidcore_ops2::surface_cvs::relief::*;
        pub use ::solidcore_ops4::surface_cvs::relief::*;
        pub use solidcore::surface::relief_field::MIN_SPANS;
    }
    pub use solidcore::nurbs::offset_field::Lock as FieldLock;
    pub use solidcore::nurbs::offset_field::Locks as FieldLocks;
    pub use solidcore::nurbs::offset_field::OffsetField;
}
pub mod surface_intersection {
    pub use ::solidcore_ops1::surface_intersection::*;
    pub use ::solidcore_ops2::surface_intersection::*;
    pub use solidcore::intersect::patch::Method;
    pub use solidcore::intersect::patch::PatchSpec;
    pub use solidcore::intersect::patch::TouchPoint;
}
#[cfg(any(test, feature = "test-support"))]
pub mod sweep;
#[cfg(not(any(test, feature = "test-support")))]
pub mod sweep {
    pub use ::solidcore_ops1::sweep::*;
    pub use ::solidcore_ops2::sweep::*;
    pub use ::solidcore_ops3::sweep::*;
    pub use ::solidcore_ops4::sweep::*;
    pub use ::solidcore_ops6::sweep::*;
    pub use solidcore::curve::arc::Join;
    pub use solidcore::curve::arc::OnOneCircle;
    pub use solidcore::curve::path::PathCheck;
    pub use solidcore::geom::certified::Verdict;
    pub use solidcore::sweep::api_brep::TaperCornerRefusal as CornerRefusal;
    pub use solidcore::sweep::skin_round_walls::StationMap;
    pub mod railed {
        pub use ::solidcore_ops1::sweep::railed::*;
        pub use ::solidcore_ops4::sweep::railed::*;
        pub use solidcore::sweep::loft_rails::Tolerance;
    }
    pub use solidcore::sweep::loft_sections::SectionPoint as LoftSectionPoint;
    pub use solidcore::sweep::loft_sections::ShownConnector as LoftShownConnector;
    pub use solidcore::sweep::loft_sections::open::SpaceLoftMatch as LoftSpaceMatch;
    pub use solidcore::sweep::loft_sections::open::SpaceMatchedSection as LoftSpaceMatchedSection;
    pub use solidcore::sweep::loft_sections::open::SpaceSection as LoftSpaceSection;
    pub use solidcore::sweep::loft_sections::handles::EndArrows as LoftEndArrows;
    pub use solidcore::sweep::loft_sections::handles::EndArrowsGiven as LoftEndArrowsGiven;
    pub use solidcore::sweep::loft_sections::runs::RunSection as LoftRunSection;
    pub use solidcore::sweep::loft_sections::runs::SectionCurve as LoftCurve;
    pub use solidcore::sweep::loft_sections::runs::SectionRun as LoftRun;
    pub use solidcore::sweep::skin_ends::Leave as LoftLeave;
}
pub mod swept_volume {
    pub use ::solidcore_ops1::swept_volume::*;
    pub use ::solidcore_ops6::swept_volume::*;
    pub use solidcore::sweep::swept_volume::moves::Moves;
    pub use solidcore::sweep::swept_volume::Motion;
}
#[cfg(any(test, feature = "test-support"))]
pub mod tangent;
#[cfg(not(any(test, feature = "test-support")))]
pub mod tangent {
    pub use ::solidcore_ops1::tangent::*;
    pub use ::solidcore_ops3::tangent::*;
}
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
    pub use ::solidcore_ops1::methods::*;
    pub use ::solidcore_ops2::methods::*;
    pub use ::solidcore_ops3::methods::*;
    pub use ::solidcore_ops4::methods::*;
    pub use ::solidcore_ops5::methods::*;
    pub use ::solidcore_ops6::methods::*;
}
