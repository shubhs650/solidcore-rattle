// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition_box` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry8::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry9::blend::fillet_section::definition_box::*;

use super::certificate::{
    every_crossing_face_held, feet_cross_a_knot, gn_enclose_on_held_pieces, gn_enclose_over_using,
    gn_w_root, is_foot_past_domain_end, knot_cuts, law_series, no_part_of_the_box,
    onto_leader_ends, partials_hull, Enclosure, EndContinuation, GnLaw, NurbsCurve, SpanAt,
};
use super::definition::{t2_pow, tv_dot, T2Of, TvOf};
use super::feet_tm::Ft;
use super::form::{gn_form, gn_form_t, GnSectionForm};
use super::interval::{cmax, cmin, Ivl};
use super::section::{gn_equal_area_w, GN_MAX_ORDER, GN_THUMBWEIGHT_EQUAL_AREA};
use super::series::{Trunc, VSer, MAX_S, V3};
use super::station::{
    as_b_spline, gn_solve_station_with, knot, smax, Nurbs, Partials, StationOptions,
};
use super::tay::{gn_half_angle, gn_invert, gn_target, gn_wedge_cos, GnAreaCells, Tay, TAY};
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::NOW;
use crate::surface::procedural_blend::{ProceduralBlend, PROCEDURAL_BLEND_TYPE};
use crate::surface::surface::{Surface, SurfaceKind};
use std::sync::Arc;

pub mod rows;
