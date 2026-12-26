// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition_box` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::blend::fillet_section::definition_box::*;

use super::certificate::every_crossing_face_held;
use super::certificate::feet_cross_a_knot;
use super::certificate::is_foot_past_domain_end;
use super::certificate::knot_cuts;
use super::certificate::law_series;
use super::certificate::no_part_of_the_box;
use super::certificate::onto_leader_ends;
use super::certificate::partials_hull;
use super::certificate::Enclosure;
use super::certificate::EndContinuation;
use super::certificate::GnLaw;
use super::certificate::NurbsCurve;
use super::certificate::SpanAt;
use super::definition::{t2_pow, tv_dot, T2Of, TvOf};
use super::feet_tm::Ft;
use super::form::{gn_form, gn_form_t, GnSectionForm};
use super::interval::{cmax, cmin, Ivl};
use super::section::GN_MAX_ORDER;
use super::section::GN_THUMBWEIGHT_EQUAL_AREA;
use super::series::{Trunc, VSer, MAX_S, V3};
use super::station::knot;
use super::station::smax;
use super::station::Nurbs;
use super::station::Partials;
use super::station::StationOptions;
use super::tay::gn_half_angle;
use super::tay::gn_invert;
use super::tay::gn_target;
use super::tay::gn_wedge_cos;
use super::tay::Tay;
use super::tay::TAY;
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::NOW;
use crate::surface::procedural_blend::PROCEDURAL_BLEND_TYPE;
use std::sync::Arc;

pub mod rows;
