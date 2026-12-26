// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::curve_surface_gap` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry6::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry8::query::curve_surface_gap::*;
pub(crate) use ::solidcore_brep1::query::curve_surface_gap::*;

use crate::math::det;
use cad_geom::interval::{next_down, next_up};
use core::cell::{Cell, RefCell};
use std::collections::{btree_map::Entry, BTreeMap};

use crate::blend::fillet_section::certificate::{
    below_continuity, curve_derivs_over, curve_derivs_over_about, curve_derivs_over_centred,
    knot_cuts, partials_hull, past_one_low_line, EndContinuation, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::offset_box::{
    offset_and_base_partials_over_piece, offset_and_base_partials_over_piece_shifted,
    pw_is_far_from_origin,
};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::{
    as_b_spline, knot, nurbs_partials, span, Nurbs, Partials,
};
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::geom::certificates::{lock as certificates, Certificate, Rigor};
use crate::geom::nurbs_enclosure::{
    nurbs_partials_over_piece, partials_over_piece_memo, MiddleMemo, Shift,
};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::trim_row_gap::{
    bezier_chain, end_row, minus, norm_upper, point_of, psi_shift, row_lipschitz,
    row_piece_trim_gap_bound, swapped_uv,
};
use crate::surface::surface::Surface;
use crate::{Result, SolidError};

pub(crate) mod cone_residual {
    pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::cone_residual::*;
    pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::cone_residual::*;
}
pub(crate) mod polynomial_pieces {
    pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::polynomial_pieces::*;
    pub(crate) use ::solidcore_geometry8::query::curve_surface_gap::polynomial_pieces::*;
}
pub mod screw_cylinder_section;
