// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry4::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::certificate::*;

use super::definition_box::GnDefFace;
use super::definition_box::GnDefs;
use super::form::{binom, gn_form_normalized, GnSectionFormT};
use super::interval::{cmax, cmin, round_down, round_up, Ivl};
use super::series::{GnScalar, Ser, Trunc, VSer, MAX_E, MAX_S, TAYLOR, VZ};
use super::shared_profile::{SharedProfile, StationRule};
use super::station::gn_evaluate_point_ref;
use super::station::gn_evaluate_vn;
use super::station::gn_jacobian_ref;
use super::station::gn_top_jets;
use super::station::knot;
use super::station::smax;
use super::station::solve4;
use super::station::span;
use super::station::GnIncremental;
use super::station::GnStation;
use super::station::GnSystem;
use super::station::Nurbs;
use super::station::Partials;
use super::station::StationOptions;
use super::tay::{
    gn_half_angle, gn_invert, gn_target, tay_sqrt, GnAreaCells, Ring, Tay, TayN, TayScalar, TAY,
};
use super::taylor_model::{Tm, TmN};
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Result, SolidError};
use crate::geom::krawczyk::{contraction_in, k_operator, radii_in};
pub(crate) use crate::geom::nurbs_enclosure::{
    at1, below_continuity, knot_cuts, partials_hull, partials_over_piece, pw_at, Shift, IZ,
};
pub(crate) use crate::geom::nurbs_enclosure::{
    nurbs_partials_over_box, nurbs_partials_over_box_about, nurbs_partials_over_box_centred,
    nurbs_partials_over_piece, nurbs_partials_over_piece_about,
};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BSplineCurve;
pub(crate) use crate::nurbs::curve_enclosure::{
    curve_derivs_over, curve_derivs_over_about, curve_derivs_over_centred, NurbsCurve,
};
use crate::surface::surface::Surface;

/// Not upstream: the feet's Taylor models of a level's pieces ([`take_tight`], each from the
/// piece's inputs alone) worked out ahead on worker threads beside each other
/// ([`crate::beside::work_beside`]), a batch of up to [`pieces_ahead_batch`] of the pieces
/// `which` lists from the one the level needs next. A worker's are the ones the level would
/// take, bit for bit: the level takes them in its own order, adds the work each counted as
/// it takes it, and decides every piece as before; those past a piece where it stops are
/// dropped, their work not counted. Nothing is worked out ahead for fewer than
/// [`PIECES_AHEAD_FROM`] pieces or where the helper declines
/// ([`crate::beside::declines_within`], as for [`PiecesAhead`]).
pub struct FeetAhead<'a, 'l> {
    pub k: &'a Kernel,
    pub ft: FeetTm<'a, 'l>,
    pub which: Vec<usize>,
    pub on: bool,
    /// The batch held, by piece.
    pub held: Vec<(usize, Option<FeetMade>)>,
}

impl<'a, 'l> FeetAhead<'a, 'l> {
    pub fn new<'c: 'a>(k: &'a Kernel, fc: &FeetCtx<'c, 'l>, which: Vec<usize>) -> Self {
        // a blend by its definition caches the stations it solves in its own copy, one
        // for the span: its models are taken in the level's order, not ahead
        let on = which.len() >= PIECES_AHEAD_FROM
            && fc.defs.is_none()
            && !crate::beside::declines_within(k);
        Self {
            k,
            ft: FeetTm::of(fc),
            which,
            on,
            held: Vec::new(),
        }
    }
}
