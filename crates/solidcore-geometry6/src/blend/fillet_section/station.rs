// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::station` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::station::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::station::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_section::station::*;
use crate::methods::*;

use std::borrow::Cow;
use std::sync::Arc;

use super::interval::Ivl;
use super::series::{inv_sqrt_scalar, GnScalar, InvSqrtSeries, Ser, Trunc, VSer, MAX_K, MAX_S, V3};
use super::shared_profile::StationRule;
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::{NurbCell, SurfParamType};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
pub(crate) use crate::nurbs::curve_enclosure::{ders_basis_flat, knot, span, Mat};
pub(crate) use crate::nurbs::curve_enclosure::{ders_basis_into, MAX_STACK_DEG};
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOW;
use crate::nurbs::nurbs_crv::MAX_DERIV;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::{Surface, SurfaceKind};

/// Not upstream: the [`Nurbs`] of the B-spline surfaces a kernel's station solves read last
/// (`Kernel::station_nurbs`), each kept with its surface's NURB cell. [`Nurbs::of`] reads
/// only the NURB, and a cell's NURB is set once and never changed in place while the memo
/// holds the cell (an edit detaches a shared cell first), so a hit is what [`Nurbs::of`]
/// gives now. A surface whose NURB is made afresh for each read (a plane's, from its
/// placement) has a new cell each time and only misses.
#[derive(Debug, Default)]
pub struct NurbsMemo {
    kept: Vec<(NurbCell, Arc<Nurbs>)>,
    next: usize,
    /// [`knot_line_turns_memo`]'s answers: the net (held, so its address names it while
    /// kept), the line's direction, the knot's bits and the other parameter's span.
    turns: Vec<KnotTurn>,
    turns_next: usize,
}

/// [`knot_line_turns`] of a net [`NurbsMemo::of`] gave, from `k`'s memo where it was asked
/// before. Its answer depends on `at` only through the span of the other parameter holding
/// it, and on the net only through its values, which an `Arc` the memo holds keeps, so a
/// hit is what [`knot_line_turns`] gives now. A definition asks it at every evaluation
/// ([`foot_pieces`]), with the same few lines and spans.
#[must_use]
pub fn knot_line_turns_memo(k: &Kernel, n: &Arc<Nurbs>, c: usize, kn: f64, at: f64) -> bool {
    let (ov, q, ocount) = if c == 0 {
        (&n.v, n.q, n.nv)
    } else {
        (&n.u, n.p, n.nu)
    };
    let key = (c, kn.to_bits(), span(ov, q, ocount, at));
    if let Some(&(_, _, hit)) = k
        .station_nurbs
        .borrow()
        .turns
        .iter()
        .find(|(m, mk, _)| Arc::ptr_eq(m, n) && *mk == key)
    {
        return hit;
    }
    let turns = knot_line_turns(n, c, kn, at);
    let mut memo = k.station_nurbs.borrow_mut();
    let slot = memo.turns_next;
    memo.turns_next = (slot + 1) % TURNS_MEMO;
    let entry = (Arc::clone(n), key, turns);
    if let Some(e) = memo.turns.get_mut(slot) {
        *e = entry;
    } else {
        memo.turns.push(entry);
    }
    turns
}

impl NurbsMemo {
    /// [`Nurbs::of`] `s`, from `k`'s memo where it read `s`'s NURB before.
    ///
    /// # Errors
    ///
    /// Those of [`Nurbs::of`].
    pub fn of(k: &Kernel, s: &BSplineSurface) -> Result<Arc<Nurbs>> {
        let slot = &s.nurb;
        if let Some(hit) = k
            .station_nurbs
            .borrow()
            .kept
            .iter()
            .find(|(cell, _)| slot.is_cell(cell))
            .map(|(_, n)| Arc::clone(n))
        {
            return Ok(hit);
        }
        let n = Arc::new(Nurbs::of(s)?);
        // (only a NURB that is there: an empty cell can still be filled)
        if slot.is_some() {
            let mut memo = k.station_nurbs.borrow_mut();
            let at = memo.next;
            memo.next = (at + 1) % NURBS_MEMO;
            let entry = (slot.cell(), Arc::clone(&n));
            if let Some(e) = memo.kept.get_mut(at) {
                *e = entry;
            } else {
                memo.kept.push(entry);
            }
        }
        Ok(n)
    }
}

/// Whether `face` may turn across a knot line of its net: only a stored B-spline surface.
/// Every other kind is smooth by its type, though its net's knots may be full (a rational
/// circle's quarter knots are G1 lines of multiplicity 2 on a degree-2 net), and a support
/// that is a definition is solved on S, not its net, whose knot lines are the stations
/// ([`surface_partials_pinned`] takes no pin there).
#[must_use]
pub fn may_kink(face: &Surface) -> bool {
    matches!(face.kind(), SurfaceKind::BSpline(_))
}
