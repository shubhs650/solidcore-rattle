// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::exact_pieces` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry5::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry6::surface::surface::exact_pieces::*;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_piece, partials_hull, NurbsCurve,
};
use crate::blend::fillet_section::interval::{cmax, cmin, Ivl};
use crate::blend::fillet_section::offset_box::{
    offset_crossed_knot_jumps, offset_partials_over_parts,
};
use crate::blend::fillet_section::series::{v_add, v_hull, v_scale, v_sub, V3, VZ};
use crate::blend::fillet_section::station::knot;
use crate::blend::fillet_section::station::span;
use crate::blend::fillet_section::station::Nurbs;
use crate::blend::fillet_section::station::Partials;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::error::blend::{BlendFailure, SectionProof};
use crate::error::nurbs::{BSplineFailure, NurbsFailure};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::ScaledZero as _;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::math::{NOW, NOZ};
use crate::surface::implicit::{curve_lies_on, AnalyticSupport, Implicit};
use crate::surface::surface::p1::SurfaceIntersectContext;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceIntersection, SurfaceKind};
use std::borrow::Cow;

/// Not upstream: the parts [`certified_lift`] reaches next, worked out ahead on worker
/// threads beside each other ([`crate::beside::work_beside`]). A part's enclosure is a
/// function of its two ends alone (the curves and the net are read only), so the enclosure a
/// worker works out is the one the lift would work out itself, bit for bit: the lift takes
/// them in its own order and decides every close, halving and refusal as before. Parts worked
/// out ahead that it never reaches (it refuses first) are dropped.
pub struct LiftAhead<'k> {
    k: &'k Kernel,
    /// Enclosures worked out ahead, by the part's ends' bits.
    ready: std::collections::HashMap<(u64, u64), Result<LiftPart>>,
    /// Whether parts are worked out ahead: `None` while the first are worked out one after
    /// another ([`LiftAhead::serial`] of them so far).
    on: Option<bool>,
    serial: usize,
}

impl<'k> LiftAhead<'k> {
    pub fn new(k: &'k Kernel) -> Self {
        Self {
            k,
            ready: std::collections::HashMap::new(),
            on: crate::beside::declines(k).then_some(false),
            serial: 0,
        }
    }

    /// The enclosure of the part `[a, b]`: worked out ahead, or by `eval` itself. Where it
    /// was not, the part and those next on `todo` (taken from its end) not yet worked out
    /// are worked out together first.
    pub fn take(
        &mut self,
        a: f64,
        b: f64,
        todo: &[(f64, f64, usize)],
        eval: &(impl Fn(f64, f64) -> Result<LiftPart> + Sync),
    ) -> Result<LiftPart> {
        let key = |x: f64, y: f64| (x.to_bits(), y.to_bits());
        if let Some(found) = self.ready.remove(&key(a, b)) {
            return found;
        }
        match self.on {
            Some(true) => {}
            Some(false) => return eval(a, b),
            None if self.serial < LIFT_AHEAD_AFTER => {
                self.serial += 1;
                return eval(a, b);
            }
            None => self.on = Some(true),
        }
        let mut batch = vec![(a, b)];
        for &(x, y, _) in todo.iter().rev() {
            if batch.len() >= LIFT_AHEAD_MOST {
                break;
            }
            if !self.ready.contains_key(&key(x, y)) {
                batch.push((x, y));
            }
        }
        if batch.len() < 2 {
            return eval(a, b);
        }
        let made = crate::beside::work_beside(self.k, batch.len(), |_, j| {
            let &(x, y) = batch.get(j)?;
            Some(eval(x, y))
        });
        let Some(made) = made else {
            self.on = Some(false);
            return eval(a, b);
        };
        for (&(x, y), (part, _)) in batch.iter().zip(made) {
            if let Some(part) = part {
                self.ready.insert(key(x, y), part);
            }
        }
        self.ready.remove(&key(a, b)).unwrap_or_else(|| eval(a, b))
    }
}
