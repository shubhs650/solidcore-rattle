// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::certified_line` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_base::surface::surface::certified_line::*;
pub(crate) use ::solidcore_geometry2::surface::surface::certified_line::*;
pub(crate) use ::solidcore_geometry6::surface::surface::certified_line::*;
use crate::methods::*;
 // NaN-refusing tests

use crate::math::det;
use std::collections::BTreeMap;
use std::sync::Arc;

use crate::blend::fillet_section::interval::{cmax, cmin, round_down, round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::krawczyk::{
    contraction, inverse_of_columns2, inverse_of_columns3, k_operator, krawczyk_region, newton,
    plus_c_times, start_minus_y, Linearised, KRAWCZYK_STEPS,
};
use crate::geom::nurbs_enclosure::{nurbs_partials_over_box_about_memo, MiddleMemo};
use crate::geom::solution_array::{Contact, ContactId, SideRecord};
use crate::kernel::{CancelToken, Kernel, WorkCounters};
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::BSplineSurfaceForm;
use crate::surface::implicit::{side_bounds, Revolution, SideBound};
use crate::surface::surface::Surface;

/// Methods of [`LineNet`] that need more than its own crate has.
pub trait LineNetInGeometry8: Sized {
    fn of(k: &Kernel, surface: &Surface) -> Result<Option<Self>>;
}

impl LineNetInGeometry8 for LineNet {
    /// The net of `surface` when its net is the surface (the kinds of
    /// [`Surface::certified_bounding_box`], B-splines in power-basis form apart) and the
    /// enclosures take it (positive weights, knots and points that agree); `None` for any
    /// other surface, which keeps the guesses alone. A net fitted to a definition
    /// ([`Surface::net_is_fitted`]: a swept wall's, a Setback or Mixed corner's, kept by the
    /// evaluation copy a surface cache holds though the copy drops the definition) is not
    /// the surface: a root certified on it may lie within the bound of a line that misses
    /// the definition, so it gets no pass.
    ///
    /// # Errors
    ///
    /// Those of making a missing NURB.
    fn of(k: &Kernel, surface: &Surface) -> Result<Option<Self>> {
        if surface.net_is_fitted() {
            return Ok(None);
        }
        let Some(base) = surface.certified_net(k)? else {
            return Ok(None);
        };
        if base.form() == BSplineSurfaceForm::Polynomial {
            return Ok(None);
        }
        let Ok(net) = Nurbs::of(&base) else {
            return Ok(None);
        };
        let ends = |knots: &[f64], p: usize, n: usize| match (knots.get(p), knots.get(n)) {
            (Some(&a), Some(&b)) if a < b && a.is_finite() && b.is_finite() => Some([a, b]),
            _ => None,
        };
        let (Some(u), Some(v)) = (ends(&net.u, net.p, net.nu), ends(&net.v, net.q, net.nv)) else {
            return Ok(None);
        };
        // (a break is a crease of multiplicity above the degree)
        let breaks = [
            creases(&net.u, net.p.saturating_add(1), u),
            creases(&net.v, net.q.saturating_add(1), v),
        ];
        let creases = [creases(&net.u, net.p, u), creases(&net.v, net.q, v)];
        let revolved = Revolved::of(surface, &net);
        let form = revolved.and_then(|_| base.gw_nurb().cloned());
        let closes = [closes_exactly(&net, true), closes_exactly(&net, false)];
        let memo = NetMemo(k.memoize_curve_caches.then(|| shared_memo(&net)));
        Ok(Some(Self {
            net,
            range: [u, v],
            creases,
            breaks,
            revolved,
            form,
            closes,
            memo,
        }))
    }
}
