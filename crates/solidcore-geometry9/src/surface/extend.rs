// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::extend::*;
pub(crate) use ::solidcore_geometry3::surface::extend::*;
pub(crate) use ::solidcore_geometry4::surface::extend::*;
pub(crate) use ::solidcore_geometry5::surface::extend::*;
pub(crate) use ::solidcore_geometry6::surface::extend::*;
pub(crate) use ::solidcore_geometry7::surface::extend::*;
pub(crate) use ::solidcore_geometry8::surface::extend::*;
use crate::methods::*;

use crate::math::det;
use std::cell::Cell;

use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::scaled_zero2;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO_PARAM;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::bezier::product_matrix;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::gamma;
use crate::nurbs::math::{CPoint, RealMatrix, NOW};
use crate::nurbs::srf_basic::{Direction, Surface as Net};
use crate::nurbs::srf_tool::p1::insert_knot;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::side::{Across, BoxSide};
use crate::surface::surface::{Surface, SurfaceKind};

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9: Sized {
    fn continuity_at(
        &self,
        k: &Kernel,
        side: BoxSide,
        how: Continuity,
    ) -> Result<Continuity>;
}

impl SurfaceInGeometry9 for Surface {
    /// `how`, for side `side` of this surface: Ruled for Tangent where the form's rows are
    /// straight (module docs), `how` itself anywhere else. Read on the source where several
    /// sides are extended in turn: a side extended as Ruled past the rows' reach is in the
    /// product form, whose rows across are not each straight, though its lines are.
    fn continuity_at(
        &self,
        k: &Kernel,
        side: BoxSide,
        how: Continuity,
    ) -> Result<Continuity> {
        if how != Continuity::Tangent {
            return Ok(how);
        }
        let form = crate::blend::fillet_section::station::as_b_spline(k, self)?;
        let straight = form
            .as_ref()
            .and_then(|f| f.gw_nurb())
            .and_then(|net| Local::of(net, side).ok())
            .is_some_and(|source| source.is_straight());
        Ok(if straight { Continuity::Ruled } else { how })
    }
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part2: Sized {
    fn natural_turn_across(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        at: &Extent2d,
        side: BoxSide,
    ) -> Result<Option<Turn>>;
}

impl SurfaceInGeometry9Part2 for Surface {
    /// Where Natural closes a full turn on the edge rows of side `side` of the form's box
    /// `dom`, the length measured at `at`'s middle ([`turn_across`]), on a B-spline's own net:
    /// `None` for any other kind (an analytic's turn is its label's, [`Surface::continued`])
    /// and where the side is not its form's clamped end.
    fn natural_turn_across(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        at: &Extent2d,
        side: BoxSide,
    ) -> Result<Option<Turn>> {
        let SurfaceKind::BSpline(b) = self.kind() else {
            return Ok(None);
        };
        let Some(net) = b.gw_nurb() else {
            return Ok(None);
        };
        let Ok(source) = Local::of(net, side) else {
            return Ok(None);
        };
        let end = if side.is_high() {
            source.end()?
        } else {
            -source.end()?
        };
        if side.at(dom) != end {
            return Ok(None);
        }
        turn_across(k, net, &source, at, side)
    }
}

/// Where Natural closes a full turn on the side's edge rows of `source`
/// ([`Local::natural_turn`]), the length across measured at `at`'s middle. `None` where it is
/// not proved: no edge row is one ellipse's arc, the turn is past the continuation's reach,
/// the extension there is not made or its length not measured to a converged enclosure. The
/// probe's own failures are that too (it decides nothing the ask did not), but for a
/// cancellation or an unported path.
pub fn turn_across(
    k: &Kernel,
    net: &Net,
    source: &Local,
    at: &Extent2d,
    side: BoxSide,
) -> Result<Option<Turn>> {
    let probe = || -> Result<Option<Turn>> {
        let Some(e) = source.natural_turn()? else {
            return Ok(None);
        };
        if e < source.least_step()? {
            return Ok(Some(Turn::Closed));
        }
        let Some(grown) = source.extended(Continuity::Natural, e)? else {
            return Ok(None);
        };
        if !grown.is_finite() {
            return Ok(None);
        }
        let out = grown.surface(side)?;
        let Some(made) = extension_surface(net, &out) else {
            return Ok(None);
        };
        let a = Surface::from(made).length_across_side(k, at, side, REL)?;
        let (lower, upper) = (a.enclosure.lower, a.enclosure.upper);
        Ok((a.converged && lower > 0.0 && upper.is_finite()).then_some(Turn::Across(lower, upper)))
    };
    match probe() {
        Err(e) if e.is_unported() || e.is_cancelled() => Err(e),
        Err(_) => Ok(None),
        ok => ok,
    }
}

pub(crate) mod analytic {
    pub(crate) use ::solidcore_geometry5::surface::extend::analytic::*;
    pub(crate) use ::solidcore_geometry7::surface::extend::analytic::*;
}
pub(crate) mod blend {
    pub(crate) use ::solidcore_geometry5::surface::extend::blend::*;
    pub(crate) use ::solidcore_geometry7::surface::extend::blend::*;
}
pub(crate) mod measure {
    pub(crate) use ::solidcore_geometry3::surface::extend::measure::*;
    pub(crate) use ::solidcore_geometry4::surface::extend::measure::*;
}
pub(crate) mod sides {
    pub(crate) use ::solidcore_geometry5::surface::extend::sides::*;
    pub(crate) use ::solidcore_geometry7::surface::extend::sides::*;
}
pub(crate) use sides::round_the_axis;
pub(crate) use sides::{AxisRun, ExtendedSides, SideExtension};
