// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::geodesic_offset` has in this crate, besides all that the crates below have under this name.


use crate::error::SolidError;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::math::{Point2, Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;

pub const OP: &str = "curve::geodesic_offset";

/// The most Runge-Kutta steps along one geodesic.
pub const MAX_STEPS: usize = 4096;
/// The most stations along the curve.
pub const MAX_STATIONS: usize = 1025;
/// The stations the construction starts from.
pub const FIRST_STATIONS: usize = 17;
/// The steps the integration starts from.
pub const FIRST_STEPS: usize = 16;
/// The most steps, cuts at knot lines included, per step asked.
pub const MAX_CUTS: usize = 8;
/// The Newton corrections of a step's length to land on a knot line.
pub const NEWTON_CUTS: usize = 3;
/// A knot line this small a fraction of a step from either end is not cut at.
pub const CUT_MARGIN: f64 = 1e-9;

/// The most times [`geodesic_from`] runs a geodesic that stopped at a side short of half its
/// length again, twice as far as it got: each run at most halves the length, and 2^64 is past any
/// ratio of finite lengths a tolerance resolves.
pub const EXIT_HALVINGS: usize = 64;

/// The reason of an offset whose geodesics run out of the surface's parameter box ([`leaves`]).
pub const LEAVES: &str = "the offset leaves the surface: a geodesic runs out of its parameter box";
/// The reason of an offset past the curve's radius of curvature on the surface, whose ends run
/// back against the curve ([`geodesic_offset`]).
const FOLDS: &str =
    "the offset folds over itself: the distance is past the curve's radius of curvature on the surface";

/// A geodesic leaving the surface's parameter box.
pub fn leaves() -> GeodesicError {
    GeodesicError::Overrun(Overrun::Leaves)
}

/// How an offset ran too far for its surface: a shorter distance may not.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Overrun {
    /// The distance is past the curve's radius of curvature on the surface: the offset folds
    /// over itself.
    Folds,
    /// A geodesic runs out of the surface's parameter box.
    Leaves,
}

impl Overrun {
    /// The reason this module gives the overrun, in the kernel's words.
    #[must_use]
    pub const fn reason(self) -> &'static str {
        match self {
            Overrun::Folds => FOLDS,
            Overrun::Leaves => LEAVES,
        }
    }
}

/// The refusal of this module's offsets and geodesics: one of its own overruns, typed, so a
/// caller that extends by the distance names it as an extension too long
/// ([`crate::surface::extend::ExtendRefusal`]) by its variant; or any other of the kernel's. As
/// a [`SolidError`] an overrun is the `InvalidInput` of this module's operation with its reason
/// ([`Overrun::reason`], [`GeodesicError::into_solid_error`]), so it reads as it always did.
///
/// Neither way is a `From`: a kernel refusal becomes one by `map_err(GeodesicError::Kernel)`,
/// and one becomes a [`SolidError`] by [`GeodesicError::into_solid_error`]. Closures in the
/// crate that use `?` and end in `Ok(())` (`with_mark_lock`'s, for one) infer their error as
/// the one type `SolidError` converts both to and from; a second such type would leave them
/// none.
#[derive(Debug)]
pub enum GeodesicError {
    /// The distance too long for the surface.
    Overrun(Overrun),
    /// Any other refusal: bad input, a singular surface, no convergence, a cancelled run.
    Kernel(SolidError),
}

impl GeodesicError {
    /// The refusal as the kernel's: an overrun is the `InvalidInput` of this module's operation
    /// with its reason, any other the kernel's own.
    #[must_use]
    pub fn into_solid_error(self) -> SolidError {
        match self {
            GeodesicError::Overrun(o) => SolidError::invalid_input(OP, o.reason()),
            GeodesicError::Kernel(e) => e,
        }
    }
}

impl std::fmt::Display for GeodesicError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            GeodesicError::Overrun(o) => {
                std::fmt::Display::fmt(&SolidError::invalid_input(OP, o.reason()), f)
            }
            GeodesicError::Kernel(e) => std::fmt::Display::fmt(e, f),
        }
    }
}

impl std::error::Error for GeodesicError {}

/// The results of this module: its refusals typed ([`GeodesicError`]).
pub type Result<T> = std::result::Result<T, GeodesicError>;

pub fn invalid(reason: &'static str) -> GeodesicError {
    GeodesicError::Kernel(SolidError::invalid_input(OP, reason))
}

/// Which side of a curve on a surface the offset lies on, about the surface's own normal
/// (`S_u x S_v`): to the left of the curve's direction of travel (`n x t`), or to the right.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// `n x t`.
    Left,
    /// `-(n x t)`.
    Right,
}

/// The parameters of `count` stations evenly spread over `ivl`, its ends included: where
/// [`geodesic_offset`] shoots its geodesics.
#[allow(clippy::cast_precision_loss)] // at most MAX_STATIONS
pub fn station_params(ivl: &Extent1d, count: usize) -> Vec<f64> {
    let steps = count.saturating_sub(1) as f64;
    (0..count).map(|i| ivl.evaluate(i as f64 / steps)).collect()
}

/// The most whole periods a periodic parameter's way may lie from a knot (2^20): past it a
/// knot's copy `kn + m * period` is no longer resolved well (and at 2^53 periods `m + 1` is `m`),
/// so the lookup refuses the way rather than cut on the wrong copy.
const MAX_TURNS: f64 = 1_048_576.0;

/// The copies of one knot looked at from `x0` on, the one at or behind `x0` included: the first
/// past the sliver at `x0` is the knot's first crossing.
const KNOT_COPIES: u32 = 4;

/// The fraction of the way from `x0` to `x1` (up to `reach` times the way, past a sliver at
/// `x0`) where the first of `knots` lies, and its value there: on a periodic parameter
/// (`period` more than 0) the knots' copies a whole period on count too, each knot's copies
/// taken from `x0` on in the direction of travel.
///
/// # Errors
/// `InvalidInput` on a periodic parameter whose way lies more than [`MAX_TURNS`] periods from a
/// knot (a geodesic winding that often round the surface).
pub fn knot_on_way(
    x0: f64,
    x1: f64,
    reach: f64,
    knots: &[f64],
    period: f64,
) -> Result<Option<(f64, f64)>> {
    let dx = x1 - x0;
    if dx == 0.0 || !dx.is_finite() {
        return Ok(None);
    }
    let far = x0 + reach * dx;
    let mut best: Option<(f64, f64)> = None;
    let mut take = |at: f64| {
        let f = (at - x0) / dx;
        if f > CUT_MARGIN && f <= reach && best.is_none_or(|(b, _)| f < b) {
            best = Some((f, at));
        }
        f > CUT_MARGIN
    };
    for &kn in knots {
        if period > 0.0 {
            let (from, to) = ((x0 - kn) / period, (far - kn) / period);
            #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
            if !(from.abs() <= MAX_TURNS && to.abs() <= MAX_TURNS) {
                return Err(invalid(
                    "a geodesic winding more than 2^20 times round a periodic surface: the distance is too long for the surface's period",
                ));
            }
            // the copy at or behind x0, then on toward x1
            let (start, step) = if dx > 0.0 {
                (from.floor(), 1.0)
            } else {
                (from.ceil(), -1.0)
            };
            for i in 0..KNOT_COPIES {
                if take(kn + (start + step * f64::from(i)) * period) {
                    break;
                }
            }
        } else {
            take(kn);
        }
    }
    Ok(best)
}

/// The surface's derivatives to second order at a point.
pub struct Derivs {
    pub p: Point3,
    pub su: Vec3,
    pub sv: Vec3,
    pub suu: Vec3,
    pub suv: Vec3,
    pub svv: Vec3,
}
