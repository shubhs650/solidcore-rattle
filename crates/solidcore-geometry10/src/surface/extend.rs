// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::extend::*;
pub(crate) use ::solidcore_geometry3::surface::extend::*;
pub(crate) use ::solidcore_geometry4::surface::extend::*;
pub(crate) use ::solidcore_geometry5::surface::extend::*;
pub(crate) use ::solidcore_geometry6::surface::extend::*;
pub(crate) use ::solidcore_geometry7::surface::extend::*;
pub(crate) use ::solidcore_geometry8::surface::extend::*;
pub(crate) use ::solidcore_geometry9::surface::extend::*;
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
pub trait SurfaceInGeometry10Part2: Sized {
    fn extended_by_distance(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        side: BoxSide,
        how: Continuity,
        distance: f64,
    ) -> Result<Option<Extended>>;
    fn extended_by_distance_at(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        at: &Extent2d,
        side: BoxSide,
        how: Continuity,
        distance: f64,
    ) -> Result<Option<Extended>>;
    #[allow(clippy::too_many_arguments)]
    fn extended_by_distance_from(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        at: &Extent2d,
        side: BoxSide,
        how: Continuity,
        distance: f64,
        from: Option<&Surface>,
    ) -> Result<Option<Extended>>;
}

impl SurfaceInGeometry10Part2 for Surface {
    /// The surface continued `distance` past side `side` of its face box `dom` (in its NURBS
    /// parameters) as `how` says, exactly (module docs): the result with (a) its bound against
    /// the source and (b) its across length's enclosure, within `max(1e-9 distance, the
    /// enclosure's width)` of `distance`, its truncation part at most `1e-9 distance` and its
    /// rounding part at most `1e-6 distance`. A B-spline extension is past the side of the
    /// surface's B-spline form, which `dom`'s side must be (the face its whole box there).
    ///
    /// `None` where the distance is below the side's resolution ([`below_resolution`]): the
    /// shortest extension the side's knot can carry is proved past it, so no extension is
    /// made and the surface is used as it is. The same rule holds for an analytic widened on
    /// its own parameters (Natural, or straight across the side) where the face box ends at
    /// its form's end.
    ///
    /// # Errors
    ///
    /// - `InvalidInput`: a distance not finite and positive; a side not the form's end; a
    ///   form moved off its analytic label; a form not clamped at the side;
    /// - `Unsupported`: a kind with no exact B-spline form here (a curve bounded, STEP or
    ///   in-volume surface); an offset surface is the offset of its base extended
    ///   (`offset_extended`), with its base's errors; a procedural blend is extended by its
    ///   definition (`blend`: across its section continued, along its spine by a span of its
    ///   construction), refused for a G^n section across, a net cut across or turned, or a
    ///   side that is not its definition's end station;
    /// - [`SolidError::ExtendRefused`]: a weight would not be positive, with a distance whose
    ///   weights are ([`ExtendRefusal::WeightVanishes`]); Natural past the full turn of the
    ///   ellipse a side's edge row is proved an arc of, with the length across to it
    ///   ([`ExtendRefusal::OverATurn`]); the length at the distance not
    ///   measurable to the stop, with the longest distance found that is
    ///   ([`ExtendRefusal::NotExact`]);
    /// - `NotConverged`: the distance not bracketed or not met;
    /// - those of [`Surface::continued`], [`Surface::length_across_side`] and knot insertion.
    fn extended_by_distance(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        side: BoxSide,
        how: Continuity,
        distance: f64,
    ) -> Result<Option<Extended>> {
        self.extended_by_distance_at(k, dom, dom, side, how, distance)
    }

    /// [`Surface::extended_by_distance`] with the length across measured at the middle of
    /// `at`'s side (the same side coordinate as `dom`'s) rather than `dom`'s: where earlier
    /// sides grew the box, `at` is the face's own extent along the side, so the distance is
    /// met at the face, not where the surface has grown ([`Surface::extended_sides`]).
    fn extended_by_distance_at(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        at: &Extent2d,
        side: BoxSide,
        how: Continuity,
        distance: f64,
    ) -> Result<Option<Extended>> {
        self.extended_by_distance_from(k, dom, at, side, how, distance, None)
    }

    /// [`Surface::extended_by_distance_at`] with the bound of a procedural blend's extension
    /// measured on `from`: the surface as it stood before the sides of this side's direction
    /// grew ([`Surface::extended_sides`] extends the two sides of a direction in turn). Its
    /// net is this surface's over its own box, bit for bit, so its bound holds there; the
    /// bound past this side grows from it ([`blend::blend_extended`]), not from the bound the
    /// opposite side's extension proved, which already grew once. `None`: this surface.
    #[allow(clippy::too_many_arguments)]
    fn extended_by_distance_from(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        at: &Extent2d,
        side: BoxSide,
        how: Continuity,
        distance: f64,
        from: Option<&Surface>,
    ) -> Result<Option<Extended>> {
        if !(distance.is_finite() && distance > 0.0) {
            return Err(SolidError::invalid_input(
                OP,
                "the distance is not finite and positive",
            ));
        }
        if let SurfaceKind::OffsetSurface(o) = self.kind() {
            return offset_extended(k, o, dom, at, side, how, distance, from);
        }
        if let SurfaceKind::ProceduralBlend(pb) = self.kind() {
            let from = match from.map(Surface::kind) {
                Some(SurfaceKind::ProceduralBlend(source)) => source,
                _ => pb,
            };
            return blend::blend_extended(k, pb, from, dom, at, side, distance);
        }
        let analytic = AnalyticSupport::of(self).is_some();
        let form = crate::blend::fillet_section::station::as_b_spline(k, self)?.ok_or(
            SolidError::Unsupported {
                operation: OP,
                reason: "the surface has no exact B-spline form",
            },
        )?;
        // the caller's surface's own NURB (a B-spline whose data was never read or set has none)
        let net = form.gw_nurb().ok_or_else(|| {
            Failure::new(OP, SurfaceFailure::NoNurb)
                .with_status(SM_ERR)
                .into_error()
        })?;
        let degree = if side.is_u() { net.p() } else { net.q() };
        let local = Local::of(net, side);
        // straight rows: the mirror and Ruled are the same lines, and Ruled's form of them is
        // not held back by growing weights
        let how = match &local {
            Ok(source) if how == Continuity::Tangent && source.is_straight() => Continuity::Ruled,
            _ => how,
        };
        let fixed = side.at(dom);
        let made = |source: &Local, product: bool, e: f64| -> Result<Option<Made>> {
            let grown = if product {
                Some(source.ruled_product(e)?).filter(Local::is_positive)
            } else {
                source.extended(how, e)?
            };
            let Some(grown) = grown else {
                return Ok(None);
            };
            // a net that overflowed is no extension to measure: unproved, not refused
            if !grown.is_finite() {
                return Ok(Some((None, f64::INFINITY)));
            }
            let bound = grown.bound();
            let out = grown.surface(side)?;
            let Some(made) = extension_surface(net, &out) else {
                return Ok(Some((None, f64::INFINITY)));
            };
            Ok(Some((Some(Surface::from(made)), bound)))
        };
        // a length past the measure's leaf budget is no measurement, as a leaf not converged
        let across = |m: &Option<Surface>| match m
            .as_ref()
            .map(|s| s.length_across_side(k, at, side, REL))
        {
            None | Some(Err(SolidError::NotConverged { .. })) => Ok(None),
            Some(Ok(a)) => Ok(Some(a)),
            Some(Err(e)) => Err(e),
        };
        if analytic && (how == Continuity::Natural || degree == 1) {
            // the one rule on every path: a distance the side's least step is proved past
            // is below its resolution, the side left as it is (where the face box ends at
            // the form's end, the step its knot can carry; inside the form the widening
            // moves the box alone and has no such step). Where the form gives no local
            // view of the side (not clamped there), there is no such step to test, and the
            // widening needs none.
            if let Ok(source) = &local {
                let end = if side.is_high() {
                    source.end()?
                } else {
                    -source.end()?
                };
                if fixed == end
                    && below_least_step(&|e| made(source, false, e), &across, source, distance)?
                {
                    return Ok(None);
                }
            }
            // proved once, by the continuation
            return widened(k, self, dom, side, distance).map(Some);
        }
        let source = local?;
        let end = if side.is_high() {
            source.end()?
        } else {
            -source.end()?
        };
        if analytic {
            AnalyticSupport::check(k, self)?;
        }
        if fixed != end {
            return Err(SolidError::invalid_input(
                OP,
                "the side is not the end of the surface's B-spline form",
            ));
        }
        // Natural keeps each row on its last span's conic, and an ellipse closes: past the
        // turn a side's edge row leaves open, the sheet would run over its own start
        // (solidcore#3481). Refused there, as an analytic's turn is (`continued`), naming the
        // length across at the turn; where that is not proved, the ask goes on as before. A
        // distance below the side's resolution is no extension, as on every path.
        if how == Continuity::Natural {
            let named = match turn_across(k, net, &source, at, side)? {
                Some(Turn::Closed) => Some(None),
                Some(Turn::Across(lower, upper)) if distance > upper => Some(Some(lower)),
                _ => None,
            };
            if let Some(named) = named {
                if below_least_step(&|e| made(&source, false, e), &across, &source, distance)? {
                    return Ok(None);
                }
                return Err(SolidError::ExtendRefused {
                    operation: OP,
                    refusal: ExtendRefusal::OverATurn,
                    distance: named,
                });
            }
        }
        let solved = match solve(&|e| made(&source, false, e), &across, &source, distance) {
            // past the rows' reach: the ruled surface itself (#2878), or the refusal naming
            // the longer of the two forms' distances
            Err(SolidError::ExtendRefused {
                refusal: ExtendRefusal::NotExact,
                distance: named,
                ..
            }) if how == Continuity::Ruled && source.has_product_form() => {
                match solve(&|e| made(&source, true, e), &across, &source, distance) {
                    Err(SolidError::ExtendRefused {
                        refusal: ExtendRefusal::NotExact,
                        distance: reached,
                        ..
                    }) => Err(not_exact(match (named, reached) {
                        (Some(x), Some(y)) => Some(x.max(y)),
                        (x, y) => x.or(y),
                    })),
                    other => other,
                }
            }
            other => other,
        };
        let Some(((surface, extension), enclosure)) = solved? else {
            return Ok(None);
        };
        let surface = surface.ok_or_else(op_err)?;
        // a bound that is not finite certifies nothing of the extension (its net's rounding
        // ran away, as near a vanishing weight): not exact (the solve met none such)
        if !extension.is_finite() {
            return Err(not_exact(None));
        }
        // (a): the source's net and knots, bit for bit, over its box; the Ruled product form
        // writes the source of degree 2 q across, within its rounding bound (#2878)
        let SurfaceKind::BSpline(b) = surface.kind() else {
            return Err(SolidError::port_invariant(
                OP,
                "the extension is not a B-spline",
            ));
        };
        let out = b.gw_nurb().ok_or_else(|| {
            SolidError::surface(
                OP,
                SurfaceFailure::Defect {
                    why: "the extension has no NURB, though the continuation built it from a NURB",
                },
            )
        })?;
        let regraded = if side.is_u() {
            out.q() != net.q()
        } else {
            out.p() != net.p()
        };
        if !regraded && !keeps(net, out, side)? {
            return Err(SolidError::port_invariant(
                OP,
                "the extension moved the source's net",
            ));
        }
        Ok(Some(Extended {
            surface,
            source: if regraded {
                source.product_source_bound()?
            } else {
                0.0
            },
            extension,
            across: enclosure,
            dom: *dom,
            sides: BoxSide::ALL,
        }))
    }
}

/// An offset surface extended: the offset, by the same distance, of its base extended past
/// the same side by the same rule ([`Surface::extended_by_distance`] on the base, over the
/// same parameters: an offset surface is parametrised by its base). Exact by construction:
/// the result is the offset surface of that base, so its bounds are the base's: (a) over the
/// source's box (0, or the base's own for the Ruled product form), the extension's
/// construction bound, and the length across the side measured on the base (the offset's own
/// length across differs from it by the offset's curvature term, which this does not
/// measure). `from`, the offset as it stood before this direction's sides grew, is measured
/// on its base, as the offset is.
#[allow(clippy::too_many_arguments)]
fn offset_extended(
    k: &Kernel,
    o: &OffsetSurface,
    dom: &Extent2d,
    at: &Extent2d,
    side: BoxSide,
    how: Continuity,
    distance: f64,
    from: Option<&Surface>,
) -> Result<Option<Extended>> {
    let from = from.map(|f| match f.kind() {
        SurfaceKind::OffsetSurface(fo) => fo.base_surface(),
        _ => f,
    });
    let Some(base) = o
        .base_surface()
        .extended_by_distance_from(k, dom, at, side, how, distance, from)?
    else {
        return Ok(None);
    };
    let surface = Surface::from(OffsetSurface::new(
        k,
        o.offset_distance(),
        base.surface,
        true,
        SS_UNKNOWN,
    )?);
    Ok(Some(Extended { surface, ..base }))
}

/// Natural on an analytic: the same surface widened, its face box on its own parameters and
/// the across length measured there.
fn widened(
    k: &Kernel,
    s: &Surface,
    dom: &Extent2d,
    side: BoxSide,
    distance: f64,
) -> Result<Extended> {
    let grown = s.continued(k, dom, side, distance)?;
    let map = |uv: Point2| -> Result<Point2> {
        grown.convert_uv_from_step_to_nurbs(k, s.convert_uv_from_nurbs_to_step(k, uv)?)
    };
    let (a, b) = (map(dom.min())?, map(dom.max())?);
    let on = Extent2d::from_bounds(a.x.min(b.x), a.y.min(b.y), a.x.max(b.x), a.y.max(b.y));
    // the side each side of the face maps to: the one of the same direction nearer its middle
    let mut sides = BoxSide::ALL;
    for (to, from) in sides.iter_mut().zip(BoxSide::ALL) {
        let mid = map(from.point(dom, 0.5))?;
        let at = if from.is_u() { mid.x } else { mid.y };
        let (lo, hi) = if from.is_u() {
            (BoxSide::UMin, BoxSide::UMax)
        } else {
            (BoxSide::VMin, BoxSide::VMax)
        };
        *to = if (at - hi.at(&on)).abs() <= (at - lo.at(&on)).abs() {
            hi
        } else {
            lo
        };
    }
    let to = BoxSide::ALL
        .iter()
        .position(|&x| x == side)
        .and_then(|i| sides.get(i))
        .copied()
        .ok_or_else(op_err)?;
    // Keep the existing stored-net resolution allowance unchanged. Use the general
    // integrator where it certifies the distance; where its position-sized resolution
    // cannot, the analytic's local chord/arc can, at the same construction.
    let mut across = grown.length_across_side(k, &on, to, REL)?;
    if !matches!(says(Some(&across), 0.0, distance), Says::Met) {
        let mut local = analytic::widened_across(k, (s, dom, side), (&grown, &on, to))?;
        local.resolution = across.resolution;
        if !matches!(says(Some(&local), 0.0, distance), Says::Met) {
            return Err(not_exact(None));
        }
        across = local;
    }
    // the widened's length across is the distance, checked as any extension's is
    Ok(Extended {
        surface: grown,
        source: 0.0,
        extension: 0.0,
        across,
        dom: on,
        sides,
    })
}

pub mod analytic;
pub mod ball;
pub mod blend;
pub mod local_iso;
pub(crate) mod measure {
    pub(crate) use ::solidcore_geometry3::surface::extend::measure::*;
    pub(crate) use ::solidcore_geometry4::surface::extend::measure::*;
}
pub mod sides;
pub mod uniform;
pub(crate) use sides::round_the_axis;
pub(crate) use sides::{AxisRun, ExtendedSides, SideExtension};
