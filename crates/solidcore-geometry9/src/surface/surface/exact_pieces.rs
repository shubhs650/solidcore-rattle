// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::exact_pieces` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry5::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry6::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry7::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry8::surface::surface::exact_pieces::*;
use crate::methods::*;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_piece, partials_hull, NurbsCurve,
};
use crate::blend::fillet_section::interval::{cmax, cmin, Ivl};
use crate::blend::fillet_section::offset_box::{
    offset_crossed_knot_jumps, offset_partials_over_parts,
};
use crate::blend::fillet_section::series::{v_add, v_hull, v_scale, v_sub, V3, VZ};
use crate::blend::fillet_section::station::{as_b_spline, knot, span, Nurbs, Partials};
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

/// Methods of [`SurfaceIntersection`] that need more than its own crate has.
pub trait SurfaceIntersectionInGeometry9: Sized {
    fn clip_exact_curves(
        &mut self,
        k: &Kernel,
        surface: &Surface,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        approx_tol_3d: f64,
    ) -> Result<()>;
    #[allow(clippy::too_many_arguments)]
    fn clip_exact_curves_with_context<O: SolutionObject>(
        &mut self,
        k: &Kernel,
        context: Option<SurfaceIntersectContext<'_, O>>,
        surface: &Surface,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        approx_tol_3d: f64,
    ) -> Result<()>;
}

impl SurfaceIntersectionInGeometry9 for SurfaceIntersection {
    /// Each curve of this intersection of `surface` over `uv_domain` with `other` over
    /// `other_uv_domain` that came without its UV curves (an analytic special case's exact
    /// curve) replaced, in place, by its pieces inside both domains, each with its UV
    /// curves on both surfaces (module docs); its type is each piece's, and each piece's
    /// deviation is the certified bound on its UV curves' lifts ([`certified_lift`]).
    /// Each piece is given once, and ends only where the curve crosses a seam or a domain
    /// boundary of either surface: a closed curve crossing one is first turned to start at
    /// such a crossing ([`turned_to`]), so its own parameter origin splits nothing; a
    /// closed curve crossing none is one closed piece. A curve inside
    /// neither domain gives no piece. Curves with both UV curves and degenerate curves (a
    /// touching point) are kept as they are.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unsupported`] for a curve without UV curves whose surfaces are not
    /// both analytic, a piece not on both ([`curve_lies_on`]), a UV curve whose lift is
    /// not certified within `approx_tol_3d` of its piece ([`certified_lift`]), or a closed
    /// curve to be turned that is not an ellipse; [`SolidError::PortInvariant`] for a drop
    /// whose pieces overlap or a turned ellipse that does not start at the crossing; those
    /// of the drops, the trims, the check and the certificate.
    fn clip_exact_curves(
        &mut self,
        k: &Kernel,
        surface: &Surface,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        approx_tol_3d: f64,
    ) -> Result<()> {
        self.clip_exact_curves_with_context::<NoObject>(
            k,
            None,
            surface,
            uv_domain,
            other,
            other_uv_domain,
            approx_tol_3d,
        )
    }

    /// [`SurfaceIntersection::clip_exact_curves`] whose drops run under the caller's
    /// face-aware cache `context` (the one the intersection ran under): its `handles`
    /// name `surface` and `other` in their caches, so the drop onto a face's surface
    /// traces on that face's cache (`smsurf_GetSurfaceCache` hands a face-owned surface
    /// its face's cache).
    ///
    /// # Errors
    ///
    /// Those of [`SurfaceIntersection::clip_exact_curves`] and of the context's cache
    /// preparation.
    #[allow(clippy::too_many_arguments)]
    fn clip_exact_curves_with_context<O: SolutionObject>(
        &mut self,
        k: &Kernel,
        mut context: Option<SurfaceIntersectContext<'_, O>>,
        surface: &Surface,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        approx_tol_3d: f64,
    ) -> Result<()> {
        let old = core::mem::take(self);
        let mut uv1 = old.surface1_uv_curves.into_iter();
        let mut uv2 = old.surface2_uv_curves.into_iter();
        let mut types = old.curve_types.into_iter();
        let mut deviations = old.deviations.into_iter();
        let pair = Pair {
            surface,
            uv_domain,
            other,
            other_uv_domain,
            approx_tol_3d,
        };
        for curve in old.curves_3d {
            let (a, b) = (uv1.next().flatten(), uv2.next().flatten());
            let (Some(curve_type), Some(deviation)) = (types.next(), deviations.next()) else {
                return Err(SolidError::port_invariant(
                    OP,
                    "fewer curve types or deviations than curves",
                ));
            };
            let keep = (a.is_some() && b.is_some()) || curve.is_degenerate(k, EFF_ZERO, None)?;
            if keep {
                self.curves_3d.push(curve);
                self.surface1_uv_curves.push(a);
                self.surface2_uv_curves.push(b);
                self.curve_types.push(curve_type);
                self.deviations.push(deviation);
                continue;
            }
            let implicits = [implicit_of(surface)?, implicit_of(other)?];
            let mut drops = pair.drops(k, &curve, context.as_mut())?;
            let mut curve = curve;
            if let Some(t) = drops.first_inner_break(&curve.natural_interval()) {
                if is_closed_curve(k, &curve, approx_tol_3d)? {
                    curve = turned_to(k, &curve, t, approx_tol_3d)?;
                    drops = pair.drops(k, &curve, context.as_mut())?;
                }
            }
            for (ivl, p1, p2) in drops.overlaps() {
                let mut piece = curve.copy(k)?;
                let mut piece1 = p1.copy(k)?;
                let mut piece2 = p2.copy(k)?;
                // each trim may snap the interval to a knot of its curve: the three are
                // trimmed to the one interval none of them snaps, so the 3D piece and its
                // UV curves end at the same parameters
                let ivl = common_trim_interval(k, &[&piece, &piece1, &piece2], ivl, OP)?;
                for c in [&mut piece, &mut piece1, &mut piece2] {
                    trim_unsnapped(k, c, ivl, OP)?;
                }
                for implicit in &implicits {
                    if !on_implicit(&piece, implicit)? {
                        return Err(SolidError::Unsupported {
                            operation: OP,
                            reason: "a piece of an exact intersection curve is not on both \
                                     analytic surfaces",
                        });
                    }
                }
                let lift1 = certified_lift(k, surface, &piece1, &piece, ivl, approx_tol_3d)?;
                let lift2 = certified_lift(k, other, &piece2, &piece, ivl, approx_tol_3d)?;
                self.curves_3d.push(piece);
                self.surface1_uv_curves.push(Some(piece1));
                self.surface2_uv_curves.push(Some(piece2));
                self.curve_types.push(curve_type);
                self.deviations.push(lift1.max(lift2));
            }
        }
        Ok(())
    }
}

/// `ivl` snapped by each of `curves`' trims in turn ([`TrimMode::IntervalOnly`]: each may
/// move an end onto a knot of its own), round after round until no trim moves it: the one
/// interval all of them trim to. A 3D curve and its UV curves trimmed in turn with one
/// interval passed on (`ivl` snapped by each trim given to the next) end at different
/// parameters wherever a later trim snaps, so an edge's interval (its 3D curve's) is not
/// its UV curves'; trimmed each to this interval ([`trim_unsnapped`]), they end together.
/// Also used by `OffsetGeometryCreation::mate_edges`, whose intersection curves may be
/// pieces of exact curves ([`SurfaceIntersection::clip_exact_curves`]): a conic's trim
/// snaps onto its NURB's knots, its UV curves' onto theirs. `op` names the caller.
///
/// # Errors
///
/// Those of the trims; a port invariant when the snaps still move it after
/// [`TRIM_SNAP_ROUNDS`] rounds (two curves pulling an end onto knots of their own).
pub fn common_trim_interval(
    k: &Kernel,
    curves: &[&Curve],
    ivl: Extent1d,
    op: &'static str,
) -> Result<Extent1d> {
    let mut ivl = ivl;
    for _ in 0..TRIM_SNAP_ROUNDS {
        // a round in which no curve snaps the interval: every one of them accepts it
        let mut snapped = false;
        for &c in curves {
            let before = ivl;
            c.copy(k)?.trim(k, &mut ivl, TrimMode::IntervalOnly)?;
            snapped |= ivl != before;
        }
        if !snapped {
            return Ok(ivl);
        }
    }
    // the curves' snaps disagree: knots of theirs at one parameter a few ulps apart, each
    // snapping the end to its own. The first curve's snap is the interval; each other one
    // is reparametrised onto it ([`trim_unsnapped`])
    let first = curves
        .first()
        .ok_or_else(|| SolidError::port_invariant(op, "a common trim interval of no curves"))?;
    first.copy(k)?.trim(k, &mut ivl, TrimMode::IntervalOnly)?;
    Ok(ivl)
}

/// `curve` trimmed ([`TrimMode::Notify`]) to `ivl`, an interval [`common_trim_interval`]
/// gave for it. Where its own trim snaps an end to a knot of its own within the trim's snap
/// tolerance of `ivl` (100 scaled zeros, the same parameter as the other curves' knot there,
/// a few ulps apart), a B-spline curve is reparametrised linearly onto `ivl`, every point of
/// it kept, so it ends at the same parameters as the others.
///
/// # Errors
///
/// Those of the trim and the reparametrisation; a port invariant when the trim snaps `ivl`
/// farther than that, or the curve is no B-spline.
pub fn trim_unsnapped(
    k: &Kernel,
    curve: &mut Curve,
    ivl: Extent1d,
    op: &'static str,
) -> Result<()> {
    let mut trimmed = ivl;
    curve.trim(k, &mut trimmed, TrimMode::Notify)?;
    if trimmed == ivl {
        return Ok(());
    }
    if within_trim_snap(trimmed, ivl) && curve.reparam_bspline_to(&ivl)? {
        return Ok(());
    }
    Err(SolidError::port_invariant(
        op,
        "a trim snapped the interval its snap left unchanged",
    ))
}

/// The two surfaces of [`SurfaceIntersection::clip_exact_curves`] over their domains.
pub struct Pair<'a> {
    surface: &'a Surface,
    uv_domain: &'a Extent2d,
    other: &'a Surface,
    other_uv_domain: &'a Extent2d,
    approx_tol_3d: f64,
}

impl Pair<'_> {
    /// `curve` dropped and trimmed onto both surfaces over their domains, under the
    /// caller's face-aware `context` when given.
    fn drops<O: SolutionObject>(
        &self,
        k: &Kernel,
        curve: &Curve,
        mut context: Option<&mut SurfaceIntersectContext<'_, O>>,
    ) -> Result<Drops> {
        let [h1, h2] = context.as_ref().map_or([None, None], |c| c.handles);
        let on1 = self.drop_onto(
            k,
            self.surface,
            self.uv_domain,
            curve,
            context.as_mut().map(|c| DropSolveContext {
                solver: &mut *c.solver,
                handle: h1,
            }),
        )?;
        let on2 = self.drop_onto(
            k,
            self.other,
            self.other_uv_domain,
            curve,
            context.map(|c| DropSolveContext {
                solver: &mut *c.solver,
                handle: h2,
            }),
        )?;
        Ok(Drops { on1, on2 })
    }

    /// `curve`'s UV pieces on `surface` over `domain`, in parameter order (each is
    /// certified on its surface after the trims, [`certified_lift`]). With a `context`
    /// (the face-aware service and the surface's handle in it), a face's surface traces
    /// on its face's cache, built by the context, and the trace's drops run under it.
    fn drop_onto<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: &Surface,
        domain: &Extent2d,
        curve: &Curve,
        context: Option<DropSolveContext<'_, O>>,
    ) -> Result<Vec<Curve>> {
        let mut from_context;
        let (cache, context) = match context {
            Some(DropSolveContext { solver, handle }) => {
                let cache = if surface.face()?.is_some() {
                    from_context = solver.build_surface_cache(k, surface, handle)?;
                    Some(&mut from_context)
                } else {
                    None
                };
                (cache, Some(DropSolveContext { solver, handle }))
            }
            None => (None, None),
        };
        let on = surface.drop_and_trim_curve_in_context::<NoObject, O>(
            k,
            cache,
            domain,
            curve,
            &curve.natural_interval(),
            self.approx_tol_3d,
            true,
            true,
            None,
            context,
        )?;
        let mut pieces = on.uv_curves;
        pieces.sort_by(|a, b| {
            a.natural_interval()
                .min()
                .total_cmp(&b.natural_interval().min())
        });
        // the trace breaks the curve at the crossings: consecutive pieces at most meet
        let mut ends = pieces.iter().map(Curve::natural_interval);
        if let Some(mut before) = ends.next() {
            for ivl in ends {
                if ivl.min() < before.max() {
                    return Err(SolidError::port_invariant(
                        OP,
                        "the drop of an exact intersection curve gave overlapping pieces",
                    ));
                }
                before = ivl;
            }
        }
        Ok(pieces)
    }
}

/// Whether `curve` is closed: an ellipse all the way round, or another curve whose ends
/// are within `tol` ([`Curve::is_closed`]).
fn is_closed_curve(k: &Kernel, curve: &Curve, tol: f64) -> Result<bool> {
    match curve.kind() {
        // the full turn as the ellipse's own largest domain takes it
        CurveKind::Ellipse(e) => Ok(e.step_interval().length() > 360.0 - EFF_ZERO),
        _ => curve.is_closed(k, &curve.natural_interval(), tol),
    }
}

/// The closed `curve` (an ellipse all the way round) turned to start at its parameter
/// `t`: the same ellipse (placement, radii, class, sense) over the full turn from the
/// angle of `t`, so its points are the same to rounding and its parameter origin is at
/// `t`.
///
/// # Errors
///
/// [`SolidError::Unsupported`] for a closed curve that is not an ellipse;
/// [`SolidError::PortInvariant`] for a turned ellipse without NURB or not starting
/// within `tol` of the curve's point at `t`; those of the angle and the constructor.
fn turned_to(k: &Kernel, curve: &Curve, t: f64, tol: f64) -> Result<Curve> {
    let CurveKind::Ellipse(e) = curve.kind() else {
        return Err(SolidError::Unsupported {
            operation: OP,
            reason: "a closed exact intersection curve crossing a seam or domain boundary \
                     that is not an ellipse",
        });
    };
    let angle = e.convert_t_from_nurbs_to_step(k, t)?;
    // an inside-out ellipse runs from its largest angle down
    let domain = if e.inside_out() {
        Extent1d::from_min_max(angle - 360.0, angle)
    } else {
        Extent1d::from_min_max(angle, angle + 360.0)
    };
    let opts = EllipseOptions {
        dim: e.base().dim(),
        nurb: None,
        inside_out: e.inside_out(),
    };
    let at = e.position();
    let (o, x, y) = (at.origin(), at.x_axis(), at.y_axis());
    let turned = if e.is_circle_class() {
        Ellipse::new_circle(k, o, x, y, domain, e.x_radius(), &opts)?
    } else {
        Ellipse::new(k, o, x, y, domain, e.x_radius(), e.y_radius(), &opts)?
    };
    if turned.base().nurb.is_none() {
        return Err(SolidError::port_invariant(
            OP,
            "a turned exact intersection ellipse has no NURB",
        ));
    }
    let turned = Curve::from(turned);
    let start = turned.evaluate_point(k, turned.natural_interval().min())?;
    if start.distance(curve.evaluate_point(k, t)?) > tol {
        return Err(SolidError::port_invariant(
            OP,
            "a turned exact intersection ellipse does not start at the crossing",
        ));
    }
    Ok(turned)
}

fn lift_offset_surface(
    k: &Kernel,
    surface: &Surface,
    off: &crate::surface::offset_surface::OffsetSurface,
    uv_min: Point2,
    uv_max: Point2,
) -> Result<LiftSurface> {
    let unsupported_base = || SolidError::Unsupported {
        operation: OP,
        reason: "an offset surface without an exact NURBS base net",
    };
    if off.allow_extension() {
        for corner in [
            uv_min,
            Point2::new(uv_min.x, uv_max.y),
            Point2::new(uv_max.x, uv_min.y),
            uv_max,
        ] {
            let _ = surface.evaluate_point(k, corner);
        }
    }
    let (base, d) = if let SurfaceKind::OffsetSurface(inner) = off.base_surface().kind() {
        if matches!(inner.base_surface().kind(), SurfaceKind::OffsetSurface(_)) {
            return Err(unsupported_base());
        }
        (
            inner.base_surface(),
            Ivl::from(off.offset_distance()) + Ivl::from(inner.offset_distance()),
        )
    } else {
        (off.base_surface(), Ivl::from(off.offset_distance()))
    };
    if !(d.lo.is_finite() && d.hi.is_finite()) {
        return Err(unsupported_base());
    }
    if surface_uses_approximate_net(base) {
        return Err(SolidError::Unsupported {
            operation: OP,
            reason: APPROXIMATE_NET_REASON,
        });
    }
    let base_dom = base.natural_uv_domain_with_nurb(k)?;
    let bs_base = exact_nurbs_surface(k, base)?.ok_or_else(unsupported_base)?;
    let base_net = exact_nurbs_surface_data(&bs_base).map_err(|e| match e {
        e if is_net_refused(&e) => unsupported_base(),
        other => other,
    })?;
    let ext_srf = off
        .with_extended_base_surface(|e| e.map(Surface::clone_for_evaluation))
        .transpose()?;
    let ext = match ext_srf {
        Some(e_srf) => {
            if surface_uses_approximate_net(&e_srf) {
                return Err(SolidError::Unsupported {
                    operation: OP,
                    reason: APPROXIMATE_NET_REASON,
                });
            }
            let bs_ext = exact_nurbs_surface(k, &e_srf)?.ok_or_else(unsupported_base)?;
            let ext_net = exact_nurbs_surface_data(&bs_ext).map_err(|e| match e {
                e if is_net_refused(&e) => unsupported_base(),
                other => other,
            })?;
            let ext_dom = e_srf.natural_uv_domain_with_nurb(k)?;
            Some((ext_net, ext_dom))
        }
        None => None,
    };
    let [pu, pv] = off.is_periodic();
    Ok(LiftSurface::Offset {
        d,
        base_net,
        base_dom,
        cfg: OffsetDomCfg {
            allow_ext: off.allow_extension(),
            periodic: [pu != 0, pv != 0],
            singularities: off.singularities(),
        },
        ext,
    })
}

/// Methods of [`LiftSurface`] that need more than its own crate has.
pub trait LiftSurfaceInGeometry9: Sized {
    fn of(k: &Kernel, surface: &Surface, uv_min: Point2, uv_max: Point2) -> Result<Self>;
}

impl LiftSurfaceInGeometry9 for LiftSurface {
    fn of(k: &Kernel, surface: &Surface, uv_min: Point2, uv_max: Point2) -> Result<Self> {
        if surface_uses_approximate_net(surface) {
            return Err(SolidError::Unsupported {
                operation: OP,
                reason: APPROXIMATE_NET_REASON,
            });
        }
        if let SurfaceKind::Plane(pl) = surface.kind() {
            return lift_plane_surface(pl);
        }
        if let SurfaceKind::OffsetSurface(off) = surface.kind() {
            return lift_offset_surface(k, surface, off, uv_min, uv_max);
        }
        let unsupported_srf = || SolidError::Unsupported {
            operation: OP,
            reason: "a UV curve on a surface without an exact lift enclosure",
        };
        let bs = exact_nurbs_surface(k, surface)?.ok_or_else(unsupported_srf)?;
        let net = exact_nurbs_surface_data(&bs).map_err(|e| match e {
            e if is_net_refused(&e) => unsupported_srf(),
            other => other,
        })?;
        let dom = surface.natural_uv_domain_with_nurb(k)?;
        let oob_mode = match surface.kind() {
            SurfaceKind::Cone(c) => NurbsOobMode::Cone {
                swap_uv: c.rev().swap_uv,
                linear_oob: c.rev().is_out_of_bounds_enabled(),
            },
            _ => NurbsOobMode::ExtrapolateEndSpans,
        };
        Ok(Self::Nurbs { net, dom, oob_mode })
    }
}

/// An upper bound, enclosed in outward-rounded [`Ivl`] arithmetic, on
/// `sup_{t in ivl} |surface(uv(t)) - curve(t)|` (`docs/definitions-and-certificates.md`
/// §4.4, §7.5).
///
/// Supports analytic planes, surfaces with an exact NURBS net ([`exact_nurbs_surface`],
/// including cones and cylinders with periodic/clamped domain semantics), and procedural
/// [`OffsetSurface`](crate::surface::offset_surface::OffsetSurface)s over an exact base
/// ([`offset_partials_over_parts`], [`offset_crossed_knot_jumps`]), paired with line,
/// conic or B-spline UV and 3D curves. `ivl` is cut at the domain bounds and inner knots
/// of `uv` and `curve`, so each part lies on one polynomial piece of both, and each part
/// is enclosed and halved until its bound is at most `tol`. Returns the largest certified
/// part bound over `ivl`.
///
/// # Errors
///
/// [`SolidError::Unsupported`] for a surface whose NURBS net is only an approximation
/// (`ProceduralBlend`, `ProceduralSweep`), an unsupported surface or curve kind, a
/// non-finite or negative `tol`, a lift proved farther than `tol` at an endpoint or a
/// part's middle, or a part still above `tol` after [`LIFT_MAX_DEPTH`] halvings or past
/// [`LIFT_MAX_PARTS`] parts; [`SolidError::PortInvariant`] for an empty or non-finite
/// `ivl`; [`SolidError::Cancelled`] when the kernel is cancelled; those of the enclosures.
pub fn certified_lift(
    k: &Kernel,
    surface: &Surface,
    uv: &Curve,
    curve: &Curve,
    ivl: Extent1d,
    tol: f64,
) -> Result<f64> {
    k.check_cancelled(OP)?;
    let (lo, hi) = (ivl.min(), ivl.max());
    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return Err(SolidError::port_invariant(
            OP,
            "a UV curve lift over an empty or non-finite interval",
        ));
    }
    if !(tol.is_finite() && tol >= 0.0) {
        return Err(SolidError::Unsupported {
            operation: OP,
            reason: "a UV curve lift tolerance that is negative or non-finite",
        });
    }
    let uv_c = LiftCurve::of(uv, lo, hi, true)?;
    let c3_c = LiftCurve::of(curve, lo, hi, false)?;
    let (uv_min, uv_max) = uv_c.uv_bounds(lo, hi)?;
    let srf = LiftSurface::of(k, surface, uv_min, uv_max)?;

    let eval_span = |a: f64, b: f64| -> Result<LiftPart> {
        let m = 0.5 * (a + b);
        let t = Ivl::new(a, b);
        let dt = t - Ivl::from(m);
        let r = Ivl::from(dt.mag());
        let half_r2 = Ivl::new(0.0, (r * r * Ivl::from(0.5)).hi);
        let [w0, w1, w2] = uv_c.derivs(t, 2)?;
        let [c0, c1, c2] = c3_c.derivs(t, 2)?;
        let [wm0, wm1, _] = uv_c.derivs(Ivl::from(m), 1)?;
        let [cm0, cm1, _] = c3_c.derivs(Ivl::from(m), 1)?;
        // An indivisible interval can have its midpoint at a knot.
        // The derivative there can belong to the neighbouring piece,
        // or be zero at a clamped end. Include the slopes on this piece.
        let (wm1, cm1) = if m == a || m == b {
            (w1, c1)
        } else {
            (wm1, cm1)
        };
        srf.lift_part(&CurveSpanEval {
            w0,
            w1,
            w2,
            wm0,
            wm1,
            c0,
            c1,
            c2,
            cm0,
            cm1,
            dt,
            half_r2,
        })
    };

    for end_t in [lo, hi] {
        let end_part = eval_span(end_t, end_t)?;
        if end_part.at_middle > tol {
            return Err(lift_too_far());
        }
    }

    let mut cuts = vec![lo, hi];
    uv_c.push_cuts(lo, hi, &mut cuts);
    c3_c.push_cuts(lo, hi, &mut cuts);
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let mut todo: Vec<(f64, f64, usize)> = cuts
        .windows(2)
        .rev()
        .filter_map(|w| match *w {
            [a, b] => Some((a, b, 0)),
            _ => None,
        })
        .collect();
    let (mut parts, mut worst) = (0_usize, 0.0_f64);
    let mut ahead = LiftAhead::new(k);
    while let Some((a, b, depth)) = todo.pop() {
        parts += 1;
        if parts % 64 == 0 {
            k.check_cancelled(OP)?;
        }
        if parts > LIFT_MAX_PARTS {
            return Err(lift_not_certified());
        }
        let part = ahead.take(a, b, &todo, &eval_span)?;
        if part.bound <= tol {
            worst = worst.max(part.bound);
            continue;
        }
        if part.at_middle > tol {
            return Err(lift_too_far());
        }
        let m = 0.5 * (a + b);
        let halves = m > a && m < b;
        if depth >= LIFT_MAX_DEPTH || !halves {
            return Err(lift_not_certified());
        }
        todo.push((m, b, depth + 1));
        todo.push((a, m, depth + 1));
    }
    Ok(worst)
}
