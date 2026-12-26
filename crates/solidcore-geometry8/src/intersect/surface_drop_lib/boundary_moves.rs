// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::boundary_moves` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::boundary_moves::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::boundary_moves::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::boundary_moves::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::{round_down, round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::intersect::IntersectFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::mass::enclosure::partials_over;
use crate::surface::surface::exact_pieces::exact_nurbs_surface_data;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;

use super::p1::propose_boundary_curves;
use core::cell::Cell;

/// Methods of [`MoveBound`] that need more than its own crate has.
pub trait MoveBoundInGeometry8: Sized {
    #[must_use]
    fn of(k: &Kernel, surface: &Surface, budget: f64) -> Option<Self>;
    #[must_use]
    fn of_refit(k: &Kernel, surface: &Surface) -> Option<Self>;
    #[must_use]
    fn of_offset_extension(k: &Kernel, surface: &Surface) -> Option<(Self, Extent2d)>;
}

impl MoveBoundInGeometry8 for MoveBound {
    /// The bound of a surface evaluated directly from a B-spline net (`BSpline`, `Sphere`,
    /// `Torus`, `SurfOfRevolution`, `SurfOfExtrusion`), or of an offset of a B-spline or
    /// surface of extrusion (its own parameters are its net's); `None` for any other kind,
    /// a net that does not agree, or a surface (or an offset's base) that carries a
    /// procedural definition: the kernel evaluates that exactly, not its net, so a bound on
    /// the net would not hold for it (as `offset_executive::face` guards). The procedural
    /// drop preserves its traced jets with a whole-polygon domain proof; other surfaces
    /// without a bound keep the unbounded boundary fix-up.
    #[must_use]
    fn of(k: &Kernel, surface: &Surface, budget: f64) -> Option<Self> {
        if surface.procedural_definition().is_some() {
            return None;
        }
        let plain = |b: &crate::nurbs::b_spline_surface::BSplineSurface| {
            exact_nurbs_surface_data(b).ok().map(|net| Self {
                net,
                offset: None,
                budget,
                spent: Cell::new(0.0),
                refused: Cell::new(false),
                proved_span: Cell::new(false),
                exact: None,
            })
        };
        let offset_base_net = |s: &Surface| match s.kind() {
            SurfaceKind::BSpline(b) => exact_nurbs_surface_data(b).ok(),
            SurfaceKind::SurfOfExtrusion(_) => s
                .extrusion_base_with_nurb(k)
                .ok()
                .and_then(|b| exact_nurbs_surface_data(&b).ok()),
            _ => None,
        };
        match surface.kind() {
            SurfaceKind::BSpline(b) => plain(b),
            SurfaceKind::Sphere(_) | SurfaceKind::Torus(_) | SurfaceKind::SurfOfRevolution(_) => {
                surface.analytic_base_with_nurb(k).ok().and_then(plain)
            }
            SurfaceKind::SurfOfExtrusion(_) => surface
                .extrusion_base_with_nurb(k)
                .ok()
                .and_then(|b| plain(&b)),
            SurfaceKind::OffsetSurface(o) => {
                if o.base_surface().procedural_definition().is_some() {
                    return None;
                }
                let d = o.offset_distance();
                let domain = o.base_surface().natural_uv_domain_with_nurb(k).ok()?;
                (d.is_finite())
                    .then(|| offset_base_net(o.base_surface()))
                    .flatten()
                    .map(|net| Self {
                        net,
                        offset: Some((d, domain)),
                        budget,
                        spent: Cell::new(0.0),
                        refused: Cell::new(false),
                        proved_span: Cell::new(false),
                        exact: None,
                    })
            }
            _ => None,
        }
    }

    /// The bound for a refit ([`crate::intersect::trace_refit`]): [`MoveBound::of`]; for an
    /// offset sheet's net, the net's own; and for a plane `O + u su X + v sv Y` (an offset of
    /// one is the plane moved along its constant normal, at the same parameters) its exact
    /// bound, `|S_u| = |su| |X|` and `|S_v| = |sv| |Y|` (rounded up) over every box: the
    /// partials are constant, and where the plane clamps a point into its domain they are zero
    /// or one of these. Not used by the drop, whose fix-up on a plane stays upstream's
    /// ([`MoveBound::of`] has none).
    #[must_use]
    fn of_refit(k: &Kernel, surface: &Surface) -> Option<Self> {
        if let Some(bound) = Self::of(k, surface, 0.0) {
            return Some(bound);
        }
        // an offset sheet's net (`surface::offset_definition`): the surface evaluates its net,
        // the definition `S + d n` is only kept beside it (for its certified bound), so the
        // net's own bound holds for what a refit moves on it
        if let (Some(_), SurfaceKind::BSpline(b)) = (surface.offset_definition(), surface.kind()) {
            return exact_nurbs_surface_data(b).ok().map(|net| Self {
                net,
                offset: None,
                budget: 0.0,
                spent: Cell::new(0.0),
                refused: Cell::new(false),
                proved_span: Cell::new(false),
                exact: None,
            });
        }
        if surface.procedural_definition().is_some() {
            return None;
        }
        let plane = match surface.kind() {
            SurfaceKind::Plane(p) => p,
            SurfaceKind::OffsetSurface(o) if o.offset_distance().is_finite() => {
                match o.base_surface().kind() {
                    SurfaceKind::Plane(p) => p,
                    _ => return None,
                }
            }
            _ => return None,
        };
        let point = |x: f64| Ivl::new(x, x);
        let speed = |scale: f64, axis: crate::geom::vector3d::Vec3| {
            let n = norm_up(V3 {
                x: point(axis.x),
                y: point(axis.y),
                z: point(axis.z),
            });
            round_up(scale.abs() * n)
        };
        let scale = plane.uv_scale();
        let at = plane.position();
        let (lu, lv) = (speed(scale.x, at.x_axis()), speed(scale.y, at.y_axis()));
        if !(lu.is_finite() && lv.is_finite()) {
            return None;
        }
        // (a plane holds no net of its own: an empty one, never read with `exact` set)
        let net = Nurbs {
            p: 0,
            q: 0,
            nu: 0,
            nv: 0,
            u: Vec::new(),
            v: Vec::new(),
            pw: Vec::new(),
        };
        Some(Self {
            net,
            offset: None,
            budget: 0.0,
            spent: Cell::new(0.0),
            refused: Cell::new(false),
            proved_span: Cell::new(false),
            exact: Some((lu, lv)),
        })
    }

    /// For an offset of a B-spline base that evaluates past its base's domain on the extended
    /// base it holds ([`crate::surface::offset_surface::OffsetSurface::with_extended_base_surface`]):
    /// the bound of that offset of the extension, over the extension's own domain, and the
    /// base's domain (inside it the offset reads the base, [`MoveBound::of`]). `None` where
    /// the surface is not such an offset, holds no extension yet, wraps or clamps instead of
    /// extending (a periodic or singular offset), or the extension is not a B-spline without
    /// a procedural definition.
    #[must_use]
    fn of_offset_extension(k: &Kernel, surface: &Surface) -> Option<(Self, Extent2d)> {
        let SurfaceKind::OffsetSurface(o) = surface.kind() else {
            return None;
        };
        if o.is_periodic() != [0, 0] || o.singularities() != 0 {
            return None;
        }
        let d = o.offset_distance();
        if !d.is_finite() {
            return None;
        }
        let base = o.base_surface().natural_uv_domain_with_nurb(k).ok()?;
        o.with_extended_base_surface(|ext| {
            let ext = ext?;
            if ext.procedural_definition().is_some() {
                return None;
            }
            let SurfaceKind::BSpline(b) = ext.kind() else {
                return None;
            };
            let domain = ext.natural_uv_domain_with_nurb(k).ok()?;
            let net = exact_nurbs_surface_data(b).ok()?;
            Some((
                Self {
                    net,
                    offset: Some((d, domain)),
                    budget: 0.0,
                    spent: Cell::new(0.0),
                    refused: Cell::new(false),
                    proved_span: Cell::new(false),
                    exact: None,
                },
                base,
            ))
        })
    }
}
