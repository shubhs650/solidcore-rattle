// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! An analytic surface continued naturally past one side of a face's parameter box: the
//! same plane, cone, sphere or torus over a wider STEP domain, so a sheet extended past a side
//! keeps its kind and is never re-expressed as a B-spline.
//!
//! Not upstream: SolidCraft's composition (`cone_continued`, generalised), moved into the
//! kernel so the modelling layer computes no geometry (docs/layers.md §1). Each result is an
//! exact class at bound 0 (owner rule 13564): the source's label (placement, radii, angle)
//! unchanged, and the result's NURBS form proved on that one implicit surface
//! ([`AnalyticSupport::check`]). A continuation is refused unless both hold.
//!
//! Deviations: none (no upstream counterpart). No recursion.
pub(crate) use ::solidcore_geometry5::surface::continued::*;
use crate::methods::*;

use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::surface::extend::ExtendRefusal;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::side::BoxSide;
use crate::surface::surface::{Surface, SurfaceKind};

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry10: Sized {
    fn continued(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        side: BoxSide,
        distance: f64,
    ) -> Result<Self>;
}

impl SurfaceInGeometry10 for Surface {
    /// The surface continued naturally `distance` past side `side` of the face box `dom` (in
    /// its NURBS parameters), as the same analytic surface over a wider STEP domain: the
    /// length added across the side, measured at the side's middle, is `distance`.
    ///
    /// - **Plane:** `distance / s` more of the parameter the side holds, `s` its scale.
    /// - **Cone, cylinder:** [`crate::surface::cone::Cone::continued`].
    /// - **Sphere, torus:** round the axis, the angle `distance / rho` (degrees), `rho` the
    ///   distance from the axis of the side's middle; along the generator, `distance / r`, `r`
    ///   its circle's radius. A sphere's latitude stays within the poles, every angle within a
    ///   turn (both to the rounding of the sum, then held to them exactly).
    ///
    /// Which STEP coordinate the side holds follows from the parametrisation (a revolution's
    /// NURBS u is its sweep unless swapped; a plane's NURBS uv are its STEP uv), not from a
    /// measurement.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a source not proved an exact class ([`AnalyticSupport::check`]:
    /// a B-spline's extension is not this, and a form moved off its label is refused);
    /// `Unsupported` for an analytic kind with no continuation here; `InvalidInput` for a distance not finite and positive, a side at the axis, a
    /// domain proved past a pole or over a turn, or a result not the source's surface (label
    /// and form); those of the conversions, the domain adjustments and
    /// [`AnalyticSupport::check`].
    fn continued(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        side: BoxSide,
        distance: f64,
    ) -> Result<Self> {
        if !(distance.is_finite() && distance > 0.0) {
            return Err(SolidError::invalid_input(
                OP,
                "the distance is not finite and positive",
            ));
        }
        // a cone proves itself (Cone::continued), once
        if let SurfaceKind::Cone(c) = self.kind() {
            return Ok(Self::from(c.continued(k, dom, side, distance)?));
        }
        // the source an exact class first: a form moved off its label is refused, not remade
        AnalyticSupport::check(k, self).map_err(|e| match e {
            SolidError::InvalidInput { reason, .. } => SolidError::invalid_input(OP, reason),
            other => other,
        })?;
        let grown = match self.kind() {
            SurfaceKind::Plane(p) => {
                let mut p = p.clone();
                let s = p.uv_scale();
                // the face box in STEP (a plane's NURBS parameters are its STEP ones), grown
                // at the side's own end
                let rows = step_rows(
                    &|uv| self.convert_uv_from_nurbs_to_step(k, uv),
                    dom,
                    side,
                    false,
                )?;
                let (mut u, mut v) = (rows.sweep, rows.generator);
                if side.is_u() {
                    widen(&mut u, rows.at, distance / s.x);
                } else {
                    widen(&mut v, rows.at, distance / s.y);
                }
                p.adjust_step_uv_domain(&Extent2d::from_bounds(u[0], v[0], u[1], v[1]))?;
                Self::from(p)
            }
            SurfaceKind::Sphere(sp) => {
                let mut sp = sp.as_ref().clone();
                let (o, z) = (sp.base.position.origin(), sp.base.position.z_axis());
                let swap = sp.base.swap_uv;
                let radius = sp.radius();
                let step = |uv| sp.convert_uv_from_nurbs_to_step(k, uv);
                let rows = step_rows(&step, dom, side, swap)?;
                let along = side.is_u() == swap;
                let rho = if along {
                    radius
                } else {
                    axis_distance(sp.evaluate_step_point(rows.mid)?, o, z)
                };
                let (mut a, mut b) = (rows.sweep, rows.generator);
                let row = if along { &mut b } else { &mut a };
                let old = *row;
                let high = widen(row, rows.at, rate(rho, distance)?);
                if along {
                    within(
                        &mut b,
                        old,
                        high,
                        [-90.0, 90.0],
                        rho,
                        ExtendRefusal::PastPole,
                    )?;
                } else {
                    at_most_a_turn(&mut a, old, high, rho, OP)?;
                }
                sp.adjust_step_uv_domain(k, &Extent2d::from_bounds(a[0], b[0], a[1], b[1]))?;
                Self::from(sp)
            }
            SurfaceKind::Torus(t) => {
                let mut t = t.as_ref().clone();
                let (o, z) = (t.base.position.origin(), t.base.position.z_axis());
                let swap = t.base.swap_uv;
                let minor = t.minor_radius();
                let step = |uv| t.convert_uv_from_nurbs_to_step(k, uv);
                let rows = step_rows(&step, dom, side, swap)?;
                let along = side.is_u() == swap;
                let rho = if along {
                    minor
                } else {
                    axis_distance(t.evaluate_step_point(rows.mid)?, o, z)
                };
                let (mut a, mut b) = (rows.sweep, rows.generator);
                let row = if along { &mut b } else { &mut a };
                let old = *row;
                let high = widen(row, rows.at, rate(rho, distance)?);
                if along {
                    at_most_a_turn(&mut b, old, high, rho, OP)?;
                } else {
                    at_most_a_turn(&mut a, old, high, rho, OP)?;
                }
                t.adjust_step_uv_domain(k, &Extent2d::from_bounds(a[0], b[0], a[1], b[1]))?;
                Self::from(t)
            }
            _ => {
                return Err(SolidError::Unsupported {
                    operation: OP,
                    reason: "the surface has no analytic continuation",
                })
            }
        };
        // bound 0: the source's label (past a plane's domain), the result's form on it
        let was = AnalyticSupport::of(self);
        let now = AnalyticSupport::check(k, &grown)?;
        let same = match (was, now) {
            (
                Some(AnalyticSupport::Plane {
                    placement: a,
                    uv_scale: sa,
                    ..
                }),
                AnalyticSupport::Plane {
                    placement: b,
                    uv_scale: sb,
                    ..
                },
            ) => a == b && sa == sb,
            (w, n) => w == Some(n),
        };
        if !same {
            return Err(SolidError::invalid_input(
                OP,
                "the continuation is not the source's surface",
            ));
        }
        Ok(grown)
    }
}
