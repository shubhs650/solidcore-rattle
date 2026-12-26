// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::step_window` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::step_window::*;
pub(crate) use ::solidcore_geometry7::surface::step_window::*;
pub(crate) use ::solidcore_geometry8::surface::step_window::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface::p1::LocationType;
use crate::nurbs::b_spline_surface_n_lib::EvaluateFlags;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::nurbs_crv::create_bez_segments;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;

/// Methods of [`Map`] that need more than its own crate has.
pub trait MapInGeometry9<'a>: Sized {
    fn limits(&self, k: &Kernel, d: usize) -> Result<(f64, f64)>;
    fn closing_bound(&self, k: &Kernel, d: usize, up: bool) -> Result<f64>;
    fn params(&self, k: &Kernel, p: Point3) -> Result<Params>;
    fn rates(&self, k: &Kernel, p: Point3, dp: Vec3, q: &Params) -> Result<[f64; 2]>;
    fn chain(&self, k: &Kernel, dp: Vec3, q: &Params) -> Result<[f64; 2]>;
}

impl<'a> MapInGeometry9<'a> for Map<'a> {
    /// How far a margin may move the ends of direction `d` (not periodic).
    fn limits(&self, k: &Kernel, d: usize) -> Result<(f64, f64)> {
        Ok(match &self.shape {
            Shape::Plane { .. } => (f64::NEG_INFINITY, f64::INFINITY),
            Shape::Revolved {
                along: Along::Latitude,
                ..
            } => (-90.0, 90.0),
            Shape::Revolved {
                along: Along::Height { radius, tan },
                ..
            } => {
                if *tan == 0.0 {
                    (f64::NEG_INFINITY, f64::INFINITY)
                } else if *tan > 0.0 {
                    // the side of the apex where the radius is positive
                    (-radius / tan, f64::INFINITY)
                } else {
                    (f64::NEG_INFINITY, -radius / tan)
                }
            }
            _ => {
                let m = self.surface.max_analytic_domain(k)?;
                let ivl = if d == 0 {
                    m.u_interval()
                } else {
                    m.v_interval()
                };
                (ivl.min(), ivl.max())
            }
        })
    }

    /// The end of direction `d` (not periodic) that closes the surface on the side
    /// `up` (towards larger values): a sphere's pole, a cone's apex, the end of a
    /// revolution's profile on its axis.
    fn closing_bound(&self, k: &Kernel, d: usize, up: bool) -> Result<f64> {
        let open =
            || SolidError::invalid_input(OP, "a face reaching a side its surface does not close");
        if d != 1 {
            return Err(open());
        }
        match &self.shape {
            Shape::Revolved {
                along: Along::Latitude,
                ..
            } => Ok(if up { 90.0 } else { -90.0 }),
            Shape::Revolved {
                along: Along::Height { radius, tan },
                ..
            } => {
                // the apex is above where the radius shrinks upwards
                if *tan == 0.0 || (*tan < 0.0) != up {
                    return Err(open());
                }
                Ok(-radius / tan)
            }
            Shape::Revolved {
                frame,
                along: Along::Profile { .. },
            } => {
                let m = self.surface.max_analytic_domain(k)?;
                let v = if up { m.v_max() } else { m.v_min() };
                let p = self
                    .surface
                    .evaluate_step_point(k, Point2::new(m.u_min(), v))?;
                if frame.radial(p - frame.o).length() <= self.tol {
                    Ok(v)
                } else {
                    Err(open())
                }
            }
            _ => Err(open()),
        }
    }

    /// The STEP parameters of `p`, the kernel's inversion without the surface's domain
    /// ([`Surface::step_inversion_unbounded`]); u `None` at a pole of a surface of
    /// revolution.
    fn params(&self, k: &Kernel, p: Point3) -> Result<Params> {
        match self.surface.step_inversion_unbounded(k, p, self.tol) {
            Ok((uv, location)) => {
                let pole =
                    matches!(self.shape, Shape::Revolved { .. }) && location == LocationType::Pole;
                Ok(Params {
                    u: (!pole).then_some(uv.x),
                    v: uv.y,
                })
            }
            Err(e) if is_off_surface(&e) => Err(SolidError::invalid_input(
                OP,
                "a boundary point off its surface",
            )),
            Err(e) => Err(e),
        }
    }

    /// The rates of u and v along the tangent `dp` at `p` (whose parameters are `q`),
    /// each up to a positive factor.
    fn rates(&self, k: &Kernel, p: Point3, dp: Vec3, q: &Params) -> Result<[f64; 2]> {
        match &self.shape {
            Shape::Revolved { frame, along } => {
                let w = p - frame.o;
                let rad = frame.radial(w);
                let rho2 = rad.length_squared();
                let du = w.cross(dp).dot(frame.z) / rho2;
                let dv = match *along {
                    Along::Height { .. } | Along::Latitude => dp.dot(frame.z),
                    Along::Tube { major } => {
                        let rho = rho2.sqrt();
                        let drho = rad.dot(dp) / rho;
                        (rho - major) * dp.dot(frame.z) - w.dot(frame.z) * drho
                    }
                    Along::Profile { .. } => self.chain(k, dp, q)?[1],
                };
                Ok([du, dv])
            }
            Shape::Plane { .. } | Shape::Extruded { .. } | Shape::Other => self.chain(k, dp, q),
        }
    }

    /// The rates of the kernel's STEP parameters along `dp`: the least-squares
    /// `(Su, Sv) . r = dp` with the STEP derivatives at `q`, wherever `q` lies (on
    /// the surface's unclamped copy).
    fn chain(&self, k: &Kernel, dp: Vec3, q: &Params) -> Result<[f64; 2]> {
        let none = || SolidError::invalid_input(OP, "no surface derivative");
        let uv = Point2::new(q.u.unwrap_or(0.0), q.v);
        let d = self
            .unclamped
            .as_ref()
            .unwrap_or(self.surface)
            .evaluate_step(k, uv, 1, 1, EvaluateFlags::default())?;
        let su = d.get(1).and_then(|r| r.first()).copied().ok_or_else(none)?;
        let sv = d.first().and_then(|r| r.get(1)).copied().ok_or_else(none)?;
        let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let (r1, r2) = (su.dot(dp), sv.dot(dp));
        let det = a * c - b * b;
        if det == 0.0 {
            return Ok([0.0, 0.0]);
        }
        Ok([(c * r1 - b * r2) / det, (a * r2 - b * r1) / det])
    }
}

/// Methods of [`EdgeCurve`] that need more than its own crate has.
pub trait EdgeCurveInGeometry9<'a>: Sized {
    fn new(k: &Kernel, e: &BoundaryEdge<'a>) -> Result<Self>;
}

impl<'a> EdgeCurveInGeometry9<'a> for EdgeCurve<'a> {
    fn new(k: &Kernel, e: &BoundaryEdge<'a>) -> Result<Self> {
        let (lo, hi) = (e.interval.min(), e.interval.max());
        if !(lo.is_finite() && hi.is_finite() && lo <= hi) {
            return Err(SolidError::invalid_input(
                OP,
                "an edge interval not finite or ending below its start",
            ));
        }
        let (a, b) = if e.forward { (lo, hi) } else { (hi, lo) };
        let (from, to) = if matches!(e.curve.kind(), CurveKind::Line(_) | CurveKind::Ellipse(_)) {
            (a, b)
        } else {
            (
                e.curve.convert_t_from_step_to_nurbs(k, a)?,
                e.curve.convert_t_from_step_to_nurbs(k, b)?,
            )
        };
        Ok(Self {
            curve: e.curve,
            from,
            to,
        })
    }
}
