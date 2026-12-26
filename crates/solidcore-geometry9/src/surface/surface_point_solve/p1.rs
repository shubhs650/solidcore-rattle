// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::p1::*;
pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::p1::*;
pub(crate) use ::solidcore_geometry7::surface::surface_point_solve::p1::*;
pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::p1::*;
use crate::methods::*;

use super::cell_index::{self, CellHit, CellIndex, Net};
use crate::curve::curve::Curve;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, vec_lin_comb_two_vectors};
use crate::geom::geom_utility::p2::{triangle_point_distance, ContinuityType};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::CPoint;
use crate::surface::surface::p2::SurfaceEval;
use crate::surface::surface::p7::chained;
use crate::surface::surface::{Surface, SurfaceKind};

/// Methods of [`SurfPtSolveStepper`] that need more than its own crate has.
pub trait SurfPtSolveStepperInGeometry9<'s>: Sized {
    fn drop_to_iso_curve(
        &mut self,
        k: &Kernel,
        which_param: SurfParamType,
        crease_param_val: f64,
        _param_on_crease: f64,
    ) -> Result<bool>;
}

impl<'s> SurfPtSolveStepperInGeometry9<'s> for SurfPtSolveStepper<'s> {
    /// Drops the test point to the iso curve `which_param = crease_param_val`
    /// (`DropToIsoCurve`, not used upstream): over each G1-or-worse section of the
    /// iso curve within the domain, keeps the closest drop and moves there. Returns
    /// whether a drop was found.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`]: the base `SmSurface::CreateIsoParametricCurve`
    /// (`surface.surface_p5`) of a curve-bounded or STEP surface, and from the drops.
    fn drop_to_iso_curve(
        &mut self,
        k: &Kernel,
        which_param: SurfParamType,
        crease_param_val: f64,
        _param_on_crease: f64,
    ) -> Result<bool> {
        let b = &self.base;
        // The iso curve (no curve: FALSE): the surface's CreateIsoParametricCurve, with
        // the loose tolerance as the approximation tolerance of the base body.
        let iso_curve: Curve = match b.surface.create_iso_parametric_curve(
            k,
            which_param,
            crease_param_val,
            b.loose_tol,
            None,
            false,
        ) {
            Ok(r) => r.curve,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(false),
        };

        let domain = if which_param == SurfParamType::U {
            b.domain.v_interval()
        } else {
            b.domain.u_interval()
        };

        // We have to check the iso-curve itself for having kinks (status ignored).
        let conts = match iso_curve.calculate_continuities(k, CONTINUITY_ANGLE) {
            Ok((_, c)) => c,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => Vec::new(),
        };

        let mut got_iso_drop = false;
        let mut min_dist = BIG_DOUBLE;
        let mut min_param = domain.min();

        // Drop the point to each continuous section.
        let knots = match iso_curve.knots(k, None) {
            Ok((k, _)) => k,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => Vec::new(),
        };
        let first_knot = *knots.first().ok_or(SolidError::invalid_input(
            "surface::surface_point_solve::p1::drop_to_iso_curve",
            "iso curve without knots",
        ))?;
        let mut ivl = Extent1d::from_min_max(first_knot, first_knot);
        for ii in 1..conts.len() {
            let Some(&cont) = conts.get(ii) else { continue };
            if (cont as i32) > (ContinuityType::G1 as i32) {
                continue;
            }
            let knot = knots.get(ii).copied().ok_or(SolidError::invalid_input(
                "surface::surface_point_solve::p1::drop_to_iso_curve",
                "fewer knots than continuities",
            ))?;
            let _ = ivl.set_min_max(ivl.min(), knot);

            // in case surface domain is smaller:
            ivl = ivl.intersect(&domain).unwrap_or_else(|_| Extent1d::new());

            // The guess and the output parameter are the same variable upstream:
            // DropPoint zeroes the output first, so the guess is 0.
            let dropped = match iso_curve.drop_point(
                k,
                &ivl,
                b.test_pt,
                None,
                b.tight_tol,
                Some(0.0),
                SolverOperation::Minimize,
            ) {
                Ok(d) => Some(d),
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => None,
            };

            if let Some(d) = dropped {
                if d.success && d.distance < min_dist {
                    got_iso_drop = true;
                    min_dist = d.distance;
                    min_param = d.parameter;
                }
            }

            // Set up for next interval.
            let _ = ivl.set_min_max(ivl.max(), ivl.max());
        }

        if got_iso_drop {
            let crease_uv = if which_param == SurfParamType::U {
                Point2::new(crease_param_val, min_param)
            } else {
                Point2::new(min_param, crease_param_val)
            };
            self.set_uv(crease_uv);
            return Ok(true);
        }

        Ok(false)
    }
}
