// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::nurbs::b_spline_surface::p1::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p1::*;
pub(crate) use ::solidcore_geometry8::nurbs::b_spline_surface::p1::*;
use crate::methods::*;

use crate::error::nurbs::BSplineFailure;
use crate::surface::surface_point_solve::cell_index::CellIndex;
use core::sync::atomic::{AtomicBool, Ordering};
use std::borrow::Cow;
use std::sync::{Arc, OnceLock};

use crate::error::{Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::NotifyOperation;
use crate::geom::polar_box::{AddMemo, PolarBox, PolarBoxState};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::are_same;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::p1::ExpandedKnots;
use crate::nurbs::b_spline_curve::{BSplineCurve, KnotType, NurbCircleParam};
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::crv_basic::ConicType;
use crate::nurbs::iges::{iges_128_surface, Entity128};
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::{CPoint, MatrixType, RealMatrix, NOW};
use crate::nurbs::nurbs_crv::{
    extract_frame, fixup_knot_vector, fixup_knot_vector_observed, get_knots, to_euclid,
};
use crate::nurbs::nurbs_srf::{allocate_nurb_surface, copy_nurb_surface};
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_common::{corner_pts, cyl_cone, extrude_crv, CylCone};
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

/// `SmSurface::IsDegenerateCurve` (the base body, on an exact copy of the B-spline as
/// an [`SmSurface`](crate::surface::surface::Surface): upstream passes the call along
/// on the object itself, and [`BSplineSurface::copy`] would fix the knots up).
fn surface_is_degenerate_curve(
    k: &Kernel,
    srf: &BSplineSurface,
    angle_tol_deg: f64,
    uv_domain: Option<&Extent2d>,
    tol_3d: f64,
) -> Result<bool> {
    let s = crate::surface::surface::Surface::from(srf.clone_exact());
    crate::surface::surface::p1::base_is_degenerate_curve(k, &s, angle_tol_deg, uv_domain, tol_3d)
}

/// `SmSurface::LocalPointSolve(domain, SM_SO_INTERSECT, point, guess, ..)`: whether it
/// succeeded and the solution's start parameters.
fn local_point_solve(
    k: &Kernel,
    surface: &crate::surface::surface::Surface,
    domain: &Extent2d,
    point: Point3,
    guess: Point2,
) -> Result<(bool, Point2)> {
    // Retain the original virtual evaluator (in particular SmPlane's override).
    let r = surface.local_point_solve::<crate::surface::surface::p4::NoObject>(
        k,
        domain,
        SolverOperation::Intersect,
        point,
        guess,
    )?;
    Ok((
        r.found,
        Point2::new(r.solution.start.param(0)?, r.solution.start.param(1)?),
    ))
}

/// `SmSurface::GlobalPointSolve(domain, SM_SO_INTERSECT, point, tol, NULL,
/// SM_SR_ALL, ..)` on `surface` (the surface the B-spline part belongs to): the start
/// parameters of every solution.
/// [`global_point_solve`] under the caller's face context (the context and the
/// surface's handle in it).
fn global_point_solve_with_context<O: SolutionObject>(
    k: &Kernel,
    surface: &crate::surface::surface::Surface,
    domain: &Extent2d,
    point: Point3,
    tol_3d: f64,
    context: (&mut dyn SurfaceSolveContext<O>, Option<O>),
) -> Result<Vec<Point2>> {
    let (context, handle) = context;
    let mut solutions = crate::geom::solution_array::SolutionArray::<O>::new();
    surface.global_point_solve_into_with_context(
        k,
        handle,
        None,
        context,
        domain,
        SolverOperation::Intersect,
        point,
        tol_3d,
        None,
        SolutionRequested::All,
        &mut solutions,
    )?;
    Ok(solutions
        .as_slice()
        .iter()
        .map(|s| {
            Point2::new(
                s.start.parameters.first().copied().unwrap_or(0.0),
                s.start.parameters.get(1).copied().unwrap_or(0.0),
            )
        })
        .collect())
}

fn global_point_solve(
    k: &Kernel,
    surface: &crate::surface::surface::Surface,
    domain: &Extent2d,
    point: Point3,
    tol_3d: f64,
) -> Result<Vec<Point2>> {
    let starts = crate::surface::surface::p4::global_point_solve_starts(
        k,
        surface,
        domain,
        SolverOperation::Intersect,
        point,
        tol_3d,
        SolutionRequested::All,
    )?;
    Ok(starts
        .iter()
        .map(|s| {
            Point2::new(
                s.parameters.first().copied().unwrap_or(0.0),
                s.parameters.get(1).copied().unwrap_or(0.0),
            )
        })
        .collect())
}

/// `SmSurface::IsSingularity(uv, dir)`, preserving virtual plane dispatch.
fn is_singularity(
    k: &Kernel,
    surface: &crate::surface::surface::Surface,
    _srf: &BSplineSurface,
    uv: Point2,
) -> Result<bool> {
    Ok(surface.is_singularity(k, uv, EFF_ZERO, false)?.singular)
}

/// `SmSurface::IsClosed(domain, dir)` (unit `surface.surface_p7`), virtual:
/// `SmPlane::IsClosed` is an inline override returning FALSE (`SmPlane.h:432`).
fn is_closed(
    k: &Kernel,
    surface: &crate::surface::surface::Surface,
    srf: &BSplineSurface,
    domain: &Extent2d,
    dir: SurfParamType,
) -> Result<bool> {
    if let crate::surface::surface::SurfaceKind::Plane(p) = surface.kind() {
        return Ok(p.is_closed().0);
    }
    Ok(crate::surface::surface::p7::base_is_closed(k, srf, domain, dir, None, false)?.0)
}

/// Methods of [`BSplineSurface`] that need more than its own crate has.
pub trait BSplineSurfaceInGeometry9: Sized {
    fn is_degenerate_curve(
        &self,
        k: &Kernel,
        angle_tol_deg: f64,
        uv_domain: Option<&Extent2d>,
        tol_3d: f64,
    ) -> Result<bool>;
    fn create_offset_surface(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
        approx_tol_3d: f64,
    ) -> Result<crate::surface::surface::Surface>;
    fn step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)>;
    fn step_inversion_on(
        &self,
        k: &Kernel,
        surface: &crate::surface::surface::Surface,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)>;
    #[allow(clippy::too_many_arguments)]
    fn step_inversion_on_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: &crate::surface::surface::Surface,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
        context: (&mut dyn SurfaceSolveContext<O>, Option<O>),
    ) -> Result<(Point2, LocationType)>;
    #[allow(clippy::too_many_arguments)]
    fn step_inversion_on_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: &crate::surface::surface::Surface,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
        context: Option<(&mut dyn SurfaceSolveContext<O>, Option<O>)>,
    ) -> Result<(Point2, LocationType)>;
}

impl BSplineSurfaceInGeometry9 for BSplineSurface {
    /// Whether the surface degenerates to a curve (`IsDegenerateCurve`): passed to
    /// `SmSurface::IsDegenerateCurve`.
    ///
    /// # Errors
    ///
    /// Those of `SmSurface::IsDegenerateCurve`.
    fn is_degenerate_curve(
        &self,
        k: &Kernel,
        angle_tol_deg: f64,
        uv_domain: Option<&Extent2d>,
        tol_3d: f64,
    ) -> Result<bool> {
        // gwc: for now - pass the call along
        surface_is_degenerate_curve(k, self, angle_tol_deg, uv_domain, tol_3d)
    }

    /// The offset of this surface by `signed_offset_distance` along its normal
    /// (`CreateOffsetSurface`: passed to `SmSurface::CreateOffsetSurface`, an implicit
    /// `SmOffsetSurface` that owns a copy of this surface; `approx_tol_3d` is not used).
    ///
    /// # Errors
    ///
    /// Those of [`OffsetSurface::new`](crate::surface::offset_surface::OffsetSurface::new).
    fn create_offset_surface(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
        approx_tol_3d: f64,
    ) -> Result<crate::surface::surface::Surface> {
        let _ = approx_tol_3d;
        // Create implicit offset surface (SmSurface::CreateOffsetSurface: Copy, then
        // an owning SmOffsetSurface)
        let copy = crate::surface::surface::Surface::from(self.copy());
        Ok(crate::surface::surface::Surface::from(
            crate::surface::offset_surface::OffsetSurface::new(
                k,
                signed_offset_distance,
                copy,
                true,
                crate::surface::offset_surface::SS_UNKNOWN,
            )?,
        ))
    }

    /// The parameters of `point_on_surf` (which must lie on the surface within
    /// `tol_3d`) and its location (`STEPInversion`): a local solve from `uv_guess`
    /// when given, else a global solve; a pole, or a seam of a closed direction when
    /// several solutions exist.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`]: a guess calls `SmSurface::LocalPointSolve`
    /// (`surface.surface_p5`), and so does the base `IsSingularity` of a B-spline
    /// (a plane uses its override). `SM_ERR` when no
    /// solution is found. This base entry point runs on a plain B-spline surface; the
    /// plane dispatch is [`BSplineSurface::step_inversion_on`].
    fn step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)> {
        let surface = crate::surface::surface::Surface::from(self.clone());
        self.step_inversion_on(k, &surface, anal_domain, point_on_surf, tol_3d, uv_guess)
    }

    /// [`BSplineSurface::step_inversion`] where the virtual solves run on `surface`,
    /// the surface this B-spline part belongs to (a plane's `this`).
    ///
    /// # Errors
    ///
    /// As [`BSplineSurface::step_inversion`].
    fn step_inversion_on(
        &self,
        k: &Kernel,
        surface: &crate::surface::surface::Surface,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)> {
        self.step_inversion_on_in::<crate::surface::surface::p4::NoObject>(
            k,
            surface,
            anal_domain,
            point_on_surf,
            tol_3d,
            uv_guess,
            None,
        )
    }

    /// [`BSplineSurface::step_inversion_on`] whose `GlobalPointSolve` runs under the
    /// caller's face context (`context`: the solve context and the surface's handle in
    /// it): a face-owned surface's solutions are then classified against the face's
    /// trims, as upstream's `GlobalPointSolve` does through the surface's face.
    ///
    /// # Errors
    ///
    /// As [`BSplineSurface::step_inversion`], with those of the context.
    #[allow(clippy::too_many_arguments)]
    fn step_inversion_on_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: &crate::surface::surface::Surface,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
        context: (&mut dyn SurfaceSolveContext<O>, Option<O>),
    ) -> Result<(Point2, LocationType)> {
        self.step_inversion_on_in(
            k,
            surface,
            anal_domain,
            point_on_surf,
            tol_3d,
            uv_guess,
            Some(context),
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn step_inversion_on_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: &crate::surface::surface::Surface,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
        context: Option<(&mut dyn SurfaceSolveContext<O>, Option<O>)>,
    ) -> Result<(Point2, LocationType)> {
        // init output
        let mut location = LocationType::Interior;

        // intersect point with Surface
        let mut solutions: Vec<Point2> = Vec::new();

        // If a guess is given, try a local solve first.
        let mut local_succeeded = false;
        if let Some(guess) = uv_guess {
            let (ok, sol) = local_point_solve(k, surface, anal_domain, point_on_surf, guess)?;
            local_succeeded = ok;
            if local_succeeded {
                solutions.push(sol);
            }
        }

        if !local_succeeded {
            solutions.extend(match context {
                Some((context, handle)) => global_point_solve_with_context(
                    k,
                    surface,
                    anal_domain,
                    point_on_surf,
                    tol_3d,
                    (context, handle),
                )?,
                None => global_point_solve(k, surface, anal_domain, point_on_surf, tol_3d)?,
            });
        }

        // Point not close enough to surface - error
        let Some(&uv) = solutions.first() else {
            return Err(SolidError::b_spline(
                OP_STEP_INV,
                BSplineFailure::NoFootWithinTolerance { tolerance: tol_3d },
            ));
        };

        // when point is on a singular boundary
        if is_singularity(k, surface, self, uv)? {
            location = LocationType::Pole;
        }

        // done for interior and pole points
        if location == LocationType::Pole || solutions.len() == 1 {
            return Ok((uv, location));
        }

        // when surface is closed in U direction and solution on Seam
        if is_closed(k, surface, self, anal_domain, SurfParamType::U)? {
            let ivl = Extent1d::from_min_max(anal_domain.min().x, anal_domain.max().x);
            if ivl.is_value_on_boundary(uv.x, EFF_ZERO).0 {
                location = LocationType::USeam;
            }
        }

        // when surface is closed in V direction and solution on Seam
        if is_closed(k, surface, self, anal_domain, SurfParamType::V)? {
            let ivl = Extent1d::from_min_max(anal_domain.min().y, anal_domain.max().y);
            if ivl.is_value_on_boundary(uv.y, EFF_ZERO).0 {
                location = if location == LocationType::Interior {
                    LocationType::VSeam
                } else {
                    LocationType::UvSeam
                };
            }
        }

        Ok((uv, location))
    }
}
