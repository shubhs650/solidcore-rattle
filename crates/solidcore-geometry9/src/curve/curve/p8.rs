// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p8` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p8::*;
pub(crate) use ::solidcore_geometry5::curve::curve::p8::*;
pub(crate) use ::solidcore_geometry6::curve::curve::p8::*;
pub(crate) use ::solidcore_geometry8::curve::curve::p8::*;
use crate::methods::*;

use crate::curve::curve::p1::refine_cc_solutions;
use crate::curve::curve::p2::{at, CciGlobalSolver, Curve, CurveKind};
use crate::curve::curve::p3::local_curve_intersect;
use crate::curve::curve::p4::{analytic_curve_intersect, AnalyticOperand};
use crate::curve::curve::p5::{make_curve_cache_with_zone_tol, memoized_cache_top_box};
use crate::curve::curve_cache::CurveCache;
use crate::error::curve::CurveFailure;
use crate::error::{native_failure, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{
    Branch, GlobalSolve, SolutionRequested, SolveRequest, SolverOperation, MAX_SOLVER_TREES,
};
use crate::geom::solution_array::{
    OperandObject, Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_parallel, are_same, scaled_zero2, ScaledZero};
use crate::geom::tree::Tree;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::{max2, min2, min4, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, ProjectionType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{gamma, NOZ};
use crate::nurbs::nurbs_crv::{crv_accel_bound, crv_point_error, crv_speed_bound};
use crate::profile::profile_scope;

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part9: Sized {
    fn global_curve_intersect_in_contact<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        dist_tol: f64,
        opts: &CurveIntersectOptions<O>,
        contact_tol: f64,
    ) -> Result<SolutionArray<O>>;
    fn global_curve_intersect_cached<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        dist_tol: f64,
        opts: &CurveIntersectOptions<O>,
        cache1: &mut Option<CurveCache<O>>,
        cache2: &mut Option<CurveCache<O>>,
    ) -> Result<SolutionArray<O>>;
    fn global_curve_intersect_cached_with_zone_tols<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        dist_tol: f64,
        opts: &CurveIntersectOptions<O>,
        cache1: &mut Option<CurveCache<O>>,
        cache2: &mut Option<CurveCache<O>>,
        zone_tols: [Option<f64>; 2],
        contact_tol: f64,
        excluded_target_ends: [bool; 2],
    ) -> Result<SolutionArray<O>>;
    fn global_curve_intersect_unnamed_cached<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        dist_tol: f64,
        skip_global_coincidence_check: bool,
        cache1: &mut Option<CurveCache<OperandObject>>,
        cache2: &mut Option<CurveCache<OperandObject>>,
    ) -> Result<SolutionArray<O>>;
}

impl CurveInGeometry9Part9 for Curve {
    /// Not upstream (#15049): [`Curve::global_curve_intersect`] with a contact tolerance:
    /// coplanar circles, or a circle and a line in its plane, overlapping past touching by
    /// less than `contact_tol` touch at one point ([`analytic_curve_intersect`]), as in
    /// [`Curve::global_curve_intersect_cached_with_zone_tols`]; zero is
    /// [`Curve::global_curve_intersect`].
    ///
    /// # Errors
    ///
    /// As [`Curve::global_curve_intersect`].
    fn global_curve_intersect_in_contact<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        dist_tol: f64,
        opts: &CurveIntersectOptions<O>,
        contact_tol: f64,
    ) -> Result<SolutionArray<O>> {
        if opts.handles == [None, None] && opts.analytic_handles == [None, None] {
            let own = operand_handles(self, other);
            let inner = CurveIntersectOptions {
                skip_global_coincidence_check: opts.skip_global_coincidence_check,
                handles: [Some(own[0]), Some(own[1])],
                analytic_handles: [Some(own[2]), Some(own[3])],
            };
            return Ok(self
                .global_curve_intersect_in_contact(
                    k,
                    interval,
                    other,
                    other_interval,
                    dist_tol,
                    &inner,
                    contact_tol,
                )?
                .without_objects());
        }
        self.global_curve_intersect_body(
            k,
            interval,
            other,
            other_interval,
            dist_tol,
            opts,
            &mut None,
            &mut None,
            [None, None],
            contact_tol,
            true,
            [false; 2],
        )
    }

    /// [`Curve::global_curve_intersect`] keeping the curves' caches in `cache1` (this
    /// curve's) and `cache2` (the other curve's; unused when `other` is this curve)
    /// across calls, as upstream keeps them on the curves (`GetOrCreateObjectCache`):
    /// a cache is built where the intersection first needs it (with the same errors)
    /// and reused by later calls given the same slot. A slot must belong to its curve,
    /// unchanged since the cache was built, and to the same handle in `opts.handles`
    /// (the cache names it in its solutions); the build is deterministic and the
    /// intersection only adds the analytic replacement a fresh cache would make, so a
    /// reused cache gives the same solutions as a fresh one. Without handles the slots
    /// are not used.
    ///
    /// # Errors
    ///
    /// As [`Curve::global_curve_intersect`].
    fn global_curve_intersect_cached<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        dist_tol: f64,
        opts: &CurveIntersectOptions<O>,
        cache1: &mut Option<CurveCache<O>>,
        cache2: &mut Option<CurveCache<O>>,
    ) -> Result<SolutionArray<O>> {
        self.global_curve_intersect_cached_with_zone_tols(
            k,
            interval,
            other,
            other_interval,
            dist_tol,
            opts,
            cache1,
            cache2,
            [None, None],
            0.0,
            [false; 2],
        )
    }

    /// [`Curve::global_curve_intersect_cached`] with the zone tolerances the caller
    /// resolved for the curves' owners. Upstream builds each curve's cache on the curve
    /// object itself, so an edge curve tessellates at half the edge's tolerance
    /// (`SmTol::GetApproxTol3d(&m_crCurve)`, `SmCurveCache.cpp:1496`); a caller whose
    /// handle geometry is not that owned object supplies the tolerance here. A slot is
    /// used exactly as in [`Curve::global_curve_intersect_cached`]: nothing is built
    /// before the body reaches it, and a `None` tolerance builds as that method does.
    /// A populated slot must also match its supplied owner tolerance. These hints
    /// govern the two intersection-tree slots only; nested coincidence and drop
    /// routines retain their existing curve-owner context. Coplanar circles, or a circle
    /// and a line in its plane, overlapping past touching by less than `contact_tol` touch
    /// at one point (WR-787, #15429, #14599; [`analytic_curve_intersect`]); zero keeps
    /// upstream's crossings.
    ///
    /// # Errors
    ///
    /// As [`Curve::global_curve_intersect`].
    fn global_curve_intersect_cached_with_zone_tols<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        dist_tol: f64,
        opts: &CurveIntersectOptions<O>,
        cache1: &mut Option<CurveCache<O>>,
        cache2: &mut Option<CurveCache<O>>,
        zone_tols: [Option<f64>; 2],
        contact_tol: f64,
        excluded_target_ends: [bool; 2],
    ) -> Result<SolutionArray<O>> {
        if opts.handles == [None, None] && opts.analytic_handles == [None, None] {
            let own = operand_handles(self, other);
            let inner = CurveIntersectOptions {
                skip_global_coincidence_check: opts.skip_global_coincidence_check,
                handles: [Some(own[0]), Some(own[1])],
                analytic_handles: [Some(own[2]), Some(own[3])],
            };
            return Ok(self
                .global_curve_intersect_cached_with_zone_tols(
                    k,
                    interval,
                    other,
                    other_interval,
                    dist_tol,
                    &inner,
                    &mut None,
                    &mut None,
                    zone_tols,
                    contact_tol,
                    excluded_target_ends,
                )?
                .without_objects());
        }
        self.global_curve_intersect_body(
            k,
            interval,
            other,
            other_interval,
            dist_tol,
            opts,
            cache1,
            cache2,
            zone_tols,
            contact_tol,
            false,
            excluded_target_ends,
        )
    }

    /// [`Curve::global_curve_intersect`] for a caller that names no handles, keeping
    /// the curves' caches in `cache1` (this curve's) and `cache2` (the other curve's;
    /// unused when `other` is this curve) across calls, as
    /// [`Curve::global_curve_intersect_cached`] does. The caches name the stand-in
    /// handles of the unnamed solve (`operand_handles`), so a slot must belong to its
    /// curve, unchanged since the cache was built, and keep its role: `cache1` always
    /// holds a cache of a `self` curve and `cache2` one of an `other` curve.
    ///
    /// # Errors
    ///
    /// As [`Curve::global_curve_intersect`].
    fn global_curve_intersect_unnamed_cached<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        dist_tol: f64,
        skip_global_coincidence_check: bool,
        cache1: &mut Option<CurveCache<OperandObject>>,
        cache2: &mut Option<CurveCache<OperandObject>>,
    ) -> Result<SolutionArray<O>> {
        let own = operand_handles(self, other);
        let inner = CurveIntersectOptions {
            skip_global_coincidence_check,
            handles: [Some(own[0]), Some(own[1])],
            analytic_handles: [Some(own[2]), Some(own[3])],
        };
        Ok(self
            .global_curve_intersect_body(
                k,
                interval,
                other,
                other_interval,
                dist_tol,
                &inner,
                cache1,
                cache2,
                [None, None],
                0.0,
                false,
                [false; 2],
            )?
            .without_objects())
    }
}
