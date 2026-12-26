// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p8` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p8::*;
pub(crate) use ::solidcore_geometry5::surface::surface::p8::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p8::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p8::*;
use crate::methods::*;

use super::p1::{
    get_surface_cache, is_node_valid, is_point_valid_with as is_point_valid, LentSurfaceCache,
    OperandDomain, SolveOperands, SurfaceSolveContext,
};
use super::p2::{
    original_surface, CrossSectionValues, DerivSurfDefinition, LsiGlobalSolver, Surface,
    SurfaceEval, SurfaceKind, TangencyType,
};
use super::p4::{is_point_on_normal, NoObject};
use super::p5::DropPointOptions;
use super::p6::SampleOptions;
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p5::CurveMemoKey;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::curve_cache::CurveCache;
use crate::curve::line::Line;
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, line_plane_intersect_uv};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{GlobalSolve, SolutionRequested, SolveRequest, SolverOperation};
use crate::geom::interval_vector::{cross, dot};
use crate::geom::local_solve_nd::TerminationReason;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::solution_array::{
    Contact, OperandObject, SideRecord, Solution, SolutionArray, SolutionObject, SolutionType,
    SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::surface::plane::Coincidence;
use crate::surface::surface::p7::SpGlobalSolver;
use crate::surface::surface_cache::p1::{SolveModes, SurfaceCache};
use crate::surface::surface_cache::BezierPatch;
use std::borrow::Cow;
use std::sync::OnceLock;

/// `SmSurface::DropPoint(pt, domain, guess, bSuccess, uv, dist, bIsMulti, op)`: success,
/// the UV point (the guess when none was found) and the distance.
fn surface_drop_point(
    k: &Kernel,
    surface: &Surface,
    pt: Point3,
    domain: &Extent2d,
    guess: Option<Point2>,
    op: SolverOperation,
) -> Result<(bool, Point2, f64)> {
    let r = surface.drop_point::<NoObject>(
        k,
        pt,
        domain,
        &DropPointOptions {
            guess_uv: guess,
            operation: op,
            ..DropPointOptions::default()
        },
    )?;
    Ok((r.success, r.result_uv, r.gap))
}

// ---- helpers --------------------------------------------------------------------------------

/// `Evaluate(uv, 2, 2, TRUE, TRUE, TRUE (bOnlyUpperHalf), &sPVV[0][0])` into `out`,
/// whose status upstream ignores (its array is then left as it was); the failure is
/// returned, as the fork (WR-663, tangency-labs/smlib 21dcf69).
fn evaluate_3x3_into(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    out: &mut [[Vec3; 3]; 3],
) -> Result<()> {
    // bOnlyUpperHalf = TRUE: only the entries with i + j <= 2 are written
    let flags = EvaluateFlags {
        only_upper_half: true,
        ..EvaluateFlags::default()
    };
    let m = surface.evaluate(k, uv, 2, 2, flags)?;
    for (i, row) in out.iter_mut().enumerate() {
        for (j, slot) in row.iter_mut().enumerate() {
            if i + j > 2 {
                continue;
            }
            if let Some(v) = m.get(i).and_then(|r| r.get(j)) {
                *slot = *v;
            }
        }
    }
    Ok(())
}

/// [`evaluate_3x3_into`] of two surfaces at one coincidence sample: `false` (the sample
/// shows nothing) when either cannot be evaluated there. Upstream ignores both statuses
/// and compares whatever the arrays held; the fork passes them on and fails the whole
/// check (WR-663, tangency-labs/smlib 21dcf69).
///
/// Not upstream (#16870): `false` too where one surface's parameterisation is singular at its
/// sample (one first derivative vanishing against the other: a sphere's pole) and the other's
/// is not. Normal curvatures are read from the first fundamental form, which is degenerate at
/// the singular one, so its readings say nothing of its shape to compare with the regular
/// one's: at a sphere's pole the curvature along a cylinder's axis read so is 0, the
/// cylinder's, and a cylinder whose rim is a great circle of the sphere through its poles was
/// taken for the sphere itself. Where both are singular (a surface with a pole against itself)
/// the sample is compared as upstream compares it.
fn evaluate_pair(
    k: &Kernel,
    (sa, uva, pa): (&Surface, Point2, &mut [[Vec3; 3]; 3]),
    (sb, uvb, pb): (&Surface, Point2, &mut [[Vec3; 3]; 3]),
) -> Result<bool> {
    Ok(ignored(evaluate_3x3_into(k, sa, uva, pa))?.is_some()
        && ignored(evaluate_3x3_into(k, sb, uvb, pb))?.is_some()
        && regular(pa) == regular(pb))
}

/// [`trim_curves`] through the surface's [`BoundaryMemo`]: borrowed from the memo on a
/// hit (or after filling it), built and owned when the key differs or the surface is
/// not memoised.
fn boundary_curves<'s>(
    k: &Kernel,
    surface: &'s Surface,
    domain: &Extent2d,
) -> Result<Cow<'s, [Option<Curve>]>> {
    let Some(key) = BoundaryMemoKey::of(k, surface, domain) else {
        return trim_curves(k, surface, domain).map(Cow::Owned);
    };
    let memo = &surface.boundary_memo().0;
    if let Some(entry) = memo.get() {
        if entry.key == key {
            return Ok(Cow::Borrowed(&entry.curves));
        }
        return trim_curves(k, surface, domain).map(Cow::Owned);
    }
    let curves = trim_curves(k, surface, domain)?;
    if let Err(entry) = memo.set(Box::new(BoundaryMemoEntry { key, curves })) {
        return Ok(Cow::Owned(entry.curves));
    }
    match memo.get() {
        Some(entry) => Ok(Cow::Borrowed(&entry.curves)),
        None => trim_curves(k, surface, domain).map(Cow::Owned),
    }
}

fn trim_curves(k: &Kernel, surface: &Surface, domain: &Extent2d) -> Result<Vec<Option<Curve>>> {
    // (status ignored upstream; passed on as the fork does, WR-663,
    // tangency-labs/smlib 21dcf69)
    let t = surface.create_natural_uv_trim_curves(k, domain, SurfParamType::V, false)?;
    Ok(t.curves_3d.into_iter().map(Some).collect())
}

/// `eStat = GlobalCurveIntersect(..)`: the intersections of two boundary curves, none
/// when the call fails. `cache0` and `cache1` hold the curves' caches across the
/// calls of one coincidence check, as upstream keeps them on the boundary curves.
#[allow(clippy::too_many_arguments)]
fn boundary_intersections(
    k: &Kernel,
    crv0: &Curve,
    dom0: &Extent1d,
    crv1: &Curve,
    dom1: &Extent1d,
    tol: f64,
    cache0: &mut Option<CurveCache<OperandObject>>,
    cache1: &mut Option<CurveCache<OperandObject>>,
) -> Result<SolutionArray<NoObject>> {
    Ok(ignored(
        crv0.global_curve_intersect_unnamed_cached(k, dom0, crv1, dom1, tol, false, cache0, cache1),
    )?
    .unwrap_or_default())
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part15: Sized {
    fn find_knots_by_max_continuity(
        &self,
        k: &Kernel,
        max_continuity: ContinuityType,
        at_continuity: bool,
    ) -> Result<(Vec<f64>, Vec<f64>)>;
    fn find_knots_by_max_continuity_within(
        &self,
        k: &Kernel,
        max_continuity: ContinuityType,
        at_continuity: bool,
        angle_deg: Option<f64>,
    ) -> Result<(Vec<f64>, Vec<f64>)>;
    fn coincidence_check(
        &self,
        k: &Kernel,
        other: &Self,
        tol_3d: f64,
        whole_surface: bool,
    ) -> Result<Coincidence>;
    #[allow(clippy::too_many_lines)]
    fn base_coincidence_check(
        &self,
        k: &Kernel,
        other: &Self,
        tol_3d: f64,
        whole_surface: bool,
    ) -> Result<Coincidence>;
    #[allow(clippy::too_many_lines)]
    fn whole_surface_coincidence(
        &self,
        k: &Kernel,
        other: &Self,
        domain0: &Extent2d,
        domain1: &Extent2d,
        tol_3d: f64,
        res: Coincidence,
    ) -> Result<Coincidence>;
}

impl SurfaceInGeometry9Part15 for Surface {
    /// The interior knots of both directions where the surface continuity is at most
    /// `max_continuity` (exactly, with `at_continuity`): `(u knots, v knots)`
    /// (`FindKnotsByMaxContinuity`).
    ///
    /// # Errors
    ///
    /// Those of `CalculateContinuities` and `GetKnots`.
    fn find_knots_by_max_continuity(
        &self,
        k: &Kernel,
        max_continuity: ContinuityType,
        at_continuity: bool,
    ) -> Result<(Vec<f64>, Vec<f64>)> {
        self.find_knots_by_max_continuity_within(k, max_continuity, at_continuity, None)
    }

    /// [`Surface::find_knots_by_max_continuity`] with, for `Some(angle_deg)`, the continuities
    /// read with tangents that differ by no more than `angle_deg` degrees taken as one
    /// ([`Surface::calculate_continuities_within`]); `None` is upstream's half a degree.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::find_knots_by_max_continuity`].
    fn find_knots_by_max_continuity_within(
        &self,
        k: &Kernel,
        max_continuity: ContinuityType,
        at_continuity: bool,
        angle_deg: Option<f64>,
    ) -> Result<(Vec<f64>, Vec<f64>)> {
        let mut found = [Vec::new(), Vec::new()];
        for (dir, out) in [SurfParamType::U, SurfParamType::V]
            .into_iter()
            .zip(found.iter_mut())
        {
            let (_, continuities) = match angle_deg {
                Some(angle) => self.calculate_continuities_within(k, dir, angle, &mut None)?,
                None => self.calculate_continuities(k, dir)?,
            };
            let (knots, _) = self.knots_with_nurb(k, dir, None)?;
            // note: can't say knots.len() - 1
            let mut i = 1;
            while i + 1 < knots.len() {
                let c = continuities.get(i).copied().ok_or_else(|| {
                    SolidError::surface(
                        OP_KNOTS,
                        SurfaceFailure::KnotsAndContinuitiesDisagree {
                            knots: knots.len(),
                            continuities: continuities.len(),
                        },
                    )
                })?;
                if (!at_continuity && (c as i32) <= (max_continuity as i32))
                    || (at_continuity && c == max_continuity)
                {
                    out.push(knots.get(i).copied().ok_or_else(|| {
                        SolidError::surface(
                            OP_KNOTS,
                            SurfaceFailure::KnotsAndContinuitiesDisagree {
                                knots: knots.len(),
                                continuities: continuities.len(),
                            },
                        )
                    })?);
                }
                i += 1;
            }
        }
        let [u, v] = found;
        Ok((u, v))
    }

    /// Whether `other` coincides with this surface within `tol_3d` over both whole
    /// domains (`whole_surface`) or over any overlap (`CoincidenceCheck`): the plane
    /// override for a plane, else [`Surface::base_coincidence_check`].
    ///
    /// # Errors
    ///
    /// Those of the kind's body.
    fn coincidence_check(
        &self,
        k: &Kernel,
        other: &Self,
        tol_3d: f64,
        whole_surface: bool,
    ) -> Result<Coincidence> {
        match self.kind() {
            SurfaceKind::Plane(p) => p.coincidence_check(k, other, tol_3d, whole_surface),
            _ => self.base_coincidence_check(k, other, tol_3d, whole_surface),
        }
    }

    /// `SmSurface::CoincidenceCheck` (the base body): a plane `other` runs its own
    /// check. The same object is coincident. Disjoint boxes are not. For whole
    /// surfaces the four corners must match (in either orientation of the
    /// parameterisation, which is then worked out) and a 6x6 grid of this surface's
    /// points must drop within tolerance onto `other`. A cone and a torus cannot
    /// share an open patch. For other overlaps a boundary curve of one must meet a
    /// boundary curve of the other where the surfaces agree in second order shape,
    /// or the middle of one must drop onto the other where they agree.
    /// `max_distance` is the largest drop distance of a whole surface check.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a surface without domain; [`SolidError::Unported`] from the
    /// callees of the point drops, the evaluations and the shape checks.
    #[allow(clippy::too_many_lines)]
    fn base_coincidence_check(
        &self,
        k: &Kernel,
        other: &Self,
        tol_3d: f64,
        whole_surface: bool,
    ) -> Result<Coincidence> {
        // init output
        let mut res = Coincidence {
            are_coincident: false,
            max_distance: BIG_DOUBLE,
        };

        // For evaluation (upstream's sPVV0/sPVV1 start undefined)
        let mut pvv0 = [[Vec3::UNDEF; 3]; 3];
        let mut pvv1 = [[Vec3::UNDEF; 3]; 3];

        // low work - surfaces are the same
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            res.are_coincident = true;
            res.max_distance = 0.0;
            return Ok(res);
        }

        // If the other surface is a plane, use its method.
        if let SurfaceKind::Plane(p) = other.kind() {
            return p.coincidence_check(k, self, tol_3d, whole_surface);
        }

        // arrive here when both surfaces are not of type SmPlane_TYPE
        let domain0 = self.natural_uv_domain_with_nurb(k)?;
        let domain1 = other.natural_uv_domain_with_nurb(k)?;

        // Bad input - Surface types that don't have domains.
        if domain0.size().length_squared() < EFF_ZERO_SQ
            || domain1.size().length_squared() < EFF_ZERO_SQ
        {
            return Err(SolidError::surface(OP_COINC, SurfaceFailure::EmptyDomain));
        }

        // Check bounding boxes (statuses ignored upstream; passed on as the fork does,
        // WR-663, tangency-labs/smlib 21dcf69)
        let box_of = |s: &Self, d: &Extent2d| -> Result<Extent3d> {
            Ok(s.calculate_bounding_box(k, d, [true, false, false], true)?
                .normal_box
                .unwrap_or_default())
        };
        let bbox0 = box_of(self, &domain0)?;
        let bbox1 = box_of(other, &domain1)?;
        if bbox0.are_disjoint(&bbox1, 0.0) {
            return Ok(res);
        }

        // Not upstream (#4547): certified exact B-spline/B-spline algebraic identity
        // (`X1 W2 - X2 W1 == 0` proved over exact `ExactRat` arithmetic across an explicit affine
        // map covering the overlap; guarded on exact B-spline definitions, never fitted nets).
        // Tolerance proximity is kept strictly separate from exact identity (`base_coincidence_check`
        // falls through to upstream's distance + normal + curvature checks for non-identical pairs).
        k.check_cancelled(OP_COINC)?;
        if let (SurfaceKind::BSpline(a), SurfaceKind::BSpline(b)) = (self.kind(), other.kind()) {
            if crate::surface::bspline_coincide::is_exact_bspline_definition(self)
                && crate::surface::bspline_coincide::is_exact_bspline_definition(other)
            {
                if let (Some(na), Some(nb)) = (a.gw_nurb(), b.gw_nurb()) {
                    if crate::surface::bspline_coincide::certify_nurbs_full_coincidence_cancellable(
                        na,
                        nb,
                        whole_surface,
                        &|| k.is_cancelled(),
                    ) == Some(true)
                    {
                        res.are_coincident = true;
                        // Only the whole-surface result carries a measured maximum.
                        // Keep the overlap-mode sentinel: face intersection uses it
                        // to distinguish a coincidence result without that measurement.
                        if whole_surface {
                            res.max_distance = 0.0;
                        }
                        return Ok(res);
                    }
                }
            }
        }
        // A cancelled exact check answers "not certified"; report the cancellation instead.
        k.check_cancelled(OP_COINC)?;

        if whole_surface {
            return self.whole_surface_coincidence(k, other, &domain0, &domain1, tol_3d, res);
        }

        if cone_and_torus_are_distinct(self, other)
            || extrusions_touch_only_at_boundary(self, other, tol_3d)
        {
            return Ok(res);
        }

        if let (SurfaceKind::Torus(a), SurfaceKind::Torus(b)) = (self.kind(), other.kind()) {
            if a.base.planar_generator
                && b.base.planar_generator
                && self.same_analytic_surface(other, tol_3d, &bbox0.union(&bbox1)) == Some(false)
            {
                return Ok(res);
            }
        }

        // Now we're looking for any partial overlap.

        // Create two sets of boundary curves.
        // (not upstream: kept on the surfaces across checks, see BoundaryMemo)
        let all0 = boundary_curves(k, self, &domain0)?;
        let all1 = boundary_curves(k, other, &domain1)?;
        let mut bdrys0: Vec<Option<&Curve>> = all0.iter().map(Option::as_ref).collect();
        let mut bdrys1: Vec<Option<&Curve>> = all1.iter().map(Option::as_ref).collect();

        // We check angles a lot, so get a good angular tolerance.
        let bbox = bbox0.union(&bbox1);
        let ang_tol_rad = tol_3d / bbox.size().length();

        // The inner loop gets called four times for each curve.
        // Factor out some things that are better done just once for each.
        for slot in &mut bdrys1 {
            let degenerate = match slot {
                Some(c) => c.is_degenerate(k, EFF_ZERO, None)?,
                None => false,
            };
            if degenerate {
                *slot = None;
            }
        }

        // The boundary curves' caches, built at their first intersection and kept
        // for the rest of the check (upstream keeps them on the curves).
        let mut caches0: Vec<Option<CurveCache<OperandObject>>> = Vec::new();
        caches0.resize_with(bdrys0.len(), || None);
        let mut caches1: Vec<Option<CurveCache<OperandObject>>> = Vec::new();
        caches1.resize_with(bdrys1.len(), || None);

        // Set this True as default, so that we can just return if found.
        res.are_coincident = true;

        // Double loop over the two surface's boundary curves.
        for ((ii, crv0), cache0) in bdrys0.iter_mut().enumerate().zip(caches0.iter_mut()) {
            let Some(crv0) = crv0.as_ref() else { continue };
            if crv0.is_degenerate(k, EFF_ZERO, None)? {
                continue;
            }
            let crv_dom0 = if ii == 0 || ii == 2 {
                domain0.u_interval()
            } else {
                domain0.v_interval()
            };

            for ((jj, crv1), cache1) in bdrys1.iter().enumerate().zip(caches1.iter_mut()) {
                let Some(crv1) = crv1.as_ref() else { continue };
                let crv_dom1 = if jj == 0 || jj == 2 {
                    domain1.u_interval()
                } else {
                    domain1.v_interval()
                };

                // Check for intersections.
                let sols = boundary_intersections(
                    k, crv0, &crv_dom0, crv1, &crv_dom1, tol_3d, cache0, cache1,
                )?;

                // Check each boundary intersection for surface coincidence.
                for sol in sols.as_slice() {
                    // Note, for range sols we might think to use the midpoints.
                    // However, the parameterizations of the curves might well be
                    // different enough to make that invalid. So just use an end point.
                    let t0 = sol.start.param(0)?;
                    let t1 = sol.start.param(1)?;

                    // Get the surface uv's from the edge curve params.
                    let (uv0, uv_binorm0) = boundary_uv(&domain0, ii, t0);
                    let (uv1, uv_binorm1) = boundary_uv(&domain1, jj, t1);

                    // Now check the surfaces for coincidence at this point. A point
                    // where either surface cannot be evaluated (a degenerate corner)
                    // shows no coincidence; the other points still decide.
                    if !evaluate_pair(k, (self, uv0, &mut pvv0), (other, uv1, &mut pvv1))? {
                        continue;
                    }

                    // Now check 2nd order terms.
                    let matched =
                        ignored(check_shape_match(&mut pvv0, &mut pvv1, tol_3d, ang_tol_rad))?
                            .unwrap_or(false);
                    if !matched {
                        continue;
                    }

                    if sol.solution_type == SolutionType::SingleValue {
                        // If this hits the interior of both boundaries
                        if !crv_dom0.is_value_on_boundary(t0, EFF_ZERO).0
                            && !crv_dom1.is_value_on_boundary(t1, EFF_ZERO).0
                        {
                            return Ok(res);
                        }
                    } else {
                        // Range solution: edge-to-edge. Need to check binormals.
                        let binorm0 =
                            uv_binorm0.x * at3(&pvv0, 1, 0) + uv_binorm0.y * at3(&pvv0, 0, 1);
                        let binorm1 =
                            uv_binorm1.x * at3(&pvv1, 1, 0) + uv_binorm1.y * at3(&pvv1, 0, 1);
                        if binorm0.dot(binorm1) > 0.0 {
                            return Ok(res);
                        }
                    }
                }
            }
        }

        // Ok, no edge/edge intersections.
        // If there is coincidence, then one surface completely contains the other.
        // Drop any point from each to the other.
        let mut uv1 = domain1.mid();
        let pt1 = other.evaluate_point(k, uv1)?;
        let in_box = bbox0.contains_point(pt1, 0.0);
        let dropped = if in_box {
            ignored(surface_drop_point(
                k,
                self,
                pt1,
                &domain0,
                None,
                SolverOperation::Intersect,
            ))?
        } else {
            None
        };
        if let Some((true, uv0, dist)) = dropped {
            if dist <= tol_3d {
                // Point coincidence, check normals and curvature (a point either
                // surface cannot evaluate there shows no coincidence).
                if evaluate_pair(k, (self, uv0, &mut pvv0), (other, uv1, &mut pvv1))?
                    && ignored(check_shape_match(&mut pvv0, &mut pvv1, tol_3d, ang_tol_rad))?
                        .unwrap_or(false)
                {
                    return Ok(res);
                }
            }
        }

        // Repeat the other way around.
        let uv0 = domain0.mid();
        let pt0 = self.evaluate_point(k, uv0)?;
        let in_box = bbox1.contains_point(pt0, 0.0);
        let dropped = if in_box {
            ignored(surface_drop_point(
                k,
                other,
                pt0,
                &domain1,
                None,
                SolverOperation::Intersect,
            ))?
        } else {
            None
        };
        if let Some((true, found_uv1, dist)) = dropped {
            uv1 = found_uv1;
            if dist <= tol_3d {
                // Point coincidence, check normals and curvature (a point either
                // surface cannot evaluate there shows no coincidence).
                if evaluate_pair(k, (self, uv0, &mut pvv0), (other, uv1, &mut pvv1))?
                    && ignored(check_shape_match(&mut pvv0, &mut pvv1, tol_3d, ang_tol_rad))?
                        .unwrap_or(false)
                {
                    return Ok(res);
                }
            }
        }

        // If we arrive here, we haven't found coincidence.
        res.are_coincident = false;
        Ok(res)
    }

    /// The whole surface branch of [`Surface::base_coincidence_check`]: matches the
    /// corners to find how the parameterisations map onto each other, then drops a
    /// 6x6 grid of this surface's points to `other`.
    #[allow(clippy::too_many_lines)]
    fn whole_surface_coincidence(
        &self,
        k: &Kernel,
        other: &Self,
        domain0: &Extent2d,
        domain1: &Extent2d,
        tol_3d: f64,
        mut res: Coincidence,
    ) -> Result<Coincidence> {
        // (the statuses upstream ignores here are passed on as the fork does, WR-663,
        // tangency-labs/smlib 21dcf69)
        // First collect the corner points: Eval Surfaces at normalized domain corners
        let mut pts1 = [[Vec3::UNDEF; 2]; 2];
        let mut pts2 = [[Vec3::UNDEF; 2]; 2];
        for ii in 0..2 {
            for jj in 0..2 {
                let (fi, fj) = (f64::from(ii as u8), f64::from(jj as u8));
                // surface1 corners
                if let Some(slot) = pts1.get_mut(ii).and_then(|r| r.get_mut(jj)) {
                    *slot = self.evaluate_point(k, domain0.evaluate(fi, fj))?;
                }
                // surface2 corners
                if let Some(slot) = pts2.get_mut(ii).and_then(|r| r.get_mut(jj)) {
                    *slot = other.evaluate_point(k, domain1.evaluate(fi, fj))?;
                }
            }
        }
        let p1 = |i: usize, j: usize| {
            pts1.get(i)
                .and_then(|r| r.get(j))
                .copied()
                .unwrap_or(Vec3::UNDEF)
        };
        let p2 = |i: usize, j: usize| {
            pts2.get(i)
                .and_then(|r| r.get(j))
                .copied()
                .unwrap_or(Vec3::UNDEF)
        };

        // Find out which other corner matches this->corner[0][0].
        let mut idx00: i32 = -1;
        let mut jdx00: i32 = -1;
        'search: for ii in 0..2 {
            for jj in 0..2 {
                if p1(0, 0).closer_than(tol_3d, p2(ii, jj)) {
                    idx00 = ii as i32;
                    jdx00 = jj as i32;
                    break 'search;
                }
            }
        }

        // not coincident - when no other->corner matches this->corner[0][0]
        if idx00 < 0 {
            return Ok(res);
        }
        let (i00, j00) = (idx00 as usize, jdx00 as usize);

        // not coincident - When opposite corners don't match
        if !p1(1, 1).closer_than(tol_3d, p2(1 - i00, 1 - j00)) {
            return Ok(res);
        }

        // There are now 2 possible this->corners can match other->Corner[idx00][1-jdx00]
        let (idx10, jdx10): (i32, i32);
        if p1(1, 0).closer_than(tol_3d, p2(i00, 1 - j00)) {
            // not coincident - when this->corner[0][1] does not match opposite
            // other->corner[1-idx00][jdx00]
            if !p1(0, 1).closer_than(tol_3d, p2(1 - i00, j00)) {
                return Ok(res);
            }
            idx10 = idx00;
            jdx10 = 1 - jdx00;
        } else if p1(1, 0).closer_than(tol_3d, p2(1 - i00, j00)) {
            // not coincident - when this->corner[1][0] does not match opposite
            // other->corner[idx00][1-jdx00]
            if !p1(0, 1).closer_than(tol_3d, p2(i00, 1 - j00)) {
                return Ok(res);
            }
            idx10 = 1 - idx00;
            jdx10 = jdx00;
        } else {
            // not coincident - when other->Corner[idx00][1-jdx00] has no this->corner
            // matches
            return Ok(res);
        }

        // arrive here when 4 thisSurface->Corners are coincident with some
        // otherSurface->corners.

        // Set eOrient, dDirU, dDirV.
        let mut dir_u = 1.0;
        let mut dir_v = 1.0;
        let match00 = 2 * idx00 + jdx00;
        let match10 = 2 * idx10 + jdx10;
        let orient = if super::p2::is_even(match00 + match10) {
            OrientType::Same
        } else {
            OrientType::Opposite
        };
        if match00 > match10 {
            dir_u = -1.0;
        }
        if match00 > 0 && match10 > 0 {
            dir_v = -1.0;
        }

        // Now check V seams - periodic in U (this will work for singularities with
        // nonZeroTangent evaluations)
        if p1(0, 0).closer_than(tol_3d, p1(1, 0)) {
            // Closed in u (on surf 1).
            // (a corner either surface cannot differentiate, such as a degenerate
            // one, leaves the direction guess as it is: the grid of drops below
            // decides coincidence, the direction only seeds their guesses)
            let uv1 = domain0.evaluate(0.0, 0.0);
            let uv2 = domain1.evaluate(f64::from(idx00 as u8), f64::from(jdx00 as u8));
            if let (Some((_, su0, _)), Some((_, su1, sv1))) = (
                ignored(self.evaluate_1st_derivatives(k, uv1, true, true))?,
                ignored(other.evaluate_1st_derivatives(k, uv2, true, true))?,
            ) {
                let other_dir = if orient == OrientType::Same { su1 } else { sv1 };
                if su0.dot(other_dir) < 0.0 {
                    dir_u = -1.0;
                }
            }
        }

        // Now check U seams - periodic in V
        if p1(0, 0).closer_than(tol_3d, p1(0, 1)) {
            // Closed in v (on surf 1).
            // (as for the u direction above)
            let uv1 = domain0.evaluate(0.0, 0.0);
            let uv2 = domain1.evaluate(f64::from(idx00 as u8), f64::from(jdx00 as u8));
            if let (Some((_, _, sv0)), Some((_, su1, sv1))) = (
                ignored(self.evaluate_1st_derivatives(k, uv1, true, true))?,
                ignored(other.evaluate_1st_derivatives(k, uv2, true, true))?,
            ) {
                let other_dir = if orient == OrientType::Same { sv1 } else { su1 };
                if sv0.dot(other_dir) < 0.0 {
                    dir_v = -1.0;
                }
            }
        }

        // arrive here when - parameterization-mapping info is complete: eOrient, dDirU,
        // dDirV. Now just check a grid of sample points. No reason to do boundaries
        // specially. We'll evaluate our surface, and DropPoint to the other, using
        // guess points derived from the parameterization-mapping info.
        res.max_distance = 0.0;

        // For a grid of 6x6 sample points
        let denom = (NUM_SAMPLES - 1) as f64;
        for ii in 0..NUM_SAMPLES {
            let u = ii as f64 / denom;
            for jj in 0..NUM_SAMPLES {
                // skip corners - already did the corners
                if (ii == 0 || ii == NUM_SAMPLES - 1) && (jj == 0 || jj == NUM_SAMPLES - 1) {
                    continue;
                }
                let v = jj as f64 / denom;

                // this surface(dU,dV) point
                let uv1 = domain0.evaluate(u, v);
                let pt1 = self.evaluate_point(k, uv1)?;

                // sUV1 =map=> sUV2
                let normalized_uv2 = super::p2::map_uv(u, v, orient, dir_u, dir_v);
                let guess_uv2 = domain1.evaluate(normalized_uv2.x, normalized_uv2.y);

                let dropped = ignored(surface_drop_point(
                    k,
                    other,
                    pt1,
                    domain1,
                    Some(guess_uv2),
                    SolverOperation::Minimize,
                ))?;

                // Not Coincident - when DropPoint can't find an otherSurface point
                // within dThisXSectTol3d.
                let Some((success, _, dist)) = dropped else {
                    return Ok(res);
                };
                if !success || dist > tol_3d {
                    return Ok(res);
                }

                // Save max dist between surfaces
                if dist > res.max_distance {
                    res.max_distance = dist;
                }
            }
        }

        // all done - Everything matches.
        res.are_coincident = true;
        Ok(res)
    }
}

// ---- CreateBlendSurface -------------------------------------------------------------------------

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part16: Sized {
    #[allow(clippy::too_many_arguments)]
    fn create_blend_surface(
        &self,
        k: &Kernel,
        curve1: &Curve,
        ivl1: &Extent1d,
        off_to_the_right: bool,
        surface2: &Self,
        curve2: &Curve,
        ivl2: &Extent1d,
        in_from_the_left: bool,
        tolerance: f64,
        opt_ds_def: Option<&DerivSurfDefinition<'_>>,
    ) -> Result<Self>;
}

impl SurfaceInGeometry9Part16 for Surface {
    /// The G1/G2/G3 blend between boundary curve `curve1` of this surface and boundary
    /// curve `curve2` of `surface2` (`CreateBlendSurface`): cross derivatives sampled
    /// along both curves (each with the other as tangent reference), interpolated
    /// into cross sections that are skinned with the curves as rails.
    /// `off_to_the_right` picks the side of `curve1`, `in_from_the_left` that of
    /// `curve2`; `tolerance` `0` interpolates the samples, else approximates. The
    /// optional definition must describe a blend from surface boundary curves; its
    /// tangency type and start/end angles are overridden as upstream does.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a curve that is not a B-spline kind; `SM_ERR` for an invalid
    /// definition or a failing skin; count-safety failures from the sampler;
    /// [`SolidError::Unported`] from the evaluations (`surface.surface_p5`,
    /// `DropPoint`).
    #[allow(clippy::too_many_arguments)]
    fn create_blend_surface(
        &self,
        k: &Kernel,
        curve1: &Curve,
        ivl1: &Extent1d,
        off_to_the_right: bool,
        surface2: &Self,
        curve2: &Curve,
        ivl2: &Extent1d,
        in_from_the_left: bool,
        tolerance: f64,
        opt_ds_def: Option<&DerivSurfDefinition<'_>>,
    ) -> Result<Self> {
        // check assumptions - curves currently must be BSplineCurves
        let (Some(rail1), Some(rail2)) = (b_spline_part(curve1), b_spline_part(curve2)) else {
            return Err(SolidError::invalid_input(
                OP_BLEND,
                "input curves must currently be SmBSplineCurves",
            ));
        };

        // select blending options
        let mut def = if let Some(d) = opt_ds_def {
            let mut def = *d;
            if !def.is_from_surface_boundary_curve() {
                return Err(SolidError::surface(
                    OP_BLEND,
                    SurfaceFailure::BlendDefinitionNotFromBoundary,
                ));
            }
            def.tangency_type = TangencyType::DirToReferenceCurve;
            def.start_angle_deg = 0.0; // no rotations about boundary curves wanted
            def.end_angle_deg = 0.0; // no rotations about boundary curves wanted
            def
        } else {
            DerivSurfDefinition {
                num_samples: 100,
                tangency_type: TangencyType::DirToReferenceCurve,
                start_deriv_dir_angle_deg: 0.0,
                end_deriv_dir_angle_deg: 0.0,
                tangent_reference: None,
                start_tan_length: 1.0,
                end_tan_scale: 1.0,
                start_angle_deg: 0.0,
                end_angle_deg: 0.0,
                vector: Vec3::new(0.0, 0.0, 0.0),
                curvature_type: super::p2::CurvatureType::G2FromSurface,
                blend_end_type: super::p2::BlendEndType::NoCusp,
                start_radius: 0.0,
                end_rad_scale: 0.0,
                curvature_reference: None,
                flip_curvature: false,
            }
        };

        // Sample locals
        let num_derivs = def.num_derivs();
        let want_higher = [num_derivs >= 2, num_derivs >= 3];

        // Get Sample Values from Face1/Edge1 using edge2 as tangentReference
        def.tangent_reference = Some(curve2);
        let (start, start_status) = def.sample_values_with_status(
            k,
            self,
            curve1,
            ivl1,
            SampleOptions {
                off_to_the_right,
                start_at_boundary: true, // blend starts at crCurve1 and moves to the reference
                want_higher,
            },
        )?;
        // (status ignored upstream; passed on as the fork does, WR-663,
        // tangency-labs/smlib 21dcf69)
        start_status?;

        // Get Sample Values from Face2/Edge2 using edge1 as tangentReference
        def.tangent_reference = Some(curve1);
        // Native reuses sParams, but GetSampleValues first calls ReSet, which
        // zeroes its previous contents. The independent end.params matches that.
        let (end, end_status) = def.sample_values_with_status(
            k,
            surface2,
            curve2,
            ivl2,
            SampleOptions {
                off_to_the_right: in_from_the_left,
                start_at_boundary: false, // blend stops at crCurve2 starting from the reference
                want_higher,
            },
        )?;
        end_status?;

        // use samples to build cross-section curves that capture the G1/G2/G3 shapes
        // (the status is not checked upstream; passed on as the fork does)
        let cross_sections = def.create_cross_section_curves(&CrossSectionValues {
            start_pos: &start.positions,
            start_1st_derivs: &start.first_derivs,
            start_2nd_derivs: start.second_derivs.as_deref(),
            start_3rd_derivs: start.third_derivs.as_deref(),
            end_pos: Some(&end.positions),
            end_1st_derivs: Some(&end.first_derivs),
            end_2nd_derivs: end.second_derivs.as_deref(),
            end_3rd_derivs: end.third_derivs.as_deref(),
        })?;

        // Skin cross sections with blend endCurves as Rail constraints to build the
        // G1/G2/G3 blend
        let mut start_rail = rail1.copy();
        let mut end_rail = rail2.copy();
        // (the status is not checked upstream: a NULL blend surface is SM_ERR below)
        let blend = match def.skin_deriv_surface(
            k,
            &cross_sections,
            &end.params,
            &mut start_rail,
            Some(&mut end_rail),
            tolerance,
        ) {
            Ok(blend) => blend,
            // too few intersection parameters: upstream reads and writes past the end of
            // its array here (UB-157), which the port does not reproduce
            Err(e @ (SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. })) => {
                return Err(e)
            }
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            // a NULL blend surface
            Err(e) => {
                return Err(Failure::new(OP_BLEND, SurfaceFailure::BlendSurfaceNotMade)
                    .caused_by(e)
                    .into_error())
            }
        };
        Ok(Self::from(blend))
    }
}

// ---- GlobalLineIntersect / GlobalCurveIntersect -----------------------------------------------------

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part17: Sized {
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect_with_context<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        context: &'c mut (dyn SurfaceSolveContext<O> + 'c),
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn base_global_line_intersect<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn base_global_line_intersect_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect_held<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        held: &mut HeldSolveCache<O>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    fn global_line_intersect_held_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        held: &mut HeldSolveCache<O>,
        context: &mut dyn SurfaceSolveContext<O>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    fn global_line_intersect_held_from<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: O,
        held: &mut HeldSolveCache<O>,
        context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect_built<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        face_cache: &mut dyn FaceSolveCache<O>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn global_curve_intersect_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        cache: Option<&mut SurfaceCache<O>>,
        context: &mut dyn SurfaceSolveContext<O>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
}

impl SurfaceInGeometry9Part17 for Surface {
    /// Intersections of the line `line_point + t * line_vector` with the surface over
    /// `uv_domain` (`GlobalLineIntersect`): the plane override for a plane, else
    /// [`Surface::base_global_line_intersect`]. `surface` is this surface's handle in
    /// the solutions' objects.
    ///
    /// # Errors
    ///
    /// Those of the kind's body.
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        self.global_line_intersect_in(
            k,
            Some(surface),
            None,
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            fire_ray,
            distance_tolerance,
        )
    }

    /// [`Surface::global_line_intersect`] over `cache`, this surface's cache when the
    /// caller holds it (upstream's `smsurf_GetSurfaceCache` hands every caller the
    /// one cache of the surface, with whatever tree and flags its holder set); `None`
    /// builds one. `surface` (optional) is this surface's handle.
    ///
    /// # Errors
    ///
    /// Those of the kind's body.
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        self.global_line_intersect_under(
            k,
            surface,
            cache,
            None,
            None,
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            fire_ray,
            distance_tolerance,
            None,
        )
    }

    /// [`Surface::global_line_intersect`] with caller-supplied topology prepared
    /// only if the inherited base solver requests a surface cache. Analytic
    /// overrides keep their existing dispatch and early-return behavior.
    ///
    /// # Errors
    /// Those of the line solve, cache preparation and trimmed point classification.
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect_with_context<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        context: &'c mut (dyn SurfaceSolveContext<O> + 'c),
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        self.global_line_intersect_under(
            k,
            surface,
            cache,
            Some(context),
            None,
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            fire_ray,
            distance_tolerance,
            None,
        )
    }

    /// `SmSurface::GlobalLineIntersect` (the base body): the line can be a ray
    /// (`fire_ray`, only the closest intersection is kept), an infinite line or a
    /// segment (`line_interval`). The solutions are `[line t, surface u, surface v]`,
    /// in increasing `t`. The line-surface leaf solves of the surface cache's tree are
    /// merged (duplicates dropped, solution pairs that bracket a stretch of line on
    /// the surface become ranges), and a line coincident with the surface becomes the
    /// range(s) of its drop onto it.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` for a zero line vector; `SM_ERR_NULL_POINTER` when the cache
    /// cannot be built; [`SolidError::Unported`]: `LocalPointSolve`
    /// (`surface.surface_p5`), `DropCurve` (`intersect.surface_drop_lib_p3`) and the
    /// callees of the leaf solves.
    #[allow(clippy::too_many_arguments)]
    fn base_global_line_intersect<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        self.base_global_line_intersect_in(
            k,
            Some(surface),
            None,
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            fire_ray,
            distance_tolerance,
        )
    }

    /// [`Surface::base_global_line_intersect`] over `cache` (see
    /// [`Surface::global_line_intersect_in`]).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::base_global_line_intersect`].
    #[allow(clippy::too_many_arguments)]
    fn base_global_line_intersect_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        let source = match cache {
            Some(c) => LineCacheSource::Caller(c),
            None => LineCacheSource::Fresh,
        };
        self.base_global_line_intersect_from(
            k,
            surface,
            source,
            None,
            None,
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            fire_ray,
            distance_tolerance,
            None,
        )
    }

    /// [`Surface::global_line_intersect`] with the surface's cache kept in `held`
    /// across calls, as upstream keeps it on the surface (`smsurf_GetSurfaceCache`):
    /// the first call builds it ([`get_surface_cache`]) and stores the outcome, later
    /// calls reuse it. A failed build is kept too: the build is deterministic, so
    /// building again from the same surface fails the same way (upstream retries it).
    /// A plane builds its own cache (only its coincident-line branch needs one).
    /// `held` must only ever be used with this surface, unchanged, and `surface`.
    ///
    /// # Errors
    ///
    /// As [`Surface::global_line_intersect`]; a kept failed build returns its error
    /// again.
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect_held<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        held: &mut HeldSolveCache<O>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        self.global_line_intersect_held_from(
            k,
            surface,
            held,
            None,
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            fire_ray,
            distance_tolerance,
        )
    }

    /// [`Self::global_line_intersect_held`] with an independent topology service.
    /// A retained trimmed cache receives classification even when no build occurs.
    /// `held` and the context must name the same unchanged geometry and topology.
    ///
    /// # Errors
    /// Those of the solve, cache preparation and face classification.
    fn global_line_intersect_held_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        held: &mut HeldSolveCache<O>,
        context: &mut dyn SurfaceSolveContext<O>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        self.global_line_intersect_held_from(
            k,
            surface,
            held,
            Some(context),
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            fire_ray,
            distance_tolerance,
        )
    }

    fn global_line_intersect_held_from<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: O,
        held: &mut HeldSolveCache<O>,
        context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        match self.kind() {
            SurfaceKind::Plane(p) => p.global_line_intersect_in(
                k,
                Some(surface),
                None,
                uv_domain,
                line_point,
                line_vector,
                line_interval,
                fire_ray,
                distance_tolerance,
            ),
            _ => self.base_global_line_intersect_from(
                k,
                Some(surface),
                LineCacheSource::Held(held),
                context,
                None,
                uv_domain,
                line_point,
                line_vector,
                line_interval,
                fire_ray,
                distance_tolerance,
                None,
            ),
        }
    }

    /// [`Surface::global_line_intersect`] whose surface cache, when the solve fetches
    /// one (`smsurf_GetSurfaceCache`), is `face_cache`'s: the caller that holds the
    /// face owning this surface builds the face's trimmed cache, and the solve's
    /// `sm_IsPointValid` runs its point test. A plane builds its own cache (only its
    /// coincident-line branch needs one), as in [`Surface::global_line_intersect_held`].
    /// The cache is built at most once.
    ///
    /// # Errors
    ///
    /// As [`Surface::global_line_intersect`]; a failed build is `SM_ERR_NULL_POINTER`
    /// (upstream's `NER`), [`SolidError::Unported`] passes through.
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect_built<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        face_cache: &mut dyn FaceSolveCache<O>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        match self.kind() {
            SurfaceKind::Plane(p) => p.global_line_intersect_in(
                k,
                Some(surface),
                None,
                uv_domain,
                line_point,
                line_vector,
                line_interval,
                fire_ray,
                distance_tolerance,
            ),
            _ => self.base_global_line_intersect_from(
                k,
                Some(surface),
                LineCacheSource::Face(face_cache),
                None,
                None,
                uv_domain,
                line_point,
                line_vector,
                line_interval,
                fire_ray,
                distance_tolerance,
                None,
            ),
        }
    }

    /// [`Surface::global_curve_intersect`] using real owning-face cache context
    /// supplied by the caller. The context is not consulted before the existing
    /// numerical fast paths reach their cache acquisition point.
    ///
    /// # Errors
    /// Those of the intersection, topology preparation and face classification.
    #[allow(clippy::too_many_arguments)]
    fn global_curve_intersect_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        cache: Option<&mut SurfaceCache<O>>,
        context: &mut dyn SurfaceSolveContext<O>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        self.global_curve_intersect_from(
            k,
            handles,
            cache,
            Some(context),
            None,
            uv_domain,
            curve,
            interval,
            distance_tolerance,
        )
    }
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part18: Sized {
    fn invert_point_near_singularity(
        &self,
        k: &Kernel,
        test_pt: Point3,
        uv_domain: &Extent2d,
        uv_guess: Point2,
        tol: f64,
    ) -> Result<SingularityInversion>;
}

impl SurfaceInGeometry9Part18 for Surface {
    /// The parameters of the closest point of the surface to `test_pt` near a
    /// singularity (`InvertPointNearSingularity`): Newton steps do not work there, so
    /// the two directions are solved separately. The guess itself, or the pole next
    /// to it, may already be the answer; else the degenerate parameter is found where
    /// the surviving tangent points to the test point
    /// ([`Surface::find_degen_param_for_direction`]), and the other parameter by
    /// dropping the point to the iso curve there. Not upstream: where the surface's
    /// point evaluation has a rounding bound ([`point_rounding`]), an answer proven
    /// farther from `test_pt` than the guess is refused (upstream reports it found),
    /// the evaluations' rounding charged to both distances, and so is one proven farther
    /// than the point the test point drops to on the singular boundary (the method
    /// assumes that boundary is a pole; where a point of it is nearer, it is not).
    ///
    /// # Errors
    ///
    /// The status of a failing degenerate parameter search (`SM_ERR` when it does not
    /// converge) or iso curve creation or curve drop; `SM_ERR` for an answer proven
    /// farther from `test_pt` than the guess or than a point of the singular boundary
    /// (the boundary is then not a pole), or for a distance that is not enclosed (not a
    /// number, or at a point past a rational net's knots);
    /// [`SolidError::Unported`] from the evaluations and drops.
    fn invert_point_near_singularity(
        &self,
        k: &Kernel,
        test_pt: Point3,
        uv_domain: &Extent2d,
        uv_guess: Point2,
        tol: f64,
    ) -> Result<SingularityInversion> {
        self.invert_point_near_singularity_for(k, test_pt, uv_domain, uv_guess, tol, false)
    }
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part19: Sized {
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn local_line_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Point3,
        interval: &Extent1d,
        distance_tolerance: f64,
        accuracy_tolerance: f64,
        uv_guess: Point2,
    ) -> Result<LineIntersection>;
}

impl SurfaceInGeometry9Part19 for Surface {
    /// Local intersection of the line `line_point + t * line_vector` with the surface
    /// from the guess `uv_guess` (`LocalLineIntersect`): the line is projected to the
    /// tangent plane and the UV shifts taken from that (quadratic convergence in the
    /// general case, at most 50 steps, three boundary hits stop it). When that does
    /// not converge the general curve/surface local intersector runs, from the last UV
    /// and then from the guess. A result off the boundary is a boundary solution that
    /// may not be precise.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a zero line vector; those of the evaluations and of
    /// [`Surface::local_curve_intersect`].
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn local_line_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Point3,
        interval: &Extent1d,
        distance_tolerance: f64,
        accuracy_tolerance: f64,
        uv_guess: Point2,
    ) -> Result<LineIntersection> {
        let mut out = LineIntersection {
            found: false,
            uv: Point2::UNDEF,
            t: UNDEF_DOUBLE,
            deviation: UNDEF_DOUBLE,
            point: Vec3::UNDEF,
            normal: Vec3::UNDEF,
        };

        // Error if zero line vector.
        if line_vector.length_squared() < EFF_ZERO_SQ {
            return Err(
                Failure::new(OP_LOCAL_LINE, SurfaceFailure::LineDirectionZero)
                    .with_status(SM_ERR)
                    .into_error(),
            );
        }

        let mut uv = uv_domain.clamp_point(uv_guess);
        let accuracy_squared = accuracy_tolerance * accuracy_tolerance;

        // Evaluate surface at starting guess (nonZeroTangent values, upper half only).
        let flags = EvaluateFlags {
            only_upper_half: true,
            ..Default::default()
        };
        let pvv = |s: &Self, uv: Point2| -> Result<(Vec3, Vec3, Vec3)> {
            let m = s.evaluate(k, uv, 1, 1, flags)?;
            let at = |i: usize, j: usize| {
                m.get(i).and_then(|r| r.get(j)).copied().ok_or_else(|| {
                    SolidError::surface(
                        OP_LOCAL_LINE,
                        SurfaceFailure::Defect {
                            why: "the surface's evaluation returned too few derivatives, \
                                  though it returns the orders 0..=1 in u and v asked of it",
                        },
                    )
                })
            };
            Ok((at(0, 0)?, at(1, 0)?, at(0, 1)?))
        };
        let (mut srf_pnt, mut du, mut dv) = pvv(self, uv)?;

        // Get corresponding starting guess on line.
        let mut t = line_closest_point(line_point, line_vector, srf_pnt);
        t = interval.clamp_value(t);
        let orig_t = t;

        // Local progress variables.
        let mut num_boundary_hits = 0;
        let mut last_dist = BIG_DOUBLE;
        let uv_tol =
            EFF_ZERO * (1.0 + uv_domain.max().max_dimension() + uv_domain.min().max_dimension());

        let max_iters = 50;
        for i in 0..max_iters {
            // State at top of loop:
            // - Surface has been evaluated at latest uv: srf_pnt, du, dv.
            // - t is set to the current line-parameter guess.
            let line_pnt = line_point + t * line_vector;
            let dist_sq = srf_pnt.distance_squared(line_pnt);
            if dist_sq < accuracy_squared {
                out.found = true;
                out.uv = uv;
                out.t = t;
                out.deviation = crate::geom::vector3d::sqrt(dist_sq);
                out.point = srf_pnt;

                let mut normal = du.cross(dv);
                if normal.length_squared() < EFF_ZERO_SQ {
                    normal = self.evaluate_normal(k, uv, Side::Left, Side::Left)?;
                }
                out.normal = normal;
                return Ok(out);
            }

            // Make sure we are converging - if not just break and use general
            // algorithm.
            if dist_sq >= last_dist && i > 4 {
                break;
            }
            last_dist = dist_sq;

            // This version of LinePlaneIntersect() returns the uv shift explicitly.
            let Ok((new_t, shift_u, shift_v)) =
                line_plane_intersect_uv(line_point, line_vector, srf_pnt, du, dv)
            else {
                break;
            };
            t = new_t;

            uv += Point2::new(shift_u, shift_v);
            if uv_domain.contains_point(uv, uv_tol) {
                num_boundary_hits = 0;
            } else {
                num_boundary_hits += 1;
                if num_boundary_hits >= 3 {
                    return Ok(out);
                }
                uv = uv_domain.clamp_point(uv);
            }

            (srf_pnt, du, dv) = pvv(self, uv)?;
        }

        // If we make it to here then we did not converge. Try a more sophisticated
        // technique that involves curve solving.
        let tmp_line = Curve::from(Line::infinite(line_point, line_vector, 3, false));

        // First try it from the uv value that our iteration ended up at.
        let mut found = self.local_curve_intersect(
            k,
            uv_domain,
            &tmp_line,
            interval,
            distance_tolerance,
            uv,
            t,
        )?;
        if found.is_none() {
            // Try again, from the original uv guess.
            found = self.local_curve_intersect(
                k,
                uv_domain,
                &tmp_line,
                interval,
                distance_tolerance,
                uv_guess,
                orig_t,
            )?;
        }
        if let Some(f) = found {
            out.found = true;
            out.uv = f.uv;
            out.t = f.t;
            out.deviation = f.deviation;
            out.point = self.evaluate_point(k, f.uv)?;
            out.normal = self.evaluate_normal(k, f.uv, Side::Left, Side::Left)?;
        }
        Ok(out)
    }
}

// ---- sm_ExtractIsoCurve / sm_IntersectSrfBndryCrv ------------------------------------------------------

/// Lifts a straight UV curve that runs along an iso line of `surface` to the iso curve
/// (`sm_ExtractIsoCurve`): `None` when `uv_curve` is not a linear curve with two
/// control points along a constant `u` or `v` (a degenerate or diagonal curve), when
/// the iso curve cannot be made or has an end knot of too high multiplicity. The iso
/// curve is trimmed to the UV curve's extent, reversed when the UV curve runs
/// backwards and reparameterised to `interval`; the maximum approximation deviation
/// is always `0`. A degenerate iso curve is returned as is.
///
/// # Errors
///
/// [`SolidError::Unported`] from the iso curve creation (surface kinds without it) and
/// the evaluations; other failures return `None` as upstream.
pub fn extract_iso_curve(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    uv_curve: &BSplineCurve,
    interval: &Extent1d,
    this_approx_tol_3d: f64,
) -> Result<Option<Curve>> {
    // Check to see if the UV curve corresponds to an ISO curve on the surface. If it
    // does then extract it from the surface.
    if uv_curve.degree()? > 1 || uv_curve.number_control_points()? > 2 {
        return Ok(None);
    }

    // get UVCurve endPoints clamped to crUVDomain
    let ends = uv_curve.ends()?;
    let (mut start_pnt, end_pnt) = (ends.start, ends.end);
    let uv_start = uv_domain.clamp_point(Point2::new(start_pnt.x, start_pnt.y));
    let uv_end = uv_domain.clamp_point(Point2::new(end_pnt.x, end_pnt.y));

    // locals
    let x_tol = EFF_ZERO * (1.0 + uv_domain.size().x);
    let y_tol = EFF_ZERO * (1.0 + uv_domain.size().y);
    let reverse;
    let trim_ivl;
    let iso = if (start_pnt.x - end_pnt.x).abs() < x_tol && (start_pnt.y - end_pnt.y).abs() > y_tol
    {
        // when UVCurve is a constant U, varying V isoCurve: make sure UVEndPoints are
        // clamped in X direction
        if start_pnt.x < uv_domain.min().x {
            start_pnt.x = uv_domain.min().x;
        } else if start_pnt.x > uv_domain.max().x {
            start_pnt.x = uv_domain.max().x;
        }
        // get curve trim interval, remember if curve is running reversed
        if start_pnt.y > end_pnt.y {
            trim_ivl = Extent1d::from_min_max(uv_end.y, uv_start.y);
            reverse = true;
        } else {
            trim_ivl = Extent1d::from_min_max(uv_start.y, uv_end.y);
            reverse = false;
        }
        // set up UVSpace min/max points and UVDomain
        let mut min = uv_domain.min();
        let mut max = uv_domain.max();
        min.y = trim_ivl.min();
        max.y = trim_ivl.max();
        let trim_domain = Extent2d::from_points(min, max);

        // Create constant U isoParameterCurve in the trim domain to ApproxTol/3.0
        let Some(iso) = ignored(surface.create_iso_parametric_curve(
            k,
            SurfParamType::U,
            start_pnt.x,
            this_approx_tol_3d / 3.0,
            Some(&trim_domain),
            false,
        ))?
        else {
            return Ok(None);
        };
        iso.curve
    } else if (start_pnt.y - end_pnt.y).abs() < y_tol && (start_pnt.x - end_pnt.x).abs() > x_tol {
        // else if UVCurve varies in U direction: make sure curve is clamped in V
        if start_pnt.y < uv_domain.min().y {
            start_pnt.y = uv_domain.min().y;
        } else if start_pnt.y > uv_domain.max().y {
            start_pnt.y = uv_domain.max().y;
        }
        // get UVTrimCurve, remember when curve runs in negative direction
        if start_pnt.x > end_pnt.x {
            trim_ivl = Extent1d::from_min_max(uv_end.x, uv_start.x);
            reverse = true;
        } else {
            trim_ivl = Extent1d::from_min_max(uv_start.x, uv_end.x);
            reverse = false;
        }

        // set up UVSpace min/max points and UVDomain
        let mut min = uv_domain.min();
        let mut max = uv_domain.max();
        min.x = trim_ivl.min();
        max.x = trim_ivl.max();
        let trim_domain = Extent2d::from_points(min, max);

        // Create constant V isoParameterCurve in the trim domain to ApproxTol/3.0
        let Some(iso) = ignored(surface.create_iso_parametric_curve(
            k,
            SurfParamType::V,
            start_pnt.y,
            this_approx_tol_3d / 3.0,
            Some(&trim_domain),
            false,
        ))?
        else {
            return Ok(None);
        };
        iso.curve
    } else {
        // UVCurve is degenerate
        return Ok(None);
    };
    let mut iso = iso;

    // signal failures and catch degenerate 3dCurves
    if iso.is_degenerate(k, EFF_ZERO, None)? {
        return Ok(Some(iso));
    }

    // Check starting and ending knots for too high multiplicity.
    let Some((_, multiplicities)) = ignored(iso.knots(k, None))? else {
        return Ok(None);
    };
    let degree = iso.degree()?;
    if multiplicities.first().is_some_and(|m| *m > degree + 1)
        || multiplicities.last().is_some_and(|m| *m > degree + 1)
    {
        return Ok(None);
    }

    // Trim ISO curve Trim it to the length of the input UVTrimCurve line (may snap the
    // interval by tol to existing knots).
    // (an iso curve that cannot be trimmed, reversed or reparameterized is no output
    // curve, as the fork, WR-663, tangency-labs/smlib 1612a7d)
    let mut trim = trim_ivl;
    if ignored(iso.trim(k, &mut trim, TrimMode::default()))?.is_none() {
        return Ok(None);
    }

    // when needed - reverse isoParamCurve parameterization to equal input UVTrimcCurve
    // direction
    if reverse {
        let natural = iso.natural_interval();
        if ignored(iso.reverse_parameterization(k, &natural))?.is_none() {
            return Ok(None);
        }
    }

    // Set IsoCurve parameterization to equal input interval
    if ignored(iso.edit_parameterization(k, interval))?.is_none() {
        return Ok(None);
    }
    Ok(Some(iso))
}

/// Intersects `surface` with the iso-parameter curve of `curve_surface` at
/// `iso_parameter` in direction `param` near the guess (`sm_IntersectSrfBndryCrv`).
/// A degenerate iso curve, or one lying in the surface at the guess (its tangent
/// perpendicular to the surface normal within 0.05 degrees), has no solution.
///
/// # Errors
///
/// Those of the iso curve and surface evaluations and of
/// [`Surface::local_curve_intersect`]; [`SolidError::Unported`] for a curve surface
/// that is not a B-spline kind.
#[allow(clippy::too_many_arguments)]
pub fn intersect_srf_bndry_crv(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    curve_surface: &Surface,
    param: SurfParamType,
    iso_parameter: f64,
    tol_3d: f64,
    guess_uv: Point2,
    guess_t: f64,
) -> Result<BoundaryIntersection> {
    let mut out = BoundaryIntersection {
        found: false,
        uv: Point2::UNDEF,
        t: UNDEF_DOUBLE,
        deviation: UNDEF_DOUBLE,
        tangency: false,
    };

    // specify CurveSurface 3DIsoParameterCurve
    let iso = super::p6::boundary_iso_curve(k, curve_surface, param, iso_parameter, true)?;

    // skip degenerate curves
    if iso.is_degenerate(k, EFF_ZERO, None)? {
        return Ok(out);
    }

    // If the curve is in the surface, don't even try: the solution can slip all
    // around. When the boundary curve is in the surface, then the regular intersector
    // will work just fine, so just act like nothing happened.
    let pv = iso.evaluate(k, guess_t, 1, true, true)?;
    let tangent = pv.get(1).copied().ok_or_else(boundary_tangent_missing)?;
    let srf_norm = surface.evaluate_normal(k, guess_uv, Side::Right, Side::Right)?;
    if srf_norm.is_perpendicular_to(tangent, 0.05) {
        return Ok(out); // no solutions
    }

    // intersect the surface with specified isoParameterCurve
    let found = surface.local_curve_intersect(
        k,
        uv_domain,
        &iso,
        &iso.natural_interval(),
        tol_3d,
        guess_uv,
        guess_t,
    )?;

    // when a solution was found
    if let Some(f) = found {
        out.found = true;
        out.uv = f.uv;
        out.t = f.t;
        out.deviation = f.deviation;
        let pv = iso.evaluate(k, f.t, 1, true, true)?;
        let tangent = pv.get(1).copied().ok_or_else(boundary_tangent_missing)?;
        let normal = surface.evaluate_normal(k, f.uv, Side::Left, Side::Left)?;

        // when the angle curveTangent/SurfaceNormal angle is perpendicular to +/-5 deg
        let angle = tangent.angle_between(normal)?;
        if (angle - (PI / 2.0)).abs() < 0.01 {
            // ThisSurface/OtherSurface are tangent at this point
            out.tangency = true;
        }
    }
    Ok(out)
}
