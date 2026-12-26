// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurface`, part 6: the surface continuity across its knots, the natural UV trimming
//! loop, the derivative-surface sample values along a boundary curve, the local
//! curve/surface intersection, the simple curve/surface coincidence check, the
//! classification of a range intersection as a coincident stretch or a tangent point,
//! the surface/surface global solver's identical-solution test and the file-static
//! curve/surface local solve of the global solvers.
//!
//! Upstream: `source/SMLib/src/SmSurface.cpp`, `source/SMLib/inc/SmSurface.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`Surface::calculate_continuities`]               | `SmSurface::CalculateContinuities` (virtual; no surface kind overrides it) |
//! | [`Surface::continuities`], [`SurfaceContinuities`] | not upstream: the continuity arrays `SmSurfaceCache::BuildTreeBase` stores, as a memo on the surface |
//! | [`Surface::create_natural_uv_trim_curves`], [`NaturalUvTrimCurves`] | `SmSurface::CreateNaturalUVTrimCurves` |
//! | [`DerivSurfDefinition::sample_values`], [`SampleOptions`], [`DerivSampleValues`] | `SmDerivSurfDefinition::GetSampleValues` (from a surface boundary curve) |
//! | [`Surface::local_curve_intersect`], [`CurveIntersection`] | `SmSurface::LocalCurveIntersect` (virtual; not overridden) |
//! | [`Surface::simple_coincidence_checker`], [`Surface::simple_coincidence_checker_with_context`], [`Surface::simple_coincidence_checker_face_tested`] | `SmSurface::SimpleCoincidenceChecker` (virtual; not overridden) |
//! | [`Surface::classify_intersecting_range_solution`], [`RangeTangentPoint`] | `SmSurface::ClassifyIntersectingRangeSolution` |
//! | [`SsGlobalSolver::solutions_identical`]           | `SmSSGlobalSolver::IdenticalSolutions`           |
//! | [`sc_local_solve`], [`ScLocalSolveNodes`]         | `sm_SCLocalSolve` (static)                       |
//!
//! Deviations:
//! - **Out-params** become return values: `CalculateContinuities` returns the minimum
//!   and the per-knot continuities, `CreateNaturalUVTrimCurves` a
//!   [`NaturalUvTrimCurves`] (the optional gaps are always returned),
//!   `GetSampleValues` a [`DerivSampleValues`] (the optional second and third
//!   derivatives are asked for with flags), `LocalCurveIntersect` `None` for "no
//!   intersection", `SimpleCoincidenceChecker` `None` for "no coincidence" (the
//!   solution is only written upstream when one is found), and
//!   `ClassifyIntersectingRangeSolution` the degenerate flag with the tangent point it
//!   writes (`None` when `rSolPoint` is left unmodified). Allocation-only `SmContext` arguments are omitted; evaluation paths retain
//!   the caller's Kernel, including boundary iso curves. `ClassifyIntersectingRangeSolution`'s
//!   `dTol3d` and `sm_SCLocalSolve`'s `rdBestAnswerSoFarSq` are `NotUsed` upstream and
//!   dropped.
//! - **`sm_SCLocalSolve`** takes the data it reads from its tree nodes and Bezier patch
//!   instead of the nodes ([`ScLocalSolveNodes`]): the original surface of the surface
//!   node's cache (`sm_GetSurfaceToEvaluate`), the patch surface (`mBA_pSurface`) and
//!   the nodes' boxes. Its boundary iso curves (`SmIsoCurve` over the evaluated
//!   surface) retain the concrete Surface kind.
//! - **`SmSSGlobalSolver::IdenticalSolutions`** is the inherent
//!   [`SsGlobalSolver::solutions_identical`] (the trait method of
//!   [`GlobalSolve`](crate::geom::global_solver::GlobalSolve) calls it); a missing
//!   surface (upstream dereferences `NULL`) is `SM_ERR_NULL_POINTER`.
//! - **Ignored statuses.** Where upstream ignores an evaluation's status, its outputs
//!   keep their previous values (their initial values: zero vectors for
//!   `SmVector2d`/`SmVector3d` outputs it clears first, [`Vec3::UNDEF`] for default
//!   constructed points); [`SolidError::Unported`] is still propagated. Where the fork
//!   passes the status on (WR-663, tangency-labs/smlib 21dcf69: the coincidence
//!   check's boxes, points, normals and drops, the iso knots, the boundary sampler's
//!   parameter directions, unitizations and directional derivatives) the port returns
//!   it, and points that cannot be evaluated are not shown the same solution.
//! - **Iso curves.** `CreateIsoParametricCurve` is the B-spline, plane and surface of
//!   revolution and cone overrides (units `nurbs.b_spline_surface_p2`, `surface.plane_p1`,
//!   `surface.surf_of_revolution_p1`, `surface.cone_p1`); the base body (other kinds) belongs to
//!   `surface.surface_p5`. The plane's iso curve is its `SmLine`, the revolution's sweep
//!   iso curve its `SmCircle`, so their own `IsDegenerate`, `GetKnots` and
//!   `CalculateContinuities` overrides run.
//! - **Debug-only work** (drawing, dumps, `SM_ASSERT`, `WARN`) is not ported.
//! - **Back-edges.** Point drops, local solves, singularities, patch point solves and
//!   generic iso curves call `surface.surface_p5`; seam tests, global point solves and
//!   `SmCSIntersectENFO` call `surface.surface_p4`. Their missing downstream callees
//!   propagate [`SolidError::Unported`]. Callers retain the kernel; [`SsGlobalSolver`]
//!   holds it. Virtual plane overrides preserve its nonsingular, seam-free geometry.
//! - **Partial samples and bounds.** The status-aware boundary sampler retains
//!   written values and pads unwritten slots with zeros, matching `SmTArray::SetSize`
//!   (`calloc`/`memset`, not the vector default constructor). This lets the blend
//!   builder honor upstream's ignored sampling status without inventing values.
//!   Counts are checked and capped at [`MAX_BOUNDARY_SAMPLES`] before any allocation;
//!   outputs otherwise grow as samples are computed. No function here recurses.
//! - **[`LOCAL_CURVE_INTERSECT_STEPS`]** (not upstream) names the 20 iterations of
//!   `LocalCurveIntersect`'s solve, for callers that report them.
//! - **Seam reseed.** When `LocalCurveIntersect`'s point-match is not found, the
//!   near-tangent closest-point solve may still land within the distance tolerance
//!   while its residual is only the tilt. That point is a new guess for the same
//!   point-match, not an intersection.
//! - **Saddle reseed.** When the near-tangent point-match or closest-point solve lands on
//!   a stationary penetration extremum (`normal ⊥ C'(t)`, `dist >= distance_tolerance`)
//!   between two shallow crossings inside the leaf, the second-order signed normal height
//!   expansion `h + h' Δt + ½ h'' Δt² = 0` (`h · h'' < 0`) yields up to two seeds inside
//!   the leaf for the same point-match (`#27976`).
//! - **Continuity arrays.** Upstream's surface cache fills its U and V continuity arrays
//!   only when its tree is built (`BuildTreeBase`), so a cache made during a Boolean
//!   operation answers empty arrays to a reader that calls no `GetTree`
//!   (`GetDomainWithContinuity`, `LiftCurve`) until something builds it. The arrays are
//!   a function of the surface alone, so here every cache answers them the same, built
//!   or not, whatever ran before: [`Surface::continuities`] computes them on first use
//!   and keeps them in the surface's [`ContinuityMemo`].
pub(crate) use ::solidcore_geometry4::surface::surface::p6::*;
pub(crate) use ::solidcore_geometry5::surface::surface::p6::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p6::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p6::*;
use crate::methods::*;

use std::sync::{Arc, Mutex, OnceLock};

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p5::CurveMemoKey;
use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::solution_array::{
    Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest as CurveBoxRequest;
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;

use super::p1::CsIntersectEnfo;
use super::p2::{DerivSurfDefinition, TangencyType};
use super::p4::{global_point_solve_starts, NoObject};
use super::p5::DropPointOptions;
use super::{Surface, SurfaceKind};
use crate::surface::surface_cache::p1::{BaseTreeMemo, PolarMemo};

// ---- SmSurface members -------------------------------------------------------------------

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry8Part12: Sized {
    fn continuities(&self, k: &Kernel) -> Result<Arc<SurfaceContinuities>>;
    fn calculate_continuities(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)>;
    fn calculate_continuities_reached(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        reached: &mut Option<ContinuityType>,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)>;
    fn calculate_continuities_within(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        angle_deg: f64,
        reached: &mut Option<ContinuityType>,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)>;
    fn local_curve_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
        uv_guess: Point2,
        t_guess: f64,
    ) -> Result<Option<CurveIntersection>>;
    #[allow(clippy::too_many_arguments)]
    fn saddle_crossing_seeds(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        uv: Point2,
        t: f64,
        distance_tolerance: f64,
    ) -> Result<Vec<[f64; 3]>>;
    fn simple_coincidence_checker<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        tol_3d: f64,
        partial_coincidence_ok: bool,
        objects: [Option<O>; 2],
    ) -> Result<Option<Solution<O>>>;
    #[allow(clippy::too_many_arguments)]
    fn simple_coincidence_checker_face_tested<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        tol_3d: f64,
        partial_coincidence_ok: bool,
        objects: [Option<O>; 2],
        classify: &mut dyn FnMut(&Kernel, Point2, f64) -> Result<bool>,
    ) -> Result<Option<Solution<O>>>;
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn simple_coincidence_checker_from<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        tol_3d: f64,
        partial_coincidence_ok: bool,
        objects: [Option<O>; 2],
        cache: Option<&crate::surface::surface_cache::SurfaceCache<O>>,
        context: Option<&mut dyn super::p1::SurfaceSolveContext<O>>,
        point_test_off: bool,
        face_test: super::p4::FaceTest<'_>,
    ) -> Result<Option<Solution<O>>>;
    fn classify_intersecting_range_solution<O: SolutionObject>(
        &self,
        k: &Kernel,
        curve: &Curve,
        sol: &Solution<O>,
    ) -> Result<(bool, Option<RangeTangentPoint>)>;
}

impl SurfaceInGeometry8Part12 for Surface {
    /// The surface's continuity arrays ([`Surface::calculate_continuities`] in U and in
    /// V), the ones a cache of the surface stores when its tree is built
    /// (`BuildTreeBase`). A function of the surface alone: every reader gets the same
    /// arrays, whether a cache of the surface has its tree or not and whatever ran
    /// before. Computed on first use and kept in the surface's memo
    /// ([`ContinuityMemo`]); a failure is not kept.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::calculate_continuities`].
    fn continuities(&self, k: &Kernel) -> Result<Arc<SurfaceContinuities>> {
        let key = continuity_memo_key(k, self);
        if let Some(hit) = key.as_ref().and_then(|key| self.continuity_memo().get(key)) {
            return Ok(hit);
        }
        let continuities = Arc::new(SurfaceContinuities {
            u: self.calculate_continuities(k, SurfParamType::U)?.1,
            v: self.calculate_continuities(k, SurfParamType::V)?.1,
        });
        if let Some(key) = key {
            self.continuity_memo().put(&key, &continuities);
        }
        Ok(continuities)
    }

    /// The continuity of the surface across its unique knots in `surf_param`'s
    /// direction (`CalculateContinuities`): the iso-parametric curves in that direction
    /// at up to five sample values of the other direction's knots (a single span is
    /// also sampled at its middle; a degenerate first curve past the first sample is
    /// retried between the samples) are classified at their knots; an iso-curve kink
    /// that the surface normals show to be smooth (within one degree) counts as
    /// [`ContinuityType::G1`]. Returns the minimum interior continuity and the
    /// minimum continuity at every unique knot (the end knots
    /// [`ContinuityType::Discontinuous`] until a curve is classified).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for fewer than two unique knots; those of `GetKnots`, the iso curves
    /// and their continuities; [`SolidError::Unported`] for kinds without a ported
    /// `CreateIsoParametricCurve` (the base body: `surface.surface_p5`).
    fn calculate_continuities(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        self.calculate_continuities_reached(k, surf_param, &mut None)
    }

    /// [`Surface::calculate_continuities`], also storing in `reached` the minimum
    /// continuity output (`reMinContinuityInSurfaceKnot`) as it stands whenever upstream
    /// writes it, so that a caller ignoring a failed status reads what upstream leaves
    /// there (`None`: never written, upstream's uninitialised value).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::calculate_continuities`].
    fn calculate_continuities_reached(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        reached: &mut Option<ContinuityType>,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        self.calculate_continuities_within(k, surf_param, CONTINUITY_ANGLE, reached)
    }

    /// Not upstream: [`Surface::calculate_continuities`] with the iso curves' tangent
    /// directions taken as one where they differ by no more than `angle_deg` degrees (upstream:
    /// [`CONTINUITY_ANGLE`], half a degree, which reads a polyline's corner turning by less
    /// as carried straight on). A knot where an iso curve turns by more than `angle_deg` is a
    /// corner (at best G1 by the normals' own one degree), whatever the curves' curvature there.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::calculate_continuities`].
    fn calculate_continuities_within(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        angle_deg: f64,
        reached: &mut Option<ContinuityType>,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        // Get unique knot values for eSurfParam direction
        let (other_knots, _) = self.knots_with_nurb(k, surf_param, None)?;

        // check state
        if other_knots.len() <= 1 {
            return Err(SolidError::surface(
                OP_CONT,
                SurfaceFailure::TooFewUniqueKnots,
            ));
        }

        // init output continuities to [Discontinuous, G1, ... G1, Discontinuous]
        let mut conts_at_knots = vec![ContinuityType::G1; other_knots.len()];
        let mut min_continuity = ContinuityType::G1;
        *reached = Some(min_continuity);
        if let Some(c) = conts_at_knots.first_mut() {
            *c = ContinuityType::Discontinuous;
        }
        if let Some(c) = conts_at_knots.last_mut() {
            *c = ContinuityType::Discontinuous;
        }

        // Get the knots going in the other (u/v) direction.
        // We'll make iso-curves going in our direction at those values.
        let get_sp = if surf_param == SurfParamType::U {
            SurfParamType::V
        } else {
            SurfParamType::U
        };
        let (mut knots, _) = self.knots_with_nurb(k, get_sp, None)?;

        // single span surfaces get checked in the middle in case the iso curves at both
        // end knots are degenerate.
        if let [k0, k1] = knots[..] {
            knots.push(0.5 * (k0 + k1));
        }

        // when reduce knot count to 5 sample points (don't need more)
        if knots.len() > 5 {
            let (Some(&first), Some(&last)) = (knots.first(), knots.last()) else {
                return Err(SolidError::surface(
                    OP_CONT,
                    SurfaceFailure::Defect {
                        why: "the sample knots are empty, but more than five were just counted",
                    },
                ));
            };
            let k4 = last;
            let k3 = first + 0.845 * (k4 - first);
            let k2 = 0.5 * (first + k4);
            let k1 = first + 0.345 * (k4 - first);
            knots = vec![first, k1, k2, k3, k4];
        }

        // for every knot value to sample
        let mut first_curve = true;
        for ii in 0..knots.len() {
            let mut parameter = knot(&knots, ii)?;

            // make temp isoParameter curve for this knot sample value
            let mut iso = create_iso_parametric_curve(k, self, get_sp, parameter, None)?.0;
            // (status ignored upstream; passed on as the fork does, WR-663,
            // tangency-labs/smlib 21dcf69)
            let (iso_knots, _) = iso.knots(k, None)?;

            // When curve is degenerate - try another knot sample value
            if iso.is_degenerate(k, EFF_ZERO, None)? {
                // If we have not been able to compute a continuity and we are past the
                // first knot.  Then take a middle value between the knots and try it.
                if ii > 0 && first_curve {
                    parameter = (knot(&knots, ii - 1)? + knot(&knots, ii)?) / 2.0;
                    iso = create_iso_parametric_curve(k, self, get_sp, parameter, None)?.0;
                    // (upstream keeps the knots of the replaced curve)
                }
                if iso.is_degenerate(k, EFF_ZERO, None)? {
                    continue;
                }
            }

            // calculate the iso-curve continuities
            let (_, mut tmp_conts) = iso.calculate_continuities(k, angle_deg)?;

            // Check the herringbone case: an iso-curve can change direction within the
            // surface, without causing a crease in the surface. The true check is the
            // surface normal.  If we find a kink in the isocurve, check the normals there.
            let mut tmp_min = ContinuityType::CInfinity;

            // For each interior knot:
            for jj in 1..tmp_conts.len().saturating_sub(1) {
                let cont = tmp_conts.get_mut(jj).ok_or_else(|| {
                    SolidError::surface(
                        OP_CONT,
                        SurfaceFailure::Defect {
                            why: "an interior continuity index is past the iso curve's continuities, but it ranges over their interior indices",
                        },
                    )
                })?;
                if code(*cont) < code(ContinuityType::G1) {
                    // A C0 or worse discontinuity in the isocurve.
                    let iso_knot = iso_knots.get(jj).copied().ok_or_else(|| {
                        SolidError::surface(OP_CONT, SurfaceFailure::Defect { why: "an iso curve continuity has no knot: the iso curve was replaced at the middle sample while the first curve's knots were kept, as upstream keeps them, so their counts can differ" })
                    })?;
                    let uv = if surf_param == SurfParamType::U {
                        Point2::new(iso_knot, parameter)
                    } else {
                        Point2::new(parameter, iso_knot)
                    };
                    let norm1 = ignored(self.evaluate_normal(k, uv, Side::Right, Side::Right))?;
                    let norm2 = ignored(self.evaluate_normal(k, uv, Side::Left, Side::Left))?;
                    if let (Some(norm1), Some(norm2)) = (norm1, norm2) {
                        let dot = norm1.dot(norm2);
                        if dot > 0.9998476951563913 {
                            // cosine of 1 deg, our standard angle limit
                            *cont = ContinuityType::G1;
                        }
                    }
                }

                // Reset the min cont for this isocurve with the possibly-modified value.
                if code(*cont) < code(tmp_min) {
                    tmp_min = *cont;
                }
            }

            // Just check the continuity across the iso curve knots that are in the
            // surface knot vector.
            let surface_knot_cnt = conts_at_knots.len();
            let same_knots = tmp_conts.len() == surface_knot_cnt;

            if first_curve {
                // if this is the first curve to classify
                first_curve = false;

                // store computed values
                if same_knots {
                    conts_at_knots.clone_from(&tmp_conts);
                } else {
                    // save continuity values at original knot values (the others stay
                    // SM_CT_UNDEFINED, the zeroed memory of SetSize)
                    conts_at_knots = vec![ContinuityType::Undefined; surface_knot_cnt];
                    for (jj, cont) in tmp_conts.iter().enumerate() {
                        let iso_knot = iso_knots.get(jj).copied().ok_or_else(|| {
                            SolidError::surface(
                                OP_CONT,
                                SurfaceFailure::Defect { why: "an iso curve continuity has no knot: the iso curve was replaced at the middle sample while the first curve's knots were kept, as upstream keeps them, so their counts can differ" },
                            )
                        })?;
                        if let Some(index) = find_element(&other_knots, iso_knot) {
                            if let Some(c) = conts_at_knots.get_mut(index) {
                                *c = *cont;
                            }
                        }
                    }
                }
                min_continuity = tmp_min;
                *reached = Some(min_continuity);
            } else {
                // save minimum continuity values
                if code(tmp_min) < code(min_continuity) {
                    min_continuity = tmp_min;
                    *reached = Some(min_continuity);
                }

                // for every knot
                for (jj, cont) in tmp_conts.iter().enumerate() {
                    let index = if same_knots {
                        Some(jj)
                    } else {
                        let iso_knot = iso_knots.get(jj).copied().ok_or_else(|| {
                            SolidError::surface(
                                OP_CONT,
                                SurfaceFailure::Defect { why: "an iso curve continuity has no knot: the iso curve was replaced at the middle sample while the first curve's knots were kept, as upstream keeps them, so their counts can differ" },
                            )
                        })?;
                        find_element(&other_knots, iso_knot)
                    };
                    if let Some(c) = index.and_then(|i| conts_at_knots.get_mut(i)) {
                        if code(*cont) < code(*c) {
                            *c = *cont;
                        }
                    }
                }
            }
        }

        Ok((min_continuity, conts_at_knots))
    }

    /// The intersection of `curve` over `interval` with the surface over `uv_domain`
    /// near the guesses (`LocalCurveIntersect`): a Newton solve of the gap equations
    /// (`SmCSIntersectENFO`, clamped to the intervals, at most 20 steps), else the
    /// guesses; where the curve lies within 5 degrees of the tangent plane a closest
    /// point solve that does better replaces it. When that Newton solve is not found
    /// and the closest point is not accepted, a closest point already within
    /// `distance_tolerance` is only a new guess for the same Newton solve, kept when
    /// the second solve is found and still within the tolerance. At a singularity the
    /// degenerate parameter moves to the end of `uv_domain` shared with the natural
    /// domain (or nearer the solution). `None` unless the curve and surface points lie
    /// closer than `distance_tolerance`.
    ///
    /// # Errors
    ///
    /// Those of the evaluations, the Newton solve and the closest point solve.
    fn local_curve_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
        uv_guess: Point2,
        t_guess: f64,
    ) -> Result<Option<CurveIntersection>> {
        // locals for Solver interval and periodicity values (local solvers should not
        // jump over seams)
        let intervals = [
            *interval,
            Extent1d::from_min_max(uv_domain.min().x, uv_domain.max().x),
            Extent1d::from_min_max(uv_domain.min().y, uv_domain.max().y),
        ];
        let guess = [t_guess, uv_guess.x, uv_guess.y];

        // Solve it
        let solution = cs_intersect_local_solve(
            k,
            self,
            curve,
            EFF_ZERO * EFF_ZERO,
            &intervals,
            &guess,
            distance_tolerance * 4.0,
        )?;
        let point_matched = solution.is_some();
        let (mut t, mut uv) = match solution {
            Some([s0, s1, s2]) => (s0, Point2::new(s1, s2)),
            None => (t_guess, uv_guess),
        };

        // get 3D solution Points and gap vector (nonZeroTangent values)
        let pv1 = curve.evaluate(k, t, 1, true, true)?;
        let pv1_0 = vec_at(&pv1, 0)?;
        let pv1_1 = vec_at(&pv1, 1)?;
        let p2 = self.evaluate_point(k, uv)?;
        let mut dist = pv1_0.distance(p2);

        // When curve is near Surface tangentPlane (5 deg) -
        let normal = self.evaluate_normal(k, uv, Side::Left, Side::Left)?;
        let scaled_zero = EFF_ZERO * (1.0 + p2.max_dimension());
        if normal.is_perpendicular_to(pv1_1, 5.0) {
            if point_matched {
                // Find Curve/Surface closest point pair
                let found = self.local_curve_solve(
                    k,
                    uv_domain,
                    curve,
                    interval,
                    SolverOperation::Minimize,
                    distance_tolerance,
                    &[],
                    uv,
                    t,
                )?;

                // when a better solution was found or we have two good solutions
                if let Some(s) = found {
                    if s.distance < dist || s.distance < scaled_zero {
                        // save the better solution
                        dist = s.distance;
                        t = s.t;
                        uv = s.uv;
                    }
                }
            } else {
                let (minimize_found, best) = self.local_curve_minimize_point(
                    k,
                    uv_domain,
                    curve,
                    interval,
                    distance_tolerance,
                    uv,
                    t,
                )?;
                // An accepted point is the old `local_curve_solve` answer, including its
                // evaluation error. An unaccepted point that cannot be evaluated is no
                // seed: that solve used to return no point.
                let evaluated = self.curve_surface_solution_at(k, curve, false, &[], &best);
                let s = if minimize_found {
                    Some(evaluated?)
                } else if best.len() >= 3 {
                    evaluated.ok()
                } else {
                    None
                };
                if let Some(s) = s {
                    if minimize_found {
                        if s.distance < dist || s.distance < scaled_zero {
                            dist = s.distance;
                            t = s.t;
                            uv = s.uv;
                        }
                    } else if s.distance < distance_tolerance {
                        // The point-match step in t overshoots a short leaf interval on the seam.
                        // The closest point on the seam is a seed: its residual is the tilt.
                        let seed = [s.t, s.uv.x, s.uv.y];
                        if let Some(again) = cs_intersect_local_solve(
                            k,
                            self,
                            curve,
                            EFF_ZERO * EFF_ZERO,
                            &intervals,
                            &seed,
                            distance_tolerance * 4.0,
                        )? {
                            let hit =
                                self.curve_surface_solution_at(k, curve, false, &[], &again)?;
                            if hit.distance < distance_tolerance {
                                dist = hit.distance;
                                t = hit.t;
                                uv = hit.uv;
                            }
                        }
                    }
                }
            }
            if dist >= distance_tolerance {
                for seed in self.saddle_crossing_seeds(
                    k,
                    uv_domain,
                    curve,
                    interval,
                    uv,
                    t,
                    distance_tolerance,
                )? {
                    if let Some(again) = cs_intersect_local_solve(
                        k,
                        self,
                        curve,
                        EFF_ZERO * EFF_ZERO,
                        &intervals,
                        &seed,
                        distance_tolerance * 4.0,
                    )? {
                        let hit = self.curve_surface_solution_at(k, curve, false, &[], &again)?;
                        if hit.distance < distance_tolerance {
                            dist = hit.distance;
                            t = hit.t;
                            uv = hit.uv;
                            break;
                        }
                    }
                }
            }
        }

        // If we're at a singularity, any value of the degenerate parameter will be a
        // solution: return a parameter value on one end of the degenerate domain,
        // whichever end is closer to the guess point.
        let (singular, sing_dir) = is_singularity(k, self, uv, distance_tolerance)?;
        if singular {
            // If one end of the subdomain coincides with an end of the whole domain,
            // use that.
            let all_domain = self.natural_uv_domain_with_nurb(k)?;

            if sing_dir == SurfParamType::U || sing_dir == SurfParamType::Both {
                uv.x = singular_end(&uv_domain.u_interval(), &all_domain.u_interval(), uv.x);
            }
            if sing_dir == SurfParamType::V || sing_dir == SurfParamType::Both {
                uv.y = singular_end(&uv_domain.v_interval(), &all_domain.v_interval(), uv.y);
            }
        }

        // when gap vector is less than tolerance
        if dist < distance_tolerance {
            return Ok(Some(CurveIntersection {
                uv,
                t,
                deviation: dist,
            }));
        }
        Ok(None)
    }

    /// Not upstream (#27976): second-order crossing seeds around a near-tangent stationary
    /// point `(t, uv)` where the curve dipped past the surface and bends back through it.
    /// Expanding the signed normal height `h(t + Δt) ≈ h + h' Δt + ½ h'' Δt²` along the
    /// curve using `h'' = (C'' - II_S(u', v')) · n`: a genuine closest approach bends away
    /// (`h · h'' >= 0`, returning empty), while a penetration extremum straddled by two
    /// crossings has `h · h'' < 0` and real roots `Δt = (-h' ± √(h'² - 2 h h'')) / h''`.
    #[allow(clippy::too_many_arguments)]
    fn saddle_crossing_seeds(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        uv: Point2,
        t: f64,
        distance_tolerance: f64,
    ) -> Result<Vec<[f64; 3]>> {
        let pv = match curve.evaluate(k, t, 2, true, false) {
            Ok(v) => v,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(Vec::new()),
        };
        let (Some(&c0), Some(&c1), Some(&c2)) = (pv.first(), pv.get(1), pv.get(2)) else {
            return Ok(Vec::new());
        };
        let flags = EvaluateFlags {
            u_side: Side::Left,
            v_side: Side::Left,
            only_upper_half: true,
            non_zero_tangents: false,
        };
        let m = match self.evaluate(k, uv, 2, 2, flags) {
            Ok(v) => v,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(Vec::new()),
        };
        let get_m = |i: usize, j: usize| m.get(i).and_then(|r| r.get(j)).copied();
        let (Some(s0), Some(su), Some(sv), Some(suu), Some(suv), Some(svv)) = (
            get_m(0, 0),
            get_m(1, 0),
            get_m(0, 1),
            get_m(2, 0),
            get_m(1, 1),
            get_m(0, 2),
        ) else {
            return Ok(Vec::new());
        };
        let cross = su.cross(sv);
        let n = if cross.length_squared() > EFF_ZERO_SQ {
            cross.unitize()?
        } else {
            match self.evaluate_normal(k, uv, Side::Left, Side::Left) {
                Ok(n) => n,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => return Ok(Vec::new()),
            }
        };
        let g_uu = su.dot(su);
        let g_uv = su.dot(sv);
        let g_vv = sv.dot(sv);
        let det = g_uu * g_vv - g_uv * g_uv;
        if !det.is_finite() || det.abs() <= EFF_ZERO_SQ * (g_uu * g_vv).max(1.0) {
            return Ok(Vec::new());
        }
        let b_u = c1.dot(su);
        let b_v = c1.dot(sv);
        let u_p = (g_vv * b_u - g_uv * b_v) / det;
        let v_p = (-g_uv * b_u + g_uu * b_v) / det;
        let h = (c0 - s0).dot(n);
        let tang = ((c0 - s0) - n * h).length();
        let h_p = c1.dot(n);
        let surf_acc = suu * (u_p * u_p) + suv * (2.0 * u_p * v_p) + svv * (v_p * v_p);
        let h_pp = (c2 - surf_acc).dot(n);
        let c1_len = c1.length();
        if !(h.is_finite()
            && tang.is_finite()
            && h_p.is_finite()
            && h_pp.is_finite()
            && c1_len.is_finite())
            || tang > distance_tolerance
            || h * h_pp >= 0.0
            || h_p.abs() > 1e-3 * c1_len
            || h_p * h_p >= 0.01 * (-2.0 * h * h_pp)
        {
            return Ok(Vec::new());
        }
        let disc = h_p * h_p - 2.0 * h * h_pp;
        if !disc.is_finite() || disc <= 0.0 {
            return Ok(Vec::new());
        }
        let root = disc.sqrt();
        let d0 = (-h_p - root) / h_pp;
        let d1 = (-h_p + root) / h_pp;
        let dts = if d1.abs() < d0.abs() {
            [d1, d0]
        } else {
            [d0, d1]
        };
        let mut seeds = Vec::new();
        for dt in dts {
            let t_seed = t + dt;
            if !t_seed.is_finite() || !interval.contains_value(t_seed, 0.0) {
                continue;
            }
            let uv_raw = Point2::new(uv.x + u_p * dt, uv.y + v_p * dt);
            if !(uv_raw.x.is_finite()
                && uv_raw.y.is_finite()
                && uv_domain.contains_point(uv_raw, 0.0))
            {
                continue;
            }
            seeds.push([t_seed, uv_raw.x, uv_raw.y]);
        }
        Ok(seeds)
    }

    /// The simple coincidence check of `curve` over `interval` with the surface over
    /// `uv_domain` (`SimpleCoincidenceChecker`): disjoint boxes (within
    /// `tol_3d`) are no coincidence; else the curve midpoint is dropped to the surface
    /// (a global solve), then points stepping from the middle out to both ends
    /// (`2 * (degree + 5)` of them, each solve starting from the last result). A point
    /// is coincident when it lies within `tol_3d` and the curve is tangent to the
    /// surface there (within about one degree). Without `partial_coincidence_ok` every
    /// point must be coincident; with it three hits end the search. Returns the
    /// coincident range (curve parameters from the sampled points, the farthest
    /// apart UVs and the end deviations) with `objects` (`[curve, this surface]`), or
    /// `None`.
    ///
    /// # Errors
    ///
    /// Those of the evaluations and of `GlobalPointSolve`;
    /// [`SolidError::Unported`]: `LocalPointSolve` (`surface.surface_p5`).
    fn simple_coincidence_checker<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        tol_3d: f64,
        partial_coincidence_ok: bool,
        objects: [Option<O>; 2],
    ) -> Result<Option<Solution<O>>> {
        self.simple_coincidence_checker_from(
            k,
            uv_domain,
            curve,
            interval,
            tol_3d,
            partial_coincidence_ok,
            objects,
            None,
            None,
            false,
            None,
        )
    }

    /// [`Surface::simple_coincidence_checker`] of a face's surface by a caller that holds
    /// the face but no solve context: the initial global point solve's fast-drop trim test
    /// (`pFace->PointClassify(uv, tol, TRUE, FALSE, ..)`, upstream reached through the
    /// surface's `GetFace`) is `classify`, as in [`Surface::global_point_solve_face_tested`],
    /// instead of the face's trimmed cache the bare surface cannot build. All boxing and
    /// sample tests are shared.
    ///
    /// # Errors
    /// Those of the coincidence check and of `classify`.
    #[allow(clippy::too_many_arguments)]
    fn simple_coincidence_checker_face_tested<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        tol_3d: f64,
        partial_coincidence_ok: bool,
        objects: [Option<O>; 2],
        classify: &mut dyn FnMut(&Kernel, Point2, f64) -> Result<bool>,
    ) -> Result<Option<Solution<O>>> {
        self.simple_coincidence_checker_from(
            k,
            uv_domain,
            curve,
            interval,
            tol_3d,
            partial_coincidence_ok,
            objects,
            None,
            None,
            false,
            Some(classify),
        )
    }

    /// The body of [`Surface::simple_coincidence_checker_with_context`] (with a
    /// `context`) or [`Surface::simple_coincidence_checker`]; `point_test_off` runs
    /// the initial point solve with the solve's point testing off (its fast drop keeps
    /// every solution).
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn simple_coincidence_checker_from<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        tol_3d: f64,
        partial_coincidence_ok: bool,
        objects: [Option<O>; 2],
        cache: Option<&crate::surface::surface_cache::SurfaceCache<O>>,
        context: Option<&mut dyn super::p1::SurfaceSolveContext<O>>,
        point_test_off: bool,
        face_test: super::p4::FaceTest<'_>,
    ) -> Result<Option<Solution<O>>> {
        // First try boxing (statuses ignored upstream; passed on as the fork does,
        // WR-663, tangency-labs/smlib 21dcf69).
        let this_box = self
            .calculate_bounding_box(k, uv_domain, [true, false, false], true)?
            .normal_box
            .unwrap_or_default();
        let req = CurveBoxRequest {
            normal: true,
            pseudo: false,
            polar: false,
        };
        let curv_box = curve
            .calculate_bounding_box(k, interval, req, true)?
            .normal
            .unwrap_or_default();
        if this_box.are_disjoint(&curv_box, tol_3d) {
            return Ok(None);
        }

        // locals: every sample parameter value found to be coincident (DOES NOT mark
        // the complete range of coincidence)
        let mut sampled_ivl = Extent1d::new();
        let mut num_hits: u64 = 0;
        // sNorm: every normal evaluation's status is ignored upstream and passed on as
        // the fork does (WR-663, tangency-labs/smlib 21dcf69)

        // First drop the Curve MidPoint to Surface. Use a Global point solve, because
        // we have no guess uv.
        let mid_param = interval.evaluate(0.5);
        let mid_pt = curve.evaluate(k, mid_param, 1, true, true)?;
        let mid_pt0 = vec_at(&mid_pt, 0)?;
        let mut mid_pt1 = vec_at(&mid_pt, 1)?;
        let solutions = if let Some(context) = context {
            let mut found = SolutionArray::<O>::new();
            if point_test_off {
                self.global_point_solve_into_with_context_point_test_off(
                    k,
                    objects[1],
                    cache,
                    context,
                    uv_domain,
                    SolverOperation::Minimize,
                    mid_pt0,
                    tol_3d,
                    None,
                    SolutionRequested::Single,
                    &mut found,
                )?;
            } else {
                self.global_point_solve_into_with_context(
                    k,
                    objects[1],
                    cache,
                    context,
                    uv_domain,
                    SolverOperation::Minimize,
                    mid_pt0,
                    tol_3d,
                    None,
                    SolutionRequested::Single,
                    &mut found,
                )?;
            }
            found.as_slice().iter().map(|s| s.start).collect()
        } else if let Some(classify) = face_test {
            self.global_point_solve_face_tested::<NoObject>(
                k,
                Some(NoObject),
                uv_domain,
                SolverOperation::Minimize,
                mid_pt0,
                tol_3d,
                None,
                SolutionRequested::Single,
                Some(classify),
            )?
            .as_slice()
            .iter()
            .map(|s| s.start)
            .collect()
        } else {
            global_point_solve_single(k, self, uv_domain, mid_pt0, tol_3d)?
        };

        // If GlobalSolve, using Minimize, couldn't find any solutions, we're not likely
        // to have much success in finding coincidence.
        let Some(first) = solutions.first() else {
            return Ok(None);
        };

        // curve natural interval
        let crv_ivl = curve.natural_interval();

        // save Surf DropPoint
        let mid_uv = Point2::new(first.param(0)?, first.param(1)?);

        // Check whether this is a coincident solution: position and tangent.
        let mut found = first.solution_value <= tol_3d;
        if found {
            // Check tangency.
            let mag = mid_pt1.length();
            if mag > EFF_ZERO {
                mid_pt1 /= mag;
            }
            let norm = self.evaluate_normal(k, mid_uv, Side::Right, Side::Right)?;
            let dot = mid_pt1.dot(norm);

            found = dot.abs() < COINCIDENT_TANGENT_SINE;
        }

        if found {
            sampled_ivl.add_value(mid_param);
            num_hits += 1;
        } else if !partial_coincidence_ok {
            // no coincidence when not looking for partial coincidence
            return Ok(None);
        }

        // Now test a sequence of points from the midpoint moving progressively closer
        // to the two ends, each time using the previous solution for the new guess.
        let mut uv_guess_start = mid_uv;
        let mut uv_guess_end = mid_uv;
        let mut uv0 = mid_uv; // Farthest-apart start and end uv's.
        let mut uv1 = mid_uv;
        // Errors at start and end of coincident portion:
        let mut st_dist = first.solution_value;
        let mut en_dist = first.solution_value;

        // use the degree of the curve to select the number of test points
        let count = curve.degree()? + 5;

        let mut have_start_uv = false;
        let mut have_end_uv = false;
        let mut end_pts_only = true;

        for ii in 0..count {
            // Move current Start and End Points out towards the ends.
            let frac = ((ii as f64 + 1.0) / count as f64) / 2.0;
            let (st_frac, en_frac) = if ii == count - 1 {
                (0.0, 1.0)
            } else {
                (0.5 - frac, 0.5 + frac)
            };

            // 1. Drop current StartPoint to Surface and check for coincidence
            let st_t = interval.evaluate(st_frac);
            let st_pnt = curve.evaluate(k, st_t, 1, true, true)?;
            let st_pnt0 = vec_at(&st_pnt, 0)?;
            let mut st_pnt1 = vec_at(&st_pnt, 1)?;
            let (mut found_start, sol) = local_point_solve::<O>(
                k,
                self,
                uv_domain,
                SolverOperation::Minimize,
                st_pnt0,
                uv_guess_start,
            )?;

            // Check close enough.
            if found_start {
                found_start = sol.start.solution_value <= tol_3d;
            }

            // Also check tangency.
            if found_start {
                let mag = st_pnt1.length();
                if mag > EFF_ZERO {
                    st_pnt1 /= mag;
                }
                let uv = Point2::new(sol.start.param(0)?, sol.start.param(1)?);
                let norm = self.evaluate_normal(k, uv, Side::Right, Side::Right)?;
                let dot = st_pnt1.dot(norm);

                found_start = dot.abs() < COINCIDENT_TANGENT_SINE;
            }

            // this CrvStartPt is coincident and tangent to surface
            if found_start {
                // remember when midPoints were coincident
                if !crv_ivl.is_value_on_boundary(st_t, EFF_ZERO).0 {
                    end_pts_only = false;
                }

                // add mid point to interval known to be coincident
                sampled_ivl.add_value(st_t);
                st_dist = sol.start.solution_value;
                uv_guess_start = Point2::new(sol.start.param(0)?, sol.start.param(1)?);

                // Three coincident/tangent results is enough.
                let hits = num_hits;
                num_hits += 1;
                if hits >= 3 && partial_coincidence_ok {
                    break;
                }
            } else if !partial_coincidence_ok {
                // No full coincidence -- drop was unsuccessful
                return Ok(None);
            }

            // 2. Drop current EndPoint to Surface and check for coincidence
            let en_t = interval.evaluate(en_frac);
            let en_pnt = curve.evaluate(k, en_t, 1, false, true)?;
            let en_pnt0 = vec_at(&en_pnt, 0)?;
            let mut en_pnt1 = vec_at(&en_pnt, 1)?;
            let (mut found_end, sol) = local_point_solve::<O>(
                k,
                self,
                uv_domain,
                SolverOperation::Minimize,
                en_pnt0,
                uv_guess_end,
            )?;

            // Check close enough.
            if found_end {
                found_end = sol.start.solution_value <= tol_3d;
            }

            // Also check tangency.
            if found_end {
                let mag = en_pnt1.length();
                if mag > EFF_ZERO {
                    en_pnt1 /= mag;
                }
                let uv = Point2::new(sol.start.param(0)?, sol.start.param(1)?);
                let norm = self.evaluate_normal(k, uv, Side::Right, Side::Right)?;
                let dot = en_pnt1.dot(norm);

                found_end = dot.abs() < COINCIDENT_TANGENT_SINE;
            }

            // this CrvEndPt is coincident and tangent to surface
            if found_end {
                // remember when midPoints were coincident
                if !crv_ivl.is_value_on_boundary(en_t, EFF_ZERO).0 {
                    end_pts_only = false;
                }

                // add mid point to interval known to be coincident
                sampled_ivl.add_value(en_t);
                en_dist = sol.start.solution_value;
                uv_guess_end = Point2::new(sol.start.param(0)?, sol.start.param(1)?);

                let hits = num_hits;
                num_hits += 1;
                if hits >= 3 && partial_coincidence_ok {
                    break;
                }
            } else if !partial_coincidence_ok {
                // No full coincidence -- drop was unsuccessful
                return Ok(None);
            }

            // Record the farthest-apart uv values.
            if found_start {
                uv0 = uv_guess_start;
                have_start_uv = true;

                // If we have no End uv yet, set it to this start uv.
                if !have_end_uv {
                    uv1 = uv0;
                    have_end_uv = true;
                }
            }
            if found_end {
                uv1 = uv_guess_end;
                have_end_uv = true;

                // Again, don't let sUV0 be unset.
                if !have_start_uv {
                    uv0 = uv1;
                    have_start_uv = true;
                }
            }
        }

        // No coincidence when no sample points were found to be coincident and tangent.
        if sampled_ivl.is_init() {
            return Ok(None);
        }

        // Also no coincidence when only one sample point was found to be coincident and
        // tangent, or only end points (a curve tangent to the surface at a seam point).
        if sampled_ivl.length() < EFF_ZERO || end_pts_only {
            return Ok(None);
        }

        // If we haven't returned yet, then we have found a coincidence.
        let mut solution = Solution::new();
        solution.solution_type = SolutionType::RangeOfValues;
        solution.num_objects = 2;
        solution.objects[0] = objects[0];
        solution.objects[1] = objects[1];
        solution.start.solution_value = st_dist;
        *solution.start.param_mut(0)? = sampled_ivl.min();
        *solution.start.param_mut(1)? = uv0.x;
        *solution.start.param_mut(2)? = uv0.y;

        solution.end.solution_value = en_dist;
        *solution.end.param_mut(0)? = sampled_ivl.max();
        *solution.end.param_mut(1)? = uv1.x;
        *solution.end.param_mut(2)? = uv1.y;

        Ok(Some(solution))
    }

    /// Whether the surface/`curve` range intersection `sol` is degenerate, a tangent
    /// point instead of a coincident stretch (`ClassifyIntersectingRangeSolution`). A
    /// point solution is degenerate (the point is not written). Otherwise the gap is
    /// sampled from the better end at geometrically growing steps along the range,
    /// each curve point dropped to the surface (a normalizing solve): a non-zero,
    /// monotonic, faster than linearly growing gap (or a point that does not drop) is
    /// a tangent point; a gap that never left zero over a short range (a tenth of the
    /// curve interval and of the domain diagonal) also is. For a tangent point the
    /// better end is returned.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`]: `LocalPointSolve` (`surface.surface_p5`); upstream
    /// ignores every other status.
    fn classify_intersecting_range_solution<O: SolutionObject>(
        &self,
        k: &Kernel,
        curve: &Curve,
        sol: &Solution<O>,
    ) -> Result<(bool, Option<RangeTangentPoint>)> {
        // low work - Solution already a point solution
        if sol.solution_type == SolutionType::SingleValue {
            return Ok((true, None));
        }

        // locals to run from best solution end to other end
        let ivl = curve.natural_interval();
        let reg = self.natural_uv_domain_with_nurb(k)?;
        let (start_dev, start_par, delta_par) = if sol.start.solution_value < sol.end.solution_value
        {
            let s = sol.start.parameters;
            let e = sol.end.parameters;
            (
                sol.start.solution_value,
                [par(&s, 0)?, par(&s, 1)?, par(&s, 2)?],
                [
                    par(&e, 0)? - par(&s, 0)?,
                    par(&e, 1)? - par(&s, 1)?,
                    par(&e, 2)? - par(&s, 2)?,
                ],
            )
        } else {
            let s = sol.end.parameters;
            let e = sol.start.parameters;
            (
                sol.end.solution_value,
                [par(&s, 0)?, par(&s, 1)?, par(&s, 2)?],
                [
                    par(&e, 0)? - par(&s, 0)?,
                    par(&e, 1)? - par(&s, 1)?,
                    par(&e, 2)? - par(&s, 2)?,
                ],
            )
        };
        let [sp0, sp1, sp2] = start_par;
        let [dp0, dp1, dp2] = delta_par;

        // get Solution segment start points and gapVector (statuses ignored upstream;
        // passed on as the fork does, WR-663, tangency-labs/smlib 21dcf69)
        let point0 = curve.evaluate_point(k, sp0)?;
        let point1 = self.evaluate_point(k, Point2::new(sp1, sp2))?;
        let xsect_gap = point1 - point0;

        // scale zero to current intersection point location
        let scaled_zero = EFF_ZERO * (1.0 + point0.max_dimension());

        // locals - gap function properties
        let mut surface_point = [Vec3::UNDEF; 3];
        let mut curve_point = [Vec3::UNDEF; 3];
        let mut gap = [Vec3::UNDEF; 3];
        let mut gap_length = [0.0_f64; 3];

        // init classification booleans
        let mut zero = true;
        let mut mono = true;
        let mut g_div = true;

        // init first SamplePoint array entries with the xSect StartPoint
        curve_point[0] = point0;
        surface_point[0] = point1;
        gap[0] = Vec3::new(0.0, 0.0, 0.0); // set gap to exactly zero
        gap_length[0] = 0.0;

        // init walk parameter (a little smaller than a fraction of a power of two)
        let mut delta = 1.0 / 16.0001;

        // init solution classification
        let mut is_degenerate = false;

        // until solution segment is classified
        let mut done = false;
        let mut ii: usize = 1;
        while !done && delta < 1.0 {
            // get the gapFunction sample array index
            let tgt = if ii > 1 { 2 } else { 1 };

            // get the samplePoint Parameter Values
            let t1 = sp0 + delta * dp0;
            let t2 = sp1 + delta * dp1;
            let t3 = sp2 + delta * dp2;

            // get Curve sample point (status ignored upstream; passed on as the fork
            // does)
            set_slot(&mut curve_point, tgt, curve.evaluate_point(k, t1)?)?;

            // Find the surface point nearest the curve point (status ignored upstream;
            // passed on as the fork does, WR-663, tangency-labs/smlib 21dcf69)
            let (found, solution) = local_point_solve::<O>(
                k,
                self,
                &reg,
                SolverOperation::Normalize,
                slot(&curve_point, tgt)?,
                Point2::new(t2, t3),
            )?;

            if found {
                // evaluate the nearest surface point
                let drop_point = Point2::new(solution.start.param(0)?, solution.start.param(1)?);
                set_slot(&mut surface_point, tgt, self.evaluate_point(k, drop_point)?)?;

                // get the Curve/Surface gapVector: subtract the StartPoint gap from
                // every gap SamplePoint to keep tolerance problems from creating
                // oppositely directed gap vectors
                let g = (slot(&surface_point, tgt)? - slot(&curve_point, tgt)?) - xsect_gap;
                set_slot(&mut gap, tgt, g)?;
                set_slot(&mut gap_length, tgt, g.length())?;
            } else {
                // we've run into problems: return a point solution
                is_degenerate = true;

                // get out of this classification loop
                done = true;
                ii += 1;
                delta *= 2.0;
                continue;
            }

            // once we have 3 sample points
            if ii >= 2 {
                let tgt1 = ((tgt + 3) - 1) % 3;
                let tgt2 = ((tgt + 3) - 2) % 3;
                let len = slot(&gap_length, tgt)?;
                let len1 = slot(&gap_length, tgt1)?;
                let len2 = slot(&gap_length, tgt2)?;

                // 1st: is xSectCurve gapSize zero (coincident curves)
                if len > scaled_zero {
                    zero = false;
                }

                // 2nd: is xSectCurve gap function monotonic
                if slot(&gap, tgt)?.dot(slot(&gap, tgt1)?) <= 0.0 {
                    mono = false;
                }

                // 3rd: is xSectCurve gap function geometrically diverging (growing
                // faster than linear pace)
                if len == 0.0 || len < len1 + 1.0001 * (len1 - len2) {
                    g_div = false;
                }

                // now classify this Curve/Surface XSect GapFunction. The GapFunction is
                // degenerate when it has a nonZero OutsideThisSurface Gap that is
                // monotonically diverging
                if !zero && mono && g_div {
                    is_degenerate = true;
                    done = true;
                } else if zero && mono && g_div {
                    // try another point
                    done = false;

                    // move current guess to last guess
                    surface_point[1] = surface_point[2];
                    curve_point[1] = curve_point[2];
                    gap[1] = gap[2];
                    gap_length[1] = gap_length[2];
                } else {
                    // this side of the curve can have a coincident region
                    is_degenerate = false;
                    done = true;
                }
            }
            ii += 1;
            delta *= 2.0;
        }

        // check to see if interval was classified
        if !done && g_div {
            // range diverged but never got larger than Scaled Zero: let's try throwing
            // away short intervals
            is_degenerate = dp0.abs() < ivl.length() / 10.0
                && dp1.abs() < reg.size().length() / 10.0
                && dp2.abs() < reg.size().length() / 10.0;
        }

        // when soluton is classified as degenerate
        let point = is_degenerate.then_some(RangeTangentPoint {
            solution_value: start_dev,
            parameters: start_par,
        });
        Ok((is_degenerate, point))
    }
}

/// `CreateIsoParametricCurve(ctx, dir, value, 0.0, pCurve, pOptDomain, &maxGap)`
/// (virtual): the curve and its achieved maximum gap.
pub fn create_iso_parametric_curve(
    k: &Kernel,
    surface: &Surface,
    dir: SurfParamType,
    value: f64,
    domain: Option<&Extent2d>,
) -> Result<(Curve, f64)> {
    match surface.kind_with_nurb(k)? {
        SurfaceKind::BSpline(b) => {
            let iso = b.create_iso_parametric_curve(
                k,
                dir,
                value,
                IsoCurveOptions {
                    domain: domain.copied(),
                    uv_iso_curve: false,
                },
            )?;
            Ok((Curve::from(iso.curve), iso.max_gap_3d))
        }
        SurfaceKind::ProceduralBlend(pb) => {
            let b = pb.net();
            {
                let iso = b.create_iso_parametric_curve(
                    k,
                    dir,
                    value,
                    IsoCurveOptions {
                        domain: domain.copied(),
                        uv_iso_curve: false,
                    },
                )?;
                Ok((Curve::from(iso.curve), iso.max_gap_3d))
            }
        }
        SurfaceKind::BallPatch(bp) => {
            let b = bp.net();
            {
                let iso = b.create_iso_parametric_curve(
                    k,
                    dir,
                    value,
                    IsoCurveOptions {
                        domain: domain.copied(),
                        uv_iso_curve: false,
                    },
                )?;
                Ok((Curve::from(iso.curve), iso.max_gap_3d))
            }
        }
        // (SmSurfOfExtrusion inherits the B-spline override, whose
        // `GetOrCreateGwNurbPointer` makes a missing NURB: a recognised extrusion has
        // none until then)
        SurfaceKind::SurfOfExtrusion(s) => {
            let iso = s.base_with_nurb(k)?.create_iso_parametric_curve(
                k,
                dir,
                value,
                IsoCurveOptions {
                    domain: domain.copied(),
                    uv_iso_curve: false,
                },
            )?;
            Ok((Curve::from(iso.curve), iso.max_gap_3d))
        }
        SurfaceKind::Plane(p) => {
            let iso = p.create_iso_parametric_curve(dir, value, domain, false)?;
            Ok((Curve::from(iso.curve), iso.max_gap_3d))
        }
        SurfaceKind::Cone(s) => {
            let iso = s.create_iso_parametric_curve(k, dir, value, domain, false)?;
            Ok((iso.curve, iso.max_gap_3d))
        }
        SurfaceKind::Sphere(s) => {
            let iso = s.create_iso_parametric_curve(k, dir, value, domain, false)?;
            Ok((iso.curve, iso.max_gap_3d))
        }
        SurfaceKind::Torus(s) => {
            let iso = s.create_iso_parametric_curve(k, dir, value, domain, false)?;
            Ok((iso.curve, iso.max_gap_3d))
        }
        SurfaceKind::SurfOfRevolution(s) => {
            let iso = s.create_iso_parametric_curve(k, dir, value, domain)?;
            Ok((iso.curve, iso.max_gap_3d))
        }
        SurfaceKind::OffsetSurface(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::SrfInVolume(_)
        | SurfaceKind::Step(_) => {
            // the SmSurface body
            let iso = surface.create_iso_parametric_curve(k, dir, value, 0.0, domain, false)?;
            Ok((iso.curve, iso.max_gap_3d))
        }
    }
}

/// `IsSingularity(uv, eSingDir, tol)` (virtual): the plane override (a plane has no
/// singularity), the base body otherwise.
pub fn is_singularity(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    tol: f64,
) -> Result<(bool, SurfParamType)> {
    match surface.kind() {
        SurfaceKind::Plane(p) => Ok(p.is_singularity()),

        SurfaceKind::Cone(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::BSpline(_)
        | SurfaceKind::ProceduralBlend(_)
        | SurfaceKind::BallPatch(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::SrfInVolume(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_) => {
            let r = surface.is_singularity(k, uv, tol, false)?;
            Ok((r.singular, r.direction))
        }
    }
}

/// `LocalPointSolve(domain, op, point, guess, bFoundAnswer, sSolution)` (virtual; no
/// ported kind overrides it): whether an answer was found and the solution.
pub fn local_point_solve<O: SolutionObject>(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    op: SolverOperation,
    point: Point3,
    guess: Point2,
) -> Result<(bool, Solution<O>)> {
    let r = surface.local_point_solve::<O>(k, domain, op, point, guess)?;
    Ok((r.found, r.solution))
}

/// `GlobalPointSolve(domain, SM_SO_MINIMIZE, pt, tol, NULL, SM_SR_SINGLE, sols)`
/// (virtual; no ported kind overrides it): the solutions' start ends.
fn global_point_solve_single(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    pt: Point3,
    tol: f64,
) -> Result<Vec<SolutionEnd>> {
    global_point_solve_starts(
        k,
        surface,
        domain,
        SolverOperation::Minimize,
        pt,
        tol,
        SolutionRequested::Single,
    )
}

/// The Newton solve of `LocalCurveIntersect`: `SmLocalSolveNd` over
/// `SmCSIntersectENFO(curve, surface, squared_tol)` with the clamped (non-periodic)
/// `intervals`, from `guess`, to `SolveIt`'s tolerance `solve_tol` (desired accuracy
/// `SM_EFF_ZERO / 10`, step cutting, 6 total boundary hits, 20 iterations): the
/// solution `[t, u, v]`, `None` when not found.
fn cs_intersect_local_solve(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    squared_tol: f64,
    intervals: &[Extent1d; 3],
    guess: &[f64; 3],
    solve_tol: f64,
) -> Result<Option<[f64; 3]>> {
    let mut bounds = ExtentNd::new(3);
    for (i, ivl) in intervals.iter().enumerate() {
        if let Some(slot) = bounds.get_mut(i) {
            *slot = *ivl;
        }
    }
    // Local solvers should not jump over seams.
    let periodicities = [false; 3];
    let mut equations = CsIntersectEnfo::new(k, curve, surface, squared_tol);
    let mut solver = LocalSolveNd::new(&mut equations, Some(&bounds), Some(&periodicities));
    solver.set_desired_accuracy(EFF_ZERO / 10.0);
    solver.set_step_cutting_enabled(true);
    solver.set_boundary_handler(BoundaryHandler::TotalBoundaryHits, 6);
    solver.set_maximum_iterations(u64::from(LOCAL_CURVE_INTERSECT_STEPS));

    // Solve it
    let solution = solver.solve_it(guess, solve_tol)?;
    if !solution.found {
        return Ok(None);
    }
    match solution.x.as_slice() {
        [t, u, v, ..] => Ok(Some([*t, *u, *v])),
        _ => Err(SolidError::surface(
            OP_CS_INTERSECT,
            SurfaceFailure::Defect {
                why: "the local solver returned fewer than three values, but it solves the three variables of its guess",
            },
        )),
    }
}
