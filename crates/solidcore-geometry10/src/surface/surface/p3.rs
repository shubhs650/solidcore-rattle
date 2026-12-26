// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurface`, part 3: the geometric properties and normal section at a point, the
//! singular sides, the coverage of another coincident surface, the shape match of two
//! evaluations, and the local solves of the surface/surface/plane, surface/surface
//! (minimize, maximize, normalize, signed directed minimize) and three-surface
//! intersections with their Newton equation sets.
//!
//! Upstream: `source/SMLib/src/SmSurface.cpp`, `source/SMLib/inc/SmSurface.h`.
//! The file is split over several plan units (`surface.surface_p1`, `_p2`, ...); each lives
//! in its own submodule and adds methods to [`Surface`] (or free functions).
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`Surface::evaluate_geometric`], [`evaluate_geometric_of`] | `SmSurface::EvaluateGeometric`          |
//! | [`Surface::evaluate_normal_section`], [`evaluate_normal_section_of`], [`SurfaceNormalSection`] | `SmSurface::EvaluateNormalSection` |
//! | [`Surface::get_singularities`], [`Surface::get_singularities_of_face`], [`Singularities`] | `SmSurface::GetSingularities`                    |
//! | [`Surface::cover_coincident_surface_deferring_trims`], [`CoverCoincident`], [`ContinuationFold`] | `SmSurface::CoverCoincidentSurface` |
//! | [`Surface::calculate_tight_bounding_box`]        | `SmSurface::CalculateTightBoundingBox`           |
//! | [`check_shape_match`]                             | `smsurf_CheckShapeMatch`                         |
//! | [`FindPsNormalEnfo`] (`EvalNFunctions`)           | `SmFindPSNormalENFO::Evaluate` (struct: `surface.surface_p1`) |
//! | [`SssIntersectEnfo`] (`EvalNFunctions`)           | `SmSSSIntersectENFO::Evaluate` (struct: `surface.surface_p1`) |
//! | [`Surface::local_plane_surface_intersect`]        | `SmSurface::LocalPlaneSurfaceIntersect`          |
//! | [`Surface::local_surface_solve`], [`LocalSurfaceSolution`] | `SmSurface::LocalSurfaceSolve`          |
//! | [`Surface::local_surface_surface_intersect`], [`LocalSssSolution`] | `SmSurface::LocalSurfaceSurfaceIntersect` |
//! | `DropCurveFail::copy` ([`Clone`])                 | `SmDropCurveFail::Copy`                          |
//! | [`is_point_on_normal`](super::p4::is_point_on_normal), [`SurfaceEval::eval_normal`](super::p2::SurfaceEval) (co-ported in `p4`) | `smsurf_IsPointOnNormal`, `SmSurfaceEval::EvalNormal` |
//!
//! Deviations:
//! - **Out-params** become return values; a solve that finds nothing returns `None`.
//! - **Temporary out-of-bounds evaluation.** `SmTemporaryChangeValue` on the
//!   `OutOfBoundsEnabled` flag of the (B-spline based) surfaces is done on the surface
//!   itself where it is `&mut` ([`Surface::cover_coincident_surface_deferring_trims`]) and on an
//!   out-of-bounds copy where upstream changes a `const` surface
//!   ([`Surface::local_surface_surface_intersect`]); that copy is an evaluation copy
//!   (exact knots, owner kept), not the copy constructor, so it evaluates the surface
//!   upstream evaluates.
//! - **Ignored statuses.** Where upstream ignores the status of an evaluation its
//!   outputs keep their previous values (initially undefined); the port does the same
//!   and still propagates [`SolidError::Unported`]. Where the fork passes the status on
//!   (WR-663, tangency-labs/smlib 21dcf69: the tight box's corner and extreme point
//!   evaluations and direction solves, `CoverCoincidentSurface`'s point evaluations,
//!   domain clip and `AdjustSTEPUVDomain`, the shape match's normal sections and the
//!   plane normal's unitization) the port returns it too, and a boundary that cannot be
//!   evaluated is not shown singular. When `LocalSurfaceSolve`'s equations cannot be
//!   evaluated at the guess (upstream's solver reports that guess found), the guess is
//!   kept only for a minimum whose two surface points there coincide by the equations'
//!   own small-gap test; otherwise there is no solution. The solver itself reports no
//!   solution there (WR-20); this call site checks the guess as the solver cannot.
//! - **Tolerance of a surface.** `SmTol::GetApproxTol3d(this)` is the system value for a
//!   surface without an owner; for an owned surface it is half the face tolerance the
//!   caller that has the face passes ([`Surface::get_singularities_of_face`], used by
//!   the face props), else the one the B-rep cached on the surface
//!   ([`Surface::owner_zone_tol_3d`]); a bare face handle without it returns
//!   [`SolidError::Unported`] (`topology.face_p2`).
//! - **`SmFace::RemoveUVTrimCurves` at the end of `CoverCoincidentSurface`.** A surface
//!   holds only its owner handle, not the B-rep, so it cannot delete its face's UV trim
//!   curves itself. [`Surface::cover_coincident_surface_deferring_trims`] returns the
//!   face in [`CoverCoincident::remove_uv_trim_curves_of`] and the caller that holds the
//!   B-rep runs `topology::face::p1::remove_uv_trim_curves` right after the call (nothing
//!   runs in between, so the order is upstream's). There is no entry point that skips
//!   the deletion: every caller receives the face.
//! - **A folded continuation is not covered** (WR-407; upstream merges onto it).
//!   SolidCraft change, tangency-labs/smlib 1b6f5fa (`SmSurface::CoverCoincidentSurface`,
//!   before its `AdjustSTEPUVDomain`): when a B-spline-based surface would be extended
//!   past its natural domain, its normal may not turn back between neighbouring samples
//!   of a 21 x 21 grid over the domain the merge uses; otherwise the cover fails (the
//!   faces keep the edge between them) instead of merging onto a continuation that is not
//!   one sheet, and [`CoverCoincident::fold`] names the reversed pair
//!   ([`ContinuationFold`]). tangency-labs/solidcore#434. The fork also refused any
//!   sample whose normal is not longer than `SM_EFF_ZERO_SQRT` times the normal at the
//!   centre of the natural domain. Past the natural domain this rule is kept, and a
//!   normal within its rounding bound refuses there too ([`ContinuationFold::Vanishes`]):
//!   the continuation may run into a pole or a cusp, such as the pole a hemisphere's
//!   continuation reaches, and the merged face would take it on. The refusal is
//!   sampled and conservative: a sample just past one of the surface's own degenerate
//!   edges can fall below the cut-off and refuse too. ("Natural domain" is the surface's
//!   current STEP domain, which an earlier cover may already have grown.)
//!   Inside the natural domain (boundary included) it refused covers at the surface's
//!   own degenerate points (an edge where `Du` and `Dv` are parallel, whose normal is
//!   exactly zero, or a collapsed edge, whose evaluated normal is short but has its limit
//!   direction), which the face already has. There a sample whose computed normal is no
//!   longer than the cross product's own rounding bound (`2 γ_4 |Du| |Dv|`) has no
//!   direction and witnesses nothing: each comparison bridges it to the last sample with
//!   a direction along its grid row and column, so a reversal across it is still a fold.
//!   Any other normal, however short, is compared by its direction. A non-finite normal
//!   refuses (the fork's NaN unit vector passed its comparisons).
//! - **A face across a wrapped seam is covered** (WR-599; the fork's
//!   tangency-labs/smlib@16bf1cb; upstream refuses every crossing). A boundary step across this surface's seam in a
//!   direction it is closed in over its natural domain is no failure, and the domain
//!   keeps its period there; an open direction or a pole still refuses. The fork's
//!   `bAcrossWrappedSeams` (default `TRUE`, tangency-labs/smlib@b518bbe) is the
//!   `across_wrapped_seams` argument of the context variant: `false` keeps the cover
//!   within one period.
pub(crate) use ::solidcore_geometry4::surface::surface::p3::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p3::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p3::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p3::*;
pub(crate) use ::solidcore_geometry9::surface::surface::p3::*;
use crate::methods::*;

use crate::curve::curve::p5::CurveMemoKey;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::labels;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::{Extent2d, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::{
    BoundaryHandler, EvalNFunctions, LocalSolveNd, TerminationReason,
};
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::{approx_tol3d, approx_tol_3d, SmallTopoType};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::kernel::Kernel;
use crate::math::{
    max2, max3, min2, rad_to_deg, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ,
    EFF_ZERO_SQRT,
};
use crate::nurbs::b_spline_surface::LocationType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use std::sync::Mutex;

use super::fold_certificate::{FoldCertificate, NotProvedReason};
use super::p1::{
    crossed_seam_or_pole, evaluate_1st_derivatives, evaluate_2nd_derivatives,
    evaluate_normal_section as smsurf_evaluate_normal_section, FindPsNormalEnfo, SsNormalizeEnfo,
    SspIntersectEnfo, SssIntersectEnfo, SurfaceSolveContext, MAX_STEP_RATIO,
};
use super::p2::evaluate_geometric as smsurf_evaluate_geometric;
use super::p2::{GeometricProperties, SurfaceEvaluate};
use super::p4::NoObject;
use super::p7::{approx_derivative_lengths, check_seam_drop};
use super::{Surface, SurfaceKind};

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry10Part7: Sized {
    fn cover_coincident_surface_deferring_trims(
        &mut self,
        k: &Kernel,
        other: &Surface,
        tol: f64,
        other_domain: Option<&Extent2d>,
    ) -> Result<CoverCoincident>;
    fn cover_coincident_surface_deferring_trims_with_context<'c, O: SolutionObject + 'c>(
        &mut self,
        k: &Kernel,
        other: &Surface,
        tol: f64,
        other_domain: Option<&Extent2d>,
        context: (&'c mut (dyn SurfaceSolveContext<O> + 'c), Option<O>),
        across_wrapped_seams: bool,
    ) -> Result<CoverCoincident>;
    fn cover_coincident_surface_inner<'c, O: SolutionObject + 'c>(
        &mut self,
        k: &Kernel,
        other: &Surface,
        tol: f64,
        other_domain: Option<&Extent2d>,
        context: Option<(&'c mut (dyn SurfaceSolveContext<O> + 'c), Option<O>)>,
        across_wrapped_seams: bool,
    ) -> Result<CoverCoincident>;
}

impl SurfaceInGeometry10Part7 for Surface {
    /// Whether `other` (or the subset `other_domain` of it) fits inside this surface: a
    /// grid of points of `other` is dropped to this surface and, when all coincide within
    /// `tol`, this surface's STEP domain is expanded to cover them
    /// (`CoverCoincidentSurface`). The surface is changed only on success. On success
    /// for a face-owned surface, the face whose UV trim curves upstream deletes at the
    /// end of the call (`SmFace::RemoveUVTrimCurves`) is returned in
    /// [`CoverCoincident::remove_uv_trim_curves_of`], and the caller, which holds the
    /// B-rep, runs `topology::face::p1::remove_uv_trim_curves` on it right after this
    /// call.
    ///
    /// # Errors
    ///
    /// Those of the evaluations and of `STEPInversion`.
    fn cover_coincident_surface_deferring_trims(
        &mut self,
        k: &Kernel,
        other: &Surface,
        tol: f64,
        other_domain: Option<&Extent2d>,
    ) -> Result<CoverCoincident> {
        // Expand our domain, for the scope of this routine.
        let saved = out_of_bounds_enabled(self);
        if saved.is_some() {
            set_out_of_bounds_enabled(self, true);
        }
        let result = self.cover_coincident_surface_inner::<NoObject>(
            k,
            other,
            tol,
            other_domain,
            None,
            true,
        );
        if let Some(saved) = saved {
            set_out_of_bounds_enabled(self, saved);
        }
        result
    }

    /// [`Surface::cover_coincident_surface_deferring_trims`] whose `STEPInversion`
    /// solves run under the caller's face context (`context`: the solve context and
    /// this surface's handle in it), so a face-owned surface's drops are classified
    /// against the face's trims, as upstream's `GlobalPointSolve` does through
    /// `GetFace()` ([`Surface::step_inversion_with_context`]).
    ///
    /// # Errors
    ///
    /// `across_wrapped_seams` is the fork's `bAcrossWrappedSeams` (upstream default
    /// `TRUE`; tangency-labs/smlib@b518bbe): `false` asks for the cover within one period
    /// of this surface.
    ///
    /// # Errors
    ///
    /// As [`Surface::cover_coincident_surface_deferring_trims`], with those of the
    /// context.
    fn cover_coincident_surface_deferring_trims_with_context<'c, O: SolutionObject + 'c>(
        &mut self,
        k: &Kernel,
        other: &Surface,
        tol: f64,
        other_domain: Option<&Extent2d>,
        context: (&'c mut (dyn SurfaceSolveContext<O> + 'c), Option<O>),
        across_wrapped_seams: bool,
    ) -> Result<CoverCoincident> {
        // Expand our domain, for the scope of this routine.
        let saved = out_of_bounds_enabled(self);
        if saved.is_some() {
            set_out_of_bounds_enabled(self, true);
        }
        let result = self.cover_coincident_surface_inner(
            k,
            other,
            tol,
            other_domain,
            Some(context),
            across_wrapped_seams,
        );
        if let Some(saved) = saved {
            set_out_of_bounds_enabled(self, saved);
        }
        result
    }

    /// The body of [`Surface::cover_coincident_surface_deferring_trims`] with out-of-bounds
    /// evaluation on.
    fn cover_coincident_surface_inner<'c, O: SolutionObject + 'c>(
        &mut self,
        k: &Kernel,
        other: &Surface,
        tol: f64,
        other_domain: Option<&Extent2d>,
        mut context: Option<(&'c mut (dyn SurfaceSolveContext<O> + 'c), Option<O>)>,
        across_wrapped_seams: bool,
    ) -> Result<CoverCoincident> {
        // the statuses SMLib drops here are passed on, as the fork (WR-663,
        // tangency-labs/smlib 21dcf69)
        // init outputs
        let failure = CoverCoincident {
            success: false,
            max_dist: BIG_DOUBLE,
            covered_step_domain: None,
            remove_uv_trim_curves_of: None,
            fold: None,
        };

        // We're going to have to expand ourselves right away.
        let mut big_domain = self.max_analytic_domain(k)?;
        if big_domain.is_degenerate(0.0) {
            return Ok(failure);
        }
        let turn_window = if k.caches.cover_across_sweeps.get() {
            sweep_turn_window(self)
        } else {
            None
        };
        if let Some(window) = turn_window {
            big_domain = Extent2d::from_bounds(
                window.min(),
                big_domain.min().y,
                window.max(),
                big_domain.max().y,
            );
        }

        // Start with a rudimentary coincidence check.  Just drop some points.  Start
        // with the corner points.  We can save their uv values for dropping the boundary
        // curves.
        let mut corner_uvs = [[Point2::new(0.0, 0.0); 2]; 2];
        // Not upstream: which corners dropped onto a pole of this surface. A drop at a
        // pole fixes only v there; its u is any (`pole_drop`).
        let mut corner_at_pole = [[false; 2]; 2];
        // Also set up what will be the expanded domain, and the v of the poles the drops
        // reached, which add only their v to it.
        let mut new_domain = Extent2d::new();
        let mut pole_v = Extent1d::new();
        // Not upstream (solidcraft#20980): only a sphere covering a sphere takes a drop at a
        // pole (two faces of one sphere that both reach it: a cap split along a meridian).
        // Every other surface refuses it as upstream does: a cone's apex is a pole too, and
        // a cone covered across its apex is not that case.
        let pole_drops = matches!(self.kind(), SurfaceKind::Sphere(_))
            && matches!(other.kind(), SurfaceKind::Sphere(_));

        let other_dom = match other_domain {
            Some(d) => *d,
            None => other.natural_uv_domain_with_nurb(k)?,
        };

        // Not upstream: where this is a plane, cylinder, sphere or torus, the middle drop
        // below is decided first in closed form. Every surface this cover searches lies on
        // the whole analytic surface (the domain it grows to only restricts it), so a point
        // of the other surface farther than `tol` from the whole surface has no foot within
        // `tol` on any part of it and the cover fails there, as the drop would find. The
        // drop is a point solve on the surface's NURBS form, and a plane's growth before it
        // boxes the other surface: on a part's tangent plane/round edges, which a heal
        // tests one by one, those two were most of the heal. Only a distance far past
        // `tol` is taken (the label and its form agree to far less), so a point near the
        // surface is still dropped as before.
        if analytic_far_from(
            k,
            self,
            other.evaluate_point(k, other_dom.evaluate(0.5, 0.5))?,
            tol,
        ) {
            return Ok(failure);
        }

        // Not upstream (WR-536; the fork's tangency-labs/smlib@67b8a1e): a plane is
        // unbounded and its STEP parameterization affine, so it can grow to cover the other surface however far that lies from
        // this face (two holes 1.5 m apart on a 3 m sheet, each face a few millimetres
        // wide). GetMaxAnalyticDomain's fixed reach of 100 widths is for B-splines, whose
        // extension degrades with distance; for a plane, grow the search domain to the
        // orthogonal projection of the other surface's bounding box, which holds every
        // point the checks below drop.
        if let SurfaceKind::Plane(plane) = self.kind() {
            let mut other_box = other.calculate_tight_bounding_box(k, &other_dom)?;
            other_box.expand_absolute(tol);
            for corner in other_box.corners() {
                big_domain.add_point(plane.project_point_to_uv_domain(corner));
            }
        }
        // Not upstream (tangency-labs/solidcraft#14418): where the drops' angles lie, for the
        // seam moves and the clip below; `big_domain` but for a torus's tube ([`cover_window`]).
        let window = cover_window(k, self, &big_domain)?;

        // upstream ignores the status of the point evaluations; the fork passes it on
        let mut max_dist = -1.0;

        // Before even doing corners, just check one point in the middle.  This can rule
        // out most, and save lots of drops on corners and edges.  (Picture two fillet
        // surfaces end to end that form a closed loop.)
        let uv_other = other_dom.evaluate(0.5, 0.5);
        let pt = other.evaluate_point(k, uv_other)?;
        if ignored(cover_step_inversion_in(
            self,
            k,
            &big_domain,
            pt,
            tol,
            None,
            &mut context,
        ))?
        .is_none()
        {
            return Ok(failure);
        }

        // First drop corner points.
        for ii in 0..2_usize {
            for jj in 0..2_usize {
                let uv_other = other_dom.evaluate(ii as f64, jj as f64);
                let pt = other.evaluate_point(k, uv_other)?;

                let Some((mut uv_this, location)) = ignored(cover_step_inversion_in(
                    self,
                    k,
                    &big_domain,
                    pt,
                    tol,
                    None,
                    &mut context,
                ))?
                else {
                    return Ok(failure);
                };

                let at_pole = pole_drops && location == LocationType::Pole;
                if !at_pole {
                    match ignored(check_seam_drop(
                        k, self, uv_this, &window, other, uv_other, &other_dom, location,
                    ))? {
                        Some(moved) => uv_this = moved,
                        None => return Ok(failure),
                    }
                }

                if let Some(row) = corner_uvs.get_mut(ii) {
                    if let Some(slot) = row.get_mut(jj) {
                        *slot = uv_this;
                    }
                }
                if let Some(row) = corner_at_pole.get_mut(ii) {
                    if let Some(slot) = row.get_mut(jj) {
                        *slot = at_pole;
                    }
                }

                // Add to resulting domain.
                add_drop(&mut new_domain, &mut pole_v, uv_this, at_pole);

                // Check max distance.
                let pt2 = self.evaluate_step_point(k, uv_this)?;
                let dist = pt.distance(pt2);
                max_dist = max2(dist, max_dist);

                // Shouldn't happen because STEPInversion shouldn't allow it, but:
                if dist > tol {
                    return Ok(failure);
                }
            }
        }

        // If both surfaces are bilinear, we're done.  (Four positions uniquely determine
        // a bilinear surface.)
        if self.is_bilinear(k) && other.is_bilinear(k) {
            // not upstream: four corners on a pole give no u (see below)
            if pole_drops && new_domain.min().x > new_domain.max().x {
                return Ok(failure);
            }
            // We're done: finish up and return.  Union the projection of Other surface on
            // our domain with our original domain, and update our domain to it.
            let orig_domain = self.step_uv_domain();
            let update_domain = orig_domain.union(&new_domain);
            // Four corners determine the bilinear patches, not that this one's
            // continuation over the union is free of folds: the fold rule below holds
            // here too (WR-407; a planar 2 x 2 net can fold, as #434's swept sector
            // does). The rule excludes folds only, not a continuation that comes back
            // over the face without folding (`fold_certificate`, "What is not proved").
            if out_of_bounds_enabled(self).is_some()
                && !update_domain.is_contained_by(&orig_domain, 0.0)
            {
                if let Some(fold) = self.continuation_fold(k, &update_domain)? {
                    return Ok(CoverCoincident {
                        fold: Some(fold),
                        ..failure
                    });
                }
            }
            // (status ignored upstream; passed on as the fork does)
            self.adjust_step_uv_domain(k, &update_domain)?;

            // Have to do this after AdjustSTEPUVDomain call (the caller holding the
            // B-rep runs SmFace::RemoveUVTrimCurves on the owner face):
            return Ok(CoverCoincident {
                success: true,
                max_dist,
                covered_step_domain: Some(new_domain),
                remove_uv_trim_curves_of: self.face_owner(),
                fold: None,
            });
        }

        // Now just check a grid of sample points.  No reason to do boundaries specially.
        // We'll evaluate the other surface, and STEPInversion to this, using the previous
        // uv result as a guess points.  (Taken from SmSurface::CoincidenceCheck().)

        // Sample a grid of 6x6 points.  In order to use the previous drop result as a
        // guess for this, we'll go in a 'serpentine' fashion: go back and forth on the
        // inner loop.
        let mut backwards = false; // we'll flip this each time.

        // Also, we have a value for the first drop-point guess.
        let mut guess_uv = corner_uvs[0][0];

        let mut denom = (NUM_SAMPLES - 1) as f64;
        for ii in 0..NUM_SAMPLES {
            let du = ii as f64 / denom;
            for jj in 0..NUM_SAMPLES {
                let kk = if backwards { NUM_SAMPLES - 1 - jj } else { jj };

                // Skip corners - already did them.
                if (ii == 0 || ii == NUM_SAMPLES - 1) && (kk == 0 || kk == NUM_SAMPLES - 1) {
                    continue;
                }

                let dv = kk as f64 / denom;

                let uv_other = other_dom.evaluate(du, dv);
                let pt = other.evaluate_point(k, uv_other)?;

                let Some((mut uv_this, location)) = ignored(cover_step_inversion_in(
                    self,
                    k,
                    &big_domain,
                    pt,
                    tol,
                    Some(guess_uv),
                    &mut context,
                ))?
                else {
                    // If any DropPoint fails, they're not coincident.
                    return Ok(failure);
                };

                let at_pole = pole_drops && location == LocationType::Pole;
                if at_pole {
                    uv_this = pole_drop(uv_this, guess_uv);
                } else {
                    match ignored(check_seam_drop(
                        k, self, uv_this, &window, other, uv_other, &other_dom, location,
                    ))? {
                        Some(moved) => uv_this = moved,
                        None => return Ok(failure),
                    }
                }

                // Check max distance.
                let pt2 = self.evaluate_step_point(k, uv_this)?;
                let dist = pt.distance(pt2);
                max_dist = max2(dist, max_dist);

                // Shouldn't happen because STEPInversion shouldn't allow it, but:
                if dist > tol {
                    return Ok(failure);
                }

                // Add to resulting domain.
                add_drop(&mut new_domain, &mut pole_v, uv_this, at_pole);

                // Set next guess point.
                guess_uv = uv_this;
            } // end iter jj sample points

            // Switch direction of the inner loop.
            backwards = !backwards;
        } // end iter ii sample points

        // If we made it here, then every grid point dropped well, and we are pretty
        // confident of coincidence.  Now we check the boundaries to get a better result
        // for the required domain on this surface.
        //
        // Sampling: we already sampled the edges with NUM_SAMPLES (including the ends).
        // Use an odd number here, to make sure we get the midpoints, which will often be
        // the extrema.
        denom = (NUM_BDRY_SAMPLES - 1) as f64;

        let dom_u = other_dom.u_interval();
        let dom_v = other_dom.v_interval();

        // SolidCraft fork, tangency-labs/smlib@16bf1cb (WR-599): a surface whose domain
        // already closes on itself in a direction (a cylinder's full turn, the face on it
        // wrapping all the way round) covers a face that straddles its seam: that face's
        // points lie on it on both sides of the seam, and the face merged into it is the
        // periodic face whose seam runs on through the covered part (the merge adds that
        // piece of the seam, `SmFace::SplitAtSeam`). A step of the boundary walk across the
        // seam in such a direction is no failure; the domain in it stays the period it
        // already spans. In any other direction, or across a pole, a crossing still means
        // the other face does not fit inside this one. Upstream refuses every crossing.
        // `bAcrossWrappedSeams` FALSE asks for the cover only within one period, as
        // without the fork (tangency-labs/smlib@b518bbe).
        let (wraps_u, wraps_v) = if across_wrapped_seams {
            let this_domain = self.natural_uv_domain_with_nurb(k)?;
            // The steps are in STEP parameters (u round a surface of revolution's axis), the
            // closure is the NURBS's: a surface whose NURBS swaps them (the B-spline part's
            // `GetSwapUVBit`) wraps in STEP u where its NURBS closes in v (the fork's
            // tangency-labs/smlib@dda881f, WR-599)
            let swap_uv = match self.kind() {
                SurfaceKind::SurfOfRevolution(s) => s.swap_uv,
                SurfaceKind::SurfOfExtrusion(s) => s.swap_uv,
                SurfaceKind::Cone(s) => s.rev.swap_uv,
                SurfaceKind::Sphere(s) => s.base.swap_uv,
                SurfaceKind::Torus(s) => s.base.swap_uv,
                _ => false,
            };
            let (dir_u, dir_v) = if swap_uv {
                (
                    crate::nurbs::b_spline_surface::SurfParamType::V,
                    crate::nurbs::b_spline_surface::SurfParamType::U,
                )
            } else {
                (
                    crate::nurbs::b_spline_surface::SurfParamType::U,
                    crate::nurbs::b_spline_surface::SurfParamType::V,
                )
            };
            (
                self.is_closed(k, &this_domain, dir_u, None, false)?.0,
                self.is_closed(k, &this_domain, dir_v, None, false)?.0,
            )
        } else {
            (false, false)
        };
        let mut crossed_u = false;
        let mut crossed_v = false;

        for ii in 0..4_usize {
            // Get the corner guess.  (Sorry, a bit slick:)
            let (row, col) = (if ii < 2 { ii } else { 3 - ii }, ii / 2);
            guess_uv = corner_uvs
                .get(row)
                .and_then(|r| r.get(col))
                .copied()
                .unwrap_or(guess_uv);
            let mut guess_at_pole = corner_at_pole
                .get(row)
                .and_then(|r| r.get(col))
                .copied()
                .unwrap_or(false);

            // Can leave off the corners:
            for jj in 1..NUM_BDRY_SAMPLES - 1 {
                let frac = jj as f64 / denom;

                let uv_other = match ii {
                    // Bottom, left to right: step along V Min, increasing U
                    0 => Point2::new(dom_u.evaluate(frac), dom_v.min()),
                    // Right, bottom to top: step along U Max, increasing V
                    1 => Point2::new(dom_u.max(), dom_v.evaluate(frac)),
                    // Top, right to left: step along V Max, decreasing U
                    2 => Point2::new(dom_u.evaluate(1.0 - frac), dom_v.max()),
                    // Left, top to bottom: step along U Min, decreasing V
                    _ => Point2::new(dom_u.min(), dom_v.evaluate(1.0 - frac)),
                };

                // Do the drop.
                let pt = other.evaluate_point(k, uv_other)?;

                let Some((mut drop_uv, location)) = ignored(cover_step_inversion_in(
                    self,
                    k,
                    &big_domain,
                    pt,
                    tol,
                    Some(guess_uv),
                    &mut context,
                ))?
                else {
                    // If any DropPoint fails, they're not coincident.
                    return Ok(failure);
                };

                let at_pole = pole_drops && location == LocationType::Pole;
                if at_pole {
                    drop_uv = pole_drop(drop_uv, guess_uv);
                } else {
                    match ignored(check_seam_drop(
                        k, self, drop_uv, &window, other, uv_other, &other_dom, location,
                    ))? {
                        Some(moved) => drop_uv = moved,
                        None => return Ok(failure),
                    }
                }

                // Here we check seams/poles. A step from a pole is measured in v only: the
                // pole's u is any.
                let from_uv = if guess_at_pole {
                    Point2::new(drop_uv.x, guess_uv.y)
                } else {
                    guess_uv
                };
                if crossed_seam_or_pole(k, self, from_uv, drop_uv, &big_domain)? {
                    if !across_wrapped_seams {
                        return Ok(failure);
                    }
                    // WR-599: across which seam: a step longer than the helper allows
                    // (`sdMaxStepRatio`).
                    let step = drop_uv - from_uv;
                    let jump_u = step.x.abs() > MAX_STEP_RATIO * big_domain.u_interval().length();
                    let jump_v = step.y.abs() > MAX_STEP_RATIO * big_domain.v_interval().length();
                    if (jump_u && !wraps_u)
                        || (jump_v && !wraps_v)
                        || location == LocationType::Pole
                    {
                        return Ok(failure);
                    }
                    crossed_u = crossed_u || jump_u;
                    crossed_v = crossed_v || jump_v;
                }

                // Check max distance.
                let pt2 = self.evaluate_step_point(k, drop_uv)?;
                let dist = pt.distance(pt2);
                max_dist = max2(dist, max_dist);

                // Shouldn't happen because STEPInversion shouldn't allow it, but:
                if dist > tol {
                    return Ok(failure);
                }

                // Add to resulting domain.
                add_drop(&mut new_domain, &mut pole_v, drop_uv, at_pole);

                // Set next guess point.
                guess_uv = drop_uv;
                guess_at_pole = at_pole;
            } // end for jj, along this boundary
        } // end for ii, each boundary

        // Not upstream: drops that all fell on a pole give no u, so no domain: what they
        // cover is the pole alone, and the cover is refused as upstream refused every drop
        // there.
        if pole_drops && new_domain.min().x > new_domain.max().x {
            return Ok(failure);
        }

        // Since we created the new domain just by dropping points, as opposed to dropping
        // boundary curves, we should expand it a bit. A pole the drops reached bounds the
        // domain in v exactly: it joins after the expansion.
        let raw_dropped = new_domain;
        let dropped = with_pole_v(raw_dropped, &pole_v);
        new_domain.expand_relative(0.02);

        // But make sure that we didn't expand it to spill outside of sBigDomain.  This
        // would happen if the domain is against the seam of a surface of revolution, for
        // example.
        // (status ignored upstream; passed on as the fork does)
        // Not upstream (tangency-labs/solidcraft#14418): a torus's tube angle within its
        // generator's domain ([`cover_window`]).
        new_domain = with_pole_v(new_domain.intersect(&window)?, &pole_v);

        // Now union the projection of Other surface on our domain with our original
        // domain, and update our domain to it.
        let orig_domain = self.step_uv_domain();
        let mut update_domain = orig_domain.union(&new_domain);
        // WR-599: across a seam it already wraps, this surface keeps its period (see above).
        if crossed_u {
            update_domain = Extent2d::from_points(
                Point2::new(orig_domain.min().x, update_domain.min().y),
                Point2::new(orig_domain.max().x, update_domain.max().y),
            );
            new_domain = Extent2d::from_points(
                Point2::new(orig_domain.min().x, new_domain.min().y),
                Point2::new(orig_domain.max().x, new_domain.max().y),
            );
        }
        if crossed_v {
            update_domain = Extent2d::from_points(
                Point2::new(update_domain.min().x, orig_domain.min().y),
                Point2::new(update_domain.max().x, orig_domain.max().y),
            );
            new_domain = Extent2d::from_points(
                Point2::new(new_domain.min().x, orig_domain.min().y),
                Point2::new(new_domain.max().x, orig_domain.max().y),
            );
        }

        // SolidCraft change, tangency-labs/smlib 1b6f5fa (tangency-labs/solidcore#434): a
        // B-spline surface covers past its natural domain by continuing its end spans, and
        // that continuation need not be one sheet: the straight lines of a swept planar
        // sector run on through the sector's centre and turn back over it, and a curved end
        // span bends round. Points of `other` then drop onto the wrong sheet, the merged
        // face's UV domain spans the fold, and the face rebuilt on it gets UV trims far from
        // its edges (two swept arc walls sharing their top and bottom planes, joined: UV gaps
        // and the wrong volume). The continued surface must not fold over the domain the
        // merge will use: its normal must not turn back between neighbouring samples of a
        // grid over that domain, nor vanish at a sample past the natural domain (WR-407);
        // upstream merges onto the continuation.
        if out_of_bounds_enabled(self).is_some()
            && !update_domain.is_contained_by(&orig_domain, 0.0)
        {
            if let Some(fold) = self.continuation_fold(k, &update_domain)? {
                // Only drop the 2% sample-boundary pad on sides where the actual dropped points
                // stayed inside `orig_domain` (so only the 2% pad pushed that side past
                // `orig_domain` into a folding continuation, e.g. stacked extrusions sharing a
                // B-spline generator whose end control leg is short). Sides where dropped points
                // genuinely extend past `orig_domain` must keep their 2% pad so curved boundary
                // edges between sample points stay inside the face domain (SmBrep::Test #71/#72).
                let mut dropped_in_window = with_pole_v(raw_dropped.intersect(&window)?, &pole_v);
                if crossed_u {
                    dropped_in_window = Extent2d::from_points(
                        Point2::new(orig_domain.min().x, dropped_in_window.min().y),
                        Point2::new(orig_domain.max().x, dropped_in_window.max().y),
                    );
                }
                if crossed_v {
                    dropped_in_window = Extent2d::from_points(
                        Point2::new(dropped_in_window.min().x, orig_domain.min().y),
                        Point2::new(dropped_in_window.max().x, orig_domain.max().y),
                    );
                }
                let clamped = Extent2d::from_bounds(
                    if dropped_in_window.min().x >= orig_domain.min().x {
                        orig_domain.min().x
                    } else {
                        update_domain.min().x
                    },
                    if dropped_in_window.min().y >= orig_domain.min().y {
                        orig_domain.min().y
                    } else {
                        update_domain.min().y
                    },
                    if dropped_in_window.max().x <= orig_domain.max().x {
                        orig_domain.max().x
                    } else {
                        update_domain.max().x
                    },
                    if dropped_in_window.max().y <= orig_domain.max().y {
                        orig_domain.max().y
                    } else {
                        update_domain.max().y
                    },
                );
                if clamped == update_domain {
                    return Ok(CoverCoincident {
                        fold: Some(fold),
                        ..failure
                    });
                }
                if !clamped.is_contained_by(&orig_domain, 0.0) {
                    if let Some(clamped_fold) = self.continuation_fold(k, &clamped)? {
                        return Ok(CoverCoincident {
                            fold: Some(clamped_fold),
                            ..failure
                        });
                    }
                }
                // `clamped` is fold-free and keeps the full 2% pad on every genuinely extended
                // side. Restore the 2% pad on any non-extended side whose widening stays
                // fold-free, dropping it only on non-extended sides that push into a fold.
                let mut chosen = clamped;
                for side in 0..4_u8 {
                    let candidate = match side {
                        0 => Extent2d::from_bounds(
                            update_domain.min().x,
                            chosen.min().y,
                            chosen.max().x,
                            chosen.max().y,
                        ),
                        1 => Extent2d::from_bounds(
                            chosen.min().x,
                            chosen.min().y,
                            update_domain.max().x,
                            chosen.max().y,
                        ),
                        2 => Extent2d::from_bounds(
                            chosen.min().x,
                            update_domain.min().y,
                            chosen.max().x,
                            chosen.max().y,
                        ),
                        _ => Extent2d::from_bounds(
                            chosen.min().x,
                            chosen.min().y,
                            chosen.max().x,
                            update_domain.max().y,
                        ),
                    };
                    if candidate != chosen
                        && (candidate.is_contained_by(&orig_domain, 0.0)
                            || self.continuation_fold(k, &candidate)?.is_none())
                    {
                        chosen = candidate;
                    }
                }
                update_domain = chosen;
                new_domain = new_domain.intersect(&update_domain)?;
            }
        }

        // Not upstream (#23441): within one turn (see `sweep_turn_window`). The domain the
        // drops found is widened a little above, so a face that completes the turn (the
        // other half of a split cone) takes the union past one turn: the merged face is the
        // whole turn, from the far end of the angles the other face's points dropped to,
        // unwidened (where its seam goes is the merge's to say: `topology::edge`'s
        // `whole_turn_seam` moves it onto the edge the two faces still share).
        if turn_window.is_some() && update_domain.u_interval().length() > 360.0 {
            let own = orig_domain.u_interval();
            let (lo, hi) = if update_domain.min().x < own.min() {
                (dropped.min().x, dropped.min().x + 360.0)
            } else {
                (dropped.max().x - 360.0, dropped.max().x)
            };
            let clamp = |d: Extent2d| {
                Extent2d::from_bounds(d.min().x.max(lo), d.min().y, d.max().x.min(hi), d.max().y)
            };
            update_domain = clamp(update_domain);
            new_domain = clamp(new_domain);
        }
        // (status ignored upstream; passed on as the fork does)
        self.adjust_step_uv_domain(k, &update_domain)?;

        // Have to do this after AdjustSTEPUVDomain call (the caller holding the B-rep
        // runs SmFace::RemoveUVTrimCurves on the owner face):
        Ok(CoverCoincident {
            success: true,
            max_dist,
            covered_step_domain: Some(new_domain),
            remove_uv_trim_curves_of: self.face_owner(),
            fold: None,
        })
    }
}

/// Not upstream (tangency-labs/solidcraft#14418): the domain `CoverCoincidentSurface` keeps the
/// covered part within and moves a drop on a seam to. That is `big` (the surface's maximum
/// analytic domain, `GetMaxAnalyticDomain`), except for the tube angle v of a torus, which is
/// the generator circle's maximum analytic domain, as for every other surface of revolution
/// ([`SurfOfRevolution::max_analytic_domain`]). `SmTorus::GetMaxAnalyticDomain` gives v as
/// `[0, 360]` whatever the circle's interval is. But a torus's drops solve v on that circle
/// over the circle's own maximum analytic domain (`solve_on_generator`): the circle's interval
/// when it is a whole turn, `[min, min + 360]` when it runs across 0, `[-360, 0]` below 0. Its
/// v seam is at that domain's ends too. Off the XY plane, Pipe and Sweep make tori whose tube
/// starts at -180 or -90 degrees. Clipped to `[0, 360]`, the part of the covered face below 0
/// was lost (or the clip failed as disjoint), and a seam drop moved to v = 0 or 360, which is
/// a point on the far side of the tube. Where the circle's domain is `[0, 360]` (a tube from
/// 0, as for these tori on XY), the window is `big` exactly. The sweep angle u is `big`'s for
/// every kind.
///
/// [`SurfOfRevolution::max_analytic_domain`]:
///     crate::surface::surf_of_revolution::SurfOfRevolution::max_analytic_domain
pub fn cover_window(k: &Kernel, surface: &Surface, big: &Extent2d) -> Result<Extent2d> {
    let SurfaceKind::Torus(torus) = surface.kind() else {
        return Ok(*big);
    };
    let tube = torus.base().max_analytic_domain(k)?.v_interval();
    Ok(Extent2d::from_bounds(
        big.min().x,
        tube.min(),
        big.max().x,
        tube.max(),
    ))
}

/// The drop of `point` onto `surface` in `CoverCoincidentSurface`, searching `anal_domain`, the
/// surface's domain expanded for the cover. Not upstream (#23441): a cone, or a torus or
/// surface of revolution with a planar generator, inverts in closed form over its own sweep
/// and its generator's own span whatever domain it is asked to search, so a point of the same
/// surface past its face's part of the turn (a cone split into two faces along a generator, one
/// of them half a turn) would never drop, and two faces on one surface could never cover each
/// other. Those kinds invert unbounded ([`Surface::step_inversion_unbounded`]) and the answer
/// counts when it lies in `anal_domain`; every other kind, and every kind outside
/// `Caches::cover_across_sweeps`, drops as upstream.
pub fn cover_step_inversion_in<O: SolutionObject>(
    surface: &Surface,
    k: &Kernel,
    anal_domain: &Extent2d,
    point: Point3,
    tol: f64,
    uv_guess: Option<Point2>,
    context: &mut Option<(&mut dyn SurfaceSolveContext<O>, Option<O>)>,
) -> Result<(Point2, LocationType)> {
    // A plane's STEP inversion is affine and unbounded (no poles, no seams). Solving directly
    // over `anal_domain` matches `Plane::drop_point_fast` without testing the point against
    // the covering face's existing trim loops (points of the adjacent face being covered lie
    // outside those trims, which otherwise discarded `drop_point_fast` and fell through to an
    // untrimmed global NURBS solve that re-derived the same foot).
    if let SurfaceKind::Plane(plane) = surface.kind() {
        let scale = plane.uv_scale();
        if tol.is_finite()
            && tol >= 0.0
            && scale.x.is_finite()
            && scale.y.is_finite()
            && scale.x.abs() > EFF_ZERO
            && scale.y.abs() > EFF_ZERO
        {
            let raw_uv = plane.project_point_to_uv_domain(point);
            if raw_uv.x.is_finite() && raw_uv.y.is_finite() {
                let uv = anal_domain.clamp_point(raw_uv);
                let dist = plane.evaluate_point_fast(uv).distance(point);
                if uv.x.is_finite()
                    && uv.y.is_finite()
                    && dist.is_finite()
                    && anal_domain.contains_point(uv, 0.0)
                    && dist <= tol
                {
                    return Ok((uv, LocationType::Interior));
                }
            }
        }
    }
    if !k.caches.cover_across_sweeps.get() || !sweeps_in_closed_form(surface) {
        return step_inversion_in(surface, k, anal_domain, point, tol, uv_guess, context);
    }
    let (mut uv, location) = surface.step_inversion_unbounded(k, point, tol)?;
    // The sweep angle is answered in [0, 360). Of its turns within `anal_domain`, the one
    // nearest the guess keeps the walk continuous (a boundary at 360 degrees reached from
    // below stays at 360, not 0); without a guess, the one nearest the surface's own domain.
    let near = uv_guess.map_or_else(|| surface.step_uv_domain().u_interval().mid(), |g| g.x);
    for turn in [-360.0, 360.0] {
        let other = Point2::new(uv.x + turn, uv.y);
        if anal_domain.contains_point(other, 0.0)
            && ((other.x - near).abs() < (uv.x - near).abs()
                || !anal_domain.contains_point(uv, 0.0))
        {
            uv = other;
        }
    }
    if !anal_domain.contains_point(uv, 0.0) {
        return Err(SolidError::surface(
            "surface::surface::cover_step_inversion_in",
            SurfaceFailure::PointOutsideSweep,
        ));
    }
    Ok((uv, location))
}

/// `this->STEPInversion(..)` of `CoverCoincidentSurface`, under the caller's face
/// context when there is one.
fn step_inversion_in<O: SolutionObject>(
    surface: &Surface,
    k: &Kernel,
    anal_domain: &Extent2d,
    point: Point3,
    tol: f64,
    uv_guess: Option<Point2>,
    context: &mut Option<(&mut dyn SurfaceSolveContext<O>, Option<O>)>,
) -> Result<(Point2, LocationType)> {
    match context {
        Some((solve, handle)) => surface.step_inversion_with_context(
            k,
            anal_domain,
            point,
            tol,
            uv_guess,
            (&mut **solve, *handle),
        ),
        None => surface.step_inversion(k, anal_domain, point, tol, uv_guess),
    }
}
