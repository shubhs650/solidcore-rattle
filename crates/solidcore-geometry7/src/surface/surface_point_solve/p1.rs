// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::p1::*;
pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::p1::*;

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
use crate::surface::surface::p7::chained;
use crate::surface::surface::{Surface, SurfaceKind};

// ---- SmSurfPtGlobalSolver -----------------------------------------------------------------

/// The global surface-point solver (`SmSurfPtGlobalSolver`): the problem data and the
/// lazily computed closure of the surface in u and v.
#[derive(Debug, Clone)]
pub struct SurfPtGlobalSolver<'s> {
    /// The problem data (the `SmSurfacePointSolver` base).
    pub base: SurfacePointSolver<'s>,
    /// `m_bClosedInU` (`None` = `UNSURE`).
    pub closed_in_u: Option<bool>,
    /// `m_bClosedInV` (`None` = `UNSURE`).
    pub closed_in_v: Option<bool>,
    /// Not upstream (#20438): the last [`Self::solve`] dropped its answer, a minimum
    /// beyond the target distance.
    pub dropped_beyond_target: bool,
}

impl<'s> SurfPtGlobalSolver<'s> {
    /// Use `net` only for control-polygon guesses in this solve. Its parameters must
    /// be the surface's parameters over the solve domain. The objective, derivatives,
    /// local solves and solution seam and closure tests still use the original
    /// surface (#18809).
    #[must_use]
    pub fn with_seed_net(mut self, net: &'s BSplineSurface) -> Self {
        self.base.b_spline = Some(net);
        self
    }

    /// Whether the last [`Self::solve`] dropped its answer because it was a minimum
    /// farther than the target distance by more than the tolerance (#20438). The
    /// solve's one candidate need not be the nearest point (#20483), so a caller that
    /// must honour the target asks the tree solve instead
    /// ([`Surface::global_point_solve_1`]).
    #[must_use]
    pub const fn dropped_beyond_target(&self) -> bool {
        self.dropped_beyond_target
    }

    /// Records whether the solve dropped a minimum beyond the target distance.
    pub fn set_dropped_beyond_target(&mut self, dropped: bool) {
        self.dropped_beyond_target = dropped;
    }

    /// A first guess from the control net (`FindPolygonTriangleGuess`): the UV of the
    /// closest point on any control-net triangle (the extreme control point for the
    /// directed operation), from the Greville abscissae of its square, clamped to
    /// the domain. `best_idx` is the caller's best control point, kept when no net
    /// point qualifies (upstream's in/out indices).
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a B-spline surface with a NURB; those of the Greville
    /// abscissae and the triangle distances.
    pub fn find_polygon_triangle_guess(
        &self,
        best_idx: (usize, usize),
    ) -> Result<PolygonTriangleGuess> {
        let b = &self.base;
        // We need a SmBSplineSurface to work with control points.
        let Some(bspl) = b.b_spline else {
            return Err(SolidError::surface(
                OP_TRI,
                SurfaceFailure::SolverSurfaceNotBSpline,
            ));
        };

        let (num_u, num_v, cpts) = bspl
            .control_rows()
            .map_err(|e| chained(OP_TRI, SurfaceFailure::NoControlPoints, e))?;
        let rational = bspl.is_rational();
        let net = Net {
            points: &cpts,
            u: num_u,
            v: num_v,
            rational,
        };
        let index = if num_u.saturating_mul(num_v) >= 256
            && cell_index::indexable(b.test_pt)
            && matches!(
                b.solver_op,
                SolverOperation::Minimize | SolverOperation::Normalize | SolverOperation::Intersect
            ) {
            bspl.nurb.cell_index(|| CellIndex::build(net))?
        } else {
            None
        };
        let (hit, shape) = match index {
            Some(index) => (index.nearest(net, b.test_pt, best_idx)?, index.shape),
            None => (
                scan_control_cells(net, b.test_pt, b.solver_op, b.dir_vec, best_idx)?,
                net.shape()?,
            ),
        };
        let (mut best_idx_u, mut best_idx_v) = hit.cell;
        let (best_local_u, best_local_v) = hit.local;
        // Have to check here for seams.
        let (iu, iv) =
            self.check_guess_for_seams_cpts(best_idx_u, best_idx_v, num_u, num_v, &cpts, rational)?;
        best_idx_u = iu;
        best_idx_v = iv;

        // Use the Greville abscissae for the control point indices, refined according to
        // the local triangle position.
        let local = if b.solver_op == SolverOperation::Signed3dDirectedMaximize {
            (0.0, 0.0)
        } else {
            (best_local_u, best_local_v)
        };
        let uv = cell_guess(bspl, (best_idx_u, best_idx_v), local, (num_u, num_v))?;

        Ok(PolygonTriangleGuess {
            uv: b.domain.clamp_point(uv),
            best_idx_u,
            best_idx_v,
            best_dist: hit.distance,
            ave_cpt_dist: shape.average_spacing,
            suspicious: shape.suspicious,
        })
    }

    /// A start in each local minimum of the control net's distance to the test point
    /// (#22991), placed in its cell as [`Self::find_polygon_triangle_guess`] places its one
    /// and clamped to the domain, nearest first ([`local_minimum_cells`]); on a large net,
    /// only in spans that may hold a point nearer than `within` ([`cells_within`]). On a
    /// tightly wound surface the nearest cell can lie on the next turn; the others are the
    /// turns' own. Empty without a B-spline net.
    pub fn net_minimum_guesses(&self, within: f64) -> Result<Vec<Point2>> {
        let b = &self.base;
        let Some(bspl) = b.b_spline else {
            return Ok(Vec::new());
        };
        let (num_u, num_v, cpts) = bspl
            .control_rows()
            .map_err(|e| chained(OP_TRI, SurfaceFailure::NoControlPoints, e))?;
        let net = Net {
            points: &cpts,
            u: num_u,
            v: num_v,
            rational: bspl.is_rational(),
        };
        let alive = cells_within(bspl, net, b.test_pt, within)?;
        let mut hits = local_minimum_cells(net, b.test_pt, alive.as_deref())?;
        hits.sort_by(|x, y| x.distance.total_cmp(&y.distance));
        hits.into_iter()
            .map(|hit| {
                Ok(b.domain
                    .clamp_point(cell_guess(bspl, hit.cell, hit.local, (num_u, num_v))?))
            })
            .collect()
    }

    /// Refines the guess of the closest control point `(best_idx_u, best_idx_v)` by
    /// dropping the test point to the four control-polygon legs around it
    /// (`RefineGuessPolygonLeg`): the Greville abscissae of the point, shifted
    /// linearly towards a neighbour by up to half a leg.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a B-spline surface with a NURB or for the directed operation;
    /// those of the Greville abscissae; [`SolidError::InvalidInput`] for indices past
    /// the net.
    pub fn refine_guess_polygon_leg(&self, best_idx_u: usize, best_idx_v: usize) -> Result<Point2> {
        let b = &self.base;
        // This requires an SmBSplineSurface.
        let Some(bspl) = b.b_spline else {
            return Err(SolidError::surface(
                OP_LEG,
                SurfaceFailure::SolverSurfaceNotBSpline,
            ));
        };

        // Also, this won't help in this case:
        if b.solver_op == SolverOperation::Signed3dDirectedMaximize {
            return Err(SolidError::surface(
                OP_LEG,
                SurfaceFailure::UnsupportedSolverOperation,
            ));
        }

        let (num_u, num_v, cpts) = bspl
            .control_rows()
            .map_err(|e| chained(OP_LEG, SurfaceFailure::NoControlPoints, e))?;
        let rational = bspl.is_rational();

        let best_pt = control_point(&cpts, best_idx_u, best_idx_v, rational)?;

        let mut uv = Point2::new(
            bspl.greville_abscissa(SurfParamType::U, best_idx_u)?,
            bspl.greville_abscissa(SurfParamType::V, best_idx_v)?,
        );

        let shift_to = |this_pt: Point3| -> f64 {
            let shift = line_closest_point(best_pt, this_pt - best_pt, b.test_pt);
            // (NaN stays NaN, as upstream's two tests)
            shift.clamp(0.0, 0.5)
        };

        // Drop to the two legs running in the u-direction.
        let mut down_shift = 0.0;
        let mut up_shift = 0.0;
        if best_idx_u > 0 {
            down_shift = shift_to(control_point(&cpts, best_idx_u - 1, best_idx_v, rational)?);
        }
        if best_idx_u < num_u - 1 {
            up_shift = shift_to(control_point(&cpts, best_idx_u + 1, best_idx_v, rational)?);
        }

        // If it dropped interior to either or both, shift the parameter.
        let mut shift = up_shift - down_shift;
        if shift.abs() > EFF_ZERO_SQRT {
            let other_prm = if shift > 0.0 {
                bspl.greville_abscissa(SurfParamType::U, best_idx_u + 1)?
            } else {
                shift = -shift; // make it positive.
                bspl.greville_abscissa(SurfParamType::U, best_idx_u.wrapping_sub(1))?
            };

            // Linearly interpolate
            uv.x = (1.0 - shift) * uv.x + shift * other_prm;
        }

        // Now repeat the whole thing for the v-direction.
        down_shift = 0.0;
        up_shift = 0.0;
        if best_idx_v > 0 {
            down_shift = shift_to(control_point(&cpts, best_idx_u, best_idx_v - 1, rational)?);
        }
        if best_idx_v < num_v - 1 {
            up_shift = shift_to(control_point(&cpts, best_idx_u, best_idx_v + 1, rational)?);
        }

        shift = up_shift - down_shift;
        if shift.abs() > EFF_ZERO_SQRT {
            let other_prm = if shift > 0.0 {
                bspl.greville_abscissa(SurfParamType::V, best_idx_v + 1)?
            } else {
                shift = -shift; // make it positive.
                bspl.greville_abscissa(SurfParamType::V, best_idx_v.wrapping_sub(1))?
            };

            // Linearly interpolate
            uv.y = (1.0 - shift) * uv.y + shift * other_prm;
        }

        Ok(uv)
    }

    /// On a seam of the control net, decides which end the best control point
    /// `(idx_u, idx_v)` is better at and may flip it across (`CheckGuessForSeams`,
    /// control point version): a direction with more than two points is a seam when
    /// its first and last points of the row coincide.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for indices past the net.
    pub fn check_guess_for_seams_cpts(
        &self,
        idx_u: usize,
        idx_v: usize,
        num_u: usize,
        num_v: usize,
        cpts: &[Vec<CPoint>],
        rational: bool,
    ) -> Result<(usize, usize)> {
        let mut idx_u = idx_u;
        let mut idx_v = idx_v;
        if idx_u > 0 && idx_u < num_u.wrapping_sub(1) && idx_v > 0 && idx_v < num_v.wrapping_sub(1)
        {
            return Ok((idx_u, idx_v)); // not on boundary.
        }
        let b = &self.base;
        let shift = |seam_pt: Point3, other_pt: Point3| -> f64 {
            if b.solver_op == SolverOperation::Signed3dDirectedMaximize {
                -b.dir_vec.dot(other_pt - seam_pt)
            } else {
                line_closest_point(seam_pt, other_pt - seam_pt, b.test_pt)
            }
        };

        // Check u-direction.
        if num_u > 2 && (idx_u == 0 || idx_u == num_u - 1) {
            // Check whether it's a seam.
            let seam_pt = control_point(cpts, 0, idx_v, rational)?;
            let other_pt = control_point(cpts, num_u - 1, idx_v, rational)?;

            if seam_pt.closer_than(EFF_ZERO, other_pt) {
                let down_shift = shift(seam_pt, control_point(cpts, num_u - 2, idx_v, rational)?);
                let up_shift = shift(seam_pt, control_point(cpts, 1, idx_v, rational)?);

                // Lean towards the one that's positive.
                let diff = up_shift - down_shift;
                idx_u = if diff >= 0.0 { 0 } else { num_u - 1 };
            }
        }

        // Repeat for v-direction.
        if num_v > 2 && (idx_v == 0 || idx_v == num_v - 1) {
            // Check whether it's a seam.
            let seam_pt = control_point(cpts, idx_u, 0, rational)?;
            let other_pt = control_point(cpts, idx_u, num_v - 1, rational)?;

            if seam_pt.closer_than(EFF_ZERO, other_pt) {
                let down_shift = shift(seam_pt, control_point(cpts, idx_u, num_v - 2, rational)?);
                let up_shift = shift(seam_pt, control_point(cpts, idx_u, 1, rational)?);

                let diff = up_shift - down_shift;
                idx_v = if diff >= 0.0 { 0 } else { num_v - 1 };
            }
        }

        Ok((idx_u, idx_v))
    }

    /// The domain broken up along creases (`GetCreaseSubdomains`). Upstream switches
    /// the splitting off (`sbDoCreaseSubdomains = FALSE`): the list is the whole
    /// domain.
    ///
    /// # Errors
    ///
    /// Those of the knots (only with the splitting switched on).
    pub fn crease_subdomains(&self) -> Result<Vec<Extent2d>> {
        // Currently not used.
        const DO_CREASE_SUBDOMAINS: bool = false;

        let b = &self.base;
        let mut list = vec![b.domain];
        if !DO_CREASE_SUBDOMAINS {
            return Ok(list);
        }

        // This requires a B-Spline surface.
        let Some(bspl) = b.b_spline else {
            return Ok(list);
        };

        for dir in [SurfParamType::U, SurfParamType::V] {
            let domain = if dir == SurfParamType::U {
                b.domain.u_interval()
            } else {
                b.domain.v_interval()
            };
            let tol = -(domain.length() / 1000.0); // on-boundary means Outside.
            let (knots, mults) = bspl.knots(dir, None)?;
            let deg = bspl.degree(dir);
            // For each interior knot:
            let num_knots = mults.len();
            for ii in 1..num_knots.saturating_sub(1) {
                let (Some(&knot), Some(&mult)) = (knots.get(ii), mults.get(ii)) else {
                    continue;
                };
                if mult < deg || !domain.contains_value(knot, tol) {
                    continue;
                }
                // Split every subdomain that contains the knot into two pieces.
                let list_size = list.len();
                for jj in 0..list_size {
                    let Some(sub) = list.get(jj).copied() else {
                        continue;
                    };
                    let mut ivl = if dir == SurfParamType::U {
                        sub.u_interval()
                    } else {
                        sub.v_interval()
                    };
                    if !ivl.contains_value(knot, tol) {
                        continue;
                    }
                    let high_end = ivl.max();
                    let mut low = sub;
                    let _ = ivl.set_min_max(ivl.min(), knot);
                    set_interval(&mut low, dir, &ivl);
                    list.push(low);
                    let mut high = low;
                    let _ = ivl.set_min_max(knot, high_end);
                    set_interval(&mut high, dir, &ivl);
                    if let Some(slot) = list.get_mut(jj) {
                        *slot = high;
                    }
                }
            }
        }
        Ok(list)
    }
}
