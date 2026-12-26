// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::nurbs::b_spline_surface::p1::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p1::*;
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

// ---- unported SmSurface methods ------------------------------------------------------

/// `SmSurface::EvaluateNormal(uv, TRUE, TRUE, normal)`.
fn evaluate_normal(k: &Kernel, srf: &BSplineSurface, uv: Point2) -> Result<Vec3> {
    crate::surface::surface::p7::base_evaluate_normal(
        k,
        srf,
        uv,
        crate::nurbs::knots::Side::Left,
        crate::nurbs::knots::Side::Left,
    )
}

/// Methods of [`BSplineSurface`] that need more than its own crate has.
pub trait BSplineSurfaceInGeometry8: Sized {
    fn calculate_bounding_box(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        req: &BoundingBoxRequest<'_>,
    ) -> Result<BoundingBoxes>;
    fn calculate_bounding_box_of(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        req: &BoundingBoxRequest<'_>,
        derived: Option<&crate::surface::surface::Surface>,
    ) -> Result<BoundingBoxes>;
}

impl BSplineSurfaceInGeometry8 for BSplineSurface {
    /// The bounding boxes asked for in `req` (`CalculateBoundingBox`): the axis aligned
    /// and pseudo boxes of the control net (always of the whole surface), and the polar
    /// box of the normals (sampled over `uv_domain` for "analytic" low degree surfaces,
    /// from the net otherwise). A basis guess replaces the computed box when it gives
    /// a smaller one.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`]: the polar box calls `SmSurface::EvaluateNormal` and
    /// the zone tolerance
    /// `SmSurface::GetFace`. `SM_ERR` without NURB (upstream crashes).
    fn calculate_bounding_box(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        req: &BoundingBoxRequest<'_>,
    ) -> Result<BoundingBoxes> {
        self.calculate_bounding_box_of(k, uv_domain, req, None)
    }

    /// [`BSplineSurface::calculate_bounding_box`] run for `derived`, the surface this
    /// B-spline is the base of (an `SmCone`, `SmSphere`, `SmTorus`, ... inheriting the
    /// override): its `IsKindOf` answers the analytic type test and its virtual
    /// `EvaluateNormal` gives the sampled normals. `None` is a plain B-spline.
    ///
    /// # Errors
    ///
    /// As [`BSplineSurface::calculate_bounding_box`], and those of `derived`'s normal
    /// evaluation.
    fn calculate_bounding_box_of(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        req: &BoundingBoxRequest<'_>,
        derived: Option<&crate::surface::surface::Surface>,
    ) -> Result<BoundingBoxes> {
        // the virtual IsKindOf and EvaluateNormal of `this`
        let kind_of = |t: i64| match derived {
            Some(d) => d.is_kind_of(t),
            None => self.is_kind_of(t),
        };
        let evaluate_normal = |k: &Kernel, _: &Self, uv: Point2| match derived {
            Some(d) => d.evaluate_normal(
                k,
                uv,
                crate::nurbs::knots::Side::Left,
                crate::nurbs::knots::Side::Left,
            ),
            None => evaluate_normal(k, self, uv),
        };

        // init output
        let mut normal_box = req.normal.then(Extent3d::new);
        let mut pseudo_box = req.pseudo.then(PseudoBox::new);
        let mut polar_box = req.polar.then(PolarBox::new);

        let polar_guess = req
            .polar_guess
            .filter(|g| g.state() != PolarBoxState::Uninitialized);

        // locals
        let mut trial_pseudo_box = PseudoBox::new();
        let mut trial_polar_box = PolarBox::new();
        let mut guess_basis: Option<Vec3> = None;

        // (GetNaturalUVDomain: only used by the SE'd interval test below)
        let _natural_uv_domain = self.natural_uv_domain();

        let u_degree = self.degree(SurfParamType::U);
        let v_degree = self.degree(SurfParamType::V);
        let u_knots = self.number_natural_knots(SurfParamType::U);
        let v_knots = self.number_natural_knots(SurfParamType::V);

        // check for analytic/non-analytic splines
        let mut planar = u_degree == 1 && u_knots <= 4 && v_degree == 1 && v_knots <= 4;
        let mut analytic = !((u_degree == 1 && u_knots > 4)
            || (u_degree == 2 && u_knots > 6)
            || (u_degree > 2)
            || (v_degree == 1 && v_knots > 4)
            || (v_degree == 2 && v_knots > 6)
            || (v_degree > 2)
            || (u_degree == 2 && v_degree == 2));

        // also check the derived type of the surface
        if kind_of(PLANE_TYPE)?
            || kind_of(CONE_TYPE)?
            || kind_of(SPHERE_TYPE)?
            || kind_of(TORUS_TYPE)?
        {
            analytic = true;
        }

        // locals
        let sur = self.nurb_or_err(OP_BBOX)?;
        let (n, m) = (sur.n(), sur.m());

        // Correction for poor approximation to 'plane' (status ignored)
        if planar {
            let flat = sur.is_flat_cheap(0.0001).is_ok_and(|f| f.flat);
            if !flat {
                planar = false;
            }
        }

        // (upstream: SE(SM_ERR_INVALID_INPUT) when uv_domain is not contained by the
        // natural domain - signalled only, not returned)

        // Compute the basis vectors of the PseudoBox using the control polygon
        if let Some(pb) = pseudo_box.as_mut() {
            let p00 = euclid_at(sur, 0, 0)?;
            let p10 = euclid_at(sur, n, 0)?;
            let p01 = euclid_at(sur, 0, m)?;
            let p11 = euclid_at(sur, n, m)?;

            let v1 = (p00 - p10) + (p01 - p11);
            let v2 = (p00 - p01) + (p10 - p11);
            let v1_ls = v1.length_squared();
            if v1_ls > EFF_ZERO_SQ {
                let [b1, b2, b3] = v1
                    .make_unit_ortho_vectors(Some(v2))
                    .unwrap_or([Vec3::UNDEF; 3]);
                *pb = PseudoBox::new(); // Initialize it
                                        // (SetBasis status ignored)
                let _ = pb.set_basis(b1, b2, b3);
            } else {
                *pb = PseudoBox::new(); // Initialize it
            }

            // when given a guess for the basis vectors
            if let Some(g) = req.pseudo_guess {
                trial_pseudo_box.init();
                let [g0, g1, g2] = *g.basis();
                let _ = trial_pseudo_box.set_basis(g0, g1, g2);
            }
        }

        // Compute polar bounding box really fast for analytics
        if let (Some(pol), true) = (polar_box.as_mut(), analytic) {
            const V_CNT: usize = 10;
            let mut norm = [Vec3::UNDEF; V_CNT];

            // get center normal
            norm[9] = evaluate_normal(k, self, uv_domain.evaluate(0.5, 0.5))?;

            if planar {
                pol.add_vector(norm[9], None);
                if polar_guess.is_some() {
                    trial_polar_box.add_vector(norm[9], None);
                }
            } else {
                // get corner normals
                norm[5] = evaluate_normal(k, self, uv_domain.evaluate(0.0, 0.0))?;
                norm[6] = evaluate_normal(k, self, uv_domain.evaluate(1.0, 0.0))?;
                norm[7] = evaluate_normal(k, self, uv_domain.evaluate(1.0, 1.0))?;
                norm[8] = evaluate_normal(k, self, uv_domain.evaluate(0.0, 1.0))?;

                // Build a central vector that can be used as a good PolarBox base vector
                norm[0] = if n <= 2 && m <= 2 {
                    (norm[5] + norm[6] + norm[7] + norm[8]) / 4.0
                } else {
                    norm[9]
                };

                // when we have a midPoint vector for the polar box
                if norm[0].length_squared() > EFF_ZERO_SQ {
                    // get mid side normals
                    norm[1] = evaluate_normal(k, self, uv_domain.evaluate(0.0, 0.5))?;
                    norm[2] = evaluate_normal(k, self, uv_domain.evaluate(1.0, 0.5))?;
                    norm[3] = evaluate_normal(k, self, uv_domain.evaluate(0.5, 0.0))?;
                    norm[4] = evaluate_normal(k, self, uv_domain.evaluate(0.5, 1.0))?;

                    // build the polar box by adding all the vectors
                    pol.reset();
                    for v in norm {
                        pol.add_vector(v, None);
                    }

                    if let Some(g) = polar_guess {
                        guess_basis = Some(polar_guess_basis(g));
                        trial_polar_box.reset();
                        for v in norm {
                            trial_polar_box.add_vector(v, guess_basis);
                        }
                    }
                }
            }
        }

        // Do a little work to try to get the polar box to be centered - use the
        // derivatives of the midpoints to establish the base line vector.
        if let (Some(pol), false) = (polar_box.as_mut(), analytic) {
            let n0 = evaluate_normal(k, self, uv_domain.evaluate(0.5, 0.5))?;
            pol.add_vector(n0, None);
            let n1 = evaluate_normal(k, self, uv_domain.evaluate(1.0, 0.5))?;
            pol.add_vector(n1, None);
            let n2 = evaluate_normal(k, self, uv_domain.evaluate(0.5, 1.0))?;
            pol.add_vector(n2, None);

            if let Some(g) = polar_guess {
                guess_basis = Some(polar_guess_basis(g));
                trial_polar_box.reset();
                trial_polar_box.add_vector(n0, guess_basis);
                trial_polar_box.add_vector(n1, guess_basis);
                trial_polar_box.add_vector(n2, guess_basis);
            }
        }

        // iter over the BSpline SurfaceNet ControlPoints
        let net_polar = polar_box.is_some() && !analytic;
        let (mut pol_memo, mut trial_memo) = (AddMemo::default(), AddMemo::default());
        if normal_box.is_some() || pseudo_box.is_some() || net_polar {
            for i in 0..=n {
                for j in 0..=m {
                    // get controlPoint[i][j]
                    let point = euclid_at(sur, i, j)?;

                    // add control points (or their differences) to requested bounding boxes
                    if let Some(nb) = normal_box.as_mut() {
                        if i == 0 && j == 0 {
                            *nb = Extent3d::from_points(point, point);
                        } else {
                            nb.add_point(point);
                        }
                    }
                    if let Some(pb) = pseudo_box.as_mut() {
                        pb.add_point(point);
                        if req.pseudo_guess.is_some() {
                            trial_pseudo_box.add_point(point);
                        }
                    }
                    if let (Some(pol), true) = (polar_box.as_mut(), net_polar) {
                        // get control net tangent vectors (not upstream: through the
                        // memo of each box's region, the same boxes bit for bit)
                        let mut add = |cross: Vec3, pol: &mut PolarBox| {
                            pol.add_vector_memo(cross, None, &mut pol_memo);
                            if polar_guess.is_some() {
                                trial_polar_box.add_vector_memo(
                                    cross,
                                    guess_basis,
                                    &mut trial_memo,
                                );
                            }
                        };
                        let dv0 = if j > 1 {
                            Some(point - euclid_at(sur, i, j - 1)?)
                        } else {
                            None
                        };
                        let dv1 = if j < m {
                            Some(euclid_at(sur, i, j + 1)? - point)
                        } else {
                            None
                        };
                        if i > 1 {
                            let du0 = point - euclid_at(sur, i - 1, j)?;
                            if let Some(dv0) = dv0 {
                                add(du0.cross(dv0), pol);
                            }
                            if let Some(dv1) = dv1 {
                                add(du0.cross(dv1), pol);
                            }
                        }
                        if i < n {
                            let du1 = euclid_at(sur, i + 1, j)? - point;
                            if let Some(dv0) = dv0 {
                                add(du1.cross(dv0), pol);
                            }
                            if let Some(dv1) = dv1 {
                                add(du1.cross(dv1), pol);
                            }
                        }
                    }
                }
            }

            // save the better Psuedo box
            if let (Some(pb), Some(_)) = (pseudo_box.as_mut(), req.pseudo_guess) {
                if trial_pseudo_box.volume() < pb.volume() - EFF_ZERO {
                    *pb = trial_pseudo_box;
                }
            }

            // save the better Polar box
            if let (Some(pol), true, Some(_)) = (polar_box.as_mut(), net_polar, polar_guess) {
                if trial_polar_box.polar_area() < pol.polar_area() - EFF_ZERO {
                    *pol = trial_polar_box;
                }
            }
        }

        // When asked, expand the normal box by the zone tolerance
        if req.expand_by_zone_tol {
            if let Some(nb) = normal_box.as_mut() {
                nb.expand_absolute(owner_zone_tolerance(req));
            }
            // When asked, expand the pPseudoBox box by the zone tolerance
            if let Some(pb) = pseudo_box.as_mut() {
                pb.expand_absolute(owner_zone_tolerance(req));
            }
        }

        Ok(BoundingBoxes {
            normal: normal_box,
            pseudo: pseudo_box,
            polar: polar_box,
        })
    }
}
