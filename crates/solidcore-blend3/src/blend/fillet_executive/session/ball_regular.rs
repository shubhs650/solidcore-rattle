// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::ball_regular` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::ball_regular::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

use std::borrow::Cow;
use std::cell::RefCell;
use std::collections::HashMap;

use crate::blend::fillet_exact::CollapsedBallZone;
use crate::blend::fillet_executive::session::SolverObject;
use crate::blend::fillet_solver::p1::{
    FilletSolver, FilletSolverOps, FilletSurfaceGeneratorType, SeamDomain,
};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::{edge, Brep, EdgeId};

/// Fast O(1) containment check verifying that rigidly transformed contacts `[rail1, rail2]`
/// lie inside the same extended UV domains [`ball_section_at`] solves on.
pub struct SymmetryDomains {
    pub checks: [FaceDomainCheck; 2],
}

impl SymmetryDomains {

    /// Whether both transformed rail contacts lie inside the solver's natural and extended
    /// domains (used for interior stations in `band_cuts`, guaranteeing no station triggers
    /// an unperformed in-place `OffsetSurface` extension).
    pub fn contains(&self, rails: [Point3; 2]) -> bool {
        self.checks
            .iter()
            .zip(rails)
            .all(|(check, pt)| match *check {
                FaceDomainCheck::Plane {
                    p_mid,
                    uv_mid,
                    du,
                    dv,
                    e,
                    f,
                    g,
                    inv_det,
                    domain,
                    natural_domain,
                } => {
                    let w = pt - p_mid;
                    let (wu, wv) = (w.dot(du), w.dot(dv));
                    let uv = Point2::new(
                        uv_mid.x + (g * wu - f * wv) * inv_det,
                        uv_mid.y + (e * wv - f * wu) * inv_det,
                    );
                    if !(uv.x.is_finite() && uv.y.is_finite()) {
                        return false;
                    }
                    let margin = crate::geom::certified::next_up(
                        crate::geom::certified::gamma(12) * (1.0 + uv.x.abs().max(uv.y.abs())),
                    );
                    margin.is_finite()
                        && domain.contains_point(uv, -margin)
                        && natural_domain.contains_point(uv, -margin)
                }
                FaceDomainCheck::CoaxialCone => true,
            })
    }

    /// Certifies over the ENTIRE edge interval `ivl` (with zero sampling) that both
    /// rigidly transformed rail contacts stay inside their extended UV domains.
    ///
    /// Uses `curve.piece_hull_points(ivl)` (certified convex-hull enclosure of `E(t)` over
    /// all `t in ivl`) together with the fact that for both `Translational` and `Rotational`
    /// symmetry, the map from edge point `p` to the planar rail contact `r(p)` is affine,
    /// and a plane's `(u, v)` coordinates are affine functions of `r(p)`. By convexity of
    /// the UV rectangle `domain`, proving every hull vertex (widened outward by its hull
    /// slack, circle radial tolerance, and Higham rounding) lies inside `domain` proves
    /// containment for every `t in ivl`.
    ///
    /// Returns `false` whenever the hull cannot be obtained or any widened vertex exits
    /// `domain`, so the caller falls through to the existing full validation loop.
    pub fn contains_curve_enclosure(
        &self,
        sym: SectionSymmetry,
        curve: &Curve,
        ivl: &Extent1d,
        p_mid: Point3,
        rails_mid: [Point3; 2],
    ) -> bool {
        use crate::geom::certified::{gamma, next_up};

        let Some(hull) = curve.piece_hull_points(ivl) else {
            return false;
        };
        if hull.is_empty() {
            return false;
        }
        for (check, rail_mid) in self.checks.iter().zip(rails_mid) {
            let FaceDomainCheck::Plane {
                p_mid: eval_p,
                uv_mid,
                du,
                dv,
                e,
                f,
                g,
                inv_det,
                domain,
                natural_domain,
            } = *check
            else {
                continue;
            };
            let au = (du * g - dv * f) * inv_det;
            let av = (dv * e - du * f) * inv_det;
            let au_l1 = au.x.abs() + au.y.abs() + au.z.abs();
            let av_l1 = av.x.abs() + av.y.abs() + av.z.abs();
            let au_l2 = au.length();
            let av_l2 = av.length();
            let eval_err = eval_p.distance(rail_mid);
            if !(au_l1.is_finite()
                && av_l1.is_finite()
                && au_l2.is_finite()
                && av_l2.is_finite()
                && eval_err.is_finite())
            {
                return false;
            }
            let dom_min = domain.min();
            let dom_max = domain.max();
            let nat_min = natural_domain.min();
            let nat_max = natural_domain.max();
            match sym {
                SectionSymmetry::Translational => {
                    for &(h_pt, slack) in &hull {
                        if !(h_pt.x.is_finite()
                            && h_pt.y.is_finite()
                            && h_pt.z.is_finite()
                            && slack.is_finite()
                            && slack >= 0.0)
                        {
                            return false;
                        }
                        let q = rail_mid + (h_pt - p_mid);
                        let w = q - eval_p;
                        let uv = Point2::new(uv_mid.x + w.dot(au), uv_mid.y + w.dot(av));
                        if !(uv.x.is_finite() && uv.y.is_finite()) {
                            return false;
                        }
                        let w_len = w.length();
                        let pos_scale = next_up(
                            1.0 + p_mid
                                .length()
                                .max(h_pt.length())
                                .max(rail_mid.length())
                                .max(w_len),
                        );
                        let mu = next_up(
                            next_up(au_l1 * slack)
                                + next_up(
                                    next_up(au_l2 * eval_err)
                                        + next_up(
                                            gamma(32)
                                                * next_up(
                                                    1.0 + uv.x.abs() + next_up(au_l2 * pos_scale),
                                                ),
                                        ),
                                ),
                        );
                        let mv = next_up(
                            next_up(av_l1 * slack)
                                + next_up(
                                    next_up(av_l2 * eval_err)
                                        + next_up(
                                            gamma(32)
                                                * next_up(
                                                    1.0 + uv.y.abs() + next_up(av_l2 * pos_scale),
                                                ),
                                        ),
                                ),
                        );
                        if !(mu.is_finite()
                            && mv.is_finite()
                            && uv.x - mu >= dom_min.x
                            && uv.x + mu <= dom_max.x
                            && uv.y - mv >= dom_min.y
                            && uv.y + mv <= dom_max.y
                            // Hull endpoints may lie on a face's natural boundary (e.g. a
                            // straight box edge running u in [0, L]), while every interior
                            // station stays strictly inside; any excursion past the natural
                            // boundary falls back so `point_on_plane_solve` extends the offset.
                            && uv.x + mu >= nat_min.x
                            && uv.x - mu <= nat_max.x
                            && uv.y + mv >= nat_min.y
                            && uv.y - mv <= nat_max.y)
                        {
                            return false;
                        }
                    }
                }
                SectionSymmetry::Rotational { center, axis } => {
                    let u0 = (p_mid - center) - axis * (p_mid - center).dot(axis);
                    let Some((r_edge, e0)) = u0.length_and_unit() else {
                        return false;
                    };
                    if !(r_edge.is_finite() && r_edge > EFF_ZERO) {
                        return false;
                    }
                    let e1 = axis.cross(e0);
                    let v0 = (rail_mid - center) - axis * (rail_mid - center).dot(axis);
                    let h_rail = (rail_mid - center).dot(axis);
                    let c_rail = center + axis * h_rail;
                    let lam = v0.dot(e0) / r_edge;
                    let mu_rot = v0.dot(e1) / r_edge;
                    let scale_ratio = next_up(v0.length() / r_edge);
                    // Bounds `|r_true(p) - T_aff(p)|` from the circle's enclosed radial error.
                    let radial_slack = next_up(scale_ratio * next_up(EFF_ZERO * (1.0 + r_edge)));
                    if !(lam.is_finite()
                        && mu_rot.is_finite()
                        && scale_ratio.is_finite()
                        && radial_slack.is_finite())
                    {
                        return false;
                    }
                    for &(h_pt, slack) in &hull {
                        if !(h_pt.x.is_finite()
                            && h_pt.y.is_finite()
                            && h_pt.z.is_finite()
                            && slack.is_finite()
                            && slack >= 0.0)
                        {
                            return false;
                        }
                        let up = (h_pt - center) - axis * (h_pt - center).dot(axis);
                        let q = c_rail + up * lam + axis.cross(up) * mu_rot;
                        let w = q - eval_p;
                        let uv = Point2::new(uv_mid.x + w.dot(au), uv_mid.y + w.dot(av));
                        if !(uv.x.is_finite() && uv.y.is_finite()) {
                            return false;
                        }
                        // `|delta_i|_2 <= sqrt(3) * slack < 1.75 * slack`, mapped by linear part
                        // with operator norm `<= scale_ratio`.
                        let pos_slack = next_up(
                            next_up(next_up(1.75 * scale_ratio) * slack)
                                + next_up(radial_slack + eval_err),
                        );
                        let pos_scale = next_up(
                            1.0 + h_pt
                                .length()
                                .max(center.length())
                                .max(q.length())
                                .max(w.length()),
                        );
                        let mu = next_up(
                            next_up(au_l2 * pos_slack)
                                + next_up(
                                    gamma(48)
                                        * next_up(
                                            1.0 + uv.x.abs()
                                                + next_up(
                                                    au_l2
                                                        * next_up(pos_scale * (1.0 + scale_ratio)),
                                                ),
                                        ),
                                ),
                        );
                        let mv = next_up(
                            next_up(av_l2 * pos_slack)
                                + next_up(
                                    gamma(48)
                                        * next_up(
                                            1.0 + uv.y.abs()
                                                + next_up(
                                                    av_l2
                                                        * next_up(pos_scale * (1.0 + scale_ratio)),
                                                ),
                                        ),
                                ),
                        );
                        if !(mu.is_finite()
                            && mv.is_finite()
                            && uv.x - mu >= dom_min.x
                            && uv.x + mu <= dom_max.x
                            && uv.y - mv >= dom_min.y
                            && uv.y + mv <= dom_max.y
                            // Hull endpoints may lie on a face's natural boundary (e.g. a
                            // straight box edge running u in [0, L]), while every interior
                            // station stays strictly inside; any excursion past the natural
                            // boundary falls back so `point_on_plane_solve` extends the offset.
                            && uv.x + mu >= nat_min.x
                            && uv.x - mu <= nat_max.x
                            && uv.y + mv >= nat_min.y
                            && uv.y - mv <= nat_max.y)
                        {
                            return false;
                        }
                    }
                }
            }
        }
        true
    }
}
