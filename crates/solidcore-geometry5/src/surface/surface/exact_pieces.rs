// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::exact_pieces` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::exact_pieces::*;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_piece, partials_hull, NurbsCurve,
};
use crate::blend::fillet_section::interval::{cmax, cmin, Ivl};
use crate::blend::fillet_section::offset_box::{
    offset_crossed_knot_jumps, offset_partials_over_parts,
};
use crate::blend::fillet_section::series::{v_add, v_hull, v_scale, v_sub, V3, VZ};
use crate::blend::fillet_section::station::knot;
use crate::blend::fillet_section::station::span;
use crate::blend::fillet_section::station::Nurbs;
use crate::blend::fillet_section::station::Partials;
use crate::curve::ellipse::EllipseOptions;
use crate::error::blend::{BlendFailure, SectionProof};
use crate::error::nurbs::{BSplineFailure, NurbsFailure};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::ScaledZero as _;
use crate::math::{Point2, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::math::{NOW, NOZ};
use crate::surface::implicit::curve_lies_on;
use crate::surface::implicit::Implicit;
use crate::surface::surface::p4::NoObject;
use std::borrow::Cow;

pub enum LiftCurve {
    Line(LineEval),
    Nurbs {
        nc: NurbsCurve,
        dom: Extent1d,
        clamp_to_dom: bool,
        is_2d: bool,
        uv_min: Point2,
        uv_max: Point2,
    },
}

impl LiftCurve {

    pub fn push_cuts(&self, lo: f64, hi: f64, cuts: &mut Vec<f64>) {
        if let Self::Nurbs { nc, dom, .. } = self {
            for bnd in [dom.min(), dom.max()] {
                if bnd > lo && bnd < hi {
                    cuts.push(bnd);
                }
            }
            cuts.extend(nc.u.iter().copied().filter(|&t| t > lo && t < hi));
        }
    }

    pub fn uv_bounds(&self, lo: f64, hi: f64) -> Result<(Point2, Point2)> {
        let p_bounds = |p: V3<Ivl>| -> Result<(Point2, Point2)> {
            if !(p.x.lo.is_finite()
                && p.x.hi.is_finite()
                && p.y.lo.is_finite()
                && p.y.hi.is_finite())
            {
                return Err(lift_not_certified());
            }
            Ok((Point2::new(p.x.lo, p.y.lo), Point2::new(p.x.hi, p.y.hi)))
        };
        match self {
            Self::Line(le) => p_bounds(le.eval_point(Ivl::new(lo, hi))),
            Self::Nurbs {
                dom,
                clamp_to_dom,
                uv_min,
                uv_max,
                ..
            } => {
                if *clamp_to_dom || (lo >= dom.min() && hi <= dom.max()) {
                    Ok((*uv_min, *uv_max))
                } else {
                    let [p, _, _] = self.derivs(Ivl::new(lo, hi), 0)?;
                    p_bounds(p)
                }
            }
        }
    }

    pub fn derivs(&self, t: Ivl, order: usize) -> Result<[V3<Ivl>; 3]> {
        let missing =
            || SolidError::port_invariant(OP, "a curve's derivative over a part is missing");
        match self {
            Self::Line(le) => Ok([le.eval_point(t), le.d1, VZ]),
            Self::Nurbs {
                nc,
                dom,
                clamp_to_dom,
                is_2d,
                uv_min,
                uv_max,
            } => {
                let clamp_hull = |p: V3<Ivl>, in_hull: bool| -> V3<Ivl> {
                    if *is_2d {
                        if in_hull {
                            V3 {
                                x: clamp_ivl(p.x, uv_min.x, uv_max.x),
                                y: clamp_ivl(p.y, uv_min.y, uv_max.y),
                                z: IZ,
                            }
                        } else {
                            V3 {
                                x: p.x,
                                y: p.y,
                                z: IZ,
                            }
                        }
                    } else {
                        p
                    }
                };
                if *clamp_to_dom && (t.hi <= dom.min() || t.lo >= dom.max()) {
                    let bnd = if t.hi <= dom.min() {
                        dom.min()
                    } else {
                        dom.max()
                    };
                    let d = curve_derivs_over(nc, Ivl::from(bnd), 0, None)?;
                    let d0 = d.first().copied().ok_or_else(missing)?;
                    return Ok([clamp_hull(d0, true), VZ, VZ]);
                }
                let (tc, in_hull) = if *clamp_to_dom {
                    (clamp_ivl(t, dom.min(), dom.max()), true)
                } else {
                    (t, ivl_inside(t, dom.min(), dom.max()))
                };
                let d = curve_derivs_over(nc, tc, order, None)?;
                let d0 = d.first().copied().ok_or_else(missing)?;
                let d1 = if order >= 1 {
                    d.get(1).copied().ok_or_else(missing)?
                } else {
                    VZ
                };
                let d2 = if order >= 2 {
                    d.get(2).copied().ok_or_else(missing)?
                } else {
                    VZ
                };
                Ok([clamp_hull(d0, in_hull), d1, d2])
            }
        }
    }
}

pub enum LiftSurface {
    Plane {
        origin: V3<Ivl>,
        su: V3<Ivl>,
        sv: V3<Ivl>,
        step_dom: Extent2d,
        oob: bool,
    },
    Nurbs {
        net: Nurbs,
        dom: Extent2d,
        oob_mode: NurbsOobMode,
    },
    Offset {
        d: Ivl,
        base_net: Nurbs,
        base_dom: Extent2d,
        cfg: OffsetDomCfg,
        ext: Option<(Nurbs, Extent2d)>,
    },
}

pub fn lift_plane_surface(pl: &crate::surface::plane::Plane) -> Result<LiftSurface> {
    let o = pl.position().origin();
    let ax = pl.position().x_axis();
    let ay = pl.position().y_axis();
    let sc = pl.uv_scale();
    if !(o.x.is_finite()
        && o.y.is_finite()
        && o.z.is_finite()
        && ax.x.is_finite()
        && ax.y.is_finite()
        && ax.z.is_finite()
        && ay.x.is_finite()
        && ay.y.is_finite()
        && ay.z.is_finite()
        && sc.x.is_finite()
        && sc.y.is_finite())
    {
        return Err(SolidError::Unsupported {
            operation: OP,
            reason: "a plane surface with non-finite frame or scale",
        });
    }
    let sx = Ivl::from(sc.x);
    let sy = Ivl::from(sc.y);
    Ok(LiftSurface::Plane {
        origin: V3 {
            x: Ivl::from(o.x),
            y: Ivl::from(o.y),
            z: Ivl::from(o.z),
        },
        su: V3 {
            x: sx * Ivl::from(ax.x),
            y: sx * Ivl::from(ax.y),
            z: sx * Ivl::from(ax.z),
        },
        sv: V3 {
            x: sy * Ivl::from(ay.x),
            y: sy * Ivl::from(ay.y),
            z: sy * Ivl::from(ay.z),
        },
        step_dom: pl.step_uv_domain(),
        oob: pl.is_out_of_bounds_enabled(),
    })
}

impl LiftSurface {

    pub fn lift_part(&self, ev: &CurveSpanEval) -> Result<LiftPart> {
        match self {
            Self::Plane {
                origin,
                su,
                sv,
                step_dom,
                oob,
            } => Ok(eval_plane_part(*origin, *su, *sv, step_dom, *oob, ev)),
            Self::Nurbs { net, dom, oob_mode } => eval_nurbs_part(net, dom, *oob_mode, ev),
            Self::Offset {
                d,
                base_net,
                base_dom,
                cfg,
                ext,
            } => eval_offset_part(*d, base_net, base_dom, *cfg, ext.as_ref(), ev),
        }
    }
}
