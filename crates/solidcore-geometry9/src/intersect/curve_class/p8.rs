// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p8` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::intersect::curve_class::p8::*;
pub(crate) use ::solidcore_geometry4::intersect::curve_class::p8::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p8::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p8::*;
use crate::methods::*;

use super::p1::EVAL_1ST;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::{
    are_parallel, are_perpendicular, eff_zero_param, xsect_tol_3d_from_zones, zone_tol_3d,
    SmallTopoType,
};
use crate::intersect::curve_class::{
    ClassificationInit, CurveClassification, FoundInterval, IntervalPosition, NO_INTERVAL,
};
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use crate::surface::surface::p1::zone_tol_3d as surface_zone;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::{Discontinuities3d, Volume};

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInGeometry9Part5<O: ClassObject + 'static>: Sized {
    fn intersect_natural_bounds(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        surface_handle: O,
    ) -> Result<()>;
    fn intersect_natural_uv_bounds(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        surface_handle: O,
    ) -> Result<()>;
    fn natural_bounds(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        handle: O,
        uv: bool,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> CurveClassificationInGeometry9Part5<O> for CurveClassification<O> {
    /// Intersect natural boundaries, forwarding UV curves to the UV algorithm.
    /// Errors from geometry, intersection and solution insertion propagate.
    fn intersect_natural_bounds(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        surface_handle: O,
    ) -> Result<()> {
        let uv = self.curve_geometry(geometry)?.dim() == 2;
        self.natural_bounds(k, geometry, surface, surface_handle, uv)
    }

    /// Intersect natural UV boundaries, forwarding 3D curves to the 3D algorithm.
    /// Errors from geometry, intersection and solution insertion propagate.
    fn intersect_natural_uv_bounds(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        surface_handle: O,
    ) -> Result<()> {
        let uv = self.curve_geometry(geometry)?.dim() != 3;
        self.natural_bounds(k, geometry, surface, surface_handle, uv)
    }

    fn natural_bounds(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        handle: O,
        uv: bool,
    ) -> Result<()> {
        let mut detached = surface.clone_for_evaluation()?;
        let _ = detached.set_owner(None);
        let surface = &detached;
        let curve = self.curve_geometry(geometry)?;
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let surf_tol = if uv {
            eff_zero_param()
        } else {
            surface_zone(k, surface)?
        };
        let tol = if uv {
            surf_tol
        } else {
            xsect_tol_3d_from_zones(k, surf_tol, self.src_zone_tol_3d())
        };
        let (boundaries, orients) = if uv {
            let corners = [
                domain.min(),
                Point2::new(domain.max().x, domain.min().y),
                domain.max(),
                Point2::new(domain.min().x, domain.max().y),
                domain.min(),
            ];
            let mut b = Vec::new();
            for (a, z) in corners.iter().zip(corners.iter().skip(1)) {
                b.push(Curve::from(Line::create_line_segment(
                    2,
                    Point3::new(a.x, a.y, 0.0),
                    Point3::new(z.x, z.y, 0.0),
                    None,
                )?));
            }
            (b, vec![OrientType::Same; 4])
        } else {
            let b = surface.create_natural_uv_trim_curves(k, &domain, SurfParamType::V, false)?;
            if b.curves_3d.len() != b.orients.len() {
                return Err(defect(
                    "the natural trim curves and their orientations differ in number, though \
                     they are made in pairs",
                ));
            }
            (b.curves_3d, b.orients)
        };
        let geometry = &WithTemporaries::curves(geometry, &boundaries);
        let mut solutions = Vec::new();
        let mut degenerate = Vec::new();
        for (ii, boundary) in boundaries.iter().enumerate() {
            let deg = !uv && boundary.is_degenerate(k, EFF_ZERO, None)?;
            degenerate.push(deg);
            let mut sols = if deg {
                Vec::new()
            } else {
                intersections(k, curve, &self.interval(), boundary, tol, uv)?
            };
            if !sols.is_empty() {
                insert_solutions(
                    k,
                    geometry,
                    self,
                    &mut sols,
                    ii,
                    ClassObjectKind::Curve,
                    tol,
                )?;
            }
            solutions.push(sols);
        }
        for (ii, ((boundary, sols), deg)) in boundaries
            .iter()
            .zip(&solutions)
            .zip(&degenerate)
            .enumerate()
        {
            if *deg {
                continue;
            }
            for sol in sols {
                if sol.solution_type != SolutionType::SingleValue {
                    continue;
                }
                let t = sol.start.parameters[0];
                let cpv = pv(k, curve, t)?;
                let mut bpv = pv(k, boundary, sol.start.parameters[1])?;
                if uv {
                    if are_parallel(bpv[1], cpv[1], None) {
                        continue;
                    }
                    let angle = Vec3::Z.ccw_angle_between(bpv[1], cpv[1])?;
                    self.classify_crossing(
                        k,
                        geometry,
                        t,
                        surf_tol,
                        tol,
                        angle > 0.0,
                        handle,
                        PointClassType::Surface,
                        false,
                    )?;
                } else {
                    let found = self.boundary_interval(k, geometry, t, surf_tol)?;
                    if !matches!(
                        found.position,
                        IntervalPosition::Start | IntervalPosition::End
                    ) || found.end_dist_3d > tol
                    {
                        continue;
                    }
                    let (next, prev) = self.neighbors(found.index, found.position);
                    if self.mid_class(next)? != PointClassType::Unknown
                        && self.mid_class(prev)? != PointClassType::Unknown
                    {
                        continue;
                    }
                    // Native uses the classification parameter here, not the boundary parameter.
                    let p = match ii {
                        0 => Point2::new(t, domain.min().y),
                        1 => Point2::new(domain.max().x, t),
                        2 => Point2::new(t, domain.max().y),
                        _ => Point2::new(domain.min().x, t),
                    };
                    let normal = surface.evaluate_normal(k, p, Side::Left, Side::Left)?;
                    if !are_perpendicular(cpv[1], normal, None) {
                        continue;
                    }
                    if orients.get(ii) == Some(&OrientType::Opposite) {
                        bpv[1] = -bpv[1];
                    }
                    if are_parallel(bpv[1], cpv[1], None) {
                        continue;
                    }
                    let angle = normal.ccw_angle_between(bpv[1], cpv[1])?;
                    self.set_crossing(
                        next,
                        prev,
                        angle > 0.0,
                        handle,
                        PointClassType::Surface,
                        true,
                    )?;
                }
            }
        }
        for i in 0..self.size() {
            let pc = self.at(i)?.mid.point_class();
            if pc != PointClassType::Unknown {
                if pc == PointClassType::Nothing {
                    self.at_mut(i)?
                        .mid
                        .set_class_object(PointClassType::Unknown, None);
                }
                continue;
            }
            let t = self.at(i)?.interval().evaluate(0.5);
            let cpv = pv(k, curve, t)?;
            if uv {
                let inside = domain.contains_point(Point2::new(cpv[0].x, cpv[0].y), 0.0);
                self.at_mut(i)?.mid.set_class_object(
                    if inside {
                        PointClassType::Surface
                    } else {
                        PointClassType::Unknown
                    },
                    if inside { Some(handle) } else { None },
                );
            } else if let Some(drop) = ignored(surface.drop_point::<BoundaryObject>(
                k,
                cpv[0],
                &domain,
                &DropPointOptions {
                    operation: SolverOperation::Normalize,
                    ..Default::default()
                },
            ))? {
                if drop.success && drop.gap < tol {
                    if let Some(normal) =
                        ignored(surface.evaluate_normal(k, drop.result_uv, Side::Left, Side::Left))?
                    {
                        if are_perpendicular(cpv[1], normal, None) {
                            self.at_mut(i)?
                                .mid
                                .set_class_object(PointClassType::Surface, Some(handle));
                        }
                    }
                }
            }
        }
        Ok(())
    }
}
