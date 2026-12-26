// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Natural-boundary and surface/volume discontinuity curve classifications.
//!
//! Upstream: `source/SMLib/src/SmCurveClass.cpp`, `source/SMLib/inc/SmCurveClass.h`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`CurveClassification::intersect_natural_bounds`] | `IntersectNaturalBounds` |
//! | [`CurveClassification::intersect_natural_uv_bounds`] | `IntersectNaturalUVBounds` |
//! | [`CurveClassification::intersect_uv_discontinuities`] | `IntersectUVDiscontinuties` |
//! | [`CurveClassification::intersect_3d_discontinuities`] | `Intersect3DDiscontinuties` (surface) |
//! | [`CurveClassification::intersect_volume_discontinuities`] | `Intersect3DDiscontinuities` (volume) |
//! | `intersect_volume_discontinuity_report` (private) | `Intersect3DDiscontinuities` (volume) report body |
//! | `insert_solutions` (private) | `sm_InsertSolutions` call adapter (part 5) |
//! | `plane_intersections` (private) | `SmSurface::GlobalCurveIntersect` call on a boundary plane |
//! | [`uv_discontinuity_intervals`] | the classification in `SmCrvOnSurf::GetKnots` |
//! | [`volume_discontinuity_intervals`] | the classification in `SmCrvInVolume::GetKnots` |
//! | [`FreeHandle`] | the stack classification's objects (a curve and its surface or volume) |
//!
//! Deviations: handles and caller-supplied geometry replace pointers; Kernel is explicit.
//! Temporary boundaries have local ownership; a detached surface copy replaces the
//! temporary native owner clearing. Debug-only drawing is
//! omitted. Ignored ordinary statuses use initialized results where available;
//! evaluation failures without defined outputs return errors, and Unported always propagates.
//! Empty knot lists/interval arrays return errors instead of native undefined
//! behaviour. The native unaligned volume discontinuity test reads the U direction three
//! times (WR-156); the port rejects `U`, `V` and `W` unaligned discontinuities with
//! `SM_ERR`.
//! Volume slots 4 and 5 share one 20-solution borrowed buffer natively (WR-155): slot
//! 5's final solutions overwrite slot 4's leading entries while slot 4 fits the buffer;
//! an overflowing slot 5 over a borrowed slot 4 returns an error (native buffer state
//! then depends on intermediate writes). Plane intersection keeps its ignored status but
//! an ordinary failure yields no solutions (native may keep partial output).
//! Temporary boundary curves/planes are named by [`ClassObject::temporary`] handles
//! (native stores the temporaries' pointers, dangling after return) and resolved by a
//! geometry wrapper for the rest of the call; a handle type without temporaries gets an
//! invalid-input error at its first insertion. Solutions passed to part 5 name the
//! classification curve for its curve (and analytic replacement) and the temporary for
//! the boundary (and its analytic replacement); collapsed ranges are copied back.
//! Curve-on-surface construction preserves concrete surface dispatch.
//! No input-driven recursion: dimension forwarding dispatches once through shared helpers.
pub(crate) use ::solidcore_geometry3::intersect::curve_class::p8::*;
pub(crate) use ::solidcore_geometry4::intersect::curve_class::p8::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p8::*;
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

/// `sm_InsertSolutions(this, sols, pTemporary, &tol)`: the solutions name the
/// classification curve and the temporary boundary `index` of `kind`; they are
/// updated in place as native (short ranges collapse to points).
pub fn insert_solutions<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    cc: &mut CurveClassification<O>,
    solutions: &mut [Solution<BoundaryObject>],
    index: usize,
    kind: ClassObjectKind,
    tol: f64,
) -> Result<()> {
    let target = O::temporary(index, kind).ok_or(SolidError::invalid_input(
        OP,
        "classification handle type cannot name temporary boundaries",
    ))?;
    let curve = cc.curve();
    let mut mapped: Vec<Solution<O>> = solutions
        .iter()
        .map(|s| Solution {
            solution_type: s.solution_type,
            num_variables: s.num_variables,
            start: s.start,
            end: s.end,
            num_objects: s.num_objects,
            objects: s.objects.map(|o| {
                o.and_then(|b| {
                    if b.0 == 0 || b.0 == 2 {
                        curve
                    } else {
                        Some(target)
                    }
                })
            }),
            nodes: s.nodes,
            contact: s.contact,
            unique: s.unique,
            shared_contact: s.shared_contact,
            limit_root: s.limit_root,
        })
        .collect();
    super::p5::insert_solutions(k, geometry, cc, &mut mapped, target, Some(tol))?;
    for (s, m) in solutions.iter_mut().zip(&mapped) {
        s.solution_type = m.solution_type;
        s.num_variables = m.num_variables;
        s.start = m.start;
        s.end = m.end;
    }
    Ok(())
}

/// `pBdryPlane->GlobalCurveIntersect(pBdryPlane->GetNaturalUVDomain(), *m_cpCurve,
/// m_cpCurve->GetNaturalInterval(), tol, sols)`: `[curve t, plane u, plane v]`.
fn plane_intersections(
    k: &Kernel,
    plane: &Surface,
    curve: &Curve,
    tol: f64,
) -> Result<Vec<Solution<BoundaryObject>>> {
    let natural = curve.natural_interval();
    Ok(plane
        .global_curve_intersect(
            k,
            [
                BoundaryObject::curve(0, natural),
                BoundaryObject::plane(plane.natural_uv_domain_with_nurb(k)?),
            ],
            &plane.natural_uv_domain_with_nurb(k)?,
            curve,
            &natural,
            tol,
        )?
        .as_slice()
        .to_vec())
}

pub fn pv(k: &Kernel, curve: &Curve, t: f64) -> Result<[Vec3; 2]> {
    let v = curve.evaluate(k, t, 1, true, true)?;
    match v.as_slice() {
        [p, d, ..] => Ok([*p, *d]),
        _ => Err(defect(EVAL_1ST)),
    }
}

fn iso_curve(k: &Kernel, surface: &Surface, line: Line) -> Result<Curve> {
    Ok(CrvOnSurf::new(k, line.into(), surface.clone_for_evaluation()?, None, 0)?.into())
}

pub fn intersections(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    boundary: &Curve,
    tol: f64,
    fast: bool,
) -> Result<Vec<Solution<BoundaryObject>>> {
    let this = BoundaryObject::curve(0, curve.natural_interval());
    let other = BoundaryObject::curve(1, boundary.natural_interval());
    if fast {
        if let CurveKind::Line(line) = boundary.kind() {
            let r =
                curve.intersect_with_line(k, interval, line, &boundary.natural_interval(), tol)?;
            if !r.needs_more_intersections {
                return Ok(r
                    .solutions
                    .into_iter()
                    .map(|s| Solution {
                        solution_type: s.solution_type,
                        num_variables: s.num_variables,
                        start: s.start,
                        end: s.end,
                        num_objects: s.num_objects,
                        objects: [Some(this), Some(other), None, None, None],
                        nodes: s.nodes,
                        contact: s.contact,
                        unique: s.unique,
                        shared_contact: s.shared_contact,
                        limit_root: s.limit_root,
                    })
                    .collect());
            }
        }
    }
    Ok(curve
        .global_curve_intersect(
            k,
            interval,
            boundary,
            &boundary.natural_interval(),
            tol,
            &CurveIntersectOptions {
                handles: [Some(this), Some(other)],
                analytic_handles: [
                    Some(BoundaryObject::curve(2, this.1)),
                    Some(BoundaryObject::curve(3, other.1)),
                ],
                ..Default::default()
            },
        )?
        .as_slice()
        .to_vec())
}

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInGeometry8Part8<O: ClassObject + 'static>: Sized {
    fn intersect_uv_discontinuities(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        surface_handle: O,
    ) -> Result<()>;
    fn intersect_3d_discontinuities(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        surface_handle: O,
    ) -> Result<()>;
    fn surface_discontinuities(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        handle: O,
        uv: bool,
    ) -> Result<()>;
    fn intersect_volume_discontinuities(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        volume: &Volume,
        handle: O,
        in_param_space: bool,
    ) -> Result<()>;
    fn intersect_volume_discontinuity_report(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        curve: &Curve,
        volume: &Volume,
        d: &Discontinuities3d,
        handle: O,
        in_param_space: bool,
    ) -> Result<()>;
    fn boundary_interval(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        t: f64,
        obj_tol: f64,
    ) -> Result<FoundInterval>;
    fn classify_crossing(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        t: f64,
        obj_tol: f64,
        tol: f64,
        enter: bool,
        handle: O,
        inside: PointClassType,
        preserve: bool,
    ) -> Result<bool>;
}

impl<O: ClassObject + 'static> CurveClassificationInGeometry8Part8<O> for CurveClassification<O> {
    /// Intersect UV knot lines, forwarding 3D curves to the surface's 3D algorithm.
    /// Missing geometry adapters and deeper insertion callees return `Unported`.
    fn intersect_uv_discontinuities(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        surface_handle: O,
    ) -> Result<()> {
        let uv = self.curve_geometry(geometry)?.dim() != 3;
        self.surface_discontinuities(k, geometry, surface, surface_handle, uv)
    }

    /// Intersect surface knot iso-curves, forwarding UV curves to the UV algorithm.
    /// Missing geometry adapters and deeper insertion callees return `Unported`.
    fn intersect_3d_discontinuities(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        surface: &Surface,
        surface_handle: O,
    ) -> Result<()> {
        let uv = self.curve_geometry(geometry)?.dim() == 2;
        self.surface_discontinuities(k, geometry, surface, surface_handle, uv)
    }

    fn surface_discontinuities(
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
        // Native ignores the status; absent output leads to invalid indexing below.
        let (u, u_error) = knots_or_error(surface.knots_with_nurb(k, SurfParamType::U, None))?;
        let (v, v_error) = knots_or_error(surface.knots_with_nurb(k, SurfParamType::V, None))?;
        let (umin, umax) = ends(&u, u_error.as_ref())?;
        let (vmin, vmax) = ends(&v, v_error.as_ref())?;
        let mut boundaries = Vec::new();
        let mut uv_lines = Vec::new();
        for &x in &u {
            uv_lines.push(Line::create_line_segment(
                2,
                Point3::new(x, vmin, 0.0),
                Point3::new(x, vmax, 0.0),
                None,
            )?);
        }
        for &y in &v {
            uv_lines.push(Line::create_line_segment(
                2,
                Point3::new(umin, y, 0.0),
                Point3::new(umax, y, 0.0),
                None,
            )?);
        }
        for line in &uv_lines {
            boundaries.push(if uv {
                line.clone().into()
            } else {
                iso_curve(k, surface, line.clone())?
            });
        }
        let geometry = &WithTemporaries::curves(geometry, &boundaries);
        let mut solutions: [Vec<Solution<BoundaryObject>>; 4] =
            core::array::from_fn(|_| Vec::new());
        for (ii, boundary) in boundaries.iter().enumerate() {
            let mut sols = intersections(k, curve, &self.interval(), boundary, tol, uv)?;
            let slot = if ii == 0 {
                Some(0)
            } else if ii == u.len() - 1 {
                Some(1)
            } else if ii == u.len() {
                Some(2)
            } else if ii == u.len() + v.len() - 1 {
                Some(3)
            } else {
                None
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
            if let Some(s) = slot {
                *solutions.get_mut(s).ok_or_else(|| defect(SOLUTION_SLOT))? = sols;
            }
        }
        let indices = [0, u.len() - 1, u.len(), u.len() + v.len() - 1];
        let mut classified = false;
        for (ii, (index, sols)) in indices.into_iter().zip(&solutions).enumerate() {
            let boundary = boundaries
                .get(index)
                .ok_or_else(|| defect(BOUNDARY_INDEX))?;
            for sol in sols {
                if sol.solution_type != SolutionType::SingleValue {
                    continue;
                }
                let t = sol.start.parameters[0];
                let bt = sol.start.parameters[1];
                let cpv = pv(k, curve, t)?;
                let bpv = pv(k, boundary, bt)?;
                let normal = if uv {
                    Vec3::Z
                } else {
                    let CurveKind::CrvOnSurf(iso) = boundary.kind() else {
                        return Err(defect(
                            "the boundary is not a curve on the surface, though off the uv \
                             space each boundary is made as the surface's iso curve",
                        ));
                    };
                    iso.evaluate_surface_normal(k, bt, true)?.normal
                };
                if are_parallel(bpv[1], cpv[1], None) {
                    continue;
                }
                let angle = normal.ccw_angle_between(bpv[1], cpv[1])?;
                let left = ii == 1 || ii == 2;
                classified |= self.classify_crossing(
                    k,
                    geometry,
                    t,
                    surf_tol,
                    tol,
                    (angle > 0.0 && left) || (angle < 0.0 && !left),
                    handle,
                    PointClassType::Surface,
                    false,
                )?;
            }
        }
        if !classified {
            let first = self.at(0)?;
            let t = first.interval().evaluate(0.5);
            let inside = if uv {
                let p = pv(k, curve, t)?[0];
                domain.contains_point(Point2::new(p.x, p.y), 0.0)
            } else {
                let guess = first
                    .start
                    .curve_object(geometry)?
                    .and_then(|c| match c.kind() {
                        CurveKind::CrvOnSurf(c) => Some(c),
                        _ => None,
                    })
                    .map(|c| c.evaluate_uv_point(k, first.start.t_param()))
                    .transpose()?;
                let drop = ignored(surface.drop_point::<BoundaryObject>(
                    k,
                    curve.evaluate_point(k, t)?,
                    &domain,
                    &DropPointOptions {
                        guess_uv: guess,
                        operation: SolverOperation::Normalize,
                        ..Default::default()
                    },
                ))?;
                drop.is_some_and(|d| d.success)
            };
            self.at_mut(0)?.mid.set_class_object(
                if inside {
                    PointClassType::Surface
                } else {
                    PointClassType::Nothing
                },
                if inside { Some(handle) } else { None },
            );
        }
        self.propagate()
    }

    /// Intersect volume discontinuity planes, using parameter or input space as requested.
    /// UV curves return `SM_ERR`; no-discontinuity volumes leave all intervals unchanged.
    /// `d.u.unaligned`, `d.v.unaligned` and `d.w.unaligned` each return `SM_ERR`
    /// (WR-156; upstream tests only `d.u.unaligned`).
    /// Plane intersections and part-5 insertion may return `Unported` from deeper callees.
    fn intersect_volume_discontinuities(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        volume: &Volume,
        handle: O,
        in_param_space: bool,
    ) -> Result<()> {
        let curve = self.curve_geometry(geometry)?;
        if curve.dim() == 2 {
            return Err(SolidError::intersect(
                OP,
                IntersectFailure::UvCurveAgainstVolume,
            ));
        }
        let mut d = Discontinuities3d::new();
        if !volume.has_discontinuities(k, Some(&mut d), false)? {
            return Ok(());
        }
        self.intersect_volume_discontinuity_report(
            k,
            geometry,
            curve,
            volume,
            &d,
            handle,
            in_param_space,
        )
    }

    /// Intersects `curve` with the discontinuity planes reported in `d` for `volume`
    /// (`SmCurveClassification::Intersect3DDiscontinuities(const SmVolume&, ...)` after
    /// `SmVolume::HasDiscontinuities` reports discontinuities).
    fn intersect_volume_discontinuity_report(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        curve: &Curve,
        volume: &Volume,
        d: &Discontinuities3d,
        handle: O,
        in_param_space: bool,
    ) -> Result<()> {
        let domain = volume.natural_param_domain()?;
        // WR-156: native tests m_bUnalignedU three times instead of U/V/W.
        if d.u.unaligned || d.v.unaligned || d.w.unaligned {
            return Err(SolidError::intersect(
                OP,
                IntersectFailure::UnalignedDiscontinuities,
            ));
        }
        let (umin, umax) = ends(&d.u.params, None)?;
        let (vmin, vmax) = ends(&d.v.params, None)?;
        let (wmin, wmax) = ends(&d.w.params, None)?;
        let tol = xsect_tol_3d_from_zones(
            k,
            zone_tol_3d(k, SmallTopoType::NormalSize),
            self.src_zone_tol_3d(),
        );
        let mut planes = Vec::new();
        for axis in 0..3 {
            let params = match axis {
                0 => &d.u.params,
                1 => &d.v.params,
                _ => &d.w.params,
            };
            for &value in params {
                let (mut origin, mut x, mut y, scale) = match axis {
                    0 => (
                        Point3::new(value, vmin, wmin),
                        Vec3::Y,
                        Vec3::Z,
                        Vec2::new(vmax - vmin, wmax - wmin),
                    ),
                    1 => (
                        Point3::new(umin, value, wmin),
                        Vec3::Z,
                        Vec3::X,
                        Vec2::new(wmax - wmin, umax - umin),
                    ),
                    _ => (
                        Point3::new(umin, vmin, value),
                        Vec3::X,
                        Vec3::Y,
                        Vec2::new(umax - umin, vmax - vmin),
                    ),
                };
                if !in_param_space {
                    x = ignored(volume.orient_vector(origin, x, [true; 3]))?.unwrap_or(x);
                    y = ignored(volume.orient_vector(origin, y, [true; 3]))?.unwrap_or(y);
                    origin = ignored(volume.orient_point(origin))?.unwrap_or(origin);
                }
                planes.push(Surface::from(Plane::new(
                    origin,
                    x,
                    y,
                    scale,
                    &Extent2d::from_points(Point2::new(0.0, 0.0), Point2::new(1.0, 1.0)),
                )));
            }
        }
        let nu = d.u.params.len();
        let nv = d.v.params.len();
        let nw = d.w.params.len();
        let geometry = &WithTemporaries::surfaces(geometry, &planes);
        let mut solutions: [Vec<Solution<BoundaryObject>>; 6] =
            core::array::from_fn(|_| Vec::new());
        for (i, plane) in planes.iter().enumerate() {
            // Native uses the curve's natural interval (not the classification interval).
            let mut sols = ignored(plane_intersections(k, plane, curve, tol))?.unwrap_or_default();
            let slot = if i == 0 {
                Some(0)
            } else if i == nu - 1 {
                Some(1)
            } else if i == nu {
                Some(2)
            } else if i == nu + nv - 1 {
                Some(3)
            } else if i == nu + nv {
                Some(4)
            } else if i == nu + nv + nw - 1 {
                Some(5)
            } else {
                None
            };
            if !sols.is_empty() {
                insert_solutions(
                    k,
                    geometry,
                    self,
                    &mut sols,
                    i,
                    ClassObjectKind::Surface,
                    tol,
                )?;
            }
            if let Some(s) = slot {
                if s == 5 {
                    // WR-155: slot 4 still borrows the shared buffer when it fits, so
                    // slot 5's (inserted) solutions overwrite its leading entries.
                    let shared = solutions.get_mut(4).ok_or_else(|| defect(SOLUTION_SLOT))?;
                    if !shared.is_empty() && shared.len() <= BORROWED_SOLUTIONS {
                        if sols.len() > BORROWED_SOLUTIONS {
                            return Err(SolidError::invalid_input(
                                OP,
                                "volume W-plane solutions overflow the native shared buffer",
                            ));
                        }
                        for (aliased, sol) in shared.iter_mut().zip(&sols) {
                            *aliased = *sol;
                        }
                    }
                }
                *solutions.get_mut(s).ok_or_else(|| defect(SOLUTION_SLOT))? = sols;
            }
        }
        let mut classified = false;
        if domain.is_bounded() {
            for (i, (index, sols)) in [0, nu - 1, nu, nu + nv - 1, nu + nv, nu + nv + nw - 1]
                .into_iter()
                .zip(&solutions)
                .enumerate()
            {
                let SurfaceKind::Plane(plane) = planes
                    .get(index)
                    .ok_or_else(|| defect(BOUNDARY_INDEX))?
                    .kind()
                else {
                    return Err(defect(
                        "the volume's boundary is not a plane, though each is made as a plane \
                         through a discontinuity",
                    ));
                };
                for sol in sols {
                    if sol.solution_type != SolutionType::SingleValue {
                        continue;
                    }
                    let t = sol.start.parameters[0];
                    let cpv = pv(k, curve, t)?;
                    let normal = plane.evaluate_normal();
                    if normal.is_perpendicular_to(cpv[1], 0.5) {
                        continue;
                    }
                    let dot = normal.dot(cpv[1]);
                    let inward = i == 0 || i == 2 || i == 4;
                    classified |= self.classify_crossing(
                        k,
                        geometry,
                        t,
                        zone_tol_3d(k, SmallTopoType::NormalSize),
                        tol,
                        (dot > 0.0 && inward) || (dot < 0.0 && !inward),
                        handle,
                        PointClassType::Volume,
                        false,
                    )?;
                }
            }
            if !classified {
                let p = curve.evaluate_point(k, self.at(0)?.interval().evaluate(0.5))?;
                let inside = domain.contains_point(p, 0.0);
                self.at_mut(0)?.mid.set_class_object(
                    if inside {
                        PointClassType::Volume
                    } else {
                        PointClassType::Nothing
                    },
                    if inside { Some(handle) } else { None },
                );
            }
        } else {
            self.at_mut(0)?
                .mid
                .set_class_object(PointClassType::Edge, Some(handle));
        }
        self.propagate()
    }

    fn boundary_interval(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        t: f64,
        obj_tol: f64,
    ) -> Result<FoundInterval> {
        let mut out = FoundInterval {
            index: NO_INTERVAL,
            end_dist_3d: 0.0,
            position: IntervalPosition::Outside,
        };
        // Native ignores this status and inspects the initialized classification.
        ignore_status(self.find_interval_inner(k, geometry, t, BIG_DOUBLE, obj_tol, &mut out))?;
        Ok(out)
    }

    fn classify_crossing(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        t: f64,
        obj_tol: f64,
        tol: f64,
        enter: bool,
        handle: O,
        inside: PointClassType,
        preserve: bool,
    ) -> Result<bool> {
        let found = self.boundary_interval(k, geometry, t, obj_tol)?;
        if !matches!(
            found.position,
            IntervalPosition::Start | IntervalPosition::End
        ) || found.end_dist_3d > tol
        {
            return Ok(false);
        }
        let (next, prev) = self.neighbors(found.index, found.position);
        self.set_crossing(next, prev, enter, handle, inside, preserve)?;
        Ok(true)
    }
}

/// The classification `SmCrvOnSurf::GetKnots` makes of its UV curve `uv_curve` over
/// `interval` (zone tolerance `tol`) on `surface`, cut at the surface's knot lines
/// (`SmCurveClassification(uv, ivl, NULL, tol, 0, NULL, FALSE, TRUE, surface)` then
/// `IntersectUVDiscontinuties`): the parameter range of every interval, in order.
///
/// # Errors
///
/// Those of [`CurveClassification::intersect_uv_discontinuities`]; the constructor's
/// status is ignored, as upstream.
pub fn uv_discontinuity_intervals(
    k: &Kernel,
    uv_curve: &Curve,
    interval: Extent1d,
    tol: f64,
    surface: &Surface,
) -> Result<Vec<Extent1d>> {
    let geometry = FreeGeometry {
        curve: uv_curve,
        target: FreeTarget::Surface(surface),
    };
    let mut cc = CurveClassification::with_curve(
        k,
        &ClassificationInit {
            curve: Some(FreeHandle::Curve),
            interval,
            uv_curve: None,
            src_zone_tol_3d: tol,
            opt_data_size: 0,
            is_curve_owned: false,
            is_curve_current: true,
            surface1: Some(FreeHandle::Target),
            surface2: None,
            uv_curve2: None,
            ti: None,
        },
    )?;
    cc.intersect_uv_discontinuities(k, &geometry, surface, FreeHandle::Target)?;
    Ok(interval_ranges(&cc))
}

/// The classification `SmCrvInVolume::GetKnots` makes of its base curve `curve` over
/// `interval` (zone tolerance `tol`) against `volume`'s discontinuity planes
/// (`SmCurveClassification(curve, ivl, NULL, tol)` then
/// `Intersect3DDiscontinuities(volume, in_param_space)`): the parameter range of every
/// interval, in order.
///
/// # Errors
///
/// Those of [`CurveClassification::intersect_volume_discontinuities`]; the
/// constructor's status is ignored, as upstream.
pub fn volume_discontinuity_intervals(
    k: &Kernel,
    curve: &Curve,
    interval: Extent1d,
    tol: f64,
    volume: &Volume,
    in_param_space: bool,
) -> Result<Vec<Extent1d>> {
    let geometry = FreeGeometry {
        curve,
        target: FreeTarget::Volume(volume),
    };
    let mut cc = CurveClassification::with_curve(
        k,
        &ClassificationInit {
            curve: Some(FreeHandle::Curve),
            interval,
            uv_curve: None,
            src_zone_tol_3d: tol,
            opt_data_size: 0,
            is_curve_owned: false,
            is_curve_current: true,
            surface1: None,
            surface2: None,
            uv_curve2: None,
            ti: None,
        },
    )?;
    cc.intersect_volume_discontinuities(k, &geometry, volume, FreeHandle::Target, in_param_space)?;
    Ok(interval_ranges(&cc))
}
