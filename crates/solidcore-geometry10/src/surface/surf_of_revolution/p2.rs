// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::surf_of_revolution::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p2::*;
pub(crate) use ::solidcore_geometry9::surface::surf_of_revolution::p2::*;
use crate::methods::*;

use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_OUTSIDE_OF_DOMAIN};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{line_point_distance, StartPlanePoint};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::LocationType;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::surface::p1::SurfaceIntersectContext;
use crate::surface::surface::p2::Surface;
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;

use super::p1::{
    gen_adjust_step_interval, gen_base, gen_base_mut, gen_max_analytic_domain, gen_step_interval,
    not_b_spline, SurfOfRevolution, SweepIsoFn,
};
use super::p3::{intersect_revolved_into, revolved_contact_tol};

use crate::error::surface::SurfaceFailure;

/// Not upstream (solidcraft#28696): the stretch of an offset generator `curve` over
/// `domain` to keep where it meets the axis more than once (`crossings`, its
/// intersections with the axis). Those within `tol` of an end of the curve are where the
/// curve starts or ends on the axis (the offset of a smooth pole) and cut nothing; the
/// others cut the curve into stretches, each wholly on one side of the axis, its side
/// read at its middle along `x_axis` from `origin`. Where exactly one stretch lies on the
/// generatrix's side (positive radius), that stretch is kept: past a crossing the offset
/// sweeps a surface folded through the axis (the inward offset of a sharp pole meets the
/// axis short of it, `d / sin(a)` short for a cone of half angle `a`), as past the one
/// crossing above. `None` where nothing is cut: no crossing inside, a crossing that
/// runs along the axis (no point to cut at), or no or several stretches on the
/// generatrix's side, which one surface cannot keep.
///
/// # Errors
///
/// Those of the curve's evaluations and of the solutions' parameters.
fn generatrix_side_between_crossings<O>(
    k: &Kernel,
    curve: &Curve,
    domain: &Extent1d,
    crossings: &[Solution<O>],
    origin: Point3,
    x_axis: crate::geom::vector3d::Vec3,
    tol: f64,
) -> Result<Option<Extent1d>> {
    let ends = [
        curve.evaluate_point(k, domain.min())?,
        curve.evaluate_point(k, domain.max())?,
    ];
    let mut cuts = Vec::new();
    for crossing in crossings {
        if crossing.solution_type == SolutionType::RangeOfValues {
            return Ok(None);
        }
        let t = crossing.start.param(0)?;
        if !(t > domain.min() && t < domain.max()) {
            continue;
        }
        let at = curve.evaluate_point(k, t)?;
        if ends.iter().any(|end| end.distance(at) <= tol) {
            continue;
        }
        cuts.push(t);
    }
    if cuts.is_empty() {
        return Ok(None);
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let mut bounds = vec![domain.min()];
    bounds.extend(cuts);
    bounds.push(domain.max());
    let mut kept = None;
    for (&lo, &hi) in bounds.iter().zip(bounds.iter().skip(1)) {
        let middle = curve.evaluate_point(k, 0.5 * (lo + hi))?;
        if (middle - origin).dot(x_axis) > 0.0 {
            if kept.is_some() {
                return Ok(None);
            }
            kept = Some((lo, hi));
        }
    }
    let Some((min, max)) = kept else {
        return Ok(None);
    };
    let mut stretch = *domain;
    stretch.set_min_max(min, max)?;
    Ok(Some(stretch))
}

/// Methods of [`SurfOfRevolution`] that need more than its own crate has.
pub trait SurfOfRevolutionInGeometry10: Sized {
    fn create_offset_surface(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
        approx_tol_3d: f64,
    ) -> Result<Self>;
}

impl SurfOfRevolutionInGeometry10 for SurfOfRevolution {
    /// The offset surface at the signed distance `signed_offset_distance` (negative:
    /// opposite the surface normal) approximated within `approx_tol_3d`
    /// (`CreateOffsetSurface`): the generator is offset in its plane (lines and circles
    /// stay lines and circles), simplified, cut at its crossing of the axis (the larger
    /// part is kept) and swept by [`Self::make_nurb_with_sweep_params`] along the first
    /// non-degenerate sweep circle of the surface. The offset surface has the STEP
    /// domain of this one with the offset generator's STEP interval.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator; those of the directrices, the generator
    /// offset, the knot removal, the axis segment and the sweep;
    /// [`SolidError::Unported`] where the offset approximation is.
    fn create_offset_surface(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
        approx_tol_3d: f64,
    ) -> Result<Self> {
        // locals
        let input_nurb_domain = self.base.natural_uv_domain();
        let gen_curve_nurb_ivl = if self.swap_uv {
            input_nurb_domain.u_interval()
        } else {
            input_nurb_domain.v_interval()
        };

        // Get a nonDegenerate SweepCurve, to pass to MakeNurbWithSweepParams().
        let mut sweep_curve: Option<Curve> = None;
        let cnt: usize = 7;
        for ii in 0..cnt {
            let frac = if ii == 0 {
                0.0
            } else if ii == cnt - 1 {
                1.0
            } else {
                ii as f64 / (cnt - 1) as f64
            };
            let param = gen_curve_nurb_ivl.evaluate(frac);
            let dir = self.create_directrix_at_generator_param(k, param)?;
            if dir.radius > EFF_ZERO_SQRT {
                sweep_curve = Some(dir.directrix);
                break;
            }
        }

        // Offset the genCurve.

        // Get the offset normal vector.
        let offset_distance = signed_offset_distance.abs();
        let sign = if (self.swap_uv || signed_offset_distance < 0.0)
            && !(self.swap_uv && signed_offset_distance < 0.0)
        {
            -1.0
        } else {
            1.0
        };

        // Gen curve is in our (local) x-z plane, so the plane normal is our y axis.
        let plane_norm = (-self.position.y_axis()) * sign;

        // CreateSimpleOffset() preserves SmLines and SmCircles.
        let gen = self.gen()?;
        let tol = approx_tol_3d / 10.0;
        let mut off_curve = match gen.kind() {
            CurveKind::Line(l) => {
                Curve::from(l.create_simple_offset(plane_norm, offset_distance)?.0)
            }
            CurveKind::Ellipse(e) => {
                e.create_simple_offset(k, tol, plane_norm, offset_distance, false)?
                    .0
            }
            CurveKind::BSpline(_) | CurveKind::Hyperbola(_) | CurveKind::Parabola(_) => {
                Curve::from(
                    gen_base(gen)?
                        .create_simple_offset(k, tol, plane_norm, offset_distance, false)?
                        .0,
                )
            }
            _ => return Err(not_b_spline()),
        };

        // simplify the curve if possible
        let base = gen_base_mut(&mut off_curve).ok_or_else(not_b_spline)?;
        base.remove_extra_knots(approx_tol_3d / 10.0)?;

        // Trim the offset curve with the axis of rev to avoid self intersecting results
        let z_axis = self.position.z_axis();
        let mut domain = off_curve.natural_interval();
        let boxes = ignored(off_curve.calculate_bounding_box(
            k,
            &domain,
            BoundingBoxRequest {
                normal: true,
                ..BoundingBoxRequest::default()
            },
            true,
        ))?;
        let bbox = boxes.and_then(|b| b.normal).unwrap_or_default();
        let height = bbox.max_dimension() * 1.5; // multiply max dimension by some factor to be sure
        let origin = self.position.origin();
        // Not upstream (WR-343, tangency-labs/solidcore#973): the axis segment spans the
        // offset curve's whole extent along the axis, on both sides of the frame's origin
        // (upstream's runs from the origin along +z only and misses an offset crossing the
        // axis below it), and the part kept is the one on the generatrix's side (positive
        // radius).
        let (mut axial_min, mut axial_max) = (BIG_DOUBLE, -BIG_DOUBLE);
        for corner in bbox.corners() {
            let axial = (corner - origin).dot(z_axis);
            axial_min = axial_min.min(axial);
            axial_max = axial_max.max(axial);
        }
        let axis_start = origin + (axial_min - height) * z_axis;
        let axis_end = origin + (axial_max + height) * z_axis;
        let axis_line = Curve::from(Line::create_line_segment(3, axis_start, axis_end, None)?);
        let axis_ivl = axis_line.natural_interval();
        let opts = CurveIntersectOptions {
            handles: [Some(CurveHandle(domain)), Some(CurveHandle(axis_ivl))],
            ..CurveIntersectOptions::default()
        };
        let solutions = ignored(off_curve.global_curve_intersect::<CurveHandle>(
            k,
            &domain,
            &axis_line,
            &axis_ivl,
            approx_tol_3d,
            &opts,
        ))?;
        if let Some(sols) = solutions {
            if sols.len() == 1 {
                // if intersection is at endpoint, do not bother trimming
                let param = sols
                    .as_slice()
                    .first()
                    .map_or(Ok(0.0), |s| s.start.param(0))?;
                // (WR-343: at neither end; upstream's `||` trims unless the interval is a
                // point)
                if domain.min() != param && domain.max() != param {
                    // (WR-343) keep the part on the generatrix's side of the axis (positive
                    // radius along the frame's x axis); upstream keeps the longer part
                    let low_mid = off_curve.evaluate_point(k, 0.5 * (domain.min() + param))?;
                    let high_mid = off_curve.evaluate_point(k, 0.5 * (param + domain.max()))?;
                    let x_axis = self.position.x_axis();
                    let keep_high =
                        (high_mid - origin).dot(x_axis) > (low_mid - origin).dot(x_axis);
                    if keep_high {
                        let _ = domain.set_min(param);
                    } else {
                        let _ = domain.set_max(param);
                    }
                    // may snap the interval by tol to existing knots (status ignored)
                    ignore_status(off_curve.trim(k, &mut domain, TrimMode::Notify))?;
                }
            } else if let Some(kept) = generatrix_side_between_crossings(
                k,
                &off_curve,
                &domain,
                sols.as_slice(),
                origin,
                self.position.x_axis(),
                approx_tol_3d,
            )? {
                // (not upstream, solidcraft#28696) a generator from the axis back to the
                // axis (one face from nose to tip) has an offset that meets the axis at its
                // pole end and crosses it once more before the other; it is cut there too
                domain = kept;
                ignore_status(off_curve.trim(k, &mut domain, TrimMode::Notify))?;
            }
        }

        // The offset surface's V interval is the offset curve's STEP interval.
        let mut offset_surf_domain = self.anal_uv_domain;
        offset_surf_domain.set_v_interval(&gen_step_interval(&off_curve)?);

        // create the new offset surface of revolution
        let mut off_surf = Self::new(
            k,
            off_curve,
            self.position.origin(),
            self.position.x_axis(),
            self.position.y_axis(),
            offset_surf_domain,
            self.swap_uv,
        )?;

        // rebuild the underlying Nurb Surface - with current parameterization
        off_surf.make_nurb_with_sweep_params(k, sweep_curve.as_ref())?;
        Ok(off_surf)
    }
}
