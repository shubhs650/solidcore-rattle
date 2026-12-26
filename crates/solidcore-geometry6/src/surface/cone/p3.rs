// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::cone::p3::*;
pub(crate) use ::solidcore_geometry5::surface::cone::p3::*;
use crate::methods::*;

use super::{Cone, ConeStepInversion};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::{BoundedLineOptions, CurveLocationType, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, line_closest_point, line_plane_intersect,
    parallelogram_cross_vectors, CircleCircle,
};
use crate::geom::geom_utility::p2::segment_segment_intersect;
use crate::geom::tol::{
    approx_tol3d, are_same_to_tol, contact_tol_3d, is_zero, within_contact_tol,
};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p3::bounded_scale;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BoundingBoxRequest, LocationType};
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::plane::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p2::{SurfaceIntersection, TsectCurveType, CONE_TYPE, CYLINDER_TYPE};
use crate::surface::surface::{Surface, SurfaceKind};

/// The explicitly typed other surface, retaining analytic virtual dispatch.
#[derive(Clone, Copy)]
pub enum IntersectTarget<'a> {
    /// Another cone or cylinder; cylinders have a different upstream type code.
    Cone(&'a Cone),
    /// A plane.
    Plane(&'a Plane),
    /// A general surface of revolution.
    Revolution(&'a SurfOfRevolution),
    /// A sphere.
    Sphere(&'a Sphere),
    /// A surface of extrusion.
    Extrusion(&'a SurfOfExtrusion),
    /// A surface already represented by the shared enum.
    Surface(&'a Surface),
}

pub fn add(out: &mut SurfaceIntersection, curve: Curve, kind: TsectCurveType) {
    out.curves_3d.push(curve);
    out.surface1_uv_curves.push(None);
    out.surface2_uv_curves.push(None);
    out.curve_types.push(kind);
    out.deviations.push(0.0);
}

pub fn append(out: &mut SurfaceIntersection, more: SurfaceIntersection) {
    out.curves_3d.extend(more.curves_3d);
    out.surface1_uv_curves.extend(more.surface1_uv_curves);
    out.surface2_uv_curves.extend(more.surface2_uv_curves);
    out.curve_types.extend(more.curve_types);
    out.deviations.extend(more.deviations);
}

pub fn angle_in_sweep(cone: &Cone, axis: Vec3, direction: Vec3, tol: f64) -> Result<bool> {
    let angle = axis.ccw_angle_between(cone.rev().position().x_axis(), direction)?;
    let sweep = cone.rev().step_uv_domain().u_interval();
    // Snap and compare against the raw start/end angles (`dStartAng`/`dEndAng`), as
    // upstream does; only the periodic mapping uses the normalised sweep
    // (`sSweepIvl`), so a reversed angle range matches the C++ (no curve).
    let start = cone.rev().start_angle_deg();
    let end = cone.rev().end_angle_deg();
    let mut deg = sweep
        .contains_periodic_value(angle * 180.0 / PI, 360.0, 0.0)
        .periodic_value;
    // A full turn contains every direction. Tolerant periodic containment can
    // retain an angle just outside the interval; the exact comparison below
    // must use its equivalent representative inside that full turn.
    if end - start >= 360.0 && (deg < start || deg > end) {
        deg = Extent1d::from_min_max(start, start + 360.0).periodic_wrap(deg);
    }
    if are_same_to_tol(deg, start, tol) {
        deg = start;
    } else if are_same_to_tol(deg, end, tol) {
        deg = end;
    }
    Ok(deg >= start && deg <= end)
}

/// What [`HeldGenerator::tangent_line`] reads a plane and a cone's wall from.
pub struct HeldGenerator<'a> {
    pub plane: &'a Plane,
    pub other_domain: &'a Extent2d,
    pub axis: Vec3,
    pub normal: Vec3,
    pub bottom: Point3,
    pub top: Point3,
    pub zone_tol: f64,
    pub tol: f64,
    pub ang_tol: f64,
}

impl HeldGenerator<'_> {
    /// The tangent line along which the plane holds a whole generator of `cone`, trimmed to
    /// the plane's domain, or `None`.
    ///
    /// A plane that holds a whole generator of the cone touches it along that generator: a
    /// tangent line, in closed form as the parallel cylinder's. Only the generator under the
    /// normal can lie in the plane: a plane holding a generator and the circle's tangent where
    /// it meets the rim is the tangent plane there, whose normal leans from the axis toward
    /// that generator.
    ///
    /// The plane holds the generator when both of its ends are on the plane; the plane's
    /// distance is affine along the generator, so it is then on the plane between them too.
    /// Within a face's zone tolerance that is a contact, as for the cylinder (WR-510). A bare
    /// surface keeps the cylinder's upstream test. The plane may stand off the cone by up to
    /// `tol`. Where it dips in by `e`, it does so by `e / c` within a cross-section, `c` being
    /// the cosine of the plane's tilt from the axis. There it cuts a rim of radius at most `r`
    /// in a chord whose ends lie `sqrt(2 r e / c)` from the generator. The two crossings are
    /// one line only when that is within `tol`.
    pub fn tangent_line(&self, cone: &Cone) -> Result<Option<SurfaceIntersection>> {
        let Self {
            plane,
            other_domain,
            axis,
            normal,
            bottom,
            top,
            zone_tol,
            tol,
            ang_tol,
        } = *self;
        let plane_origin = plane.position().origin();
        let lean = normal - normal.dot(axis) * axis;
        let tilt = lean.length();
        if tilt <= EFF_ZERO {
            return Ok(None);
        }
        let lean = lean.unitize_or_z();
        let (bot_radius, top_radius) = (cone.bot_radius(), cone.top_radius());
        let reach = bot_radius.max(top_radius);
        for d in [lean, -lean] {
            let start = bottom + bot_radius * d;
            let end = top + top_radius * d;
            // How far `p` lies past the plane, away from the axis: above 0 where the
            // plane cuts into the cone at that end.
            let side = d.dot(normal).signum();
            let size = plane_origin
                .max_dimension()
                .max(bottom.max_dimension().max(top.max_dimension()) + reach);
            let held = |p: Point3| {
                let e = (p - plane_origin).dot(normal) * side;
                (zone_tol > 0.0 && within_contact_tol(e.abs(), zone_tol, size))
                    || (e <= 0.0 && -e <= tol)
                    || (e > 0.0 && 2.0 * reach * e / tilt <= tol * tol)
            };
            if held(start) && held(end) && angle_in_sweep(cone, axis, d, ang_tol)? {
                let mut out = SurfaceIntersection::default();
                add_plane_line(
                    &mut out,
                    plane,
                    other_domain,
                    start,
                    end,
                    tol,
                    TsectCurveType::Tangent,
                )?;
                return Ok(Some(out));
            }
        }
        Ok(None)
    }
}

pub fn add_plane_line(
    out: &mut SurfaceIntersection,
    plane: &Plane,
    domain: &Extent2d,
    start: Point3,
    end: Point3,
    tol: f64,
    kind: TsectCurveType,
) -> Result<()> {
    let (curve, found_interval) = plane.make_new_plane_line(domain, start, end, tol)?;
    if let Some(curve) = curve {
        add(
            out,
            curve,
            if found_interval {
                kind
            } else {
                TsectCurveType::Touching
            },
        );
    }
    Ok(())
}
