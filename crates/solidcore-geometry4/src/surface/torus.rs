// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::torus` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use core::ops::Div;
use crate::curve::ellipse::EllipseOptions;
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{circle_from_3_points, point_project_to_plane};
use crate::geom::tol::are_same;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::nurbs_srf::copy_nurb_surface;
use crate::surface::surface::p1::convert_domain_from_nurbs_to_step_with;
use crate::surface::surface::p2::scale_step_angular_derivatives;
use crate::surface::surface::p2::TORUS_TYPE;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

pub const OP_NEW: &str = "surface::torus::Torus::new";
pub const OP_CANONICAL: &str = "surface::torus::Torus::create_canonical";
pub const OP_OFFSET: &str = "surface::torus::Torus::create_offset_surface";
pub const OP_CONVERT: &str = "surface::torus::Torus::convert_uv";
pub const OP_EVAL_STEP: &str = "surface::torus::Torus::evaluate_step";
pub const OP_REBUILD: &str = "surface::torus::Torus::rebuild_step_from_nurb_parameters";
pub const OP_TRANSFORM: &str = "surface::torus::Torus::transform";
pub const OP_NURB_TORUS: &str = "surface::torus::Torus::is_nurb_surface_torus";

/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
pub const ANALYTIC_TOL_SCALE: f64 = 100.0;

/// The torus's own data, captured for the iso curves the base class makes.
#[derive(Debug, Clone, Copy)]
pub struct Shape {
    pub major_radius: f64,
    pub minor_radius: f64,
    pub inside_out: bool,
}

/// What [`Torus::of_support`] reads off a form about a support's axis
/// (`Torus::conventions_on`).
#[derive(Debug, Clone, Copy)]
pub struct Conventions {
    /// The form's v is the sweep direction.
    pub swap_uv: bool,
    /// The tube runs against the frame.
    pub inside_out: bool,
    /// The first meridian's direction square to the axis.
    pub x: Vec3,
    /// The axis crossed with `x`.
    pub y: Vec3,
    /// The sweep's interval from `x`, in degrees.
    pub sweep: Extent1d,
}

/// `is >> value` of a double: stores the extracted value unless the stream's sentry
/// fails.
pub fn extract(s: &mut InputStream, slot: &mut f64) {
    if let Some(v) = s.extract_double() {
        *slot = v;
    }
}

/// `SmTorus::CreateIsoParametricCurve` of the surface of revolution `rev` of a torus
/// of `shape` (also called from the base class's rebuilds, where it is virtual).
/// The control points, Euclidean, of the form's first and last meridians: the columns of its
/// net at the sweep's two ends (the sweep is along u, or along v with `swap_uv`). A clamped
/// end's column is that boundary curve's own control polygon, and a meridian lies in a plane
/// through the axis, so every one of its control points has the meridian's angle about the
/// axis.
pub fn meridians(srf: &BSplineSurface, swap_uv: bool) -> Result<[Vec<Point3>; 2]> {
    let nurb = srf.gw_nurb().ok_or_else(|| {
        Failure::new(
            OP_NURB_TORUS,
            SurfaceFailure::Defect {
                why: "the meridians' form has no NURB, though every caller first extracts an \
                          iso curve from it or tests its degrees, which fail or return without one",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;
    let (n, m) = (nurb.n(), nurb.m());
    let column = |end: bool| -> Result<Vec<Point3>> {
        if swap_uv {
            let j = if end { m } else { 0 };
            (0..=n).map(|i| Ok(nurb.cpt(i, j)?.to_euclid())).collect()
        } else {
            let i = if end { n } else { 0 };
            (0..=m).map(|j| Ok(nurb.cpt(i, j)?.to_euclid())).collect()
        }
    };
    Ok([column(false)?, column(true)?])
}

/// The directions, about the axis, of the fitted first sweep row's ends (`is_arc`'s frame and
/// angles): [`sweep_frame`] reads only their sides from them.
pub fn fitted_sides(frame: &Axis2Placement, angles: Extent1d) -> [Vec3; 2] {
    let at = |deg: f64| {
        let a = deg * PI / 180.0;
        det::cos(a) * frame.x_axis() + det::sin(a) * frame.y_axis()
    };
    [at(angles.min()), at(angles.max())]
}

/// Not upstream (#3199): a recognised torus's x axis, y axis and sweep interval (degrees) from
/// its form's first and last meridians (`meridians`: their control points, exact data), about
/// the axis through `origin` along the unit `z`. A meridian lies in a plane through the axis,
/// so its control points share its angle on the side the tube's centre is on, and the
/// opposite angle past the axis (a spindle torus's tube crosses it); `sides` (the fitted
/// row's end directions, [`fitted_sides`]) says which side that is, and nothing else. Each
/// meridian's angle is read at its control point farthest from the axis on that side: x is
/// the first meridian's direction square to the axis (so the interval starts at 0), y `z x
/// x`, and the interval's end the last meridian's angle from x about z (`atan2` in that
/// frame), a closed sweep (within `SM_EFF_ZERO_SQRT` of 0) at 360, as `is_arc` maps its end.
/// `is_arc` fitted the first sweep row's circle through three samples, so on a short arc its
/// centre, and with it the x axis and the end angle, was off the axis by its conditioning
/// (1e-14 rad on #3185's grooves); the converter centres the sweep circle on the axis, so its
/// ends and its inside now agree to rounding. `None` when a meridian has no control point off
/// the axis on its side.
pub fn sweep_frame(
    origin: Point3,
    z: Vec3,
    sides: [Vec3; 2],
    [first, last]: [Vec<Point3>; 2],
) -> Option<(Vec3, Vec3, Extent1d)> {
    let radial = |p: &Point3| {
        let s = *p - origin;
        s - s.dot(z) * z
    };
    let farthest = |ps: &[Point3], side: Vec3| {
        ps.iter()
            .map(radial)
            .filter(|r| r.dot(side) > 0.0)
            .max_by(|a, b| a.length().total_cmp(&b.length()))
    };
    let [first_side, last_side] = sides;
    let x = farthest(&first, first_side)?.unitize().ok()?;
    let y = z.cross(x);
    let e = farthest(&last, last_side)?;
    let mut end_deg = det::atan2(e.dot(y), e.dot(x)) * 180.0 / PI;
    if end_deg.abs() < EFF_ZERO_SQRT {
        end_deg = 360.0;
    } else if end_deg < 0.0 {
        end_deg += 360.0;
    }
    Some((x, y, Extent1d::from_min_max(0.0, end_deg)))
}

/// Not upstream (WR-408, tangency-labs/solidcore#1112; the SolidCraft fork's
/// `sm_TorusGenCurveInterval`): the generating circle's analytic interval, in degrees,
/// from the NURB's first and last points, each given as `[x, vec]`: its circle's unit X
/// axis (from the torus axis out to the circle's centre) and the vector from that centre
/// to the point. Each angle is measured counter-clockwise from X toward the torus's
/// `z_axis` (about `x * z_axis`), as `EvaluateSTEP` measures V, over a whole turn; an
/// inside-out torus runs its NURB the other way round, so its last point starts the
/// interval. Angles within `zero_deg` of 0 snap to it, and the end is lifted a turn
/// when it is not above the start by `zero_deg`. Both callers pass `SM_EFF_ZERO_DEG`
/// (the rebuild, and [`Torus::is_nurb_surface_torus`] as of tangency-labs/smlib@40344bf,
/// #1471). Upstream measured both with the unsigned `AngleBetween`, which mirrors an
/// interval below the equator or past 180 degrees (-90..90 became 90..450, the inner
/// half of the tube).
///
/// # Errors
///
/// Those of `CCWAngleBetween`.
pub fn torus_gen_curve_interval(
    first: [Vec3; 2],
    last: [Vec3; 2],
    z_axis: Vec3,
    inside_out: bool,
    zero_deg: f64,
) -> Result<(f64, f64)> {
    let [x_first, vec_first] = first;
    let [x_last, vec_last] = last;
    let first_rad = x_first
        .cross(z_axis)
        .ccw_angle_between(x_first, vec_first)?;
    let last_rad = x_last.cross(z_axis).ccw_angle_between(x_last, vec_last)?;
    let first_deg = 180.0 * first_rad / PI;
    let last_deg = 180.0 * last_rad / PI;
    let (mut low, mut high) = if inside_out {
        (last_deg, first_deg)
    } else {
        (first_deg, last_deg)
    };
    if low.abs() < zero_deg {
        low = 0.0;
    }
    if high.abs() < zero_deg {
        high = 0.0;
    }
    // (not upstream, solidcore#3339's S0049/S0332) ends that are one point within
    // `zero_deg` close a whole turn exactly
    if (high - low).abs() < zero_deg {
        high = low;
    }
    if high < low + zero_deg {
        high += 360.0;
    }
    Ok((low, high))
}

/// Not upstream (the Dutchman stress corpus S0049 and S0332): the angle, in degrees, within
/// which a torus's generating circle's ends found from its NURB are one point. The ends
/// carry the rounding of their coordinates, `scaled_zero` (the recogniser's length zero,
/// grown with the points' size), which turns through `scaled_zero / minor` radians about a
/// tube of radius `minor`; at least `SM_EFF_ZERO_DEG`. A thin tube far from the origin (r
/// 0.05 mm at 1000 mm) has its closed ends ~1.6e-9 degrees apart: taken as not quite a turn,
/// the torus's tube interval ended short of its generator's and the check refused it
/// (`SmSurfOfRevolution` test #2, `SmTorus` test #2).
pub fn tube_ends_zero_deg(scaled_zero: f64, minor: f64) -> f64 {
    let turned = if minor > 0.0 {
        (scaled_zero / minor).to_degrees()
    } else {
        0.0
    };
    if turned.is_finite() {
        EFF_ZERO_DEG.max(turned)
    } else {
        EFF_ZERO_DEG
    }
}
