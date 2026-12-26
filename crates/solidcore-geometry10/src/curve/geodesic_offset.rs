// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::geodesic_offset` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::curve::geodesic_offset::*;
pub(crate) use ::solidcore_geometry7::curve::geodesic_offset::*;
pub(crate) use ::solidcore_geometry9::curve::geodesic_offset::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::SolidError;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;

/// `curve` over `interval` of its parameter offset `distance` along `surface` (over its parameter box `domain`) to `side`,
/// within `tolerance` where the measure allows (module notes).
///
/// # Errors
/// [`GeodesicError::Overrun`] for a geodesic leaving the surface's parameter box
/// ([`Overrun::Leaves`]) or ends that run back against the curve (the distance past its radius
/// of curvature on the surface, where the offset folds over itself: [`Overrun::Folds`]); else
/// [`GeodesicError::Kernel`]: `InvalidInput` for a distance or a tolerance not finite and
/// positive, a station whose foot is not found or where the surface is singular, a curve with no
/// tangent at a station, or a geodesic winding more than 2^20 times round a periodic surface;
/// `NotConverged` when a geodesic's end does not settle within [`MAX_STEPS`] steps; those of the
/// evaluations, the drops and the fit.
pub fn geodesic_offset(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    curve: &Curve,
    interval: &Extent1d,
    distance: f64,
    side: Side,
    tolerance: f64,
) -> Result<GeodesicOffset> {
    let shoot = Shoot::new(k, surface, domain, Some(curve), distance, side, tolerance)?;
    let ivl = *interval;
    if !(ivl.min().is_finite() && ivl.max().is_finite() && ivl.min() < ivl.max()) {
        return Err(invalid("an interval of the curve finite and increasing"));
    }
    fitted(
        k,
        |count| {
            let params = station_params(&ivl, count);
            let mut ends = Vec::new();
            let mut tangents = Vec::new();
            for &t in &params {
                let (end, tangent) = shoot.end_at(t)?;
                ends.push(end);
                tangents.push(tangent);
            }
            // Past the curve's radius of curvature on the surface the geodesics cross and the
            // ends run back against the curve's direction carried to them: the offset folds
            // over itself. (Each chord against the carried tangents at its own ends, in the
            // tangent planes there: on a curved surface the source's tangent can point anywhere
            // at the far end.)
            let back = ends
                .windows(2)
                .zip(tangents.windows(2))
                .any(|(e, t)| match (e, t) {
                    ([p, q], [a, b]) => {
                        let chord = *q - *p;
                        chord.dot(*a) < 0.0 || chord.dot(*b) < 0.0
                    }
                    _ => false,
                });
            if back {
                return Err(GeodesicError::Overrun(Overrun::Folds));
            }
            Ok((params, ends))
        },
        |t| Ok(shoot.end_at(t)?.0),
        tolerance,
    )
}

/// The farthest `offset` (what [`geodesic_offset`] made of `curve` over `interval` with these
/// arguments) lies from the ends of the geodesics shot at the quarter points of its spans
/// between stations: a second reading between the stations, either side of the middles
/// [`GeodesicOffset::worst`] reads, which a bulge of the fit away from the middles passes.
/// Measured, not proved.
///
/// # Errors
/// As [`geodesic_offset`]'s for one station.
#[allow(clippy::too_many_arguments)]
pub fn geodesic_offset_between(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    curve: &Curve,
    interval: &Extent1d,
    offset: &GeodesicOffset,
    distance: f64,
    side: Side,
    tolerance: f64,
) -> Result<f64> {
    let shoot = Shoot::new(k, surface, domain, Some(curve), distance, side, tolerance)?;
    let params = station_params(interval, offset.stations);
    gap_at_quarters(k, &offset.curve, &params, |t| Ok(shoot.end_at(t)?.0))
}

/// The farthest `fit` lies from `truth` at the quarter points of the spans between `params`.
pub fn gap_at_quarters(
    k: &Kernel,
    fit: &Curve,
    params: &[f64],
    mut truth: impl FnMut(f64) -> Result<Point3>,
) -> Result<f64> {
    let mut worst = 0.0_f64;
    for (a, b) in params.iter().zip(params.iter().skip(1)) {
        for f in [0.25, 0.75] {
            let t = a + f * (b - a);
            worst = worst.max(
                fit.evaluate_point(k, t)
                    .map_err(GeodesicError::Kernel)?
                    .distance(truth(t)?),
            );
        }
    }
    Ok(worst)
}

/// The cubic B-spline through the points `stations(count)` gives at its parameters, measured at
/// the middle of every span against `truth` there, the stations doubled from
/// [`FIRST_STATIONS`] while the worst is past `tolerance` (at most [`MAX_STATIONS`]): the one
/// fit [`geodesic_offset`] and [`geodesic_from`] make.
fn fitted(
    k: &Kernel,
    mut stations: impl FnMut(usize) -> Result<(Vec<f64>, Vec<Point3>)>,
    mut truth: impl FnMut(f64) -> Result<Point3>,
    tolerance: f64,
) -> Result<GeodesicOffset> {
    let mut count = FIRST_STATIONS;
    loop {
        let (params, points) = stations(count)?;
        let fit = Curve::from(
            BSplineCurve::create_interpolating_curve_with_params(
                ParamMethod::ChordLength,
                3,
                3,
                &points,
                &[],
                None,
                false,
                Some(&params),
            )
            .map_err(GeodesicError::Kernel)?,
        );
        let mut worst = 0.0_f64;
        for (a, b) in params.iter().zip(params.iter().skip(1)) {
            let mid = 0.5 * (a + b);
            worst = worst.max(
                fit.evaluate_point(k, mid)
                    .map_err(GeodesicError::Kernel)?
                    .distance(truth(mid)?),
            );
        }
        if worst <= tolerance || count >= MAX_STATIONS {
            return Ok(GeodesicOffset {
                curve: fit,
                worst,
                stations: count,
            });
        }
        count = (2 * count - 1).min(MAX_STATIONS);
    }
}

/// The end of the geodesic of length `distance` that leaves `curve` at its parameter `t` square
/// to it, to `side`, on `surface` (over its parameter box `domain`), and the curve's unit tangent
/// carried along the geodesic to that end: the point of `curve`'s offset along the surface at
/// `t` ([`geodesic_offset`]) and the offset's own direction there, each to the integration's
/// settling (a tenth of `tolerance`), not through the offset's fit.
///
/// # Errors
/// As [`geodesic_offset`]'s for one station.
#[allow(clippy::too_many_arguments)]
pub fn geodesic_end(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    curve: &Curve,
    t: f64,
    distance: f64,
    side: Side,
    tolerance: f64,
) -> Result<(Point3, Vec3)> {
    if !t.is_finite() {
        return Err(invalid("a parameter of the curve finite"));
    }
    Shoot::new(k, surface, domain, Some(curve), distance, side, tolerance)?.end_at(t)
}

/// The geodesic of length `length` that leaves `from` (its foot on `surface` over `domain`)
/// along `direction` (taken into the tangent plane there), as a cubic B-spline on its own arc
/// length from 0, up to where it first meets a side of the parameter box that is not a periodic
/// seam, if it does before `length` (the part on the surface: the curve's interval says how long
/// it is). Stations at even steps of that length, each the end of the geodesic of that length (as
/// [`geodesic_offset`] shoots them, settled to a tenth of `tolerance`), interpolated, the stations
/// doubled until the interpolant is within `tolerance` of the geodesic shot at every span's
/// middle (at most [`MAX_STATIONS`]; [`GeodesicOffset::worst`] says how near). On a plane a
/// straight line; on a cylinder a helix, its rulings and circles included.
///
/// Where it meets the box: the box's sides are among the knot lines a step is cut at, so the
/// geodesic is integrated up to the side and stops there, moving out across it; the length it
/// ran is settled as its end is (the step count doubled until two successive lengths lie within
/// a tenth of `tolerance`).
///
/// # Errors
/// `InvalidInput` for a length or a tolerance not finite and positive, a point with no foot, a
/// direction with no part along the surface or pointing out of the box from its side, or a
/// surface singular on the way; `NotConverged` where a station or the length does not settle;
/// those of the fit (each [`GeodesicError::Kernel`]); [`Overrun::Leaves`] for a station past the
/// side the geodesic stops at.
pub fn geodesic_from(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    from: Point3,
    direction: Vec3,
    length: f64,
    tolerance: f64,
) -> Result<GeodesicOffset> {
    let shoot = Shoot::new(k, surface, domain, None, length, Side::Left, tolerance)?;
    let foot = surface
        .drop_point::<NoObject>(k, from, domain, &DropPointOptions::default())
        .map_err(GeodesicError::Kernel)?;
    if !foot.success {
        return Err(invalid("a geodesic's start with no foot on the surface"));
    }
    let uv = foot.result_uv;
    let d = shoot.derivs(uv, (0.0, 0.0))?;
    let n =
        d.su.cross(d.sv)
            .unitize()
            .map_err(|_| invalid("a surface singular on the offset's way"))?;
    let along = (direction - n * direction.dot(n))
        .unitize()
        .map_err(|_| invalid("a geodesic's direction with no part along the surface"))?;
    let (a, b) = Shoot::parameter_direction(&d, along)?;
    let start = [uv.x, uv.y, a, b];
    // the point the geodesic reaches `s` along, settled; and the length it ran where it
    // stopped at a side of the box
    let at = |s: f64| -> Result<(Point3, Option<f64>)> {
        if s <= 0.0 {
            return Ok((d.p, None));
        }
        let mut steps = FIRST_STEPS;
        let (end, _, stopped) = shoot.integrate_over(start, steps, s)?;
        let mut last = (shoot.derivs(end, (0.0, 0.0))?.p, stopped);
        while steps < MAX_STEPS {
            steps *= 2;
            let (end, (a, b), stopped) = shoot.integrate_over(start, steps, s)?;
            let next = (shoot.derivs(end, (-a, -b))?.p, stopped);
            let same_stop = match (next.1, last.1) {
                (None, None) => true,
                (Some(x), Some(y)) => (x - y).abs() <= shoot.settle,
                _ => false,
            };
            if next.0.distance(last.0) <= shoot.settle && same_stop {
                return Ok(next);
            }
            last = next;
        }
        Err(GeodesicError::Kernel(SolidError::NotConverged {
            operation: OP,
            iterations: u32::try_from(MAX_STEPS).unwrap_or(u32::MAX),
        }))
    };
    // the length on the surface: all of it, or up to the side it meets. A geodesic stopping
    // short of half its length was integrated in steps longer than the part it ran (the last
    // one cut at the side in a single step): it is run again only twice as far as it got, until
    // it runs at least half the length asked (each run halves the length at least)
    let mut ask = length;
    let mut stopped = at(ask)?.1;
    let mut run = stopped.unwrap_or(ask);
    for _ in 0..EXIT_HALVINGS {
        if !(stopped.is_some() && run < 0.5 * ask) {
            break;
        }
        ask = 2.0 * run;
        stopped = at(ask)?.1;
        run = stopped.unwrap_or(ask);
    }
    // stopped at a side within the settling of its start (a geodesic that ran all its length,
    // however short, did not leave)
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
    if !(run > 0.0) || (stopped.is_some() && run <= shoot.settle) {
        return Err(invalid(
            "a geodesic leaving the parameter box at its start: it starts on a side moving out across it",
        ));
    }
    // a station short of the side by no more than the settling is on the geodesic to it
    let on = |s: f64| -> Result<Point3> {
        let (p, stopped) = at(s)?;
        if stopped.is_some_and(|ran| s - ran > shoot.settle) {
            return Err(leaves());
        }
        Ok(p)
    };
    fitted(
        k,
        |count| {
            #[allow(clippy::cast_precision_loss)] // at most MAX_STATIONS
            let steps = (count - 1) as f64;
            #[allow(clippy::cast_precision_loss)] // at most MAX_STATIONS
            let params: Vec<f64> = (0..count).map(|i| run * (i as f64 / steps)).collect();
            let mut points = Vec::new();
            for &s in &params {
                points.push(on(s)?);
            }
            Ok((params, points))
        },
        &on,
        tolerance,
    )
}
