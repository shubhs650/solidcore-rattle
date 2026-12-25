// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::recognise` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::geom::matrix::Matrix;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::knots::Side;
use crate::surface::implicit::lies_on;
use crate::surface::implicit::plane_of_net;
use crate::surface::implicit::Implicit;
use crate::surface::implicit::SupportKind;

/// The analytic kind of an implicit surface.
pub fn kind_of(a: &Implicit) -> SupportKind {
    match a {
        Implicit::Plane { .. } => SupportKind::Plane,
        Implicit::Cone { tan_angle, .. } if *tan_angle == 0.0 => SupportKind::Cylinder,
        Implicit::Cone { .. } => SupportKind::Cone,
        Implicit::Sphere { .. } => SupportKind::Sphere,
        Implicit::Torus { .. } => SupportKind::Torus,
    }
}

/// The sample steps per direction the candidates are fitted to (a 13 x 13 grid).
pub const GRID: usize = 12;

/// The smallest screening tolerance, relative to the form's size: the samples of an exact form
/// lie on its shape to the rounding of evaluating the form (a few hundred ulps of its size),
/// and the fitted numbers are that close, far inside this.
pub const SCREEN_REL: f64 = 1e-9;

/// The largest multiple of the form's size a fitted number may be (#30527). A number past it
/// has an ulp of its own above the smallest screening tolerance (`SCREEN_REL * size`): the
/// rounding of the number alone then exceeds what a candidate must hold every sample to, so
/// it can hold them only through the cancellation of its equation, not geometry — a cubic
/// Bezier profile extruded and turned about an axis came back an exact torus of major radius
/// 1.4e17 and minor radius 6.1e18 on a 100 mm patch, and a loft wall a cylinder of radius
/// 1.6e19. A least-squares fit of such numbers is ill-conditioned: the meridian or normal
/// data is degenerate enough for the solution to run away, and the cancellation in the
/// implicit equation (which grows with the fourth power of a torus's radii) swallows the
/// residual. The limit is `2^52 * SCREEN_REL` (~4.5e6), rounded down to 1e6; a comparison
/// with it is false for NaN and infinite, which a run-away fit also produces.
pub const NUMBERS_REL: f64 = 1e6;

/// Whether every point of a grid of at least four samples per control point (and [`GRID`])
/// in each direction of `form` is within `tol` of `a`.
pub fn within(form: &BSplineSurface, a: &Implicit, tol: f64) -> Result<bool> {
    let steps = |dir| (4 * form.number_control_points(dir)).max(GRID);
    let (nu, nv) = (steps(SurfParamType::U), steps(SurfParamType::V));
    let d = form.natural_uv_domain();
    for i in 0..=nu {
        for j in 0..=nv {
            let p = form.evaluate_point(d.evaluate(ratio(i, nu), ratio(j, nv)))?;
            if !at_most(a.distance(p), tol) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Whether `x <= tol` (false for NaN).
pub fn at_most(x: f64, tol: f64) -> bool {
    matches!(
        x.partial_cmp(&tol),
        Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal)
    )
}

/// `i / n` as a double.
pub fn ratio(i: usize, n: usize) -> f64 {
    i as f64 / n as f64
}

/// `v[i]`, or NaN past its end (which no fit accepts).
pub fn at(v: &[f64], i: usize) -> f64 {
    v.get(i).copied().unwrap_or(f64::NAN)
}

/// The mean of `xs`; NaN for none.
pub fn mean(xs: impl Iterator<Item = f64>) -> f64 {
    let (sum, n) = xs.fold((0.0, 0usize), |(s, n), x| (s + x, n + 1));
    sum / ratio(n, 1)
}

/// The solution of the `n x n` normal equations `m x = rhs`; `None` where they are singular.
pub fn solve(n: usize, m: &[f64], rhs: &[f64]) -> Result<Option<Vec<f64>>> {
    let s = Matrix::from_row_major(n, n, m.to_vec())?;
    Ok(match s.solve_linear_system(rhs) {
        Ok(sol) if !sol.near_singular && sol.x.iter().all(|x| x.is_finite()) => Some(sol.x),
        _ => None,
    })
}
