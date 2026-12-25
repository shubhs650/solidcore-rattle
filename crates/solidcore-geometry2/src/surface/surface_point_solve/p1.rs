// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p1` has in this crate, besides all that the crates below have under this name.


use super::cell_index::{self, CellHit, CellIndex, Net};
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, vec_lin_comb_two_vectors};
use crate::geom::geom_utility::p2::{triangle_point_distance, ContinuityType};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::CPoint;

const OP_CPTS: &str = "surface::surface_point_solve::p1::control_point";

// ---- control-net helpers ------------------------------------------------------------------

/// The control point `(i, j)` of a net's `rows` (one per `u`), divided by its weight when
/// the net is rational.
pub fn control_point(
    rows: &[Vec<CPoint>],
    i: usize,
    j: usize,
    rational: bool,
) -> Result<Point3> {
    let c = rows
        .get(i)
        .and_then(|row| row.get(j))
        .ok_or(SolidError::invalid_input(
            OP_CPTS,
            "control point index past the net",
        ))?;
    let mut p = Point3::new(c.x, c.y, c.z);
    if rational {
        p /= c.w;
    }
    Ok(p)
}

/// The closest approach of `test_pt` to the two triangles of the control-net square
/// with lower corner `(i, j)` (`GetTrianglesDist`): the distance and the local `(u, v)`
/// of the closest point in the square (`[i j] [i+1 j] [i j+1]` and
/// `[i+1 j+1] [i j+1] [i+1 j]`).
///
/// `cpts` holds one row of control points per `u`.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a square past the net.
pub fn triangles_dist(
    test_pt: Point3,
    cpts: &[Vec<CPoint>],
    rational: bool,
    i: usize,
    j: usize,
) -> Result<(f64, f64, f64)> {
    // get the four corners of this 'square'.
    let pt00 = control_point(cpts, i, j, rational)?;
    let pt10 = control_point(cpts, i + 1, j, rational)?;
    let pt01 = control_point(cpts, i, j + 1, rational)?;
    let pt11 = control_point(cpts, i + 1, j + 1, rational)?;

    let d1 = triangle_point_distance(pt00, pt10, pt01, test_pt)?;
    let d2 = triangle_point_distance(pt11, pt01, pt10, test_pt)?;

    if d1.distance <= d2.distance {
        Ok((d1.distance, d1.u, d1.v))
    } else {
        Ok((d2.distance, 1.0 - d2.u, 1.0 - d2.v))
    }
}

/// Whether the control net is well behaved around control point `(ii, jj)`, so that
/// the control-net triangle guess cannot be fooled (`WellBehavedControlNet`): no sharp
/// turn in u or v (cosine below `-0.61`), no coincident interior points, and the u and
/// v legs neither too acute nor too oblique (cosine within `±0.8`).
///
/// `_test_pt` is not used (as upstream).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a point past the net.
pub fn well_behaved_control_net(
    _test_pt: Point3,
    cpts: &[Vec<CPoint>],
    rational: bool,
    ii: usize,
    jj: usize,
    num_u: usize,
    num_v: usize,
) -> Result<bool> {
    // Method: check for sharp angles.  Check u- and v-directions.
    const COSINE_LIMIT0: f64 = -0.61; // about 127.6 degrees
                                      // For the u-v angle: arbitrary guess to limit how often `return TRUE` occurs.
    const COSINE_LIMIT1: f64 = -0.80; // about 143.1 degrees

    // Get the mid point.
    let pt1 = control_point(cpts, ii, jj, rational)?;

    // First check in u-direction.
    if ii > 0 && ii < num_u.wrapping_sub(1) {
        let pt0 = control_point(cpts, ii - 1, jj, rational)?;
        let pt2 = control_point(cpts, ii + 1, jj, rational)?;

        let vec1 = pt1 - pt0;
        let vec2 = pt2 - pt1;

        let len1 = vec1.length();
        let len2 = vec2.length();

        if len1 < EFF_ZERO || len2 < EFF_ZERO {
            // Coincident control points: ok only on the low or high end of v.
            return Ok(jj == 0 || jj >= num_v.wrapping_sub(1));
        }

        let cosine = vec1.dot(vec2) / (len1 * len2);
        if cosine < COSINE_LIMIT0 {
            return Ok(false);
        }
    }

    // Repeat check in v-direction.
    if jj > 0 && jj < num_v.wrapping_sub(1) {
        let pt0 = control_point(cpts, ii, jj - 1, rational)?;
        let pt2 = control_point(cpts, ii, jj + 1, rational)?;

        let vec1 = pt1 - pt0;
        let vec2 = pt2 - pt1;

        let len1 = vec1.length();
        let len2 = vec2.length();

        if len1 < EFF_ZERO || len2 < EFF_ZERO {
            // Coincident control points: ok only on the low or high end of u.
            return Ok(ii == 0 || ii >= num_u.wrapping_sub(1));
        }

        let cosine = vec1.dot(vec2) / (len1 * len2);
        if cosine < COSINE_LIMIT0 {
            return Ok(false);
        }
    }

    // Check angle between U and V directions
    if ii < num_u.wrapping_sub(1) && jj < num_v.wrapping_sub(1) {
        let pt0 = control_point(cpts, ii + 1, jj, rational)?;
        let pt2 = control_point(cpts, ii, jj + 1, rational)?;

        let vec1 = pt0 - pt1;
        let vec2 = pt2 - pt1;

        let len1 = vec1.length();
        let len2 = vec2.length();

        if len1 < EFF_ZERO {
            // ok only on the low or high end of v.
            return Ok(jj == 0 || jj >= num_v.wrapping_sub(1));
        } else if len2 < EFF_ZERO {
            // ok only on the low or high end of u.
            return Ok(ii == 0 || ii >= num_u.wrapping_sub(1));
        }

        let cosine = vec1.dot(vec2) / (len1 * len2);
        if cosine < COSINE_LIMIT1 || cosine > -COSINE_LIMIT1 {
            return Ok(false);
        }
    }

    // No complaints.
    Ok(true)
}
