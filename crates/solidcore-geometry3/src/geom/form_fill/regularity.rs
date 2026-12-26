// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::form_fill::regularity` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::form_fill::regularity::*;

use crate::eval::ray_spline::{reserved, Axis, Grid, MAX_CONTROLS};
use crate::eval::ray_tensor::{Control, Interval as I};
use crate::geom::expansion;
use crate::{Result, SolidError, Vec3};

/// Certify local regularity throughout a positive homogeneous tensor cap, including
/// consistent directed normals across every native knot seam. At the four original
/// chart corners alone an exactly zero normal is allowed; edge interiors must be regular.
///
/// Positional tolerances never exempt an unresolved corner neighbourhood. The
/// supplied coefficients themselves must describe a regular open chart.
///
/// Returns false when the chart is singular or its signs remain unresolved within
/// the fixed budget. Invalid inputs, allocations, and budget exhaustion return errors.
/// Controls vary fastest in U, and knots must be clamped without discontinuities.
pub fn certify(
    degree: [usize; 2],
    knots: [&[f64]; 2],
    size: [usize; 2],
    controls: &[[f64; 4]],
) -> Result<bool> {
    if size[0].checked_mul(size[1]) != Some(controls.len())
        || controls.len() > 16_384
        || controls
            .iter()
            .any(|p| p.iter().any(|x| !x.is_finite()) || p[3] <= 0.0)
    {
        return Err(bad("invalid regularity tensor"));
    }
    let mut work = MAX_WORK;
    let [ku, kv] = knots;
    let mut u = Axis::new(ku, size[0], &mut work).map_err(|_| bad("invalid regularity U space"))?;
    let mut v = Axis::new(kv, size[1], &mut work).map_err(|_| bad("invalid regularity V space"))?;
    if [u.degree(), v.degree()] != degree {
        return Err(bad("regularity tensor degree mismatch"));
    }
    let mut grid = Grid::new(size, controls.iter().map(|p| p.map(I::point)).collect())
        .map_err(|_| bad("invalid regularity control grid"))?;
    let du = u.domain().map_err(|_| bad("regularity U domain"))?;
    let dv = v.domain().map_err(|_| bad("regularity V domain"))?;
    let us = u
        .spans(&mut grid, 0, du, &mut work)
        .map_err(|_| bad("regularity U restriction"))?;
    let vs = v
        .spans(&mut grid, 1, dv, &mut work)
        .map_err(|_| bad("regularity V restriction"))?;
    let tile_count = us
        .len()
        .checked_mul(vs.len())
        .filter(|&n| n <= MAX_CONTROLS)
        .ok_or_else(|| bad("regularity native grid tile limit"))?;
    let coefficients_per_tile = 27usize
        .checked_mul(degree[0])
        .and_then(|n| n.checked_mul(degree[1]))
        .ok_or_else(|| bad("regularity retained coefficient overflow"))?;
    let retained = tile_count
        .checked_mul(coefficients_per_tile)
        .ok_or_else(|| bad("regularity retained coefficient overflow"))?;
    if retained > MAX_RETAINED_NORMAL_COEFFICIENTS {
        return Err(bad("regularity retained coefficient limit"));
    }
    let mut normals = reserved(tile_count).map_err(|_| bad("regularity tile allocation"))?;
    let exact_corner = |right: bool, top: bool| -> Result<Option<([I; 3], bool)>> {
        let [nu, nv] = size;
        let (i, j) = (if right { nu - 1 } else { 0 }, if top { nv - 1 } else { 0 });
        let iu = if right { i - 1 } else { i + 1 };
        let jv = if top { j - 1 } else { j + 1 };
        let c = *controls
            .get(i + nu * j)
            .ok_or_else(|| bad("regularity corner index"))?;
        let a = *controls
            .get(iu + nu * j)
            .ok_or_else(|| bad("regularity corner tangent"))?;
        let b = *controls
            .get(i + nu * jv)
            .ok_or_else(|| bad("regularity corner tangent"))?;
        // Restriction inserts only the existing interior knots. On each original
        // clamped end, the corner and its immediately adjacent controls remain
        // unchanged. For the native unit Bezier tile the reduced normal is
        // p*q*((W*a-Wa*c) cross (W*b-Wb*c))/W; inward end tangents need sign flips.
        Ok(corner_normal(c, a, b, degree, right != top))
    };
    let exact = [
        exact_corner(false, false)?,
        exact_corner(true, false)?,
        exact_corner(false, true)?,
        exact_corner(true, true)?,
    ];
    let zeros = exact.map(|corner| corner.is_some_and(|(_, zero)| zero));
    for (j, v) in vs.iter().enumerate() {
        for (i, u) in us.iter().enumerate() {
            let mut tile = filled((degree[0] + 1) * (degree[1] + 1), [I::ZERO; 4])?;
            grid.copy_span(
                [u.start, v.start],
                [degree[0] + 1, degree[1] + 1],
                &mut tile,
            )
            .map_err(|_| bad("regularity tile extraction"))?;
            if tile.iter().any(|p| p[3].lo <= 0.0) {
                return Ok(false);
            }
            let position = homogeneous(degree, &tile)?;
            let mut normal = reduced_normal(&position, &mut work)?;
            let allowed = [
                i == 0 && j == 0 && zeros[0],
                i + 1 == us.len() && j == 0 && zeros[1],
                i == 0 && j + 1 == vs.len() && zeros[2],
                i + 1 == us.len() && j + 1 == vs.len() && zeros[3],
            ];
            let original = [
                i == 0 && j == 0,
                i + 1 == us.len() && j == 0,
                i == 0 && j + 1 == vs.len(),
                i + 1 == us.len() && j + 1 == vs.len(),
            ];
            for (axis, component) in normal.iter_mut().enumerate() {
                let [p, q] = component.degree;
                for (((u, v), original), exact) in [(0, 0), (p, 0), (0, q), (p, q)]
                    .into_iter()
                    .zip(original)
                    .zip(exact)
                {
                    if let Some((bounds, _)) = exact.filter(|_| original) {
                        let coefficient = component
                            .values
                            .get_mut(u + (p + 1) * v)
                            .ok_or_else(|| bad("regularity exact corner coefficient"))?;
                        let bound = *bounds
                            .get(axis)
                            .ok_or_else(|| bad("regularity corner component"))?;
                        *coefficient = coefficient
                            .intersect(bound)
                            .ok_or_else(|| bad("regularity exact corner bounds disagree"))?;
                    }
                }
            }
            if !prove_normal(normal.clone(), allowed, original, Some(position), &mut work)? {
                return Ok(false);
            }
            normals.push(normal);
        }
    }
    for j in 0..vs.len() {
        for i in 0..us.len() {
            let a = normals
                .get(i + us.len() * j)
                .ok_or_else(|| bad("regularity seam tile"))?;
            if i + 1 < us.len()
                && !prove_seam(
                    a,
                    normals
                        .get(i + 1 + us.len() * j)
                        .ok_or_else(|| bad("regularity seam tile"))?,
                    0,
                    &mut work,
                )?
            {
                return Ok(false);
            }
            if j + 1 < vs.len()
                && !prove_seam(
                    a,
                    normals
                        .get(i + us.len() * (j + 1))
                        .ok_or_else(|| bad("regularity seam tile"))?,
                    1,
                    &mut work,
                )?
            {
                return Ok(false);
            }
        }
    }
    Ok(true)
}
