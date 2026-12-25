// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::contact` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::interval::Ivl;
use crate::geom::axis2_placement::axes_are_orthonormal;
use crate::geom::extent1d::Extent1d;
use crate::geom::interval_vector::{cross, dot, norm, unit};
use crate::math::{Point3, Vec3};

/// Encloses `(point - origin) · axis` for a point known to within `error` per coordinate.
pub fn projection_of(point: Point3, error: f64, origin: Point3, axis: [Ivl; 3]) -> Ivl {
    let [x, y, z] = xyz(point);
    let [ox, oy, oz] = xyz(origin);
    let e = Ivl::new(-error, error);
    dot([x + e - ox, y + e - oy, z + e - oz], axis)
}

/// [`NativeSupport::project`] of a control hull, the same fold, or `None` as soon as a
/// prefix of its points proves the pair's gap within `reach` (`pair` places the hull's
/// projection in `(a, b)`, the gap being `a - b`).
///
/// Soundness of the early `None`: the whole hull's projection holds every prefix's, so
/// `a.lo - b.hi` only falls and `a.hi - b.lo` only rises as points are added, and the
/// rounded subtraction is monotone. The gap's ends are those differences moved outward
/// (`Ivl::sub`), so once a prefix has `a.lo - b.hi <= reach` and `a.hi - b.lo >= -reach`
/// (in floating point), the final gap has `lo <= reach` and `hi >= -reach`: its least
/// magnitude is at most `reach` (for `reach >= 0`) and the pair is not proved apart, the
/// answer the whole fold gives. A non-finite prefix makes the whole fold non-finite.
pub fn project_while_clear(
    hull: &[(Point3, f64)],
    origin: Point3,
    axis: [Ivl; 3],
    reach: f64,
    pair: impl Fn(Ivl) -> (Ivl, Ivl),
) -> Option<Ivl> {
    let mut points = hull.iter();
    let &(point, error) = points.next()?;
    let mut projected = projection_of(point, error, origin, axis);
    // a NaN or negative reach never stops early (a least magnitude is never below it)
    let stops = reach >= 0.0;
    let (mut low_within, mut high_within) = (false, false);
    for &(point, error) in points {
        if stops {
            let (a, b) = pair(projected);
            low_within |= a.lo - b.hi <= reach;
            high_within |= a.hi - b.lo >= -reach;
            if low_within && high_within {
                return None;
            }
        }
        projected = projected.hull(projection_of(point, error, origin, axis));
    }
    projected.is_finite().then_some(projected)
}

pub fn xyz(point: Point3) -> [Ivl; 3] {
    [Ivl::from(point.x), Ivl::from(point.y), Ivl::from(point.z)]
}
