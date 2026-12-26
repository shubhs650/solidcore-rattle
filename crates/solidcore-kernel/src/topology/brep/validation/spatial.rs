// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::spatial` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::topology::brep::validation::spatial::*;
pub use ::solidcore_brep1::topology::brep::validation::spatial::*;
use crate::geom::extent3d::Extent3d;
use crate::math::Point3;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    #[test]
    fn candidates_preserve_order_and_boundaries() {
        let points: Vec<_> = (0..1000)
            .map(|i| Point3::new(f64::from(i), 0.0, 0.0))
            .collect();
        let index = SpatialIndex::new(points.iter().copied().map(Extent3d::from_point).map(Some));
        for p in [Point3::new(500.0, 0.0, 0.0), Point3::new(500.5, 0.0, 0.0)] {
            for tol in [0.0, 0.5, 1.0, f64::NAN] {
                let expected: Vec<_> = points
                    .iter()
                    .enumerate()
                    .filter(|(_, q)| p.closer_than(tol, **q))
                    .map(|(i, _)| i)
                    .collect();
                let candidates = index.near_point(p, tol);
                assert!(expected.iter().all(|x| candidates.contains(x)));
                assert!(candidates.windows(2).all(|x| x[0] < x[1]));
            }
        }
    }
}

#[cfg(test)]
pub mod numeric_tests {
use crate::methods::*;

    use super::*;
    #[test]
    fn spatial_pruning_never_removes_a_native_closer_than_match() {
        let values = [
            0.0,
            f64::from_bits(1),
            1e-300,
            1e-7,
            1.0,
            f64::from_bits(1.0_f64.to_bits() + 1),
            1e100,
            1e300,
            f64::MAX,
            f64::INFINITY,
            f64::NAN,
        ];
        let points: Vec<_> = values
            .iter()
            .flat_map(|&v| [Point3::new(v, 0.0, 0.0), Point3::new(-v, v, v)])
            .collect();
        let index = SpatialIndex::new(points.iter().copied().map(Extent3d::from_point).map(Some));
        for &p in &points {
            for tolerance in values {
                let candidates = index.near_point(p, tolerance);
                for (i, &q) in points.iter().enumerate() {
                    if p.closer_than(tolerance, q) {
                        assert!(candidates.contains(&i), "p={p:?} q={q:?} tol={tolerance}");
                    }
                }
            }
        }
    }
}
