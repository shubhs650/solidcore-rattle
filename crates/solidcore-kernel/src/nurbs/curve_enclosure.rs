// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::curve_enclosure` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::nurbs::curve_enclosure::*;
pub use ::solidcore_geometry2::nurbs::curve_enclosure::*;
pub use ::solidcore_geometry3::nurbs::curve_enclosure::*;

use crate::blend::fillet_section::interval::{cmax, cmin, Ivl};
use crate::blend::fillet_section::series::{v_hull, GnScalar, V3, VZ};
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionLimit};
use crate::error::{Result, SolidError};
use crate::geom::nurbs_enclosure::{at1, pw_at, IZ};
use crate::nurbs::b_spline_curve::BSplineCurve;

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn ders_basis_into_and_derivs_over_cover_deg3_stack_and_heap_paths() {
        // Test degrees 1, 2, 3 (deg-3 stack), 5 (deg-8 stack), and 9 (heap fallback).
        for p in [1usize, 2, 3, 5, 9] {
            let n = p + 2;
            let mut u = vec![0.0; p + 1];
            u.push(0.5);
            u.extend(std::iter::repeat_n(1.0, p + 1));
            let k = span(&u, p, n, 0.25);
            let x = Ivl::from(0.25);
            let d = p.min(3);
            let flat = ders_basis_flat(&u, k, p, x, d);
            let mut heap_out = vec![IZ; (d + 1) * (p + 1)];
            ders_basis_into_heap(&u, k, p, x, d, &mut heap_out);
            assert_eq!(flat.data.len(), heap_out.len());
            for (a, b) in flat.data.iter().zip(&heap_out) {
                assert_eq!(a.lo.to_bits(), b.lo.to_bits(), "p={p}");
                assert_eq!(a.hi.to_bits(), b.hi.to_bits(), "p={p}");
            }
            // Partition of unity for 0th derivatives.
            let sum: Ivl = (0..=p).fold(IZ, |acc, j| acc + flat.at(0, j as isize));
            assert!(sum.lo <= 1.0 && 1.0 <= sum.hi, "p={p}, sum={sum:?}");

            // Check curve_derivs_over on a straight rational curve of degree `p`.
            let mut pw = Vec::new();
            for i in 0..n {
                let t = (i as f64) / ((n - 1) as f64);
                let w = if i % 2 == 1 { 1.25 } else { 1.0 };
                pw.extend_from_slice(&[t * w, 2.0 * t * w, -0.5 * t * w, w]);
            }
            let cn = NurbsCurve { p, n, u, pw };
            let ds = curve_derivs_over(&cn, Ivl::new(0.1, 0.4), d, None).unwrap();
            assert_eq!(ds.len(), d + 1);
            assert!(ds[0].x.is_finite() && ds[1].x.lo > 0.0);
            let centred = curve_derivs_over_centred(&cn, Ivl::new(0.1, 0.4), d, None).unwrap();
            assert_eq!(centred.len(), d + 1);
            assert!(centred[0].x.is_finite() && centred[1].x.lo > 0.0);
        }
    }
}
