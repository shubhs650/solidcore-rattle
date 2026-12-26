// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::spline_seam` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::spline_seam::*;
pub use ::solidcore_geometry10::surface::spline_seam::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::crv_basic::Curve as Nurb1;
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::nurbs_srf::split_srf;
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surface::{Surface, SurfaceKind};

#[cfg(test)]
pub mod tests {
    #![allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )]

use crate::methods::*;
    use super::*;
    use crate::math::Point2;

    /// A closed cubic outline of four Bezier spans (C1 at its seam), extruded 1 along z.
    fn closed_extrusion() -> Surface {
        let pts = [
            (2.0, 0.0),
            (2.0, 1.0),
            (1.0, 2.0),
            (0.0, 2.0),
            (-1.0, 2.0),
            (-2.0, 1.0),
            (-2.0, 0.0),
            (-2.0, -1.0),
            (-1.0, -2.0),
            (0.0, -2.0),
            (1.0, -2.0),
            (2.0, -1.0),
            (2.0, 0.0),
        ];
        let rows: Vec<Vec<CPoint>> = pts
            .iter()
            .map(|&(x, y)| vec![CPoint::new(x, y, 0.0, NOW), CPoint::new(x, y, 1.0, NOW)])
            .collect();
        let u = vec![
            0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 3.0, 3.0, 3.0, 4.0, 4.0, 4.0, 4.0,
        ];
        let v = vec![0.0, 0.0, 1.0, 1.0];
        let net = Nurb::new(rows, 3, 1, u, v).unwrap();
        Surface::new(SurfaceKind::BSpline(BSplineSurface::from_nurb(net, false)))
    }

    #[test]
    fn a_closed_spline_surface_s_seam_moves_and_its_points_stay() {
        let k = Kernel::default();
        let s = closed_extrusion();
        let turned = spline_seam_at(&k, &s, 1.5, 1e-9).unwrap().expect("moved");
        let SurfaceKind::BSpline(t) = turned.kind() else {
            panic!("kind")
        };
        let knots = t.gw_nurb().unwrap().u_knots().to_vec();
        // over [1.5, 5.5]: the old domain from 1.5 on, then the period again up to 1.5
        assert_eq!(knots.first(), Some(&1.5));
        assert_eq!(knots.last(), Some(&5.5));
        for i in 0..=40 {
            let u = 1.5 + 4.0 * f64::from(i) / 40.0;
            let back = if u > 4.0 { u - 4.0 } else { u };
            for v in [0.0, 0.3, 1.0] {
                let a = turned.evaluate_point(&k, Point2::new(u, v)).unwrap();
                let b = s.evaluate_point(&k, Point2::new(back, v)).unwrap();
                assert!(a.distance(b) < 1e-12, "{u} {v}: {a:?} {b:?}");
            }
        }
        // closed at the new seam exactly
        let a = turned.evaluate_point(&k, Point2::new(1.5, 0.5)).unwrap();
        let b = turned.evaluate_point(&k, Point2::new(5.5, 0.5)).unwrap();
        assert_eq!(a, b);
    }

    #[test]
    fn a_seam_that_is_a_crease_or_open_is_not_moved() {
        let k = Kernel::default();
        let s = closed_extrusion();
        let SurfaceKind::BSpline(bs) = s.kind() else {
            panic!("kind")
        };
        let mut creased = bs.gw_nurb().unwrap().clone();
        // the leg after the seam turned: closed, not G1
        *creased.cpt_mut(1, 0).unwrap() = CPoint::new(3.0, 1.0, 0.0, NOW);
        *creased.cpt_mut(1, 1).unwrap() = CPoint::new(3.0, 1.0, 1.0, NOW);
        let c = Surface::new(SurfaceKind::BSpline(BSplineSurface::from_nurb(
            creased.clone(),
            false,
        )));
        assert!(spline_seam_at(&k, &c, 1.5, 1e-9).unwrap().is_none());
        let mut open = creased;
        *open.cpt_mut(0, 0).unwrap() = CPoint::new(2.0, -0.1, 0.0, NOW);
        let o = Surface::new(SurfaceKind::BSpline(BSplineSurface::from_nurb(open, false)));
        assert!(spline_seam_at(&k, &o, 1.5, 1e-9).unwrap().is_none());
        // at or past the ends
        assert!(spline_seam_at(&k, &s, 0.0, 1e-9).unwrap().is_none());
        assert!(spline_seam_at(&k, &s, 4.0, 1e-9).unwrap().is_none());
    }
}
