// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::curve_cusps` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep4::heal::curve_cusps::*;

use std::collections::BTreeSet;

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignored, Result};
use crate::geom::assert_array::{AssertArray, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::{are_same, ScaledZero};
use crate::geom::vector2d::Point2;
use crate::heal::stitch::bounds;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_PARAM, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p3::EdgeEnds;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::crv_fit::p1::approx_knots;
use crate::nurbs::crv_fit::within::refit_within;
use crate::nurbs::knots::KnotVector;
use crate::nurbs::math::{CPoint, NOW};
use crate::query::curve_surface_gap::{
    curve_face_gap_bound, point_face_gap_bound, trim_same_parameter_gap_bound_within,
};
use crate::surface::surface::Surface;
use crate::topology::brep::p1;
use crate::topology::brep::p9::{
    issue_curve_identity, make_vertex_split_edge_with_curve_identity, CurveIdentity,
};
use crate::topology::brep::validation::edge_ends;
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2};
use crate::topology::face::p2 as face2;
use crate::topology::{
    loopuse as lu1, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, VertexId,
};

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;

    #[test]
    fn clamp_bspline_interior_keeps_endpoints_and_bounds_non_rational_cpts() {
        let params: Vec<f64> = (0..=20).map(|i| f64::from(i) / 20.0).collect();
        let pts: Vec<Vec3> = params
            .iter()
            .map(|&t| {
                // Interior dip below u=0.0 that invites cubic overshoot near t=0.5.
                let dt = t - 0.5;
                let u = (dt * dt * 0.4 - 0.01).max(0.0);
                Vec3::new(u, t, 0.0)
            })
            .collect();
        let cand = fit_clamped_cubic(&pts, &params, [0.0, 1.0], 6, 2)
            .unwrap()
            .expect("clamped cubic fit");
        let clamp = UvClamp {
            u_bounds: Some([0.0, 1.0]),
            v_bounds: Some([0.0, 1.0]),
            surf_domain: Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0),
            closed_u: false,
            closed_v: false,
        };
        let clamped = clamp.clamp_bspline_interior(&cand).unwrap();
        assert!(clamp.control_points_within(&clamped));
        let p0 = clamped.evaluate_point(0.0).unwrap();
        let p1 = clamped.evaluate_point(1.0).unwrap();
        assert!((p0.y - 0.0).abs() < 1e-12);
        assert!((p1.y - 1.0).abs() < 1e-12);
    }

    #[test]
    fn reparam_and_g1_bridge_preserve_endpoints_and_tangents() {
        let k = Kernel::new(&crate::kernel::KernelOptions::default());
        let c0 = NlCurve::new(
            vec![
                CPoint::new(0.0, 0.0, 0.0, NOW),
                CPoint::new(0.0276, 0.0, 0.0, NOW),
                CPoint::new(0.05, 0.0224, 0.0, NOW),
                CPoint::new(0.05, 0.05, 0.0, NOW),
            ],
            3,
            vec![0.0, 0.0, 0.0, 0.0, 8e-5, 8e-5, 8e-5, 8e-5],
        )
        .unwrap();
        let curve = Curve::from(BSplineCurve::from_nurb(c0, 3, false));
        let old_ivl = Extent1d::from_min_max(0.0, 8e-5);
        let new_ivl = Extent1d::from_min_max(0.0, 1.0);
        let reparam = reparam_curve_to_edge_interval(&k, &curve, old_ivl, new_ivl)
            .unwrap()
            .expect("reparam curve");
        assert!(
            reparam
                .evaluate_point(&k, 0.5)
                .unwrap()
                .distance(curve.evaluate_point(&k, 4e-5).unwrap())
                < 1e-12
        );

        let bridge = build_g1_cubic_bridge(
            [0.8, 1.0],
            Point3::new(0.8, 0.0, 0.0),
            Point3::new(1.0, 0.02, 0.0),
            Some(Vec3::new(1.0, 0.0, 0.0)),
            None,
        )
        .expect("bridge");
        let p_a = bridge.evaluate_point(0.8).unwrap();
        let p_b = bridge.evaluate_point(1.0).unwrap();
        assert!(p_a.distance(Point3::new(0.8, 0.0, 0.0)) < 1e-12);
        assert!(p_b.distance(Point3::new(1.0, 0.02, 0.0)) < 1e-12);
    }
}
