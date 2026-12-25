// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::feature_executive::annular` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend4::blend::feature_executive::annular::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{
    add_patch, bp1, copy_faces_carrying, defect, edge_vertices, stitch_and_orient, Feature,
    FeatureLoop, RebuildBrepType,
};
use crate::blend::fillet_section::{interval::Ivl, station::as_b_spline};
use crate::curve::curve::CurveKind;
use crate::error::blend::BlendFailure;
use crate::error::defeature::DefeatureFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::tol::{self, SmallTopoType};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::Vec3;
use crate::query::api_queries::brep_is_manifold_solid;
use crate::surface::cone::Cone;
use crate::surface::implicit::{
    conic_turn, curve_lies_on, curve_off_bound, lies_on, AnalyticSupport, Implicit,
};
use crate::surface::surface::Surface;
use crate::topology::brep::{p3, p5, sheet};
use crate::topology::face::p3::{face_intersect_breps, FaceBreps, FaceIntersectOptions};
use crate::topology::{edge, vertex, Brep, FaceId};
use std::collections::{BTreeMap, BTreeSet};

#[cfg(test)]
pub mod tests {

    use super::net_within;
    use crate::math::det;
    use crate::math::Vec3;
    use crate::nurbs::b_spline_curve::BSplineCurve;
    use crate::nurbs::crv_basic::Curve as NurbCurve;
    use crate::nurbs::math::CPoint;
    use crate::surface::implicit::Implicit;

    /// The circle r 5 about the z axis in z = 0 as 32 rational quadratic arcs, knots at
    /// i / 32 (each doubled): the arcs' ends, at those knots, lie on the circle; every arc's
    /// middle control point is lifted by `lift` in z, which moves no point's projection on
    /// z = 0 off the circle (the weights and the x, y coordinates are unchanged).
    fn lifted_circle(lift: f64) -> BSplineCurve {
        let (r, n) = (5.0, 32_u32);
        let half = std::f64::consts::PI / f64::from(n);
        let w = det::cos(half);
        let mut points = Vec::new();
        let mut knots = vec![0.0; 3];
        for i in 0..n {
            let a0 = 2.0 * half * f64::from(i);
            points.push(CPoint::new(r * det::cos(a0), r * det::sin(a0), 0.0, 1.0));
            let m = a0 + half;
            let rm = r / w;
            points.push(CPoint::new(
                rm * det::cos(m) * w,
                rm * det::sin(m) * w,
                lift * w,
                w,
            ));
            if i > 0 {
                let t = f64::from(i) / f64::from(n);
                knots.extend([t, t]);
            }
        }
        points.push(CPoint::new(r, 0.0, 0.0, 1.0));
        knots.extend([1.0; 3]);
        BSplineCurve::from_nurb(NurbCurve::new(points, 2, knots).unwrap(), 3, false)
    }

    /// A rim on the circle is proved within the tolerance of its plane and its cylinder.
    /// The same rim with each arc bowed 1e-3 off the plane between the knots (the points an
    /// edge sampled at i / 32 measures all lie on both) is refused: the bound encloses every
    /// point, not samples, and its projection on the plane is still the circle.
    #[test]
    fn a_rim_bowing_off_its_plane_between_samples_is_no_circle() {
        let plane = Implicit::Plane {
            origin: Vec3::new(0.0, 0.0, 0.0),
            normal: Vec3::Z,
        };
        let cylinder = Implicit::Cone {
            origin: Vec3::new(0.0, 0.0, 0.0),
            axis: Vec3::Z,
            radius: 5.0,
            tan_angle: 0.0,
        };
        let tolerance = 1e-6;
        assert!(net_within(&lifted_circle(0.0), &plane, &cylinder, tolerance).unwrap());
        assert!(!net_within(&lifted_circle(1e-3), &plane, &cylinder, tolerance).unwrap());
    }
}
