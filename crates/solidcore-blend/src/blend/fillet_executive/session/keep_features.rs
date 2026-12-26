// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::keep_features` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend5::blend::fillet_executive::session::keep_features::*;
pub use ::solidcore_blend7::blend::fillet_executive::session::keep_features::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use super::cliff_overflow::SOLVER_EDGE;
use super::{invalid, FilletObject, FilletSession};
use crate::blend::chamfer_side;
use crate::blend::fillet_cliff_overflow::{distance_to_surface, edge_curve, plane_of, Refusal};
use crate::blend::fillet_geom::p1::{FilletErrorType, FilletGeomType, FilletSurfaceStorage};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, KeepStop, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ids;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::tol::leans_within;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::knots::Side;
use crate::primitive::primitive_creation::p1::PrimitiveCreation;
use crate::query::api_queries::face_internal_point;
use crate::query::face::p1::point_on_face;
use crate::query::face::p2::{curve_on_classify_cached, CurveOnClassifyCache};
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::brep::p3::{
    delete_face, orient_trimmed_surfaces, with_kernel_callbacks, DeleteFaceOptions,
};
use crate::topology::brep::planar_section::face_planar_section_curves;
use crate::topology::face::p3::{IntersectObject, IntersectObjects};
use crate::topology::topology_traverser::Marks;
use crate::topology::{edge, edgeuse::p1 as eu1, face, loopuse, Brep, EdgeId, FaceId};

#[cfg(test)]
pub mod lean_tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::kernel::KernelOptions;
    use crate::math::det;
    use crate::primitive::api_curves::create_line_segment;
    use crate::sweep::api_brep::create_taper_extrude;

    /// The square [-10, 10]² extruded `h` up z, its walls drafted in by `deg`.
    fn drafted_block(k: &mut Kernel, h: f64, deg: f64) -> Brep {
        let pts = [(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)];
        let curves: Vec<Curve> = (0..4)
            .map(|i| {
                let (a, b) = (pts[i], pts[(i + 1) % 4]);
                Curve::from(
                    create_line_segment(Vec3::new(a.0, a.1, 0.0), Vec3::new(b.0, b.1, 0.0))
                        .unwrap(),
                )
            })
            .collect();
        let refs: Vec<Option<&Curve>> = curves.iter().map(Some).collect();
        create_taper_extrude(k, &refs, h, deg, 3, false).unwrap()
    }

    #[test]
    fn a_tall_wall_leaning_a_third_of_a_degree_is_not_upright_and_a_short_one_within_tolerance_is()
    {
        let mut k = Kernel::new(&KernelOptions::default());
        let tol = 1.0e-5;
        // A wall 1000 tall drafted 0.3 degrees: its normal is off square to z by sin 0.3 degrees,
        // so carried 1000 down it stands 1000 sin 0.3 deg = 5.236 off its own continuation.
        let s = det::sin(0.3_f64.to_radians());
        let tall = drafted_block(&mut k, 1000.0, 0.3);
        let faces: Vec<FaceId> = tall.faces().ids().collect();
        let mut seen = 0;
        for f in faces {
            let off = lean(&k, &tall, f, Vec3::Z).unwrap();
            if off > 0.5 {
                continue; // a cap
            }
            seen += 1;
            assert!((off - s).abs() < 1e-9, "{off} against {s}");
            // the fork's half-degree test took it as upright; over its height it is not
            assert!(off <= det::sin(0.5_f64.to_radians()));
            assert!(!leans_within(off, 1000.0, tol));
        }
        assert_eq!(seen, 4);
        // Its geometry is where the draft puts it: the top square's corner at
        // 10 - 1000 tan 0.3 deg = 4.764 (nothing snapped it upright).
        let corner = 10.0 - 1000.0 * det::tan(0.3_f64.to_radians());
        assert!(tall.vertex_list().iter().any(|&v| {
            let p = tall.vertex(v).unwrap().point;
            (p - Point3::new(corner, corner, 1000.0)).length() < 1e-6
        }));
        // A wall 1 tall leaning by under the tolerance over its height (9e-6 at the top): still
        // upright.
        let lateral = 0.9 * tol;
        let short = drafted_block(&mut k, 1.0, det::atan(lateral).to_degrees());
        for f in short.faces().ids() {
            let off = lean(&k, &short, f, Vec3::Z).unwrap();
            if off > 0.5 {
                continue;
            }
            assert!(leans_within(off, 1.0, tol), "{off}");
        }
    }
}
