// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::swept` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend2::blend::blend_corner::swept::*;
pub use ::solidcore_blend3::blend::blend_corner::swept::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::blend_refusal::BlendRefusal;
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_corner::p3::{CornerPatchEnv, FilletCorner};
use crate::blend::fillet_corner::topology::{
    check_tangential_edgeuse_at_vertex, find_side_edgeuse,
};
use crate::blend::fillet_geom::p1::{FilletBrep, FilletErrorType, FilletSolverId};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSurfaceGeneratorType};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Result, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::Surface;
use crate::surface::torus::{Torus, TorusOptions};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, VertexId};

use super::{
    bad_input, bad_setup, edge_use_without_edge, edge_without_curve, face_without_surface, located,
    missing_defect, solver_input, unbuildable, unbuildable_with,
};

#[cfg(test)]
pub mod tests {

    use super::*;

    /// A box with its first edge's curve taken away, the edge and its start vertex.
    fn box_with_curveless_edge() -> (Brep, EdgeId, VertexId) {
        let mut k = Kernel::default();
        let mut b = crate::primitive::api_primitives::create_box(&mut k, Vec3::ZERO, 1.0, 1.0, 1.0)
            .unwrap();
        let e = b.edges().ids().next().unwrap();
        let v = edge::start_vertex(&b, e).unwrap().unwrap();
        b.edge_mut(e).unwrap().curve = None;
        (b, e, v)
    }

    /// An edge without a curve has no tangent at its vertex: the caller's input,
    /// `EdgeWithoutCurve`, with the null-pointer status the bare status had.
    #[test]
    fn an_edge_without_a_curve_is_edge_without_curve() {
        let (b, e, v) = box_with_curveless_edge();
        let err = tangent_at_vertex(&Kernel::default(), &b, e, v).unwrap_err();
        assert_eq!(err.blend_failure(), Some(&BlendFailure::EdgeWithoutCurve));
        assert_eq!(err.kind(), crate::error::ErrorKind::InvalidInput);
        assert_eq!(
            crate::error::upstream_status(&err),
            Some(SM_ERR_NULL_POINTER)
        );
    }

    #[test]
    fn fmt_g_is_printf_g() {
        assert_eq!(fmt_g(1.0), "1");
        assert_eq!(fmt_g(1.5), "1.5");
        assert_eq!(fmt_g(2.25), "2.25");
        assert_eq!(fmt_g(0.1), "0.1");
        assert_eq!(fmt_g(123_456.0), "123456");
        assert_eq!(fmt_g(1_234_567.0), "1.23457e+06");
        assert_eq!(fmt_g(0.000_012_5), "1.25e-05");
        assert_eq!(fmt_g(0.333_333_333), "0.333333");
    }

    #[test]
    fn meridian_angle_is_atan2_in_the_frame() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        let z = Vec3::new(0.0, 0.0, 1.0);
        assert!((meridian_angle_deg(Vec3::new(0.0, 5.0, 1.0), x, z) - 90.0).abs() < 1e-12);
        assert!((meridian_angle_deg(Vec3::new(-1.0, 0.0, 0.0), x, z) - 180.0).abs() < 1e-12);
    }
}
