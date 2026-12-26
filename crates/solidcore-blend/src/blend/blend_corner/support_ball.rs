// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::support_ball` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend2::blend::blend_corner::support_ball::*;
pub use ::solidcore_blend3::blend::blend_corner::support_ball::*;
pub use ::solidcore_blend4::blend::blend_corner::support_ball::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::blend_corner::ball::{
    bad_input, bad_setup, ball_triangle_face, defect, edge_use_without_edge, face_without_surface,
    missing_defect, solver_input, solver_of_edgeuse_or_mate, unbuildable, unbuildable_missing,
    BallSolvers,
};
use crate::blend::blend_corner::{BlendCorner, BlendCornerEvent, BlendEnd, BlendTurn};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, nurbs_curve};
use crate::blend::fillet_corner::p3::{CornerPatchEnv, FilletCorner, FilletCornerKind};
use crate::blend::fillet_corner::topology::{find_side_edgeuse, new_corner_vertex};
use crate::blend::fillet_custom_solver::{offset_local_point_solve, offset_natural_uv_domain};
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletGeomId,
    FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverType, FilletSurfaceGeneratorType};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::error::blend::{CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Result};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::Surface;
use crate::surface::torus::{Torus, TorusOptions};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

#[cfg(test)]
pub mod tests {

    use super::common_radius;

    #[test]
    fn rounds_each_within_tolerance_of_the_first_share_a_radius() {
        let got = common_radius(&[(2.0, 1e-3), (2.0005, 1e-3), (1.9995, 1e-3)]);
        assert_eq!(got, Some((2.0, 1e-3)));
    }

    #[test]
    fn a_chain_of_near_radii_that_drifts_past_the_tolerance_is_not_one_radius() {
        // adjacent radii differ by 0.8 tol, the first and last by 1.6 tol
        assert_eq!(
            common_radius(&[(2.0, 1e-3), (2.0008, 1e-3), (2.0016, 1e-3)]),
            None
        );
    }

    #[test]
    fn the_least_tolerance_decides() {
        assert_eq!(
            common_radius(&[(2.0, 1e-3), (2.0005, 1e-4), (2.0, 1e-3)]),
            None
        );
        assert_eq!(common_radius(&[(2.0, 1e-3), (f64::NAN, 1e-3)]), None);
        assert_eq!(common_radius(&[]), None);
    }
}
