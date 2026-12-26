// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::blend_corner::*;
pub use ::solidcore_blend2::blend::blend_corner::*;
pub use ::solidcore_blend3::blend::blend_corner::*;
pub use ::solidcore_blend4::blend::blend_corner::*;
pub use ::solidcore_blend5::blend::blend_corner::*;
pub use ::solidcore_blend7::blend::blend_corner::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub use crate::blend::blend_corner::event::{BlendCorner, BlendCornerEvent, BlendEnd, BlendTurn};
use crate::blend::blend_corner::patch::OP_EXACT;
pub(crate) use crate::blend::blend_corner::patch::{
    bernstein_product_21, foot_on_surface, foot_step, missing_defect, rational_span,
};
use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, test_g1_continuity,
};
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_corner::topology::check_tangential_edgeuse_at_vertex;
use crate::blend::fillet_exact::{classify_exact_blend, BlendQuadric, BlendSpine, QuadricKind};
use crate::blend::fillet_geom::p1::{
    FilletBrep, FilletEdgeType, FilletGeomId, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolverOps, FilletSurfaceGeneratorType};
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::global_solver::SolverOperation;
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::p1::BSplineCurveForm;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::p4::NoObject;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub mod ball;
pub mod chamfer;
pub mod end;
pub mod end_face_mitre;
pub use solidcore_kernel::blend::blend_corner::event;
pub mod join_gap;
pub mod mixed;
pub mod mixed_saddle;
pub use solidcore_kernel::blend::blend_corner::on_face;
pub use solidcore_kernel::blend::blend_corner::patch;
pub mod piece;
pub(crate) use solidcore_kernel::blend::blend_corner::proved_trim;
pub mod rollover;
pub mod section_mitre {
    pub use ::solidcore_blend2::blend::blend_corner::section_mitre::*;
    pub use ::solidcore_blend3::blend::blend_corner::section_mitre::*;
}
pub mod separate_ends;
pub mod setback;
pub mod support_ball;
pub mod swept;
pub mod tight_corner;
pub use solidcore_kernel::blend::blend_corner::tight_spec;

#[cfg(test)]
pub mod tests {

    use super::*;

    /// A classification without a vertex is the caller's input, no vertex given, with the
    /// null-pointer status the bare status had.
    #[test]
    fn a_corner_without_a_vertex_is_no_vertex_given() {
        let mut k = Kernel::default();
        let mut b = crate::primitive::api_primitives::create_box(&mut k, Vec3::ZERO, 1.0, 1.0, 1.0)
            .unwrap();
        let err = classify(&k, &mut b, None, &[], &[], 1.0, 1.0).unwrap_err();
        assert_eq!(err.blend_failure(), Some(&BlendFailure::NoVertexGiven));
        assert_eq!(err.kind(), crate::error::ErrorKind::InvalidInput);
        assert_eq!(
            crate::error::upstream_status(&err),
            Some(SM_ERR_NULL_POINTER)
        );
    }

    /// Two balls of radius 2 stand 2 a apart where their faces meet at an angle a: one within
    /// 4e-5 up to a = 2e-5 rad; never past the solvers' tangency tolerance, which is all there is
    /// without a size.
    #[test]
    fn blends_join_where_their_balls_are_one_within_the_tolerance() {
        let deg = crate::math::rad_to_deg(2e-5);
        assert!((join_tolerance_deg(2.0, 4e-5, 10.0) - deg).abs() <= 1e-15);
        assert_eq!(join_tolerance_deg(1e-9, 4e-5, 2.0), 2.0);
        assert_eq!(join_tolerance_deg(0.0, 4e-5, 10.0), 10.0);
        assert_eq!(join_tolerance_deg(2.0, 0.0, 10.0), 10.0);
    }

    /// #16627: in a B-rep of intersection tolerance 2e-5 blends of size 1 join only below
    /// `2 atan(1e-5)` rad, where `2 tan(a / 2)` reaches 2e-5, less the rounding margin (8 eps
    /// absolute in the angle, 1e-10 of it here), and never at that angle itself. No budget (a size so large that rounding eats it, a tolerance not a
    /// positive finite length, or a non-finite size) admits no Join; no size keeps the tangency
    /// tolerance.
    #[test]
    fn blends_join_only_below_the_intersection_tolerance() {
        let deg = join_within_xsect_tolerance_deg(1.0, 2e-5, 10.0);
        let bound = crate::math::rad_to_deg(2.0 * det::atan(1e-5_f64));
        assert!(deg < bound, "{deg} not below {bound}");
        let a = deg.to_radians();
        assert!(
            2.0 * det::tan(a / 2.0) < 2e-5,
            "{a}: the gap reaches the tolerance"
        );
        assert!(deg > bound * (1.0 - 1e-9), "{deg} far below {bound}");
        assert_eq!(join_within_xsect_tolerance_deg(1e12, 1e-5, 10.0), 0.0);
        assert_eq!(join_within_xsect_tolerance_deg(1.0, 0.0, 10.0), 0.0);
        assert_eq!(join_within_xsect_tolerance_deg(1.0, f64::NAN, 10.0), 0.0);
        assert_eq!(join_within_xsect_tolerance_deg(f64::NAN, 2e-5, 10.0), 0.0);
        assert_eq!(
            join_within_xsect_tolerance_deg(f64::INFINITY, 2e-5, 10.0),
            0.0
        );
        assert_eq!(join_within_xsect_tolerance_deg(0.0, 2e-5, 10.0), 10.0);
        // small blends: capped at the tangency tolerance
        assert_eq!(join_within_xsect_tolerance_deg(1e-9, 2e-5, 2.0), 2.0);
    }

    #[test]
    fn bernstein_product_is_the_cubic() {
        // (1 + t)^2 * (2 - t): Bernstein (1, 2, 4) x (2, 1)
        let p = bernstein_product_21([1.0, 2.0, 4.0], [2.0, 1.0]);
        for t in [0.0, 0.3, 0.5, 1.0_f64] {
            let s = 1.0 - t;
            let cubic = p[0] * s * s * s
                + 3.0 * p[1] * s * s * t
                + 3.0 * p[2] * s * t * t
                + p[3] * t * t * t;
            let want = (s * s + 4.0 * s * t + 4.0 * t * t) * (2.0 * s + t);
            assert!((cubic - want).abs() < 1e-14, "{t}: {cubic} vs {want}");
        }
    }

    #[test]
    fn mitre_turn_needs_three_edges() {
        let turn = BlendCorner {
            event: BlendCornerEvent::Turn,
            turn: BlendTurn::Mitre,
            end: BlendEnd::OnEndFace,
        };
        let e = EdgeuseId::from_index(0);
        assert!(turn.is_mitre_turn(Some(&[e, e, e])));
        assert!(!turn.is_mitre_turn(Some(&[e, e, e, e])));
        assert!(!turn.is_mitre_turn(None));
        let join = BlendCorner {
            event: BlendCornerEvent::Join,
            ..turn
        };
        assert!(!join.is_mitre_turn(Some(&[e, e, e])));
        assert!(!join.is_swept());
    }
}
