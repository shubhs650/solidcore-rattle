// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_corner::topology::*;
pub use ::solidcore_blend2::blend::fillet_corner::topology::*;
pub use ::solidcore_blend3::blend::fillet_corner::topology::*;
pub use ::solidcore_blend4::blend::fillet_corner::topology::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod ball {
    pub use ::solidcore_blend2::blend::fillet_corner::topology::ball::*;
    pub use ::solidcore_blend4::blend::fillet_corner::topology::ball::*;
}
pub mod closed_turn {
    pub use ::solidcore_blend2::blend::fillet_corner::topology::closed_turn::*;
    pub use ::solidcore_blend3::blend::fillet_corner::topology::closed_turn::*;
    pub use ::solidcore_blend4::blend::fillet_corner::topology::closed_turn::*;
}
pub mod concave_4x2 {
    pub use ::solidcore_blend2::blend::fillet_corner::topology::concave_4x2::*;
    pub use ::solidcore_blend4::blend::fillet_corner::topology::concave_4x2::*;
}
pub mod concave_nxn;
pub mod end_corners {
    pub use ::solidcore_blend2::blend::fillet_corner::topology::end_corners::*;
    pub use ::solidcore_blend3::blend::fillet_corner::topology::end_corners::*;
    pub use ::solidcore_blend4::blend::fillet_corner::topology::end_corners::*;
}
pub mod end_smooth {
    pub use ::solidcore_blend2::blend::fillet_corner::topology::end_smooth::*;
    pub use ::solidcore_blend3::blend::fillet_corner::topology::end_smooth::*;
}
pub mod join;
pub mod mixed {
    pub use ::solidcore_blend2::blend::fillet_corner::topology::mixed::*;
    pub use ::solidcore_blend4::blend::fillet_corner::topology::mixed::*;
}
pub mod mixed_3x2;
pub mod swept_turn {
    pub use ::solidcore_blend2::blend::fillet_corner::topology::swept_turn::*;
    pub use ::solidcore_blend4::blend::fillet_corner::topology::swept_turn::*;
}

use crate::math::det;
pub(crate) use ball::BallTopologyEnv;

use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, face_by_two_edgeuses, test_g1_continuity,
};
use crate::blend::fillet_corner::p3::{FilletCorner, FilletCornerKind};
use crate::blend::fillet_executive::session::{FilletObject, SolverObject};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletBrep, FilletCornerId, FilletEdgeType, FilletVertex, FilletVertexType,
};
use crate::blend::fillet_solver::p1::FilletSolver;
use crate::error::blend::{BlendFailure, CornerInput, CornerShape, FilletSetUp};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::surface::surface::Surface;
use crate::topology::edge;
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2, p3 as eu3};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, Vertex, VertexId};
use std::collections::BTreeMap;

pub mod nx1_end;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;

    /// WR-600's peg: a bar x 0..20 of stadium section R 5, 10 high (a box and the end
    /// cylinder at x = 0), joined to a cylinder of the bar's radius about x = 20 and
    /// 20 high that is its other round end. At (20, -5, 10) the concave arc where the
    /// top meets the cylinder ends between the bar's top side edge (convex) and the
    /// vertical line where its side runs tangent into the cylinder.
    fn wr_600_sides() -> ([bool; 2], [bool; 2]) {
        use crate::boolean::api_brep::boolean_union;
        use crate::primitive::api_primitives::{create_box, create_cylinder};
        use crate::topology::{edge as edge_q, vertexuse};
        let mut k = Kernel::default();
        let block = create_box(&mut k, Point3::new(0.0, -5.0, 0.0), 20.0, 10.0, 10.0).unwrap();
        let end0 = create_cylinder(&mut k, Point3::new(0.0, 0.0, 0.0), 5.0, 10.0).unwrap();
        let post = create_cylinder(&mut k, Point3::new(20.0, 0.0, 0.0), 5.0, 20.0).unwrap();
        let bar = boolean_union(&mut k, block, end0).unwrap();
        let mut b = boolean_union(&mut k, bar, post).unwrap();
        let at = Point3::new(20.0, -5.0, 10.0);
        let vertex = crate::topology::brep::p1::vertices(&b, None)
            .unwrap()
            .into_iter()
            .find(|&v| b.vertex(v).unwrap().point.distance(at) < 1e-9)
            .unwrap();
        let ends = |b: &Brep, e: EdgeId| {
            let (s, t) = edge_q::start_end_vertices(b, e).unwrap();
            (
                b.vertex(s.unwrap()).unwrap().point,
                b.vertex(t.unwrap()).unwrap().point,
            )
        };
        let edges = crate::query::api_queries::get_edges(&b).unwrap();
        let find = |b: &Brep, pred: &dyn Fn(Point3, Point3) -> bool| {
            let e = edges
                .iter()
                .copied()
                .find(|&e| {
                    let (s, t) = ends(b, e);
                    pred(s, t)
                })
                .unwrap();
            edge_q::edgeuses(b, e, None, None)
                .unwrap()
                .into_iter()
                .find(|&eu| {
                    let vu = eu1::vertexuse(b, eu).unwrap().unwrap();
                    vertexuse::vertex(b, vu).unwrap() == Some(vertex)
                })
                .unwrap()
        };
        let tangent = find(&b, &|s, t| {
            s.x == 20.0 && t.x == 20.0 && s.y == -5.0 && t.y == -5.0 && s.z != t.z
        });
        let top = find(&b, &|s, t| {
            s.z == 10.0 && t.z == 10.0 && s.y == -5.0 && t.y == -5.0 && s.x != t.x
        });
        let arc = find(&b, &|s, t| {
            s.z == 10.0
                && t.z == 10.0
                && (s.x - 20.0).abs() < 1e-9
                && (t.x - 20.0).abs() < 1e-9
                && (s.y - t.y).abs() > 5.0
        });
        tangent_sides_same_convexity(&k, &mut b, arc, [tangent, top], vertex, 0.1, [false, false])
            .unwrap()
    }

    #[test]
    fn wr_600_tangent_side_edge_is_of_the_filleted_convexity() {
        // the tangent side edge is never of the opposite convexity; the top's convex side
        // edge keeps its reading. The tangent side edge, where the bar's flat side (no
        // curvature across it) runs into the cylinder (curvature 1/5), is a tangent seam
        // the rail crosses (tangency-labs/smlib@856b54e)
        assert_eq!(wr_600_sides(), ([true, false], [true, false]));
    }

    fn run(kind: FilletCornerKind, all: usize) -> Result<()> {
        let k = Kernel::default();
        let mut target = Brep::new();
        let mut pseudo = FilletBrep::new();
        let solver = FilletSolver::new(1e-5, 1e-3, 0.01);
        let mut corner = FilletCorner::new(kind, None, None, None, 1e-3, 0.1);
        let eus = (0..all)
            .map(|_| {
                target
                    .add_edgeuse_record(crate::topology::Edgeuse::default())
                    .unwrap()
            })
            .collect();
        corner.all_eus = Some(eus);
        corner.make_nx2_corner_topology(Nx2TopologyEnv {
            k: &k,
            target: &mut target,
            pseudo: &mut pseudo,
            corner: FilletCornerId(0),
            solvers: [&solver, &solver],
        })
    }

    fn run_nxn(kind: FilletCornerKind, all: usize, solvers: usize) -> Result<()> {
        let k = Kernel::default();
        let mut target = Brep::new();
        let mut pseudo = FilletBrep::new();
        let solver = FilletSolver::new(1e-5, 1e-3, 0.01);
        let mut corner = FilletCorner::new(kind, None, None, None, 1e-3, 0.1);
        let eus = (0..all)
            .map(|_| {
                target
                    .add_edgeuse_record(crate::topology::Edgeuse::default())
                    .unwrap()
            })
            .collect();
        corner.all_eus = Some(eus);
        corner.make_convex_nxn_corner_topology(NxNTopologyEnv {
            k: &k,
            target: &mut target,
            pseudo: &mut pseudo,
            corner: FilletCornerId(0),
            solvers: vec![&solver; solvers],
        })
    }

    #[test]
    fn convex_nxn_topology_rejects_other_kinds_and_mismatched_solvers() {
        assert!(matches!(
            run_nxn(FilletCornerKind::NByTwo, 3, 3),
            Err(SolidError::InvalidInput { .. })
        ));
        assert!(matches!(
            run_nxn(FilletCornerKind::ConvexNByN, 3, 2),
            Err(SolidError::InvalidInput { .. })
        ));
        assert!(matches!(
            run_nxn(FilletCornerKind::ConvexNByN, 0, 0),
            Err(SolidError::InvalidInput { .. })
        ));
    }

    #[test]
    fn nx2_topology_rejects_other_kinds_and_more_than_four_edge_uses() {
        assert!(matches!(
            run(FilletCornerKind::NByOne, 3),
            Err(SolidError::InvalidInput { .. })
        ));
        let err = run(FilletCornerKind::NByTwo, 5).unwrap_err();
        assert!(!matches!(err, SolidError::InvalidInput { .. }), "{err:?}");
        assert!(matches!(
            run(FilletCornerKind::NByTwo, 3),
            Err(SolidError::InvalidInput { .. })
        ));
    }
}
