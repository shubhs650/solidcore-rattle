// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::mixed_3x2` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend4::blend::fillet_corner::topology::mixed_3x2::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use super::nx1_end::find_surface_extension_dist_at_corner;
use super::{
    check_tangential_edgeuse_at_vertex, defect, edge_of, find_side_edgeuse, missing_defect, need,
    new_corner_vertex,
};
use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, face_by_two_edgeuses,
};
use crate::blend::fillet_corner::p3::{FilletCorner, FilletCornerKind};
use crate::blend::fillet_executive::session::SolverObject;
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletBrep, FilletCornerId, FilletEdgeType, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_solver::p1::FilletSolver;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2};
use crate::topology::{Brep, EdgeuseId, FaceId, VertexId};

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::boolean::api_brep::boolean_union;
    use crate::math::Point3;
    use crate::primitive::api_primitives::{create_box, create_cylinder};
    use crate::topology::{edge, edgeuse::p1 as eu1, vertexuse, EdgeId};

    /// WR-597's block 40 x 20 x 15 joined to the cylinder R 10 x 30 it is as wide as:
    /// at (40, -10, 15) the block's long top edge (convex) and the concave arc where
    /// its top meets the cylinder's wall meet the line where its side runs tangent into
    /// the cylinder.
    fn block_and_cylinder(k: &mut Kernel) -> Brep {
        let block = create_box(k, Point3::new(0.0, -10.0, 0.0), 40.0, 20.0, 15.0).unwrap();
        let cyl = create_cylinder(k, Point3::new(40.0, 0.0, 0.0), 10.0, 30.0).unwrap();
        boolean_union(k, block, cyl).unwrap()
    }

    fn ends(b: &Brep, e: EdgeId) -> (Point3, Point3) {
        let (s, t) = edge::start_end_vertices(b, e).unwrap();
        (
            b.vertex(s.unwrap()).unwrap().point,
            b.vertex(t.unwrap()).unwrap().point,
        )
    }

    /// The edge uses of `e` that start at `v`.
    fn uses_from(b: &Brep, e: EdgeId, v: VertexId) -> Vec<EdgeuseId> {
        edge::edgeuses(b, e, None, None)
            .unwrap()
            .into_iter()
            .filter(|&eu| {
                let vu = eu1::vertexuse(b, eu).unwrap().unwrap();
                vertexuse::vertex(b, vu).unwrap() == Some(v)
            })
            .collect()
    }

    fn roles() -> Vec<bool> {
        let mut k = Kernel::default();
        let mut b = block_and_cylinder(&mut k);
        let at = Point3::new(40.0, -10.0, 15.0);
        let vertex = crate::topology::brep::p1::vertices(&b, None)
            .unwrap()
            .into_iter()
            .find(|&id| b.vertex(id).unwrap().point.distance(at) < 1e-9)
            .unwrap();
        let edges = edge_ids(&b);
        let long = edges
            .iter()
            .copied()
            .find(|&e| {
                let (s, t) = ends(&b, e);
                s.z == 15.0 && t.z == 15.0 && s.y == -10.0 && t.y == -10.0
            })
            .unwrap();
        let side = edges
            .iter()
            .copied()
            .find(|&e| {
                let (s, t) = ends(&b, e);
                s.x == 40.0 && t.x == 40.0 && s.y == -10.0 && t.y == -10.0 && s.z != t.z
            })
            .unwrap();
        let curr = uses_from(&b, side, vertex);
        let convex = uses_from(&b, long, vertex);
        assert!(!curr.is_empty() && !convex.is_empty());
        let mut out = Vec::new();
        for &c in &curr {
            for &x in &convex {
                out.push(
                    cross_uses_convex_fillet(&k, &mut b, c, x, vertex, 0.1_f64.to_radians())
                        .unwrap(),
                );
            }
        }
        out
    }

    fn edge_ids(b: &Brep) -> Vec<EdgeId> {
        crate::query::api_queries::get_edges(b).unwrap()
    }

    #[test]
    fn wr_597_tangent_side_edge_takes_roles_from_the_face_corner() {
        // IsConvexRadialSector on the G1 side edge reads "concave", but the convex
        // fillet's top face turns less than half a turn at the vertex, so its rail
        // crosses the side edge
        assert!(roles().iter().all(|&r| r), "{:?}", roles());
    }
}
