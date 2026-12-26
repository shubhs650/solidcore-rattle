// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p3` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep3::boolean::topology_intersector::p3::*;
pub use ::solidcore_brep6::boolean::topology_intersector::p3::*;
pub use ::solidcore_brep7::boolean::topology_intersector::p3::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::{BooleanFailure, BooleanStage, ClassificationStep};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::{xsect_tol_3d_from_zones, zone_tol3d};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::curve_class::p6::{merge_into_object_mut, MergeIntervalBrep};
use crate::intersect::point_class::{
    ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::intersect::surface_drop_lib::boundary_moves::refused_projection;
use crate::kernel::Kernel;
use crate::math::{max2, BIG_DOUBLE};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::SurfaceKind;

use super::p1::{
    add_unique, contains, dangling, ignore_soft, set_edge_class, split_soft, IntersectorBrep,
    TopologyIntersector,
};
use super::p2::{IntersectorBrepP2, SqueezeVertices};

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn squeezed_index_resolves_multi_hop_chains_and_compresses_paths() {
        let mut squeezed = SqueezeVertices::default();
        let mut index = SqueezedIndex::default();
        // Build a 100-hop survivor chain: 0 -> 1 -> 2 -> ... -> 100.
        for i in 0u32..100 {
            squeezed.deleted_vertices.push(i);
            squeezed.surviving_vertices.push(i + 1);
        }
        assert_eq!(index.resolve_vertex(&squeezed, 0).unwrap(), 100);
        // After path compression every node in the chain points directly to 100.
        for i in 0u32..100 {
            assert_eq!(index.vertex_survivors.get(&i), Some(&100));
        }
        // Appending a further squeeze (100 -> 101) resolves cleanly for earlier nodes too.
        squeezed.deleted_vertices.push(100);
        squeezed.surviving_vertices.push(101);
        assert_eq!(index.resolve_vertex(&squeezed, 0).unwrap(), 101);
        assert_eq!(index.resolve_vertex(&squeezed, 50).unwrap(), 101);
        assert_eq!(index.resolve_vertex(&squeezed, 999).unwrap(), 999);
    }

    #[test]
    fn squeezed_index_preserves_first_occurrence_and_error_cases() {
        // First-occurrence semantics match Vec::iter().position.
        let squeezed = SqueezeVertices {
            deleted_vertices: vec![1u32, 1u32],
            surviving_vertices: vec![2u32, 9u32],
            deleted_edges: vec![10u32, 20u32],
        };
        let mut index = SqueezedIndex::default();
        index.sync_edges(&squeezed);
        assert!(index.is_deleted_edge(10));
        assert!(index.is_deleted_edge(20));
        assert!(!index.is_deleted_edge(30));
        assert_eq!(index.resolve_vertex(&squeezed, 1).unwrap(), 2);

        // Cycle detection.
        let cyclic = SqueezeVertices {
            deleted_vertices: vec![1u32, 2u32],
            surviving_vertices: vec![2u32, 1u32],
            deleted_edges: vec![],
        };
        let mut cyclic_index = SqueezedIndex::default();
        assert!(cyclic_index.resolve_vertex(&cyclic, 1).is_err());

        // Missing survivor entry.
        let missing = SqueezeVertices {
            deleted_vertices: vec![1u32],
            surviving_vertices: vec![],
            deleted_edges: vec![],
        };
        let mut missing_index = SqueezedIndex::default();
        assert!(missing_index.resolve_vertex(&missing, 1).is_err());
    }

    #[test]
    fn referenced_objects_matches_is_referenced_for_start_mid_and_end() {
        #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
        struct H(u32);
        impl ClassObject for H {
            fn class_kind(&self) -> ClassObjectKind {
                match self.0 {
                    10 | 30 | 99 => ClassObjectKind::Vertex,
                    20 | 98 => ClassObjectKind::Edge,
                    _ => ClassObjectKind::Face,
                }
            }
        }
        let k = Kernel::default();
        let mut cc = CurveClassification::<H>::new(&k);
        cc.set_size(&k, 2).unwrap();
        let (v10, e20, v30, f40) = (H(10), H(20), H(30), H(40));
        let ivl1 = cc.at_mut(0).unwrap();
        ivl1.start
            .set_class_object(PointClassType::Vertex, Some(v10));
        ivl1.mid.set_class_object(PointClassType::Edge, Some(e20));
        ivl1.end.set_class_object(PointClassType::Vertex, Some(v30));
        let ivl2 = cc.at_mut(1).unwrap();
        ivl2.start
            .set_class_object(PointClassType::Vertex, Some(v30));
        ivl2.mid.set_class_object(PointClassType::Face, Some(f40));
        let set = cc.referenced_objects();
        for obj in [v10, e20, v30, f40, H(99), H(98)] {
            assert_eq!(set.contains(&obj), cc.is_referenced(Some(obj)), "{obj:?}");
        }
        assert_eq!(set.len(), 4);
    }
}
