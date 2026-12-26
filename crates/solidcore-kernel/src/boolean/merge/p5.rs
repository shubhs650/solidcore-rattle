// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p5` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::boolean::merge::p5::*;
pub use ::solidcore_brep7::boolean::merge::p5::*;

use crate::boolean::merge::p1::{self, VertexCopy};
use crate::boolean::merge::p2::{self, MergeContext, TopologyCopy};
use crate::boolean::topology_intersector::p1::Relations;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::a_object::BooleanOperation;
use crate::geom::context::{Context, MarkType};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO};
use crate::query::brep::BrepQuery;
use crate::topology::brep::p4::{self, DeleteEnv};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::topology_traverser::{collect_wire_edges, Entity, Marks};
use crate::topology::{
    edge, face, vertex, vertexuse, Brep, EdgeId, EdgeuseId, RegionId, ShellId, VertexId,
};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::geom::attribute::{AttributeStore, ObjectKey};
    use crate::geom::object::ObjectRef;

    use std::collections::BTreeMap;

    use crate::curve::line::Line;
    use crate::geom::context::MarkLock;
    use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
    use crate::topology::{Edge, Edgeuse, EdgeuseOwner, FaceId, Vertexuse, VertexuseOwner};

    fn copy<'a>(
        records: &'a mut crate::topology::topology::NotifyRecords,
        attributes: &'a mut AttributeStore,
    ) -> TopologyCopy<'a> {
        // (functions, and not closures: Rattle keeps no closure for as long as `'a`)
        fn vertex_source(v: VertexId) -> ObjectRef {
            ObjectRef {
                key: ObjectKey(1_000_000 + u64::from(v.index())),
                type_code: 16021,
            }
        }
        fn destination(e: EntityRef) -> ObjectRef {
            match e {
                EntityRef::Vertex(v) => ObjectRef {
                    key: ObjectKey(u64::from(v.index())),
                    type_code: 16021,
                },
                EntityRef::Vertexuse(v) => ObjectRef {
                    key: ObjectKey(2_000_000 + u64::from(v.index())),
                    type_code: 16006,
                },
                _ => ObjectRef {
                    key: ObjectKey(3_000_000),
                    type_code: 16001,
                },
            }
        }
        fn edge_source(e: EdgeId) -> ObjectRef {
            ObjectRef {
                key: ObjectKey(5_000_000 + u64::from(e.index())),
                type_code: 16016,
            }
        }
        fn edge_destination(e: EdgeId) -> ObjectRef {
            ObjectRef {
                key: ObjectKey(4_000_000 + u64::from(e.index())),
                type_code: 16016,
            }
        }
        fn face_source(f: FaceId) -> ObjectRef {
            ObjectRef {
                key: ObjectKey(7_000_000 + u64::from(f.index())),
                type_code: 16002,
            }
        }
        fn face_destination(f: FaceId) -> ObjectRef {
            ObjectRef {
                key: ObjectKey(6_000_000 + u64::from(f.index())),
                type_code: 16002,
            }
        }
        TopologyCopy {
            vertices: VertexCopy {
                records,
                attributes,
                source_key: &vertex_source,
                destination_key: &destination,
            },
            edge_source_key: &edge_source,
            edge_destination_key: &edge_destination,
            face_source_key: &face_source,
            surface_attributes: true,
            face_destination_key: &face_destination,
        }
    }

    fn wire(b: &mut Brep) -> EdgeId {
        let shell = b.add_shell().unwrap();
        let p = Point3::new(0.0, 0.0, 0.0);
        let q = Point3::new(1.0, 0.0, 0.0);
        let v = b.add_vertex(p).unwrap();
        let w = b.add_vertex(q).unwrap();
        let e = b.add_edge_record(Edge::new([v, w])).unwrap();
        for (vertex, orientation) in [(v, OrientType::Same), (w, OrientType::Opposite)] {
            let eu = b
                .add_edgeuse_record(Edgeuse {
                    edge: Some(e),
                    owner: EdgeuseOwner::Shell(Some(shell)),
                    orientation,
                    ..Edgeuse::default()
                })
                .unwrap();
            let vu = b
                .add_vertexuse_record(Vertexuse {
                    vertex: Some(vertex),
                    owner: VertexuseOwner::Edgeuse(Some(eu)),
                    ..Vertexuse::default()
                })
                .unwrap();
            b.edgeuse_mut(eu).unwrap().vertexuse = Some(vu);
            b.edge_mut(e).unwrap().edgeuses.push(eu);
            b.vertex_mut(vertex).unwrap().vertexuses.push(vu);
        }
        let edge = b.edge_mut(e).unwrap();
        edge.curve = Some(Line::from_points(p, q, 3).into());
        edge.interval = crate::geom::extent1d::Extent1d::from_raw(0.0, 1.0);
        e
    }

    #[test]
    fn output_resets_and_preserves_mates_before_a_deferred_call() {
        let mut k = Kernel::default();
        let lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, 1).unwrap();
        let mt = lock.mark_type();
        let mut a = Brep::new();
        let ae = wire(&mut a);
        let mut b = Brep::new();
        let be = wire(&mut b);
        wire(&mut b);
        let mut am = Marks::default();
        let mut bm = Marks::default();
        am.mark(&k, Entity::Edge(ae), mt);
        bm.mark(&k, Entity::Edge(be), mt);
        let mut relations = Relations::default();
        relations.edges.record(ae, be).unwrap();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attrs = AttributeStore::new();
        let mut keep = vec![EdgeId::from_index(u32::MAX)];
        let result = process_wires_and_shell_vertices(
            &mut k,
            &mut a,
            &mut b,
            &mut am,
            &mut bm,
            &mut relations,
            &mut copy(&mut records, &mut attrs),
            None,
            BooleanOperation::Union,
            mt,
            mt,
            &mut keep,
        );
        // the second wire's classification fails (its ray fire finds no region:
        // `SM_ERR` from `Point3DClassify`)
        let error = result.unwrap_err();
        assert_eq!(error.sm_status(), Some(1001), "{error:?}");
        assert_eq!(error.kind(), crate::error::ErrorKind::Failed);

        assert_eq!(keep, [ae]);
    }

    #[test]
    fn missing_and_extreme_mates_return_errors_without_panicking() {
        let mut k = Kernel::default();
        let lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, 1).unwrap();
        let mt = lock.mark_type();
        let mut a = Brep::new();
        let ae = wire(&mut a);
        let mut b = Brep::new();
        let be = wire(&mut b);
        let mut am = Marks::default();
        let mut bm = Marks::default();
        am.mark(&k, Entity::Edge(ae), mt);
        bm.mark(&k, Entity::Edge(be), mt);
        for edges in [
            BTreeMap::new(),
            BTreeMap::from([(be, EdgeId::from_index(u32::MAX))]),
        ] {
            let mut relations = Relations::default();
            for (&other, &primary) in &edges {
                relations.edges.record(primary, other).unwrap();
            }
            let mut records = crate::topology::topology::NotifyRecords::new();
            let mut attrs = AttributeStore::new();
            for operation in [
                BooleanOperation::Union,
                BooleanOperation::Intersection,
                BooleanOperation::Merge,
                BooleanOperation::PartialMerge,
            ] {
                let mut keep = vec![ae];
                assert!(process_wires_and_shell_vertices(
                    &mut k,
                    &mut a,
                    &mut b,
                    &mut am,
                    &mut bm,
                    &mut relations,
                    &mut copy(&mut records, &mut attrs),
                    None,
                    operation,
                    mt,
                    mt,
                    &mut keep,
                )
                .is_err());
                assert!(keep.is_empty());
            }
            for operation in [
                BooleanOperation::Unknown,
                BooleanOperation::Difference,
                BooleanOperation::ExclusiveOr,
                BooleanOperation::Imprint,
                BooleanOperation::ImprintClassify,
                BooleanOperation::ExtractSeparate,
                BooleanOperation::Slice,
            ] {
                let mut keep = vec![ae];
                process_wires_and_shell_vertices(
                    &mut k,
                    &mut a,
                    &mut b,
                    &mut am,
                    &mut bm,
                    &mut relations,
                    &mut copy(&mut records, &mut attrs),
                    None,
                    operation,
                    mt,
                    mt,
                    &mut keep,
                )
                .unwrap();
                assert!(keep.is_empty(), "{operation:?}");
            }
        }
    }
}
