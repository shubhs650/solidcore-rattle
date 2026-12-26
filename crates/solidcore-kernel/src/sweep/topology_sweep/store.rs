// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::topology_sweep::store` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::sweep::topology_sweep::store::*;
pub use ::solidcore_brep7::sweep::topology_sweep::store::*;

pub mod classification {
    pub use ::solidcore_brep5::sweep::topology_sweep::store::classification::*;
    pub use ::solidcore_brep7::sweep::topology_sweep::store::classification::*;
}
pub mod merge;

use std::ops::{Deref, DerefMut};
use std::sync::{atomic::AtomicU64, Arc};

use super::access::{EdgeRef, FaceRef, SweepAccess, SweepMergeId};
use super::SweepEntity;
use crate::blend::hcr::{Hcr, HcrOptions};
use crate::boolean::merge::p4::{notification_key, KernelManifoldIntersector};
use crate::curve::curve::Curve;
use crate::error::sweep::SweepFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{
    ids, Attribute, AttributeStore, AttributeValue, Behavior, ObjectKey, TagData,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, MarkLock, MarkType};
use crate::geom::object::ObjectRef;
use crate::geom::tol::Relation;
use crate::kernel::Kernel;
use crate::primitive::primitive_creation::p3::PrimitiveAccess;
use crate::topology::brep::p3 as brep_p3;
use crate::topology::edge::NotifyEnv;
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{self as traverser, Entity, FaceTraversalMarks};
use crate::topology::{Brep, BrepId, EdgeId, FaceId};
use std::collections::BTreeMap;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::geom::axis2_placement::Axis2Placement;
    use crate::geom::context::{NotifyCallback, ALL_MARKS};
    use crate::geom::extent3d::Extent3d;
    use crate::geom::object::NotifyOperation;
    use crate::math::Vec3;
    use crate::sweep::topology_sweep::{
        engine::SweepTargets, geometry::SweepGeometry, TopologySweep, TopologySweepOptions,
    };
    use crate::sweep::trans_sweep_geometry::TranslationalSweepGeometry;
    use crate::topology::{ShellId, VertexId, VertexuseOwner};
    use std::sync::{Arc, Mutex};

    type Notices = Arc<Mutex<Vec<(NotifyOperation, ObjectRef)>>>;

    #[derive(Debug)]
    struct Log(Notices);
    impl NotifyCallback for Log {
        fn execute(
            &mut self,
            op: NotifyOperation,
            caller: ObjectRef,
            _: Option<ObjectRef>,
            _: Option<ObjectRef>,
            _: Option<ObjectRef>,
        ) -> Result<()> {
            self.0.lock().unwrap().push((op, caller));
            Ok(())
        }
    }

    fn point(store: &mut SweepStore, b: BrepId, at: Vec3) -> VertexId {
        let r = store.brep(b).unwrap().infinite_region().unwrap();
        store.make_shell_vertex((b, r), at).unwrap().1 .1
    }

    fn translation() -> SweepGeometry {
        SweepGeometry::Translation(TranslationalSweepGeometry::new(Vec3::new(10.0, -4.0, 6.0)))
    }

    #[test]
    fn transform_uses_the_existing_notification_lease_and_real_curve_owner() {
        use crate::curve::line::Line;
        use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
        let mut store = SweepStore::owned();
        let context = store.insert_kernel(Kernel::default()).unwrap();
        let body = store.create_brep(context).unwrap();
        let region = store.infinite_region(body).unwrap();
        let start = store
            .make_shell_vertex((body, region), Vec3::ZERO)
            .unwrap()
            .1
             .1;
        let curve = Curve::from(Line::from_points(Vec3::ZERO, Vec3::X, 3));
        let interval = curve.natural_interval();
        let (edge, end) = store
            .make_wire_edge_vertex(
                (body, region),
                (body, start),
                curve,
                interval,
                OrientType::Same,
                Vec3::X,
            )
            .unwrap();
        let mut placement = Axis2Placement::default();
        placement.translate(Vec3::new(2.0, 3.0, 4.0));
        store.transform(body, placement).unwrap();
        let model = store.brep(body).unwrap();
        assert_eq!(model.vertex(start).unwrap().point, Vec3::new(2.0, 3.0, 4.0));
        assert_eq!(model.vertex(end.1).unwrap().point, Vec3::new(3.0, 3.0, 4.0));
        let curve = model.edge(edge.1).unwrap().curve.as_ref().unwrap();
        assert_eq!(
            curve.owner(),
            Some(store.object_ref(body, EntityRef::Edge(edge.1)).unwrap())
        );
        assert_eq!(
            curve
                .evaluate_point(store.kernel(body).unwrap(), interval.min())
                .unwrap(),
            Vec3::new(2.0, 3.0, 4.0)
        );
        assert_eq!(
            curve
                .evaluate_point(store.kernel(body).unwrap(), interval.max())
                .unwrap(),
            Vec3::new(3.0, 3.0, 4.0)
        );
    }

    #[test]
    fn real_vertex_sweep_creates_native_shell_vertex_and_notifications() {
        // Repeat with shared/distinct kernels and every initial Boolean-flag pair.
        for shared in [false, true] {
            for source_flag in [false, true] {
                for dest_flag in [false, true] {
                    if shared && source_flag != dest_flag {
                        continue;
                    }
                    let mut store = SweepStore::owned();
                    let notices = Arc::new(Mutex::new(Vec::new()));
                    let mut source_kernel = Kernel::default();
                    source_kernel.tolerances.zone_tol_3d = 0.02;
                    source_kernel.context.set_doing_boolean(source_flag);
                    source_kernel
                        .context
                        .set_user_notify_callback(Some(Box::new(Log(notices.clone()))));
                    let source_context = store.insert_kernel(source_kernel).unwrap();
                    let dest_context = if shared {
                        source_context
                    } else {
                        let mut kernel = Kernel::default();
                        kernel.tolerances.zone_tol_3d = 0.125;
                        kernel.context.set_doing_boolean(dest_flag);
                        kernel
                            .context
                            .set_user_notify_callback(Some(Box::new(Log(notices.clone()))));
                        store.insert_kernel(kernel).unwrap()
                    };
                    let source = store.create_brep(source_context).unwrap();
                    let dest = store.create_brep(dest_context).unwrap();
                    let original = point(&mut store, source, Vec3::new(1.0, 2.0, 3.0));
                    notices.lock().unwrap().clear();
                    let region = store.brep(dest).unwrap().infinite_region().unwrap();
                    let mut targets = SweepTargets {
                        vertices_same: Some(vec![Some((source, original))]),
                        ..Default::default()
                    };
                    let mut sweep = TopologySweep::new(TopologySweepOptions {
                        stitching: false,
                        ..Default::default()
                    });
                    sweep
                        .do_sweep(
                            &mut store,
                            &translation(),
                            Some(source),
                            Some((dest, region)),
                            &mut targets,
                        )
                        .unwrap();
                    let result = sweep
                        .get_to_same(Some(SweepEntity::Vertex(source, original)))
                        .unwrap();
                    let SweepEntity::Vertex(owner, v) = result else {
                        panic!("not a vertex")
                    };
                    assert_eq!(owner, dest);
                    let b = store.brep(dest).unwrap();
                    assert_eq!(b.vertices().len(), 1);
                    assert_eq!(b.shells().len(), 1);
                    let vertex = b.vertex(v).unwrap();
                    assert_eq!(vertex.point, Vec3::new(11.0, -2.0, 9.0));
                    assert_eq!(
                        vertex.tolerance,
                        store
                            .brep(source)
                            .unwrap()
                            .vertex(original)
                            .unwrap()
                            .tolerance
                    );
                    assert_eq!(
                        store.brep(source).unwrap().vertex(original).unwrap().point,
                        Vec3::new(1.0, 2.0, 3.0)
                    );
                    let shell = ShellId::from_index(0);
                    assert_eq!(b.shell(shell).unwrap().region, Some(region));
                    assert_eq!(vertex.vertexuses.len(), 1);
                    assert_eq!(
                        b.vertexuse(vertex.vertexuses[0]).unwrap().owner,
                        VertexuseOwner::Shell(Some(shell))
                    );
                    let vertex_key = store.object_ref(dest, EntityRef::Vertex(v)).unwrap();
                    assert!(notices
                        .lock()
                        .unwrap()
                        .iter()
                        .any(|(op, _)| *op == NotifyOperation::AddToBrep));
                    assert!(store.records.contains_key(&vertex_key.key));
                    assert_ne!(
                        vertex_key,
                        store
                            .object_ref(source, EntityRef::Vertex(original))
                            .unwrap()
                    );
                    assert_eq!(
                        store.kernel(source).unwrap().context.doing_boolean(),
                        source_flag
                    );
                    assert_eq!(
                        store.kernel(dest).unwrap().context.doing_boolean(),
                        dest_flag
                    );
                    assert!(store.take_cleanup_errors().is_empty());
                }
            }
        }
    }

    /// `sweep_edges_higher` is public and runs no `tag_profile` of its own: with tagging on,
    /// a caller's untagged edge (not a silhouette edge) is the caller's input.
    #[test]
    fn a_direct_tagging_edge_sweep_refuses_an_untagged_edge_as_input() {
        use crate::curve::line::Line;
        use crate::error::sweep::SweepFailure;
        use crate::error::ErrorKind;
        use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let source = store.create_brep(c).unwrap();
        let dest = store.create_brep(c).unwrap();
        let start = point(&mut store, source, Vec3::ZERO);
        let source_region = store.infinite_region(source).unwrap();
        let curve = Curve::from(Line::from_points(Vec3::ZERO, Vec3::X, 3));
        let interval = curve.natural_interval();
        let (edge, _) = store
            .make_wire_edge_vertex(
                (source, source_region),
                (source, start),
                curve,
                interval,
                OrientType::Same,
                Vec3::X,
            )
            .unwrap();
        let region = store.infinite_region(dest).unwrap();
        let mut sweep = TopologySweep {
            do_tagging: true,
            do_stitching: false,
            ..TopologySweep::default()
        };
        let e = sweep
            .sweep_edges_higher(&mut store, &translation(), (dest, region), &[Some(edge)])
            .unwrap_err();
        assert_eq!(e.kind(), ErrorKind::InvalidInput, "{e}");
        assert_eq!(
            e.sweep_failure(),
            Some(&SweepFailure::UntaggedEdge { edge: edge.1 })
        );
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR_NULL_POINTER));
    }

    #[test]
    fn higher_vertex_sweep_constructs_the_real_wire_and_preserves_contexts() {
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let source = store.create_brep(c).unwrap();
        let dest = store.create_brep(c).unwrap();
        let original = point(&mut store, source, Vec3::new(1., 2., 3.));
        let region = store.brep(dest).unwrap().infinite_region().unwrap();
        let mut targets = SweepTargets {
            vertices_higher: Some(vec![Some((source, original))]),
            ..Default::default()
        };
        let mut sweep = TopologySweep::new(TopologySweepOptions {
            stitching: false,
            ..Default::default()
        });
        sweep
            .do_sweep(
                &mut store,
                &translation(),
                Some(source),
                Some((dest, region)),
                &mut targets,
            )
            .unwrap();
        let Some(SweepEntity::Edge(owner, edge)) =
            sweep.get_to_higher(Some(SweepEntity::Vertex(source, original)))
        else {
            panic!("missing edge");
        };
        assert_eq!(owner, dest);
        let b = store.brep(dest).unwrap();
        assert_eq!(b.edges().len(), 1);
        assert_eq!(b.vertices().len(), 2);
        assert_eq!(b.shells().len(), 1);
        let e = b.edge(edge).unwrap();
        assert_eq!(
            b.vertex(e.vertices[0]).unwrap().point,
            Vec3::new(1., 2., 3.)
        );
        assert_eq!(
            b.vertex(e.vertices[1]).unwrap().point,
            Vec3::new(11., -2., 9.)
        );
        assert_eq!(e.edgeuses.len(), 2);
        // The append-only arena retains the initial shell's detached vertexuse.
        // Native GetVertexuses walks the live per-vertex owning lists instead.
        assert_eq!(
            b.vertices()
                .iter()
                .map(|(_, v)| v.vertexuses.len())
                .sum::<usize>(),
            2
        );
        let curve = e.curve.as_ref().unwrap();
        assert_eq!(
            curve
                .evaluate_point(store.kernel(dest).unwrap(), e.interval.mid())
                .unwrap(),
            Vec3::new(6., 0., 6.)
        );
        assert_eq!(
            curve.notify_key(),
            Some(store.curve_object((dest, edge)).unwrap().key)
        );
        assert!(!store.kernel(source).unwrap().context.doing_boolean());
    }

    #[test]
    fn body_borrows_preserve_actual_context_and_reject_aliases_and_stale_handles() {
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let a = store.create_brep(c).unwrap();
        let b = store.new_brep(a).unwrap();
        assert!(std::ptr::eq(
            store.kernel(a).unwrap(),
            store.kernel(b).unwrap()
        ));
        for (source, dest) in [(a, b), (b, a)] {
            store
                .with_breps_mut(source, dest, |k, s, d, _, _, _, env| {
                    k.tolerances.zone_tol_3d = 0.25;
                    assert!(env.context.is_some());
                    assert_ne!(s.key(), d.key());
                    d.set_editing_enabled(true);
                    Ok(())
                })
                .unwrap();
        }
        assert_eq!(store.kernel(a).unwrap().tolerances.zone_tol_3d, 0.25);
        assert!(store
            .with_breps_mut(a, a, |_, _, _, _, _, _, _| Ok(()))
            .is_err());
        store.delete_brep(a);
        store.delete_brep(a);
        assert!(store.brep(a).is_err());
        let next = store.new_brep(b).unwrap();
        assert_ne!(next, a);
        assert!(store.take_cleanup_errors().is_empty());
    }

    #[test]
    fn topology_marks_tags_and_native_cleanup_share_one_record_store() {
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let a = store.create_brep(c).unwrap();
        let v = point(&mut store, a, Vec3::ZERO);
        let value = SweepEntity::Vertex(a, v);
        let mark = store.lock_mark(a, ALL_MARKS).unwrap();
        store.mark(value, mark).unwrap();
        let key = store.object_ref(a, EntityRef::Vertex(v)).unwrap().key;
        assert!(store.records[&key].is_marked(&store.kernel(a).unwrap().context, mark));
        assert!(store.is_marked(value, mark).unwrap());
        let tag = TagData {
            primary_id: 42,
            ..Default::default()
        };
        store.add_tag(value, tag).unwrap();
        assert_eq!(store.tag(value).unwrap(), Some(tag));
        let attribute = store
            .attributes(a)
            .unwrap()
            .find_attribute(key, ids::TAG)
            .unwrap();
        store.unlock_mark(a, mark).unwrap();
        assert!(!store.kernel(a).unwrap().context.is_mark_locked(mark));
        let next = store.lock_mark(a, ALL_MARKS).unwrap();
        assert!(!store.is_marked(value, next).unwrap());
        store.unlock_mark(a, next).unwrap();
        store.remove_brep(a).unwrap();
        assert!(!store.attributes.is_live(attribute));
        assert!(!store.records.contains_key(&key));
    }

    #[test]
    fn primitive_access_uses_the_same_brep_and_runs_the_planar_face_constructor() {
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let b = store.create_brep(c).unwrap();
        store
            .with_primitive_brep(b, |k, b| {
                k.context.set_doing_boolean(true);
                b.set_editing_enabled(true);
                Ok(())
            })
            .unwrap();
        assert!(store.kernel(b).unwrap().context.doing_boolean());
        assert!(store.brep(b).unwrap().editing_enabled());
        store.delete_primitive_faces(b, &[]).unwrap();
        let region = store.brep(b).unwrap().infinite_region().unwrap();
        // `SmBrep::CreatePlanarFacesWith3DCurves` runs on this B-rep: without curves
        // there is no plane, so it fails with `SM_ERR` and leaves the B-rep empty.
        let mut curves = vec![None];
        let mut output = Vec::new();
        let error = store
            .planar_faces((b, region), &mut curves, 0.01, &mut output)
            .unwrap_err();
        assert!(!error.is_unported(), "{error:?}");
        assert_eq!(curves.len(), 1);
        assert!(output.is_empty());
        assert!(store.brep(b).unwrap().face_list().is_empty());
    }

    #[test]
    fn retained_hcr_scene_has_one_owner_and_is_released_with_its_handle() {
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let original = store.create_brep(c).unwrap();
        let scene = Brep::new_with_infinite_region().unwrap();
        let hcr = Hcr::from_scene(
            store.kernel(original).unwrap(),
            scene,
            &Axis2Placement::IDENTITY,
            Extent3d::new(),
            HcrOptions {
                approx_tol_3d: 0.01,
                ang_tol_rad: 0.1,
                display_seams: false,
                display_smooth_edges: false,
            },
        );
        let id = store.retain_hcr(original, hcr).unwrap();
        assert!(std::ptr::eq(
            store.hcr_session(id).unwrap().scene_brep(),
            store.brep(id).unwrap()
        ));
        assert_eq!(store.context_of(id).unwrap(), c);
        store.delete_brep(id);
        assert!(store.hcr_session(id).is_err());
        assert!(store.contains_brep(original));
    }

    #[test]
    fn inserted_bodies_bring_their_attributes_and_taken_bodies_take_them_back() {
        // #1462: a B-rep's own attributes join the shared store under the body's
        // identities, and a taken body carries the lists of its live objects again
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let mut raw = Brep::new_with_infinite_region().unwrap();
        let shell = raw.add_shell().unwrap();
        let f = raw.add_face(shell).unwrap();
        raw.add_attribute(
            EntityRef::Face(f),
            Attribute::long(10007, 7, Behavior::Copy),
        )
        .unwrap();
        let b = store.insert_brep(c, raw).unwrap();
        let key = store.object_ref(b, EntityRef::Face(f)).unwrap().key;
        let h = store
            .attributes(b)
            .unwrap()
            .find_attribute(key, 10007)
            .unwrap();
        assert_eq!(
            store.attributes(b).unwrap().get(h).unwrap().long_value(),
            Some(7)
        );
        let back = store.take_brep(b).unwrap();
        let a = back.find_attribute(EntityRef::Face(f), 10007).unwrap();
        assert_eq!(a.long_value(), Some(7));
        assert_eq!(back.entity_attributes(EntityRef::Face(f)).len(), 1);
    }

    #[test]
    fn face_collection_observes_the_same_persistent_marks_as_native_notifications() {
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let mut raw = Brep::new_with_infinite_region().unwrap();
        let shell = raw.add_shell().unwrap();
        let f = raw.add_face(shell).unwrap();
        let b = store.insert_brep(c, raw).unwrap();
        let mark = store.lock_mark(b, ALL_MARKS).unwrap();
        let mut faces = Vec::new();
        store.collect_faces((b, f), mark, &mut faces).unwrap();
        assert_eq!(faces, vec![f]);
        assert!(store.is_marked(SweepEntity::Face(b, f), mark).unwrap());
        let key = store.object_ref(b, EntityRef::Face(f)).unwrap().key;
        assert!(store.records[&key].is_marked(&store.kernel(b).unwrap().context, mark));
        store.collect_faces((b, f), mark, &mut faces).unwrap();
        assert!(faces.is_empty());
        store.unlock_mark(b, mark).unwrap();
    }

    #[test]
    fn curve_tags_are_separate_from_topology_and_foreign_owners_are_rejected() {
        use crate::curve::line::Line;
        use crate::topology::Edge;
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let mut raw = Brep::new_with_infinite_region().unwrap();
        let v1 = raw.add_vertex(Vec3::ZERO).unwrap();
        let v2 = raw.add_vertex(Vec3::X).unwrap();
        let edge = raw
            .add_edge_record(Edge {
                curve: Some(Curve::from(Line::from_points(Vec3::ZERO, Vec3::X, 3))),
                ..Edge::new([v1, v2])
            })
            .unwrap();
        let b = store.insert_brep(c, raw).unwrap();
        let curve_key = store.curve_object((b, edge)).unwrap().key;
        assert_ne!(
            curve_key,
            store.object_ref(b, EntityRef::Edge(edge)).unwrap().key
        );
        let curve_tag = TagData {
            primary_id: 11,
            ..Default::default()
        };
        let h = store
            .attributes_mut(b)
            .unwrap()
            .insert(Attribute::tag(ids::TAG, curve_tag, Behavior::Copy))
            .unwrap();
        store
            .attributes_mut(b)
            .unwrap()
            .add_attribute(curve_key, h)
            .unwrap();
        assert_eq!(store.curve_tag((b, edge)).unwrap(), Some(curve_tag));
        assert_eq!(store.tag(SweepEntity::Edge(b, edge)).unwrap(), None);
        assert!(store
            .insert_brep(c, store.brep(b).unwrap().clone_standing_for_self().unwrap())
            .is_err());
        store.remove_brep(b).unwrap();
        assert!(!store.attributes.is_live(h));
    }

    #[test]
    fn callback_scope_preserves_live_kernel_changes_and_restores_callbacks_on_error() {
        let mut store = SweepStore::owned();
        let notices = Arc::new(Mutex::new(Vec::new()));
        let mut k = Kernel::default();
        k.context
            .set_user_notify_callback(Some(Box::new(Log(notices.clone()))));
        let c = store.insert_kernel(k).unwrap();
        let b = store.create_brep(c).unwrap();
        let constructor_identity = store.object_ref(b, EntityRef::Brep(b)).unwrap();
        assert!(notices
            .lock()
            .unwrap()
            .iter()
            .any(|(op, caller)| *op == NotifyOperation::Construction
                && *caller == constructor_identity));
        let error: Result<()> = store.with_brep_mut(b, |k, b, _, env| {
            k.tolerances.zone_tol_3d = 0.3;
            k.context.set_doing_boolean(true);
            let r = b.infinite_region().unwrap();
            crate::topology::brep::p9::make_shell_vertex(b, Some(r), Vec3::ZERO, env)?;
            Err(SolidError::sm_err("injected after native allocation"))
        });
        assert!(error.is_err());
        assert_eq!(store.kernel(b).unwrap().tolerances.zone_tol_3d, 0.3);
        assert!(store.kernel(b).unwrap().context.doing_boolean());
        assert!(store
            .kernel(b)
            .unwrap()
            .context
            .user_notify_callback()
            .is_some());
        assert!(!notices.lock().unwrap().is_empty());
        assert_eq!(store.brep(b).unwrap().vertices().len(), 1);
        store
            .with_primitive_brep(b, |kernel, _| {
                assert!(kernel.context.user_notify_callback().is_some());
                Ok(())
            })
            .unwrap();
    }

    #[test]
    fn inserted_breps_record_face_tolerances_on_their_surfaces() {
        use crate::surface::plane::Plane;
        use crate::surface::surface::Surface;
        let mut raw = Brep::new_with_infinite_region().unwrap();
        let shell = raw.add_shell().unwrap();
        let face = raw.add_face(shell).unwrap();
        let record = raw.face_mut(face).unwrap();
        record.surface = Some(Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z)));
        record.tolerance = 2.5e-4;
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let b = store.insert_brep(c, raw).unwrap();
        let brep = store.brep(b).unwrap();
        let surface = brep.face(face).unwrap().surface.as_ref().unwrap();
        // the store owns the surface under the face: SmSurface::GetFace()->GetTolerance()
        assert_eq!(surface.face_zone_tol_3d().unwrap(), Some(2.5e-4));
    }

    #[test]
    fn axis_classification_reaches_the_native_face_boundary() {
        use crate::curve::line::Line;
        use crate::surface::plane::Plane;
        use crate::surface::surface::Surface;
        let mut raw = Brep::new_with_infinite_region().unwrap();
        let shell = raw.add_shell().unwrap();
        let face = raw.add_face(shell).unwrap();
        raw.face_mut(face).unwrap().surface =
            Some(Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z)));
        let mut store = SweepStore::owned();
        let c = store.insert_kernel(Kernel::default()).unwrap();
        let b = store.insert_brep(c, raw).unwrap();
        let axis = Curve::from(Line::from_points(Vec3::ZERO, Vec3::X, 3));
        let result = store.axis_inside_face((b, face), &axis);
        // the face has no loops: the interval's point classification
        // (SmFace::Point3DClassify) finds it outside
        assert!(matches!(result, Ok(false)), "{result:?}");
    }

    #[test]
    fn native_curve_identity_domains_do_not_mix_attributes_across_contexts() {
        use crate::curve::line::Line;
        use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
        let mut store = SweepStore::owned();
        let mut handles = Vec::new();
        for tag_id in [41, 73] {
            let context = store.insert_kernel(Kernel::default()).unwrap();
            let body = store.create_brep(context).unwrap();
            let start = point(&mut store, body, Vec3::ZERO);
            let region = store.infinite_region(body).unwrap();
            let curve =
                Curve::from(Line::create_line_segment(3, Vec3::ZERO, Vec3::X, None).unwrap());
            let interval = curve.natural_interval();
            let (edge, _) = store
                .make_wire_edge_vertex(
                    (body, region),
                    (body, start),
                    curve,
                    interval,
                    OrientType::Same,
                    Vec3::X,
                )
                .unwrap();
            let identity = store.curve_object(edge).unwrap();
            let attributes = store.attributes_mut(body).unwrap();
            let attribute = attributes
                .insert(Attribute::tag(
                    ids::TAG,
                    TagData {
                        primary_id: tag_id,
                        ..Default::default()
                    },
                    Behavior::Copy,
                ))
                .unwrap();
            attributes.add_attribute(identity.key, attribute).unwrap();
            handles.push((edge, identity, tag_id));
        }
        assert_ne!(
            handles[0].1.key, handles[1].1.key,
            "owned contexts share a geometry sequence, not their identity domains"
        );
        for (edge, identity, tag_id) in handles {
            assert_eq!(store.curve_object(edge).unwrap(), identity);
            assert_eq!(store.curve_tag(edge).unwrap().unwrap().primary_id, tag_id);
        }
    }
}

#[cfg(test)]
pub mod borrowed_tests {

    use super::*;
    use crate::geom::context::ALL_MARKS;
    use crate::topology::{Face, FaceuseId, LoopId, ShellId, Vertex, VertexId};
    pub(super) fn register<'a>(
        store: &mut SweepStore<'a>,
        context: ContextId,
        brep: &'a mut Brep,
    ) -> Result<BrepId> {
        let id = BrepId::from_index(*store.bodies.next);
        brep.set_key(
            store
                .identities
                .0
                .unwrap()
                .topology(id, EntityRef::Brep(id))
                .key,
        );
        store.register_brep(context, brep)
    }
    pub(super) struct Identities;
    impl SweepIdentities for Identities {
        fn source_lists(&self, b: BrepId, r: crate::topology::RegionId) -> Result<[ObjectRef; 2]> {
            Ok([30_u64, 31].map(|kind| ObjectRef {
                type_code: 0,
                key: ObjectKey((u64::from(b.index()) << 40) | (kind << 32) | u64::from(r.index())),
            }))
        }
        fn topology(&self, b: BrepId, e: EntityRef) -> ObjectRef {
            let (kind, index) = match e {
                EntityRef::Brep(i) => (0, i.index()),
                EntityRef::Shell(i) => (1, i.index()),
                EntityRef::Face(i) => (2, i.index()),
                EntityRef::Loop(i) => (3, i.index()),
                EntityRef::Edge(i) => (4, i.index()),
                EntityRef::Vertex(i) => (5, i.index()),
                EntityRef::Region(i) => (6, i.index()),
                EntityRef::Faceuse(i) => (7, i.index()),
                EntityRef::Loopuse(i) => (8, i.index()),
                EntityRef::Edgeuse(i) => (9, i.index()),
                EntityRef::Vertexuse(i) => (10, i.index()),
            };
            let type_code = match e {
                EntityRef::Brep(_) => 16011,
                EntityRef::Shell(_) => 16013,
                EntityRef::Face(_) => 16002,
                EntityRef::Loop(_) => 16003,
                EntityRef::Edge(_) => 16016,
                EntityRef::Vertex(_) => 16021,
                EntityRef::Region(_) => 16012,
                EntityRef::Faceuse(_) => 16022,
                EntityRef::Loopuse(_) => 16004,
                EntityRef::Edgeuse(_) => 16005,
                EntityRef::Vertexuse(_) => 16006,
            };
            ObjectRef {
                type_code,
                key: ObjectKey((u64::from(b.index()) << 40) | (kind << 32) | u64::from(index)),
            }
        }
        fn curve(&self, b: BrepId, e: EdgeId, _: &Curve) -> ObjectRef {
            ObjectRef {
                type_code: 11001,
                key: ObjectKey((u64::from(b.index()) << 40) | (20 << 32) | u64::from(e.index())),
            }
        }
        fn owned_auxiliary_objects(&self, _: BrepId, _: &Brep) -> Vec<ObjectKey> {
            Vec::new()
        }
    }
    #[test]
    fn borrowed_key_mismatch_rejected_without_consuming_handle() {
        let mut k = Kernel::default();
        let mut b = Brep::new();
        b.set_key(ObjectKey(991));
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = AttributeStore::new();
        let mut next = 15;
        let mut store = SweepStore::new(&Identities, &mut records, &mut attributes, &mut next);
        let c = store.register_kernel(&mut k).unwrap();
        assert!(store.register_brep(c, &mut b).is_err());
        assert_eq!(*store.bodies.next, 15);
        assert!(store.bodies.slots.is_empty());
    }
    #[test]
    fn adopted_bodies_keep_their_identities_and_can_be_taken_back() {
        let mut k = Kernel::default();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = AttributeStore::new();
        let mut next = 4;
        let mut store = SweepStore::new(&Identities, &mut records, &mut attributes, &mut next);
        let c = store.register_kernel(&mut k).unwrap();
        let id = BrepId::from_index(4);
        let mut wrong = Brep::new();
        wrong.set_key(ObjectKey(991));
        assert!(store.adopt_brep(c, wrong).is_err());
        let mut b = Brep::new_with_infinite_region().unwrap();
        b.set_key(Identities.topology(id, EntityRef::Brep(id)).key);
        b.set_tolerance(0.25);
        assert_eq!(store.adopt_brep(c, b).unwrap(), id);
        // nothing is re-keyed or registered for the adopted body
        assert_eq!(
            store.brep(id).unwrap().key(),
            Identities.topology(id, EntityRef::Brep(id)).key
        );
        assert!(store.records.is_empty());
        let b = store.take_brep(id).unwrap();
        assert_eq!(b.tolerance(), 0.25);
        assert!(!store.contains_brep(id));
        assert!(store.take_brep(id).is_err());
        // a store without caller identities cannot adopt
        let mut owned = SweepStore::owned();
        let c = owned.insert_kernel(Kernel::default()).unwrap();
        assert!(owned.adopt_brep(c, Brep::new()).is_err());
    }
    #[test]
    fn actual_shared_and_distinct_contexts_and_borrow_orders() {
        let mut k1 = Kernel::default();
        let mut k2 = Kernel::default();
        k1.context.set_doing_boolean(true);
        k1.tolerances.zone_tol_3d = 0.002;
        k2.tolerances.zone_tol_3d = 0.007;
        let mut a = Brep::new();
        let mut b = Brep::new();
        let mut c = Brep::new();
        a.set_editing_enabled(true);
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = AttributeStore::new();
        let mut next_handle = 0;
        let mut store =
            SweepStore::new(&Identities, &mut records, &mut attributes, &mut next_handle);
        let shared = store.register_kernel(&mut k1).unwrap();
        let distinct = store.register_kernel(&mut k2).unwrap();
        let a = register(&mut store, shared, &mut a).unwrap();
        let b = register(&mut store, shared, &mut b).unwrap();
        let c = register(&mut store, distinct, &mut c).unwrap();
        assert!(std::ptr::eq(
            store.kernel(a).unwrap(),
            store.kernel(b).unwrap()
        ));
        assert!(!std::ptr::eq(
            store.kernel(a).unwrap(),
            store.kernel(c).unwrap()
        ));
        for (source, destination) in [(a, c), (c, a), (a, b), (b, a)] {
            let expected = store.kernel(destination).unwrap().context.doing_boolean();
            let tolerance = store.kernel(destination).unwrap().tolerances.zone_tol_3d;
            store
                .with_breps_mut(source, destination, |k, src, dst, _, face, _, env| {
                    assert_eq!(k.context.doing_boolean(), expected);
                    assert_eq!(k.tolerances.zone_tol_3d, tolerance);
                    assert!(env.context.is_some());
                    assert_eq!(
                        face(FaceId::from_index(12)),
                        (env.key_of)(EntityRef::Face(FaceId::from_index(12)))
                    );
                    src.set_editing_enabled(true);
                    dst.set_editing_enabled(false);
                    Ok(())
                })
                .unwrap();
        }
        assert!(store
            .with_breps_mut(a, a, |_, _, _, _, _, _, _| Ok(()))
            .is_err());
        assert!(store
            .with_breps_mut(
                a,
                BrepId::from_index(u32::MAX),
                |_, _, _, _, _, _, _| Ok(())
            )
            .is_err());
        let error: Result<()> = store.with_brep_mut(a, |_, _, _, env| {
            assert!(env.context.is_some());
            Err(invalid("injected borrowed-adapter error"))
        });
        assert!(error.is_err());
        assert!(store.kernel(a).unwrap().context.doing_boolean());
    }
    #[test]
    fn retained_marks_partial_traversal_and_owned_cleanup() {
        let mut k = Kernel::default();
        let mut b = Brep::new();
        let mut face = Face::new(ShellId::from_index(0));
        face.loops.push(LoopId::from_index(99));
        face.faceuse = Some(FaceuseId::from_index(99));
        let f = b.add_face_record(face).unwrap();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = AttributeStore::new();
        let mut next_handle = 0;
        let mut store =
            SweepStore::new(&Identities, &mut records, &mut attributes, &mut next_handle);
        let ctx = store.register_kernel(&mut k).unwrap();
        let id = register(&mut store, ctx, &mut b).unwrap();
        let m = store.lock_mark(id, ALL_MARKS).unwrap();
        assert!(store.kernel(id).unwrap().context.is_mark_locked(m));
        let mut faces = vec![FaceId::from_index(77)];
        assert!(store.collect_faces((id, f), m, &mut faces).is_err());
        assert_eq!(faces, vec![f]);
        assert!(store.is_marked(SweepEntity::Face(id, f), m).unwrap());
        store.collect_faces((id, f), m, &mut faces).unwrap();
        assert!(faces.is_empty());
        // A notification-side record update is the next traversal's authority.
        store
            .with_brep_notifications(id, |_, env| {
                let key = (env.key_of)(EntityRef::Face(f)).key;
                env.records.insert(key, Topology::default());
                Ok(())
            })
            .unwrap();
        assert!(!store.is_marked(SweepEntity::Face(id, f), m).unwrap());
        assert!(store.collect_faces((id, f), m, &mut faces).is_err());
        assert_eq!(faces, vec![f]);
        let m2 = store.lock_mark(id, ALL_MARKS).unwrap();
        assert_ne!(m, m2);
        store.unlock_mark(id, m2).unwrap();
        assert!(store.kernel(id).unwrap().context.is_mark_locked(m));
        store.unlock_mark(id, m).unwrap();
        assert!(store
            .mark(SweepEntity::Vertex(id, VertexId::from_index(90)), m)
            .is_err());
        let owned = store.new_brep(id).unwrap();
        let v = store
            .brep_mut(owned)
            .unwrap()
            .add_vertex_record(Vertex::default())
            .unwrap();
        let value = SweepEntity::Vertex(owned, v);
        store
            .add_tag(
                value,
                TagData {
                    primary_id: 41,
                    ..TagData::default()
                },
            )
            .unwrap();
        store
            .add_tag(
                value,
                TagData {
                    primary_id: 42,
                    ..TagData::default()
                },
            )
            .unwrap();
        assert_eq!(store.tag(value).unwrap().unwrap().primary_id, 41);
        let (owner, topology) = entity(value);
        let key = store.object_ref(owner, topology).unwrap().key;
        store.records.insert(key, Topology::default());
        store.delete_brep(owned);
        store.delete_brep(owned);
        assert!(store.brep(owned).is_err());
        assert!(store.attributes.attributes(key).is_empty());
        assert!(!store.records.contains_key(&key));
        let later = store.new_brep(id).unwrap();
        assert!(later.index() > owned.index());
        store.delete_brep(id);
        assert!(store.brep(id).is_ok());
    }
}

#[cfg(test)]
pub mod bounding_box_tests {
use crate::methods::*;

    use super::borrowed_tests::{register, Identities};
    use super::*;
    use crate::curve::ellipse::{Ellipse, EllipseOptions};
    use crate::geom::{extent1d::Extent1d, extent2d::Extent2d, extent3d::Extent3d};
    use crate::math::{Point3, Vec3};
    use crate::nurbs::{b_spline_surface::BSplineSurface, math::CPoint};
    use crate::surface::surface::Surface;
    use crate::topology::brep::p5 as brep_p5;
    use crate::topology::brep::p8::{create_face_from_surface, FaceBuildEnv};
    use crate::topology::topology_traverser::Marks;
    use crate::topology::ShellId;

    #[test]
    fn borrowed_bounding_box_includes_curved_edge_and_honours_lock() {
        let mut k = Kernel::default();
        let mut b = Brep::new_with_infinite_region().unwrap();
        let circle = Ellipse::new_circle(
            &k,
            Point3::ZERO,
            Vec3::X,
            Vec3::Y,
            Extent1d::from_raw(0.0, 180.0),
            2.0,
            &EllipseOptions::default(),
        )
        .unwrap();
        let curve = Curve::from(circle);
        let interval = curve.natural_interval();
        brep_p5::create_wire_edge_from_curve(&mut k, &mut b, curve, interval).unwrap();
        let vertex = b.vertices().ids().next().unwrap();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attrs = AttributeStore::new();
        let mut next = 0;
        {
            let mut store = SweepStore::new(&Identities, &mut records, &mut attrs, &mut next);
            let context = store.register_kernel(&mut k).unwrap();
            let id = register(&mut store, context, &mut b).unwrap();
            let mut bbox = Extent3d::new();
            store.bounding_box(id, &mut bbox).unwrap();
            // Both end vertices are on y=0; the arc reaches y=2.
            assert!(bbox.max().y >= 2.0);
            store
                .with_brep_mut(id, |k, b, _, _| {
                    crate::query::brep::lock_bounding_box(k, b, false)
                })
                .unwrap();
            store
                .brep_mut(id)
                .unwrap()
                .vertex_mut(vertex)
                .unwrap()
                .point
                .x = 100.0;
            let locked = bbox;
            store.bounding_box(id, &mut bbox).unwrap();
            assert_eq!(bbox, locked);
        }
        assert_eq!(b.vertex(vertex).unwrap().point.x, 100.0);
    }

    #[test]
    fn borrowed_bounding_box_includes_trimmed_surface_interior() {
        let mut k = Kernel::default();
        let mut b = Brep::new_with_infinite_region().unwrap();
        let id = BrepId::from_index(0);
        b.set_key(Identities.topology(id, EntityRef::Brep(id)).key);
        let mut net = vec![vec![CPoint::new(0.0, 0.0, 0.0, 1.0); 3]; 3];
        for (i, row) in net.iter_mut().enumerate() {
            for (j, cp) in row.iter_mut().enumerate() {
                *cp = CPoint::new(
                    i as f64 * 3.0,
                    j as f64 * 2.0,
                    if i == 1 && j == 1 { 5.0 } else { 0.0 },
                    1.0,
                );
            }
        }
        let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let surface = Surface::from(
            BSplineSurface::from_data(2, 2, 2, 2, 5, 5, &net, &knots, &knots).unwrap(),
        );
        let domain = Extent2d::from_bounds(0.2, 0.25, 0.8, 0.75);
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attrs = AttributeStore::new();
        let face = {
            let key_of = |entity| Identities.topology(id, entity);
            let face_key = |face| key_of(EntityRef::Face(face));
            let mut env = NotifyEnv {
                records: &mut records,
                attributes: &mut attrs,
                context: None,
                key_of: &key_of,
            };
            let mut marks = Marks::default();
            create_face_from_surface(
                &mut k,
                &mut b,
                Some(surface),
                &domain,
                &mut FaceBuildEnv {
                    env: &mut env,
                    marks: &mut marks,
                    this_face: &face_key,
                },
            )
            .unwrap()
        };
        let before = format!("{b:?}");
        let mut next = 0;
        {
            let mut store = SweepStore::new(&Identities, &mut records, &mut attrs, &mut next);
            let context = store.register_kernel(&mut k).unwrap();
            let id = register(&mut store, context, &mut b).unwrap();
            let mut bbox = Extent3d::new();
            store.bounding_box(id, &mut bbox).unwrap();
            // The default loose surface box includes its elevated control point;
            // a vertex/edge-only approximation cannot reach this height.
            assert!(bbox.max().z >= 5.0);
        }
        assert_eq!(b.face(face).unwrap().uv_domain, domain);
        assert_eq!(b.face(face).unwrap().loops.len(), 1);
        assert_eq!(format!("{b:?}"), before);
    }

    #[test]
    fn bounding_box_replaces_empty_output_and_preserves_it_on_error() {
        let mut store = SweepStore::owned();
        let context = store.insert_kernel(Kernel::default()).unwrap();
        let id = store.create_brep(context).unwrap();
        let sentinel = Extent3d::from_point(Point3::new(11.0, 12.0, 13.0));
        let mut output = sentinel;
        store.bounding_box(id, &mut output).unwrap();
        assert_eq!(output, Extent3d::new());
        output = sentinel;
        assert!(store
            .bounding_box(BrepId::from_index(1234), &mut output)
            .is_err());
        assert_eq!(output, sentinel);
        store
            .brep_mut(id)
            .unwrap()
            .add_face_record(crate::topology::Face::new(ShellId::from_index(0)))
            .unwrap();
        let error = store.bounding_box(id, &mut output).unwrap_err();
        assert!(!error.is_unported());
        assert_eq!(output, sentinel);
        assert!(store.with_brep_mut(id, |_, _, _, _| Ok(())).is_ok());
    }
}

#[cfg(test)]
pub mod production_path_tests {

    use super::borrowed_tests::{register, Identities};
    use super::*;
    use crate::blend::hcr::HcrOptions;
    use crate::geom::axis2_placement::Axis2Placement;
    use crate::geom::extent3d::Extent3d;
    use crate::sweep::topology_sweep::engine::SweepTargets;
    use crate::sweep::topology_sweep::geometry::SweepGeometry;
    use crate::sweep::topology_sweep::{SweepGeometryCreation, TopologySweep};
    #[test]
    fn public_sweep_early_failure_restores_shared_and_distinct_flags() {
        for shared in [false, true] {
            let mut k1 = Kernel::default();
            let mut k2 = Kernel::default();
            k2.context.set_doing_boolean(true);
            let mut original = Brep::new_with_infinite_region().unwrap();
            let mut destination = Brep::new_with_infinite_region().unwrap();
            let mut records = crate::topology::topology::NotifyRecords::new();
            let mut attrs = AttributeStore::new();
            let mut next_handle = 0;
            let mut store =
                SweepStore::new(&Identities, &mut records, &mut attrs, &mut next_handle);
            let c1 = store.register_kernel(&mut k1).unwrap();
            let c2 = if shared {
                c1
            } else {
                store.register_kernel(&mut k2).unwrap()
            };
            let source = register(&mut store, c1, &mut original).unwrap();
            let dest = register(&mut store, c2, &mut destination).unwrap();
            let region = store.infinite_region(dest).unwrap();
            let before_source = store.kernel(source).unwrap().context.doing_boolean();
            let before_dest = store.kernel(dest).unwrap().context.doing_boolean();
            let mut targets = SweepTargets {
                faces_higher: Some(vec![Some((source, FaceId::from_index(123)))]),
                ..SweepTargets::default()
            };
            let error = TopologySweep::default()
                .do_sweep(
                    &mut store,
                    &SweepGeometry::Base(SweepGeometryCreation::default()),
                    Some(source),
                    Some((dest, region)),
                    &mut targets,
                )
                .unwrap_err();
            assert!(matches!(error, SolidError::NotFound { .. }));
            assert_eq!(
                store.kernel(source).unwrap().context.doing_boolean(),
                before_source
            );
            assert_eq!(
                store.kernel(dest).unwrap().context.doing_boolean(),
                before_dest
            );
            assert_eq!(
                store
                    .bodies
                    .slots
                    .iter()
                    .filter(|e| e
                        .as_ref()
                        .is_some_and(|e| !matches!(e.body, Body::Borrowed(_))))
                    .count(),
                0
            );
        }
    }
    #[test]
    fn hcr_scene_access_and_idempotent_release() {
        let mut k = Kernel::default();
        let mut original = Brep::new_with_infinite_region().unwrap();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attrs = AttributeStore::new();
        let mut next_handle = 0;
        let mut store = SweepStore::new(&Identities, &mut records, &mut attrs, &mut next_handle);
        let c = store.register_kernel(&mut k).unwrap();
        let original = register(&mut store, c, &mut original).unwrap();
        let hcr = Hcr::from_scene(
            store.kernel(original).unwrap(),
            Brep::new_with_infinite_region().unwrap(),
            &Axis2Placement::default(),
            Extent3d::new(),
            HcrOptions {
                approx_tol_3d: 0.01,
                ang_tol_rad: 0.02,
                display_seams: true,
                display_smooth_edges: true,
            },
        );
        let scene = store.retain_hcr(original, hcr).unwrap();
        assert!(std::ptr::eq(
            store.brep(scene).unwrap(),
            store.hcr_session(scene).unwrap().scene_brep()
        ));
        store.brep_mut(scene).unwrap().set_editing_enabled(true);
        assert!(store
            .hcr_session(scene)
            .unwrap()
            .scene_brep()
            .editing_enabled());
        store
            .with_breps_mut(scene, original, |_, s, d, _, _, _, _| {
                assert!(s.editing_enabled());
                assert!(!d.editing_enabled());
                Ok(())
            })
            .unwrap();
        store.delete_brep(scene);
        store.delete_brep(scene);
        assert!(store.hcr_session(scene).is_err());
        assert!(store.brep(scene).is_err());
        assert!(store.brep(original).is_ok());
    }
}

#[cfg(test)]
pub mod persistence_tests {

    use super::borrowed_tests::{register, Identities};
    use super::*;
    use crate::curve::line::Line;
    use crate::geom::context::{NotifyCallback, ALL_MARKS};
    use crate::geom::object::{self, NotifyOperation};
    use crate::math::Vec3;
    use crate::topology::{Edge, Vertex, VertexId};
    use std::sync::{
        atomic::{AtomicUsize, Ordering},
        Arc,
    };

    #[derive(Debug)]
    struct Counter(Arc<AtomicUsize>);
    impl NotifyCallback for Counter {
        fn execute(
            &mut self,
            _: NotifyOperation,
            _: ObjectRef,
            _: Option<ObjectRef>,
            _: Option<ObjectRef>,
            _: Option<ObjectRef>,
        ) -> Result<()> {
            self.0.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }
    }
    #[test]
    fn actual_callbacks_survive_early_error_and_mark_exhaustion_preserves_owner() {
        let calls = Arc::new(AtomicUsize::new(0));
        let mut k = Kernel::default();
        k.context
            .set_user_notify_callback(Some(Box::new(Counter(calls.clone()))));
        let mut foreign = MarkLock::new(
            std::slice::from_mut(&mut k.context),
            0,
            MarkType::Mark.code(),
        )
        .unwrap();
        let mut b = Brep::new();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attrs = AttributeStore::new();
        let mut next = 0;
        {
            let mut store = SweepStore::new(&Identities, &mut records, &mut attrs, &mut next);
            let c = store.register_kernel(&mut k).unwrap();
            let id = register(&mut store, c, &mut b).unwrap();
            let error: Result<()> = store.with_brep_mut(id, |_, _, _, env| {
                object::notify(
                    env.context.as_deref_mut(),
                    NotifyOperation::PreEdit,
                    (env.key_of)(EntityRef::Brep(id)),
                    None,
                    None,
                    None,
                );
                Err(invalid("injected borrowed-adapter error"))
            });
            assert!(error.is_err());
            store
                .with_brep_notifications(id, |_, env| {
                    object::notify(
                        env.context.as_deref_mut(),
                        NotifyOperation::PostEdit,
                        (env.key_of)(EntityRef::Brep(id)),
                        None,
                        None,
                        None,
                    );
                    Ok(())
                })
                .unwrap();
            assert_eq!(calls.load(Ordering::SeqCst), 2);
            assert!(store.lock_mark(id, MarkType::Mark.code()).is_err());
            assert!(store
                .kernel(id)
                .unwrap()
                .context
                .is_mark_locked(MarkType::Mark));
            let _owned = store.lock_mark(id, ALL_MARKS).unwrap();
        }
        assert!(k.context.is_mark_locked(MarkType::Mark));
        assert!(!k.context.is_mark_locked(MarkType::Mark2));
        assert!(k.context.user_notify_callback().is_some());
        foreign
            .release(std::slice::from_mut(&mut k.context))
            .unwrap();
    }
    struct StableOriginal {
        local: BrepId,
    }
    impl SweepIdentities for StableOriginal {
        fn source_lists(&self, b: BrepId, r: crate::topology::RegionId) -> Result<[ObjectRef; 2]> {
            Identities.source_lists(b, r)
        }
        fn topology(&self, b: BrepId, e: EntityRef) -> ObjectRef {
            Identities.topology(
                if b == self.local {
                    BrepId::from_index(0)
                } else {
                    b
                },
                e,
            )
        }
        fn curve(&self, _: BrepId, _: EdgeId, c: &Curve) -> ObjectRef {
            ObjectRef {
                type_code: c.type_code(),
                key: ObjectKey(900_000),
            }
        }
        fn owned_auxiliary_objects(&self, _: BrepId, _: &Brep) -> Vec<ObjectKey> {
            Vec::new()
        }
    }
    #[test]
    fn persistent_original_attributes_monotonic_handles_and_curve_identity() {
        let mut k = Kernel::default();
        let mut original = Brep::new();
        let v = original.add_vertex_record(Vertex::default()).unwrap();
        let mut edge = Edge::new([v, v]);
        edge.curve =
            Some(Line::from_points(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 3).into());
        let edge = original.add_edge_record(edge).unwrap();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attrs = AttributeStore::new();
        let mut next = 0;
        let old_temporary;
        let curve_tag = attrs
            .insert(Attribute::tag(
                ids::TAG,
                TagData {
                    primary_id: 73,
                    ..TagData::default()
                },
                Behavior::Copy,
            ))
            .unwrap();
        attrs.add_attribute(ObjectKey(900_000), curve_tag).unwrap();
        {
            let identities = StableOriginal {
                local: BrepId::from_index(next),
            };
            let mut store = SweepStore::new(&identities, &mut records, &mut attrs, &mut next);
            let c = store.register_kernel(&mut k).unwrap();
            let id = register(&mut store, c, &mut original).unwrap();
            store
                .add_tag(
                    SweepEntity::Vertex(id, v),
                    TagData {
                        primary_id: 81,
                        ..TagData::default()
                    },
                )
                .unwrap();
            assert_eq!(store.curve_tag((id, edge)).unwrap().unwrap().primary_id, 73);
            old_temporary = store.new_brep(id).unwrap();
            let temporary_v = store
                .brep_mut(old_temporary)
                .unwrap()
                .add_vertex_record(Vertex::default())
                .unwrap();
            store
                .add_tag(
                    SweepEntity::Vertex(old_temporary, temporary_v),
                    TagData::default(),
                )
                .unwrap();
        }
        let temporary_key = Identities
            .topology(old_temporary, EntityRef::Vertex(VertexId::from_index(0)))
            .key;
        assert!(attrs.attributes(temporary_key).is_empty());
        {
            let identities = StableOriginal {
                local: BrepId::from_index(next),
            };
            let mut store = SweepStore::new(&identities, &mut records, &mut attrs, &mut next);
            let c = store.register_kernel(&mut k).unwrap();
            let id = register(&mut store, c, &mut original).unwrap();
            assert_eq!(
                store
                    .tag(SweepEntity::Vertex(id, v))
                    .unwrap()
                    .unwrap()
                    .primary_id,
                81
            );
            assert_eq!(store.curve_tag((id, edge)).unwrap().unwrap().primary_id, 73);
            assert!(store.brep(old_temporary).is_err());
            let new = store.new_brep(id).unwrap();
            assert!(new.index() > old_temporary.index());
        }
        assert!(attrs.is_live(curve_tag));
    }
}

#[cfg(test)]
pub mod borrowed_wire_tests {

    use super::borrowed_tests::{register, Identities};
    use super::*;
    use crate::math::Vec3;
    use crate::sweep::topology_sweep::engine::SweepTargets;
    use crate::sweep::topology_sweep::geometry::SweepGeometry;
    use crate::sweep::topology_sweep::TopologySweep;
    use crate::sweep::trans_sweep_geometry::TranslationalSweepGeometry;
    #[test]
    fn public_translation_builds_a_wire_in_borrowed_shared_and_distinct_contexts() {
        for shared in [false, true] {
            let mut k1 = Kernel::default();
            let mut k2 = Kernel::default();
            let mut original = Brep::new_with_infinite_region().unwrap();
            let mut destination = Brep::new_with_infinite_region().unwrap();
            let v = original
                .add_vertex_record(crate::topology::Vertex::default())
                .unwrap();
            let mut records = crate::topology::topology::NotifyRecords::new();
            let mut attributes = AttributeStore::new();
            let mut next = 0;
            let mut store = SweepStore::new(&Identities, &mut records, &mut attributes, &mut next);
            let c1 = store.register_kernel(&mut k1).unwrap();
            let c2 = if shared {
                c1
            } else {
                store.register_kernel(&mut k2).unwrap()
            };
            let source = register(&mut store, c1, &mut original).unwrap();
            let dest = register(&mut store, c2, &mut destination).unwrap();
            let region = store.infinite_region(dest).unwrap();
            let mut sweep = TopologySweep {
                do_stitching: false,
                ..TopologySweep::default()
            };
            let mut targets = SweepTargets {
                vertices_higher: Some(vec![Some((source, v))]),
                ..SweepTargets::default()
            };
            let geometry = SweepGeometry::Translation(TranslationalSweepGeometry::new(Vec3::new(
                0.0, 0.0, 2.0,
            )));
            sweep
                .do_sweep(
                    &mut store,
                    &geometry,
                    Some(source),
                    Some((dest, region)),
                    &mut targets,
                )
                .unwrap();
            let result = store.brep(dest).unwrap();
            assert_eq!(result.vertices().len(), 2);
            assert_eq!(result.edges().len(), 1);
            assert_eq!(result.shells().len(), 1);
            let Some(SweepEntity::Vertex(owner, vertex)) =
                sweep.get_to_same(Some(SweepEntity::Vertex(source, v)))
            else {
                panic!("missing translated endpoint");
            };
            assert_eq!(owner, dest);
            assert_eq!(
                result.vertex(vertex).unwrap().point,
                Vec3::new(0.0, 0.0, 2.0)
            );
            let Some(SweepEntity::Edge(owner, edge)) =
                sweep.get_to_higher(Some(SweepEntity::Vertex(source, v)))
            else {
                panic!("missing swept edge");
            };
            assert_eq!(owner, dest);
            assert!(result.edge(edge).unwrap().vertices.contains(&vertex));
            assert_eq!(store.brep(source).unwrap().vertices().len(), 1);
            assert_eq!(store.brep(source).unwrap().shells().len(), 0);
            assert!(!store.kernel(source).unwrap().context.doing_boolean());
            assert!(!store.kernel(dest).unwrap().context.doing_boolean());
        }
    }
    #[test]
    fn borrowed_vertex_copies_keep_real_contexts_attributes_and_merge_mates() {
        use crate::geom::attribute::{Attribute, AttributeValue, Behavior};
        for shared in [false, true] {
            let (mut source_kernel, mut destination_kernel) =
                (Kernel::default(), Kernel::default());
            let mut source_body = Brep::new_with_infinite_region().unwrap();
            let mut destination_body = Brep::new_with_infinite_region().unwrap();
            let (mut records, mut attributes, mut next) = (
                crate::topology::topology::NotifyRecords::new(),
                AttributeStore::new(),
                29,
            );
            let mut store = SweepStore::new(&Identities, &mut records, &mut attributes, &mut next);
            let source_context = store.register_kernel(&mut source_kernel).unwrap();
            let destination_context = if shared {
                source_context
            } else {
                store.register_kernel(&mut destination_kernel).unwrap()
            };
            let source = register(&mut store, source_context, &mut source_body).unwrap();
            let destination =
                register(&mut store, destination_context, &mut destination_body).unwrap();
            let region = store.infinite_region(source).unwrap();
            let vertex = store
                .make_shell_vertex((source, region), Vec3::new(1., 2., 3.))
                .unwrap()
                .1
                 .1;
            let source_key = store
                .object_ref(source, EntityRef::Vertex(vertex))
                .unwrap()
                .key;
            let attribute = store
                .attributes_mut(source)
                .unwrap()
                .insert(Attribute::long(8765, 42, Behavior::Reference))
                .unwrap();
            store
                .attributes_mut(source)
                .unwrap()
                .add_attribute(source_key, attribute)
                .unwrap();
            let copied = store.copy_vertices(source, &[vertex], destination).unwrap()[0];
            let destination_key = store
                .object_ref(destination, EntityRef::Vertex(copied))
                .unwrap()
                .key;
            assert_ne!(source_key, destination_key);
            assert_eq!(
                store
                    .brep(destination)
                    .unwrap()
                    .vertex(copied)
                    .unwrap()
                    .point,
                Vec3::new(1., 2., 3.)
            );
            assert_eq!(
                store
                    .attributes(destination)
                    .unwrap()
                    .find_attribute(destination_key, 8765),
                Some(attribute)
            );
            assert_eq!(
                store
                    .attributes(source)
                    .unwrap()
                    .get(attribute)
                    .unwrap()
                    .value(),
                &AttributeValue::Long(42)
            );
            let merge = store
                .new_merge(source, destination, source, 0.01, 0.1)
                .unwrap();
            store
                .merge_relations(merge)
                .unwrap()
                .vertices
                .record(copied, vertex)
                .unwrap();
            store
                .copy_faces(source, &[], destination, merge, &mut BTreeMap::new())
                .unwrap();
            assert_eq!(
                store.merge_relations(merge).unwrap().vertices.other(copied),
                Some(vertex)
            );
            store.delete_merge(merge);
            store.delete_brep(source);
            store.delete_brep(destination);
            assert!(store.contains_brep(source));
            assert!(store.contains_brep(destination));
            drop(store);
            assert_eq!(attributes.find_attribute(source_key, 8765), Some(attribute));
            assert_eq!(
                attributes.find_attribute(destination_key, 8765),
                Some(attribute)
            );
            assert_eq!(next, 31);
        }
    }
}
