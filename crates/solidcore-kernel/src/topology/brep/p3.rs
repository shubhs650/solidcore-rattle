// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p3` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry6::topology::brep::p3::*;
pub use ::solidcore_geometry10::topology::brep::p3::*;
pub use ::solidcore_brep1::topology::brep::p3::*;
pub use ::solidcore_brep2::topology::brep::p3::*;
pub use ::solidcore_brep3::topology::brep::p3::*;
pub use ::solidcore_brep4::topology::brep::p3::*;
pub use ::solidcore_brep6::topology::brep::p3::*;
pub use ::solidcore_brep7::topology::brep::p3::*;

use std::borrow::Cow;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeHandle, ObjectKey};
use crate::geom::context::{
    is_reserved_key, Context, IdentitySlot, MarkLock, MarkType, ALL_MARKS, MAX_BREP_SERIAL,
    TOPOLOGY_KEY_BASE,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p1::OffsetParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1;
use crate::topology::brep::p2::{self, NotifyArg, OldSurface};
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edge::{self, NotifyEnv, SetCurveOptions};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology as topo;
use crate::topology::topology_traverser::{self as tt, Entity, FaceTraversalMarks, Marks};
use crate::topology::trimming_tools;
use crate::topology::{
    vertex, vertexuse, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId,
    LoopuseStart, Region, RegionId, ShellId, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

// ---- unported callees -----------------------------------------------------------------------

// ---- shells and regions (topology.shell) ----------------------------------------------------

// `SmBoolean` `TRUE`.
use crate::error::SM_TRUE as TRUE;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;

    /// One ray of `orient_ray_votes`: its distinct face hits less the one at its start, odd
    /// inside, as upstream counts them; a limit root at the start does not stop it, a limit
    /// root off the start makes the ray decide nothing.
    #[test]
    fn a_limit_root_off_the_ray_start_votes_nothing() {
        let (limit, plain) = (true, false);
        let start = Point3::new(1.0, 2.0, 3.0);
        let at = |x: f64| Point3::new(1.0 + x, 2.0, 3.0);
        let tol = 1e-6;
        assert_eq!(
            ray_inside(&[(start, limit), (at(4.0), plain)], start, tol),
            Some(true)
        );
        assert_eq!(
            ray_inside(
                &[
                    (start, plain),
                    (at(4.0), plain),
                    (at(4.0 + 1e-7), plain),
                    (at(6.0), plain)
                ],
                start,
                tol
            ),
            Some(false)
        );
        assert_eq!(ray_inside(&[(at(4.0), plain)], start, tol), Some(false));
        assert_eq!(
            ray_inside(&[(start, plain), (at(4.0), limit)], start, tol),
            None
        );
        assert_eq!(
            ray_inside(&[(at(5e-7), limit), (at(2.0), plain)], start, tol),
            Some(true)
        );
    }

    /// `TurnToNURBS`' copy of a B-spline kind surface (`new SmBSplineSurface(*pBSS)`)
    /// and its offset arm's `ApproximateOffsetSurface` read the NURB through
    /// `GetOrCreateGwNurbPointer`: a bounded plane built without `MakeNurb` gets its
    /// NURB and domain, not the empty B-spline part.
    #[test]
    fn retained_face_deletion_uses_real_marks_body_callbacks_and_failure_prefix() {
        use crate::geom::attribute::{ids, Attribute, AttributeStore, Behavior};
        use crate::topology::edge::notification_test_support as callbacks;

        for fail_after_notifications in [false, true] {
            let mut k = Kernel::default();
            let mut b = crate::primitive::api_primitives::create_box(
                &mut k,
                Point3::ZERO,
                10.0,
                20.0,
                30.0,
            )
            .unwrap();
            b.set_editing_enabled(true);
            let legacy_key = b.key();
            let serial = b.notify_serial().unwrap();
            let key_of = |entity| topology_ref(serial, entity);
            let body = key_of(EntityRef::Brep(crate::topology::BrepId::from_index(0)));
            assert_ne!(legacy_key, body.key);
            let face = b.face_list()[0];
            let face_ref = key_of(EntityRef::Face(face));
            let face_vertices =
                crate::topology::face::p4::vertices(&b, face, None, false, None).unwrap();
            if fail_after_notifications {
                // Defined NER after the actual public-edit notification prefix.
                b.face_mut(face).unwrap().faceuse = None;
            }
            let mut records = crate::topology::topology::NotifyRecords::new();
            seed_records(&mut records, &b, &key_of);
            records.get_mut(&face_ref.key).unwrap().set_user_index1(73);
            let mut attributes = AttributeStore::default();
            let marker = attributes
                .insert(Attribute::long(ids::USER_1, 917, Behavior::Reference))
                .unwrap();
            attributes.add_attribute(body.key, marker).unwrap();
            let events = callbacks::install(&mut k.context);
            k.context.set_doing_boolean(true);
            let mut outer =
                MarkLock::new(core::slice::from_mut(&mut k.context), 0, ALL_MARKS).unwrap();
            let outer_type = outer.mark_type();
            let outer_value = k.context.current_mark(outer_type);
            let nested_before = k.context.current_mark(MarkType::Mark2);
            let result = Context::with_notification_context(&mut k, |k, context| {
                let mut env = NotifyEnv {
                    records: &mut records,
                    attributes: &mut attributes,
                    context: Some(context),
                    key_of: &key_of,
                };
                delete_face_with_body_identity(
                    k,
                    &mut b,
                    &mut env,
                    face,
                    DeleteFaceOptions::default(),
                    body,
                )
            })
            .unwrap();
            assert!(k.context.is_mark_locked(outer_type));
            assert_eq!(k.context.current_mark(outer_type), outer_value);
            assert!(!k.context.is_mark_locked(MarkType::Mark2));
            assert!(!k.context.is_mark_locked(MarkType::Mark3));
            if fail_after_notifications {
                let e = result.as_ref().unwrap_err();
                assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
                assert!(
                    e.topology_failure() == Some(&TopologyFailure::Defect { why: FACE_NO_UP_FU }),
                    "{e:?}"
                );
                assert!(b.face(face).is_ok());
                assert_eq!(records[&face_ref.key].user_index1(), 73);
                assert_eq!(k.context.current_mark(MarkType::Mark2), nested_before);
            } else {
                result.unwrap();
                assert!(!b.face_list().contains(&face));
                assert!(k.context.current_mark(MarkType::Mark2) > nested_before);
                assert!(records
                    .values()
                    .any(|record| record.get_mark(MarkType::Mark2) > 0));
                // the records keep the walk's answer: the deleted face's vertices, all still
                // joined to the shell, are marked (#6478: the walk ends once they are, so it
                // need not mark every face left in the shell)
                assert_eq!(face_vertices.len(), 4);
                assert!(face_vertices.iter().all(|&v| {
                    records[&key_of(EntityRef::Vertex(v)).key]
                        .is_marked(&k.context, MarkType::Mark2)
                }));
            }
            outer
                .release(core::slice::from_mut(&mut k.context))
                .unwrap();
            assert_eq!(b.key(), legacy_key);
            assert_eq!(attributes.users(marker).unwrap(), &[body.key]);
            assert!(k.context.doing_boolean());
            callbacks::assert_installed(&k.context, &events);
            let events = events.lock().unwrap();
            assert!(events.len() >= 6);
            for pair in events.chunks_exact(2) {
                assert_eq!(pair[0].callback, "user");
                assert_eq!(pair[1].callback, "system");
                assert_eq!(pair[0].caller, pair[1].caller);
                assert_eq!(pair[0].operation, pair[1].operation);
                assert_eq!(pair[0].data, pair[1].data);
            }
            assert_eq!(events[0].caller, body);
            assert_eq!(events[0].operation, NotifyOperation::PreEdit);
            assert_eq!(events[0].data, [Some(body), None, None]);
            assert_eq!(events[2].caller, face_ref);
            assert_eq!(events[2].operation, NotifyOperation::PreEdit);
            assert_eq!(events[4].caller, body);
            assert_eq!(events[4].operation, NotifyOperation::RmFromBrep);
            assert_eq!(events[4].data, [Some(face_ref), Some(body), None]);
            for event in events
                .iter()
                .filter(|event| event.caller.type_code == body.type_code)
            {
                assert_eq!(event.caller, body);
                match event.operation {
                    NotifyOperation::PreEdit => assert_eq!(event.data[0], Some(body)),
                    NotifyOperation::RmFromBrep => assert_eq!(event.data[1], Some(body)),
                    NotifyOperation::MergeInBrep => assert_eq!(event.data[2], Some(body)),
                    _ => (),
                }
            }
            assert!(!events.iter().any(|event| event.caller.key == legacy_key));
        }
    }

    #[test]
    fn lazy_plane_gets_its_nurb_before_the_copy() {
        use crate::geom::extent2d::Extent2d;
        use crate::geom::vector2d::Vec2;
        use crate::surface::plane::Plane;
        let k = Kernel::default();
        let dom = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let plane = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1.0, 1.0), &dom);
        let s = Surface::from(plane);
        let SurfaceKind::Plane(p) = s.kind() else {
            panic!("not a plane")
        };
        assert!(p.base().gw_nurb().is_none());
        let with = with_nurb(&k, &s).unwrap().unwrap();
        assert!(with.gw_nurb().is_some());
        let d = with.natural_uv_domain();
        assert!(d.max().x > d.min().x && d.max().y > d.min().y);
        // another kind has no B-spline part
        assert!(with_nurb(&k, &Surface::from(BSplineSurface::new()))
            .unwrap()
            .is_some());
    }

    /// An object an edit makes has no record in the caller's map yet; the first
    /// notification that names it gives it its default `SmTopology` record (upstream's
    /// constructor makes one), so `SM_NO_MERGE_IN_BREP` of two such vertices works.
    #[test]
    fn new_objects_get_their_records_when_notified() {
        let mut b = Brep::new();
        let v0 = b.add_vertex(Vec3::ZERO).unwrap();
        let v1 = b.add_vertex(Vec3::X).unwrap();
        let r = with_env(|env| {
            assert!(env.records.is_empty());
            let r = brep_notify(
                &b,
                env,
                NotifyOperation::MergeInBrep,
                [
                    arg(EntityRef::Vertex(v0)),
                    arg(EntityRef::Vertex(v1)),
                    brep_arg(&b),
                ],
            );
            for v in [v0, v1] {
                assert!(env
                    .records
                    .contains_key(&(env.key_of)(EntityRef::Vertex(v)).key));
            }
            r
        });
        r.unwrap();
    }

    /// Every curve object gets an identity of its own from the issuing context: a curve
    /// keeps it; a copy (a new object, as a replacement curve) gets another; the keys
    /// are in the geometry range.
    #[test]
    fn curve_identities_are_distinct() {
        use crate::curve::line::Line;
        let mut ctx = Context::default();
        let mut c0 = Curve::from(Line::from_points(Vec3::ZERO, Vec3::X, 3));
        let mut c1 = Curve::from(Line::from_points(Vec3::ZERO, Vec3::Y, 3));
        let (r0, r1) = (
            curve_identity(&mut ctx, &mut c0).unwrap(),
            curve_identity(&mut ctx, &mut c1).unwrap(),
        );
        assert_ne!(r0.key, r1.key);
        assert_eq!(curve_identity(&mut ctx, &mut c0).unwrap(), r0);
        let mut copy = c0.clone();
        assert_eq!(copy.notify_key(), None);
        let rc = curve_identity(&mut ctx, &mut copy).unwrap();
        assert!(rc.key != r0.key && rc.key != r1.key);
        assert!(r0.key.0 >= crate::geom::context::GEOMETRY_KEY_BASE);
    }

    /// Binding moves the caller's unowned curve in with its identity (upstream binds
    /// that object), so a second wire edge needs a curve value of its own: a copy, a
    /// new object with a key of its own.
    #[test]
    fn bound_curves_never_share_a_key() {
        use crate::curve::line::Line;
        use crate::topology::Edge;
        let mut k = Kernel::default();
        let mut b = Brep::new();
        let edge = |b: &mut Brep| {
            b.add_edge_record(Edge {
                vertices: [VertexId::from_index(0); 2],
                edgeuses: Vec::new(),
                interval: Extent1d::from_min_max(0.0, 1.0),
                tolerance: 1e-6,
                curve: None,
            })
            .unwrap()
        };
        let (e1, e2) = (edge(&mut b), edge(&mut b));
        let mut c = Curve::from(Line::from_points(Vec3::ZERO, Vec3::X, 3));
        let original = curve_identity(&mut k.context, &mut c).unwrap();
        let second_use = c.clone();
        with_env(|env| bind_wire_curve(&mut k, &mut b, env, e1, c)).unwrap();
        with_env(|env| bind_wire_curve(&mut k, &mut b, env, e2, second_use)).unwrap();
        let key = |b: &Brep, e| {
            b.edge(e)
                .unwrap()
                .curve
                .as_ref()
                .and_then(Curve::notify_key)
        };
        assert_eq!(key(&b, e1), Some(original.key));
        assert!(key(&b, e2).is_some() && key(&b, e2) != key(&b, e1));
    }

    /// A key is only valid in the domain that issued it: a curve keyed by C1 that then
    /// meets C2 gets a key of C2's domain, so it never shares one with a curve C2 keyed
    /// itself, even though both domains count from the start.
    #[test]
    fn curve_keys_belong_to_their_context() {
        use crate::curve::line::Line;
        let (mut c1, mut c2) = (Context::default(), Context::default());
        let mut a = Curve::from(Line::from_points(Vec3::ZERO, Vec3::X, 3));
        let mut b = Curve::from(Line::from_points(Vec3::ZERO, Vec3::Y, 3));
        let a1 = curve_identity(&mut c1, &mut a).unwrap();
        let a2 = curve_identity(&mut c2, &mut a).unwrap();
        let b2 = curve_identity(&mut c2, &mut b).unwrap();
        assert_ne!(a2.key, b2.key);
        // (C2 gave A its own first key, which has C1's first number but C2's domain)
        assert_eq!(a1.key, a2.key);
        assert_eq!(curve_identity(&mut c2, &mut a).unwrap(), a2);
    }

    /// Every key a notify callback got, in order.
    type Seen = std::sync::Arc<std::sync::Mutex<Vec<ObjectRef>>>;

    #[derive(Debug)]
    struct Rec(Seen);

    impl crate::geom::context::NotifyCallback for Rec {
        fn execute(
            &mut self,
            _operation: NotifyOperation,
            caller: ObjectRef,
            data1: Option<ObjectRef>,
            data2: Option<ObjectRef>,
            data3: Option<ObjectRef>,
        ) -> Result<()> {
            let mut seen = self.0.lock().unwrap();
            seen.extend([Some(caller), data1, data2, data3].into_iter().flatten());
            Ok(())
        }
    }

    /// A context whose user callback records every key it is given.
    fn recording_context() -> (Context, Seen) {
        let seen = Seen::default();
        let mut ctx = Context::default();
        ctx.set_user_notify_callback(Some(Box::new(Rec(std::sync::Arc::clone(&seen)))));
        (ctx, seen)
    }

    /// A caller's identities: kind and index, `bit` set to tell a second B-rep apart
    /// (as a caller names its own objects; every key is below the kernel's range).
    fn caller_key(e: EntityRef, bit: u64) -> ObjectRef {
        let r = default_ref(e);
        ObjectRef {
            type_code: r.type_code,
            key: ObjectKey(r.key.0 | bit),
        }
    }

    /// Kind and index (`(kind << 32) | index`), with the class type code.
    fn default_ref(e: EntityRef) -> ObjectRef {
        let r = topology_ref(0, e);
        ObjectRef {
            type_code: r.type_code,
            key: ObjectKey(r.key.0 & !TOPOLOGY_KEY_BASE),
        }
    }

    fn dest_key(e: EntityRef) -> ObjectRef {
        caller_key(e, 0)
    }

    fn source_key(e: EntityRef) -> ObjectRef {
        caller_key(e, 1 << 40)
    }

    /// `SqueezeEdge` of the chain's first edge into its first vertex, notified through
    /// `ctx` (`env.context`) under the caller's identities; returns the keys `ctx`'s
    /// callback got.
    fn squeeze_through(k: &mut Kernel, ctx: &mut Context, seen: &Seen) -> Vec<ObjectKey> {
        let (mut b, [a, _, _], [e0, _]) = test_support::wire_chain(true);
        let first = seen.lock().unwrap().len();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = crate::geom::attribute::AttributeStore::default();
        let mut env = NotifyEnv {
            records: &mut records,
            attributes: &mut attributes,
            context: Some(ctx),
            key_of: &dest_key,
        };
        squeeze_edge(k, &mut b, &mut env, e0, a).unwrap();
        let all = seen.lock().unwrap();
        all.get(first..).unwrap().iter().map(|r| r.key).collect()
    }

    fn geometry_keys(v: &[ObjectKey]) -> Vec<ObjectKey> {
        v.iter()
            .copied()
            .filter(|x| x.0 >= crate::geom::context::GEOMETRY_KEY_BASE)
            .collect()
    }

    /// R1: geometry identities come from the one context the notifications go through,
    /// not the kernel's: one callback, edits in two kernels (both counting from the
    /// start), and no curve key of the first edit comes back for the second's.
    #[test]
    fn one_context_issues_the_identities_of_edits_in_two_kernels() {
        let (mut ctx, seen) = recording_context();
        let (mut k1, mut k2) = (Kernel::default(), Kernel::default());
        let one = geometry_keys(&squeeze_through(&mut k1, &mut ctx, &seen));
        let two = geometry_keys(&squeeze_through(&mut k2, &mut ctx, &seen));
        assert!(!one.is_empty() && !two.is_empty(), "{one:?}");
        assert!(two.iter().all(|x| !one.contains(x)), "{one:?} {two:?}");
    }

    /// Setter: a caller key in the kernel's range is refused before anything changes,
    /// so `Brep::set_key` (the one setter) cannot take a kernel-named B-rep's identity;
    /// a clone (the only other way to duplicate an object) starts with no identity.
    #[test]
    fn caller_keys_cannot_take_a_kernel_identity() {
        let (mut ctx, _seen) = recording_context();
        let mut k = Kernel::default();
        let (mut b1, [a, _, _], [e0, _]) = test_support::wire_chain(true);
        let mut b2 = b1.clone_standing_for_self().unwrap();
        let serial = notify_serial(&mut ctx, &mut b1).unwrap();
        // b2 claims b1's kernel identities, for itself and for its objects
        b2.set_key(topology_ref(serial, brep_entity()).key);
        let forged = move |e: EntityRef| topology_ref(serial, e);
        let edges = b2.edges().len();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = crate::geom::attribute::AttributeStore::default();
        for key_of in [&forged as &dyn Fn(EntityRef) -> ObjectRef, &dest_key] {
            let mut env = NotifyEnv {
                records: &mut records,
                attributes: &mut attributes,
                context: Some(&mut ctx),
                key_of,
            };
            let r = squeeze_edge(&mut k, &mut b2, &mut env, e0, a);
            assert_eq!(r, Err(RESERVED_KEY));
        }
        assert_eq!(b2.edges().len(), edges);
        assert!(records.is_empty());
        // a key in the geometry range is refused the same way
        b2.set_key(ObjectKey(0));
        let curve_key = |_: EntityRef| ObjectRef {
            type_code: 0,
            key: ObjectKey(crate::geom::context::GEOMETRY_KEY_BASE | 1),
        };
        let mut env = NotifyEnv {
            records: &mut records,
            attributes: &mut attributes,
            context: Some(&mut ctx),
            key_of: &curve_key,
        };
        assert_eq!(
            squeeze_edge(&mut k, &mut b2, &mut env, e0, a),
            Err(RESERVED_KEY)
        );
        // copies are other objects: no serial, no curve key
        assert_eq!(b1.clone_standing_for_self().unwrap().notify_serial(), None);
        let curve = b1.edge(e0).unwrap().curve.clone().unwrap();
        assert_eq!(curve.notify_key(), None);
    }

    /// C-M1 / C-M2: the records and attributes a caller keeps under its own keys are
    /// what a copy or a merge carries (`SM_NO_COPY`), every time: the source's
    /// identities are the caller's, not re-issued per call. The B-rep's attribute
    /// under its key reaches the copy (the construction's `SM_NO_COPY`).
    #[test]
    fn copies_and_merges_carry_the_callers_records_and_attributes() {
        use crate::geom::attribute::{Attribute, Behavior};
        let mut k = Kernel::default();
        let (mut src, _, [e0, _]) = test_support::wire_chain(true);
        src.set_key(ObjectKey(100));
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = crate::geom::attribute::AttributeStore::default();
        let edge = source_key(EntityRef::Edge(e0)).key;
        let mut t = topo::Topology::new();
        t.set_all_flags(256);
        t.set_user_index1(73);
        records.insert(edge, t);
        for (obj, id) in [(edge, 5), (src.key(), 6)] {
            let h = attributes
                .insert(Attribute::long(id, 1, Behavior::Copy))
                .unwrap();
            attributes.add_attribute(obj, h).unwrap();
        }
        let mut env = NotifyEnv {
            records: &mut records,
            attributes: &mut attributes,
            context: None,
            key_of: &dest_key,
        };
        let copy = copy_brep(&mut k, &mut env, &src, &source_key, None, None, true, false).unwrap();
        let mut dest = Brep::new();
        let inf = dest.add_region_record(Region::default()).unwrap();
        dest.set_infinite_region(Some(inf));
        dest.pre_insert_region(inf).unwrap();
        // (dest's objects are told apart from the copy's: another caller key space)
        let dest_key2 = |e: EntityRef| caller_key(e, 2 << 40);
        env.key_of = &dest_key2;
        for _ in 0..2 {
            merge_brep(
                &mut k,
                &mut env,
                &mut dest,
                &src,
                &source_key,
                None,
                None,
                false,
            )
            .unwrap();
        }
        let carried = |records: &crate::topology::topology::NotifyRecords,
                       b: &Brep,
                       key_of: &dyn Fn(EntityRef) -> ObjectRef| {
            b.edges()
                .ids()
                .filter(|&x| {
                    records
                        .get(&key_of(EntityRef::Edge(x)).key)
                        .is_some_and(|r| r.user_index1() == 73 && r.all_flags() == 256)
                })
                .count()
        };
        assert_eq!(carried(env.records, &copy, &dest_key), 1);
        assert_eq!(carried(env.records, &dest, &dest_key2), 2);
        let attributed = dest
            .edges()
            .ids()
            .filter(|&x| {
                env.attributes
                    .find_attribute(dest_key2(EntityRef::Edge(x)).key, 5)
                    .is_some()
            })
            .count();
        assert_eq!(attributed, 2);
        assert!(env.attributes.find_attribute(copy.key(), 6).is_some());
        // the source's own state is untouched
        assert_eq!(env.records[&edge].user_index1(), 73);
    }

    /// C-M3 / P4: a lent edit nested in another is refused before anything changes:
    /// the B-rep, its serial and the callbacks stay as they were, and the outer edit
    /// still notifies the kernel's callback.
    #[test]
    fn nested_lent_edits_are_refused() {
        let mut k = Kernel::default();
        let seen = Seen::default();
        k.context
            .set_user_notify_callback(Some(Box::new(Rec(std::sync::Arc::clone(&seen)))));
        let (mut b, [a, _, _], [e0, _]) = test_support::wire_chain(true);
        let r = with_kernel_callbacks(&mut k, &mut b, |k, b, env| {
            let serial = b.notify_serial();
            let key = b.key();
            let inner = with_kernel_callbacks(k, b, |k, b, env| squeeze_edge(k, b, env, e0, a));
            assert!(
                matches!(inner, Err(SolidError::InvalidInput { .. })),
                "{inner:?}"
            );
            // nor can the public lease calls swap the lent context's placeholder
            assert!(k.context.take_notify_lease().is_err());
            let mut other = Context::default();
            let lease = other.take_notify_lease().unwrap();
            assert!(k.context.restore_notify_lease(lease).is_err());
            // (the edge is still there: its uses are kept)
            assert!(!b.edge(e0).unwrap().edgeuses.is_empty());
            assert_eq!((b.notify_serial(), b.key()), (serial, key));
            squeeze_edge(k, b, env, e0, a)
        });
        r.unwrap();
        assert!(!seen.lock().unwrap().is_empty());
        assert!(k.context.user_notify_callback().is_some());
        // and the kernel context issues again once the lend is over
        let (mut b2, [a2, _, _], [e2, _]) = test_support::wire_chain(true);
        with_kernel_callbacks(&mut k, &mut b2, |k, b, env| squeeze_edge(k, b, env, e2, a2))
            .unwrap();
    }

    /// P2b: the documented boundary (stores belong to one identity domain). Two
    /// contexts, and one context across a lease that is not given back, are separate
    /// domains: each issues its first curve the same key, so a store shared across them
    /// would alias two curves.
    #[test]
    fn identities_are_unique_only_within_one_domain() {
        use crate::curve::line::Line;
        let line = || Curve::from(Line::from_points(Vec3::ZERO, Vec3::X, 3));
        let (mut a, mut b, mut c) = (line(), line(), line());
        let (mut c1, mut c2) = (Context::default(), Context::default());
        let ka = curve_identity(&mut c1, &mut a).unwrap();
        let kb = curve_identity(&mut c2, &mut b).unwrap();
        assert_eq!(ka.key, kb.key);
        // an unreturned lease leaves c1 a new domain
        drop(c1.take_notify_lease().unwrap());
        let kc = curve_identity(&mut c1, &mut c).unwrap();
        assert_eq!(kc.key, ka.key);
        // a returning object is renamed, never aliased: a now has a key c1's new
        // domain issued after c's
        let ka2 = curve_identity(&mut c1, &mut a).unwrap();
        assert_ne!(ka2.key, kc.key);
    }

    /// The kernel's callbacks are lent with their identity domain
    /// ([`with_kernel_callbacks`]): two lent edits see disjoint keys, as one context's
    /// callbacks would.
    #[test]
    fn kernel_callbacks_keep_their_identity_domain() {
        let mut k = Kernel::default();
        let seen = Seen::default();
        k.context
            .set_user_notify_callback(Some(Box::new(Rec(std::sync::Arc::clone(&seen)))));
        let edit = |k: &mut Kernel| {
            let (mut b, [a, _, _], [e0, _]) = test_support::wire_chain(true);
            let first = seen.lock().unwrap().len();
            with_kernel_callbacks(k, &mut b, |k, b, env| squeeze_edge(k, b, env, e0, a)).unwrap();
            let all = seen.lock().unwrap();
            all.get(first..)
                .unwrap()
                .iter()
                .map(|r| r.key)
                .collect::<Vec<_>>()
        };
        let one = edit(&mut k);
        let two = edit(&mut k);
        assert!(!one.is_empty());
        assert!(two.iter().all(|x| !one.contains(x)), "{one:?} {two:?}");
        assert!(k.context.user_notify_callback().is_some());
    }

    /// `DeleteFace` after region nesting merged the face's two shells: upstream's
    /// explicit `Remove` takes off only `pFU` (`pOtherShell` is gone), and `delete
    /// pOtherFU`'s destructor removes the mate from the surviving shell. A closed
    /// six-face block's two merged six-member lists keep 10 members, not 11.
    #[test]
    fn deleted_faceuses_leave_the_merged_shell() {
        use crate::topology::Faceuse;
        let mut b = Brep::new();
        let s = b
            .add_shell_record(crate::topology::Shell::default())
            .unwrap();
        let fus: Vec<FaceuseId> = (0..12)
            .map(|_| {
                b.add_faceuse_record(Faceuse {
                    shell: Some(s),
                    ..Faceuse::default()
                })
                .unwrap()
            })
            .collect();
        {
            let sh = b.shell_mut(s).unwrap();
            sh.shell_type = ShellType::Faceuse;
            sh.members = ShellMembers::Faceuses(fus.clone());
        }
        // the deleted face's use (from the first list) and its mate (from the second)
        let (fu, other_fu) = (fus[0], fus[6]);
        ignore_soft(shell::shell_remove_faceuse(&mut b, s, fu)).unwrap();
        assert_eq!(b.shell(s).unwrap().get_faceuses().unwrap().len(), 11);
        delete_faceuses(&mut b, [fu, other_fu]).unwrap();
        let left = b.shell(s).unwrap().get_faceuses().unwrap();
        assert_eq!(left.len(), 10);
        assert!(!left.contains(&fu) && !left.contains(&other_fu));
        assert_eq!(b.faceuse(other_fu).unwrap().shell, None);
        // nothing left to unlink: a second pass is a no-op
        delete_faceuses(&mut b, [fu, other_fu]).unwrap();
        assert_eq!(b.shell(s).unwrap().get_faceuses().unwrap().len(), 10);
    }

    fn with_env<R>(f: impl FnOnce(&mut NotifyEnv<'_>) -> R) -> R {
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = crate::geom::attribute::AttributeStore::default();
        let key_of = |e: EntityRef| {
            arena_identity(match e {
                EntityRef::Face(f) => CacheObject::Face(f),
                EntityRef::Edge(x) => CacheObject::Edge(x),
                EntityRef::Vertex(v) => CacheObject::Vertex(v),
                _ => CacheObject::Brep,
            })
        };
        let mut env = NotifyEnv {
            records: &mut records,
            attributes: &mut attributes,
            context: None,
            key_of: &key_of,
        };
        f(&mut env)
    }

    #[test]
    fn copy_notification_carries_flags_to_the_copy() {
        use crate::geom::attribute::ObjectKey;
        let from = ObjectRef {
            type_code: vertex::TYPE,
            key: ObjectKey(1),
        };
        let to = ObjectRef {
            type_code: vertex::TYPE,
            key: ObjectKey(2),
        };
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut src = topo::Topology::new();
        src.set_all_flags(5);
        records.insert(from.key, src);
        let mut attributes = crate::geom::attribute::AttributeStore::default();
        let key_of = |_: EntityRef| to;
        let mut env = NotifyEnv {
            records: &mut records,
            attributes: &mut attributes,
            context: None,
            key_of: &key_of,
        };
        notify_copy_with_context(&mut env, None, from, Some(to), None, None).unwrap();
        let copy = records[&to.key];
        assert_eq!(copy.all_flags(), 5);
    }

    /// A failed face copy must not return the faces copied before it as a successful
    /// body. The same error reaches every copy entry point, including the constructor
    /// that can add analytic surfaces, and the source keeps its topology and attributes.
    #[test]
    fn a_refused_surface_copy_never_returns_a_partial_body() {
        use crate::geom::attribute::{ids, Attribute, Behavior};
        use crate::surface::curve_bounded_surface::CurveBoundedSurface;

        for refused_face in [0, 2, 5] {
            for route in ["copy", "mapped", "api", "constructor", "analytics"] {
                let mut k = Kernel::default();
                let mut b = crate::primitive::api_primitives::create_box(
                    &mut k,
                    Point3::ZERO,
                    10.0,
                    20.0,
                    30.0,
                )
                .unwrap();
                let face = b.face_list()[refused_face];
                let basis = b.face_mut(face).unwrap().surface.take().unwrap();
                b.face_mut(face).unwrap().surface = Some(
                    CurveBoundedSurface::new(basis, Vec::new(), Vec::new(), true)
                        .unwrap()
                        .into(),
                );
                b.add_attribute(
                    EntityRef::Face(face),
                    Attribute::long(ids::USER_1, 917, Behavior::Copy),
                )
                .unwrap();
                let expected = b
                    .face(face)
                    .unwrap()
                    .surface
                    .as_ref()
                    .unwrap()
                    .copy(&k)
                    .unwrap_err();
                let before = format!("{b:?}");
                let mut records = crate::topology::topology::NotifyRecords::new();
                let mut attributes = crate::geom::attribute::AttributeStore::default();
                let mut env = NotifyEnv {
                    records: &mut records,
                    attributes: &mut attributes,
                    context: None,
                    key_of: &dest_key,
                };
                let result = match route {
                    "copy" => brep_copy(&mut k, &b),
                    "mapped" => brep_copy_mapped(&mut k, &b).map(|(copy, _)| copy),
                    "api" => api_brep_copy(&mut k, &mut env, Some(&b), &source_key),
                    _ => copy_brep(
                        &mut k,
                        &mut env,
                        &b,
                        &source_key,
                        None,
                        None,
                        true,
                        route == "analytics",
                    ),
                };
                let error = result.expect_err("a refused face must fail the whole body copy");
                assert_eq!(error, expected, "face {refused_face}, {route}");
                assert_eq!(format!("{b:?}"), before, "face {refused_face}, {route}");
                assert_eq!(
                    (
                        b.face_list().len(),
                        b.edge_list().len(),
                        b.vertex_list().len()
                    ),
                    (6, 12, 8)
                );
            }
        }
    }

    #[test]
    fn api_copy_of_null_is_invalid_input() {
        let mut k = Kernel::default();
        let r = with_env(|env| api_brep_copy(&mut k, env, None, &source_key));
        let e = r.expect_err("no B-rep");
        assert_eq!(
            e.upstream_status(),
            Some(crate::error::SM_ERR_INVALID_INPUT)
        );
        assert_eq!(e.topology_failure(), Some(&TopologyFailure::NoBrepGiven));
    }

    #[test]
    fn constructor_makes_a_void_infinite_region() {
        let mut k = Kernel::default();
        let b = new_brep(&mut k, tol::USE_DEFAULT, tol::USE_DEFAULT).unwrap();
        let r = b.infinite_region().unwrap();
        assert_eq!(b.region(r).unwrap().is_void(), TRUE);
        assert_eq!(p1::regions(&b, None).unwrap(), vec![r]);
        assert!(b.region(r).unwrap().shells.is_empty());
    }

    #[test]
    fn delete_face_needs_editing_and_a_face_of_the_brep() {
        let mut k = Kernel::default();
        let mut b = Brep::new();
        let s = b.add_shell().unwrap();
        let f = b.add_face(s).unwrap();
        let mut marks = Marks::default();
        let r = with_env(|env| {
            delete_face(
                &mut k,
                &mut b,
                env,
                &mut marks,
                f,
                DeleteFaceOptions::default(),
            )
        });
        let e = r.unwrap_err();
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR));
        assert_eq!(
            e.topology_failure(),
            Some(&TopologyFailure::EditingDisabled)
        );
        b.set_editing_enabled(true);
        b.remove_from_face_list(f);
        let r = with_env(|env| {
            delete_face(
                &mut k,
                &mut b,
                env,
                &mut marks,
                f,
                DeleteFaceOptions::default(),
            )
        });
        let e = r.unwrap_err();
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR));
        assert_eq!(e.topology_failure(), Some(&TopologyFailure::NotInBrep));
        assert!(DeleteFaceOptions::default().do_region_nesting);
    }

    #[test]
    fn turn_to_nurbs_of_an_empty_brep_is_a_no_op() {
        let mut k = Kernel::default();
        let mut b = Brep::new();
        with_env(|env| turn_to_nurbs(&mut k, &mut b, env)).unwrap();
        assert!(b.faces().is_empty());
    }

    #[test]
    fn region_list_head_moves_on_removal() {
        let mut b = Brep::new();
        let r0 = b.add_region_record(Region::default()).unwrap();
        let r1 = b.add_region_record(Region::default()).unwrap();
        b.post_insert_region(r0).unwrap();
        b.post_insert_region(r1).unwrap();
        assert_eq!(b.region_list_head(), Some(r0));
        b.remove_region_from_list(r0).unwrap();
        assert_eq!(b.region_list_head(), Some(r1));
        b.remove_region_from_list(r1).unwrap();
        assert_eq!(b.region_list_head(), None);
        assert!(p1::regions(&b, None).unwrap().is_empty());
    }

    /// `PostInsert` appends at the circular list's tail (before the head), also after
    /// the head moved to a later region; `PreInsert` makes the region the head.
    #[test]
    fn region_list_appends_before_a_moved_head() {
        let mut b = Brep::new();
        let r0 = b.add_region_record(Region::default()).unwrap();
        let r1 = b.add_region_record(Region::default()).unwrap();
        b.post_insert_region(r0).unwrap();
        b.post_insert_region(r1).unwrap();
        b.set_region_list_head(Some(r1));
        assert_eq!(p1::regions(&b, None).unwrap(), vec![r1, r0]);
        // a record created on the list is appended as PostInsert
        let r2 = b
            .add_region_record(Region {
                in_brep: true,
                ..Region::default()
            })
            .unwrap();
        let r3 = b.add_region_record(Region::default()).unwrap();
        b.post_insert_region(r3).unwrap();
        assert_eq!(p1::regions(&b, None).unwrap(), vec![r1, r0, r2, r3]);
        b.remove_region_from_list(r0).unwrap();
        b.post_insert_region(r0).unwrap();
        assert_eq!(p1::regions(&b, None).unwrap(), vec![r1, r2, r3, r0]);
        b.remove_region_from_list(r1).unwrap();
        assert_eq!(b.region_list_head(), Some(r2));
        b.pre_insert_region(r1).unwrap();
        assert_eq!(p1::regions(&b, None).unwrap(), vec![r1, r2, r3, r0]);
        b.remove_region_from_list(r3).unwrap();
        assert_eq!(p1::regions(&b, None).unwrap(), vec![r1, r2, r0]);
    }

    /// Review of 255d52b7, 1: an object an edit creates cannot take a reserved key
    /// either. The caller names every existing object ordinarily, but would give the new
    /// wire edge a curve's key: the edit is refused before anything changes.
    #[test]
    fn new_objects_cannot_take_a_reserved_key() {
        use crate::curve::line::Line;
        let (mut ctx, seen) = recording_context();
        let mut k = Kernel::default();
        let (mut b, [a, _, c], _) = test_support::wire_chain(true);
        b.set_editing_enabled(true);
        let next = EntityRef::Edge(EdgeId::from_index(u32::try_from(b.edges().len()).unwrap()));
        let key_of = move |e: EntityRef| {
            if e == next {
                ObjectRef {
                    type_code: edge::TYPE,
                    key: ObjectKey(crate::geom::context::GEOMETRY_KEY_BASE | 1),
                }
            } else {
                dest_key(e)
            }
        };
        let (pa, pc) = (b.vertex(a).unwrap().point, b.vertex(c).unwrap().point);
        let curve = Curve::from(Line::from_points(pa, pc, 3));
        let ivl = curve.natural_interval();
        let edges = b.edges().len();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = crate::geom::attribute::AttributeStore::default();
        let mut env = NotifyEnv {
            records: &mut records,
            attributes: &mut attributes,
            context: Some(&mut ctx),
            key_of: &key_of,
        };
        let r = make_wire_edge(
            &mut k,
            &mut b,
            &mut env,
            None,
            a,
            c,
            curve,
            &ivl,
            OrientType::Same,
        );
        assert_eq!(r, Err(RESERVED_KEY));
        assert_eq!(b.edges().len(), edges);
        assert!(records.is_empty() && seen.lock().unwrap().is_empty());
    }

    /// Review of 255d52b7, 2: each copy is its own object, named by the caller's
    /// destination mapper (`env.key_of` of the B-rep itself) before anything is
    /// notified, so two live copies in one store keep their own attributes.
    #[test]
    fn copies_take_their_own_caller_identity() {
        use crate::geom::attribute::{Attribute, Behavior};
        let mut k = Kernel::default();
        let (mut src1, _, _) = test_support::wire_chain(true);
        let (mut src2, _, _) = test_support::wire_chain(true);
        src1.set_key(ObjectKey(100));
        src2.set_key(ObjectKey(200));
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = crate::geom::attribute::AttributeStore::default();
        for (key, value) in [(src1.key(), 73), (src2.key(), 91)] {
            let h = attributes
                .insert(Attribute::long(42, value, Behavior::Copy))
                .unwrap();
            attributes.add_attribute(key, h).unwrap();
        }
        let (dk1, dk2) = (
            |e: EntityRef| caller_key(e, 3 << 40),
            |e: EntityRef| caller_key(e, 4 << 40),
        );
        let (sk1, sk2) = (
            |e: EntityRef| caller_key(e, 5 << 40),
            |e: EntityRef| caller_key(e, 6 << 40),
        );
        let mut env = NotifyEnv {
            records: &mut records,
            attributes: &mut attributes,
            context: None,
            key_of: &dk1,
        };
        let copy1 = copy_brep(&mut k, &mut env, &src1, &sk1, None, None, true, false).unwrap();
        env.key_of = &dk2;
        let copy2 = copy_brep(&mut k, &mut env, &src2, &sk2, None, None, true, false).unwrap();
        assert_eq!(copy1.key(), dk1(brep_entity()).key);
        assert_eq!(copy2.key(), dk2(brep_entity()).key);
        let value = |key: ObjectKey| {
            let h = env.attributes.find_attribute(key, 42).unwrap();
            env.attributes.get(h).unwrap().long_value()
        };
        assert_eq!(
            (value(copy1.key()), value(copy2.key())),
            (Some(73), Some(91))
        );
        assert_eq!((src1.key(), src2.key()), (ObjectKey(100), ObjectKey(200)));
    }

    /// Review of 255d52b7, 2: two new B-reps report their construction under two
    /// identities (the caller holds no key for them yet), and a later kernel-named edit
    /// names the B-rep as its construction did.
    #[test]
    fn new_breps_construct_under_their_own_identities() {
        let mut k = Kernel::default();
        let seen = Seen::default();
        k.context
            .set_user_notify_callback(Some(Box::new(Rec(std::sync::Arc::clone(&seen)))));
        let mut b1 = new_brep(&mut k, tol::USE_DEFAULT, tol::USE_DEFAULT).unwrap();
        let b2 = new_brep(&mut k, tol::USE_DEFAULT, tol::USE_DEFAULT).unwrap();
        let keys: Vec<ObjectKey> = seen.lock().unwrap().iter().map(|r| r.key).collect();
        // (each construction names its B-rep as caller and as data1)
        assert_eq!(keys.len(), 4);
        assert_ne!(keys[0], keys[2]);
        assert_eq!((b1.key(), b2.key()), (ObjectKey(0), ObjectKey(0)));
        let named = with_kernel_callbacks(&mut k, &mut b1, |_, b, _| Ok(p2::brep_ref(b).key));
        assert_eq!(named.unwrap(), keys[0]);
    }

    /// Review of 255d52b7, 3: a plain `topology.brep_p5` edit runs under the kernel's
    /// identities, so the same edit of two live B-reps, through one callback, never
    /// names two objects with one key; and one nested in a lent edit is refused before
    /// anything changes.
    #[test]
    fn plain_p5_edits_of_two_breps_never_share_a_key() {
        use crate::topology::brep::p5;
        let mut k = Kernel::default();
        let seen = Seen::default();
        k.context
            .set_user_notify_callback(Some(Box::new(Rec(std::sync::Arc::clone(&seen)))));
        let mut keys = Vec::new();
        for label in [100, 200] {
            let (mut b, [_, v, _], [_, e1]) = test_support::wire_chain(true);
            b.set_key(ObjectKey(label));
            b.set_editing_enabled(true);
            let first = seen.lock().unwrap().len();
            p5::delete_topological_vertex(&mut k, &mut b, true, Some(v), Some(e1)).unwrap();
            let all = seen.lock().unwrap();
            let topology: Vec<ObjectKey> = all
                .get(first..)
                .unwrap()
                .iter()
                .map(|r| r.key)
                .filter(|x| x.0 < crate::geom::context::GEOMETRY_KEY_BASE)
                .collect();
            assert!(!topology.is_empty());
            keys.push(topology);
        }
        assert!(keys[1].iter().all(|x| !keys[0].contains(x)), "{keys:?}");
        // nested: refused, the B-rep unchanged
        let (mut b, _, _) = test_support::wire_chain(true);
        b.set_editing_enabled(true);
        let before: Vec<Point3> = b.vertices().iter().map(|(_, v)| v.point).collect();
        let r = with_kernel_callbacks(&mut k, &mut b, |k, b, _| {
            let placement = crate::geom::axis2_placement::Axis2Placement::default();
            p5::transform(k, b, &placement, Some(Vec3::new(2.0, 1.0, 1.0)), false)
        });
        assert!(matches!(r, Err(SolidError::InvalidInput { .. })), "{r:?}");
        let after: Vec<Point3> = b.vertices().iter().map(|(_, v)| v.point).collect();
        assert_eq!(before, after);
    }

    /// Codex re-check of 6b04141d, M1: `CopyVertices` allocates for every entry of its
    /// list, repeated entries included, so the keys checked before the copy cover the
    /// list's length, not the arenas' (Codex's repro: one shell vertex copied 30 times,
    /// the 30th new vertex keyed like a curve, is refused before anything changes).
    #[test]
    fn copy_vertices_checks_a_key_for_every_entry() {
        let mut k = Kernel::default();
        let mut src = Brep::new_with_infinite_region().unwrap();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = crate::geom::attribute::AttributeStore::default();
        let inf = src.infinite_region();
        let (_, v) = {
            let mut env = NotifyEnv {
                records: &mut records,
                attributes: &mut attributes,
                context: None,
                key_of: &source_key,
            };
            super::super::p9::make_shell_vertex(&mut src, inf, Vec3::ZERO, &mut env).unwrap()
        };
        let mut dest = Brep::new_with_infinite_region().unwrap();
        let reserved = EntityRef::Vertex(VertexId::from_index(29));
        let key_of = move |e: EntityRef| {
            if e == reserved {
                ObjectRef {
                    type_code: vertex::TYPE,
                    key: ObjectKey(crate::geom::context::GEOMETRY_KEY_BASE | 1),
                }
            } else {
                dest_key(e)
            }
        };
        let (mut ctx, seen) = recording_context();
        let mut env = NotifyEnv {
            records: &mut records,
            attributes: &mut attributes,
            context: Some(&mut ctx),
            key_of: &key_of,
        };
        let r = copy_vertices(&mut k, &src, &[v; 30], &mut dest, &mut env, &source_key);
        assert_eq!(r, Err(RESERVED_KEY));
        assert!(dest.vertices().is_empty());
        assert!(seen.lock().unwrap().is_empty());
    }

    /// Codex re-check of 6b04141d, M3: a plain part-5 edit's environment has a record
    /// for every existing object from the start, so on the A--B--C wire
    /// `DeleteTopologicalVertex(B)` delivers its edge merge (`SM_NO_MERGE_IN_BREP` of the
    /// two edges, sent before any p3 edit runs) to the kernel's callback.
    #[test]
    fn plain_p5_edits_deliver_their_first_notifications() {
        use crate::topology::brep::p5;
        type Events = std::sync::Arc<std::sync::Mutex<Vec<(NotifyOperation, Option<ObjectRef>)>>>;
        #[derive(Debug)]
        struct Ops(Events);
        impl crate::geom::context::NotifyCallback for Ops {
            fn execute(
                &mut self,
                operation: NotifyOperation,
                _caller: ObjectRef,
                data1: Option<ObjectRef>,
                _data2: Option<ObjectRef>,
                _data3: Option<ObjectRef>,
            ) -> Result<()> {
                self.0.lock().unwrap().push((operation, data1));
                Ok(())
            }
        }
        let events = Events::default();
        let mut k = Kernel::default();
        k.context
            .set_user_notify_callback(Some(Box::new(Ops(std::sync::Arc::clone(&events)))));
        let (mut b, [_, v, _], [_, e1]) = test_support::wire_chain(true);
        b.set_editing_enabled(true);
        p5::delete_topological_vertex(&mut k, &mut b, true, Some(v), Some(e1)).unwrap();
        let edge_merges = events
            .lock()
            .unwrap()
            .iter()
            .filter(|(op, d1)| {
                *op == NotifyOperation::MergeInBrep && d1.is_some_and(|d| d.type_code == edge::TYPE)
            })
            .count();
        assert!(edge_merges >= 1);
    }

    /// One edit's [`check_keys_once`] and [`seed_records_once`] of `b` into `records`,
    /// asserting they decide and seed as the full walks ([`check_keys`],
    /// [`seed_records`] into `full`).
    fn edit_once(
        b: &mut Brep,
        key_of: &dyn Fn(EntityRef) -> ObjectRef,
        records: &mut topo::NotifyRecords,
        full: &mut topo::NotifyRecords,
    ) -> Result<()> {
        let window = allocation_window(b, None, 0);
        let expected = check_keys(&Context::default(), b, key_of, window);
        let id = progress_id(b, None, key_of);
        let instance = b.progress_tag();
        let progress = (id.clone(), std::sync::Arc::clone(&instance));
        let checked = check_keys_once(records, progress, None, b, key_of, window);
        assert_eq!(checked, expected);
        checked?;
        seed_records_once(records, (id, instance), b, key_of)?;
        seed_records(full, b, key_of);
        assert_eq!(*records, *full);
        Ok(())
    }

    /// The per-edit check and seeding only visit the slots added since the last edit
    /// of the same B-rep value (and the emptied slots a window reaches again), yet
    /// decide and seed exactly as the full walks: through removals and additions,
    /// after a record leaves the store, and on a clone (another value under the same
    /// identity, whose objects the first value's progress says nothing about).
    #[test]
    fn incremental_check_and_seeding_match_the_full_walks() {
        let mut b = Brep::default();
        let vs: Vec<VertexId> = (0..4)
            .map(|i| b.add_vertex(Point3::new(f64::from(i), 0.0, 0.0)).unwrap())
            .collect();
        // (vertex 0 takes a reserved key: refused while it is live or in a window)
        let reserved = EntityRef::Vertex(vs[0]);
        let key_of = move |e: EntityRef| ObjectRef {
            key: if e == reserved {
                ObjectKey(crate::geom::context::GEOMETRY_KEY_BASE | 1)
            } else {
                dest_key(e).key
            },
            ..dest_key(e)
        };
        let mut records = topo::NotifyRecords::new();
        let mut full = topo::NotifyRecords::new();
        let mut copy = b.clone_standing_for_self().unwrap();
        b.remove_vertex_record(vs[0]).unwrap();
        b.remove_vertex_record(vs[1]).unwrap();
        edit_once(&mut b, &key_of, &mut records, &mut full).unwrap();
        b.add_vertex(Point3::ZERO).unwrap();
        edit_once(&mut b, &key_of, &mut records, &mut full).unwrap();
        let key = dest_key(EntityRef::Vertex(vs[2])).key;
        records.remove(&key);
        full.remove(&key);
        edit_once(&mut b, &key_of, &mut records, &mut full).unwrap();
        // the clone still has vertex 0, and vertex 1, which `b` lost before its edits
        assert_eq!(
            edit_once(&mut copy, &key_of, &mut records, &mut full),
            Err(RESERVED_KEY)
        );
        copy.remove_vertex_record(vs[0]).unwrap();
        edit_once(&mut copy, &key_of, &mut records, &mut full).unwrap();
        assert!(records.contains_key(&dest_key(EntityRef::Vertex(vs[1])).key));
        // a window that reaches vertex 0's emptied slot again refuses it
        for v in b.vertices().ids().collect::<Vec<_>>() {
            b.remove_vertex_record(v).unwrap();
        }
        assert_eq!(
            edit_once(&mut b, &key_of, &mut records, &mut full),
            Err(RESERVED_KEY)
        );
    }

    /// WR-701 through a caller: `orient_trimmed_surfaces` asked to swap a cylinder face. With
    /// the face's net moved onto the axis the polar converter cannot be made on the
    /// transposed net: the run returns the same error the face's own swap returns (the
    /// status upstream drops is passed on), and the face keeps its surface, domain, face use
    /// and trims. The control: the unmoved face's own swap succeeds, and so does the run.
    #[test]
    fn orienting_with_a_face_whose_swap_is_refused_leaves_that_face_as_it_was() {
        use crate::nurbs::b_spline_surface::p1::CanonicalSurfaceData;
        use crate::primitive::api_primitives::create_cylinder;

        // the cylinder and its side face, the face's net moved onto the axis if `on_axis`
        let cylinder = |k: &mut Kernel, on_axis: bool| {
            let mut b = create_cylinder(k, Point3::ZERO, 1.0, 2.0).unwrap();
            let face = b
                .faces()
                .ids()
                .find(|&f| {
                    b.face(f)
                        .unwrap()
                        .surface
                        .as_ref()
                        .is_some_and(|s| matches!(s.kind(), SurfaceKind::Cone(_)))
                })
                .unwrap();
            if on_axis {
                let Some(SurfaceKind::Cone(cone)) = b
                    .face_mut(face)
                    .unwrap()
                    .surface
                    .as_mut()
                    .map(Surface::kind_mut)
                else {
                    panic!("a cylinder face");
                };
                let net = cone.base_mut();
                let c = net.canonical().unwrap();
                let points: Vec<Point3> = c
                    .control_points
                    .iter()
                    .map(|p| Point3::new(0.0, 0.0, p.z))
                    .collect();
                net.set_canonical(&CanonicalSurfaceData {
                    u_degree: c.u_degree,
                    v_degree: c.v_degree,
                    control_points: &points,
                    form: c.form,
                    u_multiplicities: &c.u_multiplicities,
                    v_multiplicities: &c.v_multiplicities,
                    u_knots: &c.u_knots,
                    v_knots: &c.v_knots,
                    knot_type: c.knot_type,
                    weights: Some(&c.weights),
                    uv_domain: None,
                })
                .unwrap();
            }
            (b, face)
        };
        // the face's domain, face use, surface and the trims of its own edge uses
        let state = |b: &Brep, face: FaceId| {
            let f = b.face(face).unwrap();
            let kind = f.surface.as_ref().map(|s| format!("{:?}", s.kind()));
            let trims: Vec<String> = b
                .edgeuses()
                .ids()
                .filter(|&eu| {
                    eu1::faceuse(b, eu)
                        .unwrap()
                        .and_then(|fu| eu1::faceuse_face(b, fu).unwrap())
                        == Some(face)
                })
                .map(|eu| format!("{:?}", eu1::uv_trim_curve(b, eu).unwrap().0))
                .collect();
            (format!("{:?}", f.uv_domain), f.faceuse, kind, trims)
        };

        for on_axis in [false, true] {
            let mut k = Kernel::default();
            // the face's own swap on a second, equal body: its error, if refused
            let (mut direct, f2) = cylinder(&mut k, on_axis);
            let swapped = face1::swap_uv(&k, &mut direct, f2);
            assert_eq!(swapped.is_err(), on_axis, "{swapped:?}");

            let (mut b, face) = cylinder(&mut k, on_axis);
            let before = state(&b, face);
            b.set_editing_enabled(true);
            let mut marks = Marks::default();
            let r = with_env(|env| {
                orient_trimmed_surfaces(&mut k, &mut b, env, &mut marks, true, true, Some(&[face]))
            });
            let what = format!("on_axis {on_axis}");
            if on_axis {
                match (&r, &swapped) {
                    (Err(e), Err(d)) => assert_eq!(e, d, "{what}"),
                    _ => panic!("{what}: {r:?}"),
                }
                assert_eq!(state(&b, face), before, "{what}: the refused face changed");
            } else {
                assert!(r.is_ok(), "{what}: {r:?}");
            }
        }
    }

    /// Orienting a solid's faces fires its ray votes face by face, and each vote took the box
    /// of the whole B-rep, so one pass on a large part cost faces x vertices. The faces only
    /// have their UVs swapped in the pass, which moves no vertex or edge, so the box is taken
    /// once per pass. A box's 6 faces each vote (each lies between the solid and the outside):
    /// one box, and the faces keep their orientation.
    #[test]
    fn orienting_a_solid_takes_its_box_once_per_pass() {
        let mut k = Kernel::default();
        let mut b =
            crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 1.0, 2.0, 3.0)
                .unwrap();
        let faces = b.face_list().to_vec();
        let ups = |b: &Brep| {
            faces
                .iter()
                .map(|&f| face2::upward_faceuse(b, f).unwrap())
                .collect::<Vec<_>>()
        };
        let before = ups(&b);
        b.set_editing_enabled(true);
        let mut marks = Marks::default();
        k.work_counters.reset();
        let r = with_env(|env| {
            orient_trimmed_surfaces(&mut k, &mut b, env, &mut marks, true, false, None)
        });
        assert!(r.is_ok(), "{r:?}");
        assert_eq!(faces.len(), 6);
        assert_eq!(k.work_counters.orient_boxes(), 1);
        assert_eq!(ups(&b), before);
    }

    /// `reseed_records` leaves the store exactly as a fresh seeding of the B-rep leaves an
    /// empty map, whatever happened since the last reset: records handed out and changed,
    /// a foreign key, objects removed (one whose record was changed, one added and removed
    /// in between) and added. After another edit of the same B-rep value under the same
    /// scheme it asks the key of only what changed (the scheme's progress id asks one
    /// per kind); a removed record, a copy put back and another scheme walk it all.
    /// Seeding before each small edit of a large part walked every object of the part each
    /// time, which made a fillet's merge cost edits x objects. `seed_records_since` visits
    /// only the objects added since, and leaves the store as a full seeding would.
    #[test]
    fn seed_records_since_visits_only_new_objects() {
        use crate::topology::topology::NotifyRecords;
        use std::cell::Cell;
        let mut k = Kernel::default();
        let mut b =
            crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 1.0, 2.0, 3.0)
                .unwrap();
        let asked = Cell::new(0_usize);
        let key_of = |e: EntityRef| {
            asked.set(asked.get() + 1);
            topology_ref(7, e)
        };
        let full = |b: &Brep| {
            let mut fresh = NotifyRecords::new();
            seed_records(&mut fresh, b, &|e| topology_ref(7, e));
            fresh
        };
        let mut records = NotifyRecords::new();
        // (the progress id asks one key per kind)
        seed_records_since(&mut records, &mut b, &key_of);
        assert!(asked.get() > entity_count(&b));
        assert_eq!(records, full(&b));

        // nothing new: no object is visited
        asked.set(0);
        seed_records_since(&mut records, &mut b, &key_of);
        assert_eq!(asked.get(), KINDS);

        // a record the caller changed is kept, as `seed_records` keeps it
        let face = b.face_list()[0];
        records
            .get_mut(&topology_ref(7, EntityRef::Face(face)).key)
            .unwrap()
            .set_user_index1(5);

        // one object added: only it is visited
        let added = b.add_vertex(Point3::new(5.0, 5.0, 5.0)).unwrap();
        asked.set(0);
        seed_records_since(&mut records, &mut b, &key_of);
        assert_eq!(asked.get(), KINDS + 1);
        assert!(records.contains_key(&topology_ref(7, EntityRef::Vertex(added)).key));
        let mut want = full(&b);
        want.get_mut(&topology_ref(7, EntityRef::Face(face)).key)
            .unwrap()
            .set_user_index1(5);
        assert_eq!(records, want);

        // a removed record makes the next seeding visit everything again
        records.remove(&topology_ref(7, EntityRef::Vertex(added)).key);
        seed_records_since(&mut records, &mut b, &key_of);
        assert_eq!(records, want);
    }

    #[test]
    fn reseed_records_equals_a_fresh_seeding() {
        use crate::topology::topology::NotifyRecords;
        use std::cell::Cell;
        let mut k = Kernel::default();
        let mut b =
            crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 1.0, 2.0, 3.0)
                .unwrap();
        let asked = Cell::new(0_usize);
        let reseed = |records: &mut NotifyRecords, b: &mut Brep, serial: u64| {
            let key_of = |e: EntityRef| {
                asked.set(asked.get() + 1);
                topology_ref(serial, e)
            };
            let scheme = KeyScheme {
                key_of: &key_of,
                entity_of: &|key| topology_entity(serial, key),
                brep_key: topology_ref(serial, brep_entity()).key,
                serial: Some(serial),
            };
            asked.set(0);
            reseed_records(records, b, &scheme);
            let fresh: NotifyRecords = entities(b)
                .chain([brep_entity()])
                .map(|e| (topology_ref(serial, e).key, topo::Topology::default()))
                .collect();
            assert_eq!(*records, fresh);
            asked.get()
        };
        let objects = entity_count(&b);
        let per_kind = KINDS;
        let mut records = NotifyRecords::new();
        assert!(reseed(&mut records, &mut b, 7) > objects);
        assert_eq!(reseed(&mut records, &mut b, 7), per_kind);

        // changed records and a foreign key
        let face = b.face_list()[0];
        let vertex = b.vertex_list()[0];
        let key = |e| topology_ref(7, e).key;
        records
            .get_mut(&key(EntityRef::Face(face)))
            .unwrap()
            .set_user_index1(5);
        records
            .or_default(key(EntityRef::Vertex(vertex)))
            .set_user_index1(6);
        records.insert(
            topology_ref(8, EntityRef::Face(face)).key,
            topo::Topology::default(),
        );
        assert!(reseed(&mut records, &mut b, 7) <= per_kind + 3);

        // removals (one with a changed record) and additions, one removed again
        records
            .get_mut(&key(EntityRef::Vertex(vertex)))
            .unwrap()
            .set_user_index1(9);
        b.remove_vertex_record(vertex).unwrap();
        b.remove_face_record(face).unwrap();
        let added = b.add_vertex(Point3::new(5.0, 5.0, 5.0)).unwrap();
        let gone = b.add_vertex(Point3::new(6.0, 6.0, 6.0)).unwrap();
        b.remove_vertex_record(gone).unwrap();
        let _ = added;
        assert!(reseed(&mut records, &mut b, 7) <= per_kind + 6);

        // a record removed by hand, a copy put back and another scheme start again
        records.remove(&key(EntityRef::Edge(b.edge_list()[0])));
        assert!(reseed(&mut records, &mut b, 7) > per_kind + 6);
        let refused: Result<()> =
            b.with_rollback(|b| b.add_vertex(Point3::ZERO).map(|_| ()), |_| false);
        refused.unwrap();
        assert!(reseed(&mut records, &mut b, 7) > per_kind + 6);
        assert_eq!(reseed(&mut records, &mut b, 7), per_kind);
        assert!(reseed(&mut records, &mut b, 8) > per_kind + 6);
    }

    /// #13844: an edit's rebind of the geometry it bound under its kernel identities asks
    /// only the edges, edge uses and faces written since the B-rep's last rebind, and
    /// rebinds exactly as the walk of the whole B-rep (`rebind_geometry_owners`) does.
    pub mod geometry_owner_rebind {

        use crate::curve::curve::Curve;
        use crate::error::EntityRef;
        use crate::geom::attribute::ObjectKey;
        use crate::geom::extent1d::Extent1d;
        use crate::geom::object::ObjectRef;
        use crate::geom::tol;
        use crate::kernel::Kernel;
        use crate::math::{det, Point3};
        use crate::primitive::api_curves::create_line_segment;
        use crate::primitive::api_primitives::create_box;
        use crate::primitive::primitive_creation::p1::PrimitiveCreation;
        use crate::topology::brep::p3::{new_brep, with_kernel_callbacks};
        use crate::topology::{edge, Brep, Edge, EdgeId, NamingScheme};
        use std::collections::BTreeMap;

        /// Every owner a rebind can change, and the face tolerances it syncs.
        fn owners(b: &Brep) -> String {
            let edges: Vec<_> = b
                .edges()
                .iter()
                .map(|(_, e)| e.curve.as_ref().map(Curve::owner))
                .collect();
            let uses: Vec<_> = b
                .edgeuses()
                .iter()
                .map(|(_, u)| u.uv_trim_curve.as_ref().map(Curve::owner))
                .collect();
            let faces: Vec<_> = b
                .faces()
                .iter()
                .map(|(_, f)| {
                    f.surface
                        .as_ref()
                        .map(|s| (s.owner(), s.owner_zone_tol_3d()))
                })
                .collect();
            format!("{edges:?} {uses:?} {faces:?} {:?}", b.geometry_owner_keys())
        }

        fn entities(b: &Brep) -> Vec<EntityRef> {
            let edges = b.edges().ids().map(EntityRef::Edge);
            let uses = b.edgeuses().ids().map(EntityRef::Edgeuse);
            edges
                .chain(uses)
                .chain(b.faces().ids().map(EntityRef::Face))
                .collect()
        }

        fn set_owner(b: &mut Brep, e: EntityRef, owner: ObjectRef) {
            match e {
                EntityRef::Edge(x) => {
                    if let Some(c) = b.edge_mut(x).ok().and_then(|r| r.curve.as_mut()) {
                        let _ = c.set_owner(Some(owner), None);
                    }
                }
                EntityRef::Edgeuse(x) => {
                    if let Some(c) = b.edgeuse_mut(x).ok().and_then(|r| r.uv_trim_curve.as_mut()) {
                        let _ = c.set_owner(Some(owner), None);
                    }
                }
                EntityRef::Face(x) => {
                    if let Some(s) = b.face_mut(x).ok().and_then(|r| r.surface.as_mut()) {
                        let _ = s.set_owner(Some(owner));
                    }
                }
                _ => {}
            }
        }

        /// A box named by the notify scheme whose edge uses all carry a trim (a copy of an
        /// edge's curve: only owners are read here).
        fn notify_box(k: &mut Kernel) -> Brep {
            let mut b = create_box(k, Point3::ZERO, 1.0, 2.0, 3.0).unwrap();
            b.set_naming(NamingScheme::Notify);
            let curve = b.edges().iter().find_map(|(_, e)| e.curve.clone()).unwrap();
            for eu in b.edgeuses().ids().collect::<Vec<_>>() {
                let trim = &mut b.edgeuse_mut(eu).unwrap().uv_trim_curve;
                if trim.is_none() {
                    *trim = Some(curve.clone());
                }
            }
            b
        }

        /// The step `r` draws: between edits (`None`), a bind under the key an earlier edit
        /// gave; else an edit that binds some geometry under its own keys and some under a key
        /// of no entity, and adds an edge whose curve it binds or removes one it added. `Some`
        /// of the entities the edit's rebind asked.
        fn step(
            k: &mut Kernel,
            b: &mut Brep,
            r: u64,
            keys: &mut BTreeMap<EntityRef, ObjectRef>,
            added: &mut Vec<EdgeId>,
        ) -> Option<u64> {
            let all = entities(b);
            let pick = |i: u64| all[(i % all.len() as u64) as usize];
            if r % 5 == 0 && !keys.is_empty() {
                let e = pick(r >> 8);
                if let Some(&key) = keys.get(&e) {
                    set_owner(b, e, key);
                }
                return None;
            }
            let before = k.work_counters.geometry_owner_visits();
            with_kernel_callbacks(k, b, |_, b, env| {
                keys.extend(all.iter().map(|&e| (e, (env.key_of)(e))));
                for j in 0..(r >> 3) % 4 {
                    let e = pick(r >> (8 + 8 * j));
                    set_owner(b, e, keys[&e]);
                }
                if r % 7 == 1 {
                    let foreign = ObjectRef {
                        type_code: edge::TYPE,
                        key: ObjectKey(12_345),
                    };
                    set_owner(b, pick(r >> 40), foreign);
                }
                if r % 3 == 0 {
                    let (vertices, curve) = b
                        .edges()
                        .iter()
                        .find_map(|(_, e)| Some((e.vertices, e.curve.clone()?)))
                        .unwrap();
                    let id = b.add_edge_record(Edge {
                        vertices,
                        edgeuses: Vec::new(),
                        interval: Extent1d::new(),
                        tolerance: 1e-6,
                        curve: Some(curve),
                    })?;
                    set_owner(b, EntityRef::Edge(id), (env.key_of)(EntityRef::Edge(id)));
                    added.push(id);
                } else if r % 3 == 1 {
                    if let Some(id) = added.pop() {
                        b.remove_edge_record(id)?;
                    }
                }
                Ok(())
            })
            .unwrap();
            Some(k.work_counters.geometry_owner_visits() - before)
        }

        /// Random steps on two equal boxes: one rebinds from its log, the other (the
        /// reference) has its log dropped before every edit, so it walks the whole B-rep as
        /// the code before #13844 did. Their owners agree after every edit; a write past the
        /// accessors (the arena's stamp moves, the log does not) makes the next rebind walk
        /// the whole B-rep; the logged rebinds ask a small part of what the walks ask.
        #[test]
        fn an_edit_rebinds_as_the_whole_walk_asking_only_what_was_written() {
            let (mut ka, mut kr) = (Kernel::default(), Kernel::default());
            let (mut a, mut r) = (notify_box(&mut ka), notify_box(&mut kr));
            let (mut keys_a, mut keys_r) = (BTreeMap::new(), BTreeMap::new());
            let (mut added_a, mut added_r) = (Vec::new(), Vec::new());
            let (mut asked_a, mut asked_r) = (0, 0);
            let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
            for i in 0..80 {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                if i == 40 {
                    for (b, keys) in [(&mut a, &keys_a), (&mut r, &keys_r)] {
                        let e = b.edges().ids().next().unwrap();
                        let curve = b.edges.get_mut(e).unwrap().curve.as_mut().unwrap();
                        let _ = curve.set_owner(Some(keys[&EntityRef::Edge(e)]), None);
                    }
                    let whole = entities(&a).len() as u64;
                    // (step 2: an edit that writes nothing)
                    let asked = step(&mut ka, &mut a, 2, &mut keys_a, &mut added_a);
                    r.geometry_writes.0 = None;
                    step(&mut kr, &mut r, 2, &mut keys_r, &mut added_r).unwrap();
                    assert_eq!(asked, Some(whole));
                    assert_eq!(owners(&a), owners(&r));
                }
                r.geometry_writes.0 = None;
                let asked = step(&mut ka, &mut a, seed, &mut keys_a, &mut added_a);
                let walked = step(&mut kr, &mut r, seed, &mut keys_r, &mut added_r);
                if let (Some(asked), Some(walked)) = (asked, walked) {
                    asked_a += asked;
                    asked_r += walked;
                    assert_eq!(owners(&a), owners(&r), "step {i}");
                }
            }
            eprintln!("geometry owners asked: {asked_a} from the logs, {asked_r} by the walks");
            assert!(asked_a * 4 < asked_r, "{asked_a} vs {asked_r}");
        }

        /// A capped prism on an `n`-gon, swept and stitched (the issue's case 1): what its
        /// edits' rebinds ask, and the size of the result.
        fn prism(n: u32) -> (u64, usize) {
            let mut k = Kernel::default();
            let corner = |i: u32| {
                let a = std::f64::consts::TAU * f64::from(i % n) / f64::from(n);
                Point3::new(30.0 * det::cos(a), 30.0 * det::sin(a), 0.0)
            };
            let curves = (0..n)
                .map(|i| Curve::from(create_line_segment(corner(i), corner(i + 1)).unwrap()))
                .collect();
            let mut b = new_brep(&mut k, tol::USE_DEFAULT, tol::USE_DEFAULT).unwrap();
            k.work_counters.reset();
            PrimitiveCreation::new(b.infinite_region(), 0, true)
                .create_linear_sweep(&mut k, &mut b, curves, Point3::Z, 10.0, true)
                .unwrap();
            let size = b.edges().len() + b.edgeuses().len() + b.faces().len();
            (k.work_counters.geometry_owner_visits(), size)
        }

        /// The stitch's glues each ask what they wrote: what all the rebinds ask grows as the
        /// body (twice the sides, about twice the asks), where a walk of the whole body at
        /// each glue grows as its square.
        #[test]
        fn a_stitch_asks_what_its_glues_wrote_not_the_whole_body() {
            let (small, small_size) = prism(24);
            let (large, large_size) = prism(48);
            eprintln!("24 sides: {small} asked, {small_size} entities");
            eprintln!("48 sides: {large} asked, {large_size} entities");
            assert!(large < 3 * small, "{small} -> {large}");
        }
    }
}

/// Test fixtures shared with the callers' tests.
#[cfg(test)]
pub mod test_support {
use crate::methods::*;

    use crate::curve::curve::Curve;
    use crate::curve::line::Line;
    use crate::geom::extent1d::Extent1d;
    use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
    use crate::topology::shell::{ShellMembers, ShellType};
    use crate::topology::{
        Brep, Edge, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, Region, Shell, Vertex, VertexId,
        Vertexuse, VertexuseId, VertexuseOwner,
    };

    /// A wire chain A--B--C (edge uses `2i` / `2i+1` of edge `i` at `v_i` / `v_{i+1}`) in
    /// one wire shell of the infinite region, with line curves when `curves`.
    pub(crate) fn wire_chain(curves: bool) -> (Brep, [VertexId; 3], [EdgeId; 2]) {
        let mut b = Brep::new();
        let r = b
            .add_region_record(Region {
                in_brep: true,
                ..Region::default()
            })
            .unwrap();
        b.set_infinite_region_record(Some(r));
        let s = b
            .add_shell_record(Shell {
                region: Some(r),
                shell_type: ShellType::Wire,
                members: ShellMembers::Edgeuse(EdgeuseId::from_index(0)),
                ..Shell::default()
            })
            .unwrap();
        b.region_mut(r).unwrap().shells.push(s);
        let v: Vec<VertexId> = (0..3)
            .map(|i| {
                b.add_vertex_record(Vertex {
                    point: crate::math::Vec3::new(f64::from(i), 0.0, 0.0),
                    tolerance: 1e-6,
                    ..Vertex::default()
                })
                .unwrap()
            })
            .collect();
        let mut es = Vec::new();
        for i in 0..2u32 {
            let (p, q) = (v[i as usize], v[i as usize + 1]);
            let curve = curves.then(|| {
                let (pp, qq) = (b.vertex(p).unwrap().point, b.vertex(q).unwrap().point);
                Curve::from(Line::from_points(pp, qq, 3))
            });
            es.push(
                b.add_edge_record(Edge {
                    vertices: [p, q],
                    edgeuses: vec![
                        EdgeuseId::from_index(2 * i),
                        EdgeuseId::from_index(2 * i + 1),
                    ],
                    interval: Extent1d::from_min_max(0.0, 1.0),
                    tolerance: 1e-6,
                    curve,
                })
                .unwrap(),
            );
        }
        for i in 0..4u32 {
            b.add_edgeuse_record(Edgeuse {
                edge: Some(EdgeId::from_index(i / 2)),
                owner: EdgeuseOwner::Shell(Some(s)),
                vertexuse: Some(VertexuseId::from_index(i)),
                orientation: if i % 2 == 0 {
                    OrientType::Same
                } else {
                    OrientType::Opposite
                },
                ..Edgeuse::default()
            })
            .unwrap();
        }
        for (i, &vx) in [v[0], v[1], v[1], v[2]].iter().enumerate() {
            let vu = b
                .add_vertexuse_record(Vertexuse {
                    vertex: Some(vx),
                    owner: VertexuseOwner::Edgeuse(Some(EdgeuseId::from_index(i as u32))),
                    ..Vertexuse::default()
                })
                .unwrap();
            b.vertex_mut(vx).unwrap().vertexuses.push(vu);
        }
        (b, [v[0], v[1], v[2]], [es[0], es[1]])
    }

    #[test]
    fn delete_faces_batch_splits_shell_into_disconnected_components() {
        use super::{delete_faces_batch, p1, FaceId, Kernel, Point3};
        use crate::primitive::api_primitives::create_box;
        use crate::topology::brep::p2::ArenaNotifyState;
        use crate::topology::brep::validation::{check_brep, CheckLevel};

        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::ZERO, 10.0, 10.0, 10.0).unwrap();
        b.set_editing_enabled(true);

        // Delete the four side faces of a box (those whose normal is not +/-Z), leaving
        // top and bottom faces disconnected from each other.
        let side_faces: Vec<FaceId> = p1::faces(&b, None)
            .unwrap()
            .into_iter()
            .filter(|&f| {
                let bb = crate::query::api_queries::face_bounding_box(&k, &b, f, true).unwrap();
                (bb.max.z - bb.min.z).abs() > 1.0
            })
            .collect();
        assert_eq!(side_faces.len(), 4);

        let (del_edges, del_verts) = {
            let mut state = ArenaNotifyState::new(&b);
            let mut env = state.env(None);
            delete_faces_batch(&mut k, &mut b, &mut env, &side_faces, None).unwrap()
        };
        assert_eq!(del_edges.len(), 4);
        assert!(del_verts.is_empty());
        assert_eq!(p1::faces(&b, None).unwrap().len(), 2);
        assert_eq!(p1::edges(&b, None).unwrap().len(), 8);
        assert_eq!(p1::vertices(&b, None).unwrap().len(), 8);
        assert_eq!(p1::regions(&b, None).unwrap().len(), 1);
        assert_eq!(p1::shells(&mut k, &b, None).unwrap().len(), 2);

        b.refresh_cached_topology();
        b.use_arena_naming().unwrap();
        let lines = check_brep(&mut k, &mut b, CheckLevel::Level2)
            .unwrap()
            .lines();
        assert!(lines.is_empty(), "{lines:?}");
    }

    #[test]
    fn delete_faces_batch_keep_wires_preserves_requested_wire_edge() {
        use super::{delete_faces_batch, edge, p1, FaceId, Kernel, Point3};
        use crate::primitive::api_primitives::create_box;
        use crate::topology::brep::p2::ArenaNotifyState;

        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::ZERO, 10.0, 10.0, 10.0).unwrap();
        b.set_editing_enabled(true);

        let side_faces: Vec<FaceId> = p1::faces(&b, None)
            .unwrap()
            .into_iter()
            .filter(|&f| {
                let bb = crate::query::api_queries::face_bounding_box(&k, &b, f, true).unwrap();
                (bb.max.z - bb.min.z).abs() > 1.0
            })
            .collect();
        // Pick one vertical edge connecting the top and bottom faces to preserve as a wire.
        let vertical_edge = p1::edges(&b, None)
            .unwrap()
            .into_iter()
            .find(|&e| {
                let bb = crate::query::api_queries::edge_bounding_box(&k, &b, e, true).unwrap();
                (bb.max.z - bb.min.z).abs() > 1.0
            })
            .unwrap();

        let (del_edges, del_verts) = {
            let mut state = ArenaNotifyState::new(&b);
            let mut env = state.env(None);
            delete_faces_batch(
                &mut k,
                &mut b,
                &mut env,
                &side_faces,
                Some(&[vertical_edge]),
            )
            .unwrap()
        };
        assert_eq!(del_edges.len(), 3);
        assert!(del_verts.is_empty());
        assert!(edge::is_wire(&b, vertical_edge).unwrap());
        // The preserved wire joins top and bottom into a single connected shell.
        assert_eq!(p1::shells(&mut k, &b, None).unwrap().len(), 1);
    }

    #[test]
    fn delete_faces_batch_all_faces_destroys_empty_shell() {
        use super::{delete_faces_batch, p1, Kernel, Point3};
        use crate::primitive::api_primitives::create_box;
        use crate::topology::brep::p2::ArenaNotifyState;

        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::ZERO, 10.0, 10.0, 10.0).unwrap();
        b.set_editing_enabled(true);

        let all_faces = p1::faces(&b, None).unwrap();
        let (del_edges, del_verts) = {
            let mut state = ArenaNotifyState::new(&b);
            let mut env = state.env(None);
            delete_faces_batch(&mut k, &mut b, &mut env, &all_faces, None).unwrap()
        };
        assert_eq!(del_edges.len(), 12);
        assert_eq!(del_verts.len(), 8);
        assert!(p1::faces(&b, None).unwrap().is_empty());
        assert!(p1::edges(&b, None).unwrap().is_empty());
        assert!(p1::vertices(&b, None).unwrap().is_empty());
        assert!(p1::shells(&mut k, &b, None).unwrap().is_empty());
        assert_eq!(p1::regions(&b, None).unwrap().len(), 1);
    }

    #[test]
    fn delete_faces_batch_merges_multiple_regions_in_one_batch() {
        use super::{delete_faces_batch, p1, Kernel, Point3};
        use crate::boolean::api_brep::boolean_difference;
        use crate::primitive::api_primitives::create_box;
        use crate::topology::brep::p2::ArenaNotifyState;
        use crate::topology::brep::validation::{check_brep, CheckLevel};

        let mut k = Kernel::default();
        let outer = create_box(&mut k, Point3::ZERO, 20.0, 20.0, 20.0).unwrap();
        let cavity = create_box(&mut k, Point3::new(5.0, 5.0, 5.0), 10.0, 10.0, 10.0).unwrap();
        let mut b = boolean_difference(&mut k, outer, cavity).unwrap();
        assert_eq!(p1::regions(&b, None).unwrap().len(), 3);
        b.set_editing_enabled(true);

        // Delete one outer face and one cavity face in the same batch: triggers two
        // region merges in one batch and leaves two disconnected open shells in the
        // single infinite region.
        let faces = p1::faces(&b, None).unwrap();
        let outer_face = *faces
            .iter()
            .find(|&&f| {
                let bb = crate::query::api_queries::face_bounding_box(&k, &b, f, true).unwrap();
                bb.max.x > 19.0 && bb.min.x > 19.0
            })
            .unwrap();
        let cavity_face = *faces
            .iter()
            .find(|&&f| {
                let bb = crate::query::api_queries::face_bounding_box(&k, &b, f, true).unwrap();
                (bb.max.x - 15.0).abs() < 1e-6 && (bb.min.x - 15.0).abs() < 1e-6
            })
            .unwrap();

        let (del_edges, del_verts) = {
            let mut state = ArenaNotifyState::new(&b);
            let mut env = state.env(None);
            delete_faces_batch(&mut k, &mut b, &mut env, &[outer_face, cavity_face], None).unwrap()
        };
        assert!(del_edges.is_empty());
        assert!(del_verts.is_empty());
        assert_eq!(p1::faces(&b, None).unwrap().len(), 10);
        assert_eq!(p1::regions(&b, None).unwrap().len(), 1);
        assert_eq!(p1::shells(&mut k, &b, None).unwrap().len(), 2);

        b.refresh_cached_topology();
        b.use_arena_naming().unwrap();
        let lines = check_brep(&mut k, &mut b, CheckLevel::Level2)
            .unwrap()
            .lines();
        assert!(lines.is_empty(), "{lines:?}");
    }

    #[test]
    fn delete_faces_batch_rejects_missing_or_duplicate_face_without_edits() {
        use super::{delete_faces_batch, p1, FaceId, Kernel, Point3, SolidError, TopologyFailure};
        use crate::primitive::api_primitives::create_box;
        use crate::topology::brep::p2::ArenaNotifyState;

        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::ZERO, 10.0, 10.0, 10.0).unwrap();
        b.set_editing_enabled(true);
        let faces = p1::faces(&b, None).unwrap();
        let live = faces[0];
        let missing = FaceId::from_index(9999);

        for invalid_batch in [vec![live, missing], vec![live, live]] {
            let err = {
                let mut state = ArenaNotifyState::new(&b);
                let mut env = state.env(None);
                delete_faces_batch(&mut k, &mut b, &mut env, &invalid_batch, None)
            }
            .unwrap_err();
            assert_eq!(
                err,
                SolidError::topology(super::OP, TopologyFailure::NotInBrep),
                "unexpected error: {err:?}"
            );
            // Every face and its face uses must still be intact and resolvable.
            assert_eq!(p1::faces(&b, None).unwrap().len(), 6);
            assert!(b.face(live).is_ok());
            assert_eq!(p1::edges(&b, None).unwrap().len(), 12);
            assert_eq!(p1::vertices(&b, None).unwrap().len(), 8);
        }
    }

    #[test]
    fn delete_faces_batch_compacts_edge_list_when_wire_edgeuse_destroy_is_cancelled() {
        use super::{delete_faces_batch, p1, FaceId, Kernel, Point3, Result, SolidError};
        use crate::error::EntityRef;
        use crate::geom::attribute::{
            ids, Attribute, AttributeHandlers, AttributeView, Behavior, ObjectKey, Placement,
        };
        use crate::primitive::api_primitives::create_box;
        use crate::topology::brep::p2::ArenaNotifyState;
        use crate::topology::loopuse::notify_ref;
        use std::collections::BTreeSet;
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::sync::Arc;

        #[derive(Clone, Debug)]
        struct CancelWireEdgeuse {
            edge_keys: BTreeSet<ObjectKey>,
            saw_wire_edge: Arc<AtomicBool>,
        }
        impl PartialEq for CancelWireEdgeuse {
            fn eq(&self, other: &Self) -> bool {
                self.edge_keys == other.edge_keys
                    && Arc::ptr_eq(&self.saw_wire_edge, &other.saw_wire_edge)
            }
        }
        impl crate::geom::attribute::AttributeHandlersBase for CancelWireEdgeuse {
            fn clone_box(&self) -> Box<dyn crate::geom::attribute::AttributeHandlers> {
                Box::new(self.clone())
            }
            fn as_any(&self) -> &dyn ::std::any::Any {
                self
            }
            fn eq_dyn(&self, other: &dyn crate::geom::attribute::AttributeHandlers) -> bool {
                other.as_any().downcast_ref::<Self>().is_some_and(|other| other == self)
            }
        }
        impl AttributeHandlers for CancelWireEdgeuse {
            fn destruction(
                &self,
                _view: &AttributeView<'_>,
                deleted: ObjectKey,
            ) -> Result<Vec<Placement>> {
                if self.edge_keys.contains(&deleted) {
                    self.saw_wire_edge.store(true, Ordering::SeqCst);
                } else if self.saw_wire_edge.load(Ordering::SeqCst) {
                    return Err(SolidError::cancelled("test::cancel_wire_edgeuse"));
                }
                Ok(Vec::new())
            }
        }

        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::ZERO, 10.0, 10.0, 10.0).unwrap();
        b.set_editing_enabled(true);
        let side_faces: Vec<FaceId> = p1::faces(&b, None)
            .unwrap()
            .into_iter()
            .filter(|&f| {
                let bb = crate::query::api_queries::face_bounding_box(&k, &b, f, true).unwrap();
                (bb.max.z - bb.min.z).abs() > 1.0
            })
            .collect();
        assert_eq!(side_faces.len(), 4);

        let saw_wire_edge = Arc::new(AtomicBool::new(false));
        let mut state = ArenaNotifyState::new(&b);
        let edge_keys: BTreeSet<ObjectKey> = p1::edges(&b, None)
            .unwrap()
            .into_iter()
            .map(|e| notify_ref(EntityRef::Edge(e)).key)
            .collect();
        let attr_handle = state
            .attributes
            .insert(Attribute::application(
                ids::USER_1,
                Behavior::Reference,
                CancelWireEdgeuse {
                    edge_keys: edge_keys.clone(),
                    saw_wire_edge: Arc::clone(&saw_wire_edge),
                },
            ))
            .unwrap();
        for key in edge_keys {
            state.attributes.add_attribute(key, attr_handle).unwrap();
        }
        for (eu, _) in b.edgeuses().iter() {
            state
                .attributes
                .add_attribute(notify_ref(EntityRef::Edgeuse(eu)).key, attr_handle)
                .unwrap();
        }

        let err = {
            let mut env = state.env(None);
            delete_faces_batch(&mut k, &mut b, &mut env, &side_faces, None)
        }
        .unwrap_err();
        assert!(err.is_cancelled(), "expected Cancelled, got {err:?}");
        assert!(saw_wire_edge.load(Ordering::SeqCst));
        // Every edge still listed in `edge_list` must resolve in the arena (the deleted
        // wire edge was compacted out even on the error exit).
        for e in p1::edges(&b, None).unwrap() {
            assert!(b.edge(e).is_ok(), "dangling edge {e:?} left in edge_list");
        }
        assert_eq!(p1::edges(&b, None).unwrap().len(), 11);
        // No surviving edge use may still point to a deleted edge, vertex use, or mate.
        for (eu, rec) in b.edgeuses().iter() {
            if let Some(e) = rec.edge {
                assert!(
                    b.edge(e).is_ok(),
                    "surviving edgeuse {eu:?} points to deleted edge {e:?}"
                );
            }
            if let Some(vu) = rec.vertexuse {
                assert!(
                    b.vertexuse(vu).is_ok(),
                    "surviving edgeuse {eu:?} points to deleted vertexuse {vu:?}"
                );
            }
            for neighbor in [rec.ccw, rec.cw].into_iter().flatten() {
                assert!(
                    b.edgeuse(neighbor).is_ok(),
                    "surviving edgeuse {eu:?} points to deleted neighbor {neighbor:?}"
                );
            }
        }
    }

    #[test]
    fn delete_faces_batch_compacts_face_list_when_face_destroy_is_cancelled() {
        use super::{delete_faces_batch, p1, Kernel, Point3, Result, SolidError};
        use crate::error::EntityRef;
        use crate::geom::attribute::{
            ids, Attribute, AttributeHandlers, AttributeView, Behavior, ObjectKey, Placement,
        };
        use crate::primitive::api_primitives::create_box;
        use crate::topology::brep::p2::ArenaNotifyState;
        use crate::topology::loopuse::notify_ref;

        #[derive(Clone, Debug, PartialEq)]
        struct CancelFaceDestroy;
        impl crate::geom::attribute::AttributeHandlersBase for CancelFaceDestroy {
            fn clone_box(&self) -> Box<dyn crate::geom::attribute::AttributeHandlers> {
                Box::new(self.clone())
            }
            fn as_any(&self) -> &dyn ::std::any::Any {
                self
            }
            fn eq_dyn(&self, other: &dyn crate::geom::attribute::AttributeHandlers) -> bool {
                other.as_any().downcast_ref::<Self>().is_some_and(|other| other == self)
            }
        }
        impl AttributeHandlers for CancelFaceDestroy {
            fn destruction(
                &self,
                _view: &AttributeView<'_>,
                _deleted: ObjectKey,
            ) -> Result<Vec<Placement>> {
                Err(SolidError::cancelled("test::cancel_face_destroy"))
            }
        }

        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::ZERO, 10.0, 10.0, 10.0).unwrap();
        b.set_editing_enabled(true);
        let faces = p1::faces(&b, None).unwrap();
        let target = faces[0];
        let next_face = faces[1];

        let mut state = ArenaNotifyState::new(&b);
        let h = state
            .attributes
            .insert(Attribute::application(
                ids::USER_1,
                Behavior::Reference,
                CancelFaceDestroy,
            ))
            .unwrap();
        state
            .attributes
            .add_attribute(notify_ref(EntityRef::Face(target)).key, h)
            .unwrap();

        let err = {
            let mut env = state.env(None);
            delete_faces_batch(&mut k, &mut b, &mut env, &[target, next_face], None)
        }
        .unwrap_err();
        assert!(err.is_cancelled(), "expected Cancelled, got {err:?}");
        // The cancelled face had its face uses removed, so its record and `face_list`
        // entry must both be gone; all remaining listed faces must resolve with live uses.
        assert!(b.face(target).is_err());
        let surviving = p1::faces(&b, None).unwrap();
        assert_eq!(surviving.len(), 5);
        assert!(!surviving.contains(&target));
        for f in surviving {
            let rec = b.face(f).unwrap();
            let fu = rec.faceuse.expect("surviving face must have a faceuse");
            assert!(b.faceuse(fu).is_ok());
        }
    }

    #[test]
    fn delete_faces_batch_matches_wire_split_shell_faceuse_order() {
        use super::{delete_face, delete_faces_batch, p1, DeleteFaceOptions, Kernel, Point3};
        use crate::primitive::api_primitives::create_box;
        use crate::topology::brep::p2::ArenaNotifyState;
        use crate::topology::brep::p4::{delete_edge, delete_vertex, DeleteEnv};
        use crate::topology::edge;
        use crate::topology::face::p4 as face4;
        use crate::topology::integrity::derived_shell_faces;
        use crate::topology::shell::ShellMembers;
        use crate::topology::topology_traverser::{face_edges, Marks};
        use crate::topology::vertex;

        // Build two identical boxes and delete three faces meeting at one corner so the
        // resulting dangling wire chain splits off the surviving solid shell during wire
        // deletion. Batch deletion must leave the same shell face-use order and cached
        // `Shell::faces` as the per-entity loop.
        let mut k_batch = Kernel::default();
        let mut b_batch = create_box(&mut k_batch, Point3::ZERO, 10.0, 10.0, 10.0).unwrap();
        b_batch.set_editing_enabled(true);

        let mut k_loop = Kernel::default();
        let mut b_loop = create_box(&mut k_loop, Point3::ZERO, 10.0, 10.0, 10.0).unwrap();
        b_loop.set_editing_enabled(true);

        let del_batch: Vec<_> = p1::faces(&b_batch, None)
            .unwrap()
            .into_iter()
            .take(3)
            .collect();
        let del_loop: Vec<_> = p1::faces(&b_loop, None)
            .unwrap()
            .into_iter()
            .take(3)
            .collect();

        {
            let mut state = ArenaNotifyState::new(&b_batch);
            let mut env = state.env(None);
            delete_faces_batch(&mut k_batch, &mut b_batch, &mut env, &del_batch, None).unwrap();
        }
        {
            let mut state = ArenaNotifyState::new(&b_loop);
            let mut env = state.env(None);
            let mut marks = Marks::default();
            let mut edges = Vec::new();
            let mut verts = Vec::new();
            for &f in &del_loop {
                for e in face_edges(&b_loop, f).unwrap() {
                    if !edges.contains(&e) {
                        edges.push(e);
                    }
                }
                for v in face4::vertices(&b_loop, f, None, false, None).unwrap() {
                    if !verts.contains(&v) {
                        verts.push(v);
                    }
                }
                delete_face(
                    &mut k_loop,
                    &mut b_loop,
                    &mut env,
                    &mut marks,
                    f,
                    DeleteFaceOptions::default(),
                )
                .unwrap();
            }
            for e in edges {
                if edge::is_wire(&b_loop, e).unwrap() {
                    let mut del = DeleteEnv::from_notify(&mut env);
                    delete_edge(&mut k_loop, &mut b_loop, &mut del, e, None).unwrap();
                }
            }
            for v in verts {
                if vertex::is_shell_vertex(&b_loop, v).unwrap() {
                    let mut del = DeleteEnv::from_notify(&mut env);
                    delete_vertex(&mut k_loop, &mut b_loop, &mut del, v).unwrap();
                }
            }
        }

        let batch_shells = p1::shells(&mut k_batch, &b_batch, None).unwrap();
        let loop_shells = p1::shells(&mut k_loop, &b_loop, None).unwrap();
        assert_eq!(batch_shells.len(), loop_shells.len());
        assert_eq!(batch_shells.len(), 1);

        let batch_fus = match &b_batch.shell(batch_shells[0]).unwrap().members {
            ShellMembers::Faceuses(list) => list.clone(),
            other => panic!("expected face-use shell, got {other:?}"),
        };
        let loop_fus = match &b_loop.shell(loop_shells[0]).unwrap().members {
            ShellMembers::Faceuses(list) => list.clone(),
            other => panic!("expected face-use shell, got {other:?}"),
        };
        assert_eq!(batch_fus, loop_fus);
        assert_eq!(
            b_batch.shell(batch_shells[0]).unwrap().faces,
            derived_shell_faces(&b_batch, batch_shells[0]).unwrap()
        );
    }
}
