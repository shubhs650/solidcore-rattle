// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p4` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep3::topology::brep::p4::*;
pub use ::solidcore_brep6::topology::brep::p4::*;

use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::BREP_TYPE;
use crate::geom::attribute::AttributeStore;
use crate::geom::context::{Context, MarkLock, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{xsect_tol_3d_from_zones, zone_tol_3d, SmallTopoType};
use crate::heal::stitch::p1::{DefaultStitchCallback, Stitch, StitchCallback};
use crate::heal::stitch::p2::{ClosedGap, MinGapRequest};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3, EFF_ZERO, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p2 as query_face2;
use crate::surface::cone::Cone;
use crate::surface::surface::assert_valid::{
    fails_internal_pole_test, fails_net_fold_test, opposite_boundaries_coincide, surface_approx_tol,
};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1::{self as brep1, LockBrepBox};
use crate::topology::brep::p2::{self as brep2, NotifyArg};
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::face::p3 as face3;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology_traverser::{self, Entity, Marks};
use crate::topology::{
    loopuse, vertex, vertexuse, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, Loop,
    LoopId, Loopuse, LoopuseId, LoopuseStart, RegionId, Shell, ShellId, VertexId, VertexuseId,
    VertexuseOwner,
};

/// `SmOwningTopology::PostInsert` of a face use at the end of a shell's list (the
/// arena model's face list of the shell follows).
#[cfg(test)]
fn shell_post_insert_faceuse(b: &mut Brep, s: ShellId, fu: FaceuseId) -> Result<()> {
    let members = &mut b.shell_mut(s)?.members;
    match members {
        ShellMembers::Empty => *members = ShellMembers::Faceuses(vec![fu]),
        ShellMembers::Faceuses(list) => list.push(fu),
        // upstream would splice the face use into the edge-use / vertex-use ring
        _ => {
            return Err(SolidError::invalid_input(
                OP_DELETE_EDGE,
                "face use inserted into a wire or vertex shell list",
            ))
        }
    }
    let face = b.faceuse(fu)?.face;
    b.faceuse_mut(fu)?.shell = Some(s);
    if let Some(f) = face {
        b.shell_mut(s)?.faces.push(f);
    }
    sync_faceuse_links(b, s)
}

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;

    /// (not upstream) A face whose domain ends a hair past an interior knot of its surface (a
    /// tangent rail's trims straying by rounding past the surface it was extended from) keeps
    /// the snapping tolerance's span past that knot when the surface is shrunk to it. The
    /// surface runs 0.1 a unit of v: trimmed at 5e-6 past the knot v = 1, beyond the trim's
    /// own knot snapping (1e-6 (1 + v), 2e-6 here), the last span's two control points along
    /// v would lie 5e-7 apart, within test #2's 1e-6: test #2 reads them at the interior knot
    /// u = 0.5 and finds an internal pole. A face ending 1e-4 past the knot leaves points 1e-5
    /// apart, no pole, and is trimmed where it ends, as before.
    #[test]
    fn shrinking_past_an_interior_knot_leaves_no_sliver_span() {
        use crate::geom::tol::USE_DEFAULT;
        use crate::nurbs::b_spline_surface::BSplineSurface;
        use crate::nurbs::math::{CPoint, NOW};
        use crate::nurbs::srf_basic::Surface as NlSurface;
        use crate::surface::surface::Surface;
        use crate::topology::brep::p2::ArenaNotifyState;
        use crate::topology::brep::p3::new_brep;
        use crate::topology::brep::p8::{create_face_from_surface, FaceBuildEnv};
        use crate::topology::brep_cache::{arena_identity, CacheObject};
        use crate::topology::topology_traverser::Marks;

        for (hair, runs_on) in [(5e-6, true), (1e-4, false)] {
            // the 1 x 0.1 rectangle in z = 0 run on to v = 2 (y = 0.2), bilinear, with knots at
            // u = 0.5 and v = 1
            let net = (0..3)
                .map(|i| {
                    (0..3)
                        .map(|j| CPoint::new(0.5 * f64::from(i), 0.1 * f64::from(j), 0.0, NOW))
                        .collect()
                })
                .collect();
            let nurb = NlSurface::new(
                net,
                1,
                1,
                vec![0.0, 0.0, 0.5, 1.0, 1.0],
                vec![0.0, 0.0, 1.0, 2.0, 2.0],
            )
            .unwrap();
            let surface = Surface::from(BSplineSurface::from_nurb(nurb, false));
            let mut k = Kernel::default();
            let mut b = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT).unwrap();
            let domain = Extent2d::from_points(Point2::new(0.0, 0.0), Point2::new(1.0, 1.0 + hair));
            let face = {
                let mut state = ArenaNotifyState::new(&b);
                let mut env = state.env(None);
                let mut marks = Marks::default();
                let keys = |f| arena_identity(CacheObject::Face(f));
                let mut fenv = FaceBuildEnv {
                    env: &mut env,
                    marks: &mut marks,
                    this_face: &keys,
                };
                create_face_from_surface(&mut k, &mut b, Some(surface), &domain, &mut fenv).unwrap()
            };
            shrink_geometry(&k, &mut b).unwrap();
            let shrunk = face2::surface(&b, face)
                .unwrap()
                .unwrap()
                .natural_uv_domain_with_nurb(&k)
                .unwrap();
            // the snapping tolerance: a thousandth of the face domain's diagonal
            let tol = (1.0 + (1.0 + hair) * (1.0 + hair)).sqrt() / 1000.0;
            let end = if runs_on { 1.0 + tol } else { 1.0 + hair };
            assert!((shrunk.max().y - end).abs() < 1e-12, "{hair}: {shrunk:?}");
            let kept = face2::surface(&b, face).unwrap().unwrap();
            assert!(!fails_internal_pole_test(&k, kept).unwrap(), "{hair}");
            assert_eq!(shrunk.min().y, 0.0);
        }
    }

    /// (not upstream) A plane shrunk to a face narrower in v than test #6's tolerance for two
    /// iso lines (two zone tolerances, 2e-5) keeps its own v bounds and is still trimmed in u,
    /// so its opposite boundaries stay apart and test #6 passes; a face wide both ways is
    /// trimmed both ways, as before. The unit plane in z = 0 with a face 0.6 wide in u and
    /// 1.5e-5 in v, then 0.4 in v. A face 1.5e-5 by 5e-6 keeps both: its u iso lines, 5e-6
    /// long, are too short for the test to compare until its v bounds are given back. Each
    /// face is made rectangularly trimmed; after the shrink its rectangular-trim flag is reset,
    /// also where the face keeps the whole plane and the surface is not trimmed at all.
    #[test]
    fn a_plane_shrunk_to_a_strip_keeps_its_bounds_across_it() {
        use crate::geom::tol::USE_DEFAULT;
        use crate::math::{Point3, Vec2};
        use crate::surface::plane::Plane;
        use crate::topology::brep::p2::ArenaNotifyState;
        use crate::topology::brep::p3::new_brep;
        use crate::topology::brep::p8::{create_face_from_surface, FaceBuildEnv};
        use crate::topology::brep_cache::{arena_identity, CacheObject};
        use crate::topology::topology_traverser::Marks;

        let whole = (0.0, 1.0);
        for (face_u, face_v, kept_u, kept_v) in [
            ((0.2, 0.8), (0.5, 0.5 + 1.5e-5), (0.2, 0.8), whole),
            ((0.2, 0.8), (0.5, 0.7), (0.2, 0.8), (0.5, 0.7)),
            ((0.5, 0.5 + 1.5e-5), (0.5, 0.5 + 5e-6), whole, whole),
        ] {
            let case = format!("{face_u:?} x {face_v:?}");
            let plane = Plane::new(
                Point3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec2::new(1.0, 1.0),
                &Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0),
            );
            let mut k = Kernel::default();
            let mut b = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT).unwrap();
            let domain = Extent2d::from_bounds(face_u.0, face_v.0, face_u.1, face_v.1);
            let face = {
                let mut state = ArenaNotifyState::new(&b);
                let mut env = state.env(None);
                let mut marks = Marks::default();
                let keys = |f| arena_identity(CacheObject::Face(f));
                let mut fenv = FaceBuildEnv {
                    env: &mut env,
                    marks: &mut marks,
                    this_face: &keys,
                };
                let surface = Some(Surface::from(plane));
                create_face_from_surface(&mut k, &mut b, surface, &domain, &mut fenv).unwrap()
            };
            // the face is made rectangularly trimmed; once its domain is no longer the
            // rectangle of its trims, the flag must not claim it is
            assert_eq!(b.face(face).unwrap().rectangular_trim, 1, "{case}");
            shrink_geometry(&k, &mut b).unwrap();
            let flag = b.face(face).unwrap().rectangular_trim;
            assert_eq!(flag, face2::UNSURE, "{case}");
            let kept = face2::surface(&b, face).unwrap().unwrap();
            let shrunk = kept.natural_uv_domain_with_nurb(&k).unwrap();
            let (lo, hi) = (shrunk.min(), shrunk.max());
            let got = [lo.x, hi.x, lo.y, hi.y];
            let want = [kept_u.0, kept_u.1, kept_v.0, kept_v.1];
            for (g, w) in got.into_iter().zip(want) {
                assert!((g - w).abs() < 1e-12, "{case}: {shrunk:?}");
            }
            let a_tol = surface_approx_tol(&k, kept).unwrap();
            for dir in [SurfParamType::U, SurfParamType::V] {
                let coincide = opposite_boundaries_coincide(&k, kept, dir, a_tol).unwrap();
                assert_eq!(coincide, Some(false), "{case} {dir:?}");
            }
        }
    }

    /// `delete pEU` / `delete pShell` / `delete pFace` (#556): each destructor notifies
    /// `SM_NO_DESTRUCTION` once per installed callback, the record leaves its arena and
    /// the object leaves its attributes while the other users stay.
    #[test]
    fn retained_edge_and_vertex_deletion_notify_the_actual_body() {
        use crate::geom::attribute::{ids, Attribute, Behavior};
        use crate::math::Point3;
        use crate::topology::edge::notification_test_support as callbacks;

        for delete_connected_vertex in [true, false] {
            let mut k = Kernel::default();
            let mut b = crate::primitive::api_primitives::create_box(
                &mut k,
                Point3::ZERO,
                10.0,
                20.0,
                30.0,
            )
            .unwrap();
            let serial = b.notify_serial().unwrap();
            b.set_editing_enabled(true);
            let legacy_key = b.key();
            let key_of = |entity| super::super::p3::topology_ref(serial, entity);
            let body = key_of(EntityRef::Brep(crate::topology::BrepId::from_index(0)));
            assert_ne!(legacy_key, body.key);
            let edge = b.edge_list()[0];
            let vertex = b.vertex_list()[0];
            let mut records = crate::topology::topology::NotifyRecords::new();
            super::super::p3::seed_records(&mut records, &b, &key_of);
            let mut attributes = AttributeStore::default();
            let marker = attributes
                .insert(Attribute::long(ids::USER_1, 917, Behavior::Reference))
                .unwrap();
            attributes.add_attribute(body.key, marker).unwrap();
            let events = callbacks::install(&mut k.context);
            k.context.set_doing_boolean(true);
            let result = Context::with_notification_context(&mut k, |k, context| {
                let mut env = DeleteEnv {
                    records: &mut records,
                    attributes: &mut attributes,
                    key_of: &key_of,
                    context: Some(context),
                };
                if delete_connected_vertex {
                    delete_vertex_with_body_identity(k, &mut b, &mut env, vertex, body)
                } else {
                    delete_edge_with_body_identity(k, &mut b, &mut env, edge, None, body)
                }
            })
            .unwrap();
            let entity = if delete_connected_vertex {
                EntityRef::Vertex(vertex)
            } else {
                EntityRef::Edge(edge)
            };
            if delete_connected_vertex {
                let e = result.unwrap_err();
                assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR));
                assert_eq!(e.topology_failure(), Some(&TopologyFailure::VertexHasEdges));
                b.vertex(vertex).unwrap();
            } else {
                result.unwrap();
                assert!(!b.edge_list().contains(&edge));
            }
            assert_eq!(b.key(), legacy_key);
            assert!(k.context.doing_boolean());
            assert_eq!(attributes.users(marker).unwrap(), &[body.key]);
            callbacks::assert_installed(&k.context, &events);
            let events = events.lock().unwrap();
            assert_eq!(events[0].caller, body);
            assert_eq!(events[0].operation, NotifyOperation::PreEdit);
            assert_eq!(events[0].data, [Some(body), None, None]);
            assert!(events.iter().any(|event| event.caller == key_of(entity)
                && event.operation == NotifyOperation::PreEdit));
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
    fn edgeuse_shell_and_face_destructors_notify_and_clear_attributes() {
        use crate::curve::curve::Curve;
        use crate::geom::attribute::{Attribute, Behavior};
        use crate::topology::edge::notification_test_support as callbacks;
        use crate::topology::loopuse::notify_ref as key_of;

        let mut k = Kernel::default();
        let events = callbacks::install(&mut k.context);
        let mut b = Brep::new_with_infinite_region().unwrap();
        b.set_editing_enabled(true);
        let line = crate::curve::line::Line::from_points(Vec3::ZERO, Vec3::X, 3);
        let interval = line.natural_interval();
        let e = crate::topology::brep::p5::create_wire_edge_from_curve(
            &mut k,
            &mut b,
            Curve::from(line),
            interval,
        )
        .unwrap();
        let eu = b.edge(e).unwrap().edgeuses[0];
        let shell = eu1::shell(&b, eu).unwrap().unwrap();
        let domain = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let plane = crate::surface::plane::Plane::create_canonical(
            &crate::geom::axis2_placement::Axis2Placement::IDENTITY,
        )
        .unwrap();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut attributes = AttributeStore::default();
        let face = {
            let mut marks = Marks::default();
            let this_face = |f: FaceId| key_of(EntityRef::Face(f));
            let mut env = NotifyEnv {
                records: &mut records,
                attributes: &mut attributes,
                context: None,
                key_of: &key_of,
            };
            let mut fenv = crate::topology::brep::p8::FaceBuildEnv {
                env: &mut env,
                marks: &mut marks,
                this_face: &this_face,
            };
            crate::topology::brep::p8::create_face_from_surface(
                &mut k,
                &mut b,
                Some(Surface::from(plane)),
                &domain,
                &mut fenv,
            )
            .unwrap()
        };
        let targets = [
            key_of(EntityRef::Edgeuse(eu)),
            key_of(EntityRef::Shell(shell)),
            key_of(EntityRef::Face(face)),
        ];
        let survivor = key_of(EntityRef::Edge(e));
        let shared = attributes
            .insert(Attribute::long(81, 912, Behavior::Reference))
            .unwrap();
        attributes.add_attribute(survivor.key, shared).unwrap();
        for t in targets {
            attributes.add_attribute(t.key, shared).unwrap();
        }
        events.lock().unwrap().clear();
        let mut env = NotifyEnv {
            records: &mut records,
            attributes: &mut attributes,
            context: None,
            key_of: &key_of,
        };
        eu2::destroy(&mut k, &mut b, eu, &mut env).unwrap();
        shell::destroy(&mut k, &mut b, shell, &mut env).unwrap();
        face3::destroy(&mut k, &mut b, face, &mut env).unwrap();
        assert!(b.edgeuse(eu).is_err() && b.shell(shell).is_err() && b.face(face).is_err());
        assert_eq!(attributes.users(shared).unwrap(), vec![survivor.key]);
        let destroyed: Vec<_> = events
            .lock()
            .unwrap()
            .iter()
            .filter(|ev| ev.operation == NotifyOperation::Destruction)
            .map(|ev| ev.caller)
            .collect();
        // (the user and the system callback, in that order, for each object)
        let expected: Vec<_> = targets.iter().flat_map(|&t| [t, t]).collect();
        assert_eq!(destroyed, expected);
        assert!(!k.context.doing_boolean());
    }

    /// The deletions refuse a B-rep not open for editing with `EditingDisabled`, keeping
    /// `SM_ERR`, and a missing link of the B-rep's own is a defect with the null-pointer
    /// status, built at its site.
    #[test]
    fn deletions_report_the_edit_lock_and_a_broken_link_by_cause() {
        use crate::math::Point3;
        let box_brep = |k: &mut Kernel| {
            crate::primitive::api_primitives::create_box(k, Point3::ZERO, 10.0, 20.0, 30.0).unwrap()
        };
        let mut k = Kernel::default();
        let mut b = box_brep(&mut k);
        b.set_editing_enabled(false);
        let (edge, vertex) = (b.edge_list()[0], b.vertex_list()[0]);
        let edge_err =
            with_local_env(|env| delete_edge(&mut k, &mut b, env, edge, None)).unwrap_err();
        let vertex_err =
            with_local_env(|env| delete_vertex(&mut k, &mut b, env, vertex)).unwrap_err();
        for (e, op) in [(edge_err, OP_DELETE_EDGE), (vertex_err, OP_DELETE_VERTEX)] {
            assert_eq!(
                e.topology_failure(),
                Some(&TopologyFailure::EditingDisabled)
            );
            assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR));
            assert_eq!(e.kind(), crate::error::ErrorKind::InvalidInput);
            assert_eq!(e.operation(), op);
        }
        assert!(b.edge_list().contains(&edge) && b.vertex_list().contains(&vertex));

        // the mate side of a manifold edge loses its loop use
        let mut b = box_brep(&mut k);
        b.set_editing_enabled(true);
        let edge = b.edge_list()[0];
        assert!(edge::is_manifold(&b, edge).unwrap());
        let eu = eu1::primary_edgeuse(&b, edge).unwrap().unwrap();
        let mate = eu1::mate(&b, eu).unwrap().unwrap();
        b.edgeuse_mut(mate).unwrap().owner = EdgeuseOwner::Loopuse(None);
        let e = with_local_env(|env| delete_edge(&mut k, &mut b, env, edge, None)).unwrap_err();
        assert_eq!(
            e.topology_failure(),
            Some(&TopologyFailure::Defect { why: EU_NO_LU })
        );
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
        assert!(e.is_defect(), "{e}");
        assert_eq!(e.operation(), OP_DELETE_EDGE);
        // built at its call site (`#[track_caller]`), not in the helper
        let origin = |e: &SolidError| match e {
            SolidError::Failed(f) => (f.origin().file().to_owned(), f.origin().line()),
            _ => (String::new(), 0),
        };
        let here = line!() + 1;
        let probe = broken_link::<()>(None, OP_DELETE_EDGE, EU_NO_LU).unwrap_err();
        assert_eq!(origin(&probe).1, here);
        let (file, line) = origin(&e);
        assert!(file.ends_with("p4.rs") && line != here, "{file}:{line}");
    }

    #[test]
    fn stitch_of_an_empty_brep_stitches_nothing() {
        let mut k = Kernel::default();
        let mut b = Brep::new();
        let r = stitch_faces(&mut k, &mut b, 1e-3, None, false).unwrap();
        assert_eq!(r.stitched_edges, 0);
        assert_eq!(r.lamina_edges, 0);
        assert_eq!(r.max_vertex_edge_gap, 0.0);
        assert_eq!(r.max_edge_face_trim_curve_gap, 0.0);
    }

    #[test]
    fn removing_a_faceuse_moves_the_shell_head_and_keeps_the_faces_in_step() {
        let mut b = Brep::new();
        let s = b.add_shell_record(Shell::default()).unwrap();
        let mut fus = Vec::new();
        for _ in 0..3 {
            let f = b.add_face_record(crate::topology::Face::new(s)).unwrap();
            let fu = b
                .add_faceuse_record(crate::topology::Faceuse::default())
                .unwrap();
            b.faceuse_mut(fu).unwrap().face = Some(f);
            b.shell_mut(s).unwrap().shell_type = ShellType::Faceuse;
            shell_post_insert_faceuse(&mut b, s, fu).unwrap();
            fus.push(fu);
        }
        assert_eq!(shell_head(&b, s).unwrap(), Some(EntityRef::Faceuse(fus[0])));
        shell_remove_faceuse(&mut b, s, fus[0], OP_DELETE_EDGE).unwrap();
        assert_eq!(shell_head(&b, s).unwrap(), Some(EntityRef::Faceuse(fus[1])));
        assert_eq!(b.shell(s).unwrap().faces.len(), 2);
        assert_eq!(b.faceuse(fus[0]).unwrap().shell, None);
        // not on the list any more: a defect with SM_ERR, nothing changed
        let e = shell_remove_faceuse(&mut b, s, fus[0], OP_DELETE_EDGE).unwrap_err();
        assert!(e.is_defect(), "{e}");
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR));
        assert_eq!(
            b.shell(s).unwrap().get_faceuses().unwrap(),
            vec![fus[1], fus[2]]
        );
    }

    #[test]
    fn removed_faces_leave_the_brep_face_list() {
        let mut b = Brep::new();
        let s = b.add_shell_record(Shell::default()).unwrap();
        let f0 = b.add_face_record(crate::topology::Face::new(s)).unwrap();
        let f1 = b.add_face_record(crate::topology::Face::new(s)).unwrap();
        b.remove_face_record(f0).unwrap();
        assert_eq!(brep1::faces(&b, None).unwrap(), vec![f1]);
        b.set_face_list(vec![f1]).unwrap();
    }

    #[test]
    fn remove_loop_without_loop_notifies_first() {
        // the notification comes before the null dereference upstream: it resets the
        // face's rectangular-trim flag, then the null loop is the dereference error
        let mut b = Brep::new();
        let s = b.add_shell_record(Shell::default()).unwrap();
        let f = b.add_face_record(crate::topology::Face::new(s)).unwrap();
        b.face_mut(f).unwrap().rectangular_trim = face2::UNSURE + 1;
        let r = face_remove_loop(&mut b, f, None);
        assert!(matches!(r, Err(SolidError::InvalidInput { .. })));
        assert_eq!(b.face(f).unwrap().rectangular_trim, face2::UNSURE);
    }

    /// #21218: deleting the second internal seam of a single-face doubly-periodic body
    /// (whose radial edge uses sit on two different loops of that same face after the first
    /// seam split the loop) merges those two loops on the face instead of destroying the
    /// face as a self-merge.
    #[test]
    fn deleting_a_second_internal_seam_keeps_the_surviving_face() {
        let mut k = Kernel::default();
        let mut b =
            crate::primitive::api_primitives::create_torus(&mut k, crate::Point3::ZERO, 10.0, 3.0)
                .unwrap();
        let face = b.face_list()[0];
        let edges = b.edge_list().to_vec();
        assert_eq!(b.face_list().len(), 1);
        assert_eq!(edges.len(), 2);

        b.set_editing_enabled(true);
        with_local_env(|env| {
            delete_edge(&mut k, &mut b, env, edges[0], Some(face))?;
            delete_edge(&mut k, &mut b, env, edges[1], Some(face))
        })
        .unwrap();

        assert_eq!(b.face_list(), &[face]);
        assert!(b.face(face).is_ok());
        assert!(b.edge_list().is_empty());
        let loops = face2::loops(&b, face, false, None).unwrap();
        assert_eq!(loops.len(), 1);
        let lu = b.loop_(loops[0]).unwrap().loopuse.unwrap();
        assert_eq!(loopuse::orientation(&b, lu).unwrap(), OrientType::Same);
        assert!(loopuse::is_vertex_loopuse(&b, lu).unwrap());

        // When the face also carries an existing inner loop, promoting the split loop to
        // outer must place it back at index 0 of both face uses' loop lists (outer first).
        let mut b2 =
            crate::primitive::api_primitives::create_torus(&mut k, crate::Point3::ZERO, 10.0, 3.0)
                .unwrap();
        let face2_id = b2.face_list()[0];
        let edges2 = b2.edge_list().to_vec();
        let hole_l = b2
            .add_loop_record(Loop {
                face: face2_id,
                edges: Vec::new(),
                loopuse: None,
            })
            .unwrap();
        let hole_lu = b2.add_loopuse_record(Loopuse::default()).unwrap();
        let hole_lu_mate = b2.add_loopuse_record(Loopuse::default()).unwrap();
        b2.loopuse_mut(hole_lu).unwrap().loop_ = Some(hole_l);
        b2.loopuse_mut(hole_lu).unwrap().mate = Some(hole_lu_mate);
        b2.loopuse_mut(hole_lu).unwrap().orientation = OrientType::Opposite;
        b2.loopuse_mut(hole_lu_mate).unwrap().loop_ = Some(hole_l);
        b2.loopuse_mut(hole_lu_mate).unwrap().mate = Some(hole_lu);
        b2.loopuse_mut(hole_lu_mate).unwrap().orientation = OrientType::Opposite;
        b2.loop_mut(hole_l).unwrap().loopuse = Some(hole_lu);
        let (fu, fu_mate) = face2::faceuses(&b2, face2_id).unwrap();
        let (fu, fu_mate) = (fu.unwrap(), fu_mate.unwrap());
        faceuse_post_insert(&mut b2, fu, hole_lu).unwrap();
        faceuse_post_insert(&mut b2, fu_mate, hole_lu_mate).unwrap();

        b2.set_editing_enabled(true);
        with_local_env(|env| {
            delete_edge(&mut k, &mut b2, env, edges2[0], Some(face2_id))?;
            delete_edge(&mut k, &mut b2, env, edges2[1], Some(face2_id))
        })
        .unwrap();

        let loops2 = face2::loops(&b2, face2_id, false, None).unwrap();
        assert_eq!(loops2.len(), 2);
        assert_ne!(loops2[0], hole_l, "promoted outer loop must head the face");
        assert_eq!(loops2[1], hole_l);
        for f_use in [fu, fu_mate] {
            let head = b2.faceuse(f_use).unwrap().loopuses[0];
            assert_eq!(loopuse::orientation(&b2, head).unwrap(), OrientType::Same);
            assert_ne!(head, hole_lu);
            assert_ne!(head, hole_lu_mate);
        }
    }

    #[test]
    fn delete_bridge_wire_edge_rebuilds_shell_faces_caches() {
        use crate::primitive::api_primitives::create_box;
        use crate::topology::brep::p2::ArenaNotifyState;
        use crate::topology::brep::p3::delete_faces_batch;
        use crate::topology::integrity::derived_shell_faces;

        let mut k = Kernel::default();
        let mut b = create_box(&mut k, crate::math::Point3::ZERO, 10.0, 10.0, 10.0).unwrap();
        b.set_editing_enabled(true);

        let side_faces: Vec<FaceId> = brep1::faces(&b, None)
            .unwrap()
            .into_iter()
            .filter(|&f| {
                let bb = crate::query::api_queries::face_bounding_box(&k, &b, f, true).unwrap();
                (bb.max.z - bb.min.z).abs() > 1.0
            })
            .collect();
        let bridge_wire = brep1::edges(&b, None)
            .unwrap()
            .into_iter()
            .find(|&e| {
                let bb = crate::query::api_queries::edge_bounding_box(&k, &b, e, true).unwrap();
                (bb.max.z - bb.min.z).abs() > 1.0
            })
            .unwrap();

        {
            let mut state = ArenaNotifyState::new(&b);
            let mut env = state.env(None);
            delete_faces_batch(&mut k, &mut b, &mut env, &side_faces, Some(&[bridge_wire]))
                .unwrap();
        }
        assert_eq!(brep1::shells(&mut k, &b, None).unwrap().len(), 1);

        {
            let mut state = ArenaNotifyState::new(&b);
            let mut env = state.env(None);
            let mut del = DeleteEnv::from_notify(&mut env);
            delete_edge(&mut k, &mut b, &mut del, bridge_wire, None).unwrap();
        }

        let shells = brep1::shells(&mut k, &b, None).unwrap();
        assert_eq!(shells.len(), 2);
        for s in shells {
            let expected = derived_shell_faces(&b, s).unwrap();
            assert_eq!(expected.len(), 1);
            assert_eq!(b.shell(s).unwrap().faces, expected);
        }
    }
}
