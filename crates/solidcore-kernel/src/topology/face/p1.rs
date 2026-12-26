// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p1` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::topology::face::p1::*;
pub use ::solidcore_brep1::topology::face::p1::*;
pub use ::solidcore_brep2::topology::face::p1::*;
pub use ::solidcore_brep3::topology::face::p1::*;
pub use ::solidcore_brep6::topology::face::p1::*;

use core::cmp::Ordering;

use crate::curve::curve::p2::evaluate_geometric;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_ASSERT_FAILURE,
    SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::IdentitySlot;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::periodic_extent1d::PeriodicExtent1d;
use crate::geom::tol::are_same_to_tol;
use crate::geom::vector2d::Point2;
use crate::heal::face_props::{FaceProps, LoopObject, Tri};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::{ClassGeometry, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{OrientType, TrimOptions};
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p2::{self as brep_p2, OldSurface};
use crate::topology::brep::p3 as brep_p3;
use crate::topology::brep::p4 as brep_p4;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3 as fp3;
use crate::topology::face::p4::BrepSeamObjects;
use crate::topology::loopuse as lu1;
use crate::topology::loopuse::QueryTopology;
use crate::topology::trimming_tools as tt;
use crate::topology::vertex as vx;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, VertexId, VertexuseId,
};

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::geom::attribute::ObjectKey;
    use crate::intersect::point_class::{ClassObject, ClassObjectKind};
    use crate::surface::plane::Plane;
    use crate::topology::{Faceuse, FaceuseId};

    #[derive(Debug, Clone, Copy, PartialEq)]
    struct H(LoopId);

    impl ClassObject for H {
        fn class_kind(&self) -> ClassObjectKind {
            ClassObjectKind::Loop
        }
    }

    impl LoopObject for H {
        fn from_loop(l: LoopId) -> Self {
            Self(l)
        }
    }

    fn me(f: FaceId) -> ObjectRef {
        ObjectRef {
            type_code: fp2::TYPE,
            key: ObjectKey(1 + u64::from(f.index())),
        }
    }

    fn key_of(e: EntityRef) -> ObjectRef {
        match e {
            EntityRef::Face(f) => me(f),
            _ => ObjectRef {
                type_code: 0,
                key: ObjectKey(0),
            },
        }
    }

    fn bare_face() -> (Brep, FaceId) {
        let mut b = Brep::new();
        let s = b.add_shell().unwrap();
        let f = b.add_face(s).unwrap();
        (b, f)
    }

    fn plane_face() -> (Brep, FaceId) {
        let (mut b, f) = bare_face();
        let mut p = Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z));
        p.set_owner(Some(me(f)));
        b.face_mut(f).unwrap().surface = Some(p);
        (b, f)
    }

    #[test]
    fn plan_type_codes() {
        assert_eq!(FixSeamPlanType::Unknown as u8, 0);
        assert_eq!(FixSeamPlanType::NoChanges as u8, 1);
        assert_eq!(FixSeamPlanType::SplitFace as u8, 4);
        assert_eq!(FixSeamPlanType::default(), FixSeamPlanType::Unknown);
    }

    #[test]
    fn imported_trim_periods_keep_both_sides_of_the_cut_and_request_crossing_splits() {
        use crate::primitive::api_primitives::create_cylinder;

        let mut k = Kernel::default();
        let b = create_cylinder(&mut k, Vec3::ZERO, 5.0, 3.0).unwrap();
        let (face, domain) = b
            .faces()
            .iter()
            .find_map(|(f, _)| {
                let s = surface_deref(&b, f).ok()?;
                let d = s.natural_uv_domain_with_nurb(&k).ok()?;
                s.is_closed(&k, &d, SurfParamType::U, None, false)
                    .ok()?
                    .0
                    .then_some((f, d))
            })
            .unwrap();
        let (u, v) = (domain.u_interval(), domain.v_interval());
        let line = |a, z, c, w| {
            Curve::from(Line::from_points(
                Point3::new(a, z, 0.0),
                Point3::new(c, w, 0.0),
                2,
            ))
        };
        for at in [u.min(), u.max()] {
            let trim = line(at, v.min(), at, v.max());
            assert_eq!(
                imported_trim_shift(&k, &b, face, &trim).unwrap(),
                Some(Vec3::ZERO)
            );
        }
        let trim = line(
            u.max() - 0.1 * u.length(),
            v.min(),
            u.max() + 0.1 * u.length(),
            v.max(),
        );
        assert_eq!(imported_trim_shift(&k, &b, face, &trim).unwrap(), None);
        for periods in [-2.0, 1.0, 3.0] {
            let shift = periods * u.length();
            let trim = line(
                u.min() + 0.2 * u.length() + shift,
                v.min(),
                u.min() + 0.8 * u.length() + shift,
                v.max(),
            );
            assert_eq!(
                imported_trim_shift(&k, &b, face, &trim).unwrap(),
                Some(Vec3::new(-shift, 0.0, 0.0))
            );
        }
    }

    #[test]
    fn uv_domain_without_surface_keeps_the_face_domain() {
        let (mut b, f) = bare_face();
        let d = Extent2d::from_bounds(0.0, 1.0, 2.0, 3.0);
        fp2::set_uv_domain(&mut b, f, &d).unwrap();
        let k = Kernel::default();
        let r = calculate_uv_domain_from_uv_trim_curves(&k, &mut b, f, true, true, true).unwrap();
        assert_eq!(r.domain, d);
        assert_eq!(r.max_uv_loop_gap, 0.0);
        assert_eq!(r.second_max_uv_loop_gap, 0.0);
        // with a surface the UV trim curves are made first (topology.face_p3)
        let (mut b, f) = plane_face();
        calculate_uv_domain_from_uv_trim_curves(&k, &mut b, f, true, false, false).unwrap();
    }

    #[test]
    fn rectangular_trim_needs_one_loop() {
        let (mut b, f) = plane_face();
        let k = Kernel::default();
        let r = find_if_rectangular_trim(&k, &mut b, f, &key_of).unwrap();
        assert!(!r.rectangular && !r.natural);
        assert_eq!(r.uv_domain, Extent2d::new());
    }

    fn is_null_pointer(e: &SolidError) -> bool {
        e.upstream_status() == Some(SM_ERR_NULL_POINTER)
    }

    /// `plane_face` with the pair of face uses (no loops) the edits walk.
    fn plane_face_with_faceuses() -> (Brep, FaceId, FaceuseId, FaceuseId) {
        let (mut b, f) = plane_face();
        let top = b
            .add_faceuse_record(Faceuse {
                face: Some(f),
                mate: Some(FaceuseId::from_index(1)),
                orientation: OrientType::Same,
                ..Faceuse::default()
            })
            .unwrap();
        let bot = b
            .add_faceuse_record(Faceuse {
                face: Some(f),
                mate: Some(top),
                orientation: OrientType::Opposite,
                ..Faceuse::default()
            })
            .unwrap();
        fp2::set_faceuse(&mut b, f, Some(top)).unwrap();
        (b, f, top, bot)
    }

    /// With `SmFace::Notify` ported (`topology.face_p3`) the edits no longer stop at the
    /// notification: the pre-edit notification runs (it resets the cached rectangular
    /// trim), then each edit does what the C++ does until it reaches the next unported
    /// callee (`GetUpwardEdgeuses` of the post-edit notification, `GetBrep`) or the
    /// `NER` on a face without face use.
    #[test]
    fn edits_run_notify_then_the_edit() {
        let k = Kernel::default();

        // no face use: the pre-edit notification ran, then `NER(pFU)`
        let (mut b, f) = plane_face();
        b.face_mut(f).unwrap().rectangular_trim = 1;
        assert!(is_null_pointer(
            &flip_face_orientation(&mut b, f).unwrap_err()
        ));
        assert_eq!(b.face(f).unwrap().rectangular_trim, fp2::UNSURE);
        b.face_mut(f).unwrap().rectangular_trim = 1;
        assert!(is_null_pointer(
            &remove_uv_trim_curves(&mut b, f).unwrap_err()
        ));
        assert_eq!(b.face(f).unwrap().rectangular_trim, fp2::UNSURE);

        // with face uses and no loops: RemoveUVTrimCurves has nothing to delete and
        // (as upstream) no post-edit notification
        let (mut b, f, _, _) = plane_face_with_faceuses();
        remove_uv_trim_curves(&mut b, f).unwrap();

        // FlipFaceOrientation swaps the face uses, then its post-edit notification runs
        // through `GetUpwardEdgeuses`
        let (mut b, f, top, bot) = plane_face_with_faceuses();
        flip_face_orientation(&mut b, f).unwrap();
        assert_eq!(fp2::upward_faceuse(&b, f).unwrap(), Some(bot));
        assert_eq!(b.faceuse(top).unwrap().orientation, OrientType::Opposite);
        assert_eq!(b.faceuse(bot).unwrap().orientation, OrientType::Same);

        // SetSurface: the change-geometry notification (null data) runs through
        // `GetUpwardEdgeuses`, then the surface and its natural domain are stored and the
        // old surface is dropped (`bDeleteCurrFace`) or handed back
        let (mut b, f, _, _) = plane_face_with_faceuses();
        let s = Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::X));
        let domain = s.natural_uv_domain_with_nurb(&k).unwrap();
        assert!(set_surface(&k, &mut b, f, me(f), s, true)
            .unwrap()
            .is_none());
        let face = b.face(f).unwrap();
        assert_eq!(face.uv_domain, domain);
        assert_eq!(face.surface.as_ref().unwrap().owner(), Some(me(f)));
        let s = Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Y));
        assert!(set_surface(&k, &mut b, f, me(f), s, false)
            .unwrap()
            .is_some());

        // a lazy analytic (no NURB yet) gives the face the domain of the NURB it makes,
        // as `GetNaturalUVDomain` does upstream, not its NURB-less base's empty one
        let lazy = Surface::from(crate::surface::cone::Cone::new_bounded(
            Point3::new(0.0, 0.0, 0.0),
            Vec3::X,
            Vec3::Y,
            2.0,
            1.0,
            0.0,
            270.0,
            3.0,
            false,
            false,
            false,
        ));
        assert!(lazy.natural_uv_domain_if_built().is_degenerate(0.0));
        let domain = lazy.natural_uv_domain_with_nurb(&k).unwrap();
        assert!(!domain.is_degenerate(0.0));
        set_surface(&k, &mut b, f, me(f), lazy, true).unwrap();
        assert_eq!(b.face(f).unwrap().uv_domain, domain);

        // SwapUV starts at `GetBrep()->GetContext()`: null without a B-rep
        let (mut b, f) = plane_face();
        let e = swap_uv(&k, &mut b, f).unwrap_err();
        assert!(matches!(e, SolidError::InvalidInput { .. }));

        // the destructor notifies DESTRUCTION (no hierarchy to inform), clears the
        // face use and drops the surface the face owns
        let (mut b, f, _, _) = plane_face_with_faceuses();
        destroy(&mut b, f, me(f)).unwrap();
        let face = b.face(f).unwrap();
        assert!(face.faceuse.is_none() && face.surface.is_none());
    }

    #[test]
    fn contextual_uv_removal_preserves_actual_notify_payload_and_null_prefix() {
        use crate::geom::attribute::{ids, Attribute, AttributeStore, Behavior};
        use crate::geom::context::Context;
        use crate::topology::brep::p3::{notify_serial, topology_ref};
        use crate::topology::edge::notification_test_support as callbacks;
        use crate::topology::topology::Topology;
        for mode in 0..3 {
            let mut k = Kernel::default();
            let (mut b, f) = if mode == 0 {
                plane_face()
            } else {
                let (b, f, _, _) = plane_face_with_faceuses();
                (b, f)
            };
            let serial = notify_serial(&mut k.context, &mut b).unwrap();
            let actual_key = |entity| topology_ref(serial, entity);
            let this = actual_key(EntityRef::Face(f));
            let events = callbacks::install(&mut k.context);
            let mut records = crate::topology::topology::NotifyRecords::new();
            let mut metadata = Topology::new();
            metadata.set_user_index1(42);
            records.insert(this.key, metadata);
            let mut attributes = AttributeStore::new();
            let marker = attributes
                .insert(Attribute::new(
                    ids::ALL_FILLET_EDGES,
                    Behavior::StandaloneReference,
                ))
                .unwrap();
            attributes.add_attribute(this.key, marker).unwrap();
            b.face_mut(f).unwrap().rectangular_trim = 1;
            let result = Context::with_notification_context(&mut k, |k, context| {
                let mut env = crate::topology::edge::NotifyEnv {
                    records: &mut records,
                    attributes: &mut attributes,
                    context: Some(context),
                    key_of: &actual_key,
                };
                if mode == 2 {
                    shrink_geometry_with_notifications(k, &mut b, f, &mut env)
                } else {
                    remove_uv_trim_curves_with_notifications(&mut b, f, &mut env)
                }
            })
            .unwrap();
            if mode == 0 {
                assert!(is_null_pointer(&result.unwrap_err()));
            } else {
                result.unwrap();
            }
            assert_eq!(b.face(f).unwrap().rectangular_trim, fp2::UNSURE);
            assert_eq!(attributes.users(marker).unwrap(), vec![this.key]);
            assert_eq!(records.get(&this.key).unwrap().user_index1(), 42);
            let observed = events.lock().unwrap();
            assert_eq!(observed.len(), 2);
            for (event, callback) in observed.iter().zip(["user", "system"]) {
                assert_eq!(event.callback, callback);
                assert_eq!(event.operation, NotifyOperation::PreEdit);
                assert_eq!(event.caller, this);
                assert_eq!(event.data, [Some(this), None, None]);
            }
            drop(observed);
            callbacks::assert_installed(&k.context, &events);
        }
    }

    #[test]
    fn shrink_skips_faces_without_owned_surface() {
        let (mut b, f) = bare_face();
        let k = Kernel::default();
        shrink_geometry(&k, &mut b, f, &key_of).unwrap();
        b.face_mut(f).unwrap().surface =
            Some(Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z)));
        shrink_geometry(&k, &mut b, f, &key_of).unwrap();
        // A face with its own surface is shrunk. This one has no face use, so removing
        // its UV trim curves fails, and the fork passes that status on
        // (`SER( this->RemoveUVTrimCurves() )`, tangency-labs/smlib 6997962) where
        // upstream drops it and reports success.
        let (mut b, f) = plane_face();
        let e = shrink_geometry(&k, &mut b, f, &key_of).unwrap_err();
        assert_eq!(e.operation(), OP, "{e}");
        assert!(
            e.to_string().contains("the face has no upward face use"),
            "{e}"
        );
        assert!(e.is_defect(), "{e}");
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER), "{e}");
    }

    #[test]
    fn seams_quiet_and_non_periodic() {
        let (mut b, f) = plane_face();
        let mut k = Kernel::default();
        let mut cu = CurveClassification::<H>::new(&k);
        let mut cv = CurveClassification::<H>::new(&k);
        let mut p = SeamProblem {
            crossed: SurfParamType::Neither,
            missing: SurfParamType::Neither,
            near_miss: SurfParamType::Neither,
        };
        let r = move_seam(
            &mut k,
            &mut b,
            f,
            me(f),
            &mut cu,
            &mut cv,
            p,
            MoveSeamOptions::default(),
            None,
            &|_| None,
        )
        .unwrap();
        assert_eq!(r.u, FixSeamPlanType::NoChanges);
        assert_eq!(r.v, FixSeamPlanType::NoChanges);
        // a plane is periodic in neither direction
        p.crossed = SurfParamType::Both;
        let s = split_at_seam(&mut k, &mut b, f, &mut cu, &mut cv, p, None, &|_| None).unwrap();
        assert_eq!(s, SeamSplit::default());
        // face properties saying no missing seam end the split early
        let mut props = FaceProps::<H>::new();
        props.bad_missing_seam_dir = SurfParamType::Neither;
        let s = split_at_seam(
            &mut k,
            &mut b,
            f,
            &mut cu,
            &mut cv,
            p,
            Some(&props),
            &|_| None,
        )
        .unwrap();
        assert_eq!(s, SeamSplit::default());
        // a problem reported by the face properties walks the face's loop uses: a plane
        // face has nothing to move
        props.bad_crossed_seam_dir = SurfParamType::U;
        let e = move_seam(
            &mut k,
            &mut b,
            f,
            me(f),
            &mut cu,
            &mut cv,
            p,
            MoveSeamOptions::default(),
            Some(&props),
            &|_| None,
        );
        let r = e.unwrap();
        assert_eq!(r.u, FixSeamPlanType::NoChanges);
        assert_eq!(r.v, FixSeamPlanType::NoChanges);
        assert_eq!(r.split, SeamSplit::default());
    }

    /// A handle that names the B-rep's topology too, as the `BrepSeamObjects` handles
    /// `HasSeamProblem` classifies seam ends with.
    #[derive(Debug, Clone, Copy, PartialEq)]
    enum T {
        Loop(LoopId),
        Topo(EntityRef),
    }

    impl ClassObject for T {
        fn class_kind(&self) -> ClassObjectKind {
            match self {
                Self::Loop(_) => ClassObjectKind::Loop,
                Self::Topo(e) => e.class_kind(),
            }
        }
    }

    impl LoopObject for T {
        fn from_loop(l: LoopId) -> Self {
            Self::Loop(l)
        }

        fn as_loop(&self) -> Option<LoopId> {
            match self {
                Self::Loop(l) => Some(*l),
                Self::Topo(e) => e.as_loop(),
            }
        }

        fn as_vertex(&self) -> Option<VertexId> {
            match self {
                Self::Topo(EntityRef::Vertex(v)) => Some(*v),
                _ => None,
            }
        }

        fn from_topology(t: EntityRef) -> Option<Self> {
            Some(Self::Topo(t))
        }

        fn as_topology(&self) -> Option<EntityRef> {
            match self {
                Self::Topo(t) => Some(*t),
                Self::Loop(l) => Some(EntityRef::Loop(*l)),
            }
        }
    }

    /// A seam whose classification starts at an existing vertex (a vertex loop on the seam,
    /// a corner): the vertex is named by the B-rep's own handle and the caller's `resolve`
    /// knows nothing, as for every caller but the healer. Clearing the suspect UV trims
    /// before the merge must still find the vertex (upstream: `GetVertexObject`) instead of
    /// failing `InvalidInput` ("unresolved vertex").
    #[test]
    fn split_at_seam_resolves_seam_vertices_by_their_own_handles() {
        let (mut b, f) = plane_face();
        let v = b.add_vertex(Point3::new(0.0, 0.0, 0.0)).unwrap();
        let mut k = Kernel::default();
        let mut cu = CurveClassification::<T>::new(&k);
        cu.set_size(&k, 1).unwrap();
        cu.at_mut(0)
            .unwrap()
            .start
            .set_class_object(PointClassType::Vertex, Some(T::Topo(EntityRef::Vertex(v))));
        let mut cv = CurveClassification::<T>::new(&k);
        let r = split_at_seam_merges(
            &mut k,
            &mut b,
            None,
            f,
            &mut cu,
            &mut cv,
            None,
            &|_| None,
            0,
            (true, false),
            false,
            (true, true),
        );
        // (the plane has no seam curve, so the merge after it may still fail; not on the
        // seam's vertex)
        let unresolved = matches!(
            &r,
            Err(SolidError::InvalidInput { reason, .. }) if reason.contains("unresolved vertex")
        );
        assert!(!unresolved, "{r:?}");
    }

    #[test]
    fn split_at_seam_depth_is_bounded() {
        let (mut b, f) = plane_face();
        let mut k = Kernel::default();
        let mut cu = CurveClassification::<H>::new(&k);
        let mut cv = CurveClassification::<H>::new(&k);
        let p = SeamProblem {
            crossed: SurfParamType::Both,
            missing: SurfParamType::Both,
            near_miss: SurfParamType::Neither,
        };
        let e = split_at_seam_depth(
            &mut k,
            &mut b,
            None,
            f,
            &mut cu,
            &mut cv,
            p,
            None,
            &|_| None,
            (true, true),
            MAX_SPLIT_AT_SEAM_DEPTH + 1,
        );
        assert!(matches!(e, Err(SolidError::InvalidInput { .. })));
    }

    /// #21491: `move_seam`'s final split merges only across a
    /// direction its net closes in; a problem the samples or props report in another
    /// direction leaves the face as it is.
    #[test]
    fn split_at_seam_merges_only_across_a_direction_that_closes() {
        use crate::primitive::api_primitives::create_cylinder;

        let run = |closes: (bool, bool)| {
            let mut k = Kernel::default();
            let mut b = create_cylinder(&mut k, Vec3::ZERO, 5.0, 3.0).unwrap();
            let f = b
                .faces()
                .iter()
                .find_map(|(f, _)| {
                    let s = surface_deref(&b, f).ok()?;
                    let d = s.natural_uv_domain_with_nurb(&k).ok()?;
                    s.is_closed(&k, &d, SurfParamType::U, None, false)
                        .ok()?
                        .0
                        .then_some(f)
                })
                .unwrap();
            let mut cu = CurveClassification::<H>::new(&k);
            let mut cv = CurveClassification::<H>::new(&k);
            let p = SeamProblem {
                crossed: SurfParamType::U,
                missing: SurfParamType::U,
                near_miss: SurfParamType::Neither,
            };
            let r = split_at_seam_depth(
                &mut k,
                &mut b,
                None,
                f,
                &mut cu,
                &mut cv,
                p,
                None,
                &|_| None,
                closes,
                0,
            );
            (r, b.faces().len(), b.edges().len())
        };
        // the cylinder's three faces and three edges, untouched
        let (masked, faces, edges) = run((false, true));
        assert_eq!(masked.unwrap(), SeamSplit::default());
        assert_eq!((faces, edges), (3, 3));
        // unmasked, the same call goes on into the merge (which, with no classification
        // handles here, refuses): the mask is what stops it
        let (merged, _, _) = run((true, true));
        assert!(merged.is_err());
    }

    #[test]
    fn oriented_boundary_of_a_face_without_loops() {
        let (mut b, f) = plane_face();
        let k = Kernel::default();
        // no face use: upstream dereferences null
        assert!(create_oriented_trim_boundary(&k, &mut b, f, true, true, None, &key_of).is_err());
    }
}

#[cfg(test)]
pub mod swap_refused_tests {

    use super::*;
    use crate::math::Point3;
    use crate::nurbs::b_spline_surface::p1::CanonicalSurfaceData;
    use crate::primitive::api_primitives::create_cylinder;
    use crate::surface::surface::SurfaceKind;

    /// WR-701 through the face's `SwapUV` (the step `StitchAndOrient` and the cavity swap of
    /// `topology::brep::p6` run on each face they turn): a cylinder face whose net lies on
    /// the axis (every sweep iso circle degenerate, so the polar converter cannot be made on
    /// the transposed net) is refused with the converter's error, and the face is as it was:
    /// its surface's definition and net, its domain, its face use and every trim. Upstream
    /// ignored the rebuild's status and swapped a surface whose definition it could not make.
    #[test]
    fn a_face_whose_surface_refuses_the_swap_is_left_as_it_was() {
        let mut k = Kernel::default();
        let mut b = create_cylinder(&mut k, Point3::ZERO, 1.0, 2.0).unwrap();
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
        // the face's record, its surface's kind and every edge use's trim, as they are
        let state = |b: &Brep| {
            let f = b.face(face).unwrap();
            let kind = f.surface.as_ref().map(|s| format!("{:?}", s.kind()));
            let trims: Vec<String> = b
                .edgeuses()
                .ids()
                .map(|eu| format!("{:?}", eu1::uv_trim_curve(b, eu).unwrap().0))
                .collect();
            (f.uv_domain, f.faceuse, kind, trims)
        };
        let before = state(&b);
        let e = swap_uv(&k, &mut b, face).unwrap_err();
        assert!(e.upstream_status().is_some(), "{e:?}");
        assert!(state(&b) == before, "the refused swap changed the face");
    }
}

#[cfg(test)]
pub mod seam_completion_fault_tests {
use crate::methods::*;

    use super::seam_faults::{SeamFaults, FAULTS};
    use super::*;
    use crate::math::Point3;
    use crate::primitive::api_primitives::create_cylinder;
    use crate::surface::surface::SurfaceKind;

    fn wall_of_a_cylinder(k: &mut Kernel) -> (Brep, FaceId) {
        let b = create_cylinder(k, Point3::ZERO, 5.0, 3.0).unwrap();
        let wall = b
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
        (b, wall)
    }

    #[test]
    fn seam_endpoint_overshoot_within_edge_tolerance() {
        use crate::eval::{Curve as RecordCurve, Surface as Record};
        use crate::nurbs::b_spline_curve::p1::BSplineCurve;
        use crate::nurbs::crv_basic::Curve as Net;
        use crate::nurbs::math::{CPoint, NOW};
        let mut k = Kernel::default();
        let (mut b, face) = wall_of_a_cylinder(&mut k);
        let record = Record::PlacedRevolution {
            profile: Box::new(RecordCurve::Spline {
                knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                points: vec![[5.0, 0.0, 0.0], [6.0, 0.0, 1.5], [5.0, 0.0, 3.0]],
            }),
            origin: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            matrix: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            forward: false,
        };
        let surface = crate::surface::face_surface::face_surface(
            &k,
            &record,
            None,
            [[0.0, core::f64::consts::TAU], [0.0, 1.0]],
            &[],
        )
        .unwrap()
        .surface;
        let domain = surface.natural_uv_domain_with_nurb(&k).unwrap();
        let range = domain.u_interval();
        assert_eq!(range.length(), 4.0);
        let hi = range.max();
        let lo = hi - 0.4;
        let eu = b
            .edgeuses()
            .ids()
            .find(|&eu| eu1::face(&b, eu).unwrap() == Some(face))
            .unwrap();
        let e = eu1::edge(&b, eu).unwrap().unwrap();
        let iso = surface
            .create_iso_parametric_curve(
                &k,
                SurfParamType::V,
                domain.v_interval().min(),
                1e-7,
                None,
                false,
            )
            .unwrap();
        let mut edge = iso.curve;
        let mut ivl = Extent1d::from_min_max(lo, hi);
        edge.trim(&k, &mut ivl, TrimMode::Notify).unwrap();
        let ivl = Extent1d::from_min_max(2.0, 2.01);
        edge.edit_parameterization(&k, &ivl).unwrap();
        b.edge_mut(e).unwrap().curve = Some(edge);
        b.edge_mut(e).unwrap().interval = ivl;
        b.face_mut(face).unwrap().surface = Some(surface);
        // A cubic straight pcurve with a short parameter interval: the geometric
        // sliver is larger than period rounding but smaller than knot snapping.
        let controls = (0..4)
            .map(|i| CPoint::new(lo + (hi + 5e-9 - lo) * f64::from(i) / 3.0, 0.0, 0.0, NOW))
            .collect();
        let mut trim = Curve::from(BSplineCurve::from_nurb(
            Net::new(controls, 3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]).unwrap(),
            2,
            false,
        ));
        trim.edit_parameterization(&k, &ivl).unwrap();
        eu1::set_uv_trim_curve(
            &mut b,
            eu,
            eu1::UvTrimCurveArg::New(Box::new(trim)),
            0.0,
            true,
            None,
        )
        .unwrap();
        end_trim_on_seam(&k, &mut b, face, eu).unwrap();
        let trim = get_or_create_uv_trim_curve(&k, &mut b, eu).unwrap();
        assert!(
            imported_trim_shift(&k, &b, face, &trim).unwrap().is_some(),
            "seam edit left a trim crossing the base period"
        );
    }

    #[test]
    fn seam_endpoint_overshoot_with_sentinel_pcurve() {
        use crate::eval::{Curve as RecordCurve, Surface as Record};
        use crate::nurbs::b_spline_curve::p1::BSplineCurve;
        use crate::nurbs::crv_basic::Curve as Net;
        use crate::nurbs::math::{CPoint, NOW, NOZ};
        let mut k = Kernel::default();
        let (mut b, face) = wall_of_a_cylinder(&mut k);
        let record = Record::PlacedRevolution {
            profile: Box::new(RecordCurve::Spline {
                knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                points: vec![[5.0, 0.0, 0.0], [6.0, 0.0, 1.5], [5.0, 0.0, 3.0]],
            }),
            origin: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            matrix: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            forward: false,
        };
        let surface = crate::surface::face_surface::face_surface(
            &k,
            &record,
            None,
            [[0.0, core::f64::consts::TAU], [0.0, 1.0]],
            &[],
        )
        .unwrap()
        .surface;
        let domain = surface.natural_uv_domain_with_nurb(&k).unwrap();
        let range = domain.u_interval();
        assert_eq!(range.length(), 4.0);
        let hi = range.max();
        let lo = hi - 0.405;
        let eu = b
            .edgeuses()
            .ids()
            .find(|&eu| eu1::face(&b, eu).unwrap() == Some(face))
            .unwrap();
        let e = eu1::edge(&b, eu).unwrap().unwrap();
        let iso = surface
            .create_iso_parametric_curve(
                &k,
                SurfParamType::V,
                domain.v_interval().min(),
                1e-7,
                None,
                false,
            )
            .unwrap();
        let mut edge = iso.curve;
        let mut ivl = Extent1d::from_min_max(lo, hi);
        edge.trim(&k, &mut ivl, TrimMode::Notify).unwrap();
        let ivl = Extent1d::from_min_max(2.0, 2.405);
        edge.edit_parameterization(&k, &ivl).unwrap();
        b.edge_mut(e).unwrap().curve = Some(edge);
        b.edge_mut(e).unwrap().interval = ivl;
        b.face_mut(face).unwrap().surface = Some(surface);
        // Greville abscissae reproduce an affine UV line exactly on ten cubic spans.
        let mut knots = vec![0.0; 4];
        knots.extend((1..10).map(|i| f64::from(i) / 10.0));
        knots.extend([1.0; 4]);
        let controls = (0..13)
            .map(|i| {
                let g = (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3.0;
                CPoint::new(lo + (hi + 4.67e-9 - lo) * g, 0.0, NOZ, NOW)
            })
            .collect();
        let mut trim = Curve::from(BSplineCurve::from_nurb(
            Net::new(controls, 3, knots).unwrap(),
            2,
            false,
        ));
        // Imported pcurve bounds can differ from the edge by a few ulps.
        let trim_start = f64::from_bits(2.0_f64.to_bits() + 6);
        let trim_ivl = Extent1d::from_min_max(trim_start, ivl.max());
        trim.edit_parameterization(&k, &trim_ivl).unwrap();
        b.edge_mut(e).unwrap().tolerance = 5e-3;
        eu1::set_uv_trim_curve(
            &mut b,
            eu,
            eu1::UvTrimCurveArg::New(Box::new(trim)),
            0.0,
            true,
            None,
        )
        .unwrap();
        end_trim_on_seam(&k, &mut b, face, eu).unwrap();
        let trim = get_or_create_uv_trim_curve(&k, &mut b, eu).unwrap();
        assert!(
            imported_trim_shift(&k, &b, face, &trim).unwrap().is_some(),
            "seam edit left a trim crossing the base period"
        );
        // Reject the start-side sliver: the retained trim must still start at the
        // original low u and cover the full edge parameter interval.
        assert!((trim.evaluate_point(&k, ivl.min()).unwrap().x - lo).abs() < 1e-10);
        assert!((trim.evaluate_point(&k, ivl.max()).unwrap().x - hi).abs() < 1e-10);
        assert_eq!(trim.natural_interval(), ivl);
        assert!(on_edge_within(&k, &b, face, eu, &trim, 5e-3).unwrap());
    }

    /// #20575: the retained-seam attempt of the seam completion (the one made when deleting
    /// the marked seam would insert none) hands an error that is not the untranslatable-trim
    /// case to its caller, and the body is as it was. The error is injected after the attempt
    /// has edited the body ([`seam_faults`]); an attempt that turned every error into "leave
    /// the face as imported" would return `Ok(None)` here.
    #[test]
    fn the_retained_seam_attempt_returns_an_error_that_is_not_the_untranslatable_trim() {
        let mut k = Kernel::default();
        let (mut b, wall) = wall_of_a_cylinder(&mut k);
        let before = (b.faces().ids().count(), b.edgeuses().iter().count());
        FAULTS.set(SeamFaults {
            force_redundant: true,
            first_inserts_nothing: true,
            retained_cancelled: true,
        });
        let r = complete_imported_face_seams(&mut k, &mut b, wall);
        FAULTS.set(SeamFaults::default());
        assert!(matches!(r, Err(SolidError::Cancelled { .. })), "{r:?}");
        assert_eq!(
            (b.faces().ids().count(), b.edgeuses().iter().count()),
            before
        );
        // the seam is still there, used twice by the wall
        let seam_uses = |b: &Brep| {
            b.edges()
                .ids()
                .filter(|&e| {
                    let uses = crate::topology::edge::edgeuses(b, e, None, None).unwrap();
                    uses.len() > 1
                        && uses
                            .iter()
                            .all(|&eu| eu1::face(b, eu).unwrap() == Some(wall))
                })
                .count()
        };
        assert_eq!(seam_uses(&b), 1);
    }

    /// The same face reaches the retained-seam attempt and, with nothing injected into it,
    /// the attempt completes: the seam is kept and the face's pieces come back.
    #[test]
    fn the_retained_seam_attempt_keeps_the_seam_when_it_succeeds() {
        let mut k = Kernel::default();
        let (mut b, wall) = wall_of_a_cylinder(&mut k);
        FAULTS.set(SeamFaults {
            force_redundant: true,
            first_inserts_nothing: true,
            retained_cancelled: false,
        });
        let r = complete_imported_face_seams(&mut k, &mut b, wall);
        FAULTS.set(SeamFaults::default());
        assert_eq!(r.unwrap(), Some(vec![wall]));
    }

    /// #21218: when every internal seam of a single-face doubly-periodic body is marked for
    /// replacement, seam completion must not destroy the face and fail with `face 0 not found`.
    #[test]
    fn complete_imported_face_seams_on_a_torus_with_all_seams_redundant_keeps_the_face() {
        let mut k = Kernel::default();
        let mut b = crate::primitive::api_primitives::create_torus(&mut k, Point3::ZERO, 10.0, 3.0)
            .unwrap();
        let face = b.face_list()[0];
        FAULTS.set(SeamFaults {
            force_redundant: true,
            first_inserts_nothing: false,
            retained_cancelled: false,
        });
        let r = complete_imported_face_seams(&mut k, &mut b, face);
        FAULTS.set(SeamFaults::default());
        assert_eq!(r.unwrap(), Some(vec![face]));
        assert_eq!(b.face_list(), &[face]);
        assert!(b.face(face).is_ok());
        assert_eq!(b.edge_list().len(), 2);
        assert_eq!(
            crate::topology::face::p4::upward_edgeuses(&b, face, false, None)
                .unwrap()
                .len(),
            4
        );
        for e in b.edge_list().to_vec() {
            assert!(crate::topology::edge::is_manifold(&b, e).unwrap());
        }
    }

    /// #28425: when all internal seams of a doubly-periodic face with a shifted imported UV
    /// domain are replaced (leaving an oblique vertex on the V seam so V splits into two
    /// sub-intervals), seam completion refreshes `face.uv_domain` before rebuilding trims so
    /// every seam edge gets opposite seam sides rather than duplicating one side.
    #[test]
    fn complete_imported_face_seams_with_shifted_uv_domain_assigns_opposite_seam_sides() {
        let mut k = Kernel::default();
        let mut b = crate::primitive::api_primitives::create_torus(&mut k, Point3::ZERO, 10.0, 3.0)
            .unwrap();
        let face = b.face_list()[0];
        let surface = surface_deref(&b, face).unwrap().clone();
        let natural = surface.natural_uv_domain_with_nurb(&k).unwrap();
        let u_period = natural.u_interval().length();
        // Move the torus's single seam vertex to u = 0.5 (45° on the outer equator) and shift
        // the cached face UV domain to [0.5, 4.5] x [0, 4], reproducing an imported face with
        // an oblique meridian seam.
        let v = b.vertex_list()[0];
        let oblique_pt = surface
            .evaluate_point(&k, Point2::new(natural.u_min() + 0.5, natural.v_min()))
            .unwrap();
        b.vertex_mut(v).unwrap().point = oblique_pt;
        let shifted = Extent2d::from_bounds(
            natural.u_min() + 0.5,
            natural.v_min(),
            natural.u_max() + 0.5,
            natural.v_max(),
        );
        fp2::set_uv_domain(&mut b, face, &shifted).unwrap();

        FAULTS.set(SeamFaults {
            force_redundant: true,
            first_inserts_nothing: false,
            retained_cancelled: false,
        });
        let r = complete_imported_face_seams(&mut k, &mut b, face);
        FAULTS.set(SeamFaults::default());
        assert_eq!(r.unwrap(), Some(vec![face]));
        assert!(fp2::uv_domain(&b, face).unwrap().are_equal(&natural, 1e-6));

        // Every upward seam edge pair on `face` must lie on opposite sides of the seam.
        let eus = crate::topology::face::p4::upward_edgeuses(&b, face, false, None).unwrap();
        assert_eq!(
            eus.len(),
            6,
            "expected 1 U seam + 2 V seam segments (6 uses)"
        );
        for e in b.edge_list().to_vec() {
            let pair: Vec<EdgeuseId> = eus
                .iter()
                .copied()
                .filter(|&eu| eu1::edge(&b, eu).unwrap() == Some(e))
                .collect();
            assert_eq!(
                pair.len(),
                2,
                "edge {e:?} should have 2 upward uses on face"
            );
            let mut mid_uv = |eu: EdgeuseId| {
                let trim = get_or_create_uv_trim_curve(&k, &mut b, eu).unwrap();
                let ivl = trim.natural_interval();
                trim.evaluate_point(&k, ivl.evaluate(0.5)).unwrap()
            };
            let p0 = mid_uv(pair[0]);
            let p1 = mid_uv(pair[1]);
            let sep = (p0.x - p1.x).abs().max((p0.y - p1.y).abs());
            assert!(
                (sep - u_period).abs() < 1e-6,
                "seam edge {e:?} uses lie on the same side: {p0:?} vs {p1:?}"
            );
        }
    }

    #[test]
    fn remove_uv_trim_curves_clears_present_and_noop_when_absent() {
        let mut k = Kernel::default();
        let mut b =
            crate::primitive::api_primitives::create_box(&mut k, Vec3::ZERO, 10.0, 20.0, 30.0)
                .unwrap();
        let f0 = b.face_list()[0];
        let fu = fp2::upward_faceuse(&b, f0).unwrap().unwrap();
        let eus = eu1::faceuse_edgeuses(&b, fu, false, None).unwrap();
        assert_eq!(eus.len(), 4);

        // Safe no-op when trims are absent.
        remove_uv_trim_curves(&mut b, f0).unwrap();
        for &eu in &eus {
            assert!(eu1::uv_trim_curve(&b, eu).unwrap().0.is_none());
        }

        // Install trims on every edgeuse of `f0`, then remove them.
        for &eu in &eus {
            let _ = get_or_create_uv_trim_curve(&k, &mut b, eu).unwrap();
        }
        assert!(eus
            .iter()
            .all(|&eu| eu1::uv_trim_curve(&b, eu).unwrap().0.is_some()));

        remove_uv_trim_curves(&mut b, f0).unwrap();
        for &eu in &eus {
            assert!(eu1::uv_trim_curve(&b, eu).unwrap().0.is_none());
        }
    }
}
