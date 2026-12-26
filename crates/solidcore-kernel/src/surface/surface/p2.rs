// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p2` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::surface::surface::p2::*;
pub use ::solidcore_geometry3::surface::surface::p2::*;
pub use ::solidcore_geometry4::surface::surface::p2::*;
pub use ::solidcore_geometry6::surface::surface::p2::*;
pub use ::solidcore_geometry8::surface::surface::p2::*;
pub use ::solidcore_geometry9::surface::surface::p2::*;
pub use ::solidcore_geometry10::surface::surface::p2::*;
pub use ::solidcore_intersect::surface::surface::p2::*;
pub use ::solidcore_brep3::surface::surface::p2::*;
pub use ::solidcore_brep4::surface::surface::p2::*;

use std::borrow::Cow;
use std::sync::{Arc, Mutex, PoisonError};

use super::p1::ignored_surface_result;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurvePropertyType};
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::topology::DropStop;
use crate::error::{ignore_status, native_failure, EntityRef, Failure, Result, SolidError, SM_ERR};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::assert_array::labels::DERIV_SURF_DEFINITION_TYPE;
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::attribute::AttributeStore;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, IdentitySlot};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, plane_drop_point, vec_lin_comb_two_vectors,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    Branch, GlobalSolve, GlobalSolver, PreferredSolution, SolutionPairType, SolutionRequested,
    SolverOperation,
};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::polynomial::solve_quadratic;
use crate::geom::solution_array::{OperandObject, Solution, SolutionArray, SolutionObject};
use crate::geom::tol::{are_same, eff_zero_param, scaled_zero2, tol3d};
use crate::geom::tree::{AuxDataType, Tree, TreeNode, TreeOwner};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::intersect::adv_surface_intersector::{AdvSurfaceIntersector, NoSurfaceHandle};
use crate::intersect::curve_class::{CurveClassification, ResetOptions};
use crate::intersect::point_class::{ClassGeometry, ClassObject, PointClassType};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectId, TsectPnt};
use crate::intersect::surface_intersector::p4::PointIntersectionOptions;
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, LocationType, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{
    EvaluateFlags, OrientType, SkinnedSurfaceOptions, TrimOptions,
};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::surface::ball_patch::{BallPatch, BALL_PATCH_TYPE};
use crate::surface::cone::Cone;
use crate::surface::curve_bounded_surface::CurveBoundedSurface;
use crate::surface::offset_definition::OffsetDefinition;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::p2::PlaneIntersectWarning;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::procedural_blend::exact::ExactRound;
use crate::surface::procedural_blend::{
    BlendRef, KeptDefinition, ProceduralBlend, PROCEDURAL_BLEND_TYPE,
};
use crate::surface::procedural_sweep::{DefinitionRef, ProceduralSweep, SweepRef};
use crate::surface::sphere::Sphere;
use crate::surface::srf_in_volume::SrfInVolume;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surf_of_revolution::p3::intersect_revolved_into;
use crate::surface::surf_of_revolution::{Revolved, SurfOfRevolution};
use crate::surface::surface::p1::{StepSurface, SurfaceIntersectContext, SurfaceSolveContext};
use crate::surface::surface::p3::SingularitiesMemo;
use crate::surface::surface::p6::ContinuityMemo;
use crate::surface::surface::p8::BoundaryMemo;
use crate::surface::surface::p8::FaceSolveCache;
use crate::surface::surface_cache::p1::{BaseTreeMemo, PolarMemo, SolveModes, SurfaceCache};
use crate::surface::torus::Torus;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::database_io::DatabaseReader;
use crate::topology::trimming_tools;
use crate::topology::FaceId;

// ---- SmDropCurveFail ----------------------------------------------------------------------

/// `UNSURE` (`SmTypes.h`): the third value of an `SmBoolean`.
pub use crate::error::SM_UNSURE as UNSURE;

/// `SM_ERR_UNKNOWN` (`SmMessages.h`): the status of an unused failure record.
pub use crate::error::SM_ERR_UNKNOWN;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;

    /// A procedural blend (a round rolled between two faces) has a content digest: the same for
    /// its copy, another for a blend of another size or between other faces, and none when a
    /// support is itself a blend. So the incremental check and the tolerance update after a
    /// boolean meet a fillet a later operation left as it was as clean, instead of measuring its
    /// edges' gaps on the exact blend again at every step after it.
    #[test]
    fn a_procedural_blend_has_a_digest_of_what_it_evaluates() {
        use crate::geom::content::{Content, Digest};
        use crate::nurbs::b_spline_curve::BSplineCurve;
        use crate::nurbs::b_spline_surface::BSplineSurface;
        use crate::surface::procedural_blend::{BlendDefinitionInput, ProceduralBlend};

        let k = Kernel::default();
        let square = |z: f64| {
            BSplineSurface::create_bilinear_surface(
                Point3::new(0.0, 0.0, z),
                Point3::new(10.0, 0.0, z),
                Point3::new(0.0, 10.0, z),
                Point3::new(10.0, 10.0, z),
            )
            .unwrap()
        };
        let line = || {
            BSplineCurve::create_line_segment(
                3,
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
            )
            .unwrap()
        };
        let (leader, seed0, seed1) = (line(), line(), line());
        let blend = |s0: &Surface, s1: &Surface, offset: f64| {
            let input = BlendDefinitionInput {
                supports: [s0, s1],
                sides: [1.0, -1.0],
                offsets: [offset, offset],
                law: None,
                order: 1,
                thumbweight: 0.0,
                leader: &leader,
                seeds: [&seed0, &seed1],
                bound: 1e-6,
                chamfer: None,
            };
            Surface::from(
                ProceduralBlend::create(&k, &square(0.0), &input, |_, w| w < 1.0).unwrap(),
            )
        };
        let digest = |s: &Surface| {
            let mut d = Digest::new();
            s.content(&mut d).map(|()| d.finish())
        };
        let (s0, s1) = (Surface::from(square(0.0)), Surface::from(square(1.0)));
        let round = blend(&s0, &s1, 2.0);
        let id = digest(&round).expect("a blend between plain faces has a digest");
        assert_eq!(digest(&round.clone()), Some(id), "its copy evaluates alike");
        assert_ne!(digest(&blend(&s0, &s1, 3.0)), Some(id), "another size");
        assert_ne!(
            digest(&blend(&s0, &Surface::from(square(2.0)), 2.0)),
            Some(id),
            "other faces"
        );
        assert_eq!(
            digest(&blend(&round, &s1, 2.0)),
            None,
            "a blend on a blend has none, as before"
        );
    }
    use crate::geom::extent3d::Extent3d;
    use crate::geom::tree::NodeId;
    use crate::geom::vector2d::Vec2;

    /// A nonplanar cubic generator is accepted by the revolution constructor and its
    /// exact NURB construction. Reversing its NURB must not silently leave the old
    /// analytic definition behind when the planar-generator recognizer refuses it.
    #[test]
    fn reversing_a_nonplanar_revolution_is_consistent_or_fails_unchanged() {
        use crate::curve::curve::CurveKind;
        use crate::nurbs::b_spline_curve::BSplineCurve;
        use crate::nurbs::crv_basic::Curve as NurbCurve;
        use crate::nurbs::math::CPoint;

        fn assert_aligned(k: &Kernel, r: &SurfOfRevolution) {
            // Quarter turns are exact segment boundaries of the rational circle,
            // so these fractions agree in the angular and NURB parameterizations.
            for u in [0.25, 0.5, 0.75] {
                for v in [0.25, 0.5, 0.75] {
                    let point = r
                        .base()
                        .evaluate_point(r.base().natural_uv_domain().evaluate(u, v))
                        .unwrap();
                    let analytic = r
                        .evaluate_step_point(k, r.step_uv_domain().evaluate(u, v))
                        .unwrap();
                    let gap = (point - analytic).length();
                    assert!(gap <= 1e-9, "{u} {v}: analytic/NURB gap {gap}");
                }
            }
        }

        let k = Kernel::default();
        // The existing r3b_rev_bez3d_0_False_0 golden's noncoplanar Bezier polygon.
        let profile = NurbCurve::new(
            vec![
                CPoint::new(2.0, 0.0, 0.0, 1.0),
                CPoint::new(2.5, 0.4, 0.5, 1.0),
                CPoint::new(3.2, -0.2, 1.7, 1.0),
                CPoint::new(2.7, 0.3, 3.0, 1.0),
            ],
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
        )
        .unwrap();
        let mut original = SurfOfRevolution::new(
            &k,
            Curve::from(BSplineCurve::from_nurb(profile, 3, false)),
            Point3::ZERO,
            Vec3::X,
            Vec3::Y,
            Extent2d::from_bounds(0.0, 0.0, 360.0, 1.0),
            false,
        )
        .unwrap();
        assert!(!original.planar_generator());
        original.make_nurb(&k).unwrap();
        assert!(original.base().gw_nurb().is_some());
        assert_aligned(&k, &original);

        for param in [SurfParamType::U, SurfParamType::V] {
            let mut surface = Surface::from(original.clone_exact());
            let domain = original.base().natural_uv_domain();
            // Exercise the public wrapper before taking its exact concrete snapshot.
            // clone_exact preserves the stored knot vectors for the refusal comparison.
            let points: Vec<_> = [0.25, 0.5, 0.75]
                .into_iter()
                .flat_map(|u| {
                    [0.25, 0.5, 0.75]
                        .into_iter()
                        .map(move |v| domain.evaluate(u, v))
                })
                .map(|uv| (uv, surface.evaluate_point(&k, uv).unwrap()))
                .collect();
            let SurfaceKind::SurfOfRevolution(actual) = surface.kind() else {
                panic!("the constructed surface is a revolution");
            };
            let before = actual.clone_exact();
            let owner = (
                surface.owner,
                surface.owner_chain_face,
                surface.owner_zone_tol_3d,
            );
            let definition_kept = surface.definition.is_some();
            let has_trim_cache = surface.has_trim_cache();
            let result = surface.reverse(&k, param);
            let SurfaceKind::SurfOfRevolution(after) = surface.kind() else {
                panic!("reversal changed the surface kind");
            };
            if result.is_err() {
                assert_eq!(
                    (
                        surface.owner,
                        surface.owner_chain_face,
                        surface.owner_zone_tol_3d
                    ),
                    owner
                );
                assert_eq!(surface.definition.is_some(), definition_kept);
                assert_eq!(surface.has_trim_cache(), has_trim_cache);
                for (uv, point) in &points {
                    assert_eq!(
                        surface.evaluate_point(&k, *uv).unwrap(),
                        *point,
                        "refusal changed the public surface at {uv:?}"
                    );
                }
                assert_eq!(after.base().gw_nurb(), before.base().gw_nurb());
                assert_eq!(after.position(), before.position());
                assert_eq!(after.step_uv_domain(), before.step_uv_domain());
                assert_eq!(after.swap_uv(), before.swap_uv());
                assert_eq!(after.planar_generator(), before.planar_generator());
                assert_eq!(after.make_nurb_gen_curve(), before.make_nurb_gen_curve());
                assert_eq!(after.polar_converter(), before.polar_converter());
                match (after.polar_curve(), before.polar_curve()) {
                    (Some(a), Some(b)) => {
                        assert_eq!(a.base().gw_nurb(), b.base().gw_nurb());
                        assert_eq!(a.canonical(), b.canonical());
                        assert_eq!(a.polar_converter(), b.polar_converter());
                    }
                    (None, None) => {}
                    _ => panic!("refusal changed the stored sweep circle"),
                }
                let CurveKind::BSpline(a) = after.gen_curve().unwrap().kind() else {
                    panic!("reversal changed the generator kind");
                };
                let CurveKind::BSpline(b) = before.gen_curve().unwrap().kind() else {
                    panic!("the original generator is a B-spline");
                };
                assert_eq!(a.gw_nurb(), b.gw_nurb());
            } else {
                // A future exact reversal is allowed: it must reflect the old net
                // and keep the analytic definition aligned with that reflected net.
                for u in [0.25, 0.5, 0.75] {
                    for v in [0.25, 0.5, 0.75] {
                        let (old_u, old_v) = if param == SurfParamType::U {
                            (1.0 - u, v)
                        } else {
                            (u, 1.0 - v)
                        };
                        let old = before
                            .base()
                            .evaluate_point(
                                before.base().natural_uv_domain().evaluate(old_u, old_v),
                            )
                            .unwrap();
                        let new = after
                            .base()
                            .evaluate_point(after.base().natural_uv_domain().evaluate(u, v))
                            .unwrap();
                        assert!((new - old).length() <= 1e-9);
                    }
                }
            }
            assert_aligned(&k, after);
        }
    }

    #[test]
    fn canonical_spheres_and_tori_reverse_their_public_parameterization() {
        use crate::surface::sphere::SphereOptions;
        use crate::surface::torus::TorusOptions;

        fn make(k: &Kernel, torus: bool, lazy: bool, inside: bool) -> Surface {
            let frame = Axis2Placement::default();
            if torus {
                let options = TorusOptions {
                    inside_out: inside,
                    ..TorusOptions::default()
                };
                Surface::from(
                    if lazy {
                        Torus::new(
                            k,
                            Point3::ZERO,
                            Vec3::X,
                            Vec3::Y,
                            Extent2d::from_bounds(0.0, 0.0, 360.0, 360.0),
                            4.0,
                            1.5,
                            options,
                        )
                    } else {
                        Torus::create_canonical(k, &frame, 4.0, 1.5, options, None)
                    }
                    .unwrap(),
                )
            } else {
                Surface::from(
                    if lazy {
                        Sphere::new(
                            k,
                            Point3::ZERO,
                            Vec3::X,
                            Vec3::Y,
                            Extent2d::from_bounds(0.0, -90.0, 360.0, 90.0),
                            2.0,
                            SphereOptions {
                                inside_out: inside,
                                ..SphereOptions::default()
                            },
                        )
                    } else {
                        Sphere::create_canonical(k, &frame, if inside { -2.0 } else { 2.0 })
                    }
                    .unwrap(),
                )
            }
        }

        let k = Kernel::default();
        for torus in [false, true] {
            for inside in [false, true] {
                let original = make(&k, torus, false, inside);
                let old_domain = original.natural_uv_domain_with_nurb(&k).unwrap();
                for lazy in [false, true] {
                    for param in [SurfParamType::U, SurfParamType::V] {
                        let mut surface = make(&k, torus, lazy, inside);
                        let built = match surface.kind() {
                            SurfaceKind::Sphere(s) => s.base().base().gw_nurb().is_some(),
                            SurfaceKind::Torus(t) => t.base().base().gw_nurb().is_some(),
                            _ => panic!("the constructed canonical kind"),
                        };
                        assert_eq!(built, !lazy);
                        // The lazy candidate reaches Reverse before evaluation, so the
                        // public edit constructs its own net.
                        surface.reverse(&k, param).unwrap();
                        let domain = surface.natural_uv_domain_with_nurb(&k).unwrap();
                        for u in [0.25, 0.5, 0.75] {
                            for v in [0.25, 0.5, 0.75] {
                                let old_uv = if param == SurfParamType::U {
                                    old_domain.evaluate(1.0 - u, v)
                                } else {
                                    old_domain.evaluate(u, 1.0 - v)
                                };
                                let uv = domain.evaluate(u, v);
                                let old = original.evaluate_point(&k, old_uv).unwrap();
                                let point = surface.evaluate_point(&k, uv).unwrap();
                                let case = format!("torus={torus}, inside={inside}, lazy={lazy}, {param:?}, {u}, {v}");
                                assert!((point - old).length() <= 1e-9, "reflected point: {case}");
                                let old_normal = original
                                    .evaluate_normal(&k, old_uv, Side::Left, Side::Left)
                                    .unwrap();
                                let normal = surface
                                    .evaluate_normal(&k, uv, Side::Left, Side::Left)
                                    .unwrap();
                                assert!(
                                    (normal + old_normal).length() <= 1e-9,
                                    "reversed normal: {case}"
                                );
                                let base = match surface.kind() {
                                    SurfaceKind::Sphere(s) => s.base().base(),
                                    SurfaceKind::Torus(t) => t.base().base(),
                                    _ => panic!("reversal changed the canonical kind"),
                                };
                                let nurb = base.evaluate_point(uv).unwrap();
                                let step = surface.convert_uv_from_nurbs_to_step(&k, uv).unwrap();
                                let analytic = surface.evaluate_step_point(&k, step).unwrap();
                                assert!(
                                    (point - nurb).length() <= 1e-9,
                                    "public/NURB point: {case}"
                                );
                                assert!(
                                    (nurb - analytic).length() <= 1e-9,
                                    "analytic/NURB quarter grid: {case}"
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn circular_boundaries_keep_their_exact_common_plane() {
        use crate::curve::ellipse::{Ellipse, EllipseOptions};
        let k = Kernel::default();
        for radii in [vec![10.0], vec![10.0, 8.0]] {
            let curves: Vec<_> = radii
                .iter()
                .map(|&radius| {
                    Curve::from(
                        Ellipse::new_circle(
                            &k,
                            Vec3::new(0.0, 0.0, 20.0),
                            Vec3::X,
                            Vec3::Y,
                            Extent1d::from_min_max(0.0, 360.0),
                            radius,
                            &EllipseOptions::default(),
                        )
                        .unwrap(),
                    )
                })
                .collect();
            let plane = plane_on_ellipses(&k, &curves).unwrap();
            let SurfaceKind::Plane(p) = plane.kind() else {
                panic!("the boundary defines a plane");
            };
            assert_eq!(p.position().origin().z, 20.0);
            assert_eq!(p.position().x_axis().z, 0.0);
            assert_eq!(p.position().y_axis().z, 0.0);
        }
    }

    #[test]
    fn nearby_ellipse_planes_are_not_one_exact_plane() {
        use crate::curve::ellipse::{Ellipse, EllipseOptions};
        let k = Kernel::default();
        let curves: Vec<_> = [20.0, f64::from_bits(20.0_f64.to_bits() + 1)]
            .into_iter()
            .zip([10.0, 8.0])
            .map(|(height, radius)| {
                Curve::from(
                    Ellipse::new_circle(
                        &k,
                        Vec3::new(0.0, 0.0, height),
                        Vec3::X,
                        Vec3::Y,
                        Extent1d::from_min_max(0.0, 360.0),
                        radius,
                        &EllipseOptions::default(),
                    )
                    .unwrap(),
                )
            })
            .collect();
        assert!(plane_on_ellipses(&k, &curves).is_err());
    }

    fn bilinear() -> Surface {
        Surface::from(
            BSplineSurface::create_bilinear_surface(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(2.0, 0.0, 0.0),
                Vec3::new(0.0, 3.0, 0.0),
                Vec3::new(2.0, 3.0, 1.0),
            )
            .unwrap(),
        )
    }

    /// `SetCanonical`'s `SM_NO_PRE_EDIT` / `SM_NO_POST_EDIT` of each edited surface, in
    /// upstream's order: the B-spline kinds notify themselves (the stored trimmed
    /// surface cache deleted at `SM_NO_PRE_EDIT`), an offset only its base surface (it
    /// has no extended one here), a surface in a volume itself around its base.
    #[test]
    fn swap_uv_notifying_names_each_edited_surface() {
        use crate::surface::volume::{Volume, VolumeKind};
        use NotifyOperation::{PostEdit, PreEdit};
        let k = Kernel::default();
        let mut ctx = Context::default();
        let mut run = |s: &mut Surface| {
            let mut events = Vec::new();
            s.swap_uv_notifying(&k, &mut |slot, type_code, op| {
                events.push((ctx.geometry_key(slot)?, type_code, op));
                Ok(())
            })
            .map(|()| events)
        };

        for mut s in [
            bilinear(),
            Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z)),
        ] {
            s.attach_trim_cache(|_| {}).unwrap();
            assert!(s.has_trim_cache());
            let ty = s.type_code();
            let events = run(&mut s).unwrap();
            let key = s.notify_key().unwrap();
            assert_eq!(events, vec![(key, ty, PreEdit), (key, ty, PostEdit)]);
            assert!(!s.has_trim_cache());
            // the plain entry point notifies nobody
            s.swap_uv(&k).unwrap();
        }

        let mut off = Surface::from(OffsetSurface::new(&k, 1.0, bilinear(), true, 0).unwrap());
        let events = run(&mut off).unwrap();
        assert!(off.notify_key().is_none());
        assert_eq!(events.len(), 2);
        assert!(events.iter().all(|e| e.1 == BSplineSurface::TYPE));
        assert_eq!(events[0].0, events[1].0);
        assert_eq!((events[0].2, events[1].2), (PreEdit, PostEdit));

        // SmSrfInVolume::SwapUV: its own PRE/POST around its base surface's
        let in_volume = |owner_flag| {
            Surface::from(
                SrfInVolume::new(
                    &k,
                    bilinear(),
                    true,
                    Volume::new(VolumeKind::Base),
                    0,
                    owner_flag,
                )
                .unwrap(),
            )
        };
        let mut siv = in_volume(3);
        let ty = siv.type_code();
        let events = run(&mut siv).unwrap();
        let own = siv.notify_key().unwrap();
        let SurfaceKind::SrfInVolume(v) = &siv.kind else {
            panic!("not a surface in a volume");
        };
        let base = v.surface().notify_key().unwrap();
        assert_ne!(own, base);
        let b = BSplineSurface::TYPE;
        assert_eq!(
            events,
            vec![
                (own, ty, PreEdit),
                (base, b, PreEdit),
                (base, b, PostEdit),
                (own, ty, PostEdit)
            ]
        );
        // an unowned surface is refused before any notification
        let mut unowned = in_volume(2);
        assert!(run(&mut unowned).is_err());
        assert!(unowned.notify_key().is_none());
    }

    #[test]
    fn pending_geometry_is_one_lifo_stack_past_its_inline_entries() {
        let plane = Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z));
        let mut pending = PendingGeometry::default();
        let mut popped = Vec::new();
        // interleaved pushes and pops across the inline/heap boundary
        for round in 0..3 {
            for depth in 0..(PENDING_INLINE + 5) {
                pending.push((NestedGeometry::Surface(&plane), 100 * round + depth));
            }
            for _ in 0..4 {
                popped.push(pending.pop().map(|(_, d)| d));
            }
        }
        while let Some((_, d)) = pending.pop() {
            popped.push(Some(d));
        }
        let mut model = Vec::new();
        let mut expect = Vec::new();
        for round in 0..3 {
            for depth in 0..(PENDING_INLINE + 5) {
                model.push(100 * round + depth);
            }
            for _ in 0..4 {
                expect.push(model.pop());
            }
        }
        while let Some(d) = model.pop() {
            expect.push(Some(d));
        }
        assert_eq!(popped, expect);
        assert!(pending.pop().is_none());
    }

    #[test]
    fn evaluation_copy_leaf_depth_boundary_matches_general_walk() {
        for surface in [
            bilinear(),
            Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z)),
        ] {
            for depth in [
                0,
                MAX_GEOMETRY_NESTING,
                MAX_GEOMETRY_NESTING + 1,
                usize::MAX,
            ] {
                let general = check_geometry_nesting(
                    NestedGeometry::Surface(&surface),
                    depth,
                    "surface::surface::p2::clone_for_evaluation",
                );
                let leaf = surface.check_evaluation_copy_depth(depth);
                assert_eq!(format!("{leaf:?}"), format!("{general:?}"));
                assert_eq!(leaf.is_ok(), depth <= MAX_GEOMETRY_NESTING);
            }
        }
    }

    #[test]
    fn retained_end_definition_obeys_geometry_depth_limit() {
        use crate::surface::procedural_blend::corner::{CornerDefinition, EndDefinition};

        for mut root in [
            bilinear(),
            Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z)),
        ] {
            root.definition = Some(Box::new(KeptDefinition::Corner(CornerDefinition::End(
                EndDefinition {
                    support: Box::new(Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z))),
                    boundary: Vec::new(),
                },
            ))));
            assert!(root
                .check_evaluation_copy_depth(MAX_GEOMETRY_NESTING - 1)
                .is_ok());
            assert!(matches!(
                root.check_evaluation_copy_depth(MAX_GEOMETRY_NESTING),
                Err(SolidError::InvalidInput { .. })
            ));
        }
    }

    #[test]
    fn retained_swept_definition_obeys_geometry_depth_limit() {
        use crate::surface::procedural_blend::corner::{CornerDefinition, SweptDefinition};

        let mut root = bilinear();
        root.definition = Some(Box::new(KeptDefinition::Corner(CornerDefinition::Swept(
            SweptDefinition {
                common: Box::new(Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z))),
                axis_point: Vec3::ZERO,
                axis: Vec3::Z,
                centres: [Vec3::X, Vec3::Y],
                radius: 1.0,
                tol: 1e-6,
            },
        ))));
        assert!(root
            .check_evaluation_copy_depth(MAX_GEOMETRY_NESTING - 1)
            .is_ok());
        assert!(matches!(
            root.check_evaluation_copy_depth(MAX_GEOMETRY_NESTING),
            Err(SolidError::InvalidInput { .. })
        ));
    }

    #[test]
    fn evaluation_copy_bounds_compound_surface_nesting() {
        let mut surface = Surface::from(BSplineSurface::new());
        for _ in 0..MAX_GEOMETRY_NESTING {
            surface = Surface::from(StepSurface::new(surface, true).unwrap());
        }
        assert!(surface.clone_for_evaluation().is_ok());
        assert!(matches!(
            StepSurface::new(surface.clone(), true),
            Err(SolidError::InvalidInput { .. })
        ));
        // The general iso constructor checks before clamping through nested bases.
        assert!(crate::curve::iso_curve::IsoCurve::from_surface(
            &Kernel::default(),
            surface,
            SurfParamType::U,
            0.5,
            true,
            true,
        )
        .is_err());
    }

    #[test]
    fn constructors_bound_nested_trim_curves_and_volume_maps() {
        use crate::curve::offset_curve::OffsetCurve;
        use crate::surface::volume::{Volume, VolumeKind};
        let mut curve = Curve::from(BSplineCurve::new(3));
        for _ in 0..MAX_GEOMETRY_NESTING - 1 {
            curve = Curve::from(
                OffsetCurve::new(3, curve, Extent1d::from_raw(0.0, 1.0), Vec3::Z, 1.0, true)
                    .unwrap(),
            );
        }
        let bounded = |curve| {
            CurveBoundedSurface::new(
                Surface::from(BSplineSurface::new()),
                vec![curve],
                vec![],
                true,
            )
        };
        let surface = Surface::from(bounded(curve.clone()).unwrap());
        assert!(surface.clone_for_evaluation().is_ok());
        let curve = Curve::from(
            OffsetCurve::new(3, curve, Extent1d::from_raw(0.0, 1.0), Vec3::Z, 1.0, true).unwrap(),
        );
        assert!(matches!(
            bounded(curve),
            Err(SolidError::InvalidInput { .. })
        ));

        // MAX_GEOMETRY_NESTING maps fit below a wrapper, one more only on its own
        let mut volume = Volume::new(VolumeKind::Base);
        for _ in 0..MAX_GEOMETRY_NESTING - 1 {
            volume = Volume::with_maps(VolumeKind::Base, None, Some(volume)).unwrap();
        }
        let in_volume = |volume| {
            SrfInVolume::new(
                &Kernel::default(),
                Surface::from(BSplineSurface::new()),
                true,
                volume,
                0,
                3,
            )
        };
        let surface = Surface::from(in_volume(volume.clone()).unwrap());
        assert!(surface.clone_for_evaluation().is_ok());
        volume
            .add_next_map(Volume::new(VolumeKind::Base), 2)
            .unwrap();
        assert!(matches!(
            in_volume(volume.clone()),
            Err(SolidError::InvalidInput { .. })
        ));
        // a chain at the limit refuses one more map, leaving it unchanged
        let before = volume.clone();
        assert!(matches!(
            volume.add_next_map(Volume::new(VolumeKind::Base), 2),
            Err(SolidError::InvalidInput { .. })
        ));
        assert_eq!(format!("{volume:?}"), format!("{before:?}"));
        assert!(matches!(
            Volume::with_maps(VolumeKind::Base, None, Some(volume)),
            Err(SolidError::InvalidInput { .. })
        ));
    }

    #[test]
    fn curve_on_surface_rejects_surface_depth_before_domain_and_owned_copy() {
        use crate::curve::crv_on_surf::CrvOnSurf;
        let k = Kernel::default();
        let mut surface = Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z));
        for _ in 0..MAX_GEOMETRY_NESTING {
            surface = Surface::from(StepSurface::new(surface, true).unwrap());
        }
        assert!(surface.clone_for_evaluation().is_ok());
        for owner_flag in 0..=3 {
            assert!(matches!(
                CrvOnSurf::new(
                    &k,
                    Curve::from(BSplineCurve::new(2)),
                    surface.clone_for_evaluation().unwrap(),
                    None,
                    owner_flag,
                ),
                Err(SolidError::InvalidInput { .. })
            ));
        }
        assert!(matches!(
            CrvOnSurf::from_uv_line(
                &k,
                Point2::new(0.0, 0.0),
                Point2::new(1.0, 1.0),
                surface.clone_for_evaluation().unwrap(),
                None,
                2,
            ),
            Err(SolidError::InvalidInput { .. })
        ));
        assert!(matches!(
            CrvOnSurf::empty(Curve::from(BSplineCurve::new(2)), surface),
            Err(SolidError::InvalidInput { .. })
        ));
    }

    /// An offset chain is walked into its base by the evaluation copy (and bounded).
    #[test]
    fn evaluation_copy_walks_offset_bases() {
        use crate::surface::offset_surface::OffsetSurface;
        let k = Kernel::default();
        let plane = Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z));
        let off = Surface::from(OffsetSurface::new(&k, 1.0, plane, true, 0).unwrap());
        let copy = off.clone_for_evaluation().unwrap();
        let uv = Point2::new(0.25, 0.5);
        assert_eq!(
            copy.evaluate_point(&k, uv).unwrap(),
            off.evaluate_point(&k, uv).unwrap()
        );
        // the deepest chain the constructor allows is copied or refused, never overflows
        let mut deep = Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z));
        let mut levels = 0;
        while let Ok(o) = OffsetSurface::new(&k, 0.0, deep.clone(), true, 0) {
            deep = Surface::from(o);
            levels += 1;
            assert!(levels <= MAX_GEOMETRY_NESTING);
        }
        assert!(levels >= 10);
        let _ = deep.clone_for_evaluation();
    }

    #[test]
    fn failed_zero_tangent_eval_keeps_the_written_position_and_derivatives() {
        let k = &Kernel::default();
        let surface = Surface::from(
            BSplineSurface::create_bilinear_surface(Vec3::ZERO, Vec3::ZERO, Vec3::Y, Vec3::Y)
                .unwrap(),
        );
        let mut eval = SurfaceEval::new(k, Some(&surface));
        eval.set_uv(Point2::new(0.5, 0.5));
        let e = eval.eval().unwrap_err();
        assert_eq!(e.surface_failure(), Some(&SurfaceFailure::EvaluationFailed));
        assert!(e.cause().is_some(), "the evaluation's error is the cause");
        assert_eq!(eval.values()[0][0], Vec3::new(0.0, 0.5, 0.0));
        assert_eq!(eval.values()[1][0], Vec3::ZERO);
        assert_eq!(eval.values()[0][1], Vec3::Y);
        assert!(eval.fails_eval.is_some());
        // at the same point the evaluator keeps the failed answer, and its cause
        let again = eval.eval().unwrap_err();
        assert_eq!(
            again.surface_failure(),
            Some(&SurfaceFailure::EvaluationFailedBefore)
        );
        assert_eq!(again.sm_status(), e.sm_status());
        let (first, repeated) = (e.cause().unwrap(), again.cause().unwrap());
        assert_eq!(repeated.to_string(), first.to_string());
        assert_eq!(again.is_defect(), e.is_defect());
        assert_eq!(again.is_refusal(), e.is_refusal());
        assert_eq!(again.is_port_failure(), e.is_port_failure());
        // a new point drops the failure and its cause
        eval.set_uv(Point2::new(0.25, 0.5));
        assert!(eval.fails_eval.is_none());
        assert!(!eval.flags()[3]);
    }

    #[test]
    fn merge_drops_tail() {
        assert_eq!(merge_double_arrays(&[], &[1.0, 2.0]), vec![1.0, 2.0]);
        assert_eq!(merge_double_arrays(&[1.0], &[]), vec![1.0]);
        // upstream stops when one array is exhausted
        assert_eq!(
            merge_double_arrays(&[0.0, 1.0], &[1.0, 2.0, 3.0]),
            vec![0.0, 1.0]
        );
        assert_eq!(merge_double_arrays(&[0.5], &[0.0, 1.0]), vec![0.0, 0.5]);
    }

    #[test]
    fn set_up_breaks_clamps() {
        let ivl = Extent1d::from_min_max(0.0, 1.0);
        let mut b = vec![-1.0, 0.5, 2.0];
        set_up_breaks(&mut b, &ivl).unwrap();
        assert_eq!(b, vec![0.0, 0.5, 1.0]);
        let mut b = vec![5.0, 6.0];
        set_up_breaks(&mut b, &ivl).unwrap();
        assert_eq!(b, vec![0.0, 1.0]);
        assert!(set_up_breaks(&mut Vec::new(), &ivl).is_err());
    }

    #[test]
    fn small_helpers() {
        assert!(is_even(4) && !is_even(3) && is_even(-2) && !is_even(-3));
        let p = map_uv(0.25, 0.5, OrientType::Opposite, -1.0, 1.0);
        assert_eq!(p, Vec2::new(0.5, 0.75));
        assert_eq!(convert_to_parameter_delta(Vec3::ZERO, Vec3::X), 0.0);
        assert_eq!(convert_to_parameter_delta(2.0 * Vec3::X, Vec3::X), 0.5);
        assert!(derivative_limit(Vec3::new(1.0, -3.0, 2.0)) > 0.0);
        assert_eq!(normal_limit(), 1.0e-8);
    }

    #[test]
    fn lift_matches_chain_rule_for_linear_curve() {
        let z = Vec3::ZERO;
        let d =
            lift_second_derivative(Vec3::new(1.0, 0.0, 0.0), z, Vec3::X, Vec3::Y, Vec3::Z, z, z);
        assert_eq!(d, Vec3::Z);
        let t = lift_third_derivative(
            Vec3::new(1.0, 1.0, 0.0),
            z,
            z,
            z,
            z,
            z,
            z,
            z,
            Vec3::X,
            z,
            z,
            Vec3::Y,
        );
        assert_eq!(t, Vec3::new(1.0, 1.0, 0.0));
    }

    #[test]
    fn scale_step_derivatives() {
        let mut d = vec![Vec3::new(1.0, 1.0, 1.0); 4];
        scale_step_angular_derivatives(&mut d, 1, 1, true, false).unwrap();
        let s = PI / 180.0;
        assert_eq!(d[0], Vec3::new(1.0, 1.0, 1.0));
        assert_eq!(d[2], Vec3::new(s, s, s));
        // mixed order 2 > min(1, 1): untouched
        assert_eq!(d[3], Vec3::new(1.0, 1.0, 1.0));
        assert!(scale_step_angular_derivatives(&mut d, 2, 2, true, true).is_err());
    }

    #[test]
    fn geometric_properties_of_cylinder_point() {
        // cylinder of radius 2 about z: S(u,v) = (2cos u, 2sin u, v) at u = 0
        let mut e = [[Vec3::UNDEF; 3]; 3];
        e[0][0] = Vec3::new(2.0, 0.0, 0.0);
        e[1][0] = Vec3::new(0.0, 2.0, 0.0);
        e[0][1] = Vec3::Z;
        e[1][1] = Vec3::ZERO;
        e[2][0] = Vec3::new(-2.0, 0.0, 0.0);
        e[0][2] = Vec3::ZERO;
        let g = evaluate_geometric(&mut e).unwrap();
        assert!(g.gaussian_curvature.abs() < 1e-12);
        let ks = [g.principle_curvature1, g.principle_curvature2];
        assert!(ks.iter().any(|k| (k.abs() - 0.5).abs() < 1e-12));
        // singular without normal
        let mut s = [[Vec3::ZERO; 3]; 3];
        assert_eq!(
            evaluate_geometric(&mut s).unwrap_err().surface_failure(),
            Some(&SurfaceFailure::SingularPoint)
        );
    }

    /// The derivative array of the sphere `S(u, v) = r (cos v cos u, cos v sin u, sin v)`
    /// at `(u, v)`, as [`evaluate_geometric`] reads it.
    fn sphere_eval(r: f64, u: f64, v: f64) -> [[Vec3; 3]; 3] {
        use crate::math::det::{cos, sin};
        let (su, cu, sv, cv) = (sin(u), cos(u), sin(v), cos(v));
        let mut e = [[Vec3::ZERO; 3]; 3];
        e[0][0] = Vec3::new(r * cv * cu, r * cv * su, r * sv);
        e[1][0] = Vec3::new(-r * cv * su, r * cv * cu, 0.0);
        e[0][1] = Vec3::new(-r * sv * cu, -r * sv * su, r * cv);
        e[2][0] = Vec3::new(-r * cv * cu, -r * cv * su, 0.0);
        e[1][1] = Vec3::new(r * sv * su, -r * sv * cu, 0.0);
        e[0][2] = Vec3::new(-r * cv * cu, -r * cv * su, -r * sv);
        e
    }

    /// #35102: every point of a sphere is an umbilic, `h * h == k` exactly, so its two
    /// principal curvatures are `1/r` (here `-1/r`: the second derivatives point against
    /// the outward normal `Su x Sv`) twice. Computed, `h * h - k` is rounding, a few ulps of
    /// `h * h` either side of zero; where it fell above zero its square root split the two
    /// by up to `2 sqrt(4 eps) |h|`, 7.5e-9 for `r = 4` at `(-3, -1.4)` on main. Now both
    /// read one value, the mean curvature `h`, within its own rounding of `-1/r` (a few
    /// ulps, bounded here by `1e-12` relative).
    #[test]
    fn a_sphere_reads_one_principal_curvature_at_every_point() {
        for r in [4.0_f64, 1.0, 0.3, 7.25, 250.0] {
            for i in 0..24 {
                for j in 0..24 {
                    let u = -3.0 + 0.25 * f64::from(i);
                    let v = -1.4 + 2.8 * f64::from(j) / 23.0;
                    let mut e = sphere_eval(r, u, v);
                    let g = evaluate_geometric(&mut e).unwrap();
                    let (k1, k2) = (g.principle_curvature1, g.principle_curvature2);
                    assert_eq!(k1, k2, "r {r} at ({u}, {v}): split {}", k1 - k2);
                    assert!(
                        (k1 * r + 1.0).abs() <= 1e-12,
                        "r {r} at ({u}, {v}): {k1} against {}",
                        -1.0 / r
                    );
                }
            }
        }
    }

    /// #35102 control: a genuine split well inside the old umbilic tolerance is kept. The
    /// spheroid `S(u, v) = (cos v cos u, cos v sin u, c sin v)` at `(0, 0)` has `E = 1`,
    /// `F = 0`, `G = c^2`, `L = N = -1`, `M = 0` against the normal `(1, 0, 0)`: principal
    /// curvatures `-1/c^2` (the meridian) and `-1` (the equator), a split of `1 - 1/c^2`.
    /// With `1/c^2 = 1 - s`, `s = 1e-6` and `s = 2e-7`, `h * h - k = (s/2)^2` (2.5e-13,
    /// 1e-14) stands well above the new zeroing bound `4 eps max(h^2, |k|)` (about 8.9e-16):
    /// the split stays, to the rounding of `h * h - k` (a few ulps of `h^2 ~ 1`, under 1e-15,
    /// at most 5% of 1e-14 under the square root: a bound of 5% on the split).
    #[test]
    fn a_near_umbilic_keeps_its_two_principal_curvatures() {
        for s in [1e-6_f64, 2e-7] {
            let c = 1.0 / (1.0 - s).sqrt();
            let mut e = [[Vec3::ZERO; 3]; 3];
            e[0][0] = Vec3::new(1.0, 0.0, 0.0);
            e[1][0] = Vec3::new(0.0, 1.0, 0.0);
            e[0][1] = Vec3::new(0.0, 0.0, c);
            e[2][0] = Vec3::new(-1.0, 0.0, 0.0);
            e[1][1] = Vec3::ZERO;
            e[0][2] = Vec3::new(-1.0, 0.0, 0.0);
            let g = evaluate_geometric(&mut e).unwrap();
            let split = g.principle_curvature1 - g.principle_curvature2;
            assert!((split - s).abs() <= 0.05 * s, "{s}: split {split}");
            assert!(
                (g.principle_curvature2 + 1.0).abs() <= 0.05 * s,
                "{s}: {g:?}"
            );
            assert!(
                (g.principle_curvature1 + 1.0 - s).abs() <= 0.05 * s,
                "{s}: {g:?}"
            );
        }
    }

    /// `TestSmPrincipalDirectionPairing` (`SM_API_test`, `TestSmGeneral.cpp`): curvatures 1
    /// and 0 with directions (5,-12,0)/13 and (12,5,0)/13 on a skewed UV frame.
    #[test]
    fn principal_direction_pairing() {
        let mut e = [[Vec3::ZERO; 3]; 3];
        e[1][0] = Vec3::new(1.0, 0.0, 0.0);
        e[0][1] = Vec3::new(1.0, 1.0, 0.0);
        e[2][0] = Vec3::new(0.0, 0.0, 25.0 / 169.0);
        e[1][1] = Vec3::new(0.0, 0.0, -35.0 / 169.0);
        e[0][2] = Vec3::new(0.0, 0.0, 49.0 / 169.0);
        let g = evaluate_geometric(&mut e).unwrap();
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-12;
        assert!(close(g.gaussian_curvature, 0.0) && close(g.normal_curvature, 0.5));
        assert!(close(g.principle_curvature1, 1.0) && close(g.principle_curvature2, 0.0));
        let same = |a: Vec3, b: Vec3| (a.dot(b).abs() - 1.0).abs() <= 1e-12;
        assert!(same(
            g.principle_curvature_vector1,
            Vec3::new(5.0 / 13.0, -12.0 / 13.0, 0.0)
        ));
        assert!(same(
            g.principle_curvature_vector2,
            Vec3::new(12.0 / 13.0, 5.0 / 13.0, 0.0)
        ));
        assert!(close(
            g.principle_curvature_vector1
                .cross(g.principle_curvature_vector2)
                .z,
            1.0
        ));
    }

    #[test]
    fn point_type_keeps_upstream_bug() {
        let mut uu = SurfaceSideType::On;
        let t = compute_surface_point_type(Vec3::Z, Vec3::Z, -Vec3::Z, Some(&mut uu), true);
        assert_eq!(t, LocalSurfaceType::Hyperbolic);
        assert_eq!(uu, SurfaceSideType::Below);
        let t = compute_surface_point_type(Vec3::Z, Vec3::Z, Vec3::X, Some(&mut uu), false);
        assert_eq!(t, LocalSurfaceType::Cylindrical);
        assert_eq!(uu, SurfaceSideType::Above);
    }

    #[test]
    fn drop_vectors_basis() {
        let r = drop_vectors(Vec3::X, 2.0 * Vec3::Y, &[Vec3::new(3.0, 4.0, 5.0)]).unwrap();
        assert_eq!(r, vec![Vec2::new(3.0, 2.0)]);
        let r = drop_vectors(Vec3::ZERO, Vec3::Y, &[Vec3::X, Vec3::Y]).unwrap();
        assert_eq!(r, vec![Vec2::new(0.0, 0.0); 2]);
        // parallel tangents: no normal
        assert_eq!(
            drop_vectors(Vec3::X, 2.0 * Vec3::X, &[Vec3::Y])
                .unwrap_err()
                .surface_failure(),
            Some(&SurfaceFailure::SingularPoint)
        );
    }

    #[test]
    fn surface_dispatch() {
        let k = &Kernel::default();
        let mut s = bilinear();
        assert_eq!(s.type_code(), B_SPLINE_SURFACE_TYPE);
        assert!(s.is_kind_of(TYPE).unwrap());
        assert!(s.owner().is_none());
        let d = s.natural_uv_domain_if_built();
        assert_eq!(s.step_uv_domain().min(), d.min());
        assert_eq!(s.degree(SurfParamType::U), 1);
        let p = s.evaluate_point(k, Point2::new(1.0, 1.0)).unwrap();
        assert!((p - Vec3::new(2.0, 3.0, 1.0)).length() < 1e-12);
        let ev = s
            .evaluate(k, Point2::new(0.5, 0.5), 1, 1, EvaluateFlags::default())
            .unwrap();
        assert_eq!(ev.len(), 2);
        assert!(s
            .drop_point_fast::<ObjectRef2>(
                &Kernel::default(),
                &d,
                SolverOperation::Minimize,
                Vec3::ZERO,
                None,
                0.0,
                None,
                SolutionRequested::All
            )
            .is_err());
        s.swap_uv(&Kernel::default()).unwrap();
        let (a, b) = s
            .split_at(&Kernel::default(), 0.5, SurfParamType::U)
            .unwrap();
        assert!(a.natural_uv_domain_if_built().u_max() <= 0.5 + 1e-12);
        assert!(b.natural_uv_domain_if_built().u_min() >= 0.5 - 1e-12);
        assert_eq!(
            s.convert_uv_from_step_to_nurbs(&Kernel::default(), Point2::new(0.1, 0.2))
                .unwrap(),
            Point2::new(0.1, 0.2)
        );
        assert_eq!(
            base_copy().unwrap_err().surface_failure(),
            Some(&SurfaceFailure::UnsupportedSurfaceKind)
        );
        assert_eq!(base_degree(), 1001);
        assert_eq!(base_natural_uv_domain().max(), Point2::new(0.0, 0.0));
    }

    #[test]
    fn read_from_db_unported_types() {
        let mut db = DatabaseReader::default();
        // the offset surface and the sphere are both read now (#62, #100): an empty
        // stream fails in their readers, not with Unported
        for ty in [OFFSET_SURFACE_TYPE, SPHERE_TYPE] {
            let e = Surface::read_from_db(&Kernel::default(), ty, &mut db, 1).unwrap_err();
            assert!(!e.is_unported());
        }
        // a plane is read (an empty stream fails without Unported)
        let e = Surface::read_from_db(&Kernel::default(), PLANE_TYPE, &mut db, 1).unwrap_err();
        assert!(!e.is_unported());
        let e = Surface::read_from_db(&Kernel::default(), 12345, &mut db, 1).unwrap_err();
        assert!(!e.is_unported());
        assert_eq!(
            e.surface_failure(),
            Some(&SurfaceFailure::UnknownSurfaceType { code: 12345 })
        );
    }

    #[test]
    fn surface_eval_is_lazy() {
        let k = &Kernel::default();
        let s = bilinear();
        let mut ev = SurfaceEval::with_uv(k, Some(&s), 0.5, 0.5);
        assert_eq!(ev.flags(), [false; 4]);
        ev.eval().unwrap();
        assert!(ev.flags()[0]);
        assert!(!ev.values()[2][2].is_initialized());
        ev.set_uv_coords(0.5, 0.5);
        assert!(ev.flags()[0]);
        ev.set_uv(Point2::new(0.25, 0.5));
        assert!(!ev.flags()[0]);
        let mut none = SurfaceEval::new(k, None);
        let e = none.eval().unwrap_err();
        assert_eq!(e.surface_failure(), Some(&SurfaceFailure::NoSurfaceGiven));
        assert_eq!(e.sm_status(), Some(crate::error::SM_ERR_NULL_POINTER));
    }

    #[test]
    fn deriv_surf_definition_checks() {
        let d = DerivSurfDefinition::default();
        let mut list = AssertArray::new();
        assert!(d.assert_valid(Some(&mut list), ObjectKey(1)).unwrap());
        assert!(list.is_empty());
        assert!(d.is_from_surface_boundary_curve());
        assert_eq!(d.num_derivs(), 2);
        let bad = DerivSurfDefinition {
            num_samples: 0,
            start_angle_deg: 400.0,
            curvature_type: CurvatureType::G2FromCurve,
            ..DerivSurfDefinition::default()
        };
        assert!(!bad.assert_valid(Some(&mut list), ObjectKey(1)).unwrap());
        assert_eq!(list.len(), 4);
    }

    #[test]
    fn cross_sections() {
        let d = DerivSurfDefinition::default();
        let pos = [Vec3::ZERO, Vec3::X];
        let d1 = [Vec3::Z, Vec3::Z];
        let v = CrossSectionValues {
            start_pos: &pos,
            start_1st_derivs: &d1,
            ..CrossSectionValues::default()
        };
        let c = d.create_cross_section_curves(&v).unwrap();
        assert_eq!(c.len(), 2);
        let bad = CrossSectionValues {
            start_pos: &pos,
            start_1st_derivs: &d1[..1],
            ..CrossSectionValues::default()
        };
        assert_eq!(
            d.create_cross_section_curves(&bad)
                .unwrap_err()
                .surface_failure(),
            Some(&SurfaceFailure::CrossSectionValuesDisagree)
        );
    }

    /// A tree no surface cache owns, and a cache's tree built without a surface handle,
    /// are the caller's.
    #[test]
    fn original_surface_names_the_callers_tree() {
        let node = TreeNode::<u32>::new();
        let free = Tree::<u32>::new(None);
        assert_eq!(
            original_surface(&free, &node)
                .unwrap_err()
                .surface_failure(),
            Some(&SurfaceFailure::TreeNotOfSurfaceCache)
        );
        let cache = Tree::<u32>::new(Some(TreeOwner::SurfaceCache));
        assert_eq!(
            original_surface(&cache, &node)
                .unwrap_err()
                .surface_failure(),
            Some(&SurfaceFailure::CacheWithoutSurfaceHandle)
        );
    }

    /// An outcome gives back the status it was made from, for every number a goldens runner
    /// writes into a drop record (0 to 1100), the named statuses, both sides of them and the
    /// extremes; a record no drop wrote reads as the stop `Unrecorded`, a dropped one as no
    /// stop (RFC 0024 §8.4).
    #[test]
    fn a_drop_outcome_gives_back_the_status_it_was_made_from() {
        for status in (-2..=1200).chain([i32::MIN, i32::MAX]) {
            let outcome = DropOutcome::from_status(status);
            assert_eq!(outcome.status(), status, "{outcome:?}");
            assert_eq!(
                outcome.stop().map(DropStop::status),
                (status != crate::error::SM_SUCCESS).then_some(status),
                "{outcome:?}"
            );
        }
        assert_eq!(
            DropOutcome::from_status(crate::error::SM_SUCCESS),
            DropOutcome::Dropped
        );
        assert_eq!(DropOutcome::from_status(SM_ERR_UNKNOWN), DropOutcome::Unset);
        assert_eq!(
            DropOutcome::from_status(crate::error::SM_ERR_OUTSIDE_OF_DOMAIN),
            DropOutcome::Stopped(DropStop::OutsideDomain)
        );
        assert_eq!(DropOutcome::Unset.stop(), Some(DropStop::Unrecorded));
    }

    #[test]
    fn drop_curve_fail_record() {
        let mut f: DropCurveFail<ObjectRef2> = DropCurveFail::default();
        assert!(f.is_un_init());
        let knots = [0.0, 1.0];
        f.set(&DropCurveFailArgs {
            outcome: DropOutcome::Stopped(DropStop::Step(1001)),
            from_call: 1,
            knots: Some(&knots),
            ..DropCurveFailArgs::default()
        });
        assert!(!f.is_un_init());
        assert_eq!(f.knots, knots.to_vec());
        let mut g = DropCurveFail::default();
        g.assign(&f);
        assert_eq!(g.outcome, DropOutcome::Stopped(DropStop::Step(1001)));
        f.un_init();
        assert!(f.is_un_init() && f.knots.is_empty());
    }

    #[test]
    fn lsi_branch_test() {
        let mut tree: Tree<ObjectRef2> = Tree::new_spatial(&Extent3d::from_points(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 1.0),
        ));
        let node = TreeNode {
            bbox: Extent3d::from_points(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0)),
            ..tree.nodes()[0]
        };
        let id: NodeId = tree.add_node(node);
        let mut solver = LsiGlobalSolver {
            base: GlobalSolver::with_tree(&tree, 3),
            surface: None,
            uv_domain: Extent2d::new(),
            line_point: Vec3::new(0.5, 0.5, -5.0),
            line_vector: Vec3::Z,
            line_interval: None,
            ray_fire: false,
            distance_tolerance: 1e-6,
            surface_cache: None,
            modes: None,
            face_queries: None,
            face_cache: None,
            kernel: &Kernel::default(),
        };
        let mut branch: Branch = Default::default();
        branch[0] = Some(id);
        assert!(solver.may_contain_answers(&branch).unwrap());
        solver.line_point = Vec3::new(5.0, 5.0, 0.0);
        assert!(!solver.may_contain_answers(&branch).unwrap());
        // no surface cache to read the node patch from
        assert!(solver.local_solve(&branch).is_err());
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct ObjectRef2;
    impl SolutionObject for ObjectRef2 {
        fn kind(&self) -> crate::geom::solution_array::ObjectKind {
            crate::geom::solution_array::ObjectKind::Surface
        }
    }

    /// An analytic inversion answers with its cause: the point is off the surface, or
    /// outside a surface of revolution's sweep. A failure of another cause that records
    /// the same status is no answer.
    #[test]
    fn step_inversion_answered_matches_the_inversions_answer() {
        use crate::error::intersect::IntersectFailure;
        use crate::error::primitive::PrimitiveFailure;
        for answer in [
            SurfaceFailure::PointOffSurface,
            SurfaceFailure::PointOutsideSweep,
        ] {
            let e = SolidError::surface("surface::x", answer);
            assert!(Surface::step_inversion_answered::<()>(&Err(e)));
        }
        let same_status = [
            SolidError::intersect("surface::x", IntersectFailure::SeamJumpNotSnapped),
            SolidError::primitive(
                "surface::x",
                PrimitiveFailure::HelixDeviates {
                    deviation: 1e-3,
                    tolerance: 1e-6,
                },
            ),
        ];
        for other in same_status {
            assert!(
                !Surface::step_inversion_answered::<()>(&Err(other.clone())),
                "{other:?}"
            );
        }
    }
}

#[cfg(test)]
pub mod curve_on_classify_tests {
use crate::methods::*;

    use super::*;
    use crate::intersect::point_class::ClassObjectKind;
    use crate::surface::volume::Volume;

    #[derive(Debug, Clone, Copy, PartialEq)]
    enum H {
        Curve,
        Surface,
        Temporary(usize, ClassObjectKind),
    }
    impl ClassObject for H {
        fn class_kind(&self) -> ClassObjectKind {
            match self {
                Self::Curve => ClassObjectKind::Curve,
                Self::Surface => ClassObjectKind::Surface,
                Self::Temporary(_, kind) => *kind,
            }
        }
        fn temporary(index: usize, kind: ClassObjectKind) -> Option<Self> {
            Some(Self::Temporary(index, kind))
        }
    }
    struct G(Curve);
    impl ClassGeometry<H> for G {
        fn curve(&self, o: H) -> Option<&Curve> {
            (o == H::Curve).then_some(&self.0)
        }
        fn surface(&self, _: H) -> Option<&Surface> {
            None
        }
        fn volume(&self, _: H) -> Option<&Volume> {
            None
        }
        fn point(&self, _: H) -> Option<Point3> {
            None
        }
    }

    fn classify(from: Vec3, to: Vec3) -> CurveClassification<H> {
        let k = Kernel::default();
        let g = G(Line::create_line_segment(3, from, to, None).unwrap().into());
        let mut cc = CurveClassification::new(&k);
        cc.set_curve(Some(H::Curve), false);
        cc.set_size(&k, 1).unwrap();
        cc.at_mut(0)
            .unwrap()
            .set_interval(&Extent1d::from_min_max(0., 1.));
        cc.set_src_zone_tol_3d(1e-7);
        let plane = Surface::from(Plane::new(
            Vec3::ZERO,
            Vec3::X,
            Vec3::Y,
            Vec2::new(1., 1.),
            &Extent2d::from_bounds(0., 0., 1., 1.),
        ));
        plane
            .curve_on_classify(&k, H::Surface, &g, &mut cc)
            .unwrap();
        cc
    }

    #[test]
    fn inside_curve_ends_take_the_mid_classification() {
        let cc = classify(Vec3::new(0.2, 0.2, 0.), Vec3::new(0.8, 0.8, 0.));
        assert_eq!(cc.size(), 1);
        assert_eq!(cc.surface1(), Some(H::Surface));
        let ivl = cc.at(0).unwrap();
        assert_eq!(ivl.mid.point_class(), PointClassType::Surface);
        assert_eq!(ivl.start.point_class(), PointClassType::Surface);
        assert_eq!(ivl.end.point_class(), PointClassType::Surface);
        assert_eq!(ivl.start.object(), Some(H::Surface));
    }
}

#[cfg(test)]
pub mod owner_zone_tol_tests {
use crate::methods::*;

    use super::*;
    use crate::geom::assert_array::labels::FACE_TYPE;
    use crate::geom::attribute::ObjectKey;
    use crate::surface::offset_surface::OffsetSurface;
    use crate::topology::{Brep, Face, FaceId};

    fn face_ref(key: u64) -> ObjectRef {
        ObjectRef {
            type_code: FACE_TYPE,
            key: ObjectKey(key),
        }
    }

    fn plane() -> Surface {
        Surface::from(Plane::from_normal(Point3::ZERO, Vec3::Z))
    }

    /// A B-rep with one face of tolerance `tol` holding `surface`.
    fn brep_with(surface: Surface, tol: f64) -> (Brep, FaceId) {
        let mut b = Brep::new();
        let shell = b.add_shell().unwrap();
        let f = b
            .add_face_record(Face {
                surface: Some(surface),
                tolerance: tol,
                ..Face::new(shell)
            })
            .unwrap();
        (b, f)
    }

    fn surface_of(b: &Brep, f: FaceId) -> &Surface {
        b.face(f).unwrap().surface.as_ref().unwrap()
    }

    #[test]
    fn add_face_record_caches_the_face_tolerance() {
        let mut s = plane();
        s.set_owner(Some(face_ref(1)));
        assert!(s.owner_zone_tol_3d().is_none());
        assert!(s.face_zone_tol_3d().unwrap_err().is_unported());
        let (b, f) = brep_with(s, 0.25);
        let s = surface_of(&b, f);
        assert_eq!(s.owner_zone_tol_3d(), Some(0.25));
        assert_eq!(s.face_zone_tol_3d().unwrap(), Some(0.25));
        let k = Kernel::default();
        assert_eq!(
            crate::surface::surface::p1::zone_tol_3d(&k, s).unwrap(),
            0.25
        );
    }

    #[test]
    fn unowned_surface_records_nothing() {
        let (b, f) = brep_with(plane(), 0.25);
        let s = surface_of(&b, f);
        assert_eq!(s.owner_zone_tol_3d(), None);
        assert_eq!(s.face_zone_tol_3d().unwrap(), None);
    }

    #[test]
    fn owner_changes_drop_the_cache() {
        let mut s = plane();
        s.set_owner(Some(face_ref(1)));
        let (mut b, f) = brep_with(s, 0.25);
        let s = b.face_mut(f).unwrap().surface.as_mut().unwrap();
        // the same owner keeps it
        s.set_owner(Some(face_ref(1)));
        assert_eq!(s.owner_zone_tol_3d(), Some(0.25));
        // another face drops it
        s.set_owner(Some(face_ref(2)));
        assert_eq!(s.owner_zone_tol_3d(), None);
        assert!(s.face_zone_tol_3d().unwrap_err().is_unported());
        // and so does no owner, also when the face comes back
        b.sync_face_surface_tolerance(f).unwrap();
        let s = b.face_mut(f).unwrap().surface.as_mut().unwrap();
        assert_eq!(s.owner_zone_tol_3d(), Some(0.25));
        s.set_owner(None);
        assert_eq!(s.owner_zone_tol_3d(), None);
        s.set_owner(Some(face_ref(2)));
        assert_eq!(s.owner_zone_tol_3d(), None);
    }

    #[test]
    fn direct_owner_writes_cannot_leak_the_cache() {
        let mut s = plane();
        s.set_owner(Some(face_ref(1)));
        s.set_owner_zone_tol_3d(Some(0.5));
        *s.owner_mut() = Some(face_ref(2));
        assert_eq!(s.owner_zone_tol_3d(), None);
        *s.owner_mut() = None;
        assert_eq!(s.owner_zone_tol_3d(), None);
    }

    #[test]
    fn evaluation_copy_keeps_and_clone_resets() {
        let mut s = plane();
        s.set_owner(Some(face_ref(1)));
        s.set_owner_zone_tol_3d(Some(0.5));
        let e = s.clone_for_evaluation().unwrap();
        assert_eq!(e.owner_zone_tol_3d(), Some(0.5));
        let c = s.clone();
        assert_eq!(c.owner(), None);
        assert_eq!(c.owner_zone_tol_3d(), None);
        let kept = s.clone_keeping_owner();
        assert_eq!(kept.owner_zone_tol_3d(), Some(0.5));
    }

    #[test]
    fn owned_offset_base_reaches_the_cache() {
        let k = Kernel::default();
        let mut off = Surface::from(OffsetSurface::new(&k, 1.0, plane(), true, 0).unwrap());
        off.set_owner(Some(face_ref(1)));
        let base = |s: &Surface| match s.kind() {
            SurfaceKind::OffsetSurface(o) => o.base_surface().owner_zone_tol_3d(),
            _ => panic!("not an offset"),
        };
        assert_eq!(base(&off), None);
        off.set_owner_zone_tol_3d(Some(0.125));
        assert_eq!(off.owner_zone_tol_3d(), Some(0.125));
        assert_eq!(base(&off), Some(0.125));
        off.set_owner(None);
        assert_eq!(base(&off), None);
    }

    /// The offset paths #307 rewires through the exact snapshot helpers: an owned base
    /// keeps the cached face tolerance in an evaluation copy, and a shared base (the same
    /// object upstream) keeps its own face's tolerance in `OffsetSurface::copy`.
    #[test]
    fn offset_snapshots_keep_the_cache() {
        let k = Kernel::default();
        let base = |s: &Surface| match s.kind() {
            SurfaceKind::OffsetSurface(o) => o.base_surface().owner_zone_tol_3d(),
            _ => panic!("not an offset"),
        };
        let mut owned = Surface::from(OffsetSurface::new(&k, 1.0, plane(), true, 0).unwrap());
        owned.set_owner(Some(face_ref(1)));
        owned.set_owner_zone_tol_3d(Some(0.125));
        let e = owned.clone_for_evaluation().unwrap();
        assert_eq!(e.owner_zone_tol_3d(), Some(0.125));
        assert_eq!(base(&e), Some(0.125));

        let mut shared_base = plane();
        shared_base.set_owner(Some(face_ref(2)));
        shared_base.set_owner_zone_tol_3d(Some(0.75));
        let shared = OffsetSurface::new(&k, 1.0, shared_base, false, 0).unwrap();
        let c = shared.copy(&k).unwrap();
        assert_eq!(c.base_surface().owner_zone_tol_3d(), Some(0.75));
        let e = Surface::from(shared).clone_for_evaluation().unwrap();
        assert_eq!(base(&e), Some(0.75));
    }

    #[test]
    fn face_set_tolerance_updates_the_cache() {
        let mut s = plane();
        s.set_owner(Some(face_ref(1)));
        let (mut b, f) = brep_with(s, 0.25);
        crate::topology::face::p3::set_tolerance(&mut b, f, 0.5, true, false).unwrap();
        assert_eq!(surface_of(&b, f).owner_zone_tol_3d(), Some(0.5));
        // only if larger: unchanged
        crate::topology::face::p3::set_tolerance(&mut b, f, 0.1, true, false).unwrap();
        assert_eq!(surface_of(&b, f).owner_zone_tol_3d(), Some(0.5));
        crate::topology::face::p3::set_tolerance(&mut b, f, 0.1, false, false).unwrap();
        assert_eq!(surface_of(&b, f).owner_zone_tol_3d(), Some(0.1));
    }

    #[test]
    fn rescue_surface_owner_restores_the_cache() {
        let mut s = plane();
        s.set_owner(Some(face_ref(1)));
        s.set_owner_zone_tol_3d(Some(0.5));
        let rescue = crate::topology::face::p2::RescueSurfaceOwner::new(&s);
        s.set_owner(None);
        assert_eq!(s.owner_zone_tol_3d(), None);
        rescue.restore(&mut s);
        assert_eq!(s.owner_zone_tol_3d(), Some(0.5));
    }
}

#[cfg(test)]
pub mod kernel_dispatch_tests {
use crate::methods::*;

    use super::*;
    use crate::curve::iso_curve::IsoCurve;
    use crate::surface::surface::p1::{evaluate_1st_derivatives, CsIntersectEnfo};
    use crate::topology::database_io::{FileType, MAX_READ_NESTING};

    #[test]
    fn analytic_evaluation_keeps_the_callers_context_and_class() {
        let k = &Kernel::default();
        let mut kernel = Kernel::default();
        kernel.tolerances.zone_tol_3d = 0.002;
        for cylinder in [false, true] {
            let cone = if cylinder {
                Cone::create_canonical_cylinder(&kernel, &Axis2Placement::IDENTITY, 2.0).unwrap()
            } else {
                Cone::create_canonical(
                    &kernel,
                    &Axis2Placement::IDENTITY,
                    2.0,
                    4.0,
                    3.0,
                    false,
                    true,
                )
                .unwrap()
            };
            let surface = Surface::from(cone.clone());
            assert_eq!(
                surface.type_code(),
                if cylinder { CYLINDER_TYPE } else { CONE_TYPE }
            );
            let uv = surface.natural_uv_domain_if_built().evaluate(0.25, 0.5);
            let expected = cone.evaluate_point(&kernel, uv).unwrap();
            assert_eq!(surface.evaluate_point(&kernel, uv).unwrap(), expected);
            assert_eq!(surface.copy(k).unwrap().type_code(), surface.type_code());
            assert!(matches!(
                surface.copy(k).unwrap().kind(),
                SurfaceKind::Cone(_)
            ));
            let mut lazy = SurfaceEval::with_uv(&kernel, Some(&surface), uv.x, uv.y);
            assert!(core::ptr::eq(lazy.kernel, core::ptr::from_ref(&kernel)));
            assert_eq!(lazy.pos().unwrap(), expected);
            let curve = Curve::from(Line::from_points(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), 3));
            let callback = CsIntersectEnfo::new(&kernel, &curve, &surface, 1e-12);
            assert!(core::ptr::eq(callback.kernel, core::ptr::from_ref(&kernel)));
            let derivatives =
                evaluate_1st_derivatives(&kernel, &surface, uv, Side::Left, Side::Left).unwrap();
            assert_eq!(derivatives.0, expected);
            let iso = IsoCurve::from_surface(
                &kernel,
                surface.clone(),
                SurfParamType::U,
                uv.x,
                true,
                true,
            )
            .unwrap();
            assert_eq!(
                Curve::from(iso).evaluate_point(&kernel, uv.y).unwrap(),
                expected
            );
            // Part 9 builds the boundaries through the cone's own iso curves.
            assert!(surface
                .create_iso_boundaries(&kernel, SurfParamType::U, 0.0)
                .unwrap()
                .is_some());
            let step = StepSurface::new(surface, true).unwrap();
            let step_uv = Point2::new(90.0, 1.0);
            assert_eq!(
                step.evaluate_point(&kernel, step_uv).unwrap(),
                cone.evaluate_step_point(step_uv).unwrap()
            );
        }
    }

    #[test]
    fn evaluation_and_read_errors_keep_resource_bounds() {
        let kernel = Kernel::default();
        let cone = Cone::create_canonical(
            &kernel,
            &Axis2Placement::IDENTITY,
            2.0,
            4.0,
            3.0,
            false,
            false,
        )
        .unwrap();
        let mut surface = Surface::from(cone);
        assert!(surface
            .evaluate(
                &kernel,
                Point2::new(0.5, 0.5),
                usize::MAX,
                usize::MAX,
                EvaluateFlags::default()
            )
            .is_err());
        // Wrapper constructors refuse to nest past MAX_GEOMETRY_NESTING, so a
        // 70-deep chain cannot be built; the deepest buildable chains still
        // evaluate and copy without overflowing.
        let mut bounded = surface.clone();
        let mut levels = 0;
        loop {
            match CurveBoundedSurface::new(bounded.clone(), Vec::new(), Vec::new(), true) {
                Ok(b) => bounded = Surface::from(b),
                Err(e) => {
                    assert!(matches!(e, SolidError::InvalidInput { .. }));
                    break;
                }
            }
            levels += 1;
            assert!(levels <= MAX_GEOMETRY_NESTING);
        }
        let _ = bounded.evaluate_simple(
            &kernel,
            Point2::new(0.5, 0.5),
            0,
            0,
            EvaluateFlags::default(),
        );
        let mut levels = 0;
        loop {
            match StepSurface::new(surface.clone(), true) {
                Ok(s) => surface = Surface::from(s),
                Err(e) => {
                    assert!(matches!(e, SolidError::InvalidInput { .. }));
                    break;
                }
            }
            levels += 1;
            assert!(levels <= MAX_GEOMETRY_NESTING);
        }
        let _ = surface.evaluate_point(&kernel, Point2::new(0.5, 0.5));
        let _ = surface.evaluate_step_point(&kernel, Point2::new(0.5, 0.5));
        let _ = surface.copy(&kernel);
        let _ = surface.copy_and_add_analytics(&kernel);
        let mut reader = DatabaseReader::new();
        reader.open_for_read(b"2\n0\n0\n".to_vec(), FileType::Ascii);
        for _ in 0..128 {
            assert!(Surface::read_from_db(&kernel, CONE_TYPE, &mut reader, 30).is_err());
        }
        for _ in 0..MAX_READ_NESTING {
            reader.enter_nested("test").unwrap();
        }
        assert!(reader.enter_nested("test").is_err());
        for _ in 0..MAX_READ_NESTING {
            reader.leave_nested();
        }
    }
}

#[cfg(test)]
pub mod issue_892_tests {
}

#[cfg(test)]
pub mod made_kind_tests {
use crate::methods::*;

    use super::*;
    use crate::math::{Point3, Vec3};
    use crate::surface::torus::TorusOptions;

    /// A torus without NURB (the constructor makes none), inside out so that the made
    /// kind must keep the flag the copy constructor resets.
    fn lazy_torus(k: &Kernel) -> Surface {
        let mut t = Torus::new(
            k,
            Point3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Extent2d::from_bounds(0.0, 0.0, 270.0, 180.0),
            5.0,
            1.0,
            TorusOptions {
                swap_uv: false,
                inside_out: false,
                circle_nurb: None,
            },
        )
        .unwrap();
        t.inside_out = true;
        Surface::from(t)
    }

    fn torus_of(s: &Surface) -> &Torus {
        let SurfaceKind::Torus(t) = s.kind() else {
            panic!("a torus");
        };
        t
    }

    #[test]
    fn a_const_query_keeps_the_made_kind_on_the_surface() {
        let k = Kernel::default();
        let s = lazy_torus(&k);
        assert!(torus_of(&s).base().base().gw_nurb().is_none());
        let eval_copy = s.clone_for_evaluation().unwrap();

        // GetNaturalUVDomain makes the NURB (GetOrCreateGwNurbPointer) and keeps it
        let domain = s.natural_uv_domain_with_nurb(&k).unwrap();
        assert!(s.has_made_nurb());
        let made = torus_of(&s);
        assert!(
            made.base().base().gw_nurb().is_some(),
            "kind() sees the NURB"
        );
        assert!(
            made.base().have_polar_conversion(),
            "and the rebuilt converter"
        );
        assert!(made.inside_out, "the made kind is an exact copy");
        assert_eq!(s.natural_uv_domain_if_built(), domain);

        // the made object is the one an in-place MakeNurb gives
        let mut in_place = lazy_torus(&k);
        let SurfaceKind::Torus(t) = in_place.kind_mut() else {
            panic!("a torus");
        };
        t.make_nurb(&k).unwrap();
        assert!(
            s.approx_eq(&k, &in_place).unwrap(),
            "operator== sees the NURB"
        );
        assert_eq!(in_place.natural_uv_domain_if_built(), domain);

        // the evaluation copy taken before stands for the same object
        assert!(eval_copy.shares_made_kind_with(&s));
        assert!(torus_of(&eval_copy).base().base().gw_nurb().is_some());

        // the copy constructor copies the made object
        let copy = s.clone();
        assert!(!copy.shares_made_kind_with(&s));
        assert!(torus_of(&copy).base().base().gw_nurb().is_some());
    }

    #[test]
    fn an_edit_detaches_the_made_kind_from_evaluation_copies() {
        let k = Kernel::default();
        let s = lazy_torus(&k);
        let mut edited = s.clone_for_evaluation().unwrap();
        s.kind_with_nurb(&k).unwrap();
        assert!(edited.shares_made_kind_with(&s));

        // the edit applies to the made object (it keeps its NURB) on a cell of its own
        let SurfaceKind::Torus(t) = edited.kind_mut() else {
            panic!("a torus");
        };
        assert!(t.base().base().gw_nurb().is_some());
        t.inside_out = false;
        assert!(!edited.shares_made_kind_with(&s));
        assert!(!edited.has_made_nurb());
        assert!(torus_of(&s).inside_out, "the original is untouched");
        assert!(s.has_made_nurb());
    }

    #[test]
    fn copy_makes_the_source_nurb_first() {
        let k = Kernel::default();
        let s = lazy_torus(&k);
        let copy = s.copy(&k).unwrap();
        assert!(s.has_made_nurb(), "the source keeps the NURB the copy made");
        assert!(torus_of(&copy).base().base().gw_nurb().is_some());
    }
}

#[cfg(test)]
pub mod swap_definition_tests {
use crate::methods::*;

    use super::*;
    use crate::geom::axis2_placement::Axis2Placement;
    use crate::math::{Point3, Vec3};
    use crate::nurbs::b_spline_surface::p1::CanonicalSurfaceData;
    use crate::surface::torus::TorusOptions;

    /// `b`'s net with every control point moved onto its surface's axis (z through the
    /// origin), weights and knots kept: every sweep iso circle of the net is degenerate.
    fn collapse_onto_axis(b: &mut BSplineSurface) {
        let c = b.canonical().unwrap();
        let points: Vec<Point3> = c
            .control_points
            .iter()
            .map(|p| Point3::new(0.0, 0.0, p.z))
            .collect();
        b.set_canonical(&CanonicalSurfaceData {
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

    /// WR-701: a swap keeps the surface as it was made, swapped: a torus made inside out
    /// (its generating circle inside out) is still inside out after the swap, which is made
    /// on a copy and taken back, and its generator still agrees with it (`SmSurfOfRevolution`
    /// Test #11).
    #[test]
    fn a_swap_keeps_an_inside_out_torus_inside_out() {
        let k = Kernel::default();
        let frame = Axis2Placement::default();
        let opts = TorusOptions {
            inside_out: true,
            ..TorusOptions::default()
        };
        let torus = Torus::create_canonical(&k, &frame, 4.0, 1.5, opts, None).unwrap();
        assert!(torus.inside_out, "made inside out");
        let mut s = Surface::from(torus);
        s.swap_uv(&k).unwrap();
        let SurfaceKind::Torus(t) = s.kind() else {
            panic!("a torus");
        };
        assert!(t.inside_out, "the swap dropped the torus's inside-out mark");
        let generator = t.base().gen_curve().unwrap();
        assert!(
            generator.inside_out_bit(),
            "the swap turned the generator over"
        );
        assert!(t.base().swap_uv());
    }

    /// WR-701: a swap whose polar converter cannot be made on the transposed net (every sweep
    /// iso circle degenerate) fails with nothing swapped and nothing notified: the cone,
    /// sphere, torus and surface of revolution are bit for bit as they were.
    #[test]
    fn a_swap_the_polar_converter_refuses_leaves_the_surface_as_it_was() {
        let k = Kernel::default();
        let frame = Axis2Placement::default();
        let mut cone = Cone::new_cylinder_bounded(
            Point3::ZERO,
            Vec3::X,
            Vec3::Y,
            2.0,
            0.0,
            360.0,
            3.0,
            false,
            false,
            false,
        );
        cone.make_nurb(&k).unwrap();
        collapse_onto_axis(cone.base_mut());
        let mut sphere = Sphere::create_canonical(&k, &frame, 2.0).unwrap();
        collapse_onto_axis(sphere.base.base_mut());
        let mut torus =
            Torus::create_canonical(&k, &frame, 4.0, 1.5, TorusOptions::default(), None).unwrap();
        collapse_onto_axis(torus.base.base_mut());
        let line = crate::primitive::api_curves::create_line_segment(
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 3.0),
        )
        .unwrap();
        let mut revolution =
            SurfOfRevolution::create_canonical(&k, Curve::from(line), Point3::ZERO, Vec3::Z, false)
                .unwrap();
        collapse_onto_axis(revolution.base_mut());
        for (what, mut s) in [
            ("cone", Surface::from(cone)),
            ("sphere", Surface::from(sphere)),
            ("torus", Surface::from(torus)),
            ("surface of revolution", Surface::from(revolution)),
        ] {
            let before = format!("{s:?}");
            let mut events = 0;
            let r = s.swap_uv_notifying(&k, &mut |_, _, _| {
                events += 1;
                Ok(())
            });
            assert!(
                r.is_err(),
                "{what}: the converter accepts the collapsed net"
            );
            assert_eq!(events, 0, "{what}: notified a swap that failed");
            assert_eq!(format!("{s:?}"), before, "{what}: changed by a failed swap");
        }
    }
}

#[cfg(test)]
pub mod order_dependence_tests {
use crate::methods::*;

    use super::*;
    use crate::curve::curve::CurveKind;
    use crate::math::det;
    use crate::nurbs::crv_basic::Curve as NurbCurve;
    use crate::nurbs::math::{gamma, CPoint};
    use crate::surface::torus::TorusOptions;

    fn frame(z: f64) -> Axis2Placement {
        Axis2Placement::new(Point3::new(0.0, 0.0, z), Vec3::X, Vec3::Y)
    }

    fn sphere(k: &Kernel, radius: f64) -> Surface {
        Surface::from(Sphere::create_canonical(k, &frame(0.0), radius).unwrap())
    }

    /// The torus about the z axis through the origin, major radius 10, minor radius 3.
    fn torus(k: &Kernel) -> Surface {
        let t = Torus::create_canonical(k, &frame(0.0), 10.0, 3.0, TorusOptions::default(), None)
            .unwrap();
        assert!(t.base().planar_generator);
        Surface::from(t)
    }

    /// The cylinder of `radius` about the z axis from z = -20 to 20.
    fn cylinder(k: &Kernel, radius: f64) -> Surface {
        let mut c = Cone::new_cylinder_bounded(
            Point3::new(0.0, 0.0, -20.0),
            Vec3::X,
            Vec3::Y,
            radius,
            0.0,
            360.0,
            40.0,
            false,
            false,
            false,
        );
        c.make_nurb(k).unwrap();
        let s = Surface::from(c);
        assert_eq!(s.type_code(), CYLINDER_TYPE);
        s
    }

    /// The cone about the z axis whose radius is `10 + z`, from z = -5 to 5.
    fn cone(k: &Kernel) -> Surface {
        let mut c = Cone::new_bounded(
            Point3::new(0.0, 0.0, -5.0),
            Vec3::X,
            Vec3::Y,
            5.0,
            15.0,
            0.0,
            360.0,
            10.0,
            false,
            false,
            false,
        );
        c.make_nurb(k).unwrap();
        let s = Surface::from(c);
        assert_eq!(s.type_code(), CONE_TYPE);
        s
    }

    /// The surface of revolution of the line x = `x` from z = -5 to 5 about the z axis.
    fn revolved_line(k: &Kernel, x: f64) -> Surface {
        let line = NurbCurve::new(
            vec![
                CPoint::new(x, 0.0, -5.0, 1.0),
                CPoint::new(x, 0.0, 5.0, 1.0),
            ],
            1,
            vec![0.0, 0.0, 1.0, 1.0],
        )
        .unwrap();
        let mut r = SurfOfRevolution::new(
            k,
            Curve::from(BSplineCurve::from_nurb(line, 1, false)),
            Point3::ZERO,
            Vec3::X,
            Vec3::Y,
            Extent2d::from_bounds(0.0, 0.0, 360.0, 1.0),
            false,
        )
        .unwrap();
        assert!(r.planar_generator());
        r.make_nurb(k).unwrap();
        Surface::from(r)
    }

    #[test]
    fn ssi_derivative_order_bitwise_equality() {
        use crate::surface::offset_surface::OffsetSurface;
        let k = Kernel::default();
        let plane = Surface::from(Plane::from_normal(Point3::ZERO, Vec3::Z));
        let offset = Surface::from(OffsetSurface::new(&k, 0.25, sphere(&k, 2.0), true, 0).unwrap());
        let ball_sphere = sphere(&k, 2.0);
        let SurfaceKind::Sphere(ball_sphere) = ball_sphere.kind() else {
            panic!("sphere fixture");
        };
        let ball = BallPatch::create(ball_sphere.base().base(), Point3::ZERO, 2.0).unwrap();
        let surfaces = [
            ("ball patch", Surface::from(ball)),
            ("plane", plane),
            ("cylinder", cylinder(&k, 2.0)),
            ("cone", cone(&k)),
            ("sphere", sphere(&k, 2.0)),
            ("torus", torus(&k)),
            ("revolution", revolved_line(&k, 2.0)),
            (
                "curve bounded",
                Surface::from(
                    CurveBoundedSurface::new(sphere(&k, 2.0), Vec::new(), Vec::new(), true)
                        .unwrap(),
                ),
            ),
            (
                "STEP",
                Surface::from(StepSurface::new(sphere(&k, 2.0), true).unwrap()),
            ),
            (
                "extrusion",
                Surface::from(
                    SurfOfExtrusion::create_canonical(
                        &k,
                        Curve::from(
                            crate::primitive::api_curves::create_line_segment(
                                Point3::ZERO,
                                Point3::new(2.0, 0.0, 0.0),
                            )
                            .unwrap(),
                        ),
                        Vec3::Z,
                    )
                    .unwrap(),
                ),
            ),
            ("offset", offset),
        ];
        for (kind, surface) in surfaces {
            let domain = surface.natural_uv_domain_with_nurb(&k).unwrap();
            for u in [0.0, 0.25, 0.37, 0.5, 0.75, 1.0] {
                for v in [0.0, 0.25, 0.61, 0.75, 1.0] {
                    let uv = domain.evaluate(u, v);
                    for side in [Side::Left, Side::Right] {
                        let flags = EvaluateFlags {
                            u_side: side,
                            v_side: side,
                            only_upper_half: true,
                            non_zero_tangents: true,
                        };
                        let first = surface.evaluate(&k, uv, 1, 1, flags).unwrap();
                        let second = surface.evaluate(&k, uv, 2, 2, flags).unwrap();
                        for (i, j) in [(0, 0), (1, 0), (0, 1)] {
                            let a = first[i][j];
                            let b = second[i][j];
                            assert_eq!(
                                [a.x.to_bits(), a.y.to_bits(), a.z.to_bits()],
                                [b.x.to_bits(), b.y.to_bits(), b.z.to_bits()],
                                "kind={kind}, uv={uv:?}, side={side:?}, entry=({i},{j})"
                            );
                        }
                    }
                }
            }
        }
    }

    /// The curves' points at nine parameters each, to compare two results bit for bit.
    fn points(k: &Kernel, out: &SurfaceIntersection) -> Vec<Vec<Point3>> {
        out.curves_3d
            .iter()
            .map(|c| {
                let ivl = c.natural_interval();
                (0..9)
                    .map(|i| {
                        let t = ivl.min() + (ivl.max() - ivl.min()) * f64::from(i) / 8.0;
                        c.evaluate_point(k, t).unwrap()
                    })
                    .collect()
            })
            .collect()
    }

    /// What is wrong with the intersection of `a` and `b` in either order, against circles
    /// about the z axis, one at each `(z, rho)` of `want` (from the closed form): each a
    /// whole analytic circle (the special case ran, not the general intersector, whose
    /// curves are traced B-splines) crossing the surfaces, the same bit for bit in both
    /// orders.
    fn circle_failures(
        k: &Kernel,
        what: &str,
        a: &Surface,
        b: &Surface,
        want: &[(f64, f64)],
    ) -> Vec<String> {
        typed_circle_failures(k, what, a, b, want, TsectCurveType::Crossing)
    }

    /// [`circle_failures`] with each circle of type `ty`.
    fn typed_circle_failures(
        k: &Kernel,
        what: &str,
        a: &Surface,
        b: &Surface,
        want: &[(f64, f64)],
        ty: TsectCurveType,
    ) -> Vec<String> {
        let mut failures = Vec::new();
        let (da, db) = (
            a.natural_uv_domain_with_nurb(k).unwrap(),
            b.natural_uv_domain_with_nurb(k).unwrap(),
        );
        let ab = a
            .global_surface_intersect(k, &da, b, &db, [false; 2], None, None)
            .unwrap();
        let ba = b
            .global_surface_intersect(k, &db, a, &da, [false; 2], None, None)
            .unwrap();
        // A loose bound, not a derived one: the hand values and the circles' centres, radii
        // and rational evaluation are each some dozens of rounded operations on coordinates
        // below 20 (the largest measured distance is 3.6e-15).
        let bound = gamma(32) * 20.0;
        for (order, out) in [("first", &ab), ("second", &ba)] {
            let kinds: Vec<_> = out
                .curves_3d
                .iter()
                .map(|c| matches!(c.kind(), CurveKind::Ellipse(_)))
                .collect();
            if kinds != vec![true; want.len()] {
                failures.push(format!("{what}, {order} order: analytic circles {kinds:?}"));
                continue;
            }
            if out.curve_types != vec![ty; want.len()] {
                failures.push(format!("{what}, {order} order: {:?}", out.curve_types));
            }
            let mut curves = points(k, out);
            curves.sort_by(|x, y| x[0].z.total_cmp(&y[0].z));
            for (curve, &(z, rho)) in curves.iter().zip(want) {
                // on the circle: each point's height and distance from the axis
                let off = curve
                    .iter()
                    .map(|p| (p.z - z).abs().max((det::hypot(p.x, p.y) - rho).abs()))
                    .fold(0.0f64, f64::max);
                eprintln!("{what}, {order} order: circle at z {z}, rho {rho}: off {off:e}");
                // the whole circle: closed, and no half turn between two of its points
                let (first, last) = (curve[0], curve[curve.len() - 1]);
                let mut angles: Vec<f64> = curve.iter().map(|p| det::atan2(p.y, p.x)).collect();
                angles.sort_by(f64::total_cmp);
                let gap = angles.windows(2).map(|w| w[1] - w[0]).fold(
                    angles[0] + 2.0 * core::f64::consts::PI - angles[angles.len() - 1],
                    f64::max,
                );
                if off > bound || first.distance(last) > bound || gap >= core::f64::consts::PI {
                    failures.push(format!(
                        "{what}, {order} order: circle at z {z}, rho {rho}: {off:e} off it,                          ends {:e} apart, largest angle gap {gap}",
                        first.distance(last)
                    ));
                }
            }
        }
        // the same special case in either order: the same curves bit for bit (the UV curves
        // of these cases are all `None`, so their swap is not seen here)
        if points(k, &ab) != points(k, &ba)
            || ab.curve_types != ba.curve_types
            || ab.deviations != ba.deviations
        {
            failures.push(format!("{what}: the two orders differ"));
        }
        failures
    }

    /// A sphere or torus meets a cylinder, a cone, a sphere or a surface of revolution
    /// about its own axis in the same exact circles whichever surface comes first.
    #[test]
    fn coaxial_sphere_and_torus_pairs_take_their_closed_form_in_either_order() {
        let k = Kernel::default();
        let mut failures = Vec::new();
        // sphere x² + y² + z² = 25 and cylinder rho = 3: z = ±4
        failures.extend(circle_failures(
            &k,
            "sphere/cylinder",
            &sphere(&k, 5.0),
            &cylinder(&k, 3.0),
            &[(-4.0, 3.0), (4.0, 3.0)],
        ));
        // the torus (rho - 10)² + z² = 9 and rho = 12: z = ±√5
        let s5 = 5.0f64.sqrt();
        failures.extend(circle_failures(
            &k,
            "torus/cylinder",
            &torus(&k),
            &cylinder(&k, 12.0),
            &[(-s5, 12.0), (s5, 12.0)],
        ));
        failures.extend(circle_failures(
            &k,
            "torus/revolved line",
            &torus(&k),
            &revolved_line(&k, 12.0),
            &[(-s5, 12.0), (s5, 12.0)],
        ));
        // and rho = 10 + z: 2z² = 9
        let h = 3.0 / 2.0f64.sqrt();
        failures.extend(circle_failures(
            &k,
            "torus/cone",
            &torus(&k),
            &cone(&k),
            &[(-h, 10.0 - h), (h, 10.0 + h)],
        ));
        // and rho² + z² = 100: 20 rho - 100 = 91
        let rho: f64 = 191.0 / 20.0;
        let z = (100.0 - rho * rho).sqrt();
        failures.extend(circle_failures(
            &k,
            "torus/sphere",
            &torus(&k),
            &sphere(&k, 10.0),
            &[(-z, rho), (z, rho)],
        ));
        assert!(failures.is_empty(), "{failures:#?}");
    }

    /// A sphere and a cylinder of its radius about one axis touch along the sphere's
    /// equator, and the torus touches the cylinders rho = 13 and rho = 7 and the revolved
    /// line x = 13 along its outer and inner equators: each pair meets in one circle at
    /// z = 0, typed `Tangent`, the same in either order.
    #[test]
    fn coaxial_tangent_pairs_give_one_tangent_circle_in_either_order() {
        let k = Kernel::default();
        let mut failures = Vec::new();
        // x² + y² + z² = 25 and rho = 5: z² = 0
        failures.extend(typed_circle_failures(
            &k,
            "sphere/cylinder of its radius",
            &sphere(&k, 5.0),
            &cylinder(&k, 5.0),
            &[(0.0, 5.0)],
            TsectCurveType::Tangent,
        ));
        // (rho - 10)² + z² = 9 and rho = 10 ± 3: z² = 0
        for (what, other, rho) in [
            ("torus/cylinder outside", cylinder(&k, 13.0), 13.0),
            ("torus/cylinder inside", cylinder(&k, 7.0), 7.0),
            ("torus/revolved line outside", revolved_line(&k, 13.0), 13.0),
        ] {
            failures.extend(typed_circle_failures(
                &k,
                what,
                &torus(&k),
                &other,
                &[(0.0, rho)],
                TsectCurveType::Tangent,
            ));
        }
        assert!(failures.is_empty(), "{failures:#?}");
    }

    /// A cylinder of radius a = 2.655 about the line through the centre of the sphere of
    /// radius R = 52.5 at polar angle 0.25 in the sphere's seam plane (y = 0) meets the
    /// sphere in one whole circle, which crosses the seam's half plane (x > 0) at polar angles
    /// 0.25 ± α, sin α = a / R. The circle starts at one of those two points in either order,
    /// though the cylinder's own circles start off the seam (its x axis is the y axis): a
    /// start off the seam left a vertex of its own on a face's rim (a sphere patch thickened
    /// across its seam, SolidCraft's `thicken_a_sphere_patch_across_its_faces_seam`).
    #[test]
    fn a_whole_circle_on_a_sphere_starts_on_its_seam() {
        let k = Kernel::default();
        let (r, a, polar) = (52.5f64, 2.655f64, 0.25f64);
        let dir = Vec3::new(det::sin(polar), 0.0, det::cos(polar));
        let mut c = Cone::new_cylinder_bounded(
            Point3::ZERO + dir * (r - 20.0),
            Vec3::Y,
            dir.cross(Vec3::Y),
            a,
            0.0,
            360.0,
            40.0,
            false,
            false,
            false,
        );
        c.make_nurb(&k).unwrap();
        let tube = Surface::from(c);
        assert_eq!(tube.type_code(), CYLINDER_TYPE);
        let ball = sphere(&k, r);
        let alpha = det::asin(a / r);
        let seam_points = [polar - alpha, polar + alpha]
            .map(|p| Point3::new(r * det::sin(p), 0.0, r * det::cos(p)));
        // A loose bound, not a derived one: the hand points and the circle's frame are some
        // dozens of rounded operations on coordinates below 60 (measured: 1.3e-13).
        let bound = gamma(64) * 60.0;
        let (db, dt) = (
            ball.natural_uv_domain_with_nurb(&k).unwrap(),
            tube.natural_uv_domain_with_nurb(&k).unwrap(),
        );
        let mut failures = Vec::new();
        for (order, out) in [
            (
                "sphere first",
                ball.global_surface_intersect(&k, &db, &tube, &dt, [false; 2], None, None),
            ),
            (
                "cylinder first",
                tube.global_surface_intersect(&k, &dt, &ball, &db, [false; 2], None, None),
            ),
        ] {
            let out = out.unwrap();
            let [curve] = out.curves_3d.as_slice() else {
                failures.push(format!("{order}: {} curves", out.curves_3d.len()));
                continue;
            };
            assert!(matches!(curve.kind(), CurveKind::Ellipse(_)), "{order}");
            let ivl = curve.natural_interval();
            let (start, end) = (
                curve.evaluate_point(&k, ivl.min()).unwrap(),
                curve.evaluate_point(&k, ivl.max()).unwrap(),
            );
            let off = seam_points
                .iter()
                .map(|p| p.distance(start))
                .fold(f64::INFINITY, f64::min);
            eprintln!("{order}: start {start:?}, {off:e} from the nearer seam point");
            if off > bound || start.distance(end) > bound {
                failures.push(format!(
                    "{order}: starts at {start:?}, {off:e} from the seam points {seam_points:?}"
                ));
            }
        }
        assert!(failures.is_empty(), "{failures:#?}");
    }

    /// `join_touching_loops` before its starts were memoized and its loops boxed: every pair
    /// of loops compares every pair of starts, each evaluated again.
    #[allow(clippy::too_many_arguments)]
    fn join_touching_loops_reference(
        k: &Kernel,
        curves: &[Curve],
        ordered: &mut Vec<usize>,
        loop_counts: &mut Vec<usize>,
        orients: &mut Vec<OrientType>,
        outer_loop_counts: &mut Vec<usize>,
        tol_3d: f64,
    ) -> Result<()> {
        let mut sets: Vec<Vec<Vec<(usize, OrientType)>>> = Vec::new();
        let (mut curve, mut lp) = (0usize, 0usize);
        for &loops in outer_loop_counts.iter() {
            let mut set = Vec::new();
            for _ in 0..loops {
                let count = loop_counts[lp];
                lp += 1;
                let mut members = Vec::new();
                for _ in 0..count {
                    members.push((ordered[curve], orients[curve]));
                    curve += 1;
                }
                set.push(members);
            }
            sets.push(set);
        }
        let start = |(index, orient): (usize, OrientType)| -> Result<Point3> {
            let c = &curves[index];
            let ivl = c.natural_interval();
            let t = if orient == OrientType::Same {
                ivl.min()
            } else {
                ivl.max()
            };
            c.evaluate_point(k, t)
        };
        let mut joined = false;
        for set in &mut sets {
            let mut found = true;
            while found {
                found = false;
                let mut join = None;
                'search: for (aa, loop_a) in set.iter().enumerate() {
                    for (bb, loop_b) in set.iter().enumerate().skip(aa + 1) {
                        for (ia, &curve_a) in loop_a.iter().enumerate() {
                            let a = start(curve_a)?;
                            for (ib, &curve_b) in loop_b.iter().enumerate() {
                                if a.distance(start(curve_b)?) >= tol_3d {
                                    continue;
                                }
                                join = Some((aa, bb, ia, ib));
                                break 'search;
                            }
                        }
                    }
                }
                if let Some((aa, bb, ia, ib)) = join {
                    let loop_b = set.remove(bb);
                    let loop_a = &mut set[aa];
                    let rest = loop_a.split_off(ia);
                    loop_a.extend(loop_b.iter().skip(ib).copied());
                    loop_a.extend(loop_b.iter().take(ib).copied());
                    loop_a.extend(rest);
                    found = true;
                    joined = true;
                }
            }
        }
        if !joined {
            return Ok(());
        }
        ordered.clear();
        orients.clear();
        loop_counts.clear();
        outer_loop_counts.clear();
        for set in &sets {
            outer_loop_counts.push(set.len());
            for members in set {
                loop_counts.push(members.len());
                for &(index, orient) in members {
                    ordered.push(index);
                    orients.push(orient);
                }
            }
        }
        Ok(())
    }

    /// The memoized, boxed `join_touching_loops` joins exactly the loops (in the same order,
    /// with the same outputs) its plain pairwise search joined: on a grid of separate square
    /// holes (no join; the boxes pass most pairs over), on holes touching the outer loop or
    /// each other at a corner (one or several joins, chained), on starts that are not
    /// finite, and at tolerances where nothing may be passed over.
    #[test]
    fn join_touching_loops_matches_the_pairwise_search() {
        type Case = (Vec<Curve>, Vec<Vec<Vec<(usize, OrientType)>>>);
        let k = Kernel::default();
        let line = |a: (f64, f64), b: (f64, f64)| {
            Curve::from(
                crate::primitive::api_curves::create_line_segment(
                    Point3::new(a.0, a.1, 0.0),
                    Point3::new(b.0, b.1, 0.0),
                )
                .unwrap(),
            )
        };
        // a square loop's curves, counter-clockwise or clockwise (the orientations of a
        // clockwise loop run every curve backwards)
        let square = |curves: &mut Vec<Curve>, x: f64, y: f64, w: f64, cw: bool| {
            let c = [(x, y), (x + w, y), (x + w, y + w), (x, y + w), (x, y)];
            let mut members = Vec::new();
            for s in c.windows(2) {
                members.push((
                    curves.len(),
                    if cw {
                        OrientType::Opposite
                    } else {
                        OrientType::Same
                    },
                ));
                curves.push(line(s[0], s[1]));
            }
            if cw {
                members.reverse();
            }
            members
        };
        let mut cases: Vec<(&str, Case)> = Vec::new();
        // 1. an outer square with a 12 x 12 grid of separate holes, and a second set
        {
            let mut curves = Vec::new();
            let mut set = vec![square(&mut curves, 0.0, 0.0, 100.0, false)];
            for i in 0..12 {
                for j in 0..12 {
                    let (x, y) = (5.0 + 7.5 * f64::from(i), 5.0 + 7.5 * f64::from(j));
                    set.push(square(&mut curves, x, y, 3.0, true));
                }
            }
            let other = vec![
                square(&mut curves, 200.0, 0.0, 10.0, false),
                square(&mut curves, 202.0, 2.0, 2.0, true),
            ];
            cases.push(("grid", (curves, vec![set, other])));
        }
        // 2. holes touching the outer loop and each other at corners (chained joins)
        {
            let mut curves = Vec::new();
            let mut set = vec![square(&mut curves, 0.0, 0.0, 30.0, false)];
            set.push(square(&mut curves, 0.0, 0.0, 5.0, true)); // touches the outer loop
            set.push(square(&mut curves, 20.0, 20.0, 5.0, true));
            set.push(square(&mut curves, 25.0, 25.0, 5.0, true)); // touches the one before
            set.push(square(&mut curves, 10.0, 10.0, 2.0, true));
            for i in 0..40 {
                set.push(square(
                    &mut curves,
                    12.0 + 0.3 * f64::from(i),
                    2.0,
                    0.1,
                    true,
                ));
            }
            cases.push(("touching", (curves, vec![set])));
        }
        // 3. a hole whose curve does not evaluate to a finite start (when such a line can be
        //    made at all)
        let nan_line = |a: (f64, f64), b: (f64, f64)| {
            crate::primitive::api_curves::create_line_segment(
                Point3::new(a.0, a.1, 0.0),
                Point3::new(b.0, b.1, 0.0),
            )
            .ok()
            .map(Curve::from)
        };
        if let (Some(c0), Some(c1)) = (
            nan_line((f64::NAN, 1.0), (2.0, 2.0)),
            nan_line((2.0, 2.0), (f64::NAN, 1.0)),
        ) {
            let mut curves = Vec::new();
            let mut set = vec![square(&mut curves, 0.0, 0.0, 10.0, false)];
            let i = curves.len();
            curves.push(c0);
            curves.push(c1);
            set.push(vec![(i, OrientType::Same), (i + 1, OrientType::Same)]);
            set.push(square(&mut curves, 4.0, 4.0, 1.0, true));
            cases.push(("not finite", (curves, vec![set])));
        }
        for (name, (curves, sets)) in &cases {
            for tol in [1e-6, 1e-3, 0.5, 0.0, -1.0, 1e-200, f64::NAN, f64::INFINITY] {
                let mut outer: Vec<usize> = sets.iter().map(Vec::len).collect();
                let mut counts: Vec<usize> = sets.iter().flatten().map(Vec::len).collect();
                let mut ordered: Vec<usize> =
                    sets.iter().flatten().flatten().map(|m| m.0).collect();
                let mut orients: Vec<OrientType> =
                    sets.iter().flatten().flatten().map(|m| m.1).collect();
                let (mut o2, mut c2, mut d2, mut r2) = (
                    outer.clone(),
                    counts.clone(),
                    ordered.clone(),
                    orients.clone(),
                );
                let got = join_touching_loops(
                    &k,
                    curves,
                    &mut ordered,
                    &mut counts,
                    &mut orients,
                    &mut outer,
                    tol,
                );
                let want = join_touching_loops_reference(
                    &k, curves, &mut d2, &mut c2, &mut r2, &mut o2, tol,
                );
                assert_eq!(got.is_ok(), want.is_ok(), "{name} tol={tol}");
                assert_eq!(
                    (&ordered, &counts, &orients, &outer),
                    (&d2, &c2, &r2, &o2),
                    "{name} tol={tol}"
                );
            }
        }
        // the touching case does join (the test is not vacuous)
        let (curves, sets) = &cases[1].1;
        let mut outer: Vec<usize> = sets.iter().map(Vec::len).collect();
        let mut counts: Vec<usize> = sets.iter().flatten().map(Vec::len).collect();
        let mut ordered: Vec<usize> = sets.iter().flatten().flatten().map(|m| m.0).collect();
        let mut orients: Vec<OrientType> = sets.iter().flatten().flatten().map(|m| m.1).collect();
        join_touching_loops(
            &k,
            curves,
            &mut ordered,
            &mut counts,
            &mut orients,
            &mut outer,
            1e-6,
        )
        .unwrap();
        assert!(outer[0] < sets[0].len(), "{outer:?}");
    }

    #[test]
    fn first_and_second_partials_fast_match_evaluate_bit_for_bit() {
        use crate::surface::surface::p1::{evaluate_1st_derivatives, evaluate_2nd_derivatives};
        use crate::surface::torus::TorusOptions;

        let k = Kernel::default();
        let frame = Axis2Placement::default();
        let plane = Surface::from(Plane::from_normal(Point3::ZERO, Vec3::Z));
        let sphere = Surface::from(Sphere::create_canonical(&k, &frame, 2.0).unwrap());
        let torus = Surface::from(
            Torus::create_canonical(&k, &frame, 4.0, 1.5, TorusOptions::default(), None).unwrap(),
        );
        let line = Curve::from(
            Line::create_line_segment(
                3,
                Point3::new(2.0, 0.0, 0.0),
                Point3::new(3.0, 0.0, 4.0),
                None,
            )
            .unwrap(),
        );
        let rev = Surface::from(
            SurfOfRevolution::create_canonical(&k, line, Point3::ZERO, Vec3::Z, false).unwrap(),
        );
        let bspline = match torus.kind() {
            SurfaceKind::Torus(t) => Surface::from(t.base().base().clone()),
            _ => panic!("torus kind"),
        };
        let surfaces = [
            ("plane", plane),
            ("sphere", sphere),
            ("torus", torus),
            ("rev", rev),
            ("bspline", bspline),
        ];
        for (name, s) in &surfaces {
            let dom = s.natural_uv_domain_with_nurb(&k).unwrap();
            for &fu in &[0.1, 0.37, 0.72] {
                for &fv in &[0.15, 0.48, 0.83] {
                    let uv = dom.evaluate(fu, fv);
                    let f1 = EvaluateFlags {
                        u_side: Side::Left,
                        v_side: Side::Right,
                        only_upper_half: true,
                        non_zero_tangents: true,
                    };
                    let e1 = s.evaluate(&k, uv, 1, 1, f1).unwrap();
                    let (p, du, dv) =
                        evaluate_1st_derivatives(&k, s, uv, Side::Left, Side::Right).unwrap();
                    for (got, exp) in [(p, e1[0][0]), (du, e1[1][0]), (dv, e1[0][1])] {
                        assert_eq!(
                            [got.x.to_bits(), got.y.to_bits(), got.z.to_bits()],
                            [exp.x.to_bits(), exp.y.to_bits(), exp.z.to_bits()],
                            "{name} 1st mismatch at ({fu},{fv})"
                        );
                    }
                    let e2 = s.evaluate(&k, uv, 2, 2, f1).unwrap();
                    let d2 = evaluate_2nd_derivatives(&k, s, uv, Side::Left, Side::Right).unwrap();
                    for (got, exp) in [
                        (d2.point, e2[0][0]),
                        (d2.du, e2[1][0]),
                        (d2.dv, e2[0][1]),
                        (d2.duv, e2[1][1]),
                        (d2.duu, e2[2][0]),
                        (d2.dvv, e2[0][2]),
                    ] {
                        assert_eq!(
                            [got.x.to_bits(), got.y.to_bits(), got.z.to_bits()],
                            [exp.x.to_bits(), exp.y.to_bits(), exp.z.to_bits()],
                            "{name} 2nd mismatch at ({fu},{fv})"
                        );
                    }
                }
            }
        }
    }

    #[test]
    #[ignore = "timing; run with --release -- --ignored --nocapture"]
    fn bench_surface_eval_1st_2nd_stack_vs_vec() {
        use crate::surface::surface::p1::{evaluate_1st_derivatives, evaluate_2nd_derivatives};
        use crate::surface::torus::TorusOptions;

        let k = Kernel::default();
        let frame = Axis2Placement::default();
        let torus = Surface::from(
            Torus::create_canonical(&k, &frame, 4.0, 1.5, TorusOptions::default(), None).unwrap(),
        );
        let dom = torus.natural_uv_domain_with_nurb(&k).unwrap();
        let uvs: Vec<Point2> = (0..1000)
            .map(|i| dom.evaluate(f64::from(i) / 999.0, f64::from(i % 37) / 36.0))
            .collect();
        let flags = EvaluateFlags {
            u_side: Side::Right,
            v_side: Side::Right,
            only_upper_half: true,
            non_zero_tangents: true,
        };
        let run = |f: &dyn Fn(Point2) -> Vec3| {
            let mut best = f64::INFINITY;
            let mut acc = Vec3::ZERO;
            for _ in 0..20 {
                let t = std::time::Instant::now();
                let mut s = Vec3::ZERO;
                for &uv in &uvs {
                    s += std::hint::black_box(f(uv));
                }
                acc = s;
                best = best.min(t.elapsed().as_secs_f64() * 1e6 / uvs.len() as f64);
            }
            (best, acc)
        };
        let (v1, a1) = run(&|uv| torus.evaluate(&k, uv, 1, 1, flags).unwrap()[0][0]);
        let (s1, b1) = run(&|uv| {
            evaluate_1st_derivatives(&k, &torus, uv, Side::Right, Side::Right)
                .unwrap()
                .0
        });
        assert_eq!(a1, b1);
        println!(
            "SURFACE_EVAL 1st (torus rational): evaluate(Vec) {v1:.4} us | stack {s1:.4} us ({:.1}%, {:.2}x)",
            (s1 / v1 - 1.0) * 100.0,
            v1 / s1
        );
        let (v2, a2) = run(&|uv| torus.evaluate(&k, uv, 2, 2, flags).unwrap()[2][0]);
        let (s2, b2) = run(&|uv| {
            evaluate_2nd_derivatives(&k, &torus, uv, Side::Right, Side::Right)
                .unwrap()
                .duu
        });
        assert_eq!(a2, b2);
        println!(
            "SURFACE_EVAL 2nd (torus rational): evaluate(Vec) {v2:.4} us | stack {s2:.4} us ({:.1}%, {:.2}x)",
            (s2 / v2 - 1.0) * 100.0,
            v2 / s2
        );
    }
}
