// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_removal` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_removal::*;
pub use ::solidcore_blend5::blend::fillet_removal::*;
pub use ::solidcore_blend7::blend::fillet_removal::*;
pub use ::solidcore_blend8::blend::fillet_removal::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::curve::curve::p6::DroppedPoint;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, RemovalInput, RemovalRefusal as R, RemovalStop};
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::NotifyOperation;
use crate::geom::tol;
use crate::geom::vector2d::{Point2, Vec2};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::plane::Plane;
use crate::surface::surface::p3::set_out_of_bounds_enabled;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p2::{self as brep_p2, NotifyArg};
use crate::topology::brep::p3::{self as brep_p3, with_kernel_callbacks, DeleteFaceOptions};
use crate::topology::brep::p4::{self as brep_p4, DeleteEnv};
use crate::topology::edge::{self, SetCurveOptions};
use crate::topology::edgeuse::p1::{self as eu1, UvTrimCurveArg};
use crate::topology::edgeuse::p3::get_or_create_uv_trim_curve;
use crate::topology::topology_traverser::Marks;
use crate::topology::{vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, LoopuseStart, VertexId};

pub mod chain;
pub mod ring;

pub use chain::delete_fillet_faces;

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;

    /// A lazy line (`Line::from_points`, no NURB yet, as upstream's two-point `SmLine`)
    /// as a side edge's curve: its part for `CreateExtendedCurve` comes with its NURB, and
    /// the line `(0, 0, 0)`–`(1, 0, 0)` on `[0, 1]` continued to the parameter `2` ends at
    /// `(2, 0, 0)`. The bare part has no NURB and makes no extension.
    #[test]
    fn a_lazy_line_side_curve_extends() {
        let line = crate::curve::line::Line::from_points(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            3,
        );
        assert!(line.base().gw_nurb().is_none());
        let c = Curve::from(line);
        let bare =
            bspline_part(&c)
                .unwrap()
                .create_extended_curve(2.0, ContinuityType::CInfinity, true);
        assert!(!matches!(bare, Ok(Some(_))), "{bare:?}");
        let part = bspline_part_with_nurb(&c).unwrap().unwrap();
        let longer = part
            .create_extended_curve(2.0, ContinuityType::CInfinity, true)
            .unwrap()
            .unwrap();
        let end = longer.ends().unwrap().end;
        assert!(end.distance(Point3::new(2.0, 0.0, 0.0)) <= 1e-12, "{end:?}");
    }

    /// #13790: removing a face while editing is off fails with the topology's typed
    /// cause, editing not enabled, under the `SM_ERR` status of the bare `Upstream` it
    /// replaced, and the body is left alone.
    #[test]
    fn removal_with_editing_off_is_a_typed_failure() {
        let mut k = Kernel::default();
        let mut b =
            crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 1.0, 1.0, 1.0)
                .unwrap();
        b.set_editing_enabled(false);
        let face = crate::topology::brep::p1::faces(&b, None).unwrap()[0];
        let error = delete_fillet_face(&mut k, &mut b, face, None).unwrap_err();
        assert_eq!(error, editing_disabled());
        assert!(!error.is_defect() && !error.is_refusal());
        assert_eq!(error.sm_status(), Some(crate::error::SM_ERR));
        assert_eq!(error.upstream_status(), Some(crate::error::SM_ERR));
        assert_eq!(crate::topology::brep::p1::faces(&b, None).unwrap().len(), 6);
    }

    /// #15019: a box's face is no fillet (no edge of it is tangent): the removal refuses it
    /// with a typed cause, a refusal no size decides, under the same `SM_ERR` status.
    #[test]
    fn removing_a_box_face_is_refused_as_no_fillet() {
        let mut k = Kernel::default();
        let mut b =
            crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 1.0, 1.0, 1.0)
                .unwrap();
        b.set_editing_enabled(true);
        let face = crate::topology::brep::p1::faces(&b, None).unwrap()[0];
        let error = delete_fillet_face(&mut k, &mut b, face, None).unwrap_err();
        assert_eq!(
            error.blend_failure(),
            Some(&BlendFailure::RemovalRefused(R::NoTangentEdge))
        );
        assert_eq!(error.kind(), crate::error::ErrorKind::NotARemovableFillet);
        assert!(error.is_refusal() && !error.is_defect() && !error.sized());
        assert_eq!(error.upstream_status(), Some(crate::error::SM_ERR));
        assert_eq!(crate::topology::brep::p1::faces(&b, None).unwrap().len(), 6);
    }

    /// An object the removal holds that is missing is a defect with the
    /// `SM_ERR_NULL_POINTER` status of upstream's `NER`, built where it is found; a
    /// missing link of the topology it walks is named and keeps that status; a stop after
    /// a failed call keeps the call's error as the cause, and an unported or cancelled
    /// call passes on as it is.
    #[test]
    fn missing_objects_and_failed_calls_are_named() {
        let before = line!();
        let missing = own::<()>(None, "held").unwrap_err();
        assert!((before..line!()).contains(&missing.failure().unwrap().origin().line()));
        assert_eq!(
            missing.blend_failure(),
            Some(&BlendFailure::Defect { why: "held" })
        );
        assert_eq!(missing.upstream_status(), Some(SM_ERR_NULL_POINTER));
        assert!(missing.is_defect() && !missing.is_refusal());
        let link = have::<()>(None, RemovalInput::EdgeUseMate).unwrap_err();
        assert_eq!(
            link.blend_failure(),
            Some(&BlendFailure::RemovalInputMissing(
                RemovalInput::EdgeUseMate
            ))
        );
        assert_eq!(link.upstream_status(), Some(SM_ERR_NULL_POINTER));
        assert!(!link.is_defect() && !link.is_refusal());
        let call = SolidError::invalid_input("blend::call", "no such face");
        let failed = stopped_after(RemovalStop::CornerNotSolved, call.clone());
        assert_eq!(
            failed.blend_failure(),
            Some(&BlendFailure::RemovalStopped(RemovalStop::CornerNotSolved))
        );
        assert_eq!(failed.upstream_status(), Some(crate::error::SM_ERR));
        assert_eq!(failed.cause(), Some(&call));
        // The stop's own kind is its class; the cause decides defect or refusal.
        assert_eq!(failed.kind(), crate::error::ErrorKind::NotFound);
        assert!(!failed.is_defect() && !failed.is_refusal());
        let over_defect = stopped_after(RemovalStop::CornerNotSolved, defect("held"));
        assert!(over_defect.is_defect() && !over_defect.is_refusal());
        let over_refusal = stopped_after(
            RemovalStop::CornerNotSolved,
            refused(R::EndEdgeMissesTangentEdges),
        );
        assert!(over_refusal.is_refusal() && !over_refusal.is_defect());
        let unported = SolidError::unported("SmX::Y", "unit");
        assert_eq!(
            stopped_after(RemovalStop::CornerNotSolved, unported.clone()),
            unported
        );
    }

    /// The side edge's run-on drop refuses only when it converged farther than `tol` from
    /// the corner: a drop that stopped, or failed, proves nothing about the line and stops
    /// the removal with a named cause (#15034 rule 5).
    #[test]
    fn the_run_on_drop_refuses_only_a_converged_drop() {
        let tol = 1e-6;
        let drop = |success, distance| DroppedPoint {
            success,
            parameter: 0.5,
            distance,
        };
        assert_eq!(run_on_drop(Ok(drop(true, 0.0)), tol), Ok(drop(true, 0.0)));
        let off = run_on_drop(Ok(drop(true, 0.1)), tol).unwrap_err();
        assert_eq!(
            off.blend_failure(),
            Some(&BlendFailure::RemovalRefused(R::CornerOffSideLine))
        );
        assert!(off.is_refusal());
        for d in [drop(false, 0.0), drop(false, 0.1)] {
            let stopped = run_on_drop(Ok(d), tol).unwrap_err();
            assert_eq!(
                stopped.blend_failure(),
                Some(&BlendFailure::RemovalStopped(RemovalStop::RunOnDropStopped))
            );
            assert!(!stopped.is_defect() && !stopped.is_refusal());
            assert_eq!(stopped.kind(), crate::error::ErrorKind::NotConverged);
        }
        let call = SolidError::invalid_input("blend::call", "no such curve");
        let failed = run_on_drop(Err(call.clone()), tol).unwrap_err();
        assert_eq!(
            failed.blend_failure(),
            Some(&BlendFailure::RemovalStopped(RemovalStop::RunOnDropFailed))
        );
        assert_eq!(failed.cause(), Some(&call));
        // a curved side edge is refused only when the drop onto it converged
        assert_eq!(
            curved_side_edge(true, None).blend_failure(),
            Some(&BlendFailure::RemovalRefused(R::SideEdgeNotStraight))
        );
        let stopped = curved_side_edge(false, None);
        assert_eq!(
            stopped.blend_failure(),
            Some(&BlendFailure::RemovalStopped(
                RemovalStop::SideEdgeDropStopped
            ))
        );
        assert_eq!(stopped.cause(), None);
    }

    /// A drop onto a curved side edge that failed with an error (exact only) stops the
    /// removal and keeps the drop's error as its cause, so the chain reaches the call that
    /// failed; a drop that only stopped has no cause to keep.
    #[test]
    fn a_failed_drop_onto_a_curved_side_edge_is_kept_as_the_cause() {
        let call = SolidError::invalid_input("curve::drop_point", "no such curve");
        let failed = curved_side_edge(false, Some(call.clone()));
        assert_eq!(
            failed.blend_failure(),
            Some(&BlendFailure::RemovalStopped(
                RemovalStop::SideEdgeDropFailed
            ))
        );
        assert_eq!(failed.kind(), crate::error::ErrorKind::Failed);
        assert!(!failed.is_refusal() && !failed.is_defect());
        assert_eq!(failed.cause(), Some(&call));
        assert_eq!(failed.root_cause(), &call);
        assert_eq!(curved_side_edge(false, None).cause(), None);
    }

    fn plane_edge(normal: Vec3, tangent: Vec3, len: f64, at: [f64; 3], reach: [f64; 3]) -> Across {
        Across {
            plane_normal: Some(normal),
            tangent,
            len,
            straight: true,
            at: Point3::new(at[0], at[1], at[2]),
            reach: Vec3::new(reach[0], reach[1], reach[2]),
        }
    }

    /// A box's vertical edge chamfer: its two long sides (8) run along z, its two short ends (1.4) along x.
    fn box_chamfer() -> [Across; 4] {
        let z = Vec3::new(0.0, 0.0, 1.0);
        let x = Vec3::new(1.0, 0.0, 0.0);
        let long = 8.0;
        // between the faces x = 10 (from y = 1) and y = 0 (from x = 9), each 9 wide
        [
            plane_edge(x, z, long, [10.0, 1.0, 4.0], [0.0, 9.0, 0.0]),
            plane_edge(
                Vec3::new(0.0, 0.0, -1.0),
                x,
                1.4,
                [9.5, 0.5, 0.0],
                [0.0, 9.0, 0.0],
            ),
            plane_edge(
                Vec3::new(0.0, -1.0, 0.0),
                z,
                long,
                [9.0, 0.0, 4.0],
                [-9.0, 0.0, 0.0],
            ),
            plane_edge(
                Vec3::new(0.0, 0.0, 1.0),
                x,
                1.4,
                [9.5, 0.5, 8.0],
                [0.0, 9.0, 0.0],
            ),
        ]
    }

    #[test]
    fn a_box_edge_chamfer_has_its_first_and_third_edges_as_sides() {
        let [e0, e1, e2, e3] = box_chamfer();
        let tol = 1e-6;
        assert_eq!(pair_meets(&e0, &e2, tol), Meet::Yes);
        assert_eq!(pair_meets(&e1, &e3, tol), Meet::No);
        assert_eq!(decide_sides([Meet::Yes, Meet::No]), Ok(Sides::FirstThird));
    }

    #[test]
    fn the_same_chamfer_with_its_loop_starting_one_edge_on_has_the_other_pair() {
        let [e0, e1, e2, e3] = box_chamfer();
        let tol = 1e-6;
        let rotated = [e1, e2, e3, e0];
        let m = [
            pair_meets(&rotated[0], &rotated[2], tol),
            pair_meets(&rotated[1], &rotated[3], tol),
        ];
        assert_eq!(m, [Meet::No, Meet::Yes]);
        assert_eq!(decide_sides(m), Ok(Sides::SecondFourth));
    }

    #[test]
    fn a_frustum_top_is_ambiguous() {
        // each opposite pair of a square frustum's top edges runs along the other's neighbour
        let a = 0.6_f64.sqrt();
        let b = 0.8_f64.sqrt();
        let y = Vec3::new(0.0, 1.0, 0.0);
        let x = Vec3::new(1.0, 0.0, 0.0);
        // each side runs 3 down its slope from the top's edge
        let top = [
            plane_edge(
                Vec3::new(a, 0.0, b),
                y,
                2.0,
                [1.0, 0.0, 0.0],
                [3.0 * b, 0.0, -3.0 * a],
            ),
            plane_edge(
                Vec3::new(0.0, a, b),
                x,
                2.0,
                [0.0, 1.0, 0.0],
                [0.0, 3.0 * b, -3.0 * a],
            ),
            plane_edge(
                Vec3::new(-a, 0.0, b),
                y,
                2.0,
                [-1.0, 0.0, 0.0],
                [-3.0 * b, 0.0, -3.0 * a],
            ),
            plane_edge(
                Vec3::new(0.0, -a, b),
                x,
                2.0,
                [0.0, -1.0, 0.0],
                [0.0, -3.0 * b, -3.0 * a],
            ),
        ];
        let tol = 1e-6;
        let m = [
            pair_meets(&top[0], &top[2], tol),
            pair_meets(&top[1], &top[3], tol),
        ];
        assert_eq!(m, [Meet::Yes, Meet::Yes]);
        assert_eq!(decide_sides(m), Err(R::ChamferSidesAmbiguous));
    }

    #[test]
    fn a_box_face_has_no_side_pair() {
        // a box face's four neighbours are the faces beside it: opposite ones are parallel
        let x = Vec3::new(1.0, 0.0, 0.0);
        let y = Vec3::new(0.0, 1.0, 0.0);
        let face = [
            plane_edge(x, y, 10.0, [10.0, 5.0, 0.0], [0.0, 0.0, -10.0]),
            plane_edge(y, x, 10.0, [5.0, 10.0, 0.0], [0.0, 0.0, -10.0]),
            plane_edge(-x, y, 10.0, [0.0, 5.0, 0.0], [0.0, 0.0, -10.0]),
            plane_edge(-y, x, 10.0, [5.0, 0.0, 0.0], [0.0, 0.0, -10.0]),
        ];
        let tol = 1e-6;
        let m = [
            pair_meets(&face[0], &face[2], tol),
            pair_meets(&face[1], &face[3], tol),
        ];
        assert_eq!(m, [Meet::No, Meet::No]);
        assert_eq!(decide_sides(m), Err(R::NoTangentEdge));
    }

    /// The front of a cube (20) under a 2 mm chamfer of its top edge: the bottom and the
    /// chamfer's plane meet 18 past it, but it is 18 wide and the chamfer 2.8.
    #[test]
    fn a_face_under_a_chamfer_is_no_chamfer() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        let h = 0.5_f64.sqrt();
        let bottom = plane_edge(
            Vec3::new(0.0, 0.0, -1.0),
            x,
            20.0,
            [10.0, 0.0, 0.0],
            [0.0, 20.0, 0.0],
        );
        let chamfer = plane_edge(
            Vec3::new(0.0, -h, h),
            x,
            20.0,
            [10.0, 0.0, 18.0],
            [0.0, 2.0, 2.0],
        );
        assert_eq!(pair_meets(&bottom, &chamfer, 1e-6), Meet::No);
        // the chamfer itself, between the top (from y = 2) and the front (from z = 18)
        let top = plane_edge(
            Vec3::new(0.0, 0.0, 1.0),
            x,
            20.0,
            [10.0, 2.0, 20.0],
            [0.0, 18.0, 0.0],
        );
        let front = plane_edge(
            Vec3::new(0.0, -1.0, 0.0),
            x,
            20.0,
            [10.0, 0.0, 18.0],
            [0.0, 0.0, -18.0],
        );
        assert_eq!(pair_meets(&top, &front, 1e-6), Meet::Yes);
    }

    /// A V groove's flank (from the rim at y = -1 down to the bottom at y = 0, z = -1): the top
    /// and the other flank meet at the other rim, within the other flank, not past the bottom.
    #[test]
    fn a_groove_flank_is_no_chamfer() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        let h = 0.5_f64.sqrt();
        let top = plane_edge(
            Vec3::new(0.0, 0.0, 1.0),
            x,
            20.0,
            [10.0, -1.0, 0.0],
            [0.0, -9.0, 0.0],
        );
        let other = plane_edge(
            Vec3::new(0.0, -h, h),
            x,
            20.0,
            [10.0, 0.0, -1.0],
            [0.0, 1.0, 1.0],
        );
        assert_eq!(pair_meets(&top, &other, 1e-6), Meet::No);
    }

    #[test]
    fn a_curved_neighbour_is_refused_not_guessed() {
        let [e0, e1, e2, e3] = box_chamfer();
        let curved = Across {
            plane_normal: None,
            ..e2
        };
        let tol = 1e-6;
        let m = [pair_meets(&e0, &curved, tol), pair_meets(&e1, &e3, tol)];
        assert_eq!(m, [Meet::Unknown, Meet::No]);
        assert_eq!(decide_sides(m), Err(R::ChamferSidesUndecided));
        let not_straight = Across {
            straight: false,
            ..e0
        };
        assert_eq!(pair_meets(&not_straight, &e2, tol), Meet::Unknown);
    }

    /// The end section's crossings (#33759 review): a line and a circle, or two circles, a
    /// rounding apart from touching, touch at one point (the general solve was never needed
    /// for them, and a refusal there would be new); clear of touching by more than the
    /// tolerance, none; crossing, the two closed-form points.
    #[test]
    fn end_sections_within_the_tolerance_of_touching_touch() {
        let tol = 1e-6;
        let line = |y: f64| SectionCurve::Line {
            at: Point2::new(0.0, y),
            dir: Vec2::new(1.0, 0.0),
        };
        let circle = |x: f64, r: f64| SectionCurve::Circle {
            centre: Point2::new(x, 0.0),
            radius: r,
        };
        // a line a rounding outside the circle's top touches it at the top
        let touch = section_crossings(line(2.0 + 1e-9), circle(0.0, 2.0), tol);
        assert_eq!(touch.len(), 1, "{touch:?}");
        assert!(touch[0].distance(Point2::new(0.0, 2.0)) < 1e-8, "{touch:?}");
        // clear by more than the tolerance: none
        assert!(section_crossings(line(2.0 + 1e-3), circle(0.0, 2.0), tol).is_empty());
        // crossing: x = +-sqrt(4 - 1)
        let two = section_crossings(line(1.0), circle(0.0, 2.0), tol);
        assert_eq!(two.len(), 2);
        for p in &two {
            assert!(
                (p.x.abs() - 3.0_f64.sqrt()).abs() < 1e-12 && (p.y - 1.0).abs() < 1e-12,
                "{p:?}"
            );
        }
        // circles touching outside, a rounding apart: at the point between them
        let out = section_crossings(circle(0.0, 2.0), circle(5.0 + 1e-9, 3.0), tol);
        assert_eq!(out.len(), 1, "{out:?}");
        assert!(out[0].distance(Point2::new(2.0, 0.0)) < 1e-8, "{out:?}");
        // touching inside: on the larger circle's side
        let inside = section_crossings(circle(0.0, 5.0), circle(2.0 - 1e-9, 3.0), tol);
        assert_eq!(inside.len(), 1, "{inside:?}");
        assert!(
            inside[0].distance(Point2::new(5.0, 0.0)) < 1e-8,
            "{inside:?}"
        );
        let inside = section_crossings(circle(0.0, 3.0), circle(2.0, 5.0), tol);
        assert_eq!(inside.len(), 1, "{inside:?}");
        assert!(
            inside[0].distance(Point2::new(-3.0, 0.0)) < 1e-8,
            "{inside:?}"
        );
        // apart: none
        assert!(section_crossings(circle(0.0, 2.0), circle(6.0, 3.0), tol).is_empty());
    }
}
