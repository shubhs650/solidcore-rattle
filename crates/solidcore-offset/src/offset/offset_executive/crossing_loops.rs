// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::crossing_loops` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset2::offset::offset_executive::crossing_loops::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use super::p1::{OffsetExecutive, OffsetOperation};
use super::p2::OffsetNotifications;
use crate::curve::curve::p3::local_curve_intersect;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError, SM_ERR_ASSERT_FAILURE, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::NotifyOperation;
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::SolutionType;
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::tol::{are_same, brep_zone_tol_3d, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::intersect::api_intersectors::intersect_faces_read_only;
use crate::intersect::point_class::{live_owned_surface_global_point_solve, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::BrepQuery;
use crate::query::edge::closest_point;
use crate::query::r#loop::contains_uv_point;
use crate::surface::surface::exact_pieces::{common_trim_interval, trim_unsnapped};
use crate::surface::surface::p1::{map_to_2d, zone_tol_3d};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p3::{delete_face_with_body_identity, DeleteFaceOptions};
use crate::topology::brep::p5::{make_edge_in_face, EdgeInFace};
use crate::topology::brep::p7::{
    make_face_with_curve_owners, make_face_with_curves_with_kernel_context, FaceCurvesInput,
};
use crate::topology::brep::p9::{make_vertex_loop, make_vertex_split_edge_with_state};
use crate::topology::edge::{self, NotificationStores, NotifyState};
use crate::topology::edgeuse::{p1 as eu, p3 as eu3};
use crate::topology::face::p2 as face;
use crate::topology::face::p3 as face3;
use crate::topology::face::p3::uv_loop_orientation;
use crate::topology::topology;
use crate::topology::topology_traverser::face_edges;
use crate::topology::{
    loopuse, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseStart, VertexId,
};

use crate::error::offset::{LoopCrossing, OffsetFailure, WallContact};
use crate::error::Failure;

#[cfg(test)]
pub mod tests {

    use super::*;

    /// The length test still refuses what it is for: a stretch ending at a crossing, or
    /// running between two vertices, whose ends lie within the tolerance, and NaN. Only an
    /// uncut loop of one edge use (the same vertex node at both ends) passes over it.
    #[test]
    fn only_an_uncut_loop_of_one_edge_passes_the_length_test() {
        let tol = 0.01;
        // a loop of one closed edge use, uncut: its ends meet
        assert!(!stretch_too_short(-3, -3, 0.0, tol));
        // a real defect still caught: ends at crossings, a crossing and a vertex, two
        // vertices of an open edge, all within the tolerance
        assert!(stretch_too_short(0, 1, 0.005, tol));
        assert!(stretch_too_short(-3, 2, 0.01, tol));
        assert!(stretch_too_short(2, -3, 0.0, tol));
        assert!(stretch_too_short(-2, -3, 0.005, tol));
        assert!(stretch_too_short(0, 1, f64::NAN, tol));
        // NaN is refused before the whole-loop exemption
        assert!(stretch_too_short(-3, -3, f64::NAN, tol));
        assert!(stretch_too_short(-3, -3, 0.0, f64::NAN));
        // long enough
        assert!(!stretch_too_short(0, 1, 0.02, tol));
        assert!(!stretch_too_short(-2, -3, 0.02, tol));
    }

    /// The helpers' defects keep the status of the check each replaces and say their own
    /// reason: the trim interval mismatch `SM_ERR_ASSERT_FAILURE`, a missing link, a list
    /// index past the end and a missing tangent `SM_ERR_NULL_POINTER`; all are defects of
    /// this routine with no entity.
    #[test]
    fn the_helpers_defects_keep_the_status_they_replace() {
        use crate::error::ErrorKind;
        let short = [0_u8];
        let cases = [
            (
                trim_interval_mismatch(),
                SM_ERR_ASSERT_FAILURE,
                "an offset edge use's UV trim curve does not span its edge's interval, though \
                 the kernel keeps an edge use's trim curve over its edge's interval",
            ),
            (
                present(None::<u8>, FU_NO_MATE).unwrap_err(),
                SM_ERR_NULL_POINTER,
                FU_NO_MATE,
            ),
            (
                at(&short, 1).unwrap_err(),
                SM_ERR_NULL_POINTER,
                INDEX_PAST_END,
            ),
            (
                present(None::<u8>, EVAL_1ST).unwrap_err(),
                SM_ERR_NULL_POINTER,
                EVAL_1ST,
            ),
        ];
        for (error, status, why) in cases {
            assert_eq!(error.upstream_status(), Some(status), "{error:?}");
            assert_eq!(error.kind(), ErrorKind::StageFailed, "{error:?}");
            assert!(error.is_defect(), "{error:?}");
            assert_eq!(error.operation(), OP, "{error:?}");
            assert_eq!(error.entity(), None, "{error:?}");
            assert_eq!(
                error.offset_failure(),
                Some(&OffsetFailure::Defect { why }),
                "{error:?}"
            );
        }
        assert_eq!(at(&short, 0).ok(), Some(&0));
        assert_eq!(present(Some(7_u8), FU_NO_MATE).ok(), Some(7));
    }

    /// A wall strip's defect reaches the caller with its reason; a strip that cannot be made
    /// for any other reason is skipped, and a strip that is made is kept.
    #[test]
    fn a_wall_strip_defect_is_passed_on_and_other_failures_skip_the_strip() {
        let defect = strip_result::<u8>(present(None, FACE_NO_FACEUSE)).unwrap_err();
        assert!(defect.is_defect(), "{defect:?}");
        assert_eq!(
            defect.offset_failure(),
            Some(&OffsetFailure::Defect {
                why: FACE_NO_FACEUSE
            })
        );
        let failed = SolidError::invalid_input(OP, "no step found");
        assert!(!failed.is_defect());
        assert_eq!(strip_result::<u8>(Err(failed)).ok(), Some(None));
        assert_eq!(strip_result(Ok(7_u8)).ok(), Some(Some(7)));
    }

    /// #32075 (review): the polish of a loop contact never fails the contact it polishes. A
    /// cancellation and a spent work budget pass through; an evaluation or solver failure, a
    /// defect among them, keeps the contact found, as does a polish that finds nothing
    /// nearer; a polish that finds one gives it.
    #[test]
    fn a_failed_polish_keeps_the_contact_found_and_a_cancellation_passes() {
        let found = [0.25, 0.75];
        let cancelled = SolidError::cancelled(OP);
        assert_eq!(
            polished_or_found(Err(cancelled.clone()), found),
            Err(cancelled)
        );
        let spent = SolidError::OutOfFuel {
            operation: OP,
            spent: 2,
            limit: 1,
        };
        assert_eq!(polished_or_found(Err(spent.clone()), found), Err(spent));
        let failures = [
            SolidError::invalid_input(OP, "no step found"),
            at(&[0_u8], 1).unwrap_err(),
            present(None::<u8>, EVAL_1ST).unwrap_err(),
        ];
        for failure in failures {
            assert!(!failure.is_cancelled(), "{failure:?}");
            assert_eq!(polished_or_found(Err(failure), found), Ok((0.25, 0.75)));
        }
        assert_eq!(polished_or_found(Ok(None), found), Ok((0.25, 0.75)));
        assert_eq!(
            polished_or_found(Ok(Some((0.25 + 1e-6, 0.75 - 1e-6))), found),
            Ok((0.25 + 1e-6, 0.75 - 1e-6))
        );
    }

    /// #22806, #27064: in a local operation, `resolve_crossing_loops` passes over a kept
    /// offset face (its loops are the input's own, and `extend_result_faces_prefix` leaves it
    /// as it is until `restore_kept_edges` restores the original edges and trims) and reads a
    /// face that is not kept. `resolve_crossing_loops_of_face` itself, which the periodic
    /// boundary step calls on the face it rebuilds, reads a kept face too. Here the face has
    /// no surface, which a read reports.
    #[test]
    fn crossing_loops_skip_kept_faces_of_a_local_operation() {
        use crate::geom::attribute::{AttributeStore, ObjectKey};
        use crate::geom::object::ObjectRef;
        use crate::topology::{FaceuseId, RegionId};

        let mut kernel = Kernel::default();
        let mut original = Brep::new();
        let build = || {
            let mut b = Brep::new();
            let shell = b.add_shell().unwrap();
            let face = b.add_face(shell).unwrap();
            (b, face)
        };
        let (mut offset, face_id) = build();
        let mut records = topology::NotifyRecords::new();
        let mut attributes = AttributeStore::default();
        let dummy = ObjectRef {
            key: ObjectKey(1),
            type_code: 0,
        };
        let key_of = |_: EntityRef| dummy;
        let curve_ref = |_: EdgeId, _: i64| dummy;
        let source_lists = |_: bool, _: RegionId| [dummy, dummy];
        let mut notifications = OffsetNotifications {
            records: &mut records,
            attributes: &mut attributes,
            original_key_of: &key_of,
            result_key_of: &key_of,
            original_curve_ref: &curve_ref,
            result_curve_ref: &curve_ref,
            boolean_source_lists: &source_lists,
            result_brep: dummy,
            merge_identities: None,
        };

        let source_fu = FaceuseId::from_index(0);
        let mut exec = OffsetExecutive::new(OffsetOperation::LocalOperation, 0.0, 1.0e-6);
        exec.relate_faceuse(source_fu, face_id);
        exec.set_offset_brep(build().0);

        // A face that is not kept is read.
        assert!(exec
            .resolve_crossing_loops(&mut kernel, &mut original, &mut notifications)
            .is_err());

        // A kept face is passed over by the pass, not by the face's own resolution.
        exec.kept_faceuses.insert(source_fu);
        exec.set_offset_brep(build().0);
        assert_eq!(
            exec.resolve_crossing_loops(&mut kernel, &mut original, &mut notifications),
            Ok(())
        );
        assert!(exec
            .resolve_crossing_loops_of_face(
                &mut kernel,
                &mut original,
                &mut offset,
                face_id,
                &mut notifications,
            )
            .is_err());
    }

    #[test]
    fn capped_strip_step_stays_inside_natural_domain_with_rounding() {
        use crate::geom::extent2d::Extent2d;

        // Plane-like huge domain does not clamp an ordinary strip step.
        let plane_nat = Extent2d::from_bounds(-1.0e100, -1.0e100, 1.0e100, 1.0e100);
        let along = Extent2d::from_bounds(0.0, 0.0, 1.0, 0.0);
        let plane_cap = capped_strip_step(&along, &plane_nat, 0.0, -1.0).unwrap();
        assert!(plane_cap > 1.0e50, "plane_cap={plane_cap}");

        // Cylinder-like bounded domain caps the step cleanly inside [-0.75, 1.75].
        let cyl_nat = Extent2d::from_bounds(-0.75, -2.0, 1.75, 12.0);
        let cyl_along = Extent2d::from_bounds(0.0, 0.0, 0.0, 8.0);
        let cyl_cap = capped_strip_step(&cyl_along, &cyl_nat, -1.0, 0.0).unwrap();
        assert!(cyl_cap > 0.74 && cyl_cap <= 0.75, "cyl_cap={cyl_cap}");
        assert!(cyl_along.min().x - cyl_cap >= cyl_nat.min().x);

        // Large UV coordinates still stay strictly inside `nat` after rounding.
        let large_nat = Extent2d::from_bounds(1.0e6, 0.0, 1.0e6 + 0.5, 10.0);
        let large_along = Extent2d::from_bounds(1.0e6 + 0.5, 0.0, 1.0e6 + 0.5, 5.0);
        let large_cap = capped_strip_step(&large_along, &large_nat, -1.0, 0.0).unwrap();
        assert!(large_cap > 0.49 && large_cap < 0.5, "large_cap={large_cap}");
        assert!(large_along.min().x - large_cap >= large_nat.min().x);

        // Already on or beyond the domain boundary returns None.
        let at_edge = Extent2d::from_bounds(-0.75, 0.0, -0.75, 8.0);
        assert_eq!(capped_strip_step(&at_edge, &cyl_nat, -1.0, 0.0), None);
        let past_edge = Extent2d::from_bounds(-0.8, 0.0, -0.8, 8.0);
        assert_eq!(capped_strip_step(&past_edge, &cyl_nat, -1.0, 0.0), None);

        // Non-finite direction returns None.
        assert_eq!(capped_strip_step(&cyl_along, &cyl_nat, f64::NAN, 0.0), None);
    }
}
