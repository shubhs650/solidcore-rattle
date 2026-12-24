// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `error::blend` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::error::blend::*;

use super::{
    EntityRef, ErrorKind, Failure, Reason, SM_ERR, SM_ERR_ASSERT_FAILURE, SM_ERR_BAD_INTERSECTIONS,
    SM_ERR_INVALID_INPUT, SM_ERR_NOT_CONVERGING, SM_ERR_NOT_WITHIN_TOLERANCE, SM_ERR_NULL_POINTER,
    SM_ERR_OUTSIDE_OF_DOMAIN,
};
use crate::blend::ids::FilStatus;
pub mod trace;

pub use band::BandInput;
pub use cliff::CliffInput;
pub use corner::CornerInput;
pub use corner::CornerPatchMiss;
pub use corner::CornerShape;
pub use corner::CornerStep;
pub use corner::MixedStep;
pub use crease_trim::CreaseTrimStop;
pub use crossing::CrossingInput;
pub use ease::EaseGeometry;
pub use ease::EaseInput;
pub use ease::EaseStop;
pub use input::BlendInput;
pub use keep::KeepStop;
pub use law_corner::LawCornerSearch;
pub use no_room::{no_room_class, FitKind, FitSize, NoRoomReason};
pub use overflow::OverflowDrop;
pub use overflow::OverflowInput;
pub use rational::NodalArc;
pub use rational::SectionShape;
pub use rational::WeightStep;
pub use refusal::{BlendRefusal, SetbackTooLongWhy, SetbackTooShortWhy, SetbackUncertifiedWhy};
pub use removal::removal_class;
pub use removal::RemovalInput;
pub use removal::RemovalRefusal;
pub use removal::RemovalStop;
pub use rib::RibPoint;
pub use section::SectionDegeneracy;
pub use section::SectionInput;
pub use section::SectionLimit;
pub use section::SectionProof;
pub use set_up::FilletSetUp;
pub use solver::AnalyticShape;
pub use solver::BaseSolverMethod;
pub use solver::SolverFailure;
pub use trace::TraceFailure;
pub use weld::WeldGap;

/// The phrase causes, by variant name: the one list [`BlendFailure::is_phrase`] and the
/// phrase-site scan's test (`phrase_sites::BLEND`) read. It only shrinks, as sites move to
/// typed causes; a new variant is never a phrase cause, so it needs no line here.
/// `phrase_causes!(m(args))` expands to `m!(args; Failed, Missing, ...)`.
macro_rules! phrase_causes {
    ($then:ident($($args:tt)*)) => {
        $then!($($args)*; Failed, Missing, InvalidValue, Inconsistent, BadIntersections,
            NotConverged, OutsideDomain, NotWithinTolerance, PassedOn)
    };
}

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::blend::fillet_exact::class::BlendSpine;
    use crate::SolidError;

    /// The phrase causes that took their class from their status have it whatever status
    /// they are recorded with (#21871).
    #[test]
    fn blend_causes_have_their_class_whatever_their_status() {
        crate::error::tests::assert_kind_of_cause(&[
            (BlendFailure::BadIntersections("x"), ErrorKind::Failed),
            (BlendFailure::Failed("x"), ErrorKind::Failed),
            (BlendFailure::Inconsistent("x"), ErrorKind::Failed),
            (BlendFailure::InvalidValue("x"), ErrorKind::InvalidInput),
            (BlendFailure::Missing("x"), ErrorKind::Missing),
            (BlendFailure::NotConverged("x"), ErrorKind::NotConverged),
            (
                BlendFailure::NotWithinTolerance("x"),
                ErrorKind::NotWithinTolerance,
            ),
            (BlendFailure::OutsideDomain("x"), ErrorKind::OutsideDomain),
        ]);
    }

    #[test]
    fn blend_failures_keep_the_status_and_kind_of_the_upstream_they_replace() {
        let cases = [
            (BlendFailure::Failed("x"), SM_ERR),
            (BlendFailure::Missing("x"), SM_ERR_NULL_POINTER),
            (BlendFailure::InvalidValue("x"), SM_ERR_INVALID_INPUT),
            (BlendFailure::Inconsistent("x"), SM_ERR_ASSERT_FAILURE),
            (
                BlendFailure::BadIntersections("x"),
                SM_ERR_BAD_INTERSECTIONS,
            ),
            (BlendFailure::NotConverged("x"), SM_ERR_NOT_CONVERGING),
            (BlendFailure::OutsideDomain("x"), SM_ERR_OUTSIDE_OF_DOMAIN),
            (
                BlendFailure::NotWithinTolerance("x"),
                SM_ERR_NOT_WITHIN_TOLERANCE,
            ),
            (
                BlendFailure::PassedOn {
                    what: "x",
                    status: SM_ERR_NOT_CONVERGING,
                },
                SM_ERR_NOT_CONVERGING,
            ),
            (
                BlendFailure::PassedOn {
                    what: "x",
                    status: SM_ERR_NULL_POINTER,
                },
                SM_ERR_NULL_POINTER,
            ),
        ];
        let edge = EntityRef::Edge(crate::topology::EdgeId::from_index(4));
        for (failure, code) in cases {
            for entity in [None, Some(edge)] {
                let typed = match entity {
                    Some(e) => SolidError::blend_at("blend::op", failure, e),
                    None => SolidError::blend("blend::op", failure),
                };
                let before = SolidError::Upstream {
                    operation: "blend::op",
                    code,
                    entity,
                };
                assert_eq!(typed.sm_status(), before.sm_status(), "{failure:?}");
                assert_eq!(typed.upstream_status(), Some(code), "{failure:?}");
                assert_eq!(super::super::upstream_status(&typed), Some(code));
                // a phrase cause keeps its status's kind, and is neither a defect nor a refusal
                // until its site is converted
                assert_eq!(typed.kind(), before.kind(), "{failure:?}");
                assert!(failure.is_phrase(), "{failure:?}");
                assert!(!typed.is_defect() && !typed.is_refusal() && !typed.sized());
                assert_eq!(typed.operation(), before.operation(), "{failure:?}");
                assert_eq!(typed.entity(), before.entity(), "{failure:?}");
                assert_eq!(typed.is_port_failure(), before.is_port_failure());
                assert_eq!(typed.is_status_answer(), before.is_status_answer());
                assert_eq!(
                    typed.is_unported_or_cancelled(),
                    before.is_unported_or_cancelled()
                );
                assert!(failure.replaces_upstream_status());
                assert_eq!(typed.blend_failure(), Some(&failure));
            }
        }
        assert_eq!(
            SolidError::blend_missing("blend::op", "the edge use's edge").to_string(),
            "blend::op: the edge use's edge is missing"
        );
        assert_eq!(
            SolidError::blend_failed("blend::op", "the law has no value").to_string(),
            "blend::op: the law has no value"
        );
        assert_eq!(
            SolidError::blend_at(
                "blend::op",
                BlendFailure::Failed("the result is not a manifold solid"),
                edge
            )
            .to_string(),
            "blend::op: the result is not a manifold solid (edge 4)"
        );
        assert_eq!(
            SolidError::blend("blend::op", BlendFailure::Inconsistent("two loops")).to_string(),
            "blend::op: a consistency check failed: two loops"
        );
        assert_eq!(
            SolidError::blend_invalid_value("blend::op", "x").kind(),
            ErrorKind::InvalidInput
        );
        assert_eq!(SolidError::sm_err("blend::op").blend_failure(), None);
    }

    #[test]
    fn the_class_is_derived_from_the_cause() {
        use crate::error::blend::NoRoomReason as R;
        let cases = [
            (
                BlendFailure::NoRoom(R::BallDoesNotFit),
                ErrorKind::BallDoesNotFit,
            ),
            (
                BlendFailure::NoRoom(R::RailLeavesFace),
                ErrorKind::RailLeavesFace,
            ),
            (
                BlendFailure::NoRoom(R::ConcaveOverflow),
                ErrorKind::RailLeavesFace,
            ),
            (
                BlendFailure::NoRoom(R::FaceConsumed),
                ErrorKind::FaceConsumed,
            ),
            (
                BlendFailure::NoRoom(R::BandsOverlap),
                ErrorKind::BandsOverlap,
            ),
            (BlendFailure::NoRoom(R::BallsFold), ErrorKind::BallsFold),
            (
                BlendFailure::NoRoom(R::OffsetFolds),
                ErrorKind::ChamferOffsetFolds,
            ),
            (BlendFailure::NoRoom(R::CutsThePart), ErrorKind::CutsThePart),
            (
                BlendFailure::NoRoom(R::BreaksThrough),
                ErrorKind::BreaksThrough,
            ),
            (
                BlendFailure::NoRoom(R::OffsetCollapses),
                ErrorKind::BallOffsetCollapses,
            ),
            (
                BlendFailure::NoRoom(R::CornersTakeWholeEdge),
                ErrorKind::CornersTakeWholeEdge,
            ),
            (
                BlendFailure::NoRoom(R::RoundIntoMaterial),
                ErrorKind::RunsIntoMaterial,
            ),
            (
                BlendFailure::NoRoom(R::RailRunsPastFaceIntoMaterial),
                ErrorKind::RunsIntoMaterial,
            ),
            (
                BlendFailure::NoRoom(R::OverflowWithConcaveBlend),
                ErrorKind::CliffOverflowRefused,
            ),
            (
                BlendFailure::NoRoom(R::OverflowWithRollover),
                ErrorKind::CliffOverflowRefused,
            ),
            (
                BlendFailure::NoRoom(R::OverflowWithGlobalMerge),
                ErrorKind::CliffOverflowRefused,
            ),
            (
                BlendFailure::NoRoom(R::CliffEndFaceNotPlanar),
                ErrorKind::CliffEndFaceNotPlanar,
            ),
            (
                BlendFailure::NoRoom(R::CliffLawNotHeld),
                ErrorKind::CliffOverflowShape,
            ),
            (
                BlendFailure::NoRoom(R::CliffEndNotCut),
                ErrorKind::CliffOverflowShape,
            ),
            (
                BlendFailure::NoRoom(R::CliffBoundaryOnTwoFaces),
                ErrorKind::CliffOverflowShape,
            ),
            (
                BlendFailure::NoRoom(R::CliffBoundaryBranches),
                ErrorKind::CliffOverflowShape,
            ),
            (
                BlendFailure::NoRoom(R::CliffBoundaryClosed),
                ErrorKind::CliffOverflowShape,
            ),
            (
                BlendFailure::NoRoom(R::CliffBoundaryLeavesAlongNoSideEdge),
                ErrorKind::CliffOverflowShape,
            ),
            (
                BlendFailure::NoRoom(R::CliffClosingFaceUnbounded),
                ErrorKind::CliffOverflowShape,
            ),
            (
                BlendFailure::NoRoom(R::CliffSubtractionLeavesNoSolid),
                ErrorKind::CliffSubtractionLeavesNoSolid,
            ),
            (
                BlendFailure::NoRoom(R::CreaseAcrossTangentEdge),
                ErrorKind::CreaseAcrossTangentEdge,
            ),
            (
                BlendFailure::NoRoom(R::RailBelowResolution),
                ErrorKind::RailBelowResolution,
            ),
            (
                BlendFailure::NoRoom(R::RailPastAxis),
                ErrorKind::RailPastAxis,
            ),
            (
                BlendFailure::NoRoom(R::JoinOffsetsDiffer),
                ErrorKind::JoinOffsetsDiffer,
            ),
            (
                BlendFailure::NoRoom(R::JoinRailMissesSideEdge),
                ErrorKind::BallDoesNotFit,
            ),
            (
                BlendFailure::NoRoom(R::StripBelowResolution),
                ErrorKind::StripBelowResolution,
            ),
            (
                BlendFailure::NoRoom(R::EndPastSideEdge),
                ErrorKind::EndPastSideEdge,
            ),
            (
                BlendFailure::NoRoom(R::EndOverflowsSideEdge),
                ErrorKind::EndOverflowsSideEdge,
            ),
            (
                BlendFailure::NoRoom(R::EndPassesOverEndFace),
                ErrorKind::EndOverflowsSideEdge,
            ),
            (
                BlendFailure::NoRoom(R::EndRollsIntoSmoothEnd),
                ErrorKind::EndRollsIntoSmoothEnd,
            ),
            (
                BlendFailure::NoRoom(R::EndAtSeamVertex),
                ErrorKind::EndAtSeamVertex,
            ),
            (
                BlendFailure::NoRoom(R::TangentContinuationEndUnsupported),
                ErrorKind::TangentContinuationEnd,
            ),
            (
                BlendFailure::NoRoom(R::OverflowKeepsNothing),
                ErrorKind::OverflowKeepsNothing,
            ),
            // a weld bead's (#15129): too large, naming the size that builds
            (
                BlendFailure::NoRoom(R::LegPastFace),
                ErrorKind::FilletTooLarge,
            ),
            (
                BlendFailure::NoRoom(R::NoToeAtLeg),
                ErrorKind::FilletTooLarge,
            ),
            (
                BlendFailure::NoRoom(R::BeadCutsFace),
                ErrorKind::FilletTooLarge,
            ),
            // a weld bead not built yet: neither a defect nor a refusal
            (
                BlendFailure::WeldNotBuilt(WeldGap::BeadsMeetAtVertex),
                ErrorKind::Unsupported,
            ),
            (
                BlendFailure::WeldNotBuilt(WeldGap::ConcaveNotProved),
                ErrorKind::Unsupported,
            ),
            (
                BlendFailure::WeldNotBuilt(WeldGap::ConvexNotProved),
                ErrorKind::Unsupported,
            ),
            (
                BlendFailure::WeldNotBuilt(WeldGap::CurvedJoint),
                ErrorKind::Unsupported,
            ),
            (
                BlendFailure::WeldNotBuilt(WeldGap::FaceBeyondToe),
                ErrorKind::Unsupported,
            ),
            (
                BlendFailure::WeldNotBuilt(WeldGap::HalvesDifferAtCorner),
                ErrorKind::Unsupported,
            ),
            (
                BlendFailure::WeldNotBuilt(WeldGap::ObtuseToe),
                ErrorKind::Unsupported,
            ),
            (
                BlendFailure::WeldNotBuilt(WeldGap::StripNotProved),
                ErrorKind::Unsupported,
            ),
            (
                BlendFailure::StationDidNotConverge {
                    s: 0.42,
                    residual: Some(3e-6),
                    tolerance: 1e-9,
                    step: Some(1e-4),
                    iterations: Some(50),
                },
                ErrorKind::StationDidNotConverge,
            ),
            (BlendFailure::TrimLoopOpen, ErrorKind::TrimLeaks),
            (BlendFailure::TrimLoopDoesNotSeparate, ErrorKind::TrimLeaks),
            (BlendFailure::StageFailed, ErrorKind::StageFailed),
            (BlendFailure::Defect { why: "x" }, ErrorKind::StageFailed),
        ];
        for (cause, class) in cases {
            assert_eq!(cause.class(), class, "{cause:?}");
            let e = SolidError::blend("blend::op", cause);
            assert_eq!(e.kind(), class, "{cause:?}");
            // every cause stands in for its site's status, which the goldens read
            assert_eq!(e.upstream_status(), Some(SM_ERR), "{cause:?}");
            assert_eq!(e.is_defect(), class.is_defect(), "{cause:?}");
            assert_eq!(e.is_refusal(), class.is_refusal(), "{cause:?}");
            assert_eq!(e.sized(), class.sized(), "{cause:?}");
            assert!(!e.is_port_failure(), "{cause:?}");
        }
    }

    #[test]
    fn missing_blend_inputs_are_invalid_inputs_with_the_null_pointer_status() {
        use crate::topology::{EdgeId, EdgeuseId};
        let cases = [
            (
                BlendInput::SolverEdgeuse { rail: 0 },
                "the solver's edge use on rail 0 is missing",
            ),
            (
                BlendInput::EdgeuseEdge {
                    edgeuse: EdgeuseId::from_index(4),
                },
                "the edge use's edge (edge use 4) is missing",
            ),
            (
                BlendInput::EdgeCurve {
                    edge: EdgeId::from_index(7),
                },
                "the edge's evaluation curve (edge 7) is missing",
            ),
            (
                BlendInput::SupportSurface { rail: 1 },
                "the solver's support surface on rail 1 is missing",
            ),
            (
                BlendInput::SurfaceGenerator,
                "the solver's surface generator is missing",
            ),
        ];
        for (input, message) in cases {
            let cause = BlendFailure::InputMissing(input);
            assert_eq!(cause.class(), ErrorKind::InvalidInput);
            assert!(!cause.is_phrase() && cause.replaces_upstream_status());
            let e = SolidError::blend("blend::op", cause);
            assert_eq!(e.kind(), ErrorKind::InvalidInput);
            assert_eq!(e.sm_status(), Some(SM_ERR_NULL_POINTER));
            assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
            assert!(!e.is_defect() && !e.is_refusal() && !e.sized());
            assert_eq!(e.blend_failure(), Some(&cause));
            assert_eq!(e.to_string(), format!("blend::op: {message}"));
        }
    }

    #[test]
    fn a_quadric_readback_mismatch_names_its_measurements_and_keeps_sm_err() {
        let cause = BlendFailure::QuadricReadbackMismatch {
            distance: 0.25,
            tolerance: 0.01,
            normal_dot: 0.9,
            minimum_normal_dot: 0.99,
        };
        assert_eq!(cause.class(), ErrorKind::NotWithinTolerance);
        assert!(!cause.is_phrase() && cause.replaces_upstream_status());
        let e = SolidError::blend("blend::op", cause);
        assert_eq!(e.kind(), ErrorKind::NotWithinTolerance);
        assert_eq!(e.sm_status(), Some(SM_ERR));
        assert_eq!(e.upstream_status(), Some(SM_ERR));
        assert!(!e.is_defect() && !e.is_refusal() && !e.sized());
        assert_eq!(e.blend_failure(), Some(&cause));
        assert_eq!(
            e.to_string(),
            "blend::op: the quadric read off the support surface does not match it: distance 0.25 (tolerance 0.01), normal dot 0.9 (minimum 0.99)"
        );
    }

    fn assert_rational_cause(cause: BlendFailure, class: ErrorKind, message: &str) {
        assert_eq!(cause.class(), class);
        assert!(!cause.is_phrase() && cause.replaces_upstream_status());
        let e = SolidError::blend("blend::op", cause);
        assert_eq!(e.kind(), class);
        assert_eq!(e.sm_status(), Some(SM_ERR));
        assert_eq!(e.upstream_status(), Some(SM_ERR));
        assert!(!e.is_defect() && !e.is_refusal() && !e.sized());
        assert_eq!(e.blend_failure(), Some(&cause));
        assert_eq!(e.to_string(), format!("blend::op: {message}"));
    }

    #[test]
    fn unusable_quadric_sections_name_the_shape_and_measurements() {
        for (reason, quadratic_scale, discriminant, centered_value, class, message) in [
            (SectionShape::NoQuadraticForm, 0.0, None, None, ErrorKind::Unsupported,
             "the plane's quadric section is not a usable conic: NoQuadraticForm (quadratic scale 0, discriminant None, centred value None)"),
            (SectionShape::Empty, 1.0, Some(-336.0), None, ErrorKind::NotFound,
             "the plane's quadric section is not a usable conic: Empty (quadratic scale 1, discriminant Some(-336.0), centred value None)"),
            (SectionShape::Lines, 1.0, Some(64.0), None, ErrorKind::Degenerate,
             "the plane's quadric section is not a usable conic: Lines (quadratic scale 1, discriminant Some(64.0), centred value None)"),
            (SectionShape::Point, 1.0, None, Some(0.0), ErrorKind::Degenerate,
             "the plane's quadric section is not a usable conic: Point (quadratic scale 1, discriminant None, centred value Some(0.0))"),
        ] {
            assert_rational_cause(
                BlendFailure::SectionNotConic {
                    reason,
                    quadratic_scale,
                    discriminant,
                    centered_value,
                },
                class,
                message,
            );
        }
    }

    #[test]
    fn unavailable_nodal_arcs_name_the_reason_discriminant_and_candidates() {
        for (reason, discriminant, candidates, class, message) in [
            (NodalArc::IsolatedNode, Some(-4.0), 0, ErrorKind::Degenerate,
             "the nodal quartic has no usable arc: IsolatedNode (discriminant Some(-4.0), 0 candidates examined)"),
            (NodalArc::HigherOrderContact, Some(0.0), 0, ErrorKind::Degenerate,
             "the nodal quartic has no usable arc: HigherOrderContact (discriminant Some(0.0), 0 candidates examined)"),
            (NodalArc::BothEndsAtNode, None, 0, ErrorKind::Degenerate,
             "the nodal quartic has no usable arc: BothEndsAtNode (discriminant None, 0 candidates examined)"),
            (NodalArc::NoFiniteRegularArc, None, 4, ErrorKind::NotFound,
             "the nodal quartic has no usable arc: NoFiniteRegularArc (discriminant None, 4 candidates examined)"),
        ] {
            assert_rational_cause(
                BlendFailure::NodalArcUnavailable { reason, discriminant, candidates },
                class,
                message,
            );
        }
    }

    #[test]
    fn an_empty_curve_projection_names_its_query_point() {
        assert_rational_cause(
            BlendFailure::CurveProjectionEmpty {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            },
            ErrorKind::NotFound,
            "the edge curve has no closest-point solution for (1, 2, 3)",
        );
    }

    #[test]
    fn unavailable_rational_weights_are_unsupported_at_every_step() {
        for (step, observed, limit, message) in [
            (
                WeightStep::SegmentPartition,
                200000.0,
                100000.0,
                "the rational weights cannot be formed at SegmentPartition: observed 200000, limit 100000",
            ),
            (WeightStep::EndpointWeights, -0.5, 0.0, "the rational weights cannot be formed at EndpointWeights: observed -0.5, limit 0"),
            (WeightStep::PositiveWeights, -0.25, 6.0, "the rational weights cannot be formed at PositiveWeights: observed -0.25, limit 6"),
            (WeightStep::WeightRange, 20000.0, 10000.0, "the rational weights cannot be formed at WeightRange: observed 20000, limit 10000"),
        ] {
            assert_rational_cause(BlendFailure::RationalWeightsUnavailable { step, observed, limit }, ErrorKind::Unsupported, message);
        }
    }

    #[test]
    fn a_rational_round_out_of_tolerance_names_both_errors_and_the_tolerance() {
        assert_rational_cause(
            BlendFailure::RationalRoundOutOfTolerance { radius_error: 0.25, support_error: 0.125, tolerance: 0.01 },
            ErrorKind::NotWithinTolerance,
            "the rational round misses its definition: radius error 0.25, support error 0.125, tolerance 0.01",
        );
    }

    #[test]
    fn a_fillet_removal_refusal_is_a_refusal_no_size_decides() {
        use RemovalRefusal as R;
        let cases = [
            (R::FaceGrowsPastDomain, ErrorKind::RemovalNotExact),
            (R::CornerNeedsFittedIntersection, ErrorKind::RemovalNotExact),
            (R::SideEdgeNotStraight, ErrorKind::RemovalNotExact),
            (R::CornerOffSideLine, ErrorKind::RemovalNotExact),
            (R::TangentSurfacesDoNotMeet, ErrorKind::RemovalNotExact),
            (
                R::UnsupportedSharpSpine(BlendSpine::Conic),
                ErrorKind::RemovalNotExact,
            ),
            (R::RailTrimOutsideTolerance, ErrorKind::RemovalNotExact),
            (R::SeamTrimMissesNewVertex, ErrorKind::RemovalNotExact),
            (R::NotFourEdges, ErrorKind::NotARemovableFillet),
            (R::AdjacentEdgesTangent, ErrorKind::NotARemovableFillet),
            (R::NotOneTangentChain, ErrorKind::NotARemovableFillet),
            (R::OppositeEdgeNotTangent, ErrorKind::NotARemovableFillet),
            (R::NoTangentEdge, ErrorKind::NotARemovableFillet),
            (R::ChamferSidesAmbiguous, ErrorKind::NotARemovableFillet),
            (R::ChamferSidesUndecided, ErrorKind::NotARemovableFillet),
            (
                R::ChamferNeighboursNotCoaxial,
                ErrorKind::NotARemovableFillet,
            ),
            (R::EdgeWithoutTwoVertices, ErrorKind::NotARemovableFillet),
            (R::EdgeNotBetweenTwoFaces, ErrorKind::NotARemovableFillet),
            (R::TangentFaceNotBSpline, ErrorKind::NotARemovableFillet),
            (R::EndFaceNotBSpline, ErrorKind::NotARemovableFillet),
            (R::NotARing, ErrorKind::NotARemovableFillet),
            (R::MoreThanTwoRails, ErrorKind::NotARemovableFillet),
            (R::RailsNotBetweenTwoFaces, ErrorKind::NotARemovableFillet),
            (R::SeamDoesNotJoinRails, ErrorKind::NotARemovableFillet),
            (R::RailVertexHasOtherEdges, ErrorKind::NotARemovableFillet),
            (R::SeamCrossesSharpEdgeTwice, ErrorKind::NotARemovableFillet),
            (R::SeamsCrossApart, ErrorKind::NotARemovableFillet),
            (R::SeamHasMoreThanTwoTrims, ErrorKind::NotARemovableFillet),
            (R::SeamHasNoOwnTrim, ErrorKind::NotARemovableFillet),
        ];
        for (reason, class) in cases {
            let cause = BlendFailure::RemovalRefused(reason);
            assert_eq!(cause.class(), class, "{reason:?}");
            assert!(!cause.is_phrase() && cause.replaces_upstream_status());
            let e = SolidError::blend("blend::fillet_removal", cause);
            assert_eq!(e.kind(), class, "{reason:?}");
            // the status the C++ reports stays, for the goldens
            assert_eq!(e.upstream_status(), Some(SM_ERR), "{reason:?}");
            assert!(e.is_refusal() && !e.is_defect() && !e.sized(), "{reason:?}");
        }
        assert_eq!(
            SolidError::blend(
                "blend::fillet_removal",
                BlendFailure::RemovalRefused(R::FaceGrowsPastDomain)
            )
            .to_string(),
            "blend::fillet_removal: removal_not_exact: FaceGrowsPastDomain"
        );
    }

    #[test]
    fn a_corner_shape_not_built_is_unsupported_with_its_sites_status() {
        use CornerShape as S;
        let shapes = [
            (S::MoreThanFourEdges, SM_ERR),
            (S::BlendedEdgeOffRing, SM_ERR),
            (S::RingEdgesShareNoFace, SM_ERR_NULL_POINTER),
            (S::RingFaceRepeated, SM_ERR),
            (S::BevelNotOfThreeEdges, SM_ERR),
            (S::NoConvexSideEdge, SM_ERR_NULL_POINTER),
            (S::RingEdgeOffClosedBlendFaces, SM_ERR),
            (S::SideEdgeNotBesideBlend, SM_ERR_NULL_POINTER),
            (S::EndSideEdgesShareNoFace, SM_ERR),
            (S::EdgeNotBetweenTwoFaces, SM_ERR),
            (S::EndFaceIsBlendFace, SM_ERR),
            (S::SeamCapEndFaceNotExtended, SM_ERR),
        ];
        for (shape, status) in shapes {
            let cause = BlendFailure::CornerShapeNotBuilt(shape);
            assert!(!cause.is_phrase() && cause.replaces_upstream_status());
            let e = SolidError::blend("blend::fillet_corner::topology", cause);
            assert_eq!(e.kind(), ErrorKind::Unsupported, "{shape:?}");
            assert_eq!(e.upstream_status(), Some(status), "{shape:?}");
            assert!(!e.is_defect(), "{shape:?}");
        }
        assert_eq!(
            SolidError::blend(
                "blend::op",
                BlendFailure::CornerShapeNotBuilt(S::MoreThanFourEdges)
            )
            .to_string(),
            "blend::op: unsupported: MoreThanFourEdges"
        );
        let drop = BlendFailure::CornerPointDropUnresolved { solutions: 2 };
        assert!(!drop.is_phrase() && drop.replaces_upstream_status());
        let e = SolidError::blend("blend::op", drop);
        assert_eq!(e.kind(), ErrorKind::NotFound);
        assert_eq!(e.upstream_status(), Some(SM_ERR));
        assert!(!e.is_defect());
    }

    #[test]
    fn a_corner_patch_not_made_takes_its_misss_class_and_status() {
        use CornerPatchMiss as M;
        use ErrorKind as K;
        let misses = [
            (M::VariableRadiusNotFourSides, K::Unsupported, SM_ERR),
            (
                M::VariableRadiusWithoutInterpolation,
                K::Unsupported,
                SM_ERR,
            ),
            (M::VariableRadiusSideNotCrossSection, K::Unsupported, SM_ERR),
            (M::VariableRadiusGeneratorsDiffer, K::Unsupported, SM_ERR),
            (M::VariableRadiusBlendCurvesDiffer, K::Unsupported, SM_ERR),
            (
                M::CrossSectionWithoutCentreLine,
                K::Unsupported,
                SM_ERR_NULL_POINTER,
            ),
            (M::CentreLineFootNotUnique, K::NotFound, SM_ERR),
            (M::CrossSectionRadiusVaries, K::Unsupported, SM_ERR),
            (
                M::CrossSectionEndsAligned,
                K::Degenerate,
                SM_ERR_INVALID_INPUT,
            ),
            (M::OppositeEdgeNotCrossSection, K::Unsupported, SM_ERR),
            (M::RailNotNamedByItsGeometry, K::Unsupported, SM_ERR),
            (M::NoRailAtInterpolationStart, K::NotFound, SM_ERR),
            (M::OppositeFootNotUnique, K::NotFound, SM_ERR),
            (M::OppositeEndsNotAcrossFillet, K::Unsupported, SM_ERR),
            (
                M::OppositeNormalVanished,
                K::Degenerate,
                SM_ERR_INVALID_INPUT,
            ),
            (M::LinearOppositeFillet, K::Unsupported, SM_ERR),
            (M::OppositeRadiusNotLarger, K::Unsupported, SM_ERR),
            (M::VariableRadiusReSolveFailed, K::Failed, SM_ERR),
            (M::RailRailCurveCrossesCorner, K::Unsupported, SM_ERR),
            (M::RailLeavesOppositeFillet, K::Unsupported, SM_ERR),
            (
                M::CurveNotBSpline { kind: "offset" },
                K::Unsupported,
                SM_ERR,
            ),
            (
                M::TooFewBoundaryCurves { curves: 3 },
                K::Unsupported,
                SM_ERR,
            ),
            (M::FaceNotMade, K::Failed, SM_ERR),
            (
                M::MixedCornerNotFourEdges { edges: 3 },
                K::Unsupported,
                SM_ERR,
            ),
            (
                M::ExtendedEdgeDropNotOneCurve { curves: 2 },
                K::NotFound,
                SM_ERR,
            ),
            (M::GapPatchNotFourEdges { edges: 3 }, K::Unsupported, SM_ERR),
            (M::RevolutionMajorNotArc, K::Unsupported, SM_ERR),
            (M::RevolutionOppositeNotArc, K::Unsupported, SM_ERR),
            (M::RevolutionArcsDiffer, K::Unsupported, SM_ERR),
            (M::RevolutionMissesOtherCurve, K::Unsupported, SM_ERR),
            (
                M::PlanarPatchPointCount { points: 5 },
                K::Unsupported,
                SM_ERR,
            ),
            (
                M::RailRailCurveFootNotUnique { solutions: 2 },
                K::NotFound,
                SM_ERR,
            ),
            (M::VertexGeometryNotCalculated, K::Failed, SM_ERR),
            (M::EdgeGeometryNotCalculated, K::Failed, SM_ERR),
            (M::SeamPointOffSideEdges, K::NotFound, SM_ERR),
            (M::SeamCapPartNormalVanished, K::Degenerate, SM_ERR),
            (M::ConstantRadiusNotThreeSides, K::Unsupported, SM_ERR),
            (M::ConstantRadiusSideNotCrossSection, K::Unsupported, SM_ERR),
            (M::ConstantRadiusBaseNotArc, K::Unsupported, SM_ERR),
            (
                M::ConstantRadiusFootNotUnique { solutions: 0 },
                K::NotFound,
                SM_ERR,
            ),
            (M::ConstantRadiusGeneratorsDiffer, K::Unsupported, SM_ERR),
            (M::ConstantRadiusBlendCurvesDiffer, K::Unsupported, SM_ERR),
            (M::ConstantRadiusLinearGenerator, K::Unsupported, SM_ERR),
            (M::ConstantRadiusReSolveFailed, K::Failed, SM_ERR),
            (M::OrientationPointOffSurface, K::NotFound, SM_ERR),
        ];
        for (miss, kind, status) in misses {
            let cause = BlendFailure::CornerPatchNotMade(miss);
            assert!(!cause.is_phrase() && cause.replaces_upstream_status());
            let e = SolidError::blend("blend::fillet_corner", cause);
            assert_eq!(e.kind(), kind, "{miss:?}");
            assert_eq!(e.upstream_status(), Some(status), "{miss:?}");
            assert!(!e.is_defect() && !e.is_refusal(), "{miss:?}");
        }
        assert_eq!(
            SolidError::blend(
                "blend::op",
                BlendFailure::CornerPatchNotMade(M::TooFewBoundaryCurves { curves: 3 })
            )
            .to_string(),
            "blend::op: unsupported: TooFewBoundaryCurves { curves: 3 }"
        );
    }

    /// A corner step's check of the corner a caller gives it is invalid input, never a
    /// defect, with the status of the site it replaces and the entity it names.
    #[test]
    fn a_corner_input_invalid_is_invalid_input_with_its_sites_status() {
        use crate::blend::ids::FilletCornerKind;
        use CornerInput as I;
        let inputs = [
            (
                I::FilletedEdgeUsesNotGiven {
                    kind: FilletCornerKind::NByTwo,
                },
                SM_ERR_NULL_POINTER,
            ),
            (
                I::FilletedEdgeUsesNotTwo {
                    kind: FilletCornerKind::NByTwo,
                    given: 1,
                },
                SM_ERR,
            ),
            (I::NoRailXEdgeUseVertex, SM_ERR_NULL_POINTER),
            (I::VertexNotRailXRail, SM_ERR),
            (I::EdgeUseWithoutFilletGeometry, SM_ERR_NULL_POINTER),
            (I::EdgeWithoutCurve, SM_ERR_NULL_POINTER),
            (I::MixedCornerWithoutOnEdgeEdge, SM_ERR_NULL_POINTER),
            (I::MixedCornerWithoutOnExtendedEdgeEdge, SM_ERR_NULL_POINTER),
            (I::MixedCornerEdgesDoNotMeet, SM_ERR),
            (I::MixedCornerVertexNotInCorner, SM_ERR),
            (I::EdgeEndNotSet, SM_ERR_NULL_POINTER),
            (I::SqueezedEdgeKeepsBothVertices, SM_ERR),
            (I::EdgeNotInCorner, SM_ERR),
            (I::VertexNotInCorner, SM_ERR),
            (I::VertexUseWithoutEdgeParameter, SM_ERR_NULL_POINTER),
            (I::NoOtherCornerVertex, SM_ERR_NULL_POINTER),
            (I::EdgeWithoutVertex, SM_ERR_NULL_POINTER),
            (I::SeamCapLoopOpen, SM_ERR),
            (I::TurnRingWithoutSideEdgeUse, SM_ERR_NULL_POINTER),
            (I::TurnRoundsShareNoFace, SM_ERR_NULL_POINTER),
            (
                I::TurnWithoutTwoBlendedEdgeUses { given: 1 },
                SM_ERR_NULL_POINTER,
            ),
        ];
        for (input, status) in inputs {
            let cause = BlendFailure::CornerInputInvalid {
                input,
                entity: None,
            };
            assert!(!cause.is_phrase() && cause.replaces_upstream_status());
            let e = SolidError::blend("blend::fillet_corner", cause);
            assert_eq!(e.kind(), ErrorKind::InvalidInput, "{input:?}");
            assert_eq!(e.upstream_status(), Some(status), "{input:?}");
            assert!(!e.is_defect(), "{input:?}");
            assert_eq!(e.entity(), None, "{input:?}");
        }
        // the failure takes the entity from the cause, with no `at` of its own
        let at = EntityRef::Edge(crate::topology::EdgeId::from_index(3));
        let e = SolidError::blend(
            "blend::op",
            BlendFailure::CornerInputInvalid {
                input: I::EdgeWithoutCurve,
                entity: Some(at),
            },
        );
        assert_eq!(e.entity(), Some(at));
        assert_eq!(
            e.to_string(),
            "blend::op: invalid_input: the fillet corner given: EdgeWithoutCurve (edge 3)"
        );
        // the links other routines read too are the fillet set-up's, with its statuses
        let link = BlendFailure::FilletSetUpInvalid(FilletSetUp::PrimaryEdgeUse);
        assert!(!link.is_phrase() && link.replaces_upstream_status());
        let e = SolidError::blend("blend::op", link);
        assert_eq!(e.kind(), ErrorKind::InvalidInput);
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
        assert!(!e.is_defect());
        assert_eq!(
            e.to_string(),
            "blend::op: invalid_input: a fillet edge has no primary edge use"
        );
    }

    #[test]
    fn only_a_stage_failure_built_on_purpose_is_a_defect() {
        // a refusal not yet on the record, as `record_no_room` returns it: a phrase cause
        let refusal = SolidError::blend_failed(
            "blend::fillet_executive::p3",
            "the blend is too large for its faces",
        );
        assert_eq!(refusal.kind(), ErrorKind::Failed);
        assert!(!refusal.is_defect() && !refusal.is_refusal() && !refusal.sized());
        let missing = SolidError::blend_missing("blend::op", "the edge use's edge");
        assert_eq!(missing.kind(), ErrorKind::Missing);
        assert!(!missing.is_defect() && !missing.is_refusal());
        // a phrase cause passing on an offset status keeps that status's kind but is still not
        // classed
        let passed = SolidError::blend(
            "blend::op",
            BlendFailure::PassedOn {
                what: "x",
                status: crate::error::SM_ERR_OFFSET_WALLS_TOUCH,
            },
        );
        assert_eq!(passed.kind(), ErrorKind::OffsetWallsTouch);
        assert!(!passed.is_defect() && !passed.is_refusal());
        // a stage failure built on purpose is class 127, a defect
        let stage = SolidError::blend("blend::op", BlendFailure::StageFailed);
        assert_eq!(stage.kind(), ErrorKind::StageFailed);
        assert_eq!(stage.kind().code(), 127);
        assert!(stage.is_defect() && !stage.is_refusal() && !stage.sized());
    }

    /// A reviewed defect is of class 127 with the stage failure's status, and says why.
    #[test]
    fn a_reviewed_defect_is_class_127_with_its_reason() {
        let why =
            "the station solve was started off its own previous station, which it never leaves";
        let defect = BlendFailure::Defect { why };
        assert!(!defect.is_phrase() && defect.replaces_upstream_status());
        for status in [SM_ERR, SM_ERR_NULL_POINTER] {
            let e = Failure::new("blend::op", defect)
                .with_status(status)
                .into_error();
            super::super::tests::assert_defect(
                &e,
                &Failure::new("blend::op", BlendFailure::StageFailed)
                    .with_status(status)
                    .into_error(),
                "blend::op",
                status,
                &format!("blend::op: stage_failed: {why}"),
            );
            assert_eq!(e.blend_failure(), Some(&defect));
        }
        assert_eq!(
            SolidError::blend("blend::op", defect).sm_status(),
            Some(SM_ERR)
        );
    }

    /// One of each cause the fillet geometry's `p2.rs` names (TE-B-02, #19810).
    fn fillet_geom_p2_causes() -> [BlendFailure; 16] {
        let face = crate::topology::FaceId::from_index(3);
        [
            BlendFailure::ArcLengthNotConverged {
                start: 0.0,
                length: 2.5,
                stopped_at: 0.5,
            },
            BlendFailure::SrfSrfHeadingNotFollowed,
            BlendFailure::SrfSrfNoCurveThroughEnds { candidates: 2 },
            BlendFailure::IntersectionCurveNotBSpline { kind: "SmIsoCurve" },
            BlendFailure::IntersectionCurveHasNoUvCurve { on_second: true },
            BlendFailure::RailCrossingNotConverged { face },
            BlendFailure::SideEdgeChainPastBound { steps: 64 },
            BlendFailure::RailEndMissesSideEdge {
                edge: crate::topology::EdgeId::from_index(7),
            },
            BlendFailure::JoinSectionNotConverged { blend: 1 },
            BlendFailure::JoinBlendsRollOffSection,
            BlendFailure::SetBackFootNotUnique { feet: 2 },
            BlendFailure::MateFaceSurfaceNotBSpline {
                face,
                kind: "SmOffsetSurface",
            },
            BlendFailure::InterpolantDropsToCurves { face, curves: 0 },
            BlendFailure::SplitFaceNotGiven,
            BlendFailure::FilletVertexWithoutCorner,
            BlendFailure::FilletSetUpInvalid(FilletSetUp::SolverOffsetSurface),
        ]
    }

    /// The fillet solver causes the fillet geometry's `p2.rs` raises (copied from #20715 and
    /// #20732): the caller's input, status `SM_ERR_NULL_POINTER` by default, never a phrase,
    /// a defect or a refusal.
    #[test]
    fn the_fillet_geometry_p2_solver_causes_are_the_callers_input() {
        let fillet_geom = crate::blend::ids::FilletGeomId(2);
        let cases = [
            (
                SolverFailure::EdgeUseWithoutFace,
                "an edge use of the body has no face",
            ),
            (
                SolverFailure::SolverEdgeUseMissing { index: 1 },
                "the solver has no edge use 1 of the edge to fillet",
            ),
            (
                SolverFailure::FilletGeomWithoutSolver { fillet_geom },
                "fillet geometry FilletGeomId(2) names no fillet solver",
            ),
        ];
        for (solver, message) in cases {
            let cause = BlendFailure::Solver(solver);
            assert_eq!(cause.class(), ErrorKind::InvalidInput, "{cause:?}");
            assert!(!cause.is_phrase() && cause.replaces_upstream_status());
            assert_eq!(cause.comparison_status(), SM_ERR_NULL_POINTER);
            let e = SolidError::blend_solver("blend::op", solver);
            assert_eq!(e.kind(), ErrorKind::InvalidInput);
            assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
            assert!(!e.is_defect() && !e.is_refusal(), "{e:?}");
            assert_eq!(e.to_string(), format!("blend::op: {message}"));
        }
    }

    /// The causes of the fillet geometry's `p2.rs` (TE-B-02, #19810): each class, status and
    /// message; none a phrase, a defect or a refusal, and each stands in for its status.
    #[test]
    fn the_fillet_geometry_p2_causes_keep_their_status_and_name_their_class() {
        use ErrorKind as K;
        let expected = [
            (
                K::NotConverged,
                SM_ERR_NOT_CONVERGING,
                "the search for the parameter 2.5 along the curve from 0 stopped at 0.5",
            ),
            (
                K::NotFound,
                SM_ERR,
                "no intersection curve through the points leaves the start along the heading given",
            ),
            (
                K::NotFound,
                SM_ERR,
                "none of the 2 intersection curves passes through the end points",
            ),
            (
                K::Unsupported,
                SM_ERR,
                "the intersection curve is a SmIsoCurve, which has no B-spline form",
            ),
            (
                K::Unsupported,
                SM_ERR,
                "the intersection curve has no UV curve on the second surface",
            ),
            (
                K::NotConverged,
                SM_ERR,
                "the local solve of the two rails' crossing on the face FaceId(3) stopped without finding it",
            ),
            (
                K::Unsupported,
                SM_ERR,
                "the rail's end was not found within 64 side edges",
            ),
            (
                K::NotFound,
                SM_ERR,
                "the rail meets the side edge EdgeId(7) nowhere",
            ),
            (
                K::NotConverged,
                SM_ERR,
                "the solve for blend 1's ball in the Join's section plane stopped without a ball",
            ),
            (
                K::Unsupported,
                SM_ERR,
                "no blend of the Join rolls on the two faces its shared section ends on",
            ),
            (
                K::Unsupported,
                SM_ERR,
                "the set-back section's point has 2 closest points on the offset surface, not one",
            ),
            (
                K::Unsupported,
                SM_ERR_NULL_POINTER,
                "the face FaceId(3) has a SmOffsetSurface surface, which is not of a B-spline class: no point or curve is built on it",
            ),
            (
                K::Unsupported,
                SM_ERR,
                "the curve between the rails' ends drops onto face FaceId(3) as 0 UV curves, not one",
            ),
            (
                K::InvalidInput,
                SM_ERR_NULL_POINTER,
                "the face that was split or the new face was not given",
            ),
            (
                K::InvalidInput,
                SM_ERR_NULL_POINTER,
                "the fillet vertex has no fillet corner",
            ),
            (
                K::InvalidInput,
                SM_ERR_NULL_POINTER,
                "a fillet solver lacks one of its two offset surfaces",
            ),
        ];
        for (cause, (class, status, message)) in fillet_geom_p2_causes().into_iter().zip(expected) {
            assert_eq!(cause.class(), class, "{cause:?}");
            assert!(
                !cause.is_phrase() && cause.replaces_upstream_status(),
                "{cause:?}"
            );
            assert_eq!(cause.comparison_status(), status, "{cause:?}");
            let e = SolidError::blend("blend::op", cause);
            assert_eq!(e.kind(), class, "{cause:?}");
            assert_eq!(e.blend_failure(), Some(&cause));
            assert_eq!(e.upstream_status(), Some(status), "{cause:?}");
            assert_eq!(super::super::upstream_status(&e), Some(status), "{cause:?}");
            assert!(!e.is_defect() && !e.is_refusal() && !e.sized(), "{cause:?}");
            assert_eq!(e.to_string(), format!("blend::op: {class}: {message}"));
        }
    }

    /// A named cause of the fillet geometry's parts 1 and 3: its class, its status, whether it
    /// is a defect, and its message.
    fn assert_fillet_geom_cause(
        cause: BlendFailure,
        class: ErrorKind,
        status: i32,
        defect: bool,
        message: &str,
    ) {
        assert_eq!(cause.class(), class);
        assert!(!cause.is_phrase() && cause.replaces_upstream_status());
        let e = SolidError::blend("blend::op", cause);
        assert_eq!(e.kind(), class);
        assert_eq!(e.blend_failure(), Some(&cause));
        assert_eq!(e.upstream_status(), Some(status));
        assert_eq!(e.is_defect(), defect);
        assert!(!e.is_refusal() && !e.sized());
        assert_eq!(e.to_string(), format!("blend::op: {class}: {message}"));
    }

    #[test]
    fn the_fillet_geometry_searches_and_kinds_are_named() {
        use crate::topology::{EdgeId, FaceId};
        let edge = EdgeId::from_index(4);
        let face = FaceId::from_index(6);
        assert_fillet_geom_cause(
            BlendFailure::CliffSurfaceMissesEdge {
                edge,
                tolerance: 0.25,
            },
            ErrorKind::NotFound,
            SM_ERR,
            false,
            &format!(
                "the cliff's fillet surface does not cross the edge {edge:?}'s curve within 0.25"
            ),
        );
        assert_fillet_geom_cause(
            BlendFailure::FilletEdgeMatchesNoBrepEdge { candidates: 3 },
            ErrorKind::NotFound,
            SM_ERR,
            false,
            "the fillet edge matches none of the 3 edges of the fillet B-rep",
        );
        assert_fillet_geom_cause(
            BlendFailure::MateFaceSurfaceNotBSpline {
                face,
                kind: "SmOffsetSurface_TYPE",
            },
            ErrorKind::Unsupported,
            SM_ERR_NULL_POINTER,
            false,
            &format!("the face {face:?} has a SmOffsetSurface_TYPE surface, which is not of a B-spline class: no point or curve is built on it"),
        );
        assert_fillet_geom_cause(
            BlendFailure::RailCrossingNotConverged { face },
            ErrorKind::NotConverged,
            SM_ERR,
            false,
            &format!("the local solve of the two rails' crossing on the face {face:?} stopped without finding it"),
        );
        assert_fillet_geom_cause(
            BlendFailure::FilletsMeetInNoCurve { tolerance: 0.5 },
            ErrorKind::NotFound,
            SM_ERR,
            false,
            "the two fillet surfaces' intersection found no curve within 0.5",
        );
        assert_fillet_geom_cause(
            BlendFailure::FilletEndOffIntersectionCurve {
                at_end: true,
                tolerance: 0.5,
            },
            ErrorKind::NotFound,
            SM_ERR,
            false,
            "the fillet-by-fillet edge's end vertex does not drop onto the edge's curve within 0.5",
        );
        assert_fillet_geom_cause(
            BlendFailure::TraceMissesRailEnd {
                missed: 1,
                points: 4,
            },
            ErrorKind::NotFound,
            SM_ERR,
            false,
            "the fillet surface's trace missed 1 of its 4 rail-end points",
        );
    }

    /// A fillet-by-fillet edge with neither end placed takes its class from the statuses its
    /// end vertices were left with: no side edge use met first, then a solver that did not
    /// converge, else a defect.
    #[test]
    fn unplaced_fillet_by_fillet_ends_take_their_vertices_class() {
        use FilStatus as S;
        for (start, end, class, defect) in [
            (S::NoIntRailEu, S::Unprocessed, ErrorKind::NotFound, false),
            (
                S::SolverNotConverge,
                S::NoIntRailEu,
                ErrorKind::NotFound,
                false,
            ),
            (
                S::Unprocessed,
                S::SolverNotConverge,
                ErrorKind::NotConverged,
                false,
            ),
            (S::Unprocessed, S::Failure, ErrorKind::StageFailed, true),
        ] {
            assert_fillet_geom_cause(
                BlendFailure::FilletXFilletEndsUnplaced { start, end },
                class,
                SM_ERR,
                defect,
                &format!("neither end vertex of the fillet-by-fillet edge is placed (start {start:?}, end {end:?})"),
            );
        }
    }

    fn assert_plane_curve_cause(cause: BlendFailure, class: ErrorKind, message: &str) {
        assert_eq!(cause.class(), class);
        assert!(!cause.is_phrase());
        assert!(cause.replaces_upstream_status());
        assert_eq!(cause.comparison_status(), SM_ERR);
        let e = SolidError::blend("blend::op", cause);
        assert_eq!(e.kind(), class);
        assert_eq!(e.operation(), "blend::op");
        assert_eq!(e.blend_failure(), Some(&cause));
        assert_eq!(e.sm_status(), Some(SM_ERR));
        assert_eq!(e.upstream_status(), Some(SM_ERR));
        assert_eq!(e.is_defect(), class.is_defect());
        assert!(!e.is_refusal() && !e.sized());
        assert_eq!(e.to_string(), format!("blend::op: {class}: {message}"));
    }

    /// TE-B-03 (#19811): the causes of the fillet geometry's part 4 keep the status of the
    /// `SER`/`NER` they replace, take their class from the cause and word their numbers.
    #[test]
    fn the_fillet_corner_geometry_causes_keep_their_status_and_name_their_numbers() {
        use crate::topology::{EdgeId, FaceId};
        let face = FaceId::from_index(3);
        let cases: [(BlendFailure, ErrorKind, i32, &str); 21] = [
            (
                BlendFailure::SeamCornersBothCut,
                ErrorKind::Unsupported,
                SM_ERR,
                "neither end of the seam curves is at a corner of the closed surface: both ends cut off",
            ),
            (
                BlendFailure::SeamCutOffRib { tolerance: 1e-6 },
                ErrorKind::NotFound,
                SM_ERR,
                "the seam's cut end does not drop onto the seam's rib within 0.000001",
            ),
            (
                BlendFailure::UvCurveEndOffSurface {
                    start: false,
                    end: true,
                    tolerance: 0.5,
                },
                ErrorKind::NotFound,
                SM_ERR,
                "the UV trim curve's end does not drop onto the surface (last tolerance 0.5)",
            ),
            (
                BlendFailure::UvCurveEndsUnresolved {
                    start_solutions: 1,
                    end_solutions: 3,
                },
                ErrorKind::Unsupported,
                SM_ERR,
                "the UV trim curve's ends drop onto the surface 1 and 3 times, which no curve is built for",
            ),
            (
                BlendFailure::UvCurveSurfaceNotBSpline {
                    face: Some(face),
                    kind: "SmPlane",
                },
                ErrorKind::Unsupported,
                SM_ERR_NULL_POINTER,
                "the UV curve's surface of face FaceId(3) is a SmPlane surface, which is not of a \
                 B-spline class",
            ),
            (
                BlendFailure::UvCurveSurfaceNotBSpline {
                    face: None,
                    kind: "SmPlane",
                },
                ErrorKind::Unsupported,
                SM_ERR_NULL_POINTER,
                "the UV curve's surface is a SmPlane surface, which is not of a B-spline class",
            ),
            (
                BlendFailure::MateFaceSurfaceNotBSpline {
                    face,
                    kind: "SmPlane",
                },
                ErrorKind::Unsupported,
                SM_ERR_NULL_POINTER,
                "the face FaceId(3) has a SmPlane surface, which is not of a B-spline class: no \
                 point or curve is built on it",
            ),
            (
                BlendFailure::CurveWithoutNet {
                    edge: Some(EdgeId::from_index(2)),
                    kind: "SmCircle",
                },
                ErrorKind::Unsupported,
                SM_ERR,
                "the curve of edge EdgeId(2) is a SmCircle curve, which is not of a B-spline class",
            ),
            (
                BlendFailure::CornerSurfacesNotIntersected,
                ErrorKind::Failed,
                SM_ERR,
                "the intersection of the corner's surfaces failed",
            ),
            (
                BlendFailure::CornerCurvesDoNotMeet,
                ErrorKind::NotFound,
                SM_ERR,
                "the corner's two intersection curves do not cross",
            ),
            (
                BlendFailure::CornerCurvesMeetMoreThanOnce { crossings: 2 },
                ErrorKind::Unsupported,
                SM_ERR,
                "the corner's two intersection curves cross 2 times, not once",
            ),
            (
                BlendFailure::IntersectionEndsOffFace { face },
                ErrorKind::NotFound,
                SM_ERR,
                "neither end of the intersection curve is on face FaceId(3)",
            ),
            (
                BlendFailure::RailMissesEndSurface { tolerance: 0.25 },
                ErrorKind::NotFound,
                SM_ERR,
                "the rail does not cross the end face's surface within 0.25",
            ),
            (
                BlendFailure::NoVertexGiven,
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
                "no vertex given",
            ),
            (
                BlendFailure::FilletSetUpInvalid(FilletSetUp::RadialEdgeUse),
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
                "an edge use of a side edge has no radial edge use",
            ),
            (
                BlendFailure::FilletSetUpInvalid(FilletSetUp::EdgeUseGeom),
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
                "an edge use of a fillet edge other than a cross-section spans no fillet geometry",
            ),
            (
                BlendFailure::FilletVertexWithoutCorner,
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
                "the fillet vertex has no fillet corner",
            ),
            (
                BlendFailure::FilletSetUpInvalid(FilletSetUp::VertexEndRib),
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
                "a fillet vertex at a fillet's end has no end rib",
            ),
            (
                BlendFailure::NeighbourVertexNotProcessed {
                    vertex: crate::topology::VertexId::from_index(5),
                },
                ErrorKind::InvalidInput,
                SM_ERR,
                "the corner's neighbouring fillet vertex 5 is not processed yet",
            ),
            (
                BlendFailure::RailNotBlending {
                    rail: EdgeId::from_index(6),
                },
                ErrorKind::InvalidInput,
                SM_ERR,
                "rail 6 of the blending geometry is not a blending rail",
            ),
            (
                BlendFailure::SeamSurfaceNotClosed,
                ErrorKind::InvalidInput,
                SM_ERR,
                "the surface whose seam curves are asked for is not closed",
            ),
        ];
        for (cause, class, status, message) in cases {
            assert_eq!(cause.class(), class, "{cause:?}");
            assert!(!cause.is_phrase() && cause.replaces_upstream_status());
            assert_eq!(cause.comparison_status(), status, "{cause:?}");
            let e = SolidError::blend("blend::op", cause);
            assert_eq!(e.kind(), class);
            assert_eq!(e.upstream_status(), Some(status), "{cause:?}");
            assert_eq!(e.blend_failure(), Some(&cause));
            assert_eq!(e.to_string(), format!("blend::op: {class}: {message}"));
        }
        // a failed corner intersection reads as the error it chains
        let refusal = SolidError::blend("blend::ssi", BlendFailure::CornerCurvesDoNotMeet);
        let chained = Failure::new("blend::op", BlendFailure::CornerSurfacesNotIntersected)
            .caused_by(refusal)
            .into_error();
        assert_eq!(chained.upstream_status(), Some(SM_ERR));
        let defect = SolidError::blend("blend::ssi", BlendFailure::Defect { why: "x" });
        let chained = Failure::new("blend::op", BlendFailure::CornerSurfacesNotIntersected)
            .caused_by(defect)
            .into_error();
        assert!(chained.is_defect());
    }

    #[test]
    fn a_plane_curve_touch_names_its_station() {
        assert_plane_curve_cause(
            BlendFailure::PlaneCurveTouches { u: 0.25, v: 0.5 },
            ErrorKind::Degenerate,
            "the surface touches the plane at (u, v) = (0.25, 0.5): the crossing has no direction",
        );
    }

    #[test]
    fn a_side_edge_without_tangent_is_a_refusal_no_size_decides() {
        let edge = crate::topology::EdgeId::from_index(3);
        let cause = BlendFailure::SideEdgeTangentVanishes { edge, t: 0.5 };
        assert_eq!(cause.class(), ErrorKind::SideEdgeDegenerate);
        assert!(!cause.is_phrase() && cause.replaces_upstream_status());
        let e = Failure::new("blend::op", cause)
            .at(EntityRef::Edge(edge))
            .into_error();
        assert_eq!(e.kind(), ErrorKind::SideEdgeDegenerate);
        assert_eq!(e.blend_failure(), Some(&cause));
        assert_eq!(e.upstream_status(), Some(SM_ERR));
        assert_eq!(e.entity(), Some(EntityRef::Edge(edge)));
        assert!(e.is_refusal() && !e.is_defect() && !e.sized());
        assert_eq!(
            e.to_string(),
            format!(
                "blend::op: side_edge_degenerate: the side edge {edge:?}'s curve has no tangent at t = 0.5, where the fillet's end meets it (edge 3)"
            )
        );
    }

    /// A named cause of p6's (empty search or construction not built): its class, its
    /// status, neither a defect nor a refusal, and its message.
    fn assert_named_cause(cause: BlendFailure, class: ErrorKind, status: i32, message: &str) {
        assert_eq!(cause.class(), class);
        assert!(!cause.is_phrase() && cause.replaces_upstream_status());
        let e = SolidError::blend("blend::op", cause);
        assert_eq!(e.kind(), class);
        assert_eq!(e.blend_failure(), Some(&cause));
        assert_eq!(e.upstream_status(), Some(status));
        assert!(!e.is_defect() && !e.is_refusal() && !e.sized());
        assert_eq!(e.to_string(), format!("blend::op: {class}: {message}"));
    }

    #[test]
    fn the_fillet_edge_searches_and_missing_constructions_are_named() {
        use crate::topology::{EdgeId, EdgeuseId, FaceId, VertexId};
        let face = FaceId::from_index(2);
        let vertex = VertexId::from_index(5);
        assert_named_cause(
            BlendFailure::BlendingRailEndOffFace {
                face,
                vertex,
                at_end: true,
                tolerance: 0.25,
            },
            ErrorKind::NotFound,
            SM_ERR,
            &format!(
                "the blending rail's end vertex {vertex:?} is not on its face {face:?} within 0.25"
            ),
        );
        assert_named_cause(
            BlendFailure::BlendingRailOffFace {
                face,
                tolerance: 0.5,
            },
            ErrorKind::NotFound,
            SM_ERR,
            &format!(
                "the blending rail's curve does not drop onto its bilinear face {face:?} within 0.5"
            ),
        );
        let edge = EdgeId::from_index(7);
        let edgeuse = EdgeuseId::from_index(9);
        assert_named_cause(
            BlendFailure::SideEdgeOffRailFace { edge, edgeuse },
            ErrorKind::NotFound,
            SM_ERR_NULL_POINTER,
            &format!(
                "the side edge {edge:?} has no use on the face of the edge use {edgeuse:?} the rail ends on, nor on the face across it"
            ),
        );
        assert_named_cause(
            BlendFailure::SideEdgeCurveNotBSpline {
                edge,
                kind: "SmOffsetCurve_TYPE",
            },
            ErrorKind::Unsupported,
            SM_ERR,
            &format!(
                "the edge {edge:?}'s curve is a SmOffsetCurve_TYPE, which is not of a B-spline class: no fillet edge is copied from it"
            ),
        );
        assert_named_cause(
            BlendFailure::FilletEndVertexOffSideEdge {
                at_end: false,
                class: crate::intersect::point_class::PointClassType::Vertex,
            },
            ErrorKind::Unsupported,
            SM_ERR,
            "the fillet end's start vertex is classified to Vertex, not to a side edge use: no fillet end is built there",
        );
        assert_named_cause(
            BlendFailure::SqueezeEndNotRailEdgeuse {
                vertex_type: crate::blend::ids::FilletVertexType::Mate,
            },
            ErrorKind::Unsupported,
            SM_ERR,
            "the set-back rail to squeeze ends at a Mate vertex, not a rail/edge-use vertex: no squeeze is built there",
        );
    }

    #[test]
    fn a_plane_curve_end_off_names_the_end_and_distance_when_found() {
        for (at_end, end) in [(false, "start"), (true, "end")] {
            for (distance, detail) in [
                (Some(0.125), " by 0.125"),
                (None, ": the drop or projection found no point"),
            ] {
                assert_plane_curve_cause(
                    BlendFailure::PlaneCurveEndOff { at_end, distance },
                    ErrorKind::NotFound,
                    &format!("the crossing's {end} is off the surface or the plane{detail}"),
                );
            }
        }
    }

    #[test]
    fn a_plane_curve_leaving_the_domain_names_its_station() {
        assert_plane_curve_cause(
            BlendFailure::PlaneCurveLeavesDomain { u: -0.25, v: 0.5 },
            ErrorKind::OutsideDomain,
            "the crossing leaves the surface's domain at (u, v) = (-0.25, 0.5) before its end",
        );
    }

    #[test]
    fn a_plane_curve_vanished_step_is_a_defect_with_its_numbers() {
        assert_plane_curve_cause(
            BlendFailure::PlaneCurveStepVanished {
                u: 0.25,
                v: 0.5,
                step: 0.0000000005,
                minimum: 0.000000001,
            },
            ErrorKind::StageFailed,
            "the crossing's step at (u, v) = (0.25, 0.5) was halved to 0.0000000005, below its minimum 0.000000001, without an accepted step",
        );
    }

    #[test]
    fn a_plane_curve_fit_cap_names_its_stations_and_passes() {
        assert_plane_curve_cause(
            BlendFailure::PlaneCurveFitCap {
                stations: 128,
                passes: 20,
            },
            ErrorKind::NotWithinTolerance,
            "the crossing's Hermite fit is still off the exact curve by more than a tenth of the tolerance with 128 stations after 20 passes",
        );
    }

    /// The G^n section's causes: each class, status `SM_ERR`, and wording with its numbers.
    #[test]
    fn the_section_causes_name_their_class_and_numbers() {
        let rows = [
            (
                BlendFailure::SectionNotProved(SectionProof::FaceWeightPositive),
                ErrorKind::NotWithinTolerance,
                "the section's certificate did not prove a face's weights positive over the box",
            ),
            (
                BlendFailure::SectionDegenerate(SectionDegeneracy::AreaDoesNotFall),
                ErrorKind::Degenerate,
                "the section's area does not fall with its thumbweight",
            ),
            (
                BlendFailure::SectionUnsupported(SectionLimit::OrderPastSeries {
                    order: 9,
                    most: 7,
                }),
                ErrorKind::Unsupported,
                "the order 9 is past the most the series hold (7)",
            ),
            (
                BlendFailure::RadiusLawNotPositive {
                    s: 0.5,
                    radius: -0.25,
                },
                ErrorKind::InvalidInput,
                "the radius law is -0.25 at s = 0.5, not positive",
            ),
            (
                BlendFailure::SectionInputInvalid(SectionInput::RangeOutsideStations),
                ErrorKind::InvalidInput,
                "the round's range is not within its stations",
            ),
        ];
        for (cause, class, message) in rows {
            assert_plane_curve_cause(cause, class, message);
            assert!(!class.is_defect());
        }
    }

    #[test]
    fn a_ball_triangle_not_one_patch_is_unsupported_with_its_pole() {
        let e = SolidError::blend(
            "blend::op",
            BlendFailure::BallTriangleNotOnePatch { pole: 2 },
        );
        assert_eq!(e.kind(), ErrorKind::Unsupported);
        assert_eq!(e.upstream_status(), Some(SM_ERR));
        assert!(!e.is_defect());
        assert!(!e.is_port_failure());
        assert!(
            e.to_string().contains(
                "the ball corner's triangle is not one rational patch from the pole at contact 2"
            ),
            "{e}"
        );
    }

    #[test]
    fn a_mixed_corner_step_takes_its_class_and_keeps_sm_err() {
        for (step, class) in [
            (MixedStep::RailMissesRailWall, ErrorKind::NotFound),
            (MixedStep::ConcaveEdgeStraight, ErrorKind::Degenerate),
            (MixedStep::TangentPlaneTurns, ErrorKind::Unsupported),
        ] {
            let e = SolidError::blend("blend::op", BlendFailure::MixedCornerUnbuildable(step));
            assert_eq!(e.kind(), class, "{e}");
            assert_eq!(e.upstream_status(), Some(SM_ERR));
            assert!(!e.is_defect() && !e.is_port_failure(), "{e}");
            assert!(e.to_string().contains(step.what()), "{e}");
        }
    }

    #[test]
    fn a_corner_step_takes_its_class_keeps_sm_err_and_is_neither_defect_nor_refusal() {
        for (step, class) in [
            (
                CornerStep::BallCentreLineMissesOffset,
                ErrorKind::NotWithinTolerance,
            ),
            (
                CornerStep::BallCentreNotProved,
                ErrorKind::NotWithinTolerance,
            ),
            (
                CornerStep::ChamferSurfaceOffEdgeLine,
                ErrorKind::Unsupported,
            ),
            (
                CornerStep::BallOffsetPlanesDegenerate,
                ErrorKind::Degenerate,
            ),
            (CornerStep::BallPatchNormalUndecided, ErrorKind::Degenerate),
            (CornerStep::BallContactFootNotFound, ErrorKind::NotFound),
            (
                CornerStep::BallCentreOffRound,
                ErrorKind::NotWithinTolerance,
            ),
            (
                CornerStep::CommonFaceNotPlanar,
                ErrorKind::NotWithinTolerance,
            ),
            (
                CornerStep::EndFaceMitreCreaseEndNotFound,
                ErrorKind::NotFound,
            ),
            (
                CornerStep::EndFaceMitreCreaseEndOffEndFace,
                ErrorKind::Unsupported,
            ),
            (
                CornerStep::EndFaceMitreCreaseLeavesRound,
                ErrorKind::Unsupported,
            ),
            (
                CornerStep::EndFaceMitreEdgesTurnBack,
                ErrorKind::Unsupported,
            ),
            (
                CornerStep::EndFaceMitreRailMissesSideEdge,
                ErrorKind::Unsupported,
            ),
            (
                CornerStep::EndFaceMitreRailsDoNotCrossAhead,
                ErrorKind::Unsupported,
            ),
            (CornerStep::EndFaceMitreRailsRunOn, ErrorKind::Unsupported),
            (
                CornerStep::EndFaceMitreSideEdgeOtherConvexity,
                ErrorKind::Unsupported,
            ),
            (
                CornerStep::EndFaceRunIntoMeetsOffEdge,
                ErrorKind::Unsupported,
            ),
            (CornerStep::EndFaceRunIntoNeverMeets, ErrorKind::Unsupported),
            (CornerStep::EndFaceRunIntoNotPlane, ErrorKind::Unsupported),
            (CornerStep::EndFaceRunIntoParallel, ErrorKind::Unsupported),
            (CornerStep::OpenSetbackRailsParallel, ErrorKind::Degenerate),
            (CornerStep::RailSquareToEdge, ErrorKind::Degenerate),
            (CornerStep::RoundEndSpanNotBezier, ErrorKind::Unsupported),
            (CornerStep::RoundSurfaceNotBSpline, ErrorKind::Unsupported),
            (CornerStep::SetbackFillMayFold, ErrorKind::Unsupported),
            (CornerStep::SetbackG2NetTurnsBack, ErrorKind::Unsupported),
            (
                CornerStep::SetbackGrowthUnplaced,
                ErrorKind::NotWithinTolerance,
            ),
            (CornerStep::SetbackNoInteriorMap, ErrorKind::NotFound),
            (
                CornerStep::SetbackPatchMissesInterior,
                ErrorKind::NotWithinTolerance,
            ),
            (
                CornerStep::SetbackPatchWeightNotPositive,
                ErrorKind::Degenerate,
            ),
            (
                CornerStep::SetbackSpringSideOffRailEnd,
                ErrorKind::NotWithinTolerance,
            ),
        ] {
            let e = SolidError::blend("blend::op", BlendFailure::CornerUnbuildable(step));
            assert_eq!(e.kind(), class, "{e}");
            assert_eq!(e.upstream_status(), Some(SM_ERR));
            assert!(
                !e.is_defect() && !e.is_refusal() && !e.is_port_failure(),
                "{e}"
            );
            assert!(!e.is_unported_or_cancelled(), "{e}");
            assert!(e.to_string().contains(step.what()), "{e}");
        }
    }

    #[test]
    fn a_corner_input_is_invalid_input_with_the_status_its_site_returned() {
        for (input, status) in [
            (CornerInput::EventNotSet, SM_ERR_NULL_POINTER),
            (CornerInput::RingNotSet, SM_ERR_NULL_POINTER),
            (CornerInput::EdgeWithoutCurve, SM_ERR_NULL_POINTER),
            (CornerInput::FilletBrepNotGiven, SM_ERR_NULL_POINTER),
            (CornerInput::TopologyMismatch, SM_ERR),
            (CornerInput::VertexNotProcessed, SM_ERR),
            (CornerInput::EventMalformed, SM_ERR),
            (CornerInput::FaceNotAsClassified, SM_ERR),
            (CornerInput::FacesNotBuilt, SM_ERR_NULL_POINTER),
            (CornerInput::EdgeWithoutVertex, SM_ERR_NULL_POINTER),
            (CornerInput::RingEdgeUseWithoutSolver, SM_ERR_NULL_POINTER),
            (CornerInput::FillNotFromSetbackSplit, SM_ERR),
            (CornerInput::RoundOfDegreeZeroAcross, SM_ERR),
        ] {
            let e = SolidError::blend(
                "blend::op",
                BlendFailure::CornerInputInvalid {
                    input,
                    entity: None,
                },
            );
            assert_eq!(e.kind(), ErrorKind::InvalidInput, "{e}");
            assert_eq!(e.upstream_status(), Some(status), "{e}");
            assert!(!e.is_defect() && !e.is_port_failure(), "{e}");
            assert!(!e.is_unported_or_cancelled(), "{e}");
            assert!(e.to_string().contains(&format!("{input:?}")), "{e}");
        }
        // the site's status overrides the input's
        let e = Failure::new(
            "blend::op",
            BlendFailure::CornerInputInvalid {
                input: CornerInput::EventNotSet,
                entity: None,
            },
        )
        .with_status(SM_ERR)
        .into_error();
        assert_eq!(e.upstream_status(), Some(SM_ERR), "{e}");
    }

    #[test]
    fn a_stage_failure_keeps_its_operation_status_and_origin_but_shows_neither() {
        let before = line!();
        let f =
            Failure::new("blend::op", BlendFailure::StageFailed).with_status(SM_ERR_NULL_POINTER);
        let after = line!();
        assert!((before..after).contains(&f.origin().line()));
        // the path is written with the host's separator (`\` on Windows), so compare its
        // components, not its text
        assert!(
            std::path::Path::new(f.origin().file()).ends_with("error/blend.rs"),
            "{}",
            f.origin().file()
        );
        let e = f.into_error();
        assert_eq!(e.operation(), "blend::op");
        assert_eq!(e.sm_status(), Some(SM_ERR_NULL_POINTER));
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
        assert_eq!(e.kind(), ErrorKind::StageFailed);
        assert!(e.is_defect());
        let shown = e.to_string();
        assert!(!shown.contains("1006") && !shown.contains(".rs"), "{shown}");
        // where a failure was built is not part of what failed
        let other = Failure::new("blend::op", BlendFailure::StageFailed)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error();
        assert_eq!(e, other);
        // the helpers record their caller, not themselves
        let before = line!();
        let helper = SolidError::blend_failed("blend::op", "x");
        let after = line!();
        let at = helper.failure().unwrap().origin().line();
        assert!((before..after).contains(&at), "{at}");
    }

    #[test]
    fn the_stage_error_is_the_source_and_the_classes_follow_the_cause_chain() {
        use crate::error::blend::NoRoomReason as R;
        use crate::error::Remedy;
        use std::error::Error as _;
        let refusal = SolidError::blend("blend::stage", BlendFailure::NoRoom(R::BandsOverlap));
        let collapsed = Failure::new("blend::op", BlendFailure::Failed("the stage failed"))
            .caused_by(refusal.clone())
            .into_error();
        assert_eq!(
            collapsed.source().map(ToString::to_string),
            Some(refusal.to_string())
        );
        assert!(refusal.source().is_none());
        // a phrase collapse over a refusal reads as the refusal, not also as a defect
        assert!(!collapsed.is_defect() && collapsed.is_refusal() && collapsed.sized());
        assert!(!refusal.is_defect() && refusal.is_refusal());
        // so does a stage failure built on purpose over a refusal: the deepest class decides
        let stage = Failure::new("blend::op", BlendFailure::StageFailed)
            .caused_by(refusal.clone())
            .into_error();
        assert!(!stage.is_defect() && stage.is_refusal() && stage.sized());
        // and a refusal over a stage failure reads as the defect
        let defect = SolidError::blend("blend::stage", BlendFailure::StageFailed);
        assert!(defect.is_defect() && !defect.is_refusal());
        let over = Failure::new("blend::op", BlendFailure::NoRoom(R::BallDoesNotFit))
            .caused_by(defect)
            .into_error();
        assert!(over.is_defect() && !over.is_refusal() && !over.sized());
        // the remedy follows the same chain: a resize where the refusal decides, a report
        // where the defect does, and the failure's own where no cause is classed
        let remedy = |e: &SolidError| e.failure().and_then(Failure::remedy);
        let resize = Some(Remedy::Resize { fit: None });
        assert_eq!(remedy(&collapsed), resize);
        assert_eq!(remedy(&stage), resize);
        assert_eq!(remedy(&refusal), resize);
        assert_eq!(remedy(&over), Some(Remedy::Report));
        // the message still shows the chain, as before
        assert_eq!(
            collapsed.to_string(),
            "blend::op: the stage failed; caused by blend::stage: bands_overlap: BandsOverlap"
        );
    }

    /// The blend routines describe their failures: their library code builds no bare
    /// `Upstream` status, except in the files listed, each with the exact number of bare
    /// sites it still holds. A part of the typed-errors work that converts a file edits
    /// only that file's line: lowers its count, or removes the line once the file holds
    /// none.
    #[test]
    fn the_blend_routines_build_no_bare_statuses() {
        const WAITING: &[(&str, usize)] = &[];
        let found = super::super::query::tests::bare_statuses_in("blend", 100);
        let waiting: Vec<(String, usize)> = WAITING
            .iter()
            .map(|(file, n)| ((*file).to_owned(), *n))
            .collect();
        assert_eq!(found, waiting, "bare statuses per blend file");
        for (file, n) in WAITING {
            assert!(*n > 0, "{file} holds no bare status: remove its line");
        }
        assert!(
            WAITING.windows(2).all(|w| w[0].0 < w[1].0),
            "WAITING is sorted by path, one file per line"
        );
    }

    /// #19823: each cause the fillet executive names is no phrase, replaces the status it
    /// keeps, has its class (the executive's checks of the caller's arguments are
    /// `InvalidInput`, neither a defect nor a refusal), and is worded with its class.
    #[test]
    fn the_fillet_executive_causes_keep_their_status_and_class() {
        let rows = [
            (
                BlendFailure::NoEdgesGiven,
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::SizeBelowResolution {
                    size: 1e-6,
                    tolerance: 1e-6,
                },
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::PerEdgeListLength { edges: 2, given: 1 },
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::ParameterListSizes {
                    edges: 3,
                    cross_sections: 2,
                    radius_types: 1,
                    radii: 1,
                },
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::FaceHasNoSurface,
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::NoFirstBody,
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::TargetNotGiven,
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::EdgeNotInTarget { index: 1 },
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::EdgeNotFilletable { index: 1 },
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::ChamferSizeInvalid,
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::ChamferFaceNotOfEdge,
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::SolverFaceIndexInvalid { index: 2 },
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::GnSectionInvalid {
                    order: 9,
                    thumbweight: 0.5,
                },
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::CrossSectionTypeUnknown,
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::RadiusTypeNotForEdges {
                    index: 0,
                    kind: crate::blend::ids::FilletSolverType::SurfSurf,
                },
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::VariableRadiusLawsNotGiven,
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
            ),
            (
                BlendFailure::VariableRadiusLawMissing { index: 2 },
                ErrorKind::InvalidInput,
                SM_ERR_INVALID_INPUT,
            ),
            (
                BlendFailure::BevelVertexNotFilleted,
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
            ),
            (
                BlendFailure::LawIntervalEmpty,
                ErrorKind::InvalidInput,
                SM_ERR,
            ),
            // not the executive's: the rational round's check of the exact blend it is given
            (
                BlendFailure::ExactBlendAxisCannotPlaceEdge {
                    length: 0.0,
                    discriminant: 1.0,
                    crossing: None,
                },
                ErrorKind::InvalidInput,
                SM_ERR,
            ),
            (
                BlendFailure::EdgeWithoutCurve,
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
            ),
            (BlendFailure::LawHasNoValue, ErrorKind::Unsupported, SM_ERR),
            (
                BlendFailure::SequenceCurveNotBSpline { kind: "offset" },
                ErrorKind::Unsupported,
                SM_ERR_NULL_POINTER,
            ),
            (
                BlendFailure::JoinCurveNotBSpline { kind: "offset" },
                ErrorKind::Unsupported,
                SM_ERR_NULL_POINTER,
            ),
            (
                BlendFailure::FilletCrossesItself {
                    first: 0,
                    second: 1,
                },
                ErrorKind::Unsupported,
                SM_ERR,
            ),
            (BlendFailure::CornerRefused, ErrorKind::Failed, SM_ERR),
            (BlendFailure::ExecutiveStepFailed, ErrorKind::Failed, SM_ERR),
            (
                BlendFailure::CornerEdgesNotComputed,
                ErrorKind::CornerEdgesNotComputed,
                SM_ERR,
            ),
        ];
        for (cause, class, status) in rows {
            assert!(!cause.is_phrase(), "{cause:?}");
            assert!(cause.replaces_upstream_status(), "{cause:?}");
            assert_eq!(cause.class(), class, "{cause:?}");
            assert_eq!(cause.comparison_status(), status, "{cause:?}");
            let text = cause.to_string();
            assert!(text.starts_with(&format!("{class}: ")), "{text}");
            let error = SolidError::blend("blend::op", cause);
            assert_eq!(error.kind(), class, "{error:?}");
            assert_eq!(error.upstream_status(), Some(status), "{error:?}");
            assert!(!error.is_defect() && !error.is_refusal(), "{error:?}");
        }
        assert_eq!(
            BlendFailure::PerEdgeListLength { edges: 2, given: 1 }.to_string(),
            "invalid_input: a list of one entry per edge holds 1 entries for 2 edges"
        );
    }

    /// #19824: the causes the fillet session's helpers name are no phrases, replace the
    /// status they keep, have their class (neither a defect nor a refusal), and are worded
    /// with their class.
    #[test]
    fn the_fillet_session_causes_keep_their_status_and_class() {
        let rows = [
            (
                BlendFailure::EdgeSplitDeclined { parameter: 0.25 },
                ErrorKind::Failed,
                SM_ERR,
            ),
            (
                BlendFailure::LawCornerNotFound {
                    corner: 1,
                    what: LawCornerSearch::SharedEdge,
                },
                ErrorKind::NotFound,
                SM_ERR_NULL_POINTER,
            ),
            (
                BlendFailure::CornerPatchFaceNotFound { surface: 0 },
                ErrorKind::NotFound,
                SM_ERR_NULL_POINTER,
            ),
        ];
        for (cause, class, status) in rows {
            assert!(!cause.is_phrase(), "{cause:?}");
            assert!(cause.replaces_upstream_status(), "{cause:?}");
            assert_eq!(cause.class(), class, "{cause:?}");
            assert_eq!(cause.comparison_status(), status, "{cause:?}");
            let text = cause.to_string();
            assert!(text.starts_with(&format!("{class}: ")), "{text}");
            let error = SolidError::blend("blend::op", cause);
            assert_eq!(error.kind(), class, "{error:?}");
            assert_eq!(error.upstream_status(), Some(status), "{error:?}");
            assert!(!error.is_defect() && !error.is_refusal(), "{error:?}");
        }
        assert_eq!(
            BlendFailure::LawCornerNotFound {
                corner: 2,
                what: LawCornerSearch::CornerEdge,
            }
            .to_string(),
            "not_found: law corner 2 has no edge between the rail points on a side's face"
        );
        // the caller's input: an edge use without an edge, a stale surface binding
        for cause in [
            BlendFailure::EdgeUseWithoutEdge,
            BlendFailure::BoundSurfaceRemoved,
        ] {
            assert!(!cause.is_phrase(), "{cause:?}");
            assert!(cause.replaces_upstream_status(), "{cause:?}");
            let error = SolidError::blend("blend::op", cause);
            assert_eq!(error.kind(), ErrorKind::InvalidInput, "{error:?}");
            assert_eq!(
                error.upstream_status(),
                Some(SM_ERR_NULL_POINTER),
                "{error:?}"
            );
            assert!(!error.is_defect(), "{error:?}");
        }
        // a face or edge of the caller's body without its geometry keeps the status of the
        // stage that read it
        let face = Failure::new("blend::op", BlendFailure::FaceHasNoSurface)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error();
        assert_eq!(face.kind(), ErrorKind::InvalidInput, "{face:?}");
        assert_eq!(
            face.upstream_status(),
            Some(SM_ERR_NULL_POINTER),
            "{face:?}"
        );
    }

    /// #19825: each cause the ease of a round before a setback names is no phrase, replaces
    /// the status it keeps, has its class (a missing input is `InvalidInput`, neither a
    /// defect nor a refusal; a stop has its stop's kind), and is worded with its class.
    #[test]
    fn the_ease_causes_keep_their_status_and_class() {
        let mut rows = Vec::new();
        for input in [
            EaseInput::CornerVertex,
            EaseInput::SetbackFace,
            EaseInput::RoundSolver,
            EaseInput::SurfaceGenerator,
            EaseInput::RoundRail,
            EaseInput::RoundSurface,
            EaseInput::CentreLine,
            EaseInput::SolverSurface,
            EaseInput::EdgeCurve,
            EaseInput::FaceSurface,
            EaseInput::EdgeUseFace,
        ] {
            rows.push((
                BlendFailure::EaseInputMissing(input),
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
            ));
        }
        for (stop, class) in [
            (EaseStop::SetbackVertexNotPlaced, ErrorKind::Unsupported),
            (EaseStop::SetbackNotOnOneRound, ErrorKind::Unsupported),
            (EaseStop::SectionsNotCircular, ErrorKind::Unsupported),
            (EaseStop::SetbackFaceCarriesNoRail, ErrorKind::NotFound),
            (EaseStop::SetbackVertexOffRail, ErrorKind::NotFound),
            (EaseStop::EasePastEdgeEnd, ErrorKind::OutsideDomain),
            (EaseStop::PlaneOriginNotOneClosest, ErrorKind::NotFound),
            (EaseStop::NoSectionInPlane, ErrorKind::NotFound),
            (EaseStop::EaseStartOffRail, ErrorKind::NotFound),
            (EaseStop::EaseHasNoLength, ErrorKind::Degenerate),
            (EaseStop::RailNotOneUvCurve, ErrorKind::Unsupported),
            (EaseStop::UvCurveOffRailInterval, ErrorKind::Unsupported),
            (EaseStop::NoDirectionAlongRails, ErrorKind::Unsupported),
            (EaseStop::EasedWeightNotPositive, ErrorKind::Degenerate),
            (EaseStop::NetsNotOneStructure, ErrorKind::NotWithinTolerance),
            (EaseStop::RailIntervalsDiffer, ErrorKind::Unsupported),
            (EaseStop::RampPastSurface, ErrorKind::OutsideDomain),
            (EaseStop::RampsOverlap, ErrorKind::Unsupported),
            (
                EaseStop::TurnedSurfaceNotTurned,
                ErrorKind::NotWithinTolerance,
            ),
        ] {
            rows.push((BlendFailure::EaseNotBuilt(stop), class, SM_ERR));
        }
        for geometry in [
            EaseGeometry::RoundSurface,
            EaseGeometry::RailCurve,
            EaseGeometry::TracedUvCurve,
            EaseGeometry::DroppedUvCurve,
        ] {
            rows.push((
                BlendFailure::EaseGeometryNotBSpline(geometry),
                ErrorKind::Unsupported,
                SM_ERR_NULL_POINTER,
            ));
        }
        rows.push((
            BlendFailure::ArcLengthNotConverged {
                start: 0.5,
                length: 2.0,
                stopped_at: 1.25,
            },
            ErrorKind::NotConverged,
            SM_ERR_NOT_CONVERGING,
        ));
        for (cause, class, status) in rows {
            assert!(!cause.is_phrase(), "{cause:?}");
            assert!(cause.replaces_upstream_status(), "{cause:?}");
            assert_eq!(cause.class(), class, "{cause:?}");
            assert_eq!(cause.comparison_status(), status, "{cause:?}");
            let text = cause.to_string();
            assert!(text.starts_with(&format!("{class}: ")), "{text}");
            let error = SolidError::blend("blend::op", cause);
            assert_eq!(error.kind(), class, "{error:?}");
            assert_eq!(error.upstream_status(), Some(status), "{error:?}");
            assert!(!error.is_defect(), "{error:?}");
            assert!(!error.is_refusal(), "{error:?}");
        }
        assert_eq!(
            BlendFailure::EaseNotBuilt(EaseStop::EasePastEdgeEnd).to_string(),
            "outside_domain: the setback plus the ease runs past the end of the filleted edge"
        );
    }

    /// #19826: each cause the fillet removal names is no phrase, replaces the status it
    /// keeps, has its class (a missing input is `InvalidInput`; a stop has its stop's
    /// kind), is neither a defect nor a refusal, and is worded with its class.
    #[test]
    fn the_removal_causes_keep_their_status_and_class() {
        let mut rows = Vec::new();
        for input in [
            RemovalInput::EdgeUseFace,
            RemovalInput::EdgeUseLoopUse,
            RemovalInput::EdgeUseMate,
            RemovalInput::EdgeUseNeighbour,
            RemovalInput::EdgeUseOnFace,
            RemovalInput::EdgeUseRadial,
            RemovalInput::EdgeUseVertexUse,
            RemovalInput::FaceToDelete,
            RemovalInput::PrimaryEdgeUse,
            RemovalInput::ShellRegion,
            RemovalInput::SideEdge,
            RemovalInput::VertexUseOnFace,
        ] {
            rows.push((
                BlendFailure::RemovalInputMissing(input),
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
            ));
        }
        for (stop, class, status) in [
            (RemovalStop::CornerNotSolved, ErrorKind::NotFound, SM_ERR),
            (
                RemovalStop::CornerSurfacesApart,
                ErrorKind::NotWithinTolerance,
                SM_ERR,
            ),
            (
                RemovalStop::CurveNotExtended,
                ErrorKind::Degenerate,
                SM_ERR_NULL_POINTER,
            ),
            (RemovalStop::EdgeNotOnFace, ErrorKind::InvalidInput, SM_ERR),
            (
                RemovalStop::EdgeToDeleteNotLamina,
                ErrorKind::InvalidInput,
                SM_ERR,
            ),
            (
                RemovalStop::ExtendedSupportNotRecognised,
                ErrorKind::NotFound,
                SM_ERR,
            ),
            (
                RemovalStop::ExtensionDeviates,
                ErrorKind::NotWithinTolerance,
                SM_ERR,
            ),
            (RemovalStop::FarVertexDropFailed, ErrorKind::Failed, SM_ERR),
            (
                RemovalStop::FarVertexDropStopped,
                ErrorKind::NotConverged,
                SM_ERR,
            ),
            (
                RemovalStop::FarVertexOffSideEdge,
                ErrorKind::NotWithinTolerance,
                SM_ERR,
            ),
            (
                RemovalStop::GrownSurfaceNotBSpline,
                ErrorKind::Unsupported,
                SM_ERR,
            ),
            (
                RemovalStop::NoCertifiedBox,
                ErrorKind::Unsupported,
                SM_ERR_NULL_POINTER,
            ),
            (
                RemovalStop::NoSameUseOnFace,
                ErrorKind::InvalidInput,
                SM_ERR,
            ),
            (
                RemovalStop::RailDropStopped,
                ErrorKind::NotConverged,
                SM_ERR,
            ),
            (RemovalStop::RunOnDropFailed, ErrorKind::Failed, SM_ERR),
            (
                RemovalStop::RunOnDropStopped,
                ErrorKind::NotConverged,
                SM_ERR,
            ),
            (
                RemovalStop::RunOnEndHasNoSpeed,
                ErrorKind::Degenerate,
                SM_ERR,
            ),
            (
                RemovalStop::SeamContinuationNotFound,
                ErrorKind::NotFound,
                SM_ERR,
            ),
            (
                RemovalStop::SeamCrossingNotFound,
                ErrorKind::NotFound,
                SM_ERR,
            ),
            (
                RemovalStop::SeamDropStopped,
                ErrorKind::NotConverged,
                SM_ERR,
            ),
            (
                RemovalStop::SeamParameterNotFinite,
                ErrorKind::Degenerate,
                SM_ERR,
            ),
            (
                RemovalStop::SharpCurveNotDecided,
                ErrorKind::NotConverged,
                SM_ERR,
            ),
            (
                RemovalStop::SharpDropStopped,
                ErrorKind::NotConverged,
                SM_ERR,
            ),
            (
                RemovalStop::SharpEdgeDropStopped,
                ErrorKind::NotConverged,
                SM_ERR,
            ),
            (
                RemovalStop::SharpEdgeOffItsFaces,
                ErrorKind::NotWithinTolerance,
                SM_ERR,
            ),
            (RemovalStop::SideEdgeDropFailed, ErrorKind::Failed, SM_ERR),
            (
                RemovalStop::SideEdgeDropStopped,
                ErrorKind::NotConverged,
                SM_ERR,
            ),
            (
                RemovalStop::SideExtensionNotFound,
                ErrorKind::NotFound,
                SM_ERR,
            ),
            (RemovalStop::SplitRailNotJoined, ErrorKind::Failed, SM_ERR),
            (
                RemovalStop::TangentIntersectionNotFound,
                ErrorKind::NotFound,
                SM_ERR,
            ),
            (
                RemovalStop::UvTrimNotMade,
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
            ),
            (
                RemovalStop::VertexNotGiven,
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
            ),
            (
                RemovalStop::VertexNotOnEdge,
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
            ),
        ] {
            assert_eq!(stop.class(), class, "{stop:?}");
            assert_eq!(stop.status(), status, "{stop:?}");
            rows.push((BlendFailure::RemovalStopped(stop), class, status));
        }
        for (cause, class, status) in rows {
            assert!(!cause.is_phrase(), "{cause:?}");
            assert!(cause.replaces_upstream_status(), "{cause:?}");
            assert_eq!(cause.class(), class, "{cause:?}");
            assert_eq!(cause.comparison_status(), status, "{cause:?}");
            let text = cause.to_string();
            assert!(text.starts_with(&format!("{class}: ")), "{text}");
            let error = SolidError::blend("blend::op", cause);
            assert_eq!(error.kind(), class, "{error:?}");
            assert_eq!(error.upstream_status(), Some(status), "{error:?}");
            assert!(!error.is_defect(), "{error:?}");
            assert!(!error.is_refusal(), "{error:?}");
        }
        assert_eq!(
            BlendFailure::RemovalStopped(RemovalStop::CornerNotSolved).to_string(),
            "not_found: the end and tangent surfaces' intersection finds no new corner"
        );
        let refusal = BlendFailure::RemovalRefused(RemovalRefusal::EndEdgeMissesTangentEdges);
        assert_eq!(refusal.class(), ErrorKind::NotARemovableFillet);
        assert_eq!(refusal.comparison_status(), SM_ERR);
    }

    /// #19825: each cause the overflows name is no phrase, replaces the status it
    /// keeps, has its class (a missing input is `InvalidInput`, neither a defect nor a
    /// refusal: the overflow's helpers read the caller's body and the executive's sheet
    /// alike), and is worded with its class.
    #[test]
    fn the_cliff_overflow_causes_keep_their_status_and_class() {
        let mut rows = Vec::new();
        for input in [
            OverflowInput::FaceSurface,
            OverflowInput::EdgeCurve,
            OverflowInput::EdgeStartVertex,
            OverflowInput::EdgeEndVertex,
            OverflowInput::EdgeOtherVertex,
        ] {
            rows.push((
                BlendFailure::OverflowInputMissing(input),
                ErrorKind::InvalidInput,
                SM_ERR_NULL_POINTER,
            ));
        }
        for drop in [
            OverflowDrop::EdgePieceEndOntoEdge,
            OverflowDrop::EdgeMiddleOntoFilletFace,
            OverflowDrop::LoopSampleOntoSurface,
        ] {
            rows.push((
                BlendFailure::OverflowPointDoesNotDrop(drop),
                ErrorKind::NotFound,
                SM_ERR,
            ));
        }
        rows.push((
            BlendFailure::ExtensionEndOnTwoSideLines,
            ErrorKind::Unsupported,
            SM_ERR,
        ));
        rows.push((
            BlendFailure::NoBlendedEdgeNearExtension,
            ErrorKind::NotFound,
            SM_ERR,
        ));
        for (cause, class, status) in rows {
            assert!(!cause.is_phrase(), "{cause:?}");
            assert!(cause.replaces_upstream_status(), "{cause:?}");
            assert_eq!(cause.class(), class, "{cause:?}");
            assert_eq!(cause.comparison_status(), status, "{cause:?}");
            let text = cause.to_string();
            assert!(text.starts_with(&format!("{class}: ")), "{text}");
            let error = SolidError::blend("blend::op", cause);
            assert_eq!(error.kind(), class, "{error:?}");
            assert_eq!(error.upstream_status(), Some(status), "{error:?}");
            assert!(!error.is_defect(), "{error:?}");
        }
        assert_eq!(
            BlendFailure::OverflowInputMissing(OverflowInput::FaceSurface).to_string(),
            "invalid_input: a face a blend's overflow reads has no surface"
        );
    }

    /// #19825: each cause of a kept feature or a trim at the creases that is not built is no
    /// phrase, replaces the status `SM_ERR` it keeps, has its stop's class (none a defect or
    /// a refusal), and is worded with its class.
    #[test]
    fn the_kept_feature_and_crease_trim_causes_keep_their_status_and_class() {
        let mut rows = Vec::new();
        for (stop, class) in [
            (KeepStop::BossOnCurvedFace, ErrorKind::Unsupported),
            (KeepStop::WallsNotUpright, ErrorKind::Unsupported),
            (KeepStop::WallsNotAllCopied, ErrorKind::Failed),
            (KeepStop::WallMeetsNoRound, ErrorKind::NotFound),
            (KeepStop::RoundNotClosed, ErrorKind::NotFound),
            (KeepStop::RoundNotSewn, ErrorKind::Failed),
        ] {
            rows.push((BlendFailure::KeptFeatureNotBuilt(stop), class));
        }
        for (stop, class) in [
            (
                CreaseTrimStop::NoSectionThroughEndVertex,
                ErrorKind::Degenerate,
            ),
            (
                CreaseTrimStop::PieceOnBoundaryAwayFromCreases,
                ErrorKind::Unsupported,
            ),
            (
                CreaseTrimStop::CornerBetweenAddingAndTaking,
                ErrorKind::Unsupported,
            ),
            (
                CreaseTrimStop::SectionEndAlongUncutEdge,
                ErrorKind::Unsupported,
            ),
            (CreaseTrimStop::TakesOffNothing, ErrorKind::NotFound),
            (CreaseTrimStop::ReachesEveryFace, ErrorKind::NotFound),
            (CreaseTrimStop::MovedEdgeLeavesGeometry, ErrorKind::Failed),
            (CreaseTrimStop::NotSewn, ErrorKind::Failed),
        ] {
            rows.push((BlendFailure::CreaseTrimNotBuilt(stop), class));
        }
        for (cause, class) in rows {
            assert!(!cause.is_phrase(), "{cause:?}");
            assert!(cause.replaces_upstream_status(), "{cause:?}");
            assert_eq!(cause.class(), class, "{cause:?}");
            assert_eq!(cause.comparison_status(), SM_ERR, "{cause:?}");
            let text = cause.to_string();
            assert!(text.starts_with(&format!("{class}: ")), "{text}");
            let error = SolidError::blend("blend::op", cause);
            assert_eq!(error.kind(), class, "{error:?}");
            assert_eq!(error.upstream_status(), Some(SM_ERR), "{error:?}");
            assert!(!error.is_defect() && !error.is_refusal(), "{error:?}");
        }
        assert_eq!(
            BlendFailure::CreaseTrimNotBuilt(CreaseTrimStop::NotSewn).to_string(),
            "failed: a blend past its faces does not sew into the body along its creases and \
             rails"
        );
    }

    /// The `BlendFailure` variants the per-file scan (`phrase_sites::BLEND`) counts are
    /// exactly the phrase causes (`phrase_causes!`, which [`BlendFailure::is_phrase`] is
    /// built from), so the per-file pins in `error/phrase_sites.rs` see every phrase cause.
    #[test]
    fn the_phrase_scan_lists_exactly_the_phrase_variants() {
        use super::super::site_scan::Builder;
        let scanned: Vec<&str> = super::super::phrase_sites::BLEND
            .builders
            .iter()
            .filter_map(|b| match b {
                Builder::Variant("BlendFailure", v) => Some(*v),
                _ => None,
            })
            .collect();
        macro_rules! names {
            (; $($variant:ident),*) => {
                vec![$(stringify!($variant)),*]
            };
        }
        let mut names: Vec<&str> = phrase_causes!(names());
        names.sort_unstable();
        let mut scanned = scanned;
        scanned.sort_unstable();
        assert_eq!(
            scanned, names,
            "phrase_sites::BLEND must list exactly the phrase variants of BlendFailure"
        );
    }

    /// The G1-knot loop's catch of `find_fillet_tsect_pnt` is not an empty search: it keeps
    /// `SM_ERR`, chains the caught error, reads as neither defect nor refusal on its own
    /// (so an invalid-input cause is not reported as `NotFound`), and a defect cause makes
    /// it a defect.
    #[test]
    fn cross_section_point_failed_passes_its_cause_on() {
        let wrap = |inner: SolidError| {
            Failure::new(
                "blend::op",
                BlendFailure::Solver(SolverFailure::CrossSectionPointFailed { t: 0.5 }),
            )
            .caused_by(inner)
            .into_error()
        };
        let inner = SolidError::blend_solver("blend::inner", SolverFailure::EdgeUseWithoutMate);
        assert_eq!(inner.kind(), ErrorKind::InvalidInput);
        let e = wrap(inner.clone());
        assert_eq!(e.sm_status(), Some(SM_ERR));
        assert_eq!(e.kind(), ErrorKind::Failed);
        assert_eq!(e.cause(), Some(&inner));
        assert!(!e.is_defect() && !e.is_refusal());
        let inner = SolidError::blend_null_defect("blend::inner", "why");
        let e = wrap(inner.clone());
        assert_eq!(e.sm_status(), Some(SM_ERR));
        assert!(e.is_defect() && inner.is_defect());
    }

    /// #19824: an edge curve's cache that is not built keeps the `SM_ERR_NULL_POINTER` of the
    /// phrase it replaces, stays a blend failure (so solidcore-ops still types it as one),
    /// and its cause, the cache's error, decides whether it is a defect.
    #[test]
    fn edge_curve_cache_not_built_passes_its_cause_on() {
        let failure = SolverFailure::EdgeCurveCacheNotBuilt {
            edge: crate::topology::EdgeId::from_index(4),
        };
        let wrap = |inner: SolidError| {
            Failure::new("blend::op", BlendFailure::Solver(failure))
                .caused_by(inner)
                .into_error()
        };
        let inner = SolidError::blend_null_defect("blend::inner", "why");
        let e = wrap(inner.clone());
        assert_eq!(e.sm_status(), Some(SM_ERR_NULL_POINTER));
        assert_eq!(e.kind(), ErrorKind::Failed);
        assert_eq!(e.blend_failure(), Some(&BlendFailure::Solver(failure)));
        assert!(BlendFailure::Solver(failure).replaces_upstream_status());
        assert_eq!(e.cause(), Some(&inner));
        assert!(e.is_defect());
        let inner = SolidError::blend_solver("blend::inner", SolverFailure::EdgeUseWithoutMate);
        assert!(!wrap(inner).is_defect());
        assert_eq!(
            failure.to_string(),
            "the cache of the curve of edge 4 could not be built"
        );
    }

    /// The causes (every enum of this module and of `error/blend/`) and every match on their
    /// variants (but for one with a `_` arm) are kept in name order, one arm per pattern, so changes that each add a cause or its arms touch
    /// different lines. Names compare as bytes.
    #[test]
    fn the_causes_and_the_arms_of_their_matches_stay_sorted_by_name() {
        /// The identifier `text` starts with.
        fn ident(text: &str) -> &str {
            let end = text
                .find(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
                .unwrap_or(text.len());
            &text[..end]
        }
        /// The variant `Path::Name` that `text` starts with, and the text after it; `""` and
        /// `text` where it starts with none.
        fn variant(text: &str) -> (&str, &str) {
            let path = ident(text);
            match text[path.len()..].strip_prefix("::") {
                Some(after) if !path.is_empty() => {
                    let name = ident(after);
                    (name, &after[name.len()..])
                }
                _ => ("", text),
            }
        }
        // The library code is in the lowest crate of the cut.
        fn source(file: &str) -> String {
            let folder = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../solidcore-base/src/error");
            std::fs::read_to_string(folder.join(file)).expect("read")
        }
        let text = source("blend.rs");
        let blend = text.as_str();
        let modules: Vec<String> = blend
            .lines()
            .filter_map(|l| {
                Some(format!(
                    "blend/{}.rs",
                    l.strip_prefix("pub mod ")
                        .or_else(|| l.strip_prefix("mod "))?
                        .strip_suffix(';')?
                ))
            })
            .collect();
        let names = [
            "blend/band.rs",
            "blend/cliff.rs",
            "blend/corner.rs",
            "blend/crease_trim.rs",
            "blend/crossing.rs",
            "blend/ease.rs",
            "blend/input.rs",
            "blend/keep.rs",
            "blend/law_corner.rs",
            "blend/no_room.rs",
            "blend/overflow.rs",
            "blend/rational.rs",
            "blend/refusal.rs",
            "blend/removal.rs",
            "blend/rib.rs",
            "blend/section.rs",
            "blend/set_up.rs",
            "blend/solver.rs",
            "blend/trace.rs",
            "blend/weld.rs",
        ];
        let texts: Vec<String> = names.iter().map(|name| source(name)).collect();
        let mut files = vec![("blend.rs", blend)];
        files.extend(names.iter().copied().zip(texts.iter().map(String::as_str)));
        let listed: Vec<&str> = files.iter().skip(1).map(|(file, _)| *file).collect();
        assert_eq!(
            listed, modules,
            "every `error/blend/` module is listed here, in order"
        );
        let mut enums = 0;
        let mut matches = 0;
        for (file, src) in files {
            // the library code: the tests' own matches are not causes
            let lines: Vec<&str> = src.lines().take_while(|l| *l != "mod tests {").collect();
            for (i, line) in lines.iter().enumerate() {
                let t = line.trim_start();
                let indent = line.len() - t.len();
                let is_enum = t.starts_with("pub enum ") && t.ends_with(" {");
                let is_match =
                    t.ends_with(" {") && (t.starts_with("match ") || t.contains("=> match "));
                if !is_enum && !is_match {
                    continue;
                }
                let pad = " ".repeat(indent + 4);
                let close = format!("{}}}", " ".repeat(indent));
                let close_arm = format!("{close},");
                let mut names = Vec::new();
                let mut wildcard = false;
                for l in lines[i + 1..]
                    .iter()
                    .take_while(|l| **l != close && **l != close_arm)
                {
                    let Some(rest) = l.strip_prefix(pad.as_str()) else {
                        continue;
                    };
                    assert!(
                        !(is_match && rest.starts_with("| ")),
                        "{file}:{}: one arm per pattern, not `|` groups: {l}",
                        i + 1
                    );
                    let pattern = rest.split("=>").next().unwrap_or_default();
                    assert!(
                        !(is_match
                            && rest.starts_with(char::is_alphabetic)
                            && pattern.contains(" | ")),
                        "{file}:{}: one arm per pattern, not `|` groups: {l}",
                        i + 1
                    );
                    wildcard |= rest.starts_with("_ ");
                    // a match arm's variant, and the variant nested in its payload
                    // (`Self::WeldNotBuilt(WeldGap::CurvedJoint)`), each `Path::Name`
                    let name = if is_enum {
                        (ident(rest), "")
                    } else {
                        let (outer, after) = variant(rest);
                        let inner = after.strip_prefix('(').map_or("", |p| variant(p).0);
                        (outer, inner)
                    };
                    if name.0.starts_with(|c: char| c.is_ascii_uppercase()) {
                        names.push(name);
                    }
                }
                if wildcard || names.is_empty() {
                    continue;
                }
                for w in names.windows(2) {
                    assert!(
                        w[0] < w[1] || (is_match && w[0] == w[1]),
                        "{file}:{}: `{:?}` is before `{:?}`: keep them sorted by name",
                        i + 1,
                        w[0],
                        w[1]
                    );
                }
                if is_enum {
                    enums += 1;
                } else {
                    matches += 1;
                }
            }
        }
        assert!(
            enums >= 20 && matches >= 24,
            "{enums} enums and {matches} matches checked"
        );
    }
}
