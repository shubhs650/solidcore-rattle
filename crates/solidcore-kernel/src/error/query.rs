// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `error::query` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::error::query::*;

use super::{ErrorKind, Failure, Reason, SM_ERR, SM_ERR_INVALID_INPUT, SM_ERR_NULL_POINTER};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::SolidError;

    /// The causes that took their class from their status have it whatever status they are
    /// recorded with (#21871).
    #[test]
    fn query_causes_have_their_class_whatever_their_status() {
        crate::error::tests::assert_reviewed_class(&[(
            QueryFailure::NoTrimmedCache,
            ErrorKind::Failed,
        )]);
        crate::error::tests::assert_kind_of_cause(&[
            (QueryFailure::BoundOverflows, ErrorKind::Failed),
            (QueryFailure::BoundaryNotIntersected, ErrorKind::Failed),
            (QueryFailure::BoundingBoxNotFound, ErrorKind::Failed),
            (QueryFailure::BrepWithoutEdges, ErrorKind::Failed),
            (QueryFailure::BrepWithoutFaces, ErrorKind::Failed),
            (QueryFailure::ClosestPointNotEvaluated, ErrorKind::Failed),
            (QueryFailure::CrossingOffEdge, ErrorKind::Failed),
            (QueryFailure::FaceWithoutLoops, ErrorKind::Failed),
            (QueryFailure::Failed("x"), ErrorKind::Failed),
            (QueryFailure::InvalidValue("x"), ErrorKind::InvalidInput),
            (QueryFailure::Missing("x"), ErrorKind::Missing),
            (QueryFailure::NoClosestPoint, ErrorKind::Failed),
            (QueryFailure::NoEdgeAtPoint, ErrorKind::Failed),
            (QueryFailure::NoFaceAtPoint, ErrorKind::Failed),
            (QueryFailure::NoFoot, ErrorKind::Failed),
            (QueryFailure::NoLoopClassifies, ErrorKind::Failed),
            (QueryFailure::NoLoopTouches, ErrorKind::Failed),
            (QueryFailure::NoStationDropped, ErrorKind::Failed),
            (QueryFailure::RayAlongFace, ErrorKind::Failed),
            (QueryFailure::RegionNotFound, ErrorKind::Failed),
            (QueryFailure::RegionWithoutShells, ErrorKind::Failed),
            (QueryFailure::SegmentOutsideTree, ErrorKind::Failed),
            (QueryFailure::SteppedOffOnFirstStep, ErrorKind::Failed),
            (QueryFailure::TangentAlongEdge, ErrorKind::Failed),
            (QueryFailure::VertexSectorsDisagree, ErrorKind::Failed),
            (QueryFailure::ZeroLengthVector, ErrorKind::InvalidInput),
        ]);
    }

    #[test]
    fn query_failures_keep_the_status_and_kind_of_the_upstream_they_replace() {
        let cases = [
            (QueryFailure::Failed("x"), SM_ERR),
            (QueryFailure::Missing("x"), SM_ERR_NULL_POINTER),
            (QueryFailure::InvalidValue("x"), SM_ERR_INVALID_INPUT),
        ];
        for (failure, code) in cases {
            let typed = SolidError::query("query::op", failure);
            let before = SolidError::Upstream {
                operation: "query::op",
                code,
                entity: None,
            };
            assert_eq!(typed.sm_status(), before.sm_status(), "{failure:?}");
            assert_eq!(typed.upstream_status(), Some(code), "{failure:?}");
            assert_eq!(super::super::upstream_status(&typed), Some(code));
            assert_eq!(typed.kind(), before.kind(), "{failure:?}");
            assert_eq!(typed.operation(), before.operation(), "{failure:?}");
            assert_eq!(typed.entity(), before.entity(), "{failure:?}");
            assert_eq!(typed.is_port_failure(), before.is_port_failure());
            assert_eq!(typed.is_status_answer(), before.is_status_answer());
            assert_eq!(
                typed.is_unported_or_cancelled(),
                before.is_unported_or_cancelled()
            );
            assert_eq!(typed.query_failure(), Some(&failure));
        }
        assert_eq!(
            SolidError::query("query::op", QueryFailure::Missing("the edge's curve")).to_string(),
            "query::op: the edge's curve is missing"
        );
        assert_eq!(
            SolidError::query("query::op", QueryFailure::Failed("the loop does not close"))
                .to_string(),
            "query::op: the loop does not close"
        );
        assert_eq!(
            SolidError::query("query::op", QueryFailure::InvalidValue("x")).kind(),
            ErrorKind::InvalidInput
        );
        assert_eq!(SolidError::sm_err("query::op").query_failure(), None);
    }

    /// Each named cause reports the status of the phrase it replaced, and its kind.
    #[test]
    fn the_named_query_causes_keep_the_status_they_replaced() {
        use ErrorKind as K;
        use QueryFailure as F;
        let cases = [
            (F::BoundOverflows, SM_ERR, K::Failed),
            (F::NoStationDropped, SM_ERR, K::Failed),
            (F::NoPatchInBox, SM_ERR, K::InvalidInput),
            (F::FaceWithoutSurface, SM_ERR_NULL_POINTER, K::InvalidInput),
            (F::SurfaceWithoutNurbs, SM_ERR, K::Unsupported),
            (F::NoClosestPoint, SM_ERR, K::Failed),
            (F::EdgeWithoutCurve, SM_ERR_NULL_POINTER, K::InvalidInput),
            (F::UnsupportedObjectKind, SM_ERR, K::Unsupported),
            (F::BrepWithoutEdges, SM_ERR, K::Failed),
            (F::BrepWithoutFaces, SM_ERR, K::Failed),
            (F::FaceWithoutLoops, SM_ERR, K::Failed),
            (F::EdgeuseWithoutEdge, SM_ERR, K::InvalidInput),
            (F::EdgeuseOrientationUnset, SM_ERR, K::InvalidInput),
            (F::NoEdgeAtPoint, SM_ERR, K::Failed),
            (F::NoFaceAtPoint, SM_ERR, K::Failed),
            (F::ClosestPointNotEvaluated, SM_ERR, K::Failed),
            (F::InvalidReach, SM_ERR, K::InvalidInput),
            (F::CrossingOffEdge, SM_ERR, K::Failed),
            (F::RegionNotFound, SM_ERR, K::Failed),
            (F::BoundingBoxNotFound, SM_ERR, K::Failed),
            (F::ZeroLengthVector, SM_ERR_INVALID_INPUT, K::InvalidInput),
            (F::NoFoot, SM_ERR, K::Failed),
            (F::SteppedOffOnFirstStep, SM_ERR, K::Failed),
            (F::TangentAlongEdge, SM_ERR, K::Failed),
            (F::RayAlongFace, SM_ERR, K::Failed),
            (F::VertexSectorsDisagree, SM_ERR, K::Failed),
            (F::RegionWithoutShells, SM_ERR, K::Failed),
            (F::NoEdgeGiven, SM_ERR_NULL_POINTER, K::InvalidInput),
            (F::UvLineNotMade, SM_ERR_NULL_POINTER, K::InvalidInput),
            (F::NoLoopTouches, SM_ERR, K::Failed),
            (F::NoPolyBrep, SM_ERR_NULL_POINTER, K::InvalidInput),
            (F::SegmentOutsideTree, SM_ERR, K::Failed),
            (F::NoTessDriver, SM_ERR_NULL_POINTER, K::InvalidInput),
            (F::PolyBrepWithoutFace, SM_ERR_NULL_POINTER, K::InvalidInput),
            (F::FaceWithoutFaceuse, SM_ERR_NULL_POINTER, K::InvalidInput),
            (
                F::LoopuseWithoutVertexuse,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
            (
                F::VertexuseWithoutVertex,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
            (F::BoundaryNotIntersected, SM_ERR, K::Failed),
            (F::NoLoopClassifies, SM_ERR, K::Failed),
            (F::NoTrimmedCache, SM_ERR_NULL_POINTER, K::Failed),
            (F::UndefinedScale, SM_ERR_INVALID_INPUT, K::InvalidInput),
            (F::PolyEdgeNotContinuing, SM_ERR, K::InvalidInput),
            (F::PolyLoopEmpty, SM_ERR, K::InvalidInput),
            (F::PolyLoopNotClosed, SM_ERR, K::InvalidInput),
            (
                F::PolyEdgeWithoutVertex,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
            (F::PolyEdgeNotAtVertex, SM_ERR, K::InvalidInput),
            (F::PolyRadialRingNotClosed, SM_ERR, K::InvalidInput),
        ];
        for (failure, code, kind) in cases {
            let e = SolidError::query("query::op", failure);
            assert_eq!(e.sm_status(), Some(code), "{failure:?}");
            assert_eq!(super::super::upstream_status(&e), Some(code), "{failure:?}");
            assert_eq!(e.kind(), kind, "{failure:?}");
            assert_eq!(e.query_failure(), Some(&failure));
            assert!(!e.is_defect(), "{failure:?}");
        }
        assert_eq!(
            SolidError::query("query::op", F::FaceWithoutSurface).to_string(),
            "query::op: the face has no surface"
        );
    }

    /// The query routines describe their failures: their library code builds no bare
    /// `Upstream` status, except the files listed (with the bare sites each may still hold)
    /// whose conversion waits on other open work.
    #[test]
    fn the_query_routines_build_no_bare_statuses() {
        assert_eq!(bare_statuses_in("query", 20), Vec::<(String, usize)>::new());
    }

    /// The files under `src/<area>` (and `src/<area>.rs`) whose library code builds bare
    /// statuses, with the number each builds, sorted by path; at least `least` files are
    /// read. Kept for the ratchets that call it; the scan is [`super::super::bare_scan`].
    pub(in crate::error) fn bare_statuses_in(area: &str, least: usize) -> Vec<(String, usize)> {
        super::super::bare_scan::bare_statuses_in(area, least)
    }

    /// A reviewed defect is of class 127 with the status of the phrase cause it replaces,
    /// and says why.
    #[test]
    fn a_reviewed_defect_is_class_127_with_its_reason() {
        let why = "the face's cache was built just before and has no loops, which a built cache always has";
        let defect = QueryFailure::Defect { why };
        let op = "query::op";
        super::super::tests::assert_defect(
            &SolidError::query(op, defect),
            &SolidError::query(op, QueryFailure::Failed("x")),
            op,
            SM_ERR,
            &format!("{op}: stage_failed: {why}"),
        );
        let missing = Failure::new(op, defect)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error();
        super::super::tests::assert_defect(
            &missing,
            &SolidError::query(op, QueryFailure::Missing("x")),
            op,
            SM_ERR_NULL_POINTER,
            &format!("{op}: stage_failed: {why}"),
        );
        assert_eq!(missing.query_failure(), Some(&defect));
    }

    /// The sites that build a query phrase cause only fall:
    /// per file, in the library code of `solidcore` and `solidcore-ops`, as
    /// [`super::super::site_scan`] counts them. A PR that converts sites lowers its
    /// files' counts here, and a file at 0 loses its line (the conversion guide:
    /// `docs/failure-codes-and-reproduction.md` §6).
    #[test]
    fn the_query_phrase_cause_sites_only_shrink() {
        use super::super::site_scan::{assert_pinned, crate_sites, Builder, Scan, Wrappers};
        const PHRASES: Scan = Scan {
            builders: &[
                Builder::Variant("QueryFailure", "Failed"),
                Builder::Variant("QueryFailure", "Missing"),
                Builder::Variant("QueryFailure", "InvalidValue"),
            ],
            wrappers: Wrappers::Phrase,
        };
        #[rustfmt::skip] // one file per line, so conversions in parallel merge cleanly
        const PINNED: &[(&str, usize)] = &[
        ];
        assert_pinned("query phrase-cause sites", &crate_sites(&PHRASES), PINNED);
    }
}
