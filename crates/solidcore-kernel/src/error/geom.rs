// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `error::geom` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::error::geom::*;

use super::{
    ErrorKind, Failure, Reason, SM_ERR, SM_ERR_INVALID_INPUT, SM_ERR_NULL_POINTER, SM_ERR_WARNING,
};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::SolidError;

    /// The causes that took their class from their status have it whatever status they are
    /// recorded with (#21871).
    #[test]
    fn geom_causes_have_their_class_whatever_their_status() {
        crate::error::tests::assert_reviewed_class(&[
            (GeomFailure::CoincidentPoints, ErrorKind::Degenerate),
            (GeomFailure::NearlySingular, ErrorKind::Degenerate),
        ]);
        crate::error::tests::assert_kind_of_cause(&[
            (GeomFailure::Failed("x"), ErrorKind::Failed),
            (GeomFailure::Missing("x"), ErrorKind::Missing),
            (
                GeomFailure::NoNodeToSubdivide { trees: 2 },
                ErrorKind::Failed,
            ),
        ]);
    }

    #[test]
    fn geom_failures_keep_the_status_and_kind_of_the_upstream_they_replace() {
        let cases = [
            (GeomFailure::Failed("x"), SM_ERR),
            (GeomFailure::Missing("x"), SM_ERR_NULL_POINTER),
            (GeomFailure::NearlySingular, SM_ERR_WARNING),
            (GeomFailure::CoincidentPoints, 0),
            (
                GeomFailure::ToleranceTooSmall { tolerance: 0.0 },
                SM_ERR_INVALID_INPUT,
            ),
        ];
        for (failure, code) in cases {
            let typed = SolidError::geom("geom::op", failure);
            let before = SolidError::Upstream {
                operation: "geom::op",
                code,
                entity: None,
            };
            assert_eq!(typed.sm_status(), before.sm_status(), "{failure:?}");
            assert_eq!(typed.upstream_status(), Some(code), "{failure:?}");
            assert_eq!(super::super::upstream_status(&typed), Some(code));
            assert_eq!(typed.kind(), failure.kind(), "{failure:?}");
            assert_eq!(typed.operation(), before.operation(), "{failure:?}");
            assert_eq!(typed.entity(), before.entity(), "{failure:?}");
            assert_eq!(typed.is_port_failure(), before.is_port_failure());
            assert_eq!(typed.is_status_answer(), before.is_status_answer());
            assert_eq!(
                typed.is_unported_or_cancelled(),
                before.is_unported_or_cancelled()
            );
            assert_eq!(typed.geom_failure(), Some(&failure));
        }
        assert_eq!(
            SolidError::geom("geom::op", GeomFailure::Missing("the edge's curve")).to_string(),
            "geom::op: the edge's curve is missing"
        );
        assert_eq!(
            SolidError::geom(
                "geom::op",
                GeomFailure::ToleranceTooSmall { tolerance: 0.0 }
            )
            .kind(),
            ErrorKind::InvalidInput
        );
        assert_eq!(SolidError::sm_err("geom::op").geom_failure(), None);
    }

    #[test]
    fn a_stage_failure_is_a_defect_and_a_typed_cause_keeps_its_status() {
        super::super::tests::assert_stage_failure(
            &SolidError::geom("geom::op", GeomFailure::StageFailed),
            "geom::op",
            SM_ERR,
        );
        for cause in [
            GeomFailure::Disjoint {
                a: [0.0, 1.0],
                b: [2.0, 3.0],
            },
            GeomFailure::PointOutsideExtent { u: 2.0, v: 0.5 },
            GeomFailure::ZeroDifferenceStep {
                parameter: 0,
                at: 0.5,
            },
        ] {
            let e = SolidError::geom("geom::op", cause);
            assert_eq!(e.upstream_status(), Some(SM_ERR), "{cause:?}");
            assert_eq!(e.kind(), ErrorKind::Failed, "{cause:?}");
            assert!(!e.is_defect(), "{cause:?}");
        }
        assert_eq!(
            SolidError::geom(
                "geom::op",
                GeomFailure::Disjoint {
                    a: [0.0, 1.0],
                    b: [2.0, 3.0]
                }
            )
            .to_string(),
            "geom::op: the intervals [0, 1] and [2, 3] are disjoint"
        );
    }

    /// A reviewed defect is of class 127 with the stage failure's status, and says why.
    #[test]
    fn a_reviewed_defect_is_class_127_with_its_reason() {
        let why = "the bracketing step lost its sign change, which the kernel's bracket guarantees";
        let defect = GeomFailure::Defect { why };
        super::super::tests::assert_defect(
            &SolidError::geom("geom::op", defect),
            &SolidError::geom("geom::op", GeomFailure::StageFailed),
            "geom::op",
            SM_ERR,
            &format!("geom::op: stage_failed: {why}"),
        );
        assert_eq!(
            SolidError::geom("geom::op", defect).geom_failure(),
            Some(&defect)
        );
    }

    /// The geometry utilities describe their failures: their library code builds no bare
    /// `Upstream` status.
    #[test]
    fn the_geom_routines_build_no_bare_statuses() {
        assert_eq!(
            super::super::query::tests::bare_statuses_in("geom", 30),
            Vec::<(String, usize)>::new()
        );
        // the Forms maths, cut out of `geom` into `solidcore-forms`
        for area in [
            "form_cage",
            "form_curves",
            "form_match",
            "form_pipe",
            "form_subdivision",
            "form_symmetry",
        ] {
            assert_eq!(
                super::super::query::tests::bare_statuses_in(area, 1),
                Vec::<(String, usize)>::new()
            );
        }
    }

    /// The sites that build a geometry-utility phrase cause only fall:
    /// per file, in the library code of `solidcore` and `solidcore-ops`, as
    /// [`super::super::site_scan`] counts them. A PR that converts sites lowers its
    /// files' counts here, and a file at 0 loses its line (the conversion guide:
    /// `docs/failure-codes-and-reproduction.md` §6).
    #[test]
    fn the_geom_phrase_cause_sites_only_shrink() {
        use super::super::site_scan::{assert_pinned, crate_sites, Builder, Scan, Wrappers};
        const PHRASES: Scan = Scan {
            builders: &[
                Builder::Variant("GeomFailure", "Failed"),
                Builder::Variant("GeomFailure", "Missing"),
                Builder::Method("geom_failed", Some(1)),
                Builder::Method("geom_missing", Some(1)),
            ],
            wrappers: Wrappers::Phrase,
        };
        #[rustfmt::skip] // one file per line, so conversions in parallel merge cleanly
        const PINNED: &[(&str, usize)] = &[];
        assert_pinned(
            "geometry-utility phrase-cause sites",
            &crate_sites(&PHRASES),
            PINNED,
        );
    }
}
