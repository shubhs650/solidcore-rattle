// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `error::mass` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::error::mass::*;

use super::{ErrorKind, Failure, Reason, SM_ERR, SM_ERR_NULL_POINTER};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::SolidError;

    /// The causes that took their class from their status have it whatever status they are
    /// recorded with (#21871).
    #[test]
    fn mass_causes_have_their_class_whatever_their_status() {
        crate::error::tests::assert_kind_of_cause(&[
            (MassFailure::Failed("x"), ErrorKind::Failed),
            (MassFailure::Integrand, ErrorKind::Failed),
            (MassFailure::Missing("x"), ErrorKind::Missing),
            (MassFailure::SkippedSpan, ErrorKind::Failed),
            (MassFailure::StepControl, ErrorKind::Failed),
        ]);
    }

    #[test]
    fn mass_failures_keep_the_status_and_kind_of_the_upstream_they_replace() {
        let cases = [
            (MassFailure::Failed("x"), SM_ERR),
            (MassFailure::Missing("x"), SM_ERR_NULL_POINTER),
            (MassFailure::StepControl, SM_ERR),
            (MassFailure::Integrand, SM_ERR),
            (MassFailure::SkippedSpan, SM_ERR),
        ];
        for (failure, code) in cases {
            let typed = SolidError::mass("mass::op", failure);
            let before = SolidError::Upstream {
                operation: "mass::op",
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
            assert_eq!(typed.mass_failure(), Some(&failure));
        }
        assert_eq!(
            SolidError::mass("mass::op", MassFailure::Missing("the edge's curve")).to_string(),
            "mass::op: the edge's curve is missing"
        );
        assert_eq!(
            SolidError::mass("mass::op", MassFailure::Failed("x")).kind(),
            ErrorKind::Failed
        );
        assert_eq!(SolidError::sm_err("mass::op").mass_failure(), None);
    }

    /// The named causes of the mass properties keep the status of the phrase each
    /// replaced, and have their class.
    #[test]
    fn the_mass_causes_keep_their_status_and_have_their_class() {
        use ErrorKind as K;
        let cases = [
            (
                MassFailure::EdgeWithoutCurve,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
            (
                MassFailure::FaceWithoutSurface,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
            (MassFailure::EdgeCurveSingular, SM_ERR, K::Degenerate),
            (MassFailure::TrimNotFinite, SM_ERR, K::InvalidInput),
            (
                MassFailure::FaceuseWithoutRegion,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
            (
                MassFailure::FaceWithoutFaceuse,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
            (
                MassFailure::FaceuseWithoutMate,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
            (
                MassFailure::EdgeuseWithoutEdge,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
            (
                MassFailure::EdgeuseWithoutVertexuse,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
            (
                MassFailure::VertexuseWithoutVertex,
                SM_ERR_NULL_POINTER,
                K::InvalidInput,
            ),
        ];
        for (failure, status, kind) in cases {
            let e = SolidError::mass("mass::op", failure);
            assert_eq!(e.upstream_status(), Some(status), "{failure:?}");
            assert_eq!(super::super::upstream_status(&e), Some(status));
            assert_eq!(e.sm_status(), Some(status), "{failure:?}");
            assert_eq!(e.kind(), kind, "{failure:?}");
            assert_eq!(e.mass_failure(), Some(&failure));
            assert!(!e.is_defect() && !e.is_refusal(), "{failure:?}");
        }
        // `edge_length`'s check keeps the `SM_ERR` of the phrase it replaced
        let e = Failure::new("mass::op", MassFailure::EdgeWithoutCurve)
            .with_status(SM_ERR)
            .into_error();
        assert_eq!(e.upstream_status(), Some(SM_ERR));
        assert_eq!(e.kind(), K::InvalidInput);
    }

    /// The mass-property routines build no bare `Upstream` status in their library
    /// code.
    #[test]
    fn the_mass_routines_build_no_bare_statuses() {
        super::super::bare_scan::assert_waiting("mass", 3, &[]);
    }

    /// A reviewed defect is of class 127 with the status of the phrase cause it replaces,
    /// and says why.
    #[test]
    fn a_reviewed_defect_is_class_127_with_its_reason() {
        let why =
            "the span list the integrator built has a gap, which its own subdivision never leaves";
        let defect = MassFailure::Defect { why };
        let op = "mass::op";
        super::super::tests::assert_defect(
            &SolidError::mass(op, defect),
            &SolidError::mass(op, MassFailure::Failed("x")),
            op,
            SM_ERR,
            &format!("{op}: stage_failed: {why}"),
        );
        let missing = Failure::new(op, defect)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error();
        super::super::tests::assert_defect(
            &missing,
            &SolidError::mass(op, MassFailure::Missing("x")),
            op,
            SM_ERR_NULL_POINTER,
            &format!("{op}: stage_failed: {why}"),
        );
        assert_eq!(missing.mass_failure(), Some(&defect));
    }

    /// The sites that build a mass-property phrase cause only fall:
    /// per file, in the library code of `solidcore` and `solidcore-ops`, as
    /// [`super::super::site_scan`] counts them. A PR that converts sites lowers its
    /// files' counts here, and a file at 0 loses its line (the conversion guide:
    /// `docs/failure-codes-and-reproduction.md` §6).
    #[test]
    fn the_mass_phrase_cause_sites_only_shrink() {
        use super::super::site_scan::{assert_pinned, crate_sites, Builder, Scan, Wrappers};
        const PHRASES: Scan = Scan {
            builders: &[
                Builder::Variant("MassFailure", "Failed"),
                Builder::Variant("MassFailure", "Missing"),
            ],
            wrappers: Wrappers::Phrase,
        };
        #[rustfmt::skip] // one file per line, so conversions in parallel merge cleanly
        const PINNED: &[(&str, usize)] = &[
        ];
        assert_pinned(
            "mass-property phrase-cause sites",
            &crate_sites(&PHRASES),
            PINNED,
        );
    }
}
