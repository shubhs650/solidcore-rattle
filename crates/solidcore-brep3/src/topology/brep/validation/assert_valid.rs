// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmBrep::AssertValid`: the whole-body topology check, its walk over every region,
//! shell, face, loop, edge and vertex, and the `check_brep` report SolidCraft reads.
//!
//! Upstream: `source/SMLib/src/SmBrep.cpp`, `SmSAGObject.cpp`, `SmOwningTopology.cpp`,
//! `SmTopology.cpp`, `SmRegion.cpp`, `SmShell.cpp`, `SmFace.cpp`, `SmFaceuse.cpp`,
//! `SmLoop.cpp`, `SmLoopuse.cpp`, `SmEdge.cpp`, `SmEdgeuse.cpp`, `SmVertex.cpp`,
//! `SmVertexuse.cpp`, `SmTopologyTraverser.cpp`, `SmCurve.cpp` (the virtual
//! `AssertValid`), `source/SMLib/inc/SmAssertArray.h` (the report macros).
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`assert_valid`] | `SmBrep::AssertValid` |
//! | [`check_brep`], [`check_brep_with_keys`], [`BrepCheck`] | the capi `smlib_brep_check` sequence (`ValidatePointers`, then `AssertValid`) |
//! | [`CheckLevel`] | `SmAssertTestLevel` (`SM_LEVEL_0`..`SM_LEVEL_2`) |
//! | `brep::sub_topology` (private) | `SmBrep::AssertSubTopology`, the `SmBrep` branch of `SmTopologyTraverser::GetSubTopology` |
//! | `brep::tolerances` (private) | `SmBrep::ValidateAndUpdateTolerances(TRUE, ...)` |
//! | [`validate_and_update_tolerances`], [`ToleranceGaps`] | `SmBrep::ValidateAndUpdateTolerances` |
//! | `brep::collect_regions`, `brep::adjacent_regions` (private) | `SmTopologyTraverser::CollectRegions`, `SmRegion::GetAdjacentRegions` |
//! | `base::topology`, `base::owning` (private) | `SmTopology::AssertValid`, `SmOwningTopology::AssertValid`, `SmSAGObject::AssertValid` |
//! | `shell::region`, `shell::shell` (private) | `SmRegion::AssertValid`, `SmShell::AssertValid`, `sm_GetShellVertices`, `sm_GetShellFaceuses`, `SmEdgeuse::GetConnectedEdgeuses` |
//! | `face::face`, `face::faceuse` (private) | `SmFace::AssertValid` (level 0 and the level-2 tests whose callees exist), `SmFaceuse::AssertValid`, `sm_AssertTestFace39` |
//! | `loops::loop_`, `loops::loopuse` (private) | `SmLoop::AssertValid`, `SmLoopuse::AssertValid` |
//! | `edge::edge`, `edge::edgeuse`, `edge::curve` (private) | `SmEdge::AssertValid`, `sm_AssertTestEdge14`, `SmEdgeuse::AssertValid`, the virtual `SmCurve::AssertValid` |
//! | `vertex::vertex`, `vertex::vertexuse` (private) | `SmVertex::AssertValid`, `SmVertexuse::AssertValid` |
//! | [`curve_assert_valid`] | the virtual `SmCurve::AssertValid` of a free-standing curve |
//! | `curves` (private) | `SmOffsetCurve`, `SmProjectedCurve`, `SmHermiteCurve`, `SmCrvOnSurf`, `SmCrvInVolume::AssertValid` |
//! | `seams` (private) | the callees other packages port (see that module) |
//!
//! Deviations: object pointers are arena identities; the report helpers implement the
//! release `SM_ASSERT_*_REPORT` macros (a test runs when the level is at least its
//! own, its predicate and value are evaluated lazily, and a passed test clears
//! `GetLastAdd`). `SM_LEVEL_GIVEN` (4) runs every test and skips the base classes, as
//! upstream; release builds ignore `pTestRequests`. Context identity, mark bounds and
//! the doubly linked list rings are intrinsic to the arenas, so those tests always pass
//! (they still run, in native order); list membership and owner back links are checked
//! against indices built once per call. The walks are bounded loops (no recursion);
//! the radial edge-use walks stop with [`SolidError::InvalidInput`] after visiting more
//! uses than the edge has (upstream loops forever). Calls into checks not yet ported go
//! through `seams` and return [`SolidError::Unported`]. Warning text (`WARN`,
//! `SE_MSG`, `smos_WriteBuffer`) and debug drawing are omitted. `CalculateBoundingBox`
//! in the validate-only tolerance pass is not called (its size is used only when
//! fixing). Statuses upstream ignores are ignored here too. [`BrepCheck`]'s summary
//! (failures, lines, count, validity) leaves out the warnings `AssertValid` reports
//! without failing ([`AssertReport::is_warning`], `SmBrep` test 21), as the capi does,
//! and omits the owner tag of a report without owner type; the report lists keep
//! them. [`check_brep`] refuses a B-rep of [`NamingScheme::Unknown`] (#2013).
pub(crate) use ::solidcore_geom::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep1::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::*;

pub mod brep;
pub mod edge;
pub mod loops;
pub mod seams;
pub mod shell;
pub mod vertex;

pub(crate) use edge::edge_ends;

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use super::{
    object_info, validate_pointers_excluding, validate_pointers_traced, Object, PointerCheck,
    UV_TRIM_SPACE,
};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::assert_array::{
    obj_type_string, AssertArray, AssertReport, ObjectKey, ReportSpec,
};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::UNDEF_DOUBLE;
use crate::topology::{Brep, BrepId, FaceId, NamingScheme};

/// The test level of a check (`SmAssertTestLevel`): `Level0` runs the fewest tests,
/// `Level2` all of them. SolidCraft's "Basic" check is `Level0`, "Full" is `Level2`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CheckLevel {
    /// `SM_LEVEL_0`.
    Level0 = 0,
    /// `SM_LEVEL_1`: adds the geometry checks.
    Level1 = 1,
    /// `SM_LEVEL_2`: every test.
    Level2 = 2,
}

impl CheckLevel {
    /// The upstream enumerator value (0, 1 or 2).
    #[must_use]
    pub const fn code(self) -> u8 {
        self as u8
    }
}

/// What a check holds the tolerance pass to ([`check_brep_scoped`], [`assert_valid_scoped`]).
///
/// [`ValidityScope::Body`] is the rule for every body: a vertex's gaps to its edges and faces
/// within half its tolerance, an edge's gap to its faces within its tolerance. A body a stitch
/// produced ([`ValidityScope::Stitched`]) may also carry a gap past those, up to the sum of the
/// two zones it spans (vertex and edge, vertex and face, edge and face), where the tolerance ball
/// that covers it is proven to reach no topology it does not bound
/// ([`pointers::vertex_ball_reaches`], [`pointers::edge_tube_reaches`]: boxes, never samples; a
/// proof that cannot be made leaves the gap reported).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ValidityScope {
    /// The rule for every body.
    #[default]
    Body,
    /// A body a stitch produced.
    Stitched,
}

/// The result of [`check_brep`]: the pointer check, then (when it found nothing) the
/// whole-body `AssertValid`, as the capi `smlib_brep_check` runs them.
///
/// The report lists are upstream's, warnings included; the summary
/// ([`BrepCheck::failures`], [`BrepCheck::lines`], [`BrepCheck::failure_count`],
/// [`BrepCheck::is_valid`]) leaves the warnings out ([`AssertReport::is_warning`]:
/// `SmBrep` test 21, which `AssertValid` reports without failing), as the capi does;
/// [`BrepCheck::warnings`] lists them.
#[derive(Debug, Clone)]
pub struct BrepCheck {
    /// What `ValidatePointers` concluded.
    pub pointers: PointerCheck,
    /// The pointer check's reports, in native order.
    pub pointer_reports: AssertArray,
    /// `AssertValid`'s return; `None` when it was skipped because the pointer check
    /// reported failures.
    pub assert_valid: Option<bool>,
    /// `AssertValid`'s reports, in native order.
    pub reports: AssertArray,
}

impl BrepCheck {
    /// The failed reports (`!m_bOK`) that are not warnings
    /// ([`AssertReport::is_warning`]): pointer reports first, then `AssertValid`'s.
    pub fn failures(&self) -> impl Iterator<Item = &AssertReport> {
        self.pointer_reports
            .reports()
            .iter()
            .chain(self.reports.reports())
            .filter(|r| is_failure(r))
    }

    /// The warnings ([`AssertReport::is_warning`]: reported, `!m_bOK`, without failing
    /// the check), in the order of [`BrepCheck::failures`].
    pub fn warnings(&self) -> impl Iterator<Item = &AssertReport> {
        self.pointer_reports
            .reports()
            .iter()
            .chain(self.reports.reports())
            .filter(|r| !r.ok && r.is_warning())
    }

    /// The number of report lines ([`BrepCheck::lines`]), including the synthetic
    /// lines for a failed status without a report; warnings do not count.
    #[must_use]
    pub fn failure_count(&self) -> usize {
        self.lines().len()
    }

    /// `true` when the check produced no failure line: a body whose only reports are
    /// warnings ([`BrepCheck::warnings`]) is valid.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.failure_count() == 0
    }

    /// One line per failure (warnings left out), as the capi formats them:
    /// `<reporting type>::Test #<n> <name>: <message> [owner <owner type>]` (without the
    /// owner tag when the report names no owner type), plus
    /// `SmBrep::ValidatePointers failed without a report` when the pointer check did not
    /// pass and reported no failure, `AssertValid skipped: ValidatePointers failed` when it was
    /// skipped, and `SmBrep::AssertValid failed without a report` when `AssertValid`
    /// returned `false` without reporting a failure.
    #[must_use]
    pub fn lines(&self) -> Vec<String> {
        self.classified()
            .into_iter()
            .map(|(class, report)| match (class, report) {
                (_, Some(r)) => report_line(r),
                (FailureClass::Pointers(_), None) => {
                    "SmBrep::ValidatePointers failed without a report".to_string()
                }
                (FailureClass::AssertValidSkipped, None) => {
                    "AssertValid skipped: ValidatePointers failed".to_string()
                }
                (FailureClass::AssertValidWithoutReport | FailureClass::Report { .. }, None) => {
                    "SmBrep::AssertValid failed without a report".to_string()
                }
            })
            .collect()
    }

    /// How many failure lines ([`BrepCheck::lines`]) of each [`FailureClass`] the check
    /// has.
    #[must_use]
    pub fn failure_classes(&self) -> BTreeMap<FailureClass, usize> {
        let mut out = BTreeMap::new();
        for (class, _) in self.classified() {
            let n: &mut usize = out.entry(class).or_default();
            *n = n.saturating_add(1);
        }
        out
    }

    /// The failure classes `self` has more lines of than `before` has, each with how many
    /// more, in [`FailureClass`] order: what a body has failing that `before` (the body it
    /// was made from) did not. A class `before` has as many lines of, or more, is not
    /// listed.
    #[must_use]
    pub fn failures_beyond(&self, before: &BrepCheck) -> Vec<(FailureClass, usize)> {
        let had = before.failure_classes();
        self.failure_classes()
            .into_iter()
            .filter_map(|(class, n)| {
                let more = n.saturating_sub(had.get(&class).copied().unwrap_or(0));
                (more > 0).then_some((class, more))
            })
            .collect()
    }

    /// Name the first check that gained a failure, including a failed check without a report.
    pub fn first_new_failure_name(&self, before: &Self) -> Option<&'static str> {
        let (class, _) = self.failures_beyond(before).into_iter().next()?;
        Some(match class {
            FailureClass::Report { .. } => self
                .failures()
                .find(|r| FailureClass::of(r) == class)
                .map_or("the edited B-rep failed validation", |r| r.name),
            FailureClass::Pointers(_) => "ValidatePointers failed",
            FailureClass::AssertValidSkipped => {
                "AssertValid was skipped after ValidatePointers failed"
            }
            FailureClass::AssertValidWithoutReport => "AssertValid failed without a report",
        })
    }

    /// The failure lines in [`BrepCheck::lines`] order, each with its class and its report
    /// (`None` for a synthetic line).
    fn classified(&self) -> Vec<(FailureClass, Option<&AssertReport>)> {
        let mut out = Vec::new();
        let pointer_failures = self.pointer_reports.reports().iter().any(is_failure);
        if !self.pointers.is_passed() && !pointer_failures {
            out.push((FailureClass::Pointers(self.pointers), None));
        }
        out.extend(
            self.pointer_reports
                .reports()
                .iter()
                .filter(|r| is_failure(r))
                .map(|r| (FailureClass::of(r), Some(r))),
        );
        if pointer_failures {
            out.push((FailureClass::AssertValidSkipped, None));
            return out;
        }
        if self.assert_valid == Some(false) && !self.reports.reports().iter().any(is_failure) {
            out.push((FailureClass::AssertValidWithoutReport, None));
        }
        out.extend(
            self.reports
                .reports()
                .iter()
                .filter(|r| is_failure(r))
                .map(|r| (FailureClass::of(r), Some(r))),
        );
        out
    }
}

/// What one failure line of a [`BrepCheck`] is, leaving out where: the test that failed
/// and the type of the object it is about, not which object (an operation that rebuilds a
/// body's entities gives them new identities, so a failure is compared with its input's
/// by class: [`BrepCheck::failures_beyond`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum FailureClass {
    /// A failed report: its reporting type, label table, test and owner type.
    Report {
        /// [`AssertReport::reporting_type`].
        reporting_type: i64,
        /// [`AssertReport::list_index`].
        list_index: u64,
        /// [`AssertReport::test_index`].
        test_index: u64,
        /// [`AssertReport::owner_type`].
        owner_type: i64,
    },
    /// `ValidatePointers` did not pass ([`PointerCheck`]) and reported no failure.
    Pointers(PointerCheck),
    /// `AssertValid` was skipped: `ValidatePointers` reported a failure.
    AssertValidSkipped,
    /// `AssertValid` failed without a report.
    AssertValidWithoutReport,
}

impl FailureClass {
    fn of(r: &AssertReport) -> Self {
        Self::Report {
            reporting_type: r.reporting_type,
            list_index: r.list_index,
            test_index: r.test_index,
            owner_type: r.owner_type,
        }
    }
}

/// A report the summary counts: failed (`!m_bOK`) and not a warning.
pub fn is_failure(r: &AssertReport) -> bool {
    !r.ok && !r.is_warning()
}

/// The capi line of one report; the owner tag only when the report names an owner type.
pub fn report_line(r: &AssertReport) -> String {
    let head = format!(
        "{}::Test #{} {}: {}",
        obj_type_string(r.reporting_type),
        r.test_index,
        r.name,
        r.format_log_message(),
    );
    match r.owner_type_string {
        Some(owner) => format!("{head} [owner {owner}]"),
        None => head,
    }
}

/// (not upstream) Whether the faces round each of `edges` read in order round it: the radial
/// edge-use walk of [`check_brep`]'s edge test (tests 8-11, at level 0), of a manifold or
/// spine edge, and no other test. It reads only the edges' curves, their faces' surfaces and
/// the edge uses round them, so unlike [`check_brep_local`] it needs no naming scheme (the
/// owners of the geometry, which it does not test) and runs neither the tolerance pass nor the
/// tests of the edges' vertices: `false` says only that some edge's faces are out of order.
/// Nothing is reported or written to `b`'s topology.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge `b` does not have; those of the walk (an edge
/// use round a manifold edge that is not in a loop, a radial walk that does not close).
pub fn edges_read_in_radial_order(
    k: &mut Kernel,
    b: &mut Brep,
    edges: &[crate::topology::EdgeId],
) -> Result<bool> {
    const OP: &str = "topology::brep::validation::edges_read_in_radial_order";
    if edges.iter().any(|e| !b.edge_list().contains(e)) {
        return Err(SolidError::invalid_input(
            OP,
            "an edge to check is not an edge of the B-rep",
        ));
    }
    // the walk reads no geometry owner: any identity serves
    let keys = |e: EntityRef| crate::topology::owner_identity_of(NamingScheme::Notify, None, e);
    let index = base::Index::new(b);
    let mut cx = Cx {
        rep: Rep {
            array: None,
            level: CheckLevel::Level0.code(),
            stitched: false,
        },
        keys: &keys,
        given: &BTreeSet::new(),
        index,
        edge_sets: edge::EdgeSets::default(),
        net_gaps: NetGapCache::default(),
        face_surfaces: FaceSurfaceCache::default(),
    };
    let mut ok = true;
    for &e in edges {
        k.check_cancelled(OP)?;
        ok &= edge::radial_order_alone(k, b, &mut cx, e)?;
    }
    Ok(ok)
}

/// (not upstream, #21105) The B-rep a check runs on in place of `b`: a copy standing for it,
/// its faces' definitions kept ([`Brep::clone_standing_for_self_keeping_definitions`]), where
/// one of its faces lacks UV trim curves
/// ([`face_uv_curves_present`](crate::topology::trimming_tools::face_uv_curves_present)),
/// else `None`, and the check runs on `b`. The walk builds a face's missing trims (`CheckFace`,
/// a vertex use's UV point), and attaching a trim raises the tolerances of its edge and
/// vertices by an amount that depends on the trims the edge already has, so a check run on
/// `b` would leave those trims and raises, in the walk's order, on the body it was asked
/// about. On the copy the check builds and reads the same trims and reports the same, and `b`
/// keeps none of it: no trims, no raised tolerances, and none of the gaps or repairs the check
/// stores. A body that has its trims, the one a caller makes once
/// ([`create_missing_uv_trim_curves`](crate::topology::brep::p2::create_missing_uv_trim_curves)),
/// is checked on itself and builds none. A face whose trims cannot be looked up (a broken
/// loop link) counts as lacking them: the check, on the copy, is what reports the link.
///
/// # Errors
///
/// Those of the copy's geometry copies.
pub fn standing_where_trims_lack(b: &Brep) -> Result<Option<Brep>> {
    for &f in b.face_list() {
        if !trims_present(b, f) {
            return Ok(Some(b.clone_standing_for_self_keeping_definitions()?));
        }
    }
    Ok(None)
}

/// Whether face `f` of `b` has its UV trim curves; `false` where they cannot be looked up.
pub fn trims_present(b: &Brep, f: FaceId) -> bool {
    matches!(
        crate::topology::trimming_tools::face_uv_curves_present(b, f),
        Ok(true)
    )
}

/// (not upstream, #21131) Gives `standing`, the copy [`standing_where_trims_lack`] made for
/// `b`, its faces' missing UV trims before the check runs on it, so a check builds each of
/// them once. Each face's are built as `CheckFace` builds them
/// ([`create_uv_trim_curves`](crate::topology::trimming_tools::create_uv_trim_curves)), in
/// the pointer pass's face order, with the raise of their edges' and vertices' tolerances held
/// ([`Kernel::with_held_trim_raise_ref`]), so every test of the check still judges the body's
/// own tolerances. Returns the faces it built trims for or tried to: the pointer pass checks
/// them on a copy of its own made from this one, as it checks a face without trims, so it
/// builds none of the trims built here again and writes nothing for those faces on this copy
/// (so the second pass may still be skipped), and the walk builds none. Without this the
/// pointer pass builds them on a copy of its own, which it drops, and the walk builds them
/// again on this one. A face whose neighbourhood passed the check before
/// ([`face_clean`](crate::geom::check_memo::face_clean)) is left to the check, which skips its
/// tests. A face whose trims cannot all be built (a failed build, a broken link) keeps on the
/// copy those that were, like every other face, and is left to the check: `CheckFace` finds
/// its trims missing and reports its `UVTrimCurve` test
/// ([`check_face`](crate::topology::trimming_tools::check_face)), as on a copy nothing was
/// built for.
///
/// # Errors
///
/// Those of the face lookups; a cancellation.
pub fn give_face_trims(k: &Kernel, standing: Option<&mut Brep>) -> Result<BTreeSet<FaceId>> {
    let mut given = BTreeSet::new();
    let Some(copy) = standing else {
        return Ok(given);
    };
    for f in crate::topology::brep::faces(copy, None)? {
        if trims_present(copy, f) || crate::geom::check_memo::face_clean(k, f) {
            continue;
        }
        k.check_cancelled("topology::brep::validation::check_brep")?;
        given.insert(f);
        let built = k.with_held_trim_raise_ref(|k| {
            crate::topology::trimming_tools::create_uv_trim_curves(k, copy, f)
        });
        if let Err(e) = built {
            if e.is_cancelled() {
                return Err(e);
            }
        }
    }
    Ok(given)
}

/// The virtual `AssertValid(pAList, eTestLevel, SM_NO_WALK)` of a curve outside any
/// B-rep (as the edge and edge-use checks run it on their curves): the checks of
/// `curve`'s class and, unless `level` is `SM_LEVEL_GIVEN` (4), of its base classes,
/// with the contained objects of a compound curve checked as upstream. The curve
/// reports as `key`; an ellipse's polar converter and contained objects report under
/// `key ^ (n << 48)` (`n = 1, 2, ..` in walk order), so keep bits 48.. of `key`
/// clear. Failed checks are appended to `reports` in native order. Returns `true`
/// when every check passed.
///
/// # Errors
///
/// [`crate::SolidError::InvalidInput`] for a level above 4 or where upstream's
/// behaviour is undefined (an offset curve without a base curve; a report past the
/// end of its label table); [`crate::SolidError::Unported`] from a check not yet
/// ported; those of the geometric callees.
pub fn curve_assert_valid(
    k: &Kernel,
    curve: &mut crate::curve::curve::Curve,
    reports: Option<&mut AssertArray>,
    level: u8,
    key: ObjectKey,
) -> Result<bool> {
    if level > LEVEL_GIVEN {
        return Err(super::invalid("invalid assert test level"));
    }
    let mut walk = curves::Walk::new(key);
    let polar_key = walk.next_key()?;
    edge::curve_in_walk(
        k, curve, reports, level, key, polar_key, None, None, &mut walk,
    )
}

impl BrepCheck {
    /// Locate a tight-but-nonzero UV spline radius refusal in the same B-rep this
    /// check inspected. Return the edge of that trim, not an arena index from the
    /// diagnostic text. An edge's trims on its two faces draw one curve, so both may
    /// be refused: they name their one edge. Other findings are left unnamed.
    #[must_use]
    pub fn tight_uv_trim_edge(&self, brep: &Brep) -> Option<crate::topology::EdgeId> {
        // (a count past the reports: a check that failed without one)
        if !self.pointers.is_passed()
            || self.assert_valid.is_none()
            || self.failure_count() != self.failures().count()
        {
            return None;
        }
        let mut edges = self
            .failures()
            .map(|failure| Self::tight_uv_trim_edge_of(failure, brep));
        let edge = edges.next()??;
        edges.all(|other| other == Some(edge)).then_some(edge)
    }

    /// The edge of the UV trim whose tight radius `failure` reports.
    fn tight_uv_trim_edge_of(
        failure: &AssertReport,
        brep: &Brep,
    ) -> Option<crate::topology::EdgeId> {
        if failure.test_index != 13
            || obj_type_string(failure.reporting_type) != "SmBSplineCurve"
            || failure.name != "Bad CurveCusp"
            || !failure.value.is_finite()
            || !failure.tol3d.is_finite()
            || failure.value <= 0.0
            || failure.value >= failure.tol3d
        {
            return None;
        }
        let key = failure.owner?;
        let mut edges = crate::topology::brep::p2::edgeuses(brep, None)
            .ok()?
            .into_iter()
            .filter(|id| uv_trim_reporter(*id) == key)
            .filter_map(|id| {
                let use_ = brep.edgeuse(id).ok()?;
                use_.uv_trim_curve.as_ref()?;
                use_.edge
            });
        let edge = edges.next()?;
        edges.next().is_none().then_some(edge)
    }
}

/// The B-rep object (`this` of `SmBrep::AssertValid`).
pub const fn brep_object() -> Object {
    Object::Topology(EntityRef::Brep(BrepId::from_index(0)))
}
