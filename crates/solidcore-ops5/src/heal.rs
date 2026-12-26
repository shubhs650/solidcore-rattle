// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::BTreeMap;

use solidcore::heal::bad_gaps::{heal_bad_gaps, BadGapHealed, GapRefusal};
use solidcore::heal::curve_cusps::{
    heal_curve_cusps as kernel_heal_curve_cusps, CurveCuspHealed, CuspRefusal,
};
use solidcore::heal::face_loops::{heal_face_loops as core_heal_face_loops, LoopRefusal};
use solidcore::heal::periodic_seams::{
    heal_periodic_seams as core_heal_periodic_seams, PeriodicSeamHealed, SeamHealKind, SeamRefusal,
};
use solidcore::heal::tolerance_defects::{heal_short_edges_and_slivers, Healed, Refusal};
use solidcore::topology::brep::p3::{brep_copy_mapped, edit_brep};
use solidcore::topology::Brep;
use solidcore::EntityRef;
use solidcore_record::brep::Brep as Record;

use crate::body::{finish, Body, Expect};
use crate::check::{CheckLevel, CheckReport};
use crate::order::Order;
use crate::session::run_on;
use crate::split::copies_of;
use crate::{Error, Result};

/// A healed body ([`heal_tolerance_defects`]).
#[derive(Debug)]
pub struct HealedBody {
    /// The healed body.
    pub body: Body,
    /// Its record, in canonical order.
    pub record: Record,
    /// For each face of [`HealedBody::record`], the index of the record face of the body as it
    /// came (in the order given) that it is: the heal only removes faces, never makes one.
    pub face_source: Vec<usize>,
}

/// How many failures of each class (reporting type and number, `SmEdge::Test #7`) a check
/// reports.
pub fn classes(report: &CheckReport) -> BTreeMap<String, usize> {
    let mut out = BTreeMap::new();
    for l in report.text.lines() {
        let Some((owner, rest)) = l.split_once("::Test #") else {
            continue;
        };
        let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
        if !digits.is_empty() {
            *out.entry(format!("{owner}::Test #{digits}")).or_insert(0) += 1;
        }
    }
    out
}

pub fn count_grown_tolerances(
    b: &Brep,
    tolerances: &[(EntityRef, f64)],
    max_orig_tol: Option<f64>,
) -> usize {
    let mut grew = 0usize;
    for &(x, before) in tolerances {
        let after = match x {
            EntityRef::Edge(e) => b.edge(e).ok().map(|r| r.tolerance),
            EntityRef::Vertex(v) => b.vertex(v).ok().map(|r| r.tolerance),
            _ => None,
        };
        if after.is_some_and(|t| t > before || t.is_nan()) {
            grew += 1;
        }
    }
    if let Some(max_orig) = max_orig_tol {
        for &e in b.edge_list() {
            if b.edge(e)
                .is_ok_and(|r| r.tolerance > max_orig || r.tolerance.is_nan())
            {
                grew += 1;
            }
        }
        for &v in b.vertex_list() {
            if b.vertex(v)
                .is_ok_and(|r| r.tolerance > max_orig || r.tolerance.is_nan())
            {
                grew += 1;
            }
        }
    }
    grew
}

/// What [`heal_curve_cusps`] found and did.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveCuspReport {
    /// The full check of the body as it came; `None` when nothing changed (or could not run).
    pub before: Option<CheckReport>,
    /// The full check of the healed copy, or `None` if no heal was tried or checked.
    pub after: Option<CheckReport>,
    /// Whether the healed copy is the result.
    pub kept: bool,
    /// 3D edge curves trimmed to `edge.interval`.
    pub trimmed_edges: usize,
    /// 3D edges split at cusps or sharp ends.
    pub split_edges: usize,
    /// 3D edge curves refitted within edge tolerance.
    pub refit_edges: usize,
    /// 2D UV trim curves smoothly rebuilt and certified within edge tolerance.
    pub healed_trims: usize,
    /// Largest certified gap after any refit or UV trim rebuild, mm.
    pub largest_gap: f64,
    /// Edges and UV trims that failed `Test #13/#14` and could not be healed safely, each with why.
    pub refused: Vec<String>,
    /// Why the healed copy was not kept, when it was not.
    pub why_not: Option<String>,
}

fn cusp_refusal_text(r: &CuspRefusal) -> &'static str {
    match r {
        CuspRefusal::MissingGeometry => "missing geometry or invalid interval",
        CuspRefusal::InvalidInterval => "interval could not be trimmed or matched",
        CuspRefusal::SplitTooShort => "split piece would be shorter than edge tolerance",
        CuspRefusal::NotCertifiedWithinTolerance => {
            "replacement could not be certified within tolerance"
        }
        CuspRefusal::StillFailsCheck => "replacement curve still fails curve check",
    }
}

fn summarise_curve_cusps(healed: &CurveCuspHealed, report: &mut CurveCuspReport) {
    report.trimmed_edges = healed.trimmed_edges.len();
    report.split_edges = healed.split_edges.len();
    report.refit_edges = healed.refit_edges.len();
    report.healed_trims = healed.healed_trims.len();
    report.largest_gap = healed
        .refit_edges
        .iter()
        .map(|e| e.certified_gap)
        .chain(healed.healed_trims.iter().map(|t| t.certified_gap))
        .fold(0.0, f64::max);
    report.refused = healed
        .refused_edges
        .iter()
        .map(|(_, r)| format!("3D edge curve left: {}", cusp_refusal_text(r)))
        .chain(
            healed
                .refused_trims
                .iter()
                .map(|(_, _, r)| format!("2D UV trim left: {}", cusp_refusal_text(r))),
        )
        .collect();
}

/// Heals `SmBSplineCurve::Test #13` (2D UV trim curves) and `SmBSplineCurve::Test #14` (3D edge
/// curves) on `body` (its record faces in `order`) without raising any edge, vertex, or face
/// tolerance (`solidcore::heal::curve_cusps`). Returns `None` (keep `body`) when nothing changed,
/// when `body` already passes the full check, or when the healed copy is not strictly better with
/// zero regressed test classes. `body` is checked only when the heal made an edit, and before
/// either proof (its copy's, the healed copy's): a body the check passes is given back without
/// them.
///
/// # Errors
/// [`Error::Argument`] for an `order` not of `body`; [`Error::Cancelled`] when stopped; those of
/// [`Body::check`], copy, or record conversion.
pub fn heal_curve_cusps(
    body: &Body,
    order: &Order,
) -> Result<(Option<HealedBody>, CurveCuspReport)> {
    let mut report = CurveCuspReport {
        before: None,
        after: None,
        kept: false,
        trimmed_edges: 0,
        split_edges: 0,
        refit_edges: 0,
        healed_trims: 0,
        largest_gap: 0.0,
        refused: Vec::new(),
        why_not: None,
    };
    {
        let g = body.lock();
        let unique: std::collections::BTreeSet<_> = order.faces.iter().copied().collect();
        if unique.len() != order.faces.len()
            || order.faces.len() != g.face_list().len()
            || order.faces.iter().any(|&f| g.face(f).is_err())
        {
            return Err(Error::Argument);
        }
    }
    let made = run_on("heal_curve_cusps", &[("brep", body)], |k| {
        let (mut a, expect_copy, copies, tolerances, max_orig_tol) = {
            let g = body.lock();
            let (a, map) = brep_copy_mapped(k, &g)?;
            let (expect_copy, _) = brep_copy_mapped(k, &g)?;
            let Some(copies) = copies_of(&map, &order.faces, EntityRef::Face, |e| match e {
                EntityRef::Face(f) => Some(f),
                _ => None,
            }) else {
                return Ok(Err(Error::Exception));
            };
            let mut tolerances = Vec::new();
            let mut max_orig_tol = g.tolerance();
            for &e in g.edge_list() {
                let tol = g.edge(e)?.tolerance;
                max_orig_tol = max_orig_tol.max(tol);
                if let Ok(Some(EntityRef::Edge(c))) = map.get_at(Some(EntityRef::Edge(e))) {
                    tolerances.push((EntityRef::Edge(c), tol));
                }
            }
            for &v in g.vertex_list() {
                let tol = g.vertex(v)?.tolerance;
                max_orig_tol = max_orig_tol.max(tol);
                if let Ok(Some(EntityRef::Vertex(c))) = map.get_at(Some(EntityRef::Vertex(v))) {
                    tolerances.push((EntityRef::Vertex(c), tol));
                }
            }
            (a, expect_copy, copies, tolerances, max_orig_tol)
        };
        let healed = match edit_brep(k, &mut a, |k, b, scope| {
            kernel_heal_curve_cusps(k, b, scope.env)
        }) {
            Ok(h) => h,
            Err(e) if e.is_cancelled() => return Err(e),
            Err(e) => return Ok(Ok(Err(format!("the cusp heal failed: {e}")))),
        };
        Ok(Ok(Ok((
            a,
            expect_copy,
            healed,
            copies,
            tolerances,
            max_orig_tol,
        ))))
    });
    // An error from the run is an error only for a body the check fails: a body it passes needs
    // no heal, and is given back as it is.
    let made = match made.and_then(|r| r) {
        Ok(made) => made,
        Err(e @ (Error::Cancelled | Error::OutOfFuel { .. })) => return Err(e),
        Err(e) => {
            let before = body.check(CheckLevel::All)?;
            if !before.is_valid() {
                return Err(e);
            }
            report.before = Some(before);
            report.why_not = Some("the body passes the check".into());
            return Ok((None, report));
        }
    };
    let (a, mut expect_copy, healed, copies, tolerances, max_orig_tol) = match made {
        Ok(made) => made,
        Err(why) => {
            report.why_not = Some(why);
            return Ok((None, report));
        }
    };
    if healed.any_changed() {
        let grew = count_grown_tolerances(&a, &tolerances, Some(max_orig_tol));
        if grew > 0 {
            report.why_not = Some(format!("the heal would grow {grew} tolerances"));
            return Ok((None, report));
        }
    }
    summarise_curve_cusps(&healed, &mut report);
    // check-once: a heal that changed nothing gives back no body, so nothing is checked or proved.
    if !healed.any_changed() {
        report.why_not = Some("no curve cusp could be healed".into());
        return Ok((None, report));
    }
    // The body's check decides whether the healed copy is kept at all, so it runs before either
    // proof: a body it passes is given back as it is, and neither the body's copy nor the healed
    // copy is proved (check-once). A passing body was never kept whatever the proofs said.
    let before = body.check(CheckLevel::All)?;
    report.before = Some(before.clone());
    if before.is_valid() {
        report.why_not = Some("the body passes the check".into());
        return Ok((None, report));
    }
    let finished = run_on("heal_curve_cusps", &[("brep", body)], |k| {
        let expect = Expect::of(k, &mut expect_copy)?;
        Ok(Ok(match finish(k, a, expect)? {
            Ok(a) => {
                // Verify post-`finish` (including any UV trims added for closed-solid naming)
                // that no existing or newly created edge/vertex tolerance grew.
                let grew = count_grown_tolerances(&a, &tolerances, Some(max_orig_tol));
                if grew > 0 {
                    Err(format!("the heal would grow {grew} tolerances"))
                } else {
                    Ok(a)
                }
            }
            Err(e) => Err(format!("the healed copy fails the result contract: {e:?}")),
        }))
    });
    // the body fails the check, so an error from the proofs is the caller's
    let healed_brep = match finished.and_then(|r| r)? {
        Ok(a) => a,
        Err(why) => {
            report.why_not = Some(why);
            return Ok((None, report));
        }
    };
    let candidate = Body::new(healed_brep);
    let after = candidate.check(CheckLevel::All)?;
    let was = classes(&before);
    let new: Vec<String> = classes(&after)
        .into_iter()
        .filter(|(class, n)| *n > was.get(class).copied().unwrap_or(0))
        .map(|(class, _)| class)
        .collect();
    report.after = Some(after.clone());
    if !new.is_empty() {
        report.why_not = Some(format!(
            "the healed body fails more tests of a kind than the body: {}",
            new.join(", ")
        ));
        return Ok((None, report));
    }
    if after.failures >= before.failures {
        report.why_not = Some(format!(
            "the healed body fails {} tests, the body {}",
            after.failures, before.failures
        ));
        return Ok((None, report));
    }
    let (record, healed_order) = candidate.to_record()?;
    let rec_grew = {
        let g = candidate.lock();
        count_grown_tolerances(&g, &tolerances, Some(max_orig_tol))
    };
    if rec_grew > 0 {
        report.why_not = Some(format!("the heal would grow {rec_grew} tolerances"));
        return Ok((None, report));
    }
    let face_source = healed_order
        .faces
        .iter()
        .map(|f| copies.iter().position(|c| c == f))
        .collect::<Option<Vec<usize>>>()
        .ok_or(Error::Exception)?;
    report.kept = true;
    Ok((
        Some(HealedBody {
            body: candidate,
            record,
            face_source,
        }),
        report,
    ))
}
