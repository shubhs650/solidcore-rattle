// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Booleans: two bodies' union, difference or intersection (`SmApiBoolean`), a list's union
//! level by level, the boolean of planar sheets on one plane (`SmApiBoolean2d`), and imprinting
//! one body's edges on another (`SmApiBooleanWithOptions(SM_BO_IMPRINT)`).
//!
//! Each takes its operands by value, as the kernel does: it edits the first and consumes the
//! second. An application that keeps its operands copies them first ([`Body::copy`]). While a
//! failure callback is installed, the operands are written before the call (`run_taking`), so a
//! failure reports them as they came in.
//!
//! **What a solid's result must be** is the caller's choice ([`Contract`], every family's). By default a
//! boolean tests its operands and its result for closure only ([`Contract::Closed`]): solid
//! operands (closed, manifold) must give a closed result, and nothing is proved, so a boolean
//! costs the boolean. [`Contract::Proved`] (the `_with` calls) also proves each operand and
//! the result valid and facing out, refuses a result it cannot prove, and keeps the proof on
//! the result for the next proved operation that takes it (#14830).
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::sync::atomic::{AtomicBool, Ordering};

use solidcore::boolean::apart::{union_if_apart, Apart};
use solidcore::boolean::api_brep::{self as sm, Boolean2dOutcome};
use solidcore::boolean::merge::MergeOptions;
use solidcore::boolean::operand_tolerances::{matched_tolerances, sized_tolerances};
use solidcore::error::boolean::BooleanFailure;
use solidcore::error::topology::TopologyFailure;
use solidcore::error::Reason;
use solidcore::geom::a_object::BooleanOperation;
use solidcore::geom::tol::{brep_zone_tol_3d, zone_tol3d, SmallTopoType};
use solidcore::heal::curve_cusps::heal_curve_cusps as kernel_heal_curve_cusps;
use solidcore::kernel::Kernel;
use solidcore::primitive::primitive_creation::p1::Boolean2d;
use solidcore::query::self_intersection::{
    face_boxes, find_non_adjacent_crossing, SelfIntersectionProbeOptions, DEFAULT_MAX_PAIR_TESTS,
};
use solidcore::topology::api_files::rebuild_native;
use solidcore::topology::brep::p3::{
    brep_copy, brep_copy_with_source_map, collapse_proved_coincident_two_edge_faces,
};
use solidcore::topology::brep::p4::shrink_folded_faces;
use solidcore::topology::brep::validation::update_tolerances_after_boolean;
use solidcore::topology::brep::validity_failure;
use solidcore::topology::proto_topology::p1::CopyBrepMap;
use solidcore::Result as KernelResult;
use solidcore::{Brep, EntityRef, SolidError};

use crate::body::{finish_under, finish_under_or_keep, Body, Contract, Expect, Outward, Proof};
use crate::measure::{locate_points_with_tolerances, Located};
use crate::session::{read_locked, run_on, run_taking};
use crate::{Error, Order, Result};

/// Which boolean.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BooleanOp {
    /// Everything in either.
    Union,
    /// The first less the second.
    Subtract,
    /// What is in both.
    Intersect,
}

/// What a call gave before it is a result.
pub enum Done {
    /// The result, with the proof [`finish_proved`] made on it.
    Body(Box<Brep>, Option<Outward>),
    Empty,
    Refused(Error),
}

impl crate::session::Answer for Done {
    fn refusal(&self) -> Option<Error> {
        match self {
            Done::Refused(e) => Some(e.clone()),
            _ => None,
        }
    }
}

/// The result contract of a boolean under `contract` ([`finish_under`]), solids touching along
/// an edge or at a vertex allowed; under [`Contract::Proved`] the result keeps the proof its
/// solid test made, for the next operation that takes it as an operand.
fn finished(k: &mut Kernel, r: Brep, expect: Expect, contract: Contract) -> KernelResult<Done> {
    Ok(match finish_under(k, r, expect.touching(), contract)? {
        Ok((b, outward)) => Done::Body(Box::new(b), outward),
        Err(Error::Empty) => Done::Empty,
        Err(e) => Done::Refused(e),
    })
}

/// What a boolean's result gets before the result contract checks it. First each face whose
/// B-spline surface's net doubles back on itself is shrunk to the part of the surface it uses
/// ([`shrink_folded_faces`]): a sweep round a bend tighter than its profile folds through
/// itself on the side towards the bend, and a cut that keeps only the wall's other side (its
/// fold outside the body it cuts, inside a hole or in open space) then keeps a surface that
/// does not fold. Faces whose surfaces pass are left alone. Then the tolerance update
/// ([`update_tolerances_after_boolean`]): a vertex a grazing cut left wider than the check
/// allows is centred on its edges' ends, then marginal edge/vertex, vertex/face and edge/face
/// gaps are covered by growing tolerances. Only a vertex wider than the check allows moves;
/// elsewhere tolerances only grow. Without it, the validity check of [`finished`] refuses a
/// sound result for a sub-micron gap. Either can itself fail with the kernel's error, which
/// then comes back in place of the [`Error::NotSolidBecause`] the check would have given.
fn after_boolean(k: &mut Kernel, r: &mut Brep) -> KernelResult<()> {
    shrink_folded_faces(k, r)?;
    update_tolerances_after_boolean(k, r)?;
    collapse_proved_coincident_two_edge_faces(k, r)?;
    Ok(())
}

/// What the operands make a boolean's result: a solid when every operand is one under
/// `contract` ([`Expect::under`]). Each comes with the proof its body held
/// ([`Body::take_held`]), which [`Contract::Proved`] takes where it stands.
fn expect_of(
    k: &mut Kernel,
    operands: &mut [(Brep, Proof)],
    contract: Contract,
) -> KernelResult<Expect> {
    if contract == Contract::Proved && operands.len() >= 2 {
        let taken: Vec<(Brep, Proof)> = operands
            .iter_mut()
            .map(|(b, p)| (std::mem::take(b), std::mem::take(p)))
            .collect();
        let checked = crate::session::run_parallel(k, taken, |wk, (mut b, proof)| {
            let is_solid = Expect::under(wk, &mut b, proof, contract)? != Expect::FACES;
            Ok((b, is_solid))
        })?;
        let mut all = true;
        for ((dst_b, _), (b, is_solid)) in operands.iter_mut().zip(checked) {
            *dst_b = b;
            all &= is_solid;
        }
        return Ok(if all { Expect::SOLID } else { Expect::FACES });
    }
    let mut all = true;
    for (b, proof) in operands.iter_mut() {
        all &= Expect::under(k, b, std::mem::take(proof), contract)? != Expect::FACES;
    }
    Ok(if all { Expect::SOLID } else { Expect::FACES })
}

/// What a failure report calls the first operands.
const OPERANDS: [&str; 4] = ["a", "b", "c", "d"];

fn operands(bodies: &[Body]) -> Vec<(&'static str, &Body)> {
    bodies
        .iter()
        .enumerate()
        .map(|(n, b)| (OPERANDS.get(n).copied().unwrap_or("operand"), b))
        .collect()
}

/// Fails when a panic left an operand half-edited: it is never used again.
fn usable(call: &'static str, bodies: &[Body]) -> Result<()> {
    if bodies.iter().any(Body::is_poisoned) {
        return Err(Error::Internal(format!(
            "{call}: the body was left unfinished by an earlier panic"
        )));
    }
    Ok(())
}

/// The kernel's body taken out of `b`, leaving it empty, with the proof or template it held.
fn take(b: &Body) -> (Brep, Proof) {
    b.take_held()
}

fn operation(op: BooleanOp) -> BooleanOperation {
    match op {
        BooleanOp::Union => BooleanOperation::Union,
        BooleanOp::Subtract => BooleanOperation::Difference,
        BooleanOp::Intersect => BooleanOperation::Intersection,
    }
}

pub fn result(d: Done, empty: Result<Option<Body>>) -> Result<Option<Body>> {
    match d {
        Done::Body(b, outward) => Ok(Some(Body::held(*b, outward))),
        Done::Empty => empty,
        Done::Refused(e) => Err(e),
    }
}

/// `a` op `b` (`SmApiBoolean`) under [`Contract::Closed`]: `None` when the result is empty,
/// [`Error::NotSolid`] when solid operands give a body that is not closed (solids touching
/// along an edge or at a vertex are closed). An empty difference or intersection of solids is
/// [`Error::EmptyRefuted`] where a vertex of an operand shows the result holds material.
///
/// # Errors
/// [`Error::NotSolid`]; [`Error::EmptyRefuted`]; the kernel's error.
pub fn boolean(a: Body, b: Body, op: BooleanOp) -> Result<Option<Body>> {
    boolean_with(a, b, op, Contract::Closed)
}

/// [`boolean`] under `contract`.
///
/// # Errors
/// As [`boolean`]; under [`Contract::Proved`], [`Error::NotSolidBecause`] too for a result of
/// proved solids that is not proved valid and facing out.
pub fn boolean_with(a: Body, b: Body, op: BooleanOp, contract: Contract) -> Result<Option<Body>> {
    let both = [a, b];
    usable("SmApiBoolean", &both)?;
    // (#33616) the operation whose solids met but none of whose intersection could be
    // imprinted: refused here by that reason. Only here: inside a fillet or an offset the same
    // kernel failure stays the generic one their fallbacks act on.
    let not_imprinted = std::cell::Cell::new(None);
    let d = run_taking("SmApiBoolean", &operands(&both), |k| {
        let [a, b] = &both;
        let mut operands = [take(a), take(b)];
        let expect = expect_of(k, &mut operands, contract)?;
        let [(mut ca, _), (mut cb, _)] = operands;
        sized_tolerances(k, &mut ca, &mut cb)?;
        matched_tolerances(k, &mut ca, &mut cb)?;
        let primary_orig_slots = ca
            .faces()
            .ids()
            .next_back()
            .map_or(0, |f| f.index().saturating_add(1));
        let witnesses = Witnesses::of(k, &ca, &cb, op, expect)?;
        let held = if op == BooleanOp::Union {
            Held::of(k, &[&ca, &cb], expect)?
        } else {
            Held::default()
        };
        let res = if op == BooleanOp::Union {
            sm::boolean_union_constrained(k, ca, cb).map(|body| (body, None))
        } else {
            sm::boolean_with_empty_crossing_diagnostic(k, ca, cb, operation(op))
        };
        let done = finish_or_refute_empty(k, res, witnesses, expect, contract, primary_orig_slots)
            .map(|d| held.refute(k, d));
        if let Err(e) = &done {
            if matches!(
                e.boolean_failure(),
                Some(BooleanFailure::IntersectionNotImprinted)
            ) {
                not_imprinted.set(Some(e.operation()));
            }
        }
        done
    });
    let d = match (d, not_imprinted.get()) {
        (Err(_), Some(operation)) => {
            return Err(Error::Refused {
                operation,
                reason: BooleanFailure::INTERSECTION_NOT_IMPRINTED,
            })
        }
        (d, _) => d?,
    };
    result(d, Ok(None))
}

/// Union copies of two bodies under [`Contract::Closed`]. For a failed radial search at a
/// shared edge between solid operands, retry in reverse order and, if needed, with rebuilt native
/// operands. The inputs and the attributes that carry their provenance are kept.
pub fn union_copies(a: &Body, b: &Body) -> Result<Option<Body>> {
    let inputs = [("a", a), ("b", b)];
    if inputs.iter().any(|(_, body)| body.is_poisoned()) {
        return Err(Error::Internal(
            "SmApiBoolean: the body was left unfinished by an earlier panic".into(),
        ));
    }
    let d = run_on("SmApiBoolean", &inputs, |k| {
        let (ca, source_a) = read_locked(a, |a| brep_copy_with_source_map(k, a))?;
        let (cb, source_b) = read_locked(b, |b| brep_copy_with_source_map(k, b))?;
        let mut operands = [(ca, Proof::default()), (cb, Proof::default())];
        let expect = expect_of(k, &mut operands, Contract::Closed)?;
        let [(ca, _), (cb, _)] = operands;
        let first = union_pair(k, ca, cb, expect, Contract::Closed);
        let Err(original) = first else { return first };
        if !expect.solid() || !radial_sector_failure(&original) {
            return Err(crossing_in_source_faces(original, &source_a, &source_b));
        }
        drop((source_a, source_b));

        // The merge copies faces into its first operand. Its radial search can succeed in
        // the other direction at the same shared edge.
        let cb = read_locked(b, |b| brep_copy(k, b))?;
        let ca = read_locked(a, |a| brep_copy(k, a))?;
        let reverse = union_pair(k, cb, ca, expect, Contract::Proved);
        if matches!(
            reverse,
            Ok(Done::Body(..)) | Err(SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })
        ) || reverse
            .as_ref()
            .is_err_and(|e| e.root_cause().is_not_certified())
        {
            return reverse;
        }
        let constrained_forward = (|| {
            let ca = read_locked(a, |a| brep_copy(k, a))?;
            let cb = read_locked(b, |b| brep_copy(k, b))?;
            union_pair_constrained(k, ca, cb, expect, Contract::Proved)
        })();
        if matches!(
            constrained_forward,
            Ok(Done::Body(..)) | Err(SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })
        ) || constrained_forward
            .as_ref()
            .is_err_and(|e| e.root_cause().is_not_certified())
        {
            return constrained_forward;
        }
        let rebuilt_reverse = (|| {
            let cb = read_locked(b, |b| rebuild_native(k, b))?;
            let ca = read_locked(a, |a| rebuild_native(k, a))?;
            union_pair_constrained(k, cb, ca, expect, Contract::Proved)
        })();
        if matches!(
            rebuilt_reverse,
            Ok(Done::Body(..)) | Err(SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })
        ) || rebuilt_reverse
            .as_ref()
            .is_err_and(|e| e.root_cause().is_not_certified())
        {
            return rebuilt_reverse;
        }
        let rebuilt_forward = (|| {
            let ca = read_locked(a, |a| rebuild_native(k, a))?;
            let cb = read_locked(b, |b| rebuild_native(k, b))?;
            union_pair_constrained(k, ca, cb, expect, Contract::Proved)
        })();
        match rebuilt_forward {
            done @ (Ok(Done::Body(..))
            | Err(SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })) => done,
            Err(e) if e.root_cause().is_not_certified() => Err(e),
            _ => Err(diagnose_exhausted_retry(k, a, b, original)),
        }
    })?;
    result(d, Ok(None))
}

fn radial_sector_failure(error: &SolidError) -> bool {
    error.failure().is_some_and(|failure| {
        failure.operation == "boolean::merge::p2::make_faceuse"
            && matches!(
                failure.reason,
                Reason::Boolean(BooleanFailure::NoRadialEdgeUse)
            )
            && error.root_cause().failure().is_some_and(|cause| {
                matches!(
                    cause.reason,
                    Reason::Topology(TopologyFailure::NoRadialCandidate)
                )
            })
    })
}

/// A refusal from the first copy attempt names the input faces, as a refusal after retries does.
pub fn crossing_in_source_faces(
    error: SolidError,
    source_a: &CopyBrepMap<EntityRef>,
    source_b: &CopyBrepMap<EntityRef>,
) -> SolidError {
    let Some(&BooleanFailure::OperandSelfIntersects {
        face_a,
        face_b,
        in_other,
        at,
    }) = error.boolean_failure()
    else {
        return error;
    };
    let source = if in_other { source_b } else { source_a };
    let [Ok(Some(EntityRef::Face(face_a))), Ok(Some(EntityRef::Face(face_b)))] = [
        source.get_at(Some(EntityRef::Face(face_a))),
        source.get_at(Some(EntityRef::Face(face_b))),
    ] else {
        return SolidError::port_invariant(error.operation(), "crossing face has no original face");
    };
    let mut faces = [face_a, face_b];
    faces.sort_unstable();
    let [face_a, face_b] = faces;
    SolidError::boolean(
        error.operation(),
        BooleanFailure::OperandSelfIntersects {
            face_a,
            face_b,
            in_other,
            at,
        },
    )
}

/// A radial failure is a refusal only after the existing retries are exhausted. Read the
/// original bodies so a hit uses their operand order and face IDs, even after a reverse retry.
fn diagnose_exhausted_retry(k: &Kernel, a: &Body, b: &Body, original: SolidError) -> SolidError {
    const MAX_FOCUS_BOXES: usize = 64;
    for (body, peer, in_other) in [(a, b, false), (b, a, true)] {
        let hit = k.with_diagnostic_query(|query| {
            let mut operand = read_locked(body, |b| b.clone_for_trial_keeping_definitions())?;
            let focus = read_locked(peer, |b| face_boxes(query, b, None, MAX_FOCUS_BOXES))?;
            let options = SelfIntersectionProbeOptions::default().with_focus_boxes(focus);
            find_non_adjacent_crossing(query, &mut operand, &options)
        });
        match hit {
            Ok(Some(hit)) => {
                let [face_a, face_b] = hit.faces();
                return SolidError::boolean(
                    "boolean::api_brep::boolean",
                    BooleanFailure::OperandSelfIntersects {
                        face_a,
                        face_b,
                        in_other,
                        at: hit.point(),
                    },
                );
            }
            Err(error) if error.is_cancelled() => return error,
            Ok(None) | Err(_) => {}
        }
    }
    original
}

fn union_pair(
    k: &mut Kernel,
    mut a: Brep,
    mut b: Brep,
    expect: Expect,
    contract: Contract,
) -> KernelResult<Done> {
    sized_tolerances(k, &mut a, &mut b)?;
    matched_tolerances(k, &mut a, &mut b)?;
    let held = Held::of(k, &[&a, &b], expect)?;
    let mut r = sm::boolean_union(k, a, b)?;
    after_boolean(k, &mut r)?;
    let done = finished(k, r, expect, contract)?;
    Ok(held.refute(k, done))
}

fn union_pair_constrained(
    k: &mut Kernel,
    mut a: Brep,
    mut b: Brep,
    expect: Expect,
    contract: Contract,
) -> KernelResult<Done> {
    sized_tolerances(k, &mut a, &mut b)?;
    matched_tolerances(k, &mut a, &mut b)?;
    let held = Held::of(k, &[&a, &b], expect)?;
    let mut r = sm::boolean_union_constrained(k, a, b)?;
    after_boolean(k, &mut r)?;
    let done = finished(k, r, expect, contract)?;
    Ok(held.refute(k, done))
}

/// Intersect copies of two bodies under [`Contract::Closed`]. For a failed radial search at a
/// shared edge between solid operands, retry in reverse order and, if needed, with rebuilt native
/// operands in both orders. The inputs and the attributes that carry their provenance are kept.
pub fn intersect_copies(a: &Body, b: &Body) -> Result<Option<Body>> {
    let inputs = [("a", a), ("b", b)];
    if inputs.iter().any(|(_, body)| body.is_poisoned()) {
        return Err(Error::Internal(
            "SmApiBoolean: the body was left unfinished by an earlier panic".into(),
        ));
    }
    let d = run_on("SmApiBoolean", &inputs, |k| {
        let (ca, source_a) = read_locked(a, |a| brep_copy_with_source_map(k, a))?;
        let (cb, source_b) = read_locked(b, |b| brep_copy_with_source_map(k, b))?;
        let mut operands = [(ca, Proof::default()), (cb, Proof::default())];
        let expect = expect_of(k, &mut operands, Contract::Closed)?;
        let [(ca, _), (cb, _)] = operands;
        let first = intersect_pair(k, ca, cb, expect, Contract::Closed);
        let Err(original) = first else { return first };
        if !expect.solid() || !radial_sector_failure(&original) {
            return Err(crossing_in_source_faces(original, &source_a, &source_b));
        }
        drop((source_a, source_b));

        // The merge copies faces into its first operand. Its radial search can succeed in
        // the other direction at the same shared edge, or after rebuilding native radial links.
        let cb = read_locked(b, |b| brep_copy(k, b))?;
        let ca = read_locked(a, |a| brep_copy(k, a))?;
        let reverse = intersect_pair(k, cb, ca, expect, Contract::Proved);
        if is_settled_intersect(&reverse) {
            return reverse;
        }
        let rebuilt_ab = (|| {
            let ca = read_locked(a, |a| rebuild_native(k, a))?;
            let cb = read_locked(b, |b| rebuild_native(k, b))?;
            intersect_pair(k, ca, cb, expect, Contract::Proved)
        })();
        if is_settled_intersect(&rebuilt_ab) {
            return rebuilt_ab;
        }
        let rebuilt_ba = (|| {
            let cb = read_locked(b, |b| rebuild_native(k, b))?;
            let ca = read_locked(a, |a| rebuild_native(k, a))?;
            intersect_pair(k, cb, ca, expect, Contract::Proved)
        })();
        if is_settled_intersect(&rebuilt_ba) {
            return rebuilt_ba;
        }
        Err(diagnose_exhausted_retry(k, a, b, original))
    })?;
    result(d, Ok(None))
}

fn is_settled_intersect(outcome: &KernelResult<Done>) -> bool {
    matches!(
        outcome,
        Ok(Done::Body(..) | Done::Empty)
            | Err(SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })
    ) || outcome
        .as_ref()
        .is_err_and(|e| e.root_cause().is_not_certified())
}

fn intersect_pair(
    k: &mut Kernel,
    mut a: Brep,
    mut b: Brep,
    expect: Expect,
    contract: Contract,
) -> KernelResult<Done> {
    sized_tolerances(k, &mut a, &mut b)?;
    matched_tolerances(k, &mut a, &mut b)?;
    let primary_orig_slots = a
        .faces()
        .ids()
        .next_back()
        .map_or(0, |f| f.index().saturating_add(1));
    let witnesses = Witnesses::of(k, &a, &b, BooleanOp::Intersect, expect)?;
    let res = sm::boolean_with_empty_crossing_diagnostic(k, a, b, operation(BooleanOp::Intersect));
    finish_or_refute_empty(k, res, witnesses, expect, contract, primary_orig_slots)
}

/// Finishes a Boolean result, letting operand-vertex refutation (`EmptyRefuted`) keep priority
/// both on an empty B-rep and when the kernel refused an empty result via `LoopLeftOpenAcrossCut`.
/// When the result fails the solid contract (`NotSolid` / `NotSolidBecause`), runs the bounded
/// non-adjacent self-intersection probe on the surviving original operand faces so a
/// self-intersecting operand is reported as [`Error::OperandSelfIntersects`].
fn finish_or_refute_empty(
    k: &mut Kernel,
    res: KernelResult<(Brep, Option<BooleanFailure>)>,
    mut witnesses: Witnesses,
    expect: Expect,
    contract: Contract,
    primary_orig_slots: u32,
) -> KernelResult<Done> {
    let (mut r, empty_crossing) = match res {
        Ok(r) => r,
        Err(e)
            if matches!(
                e.boolean_failure(),
                Some(BooleanFailure::LoopLeftOpenAcrossCut {
                    result_empty: true,
                    ..
                })
            ) =>
        {
            if let d @ Done::Refused(_) = witnesses.refute(k) {
                return Ok(d);
            }
            return Err(e);
        }
        Err(e) => return Err(e),
    };
    after_boolean(k, &mut r)?;
    match finish_under_or_keep(k, r, expect.touching(), contract)? {
        Ok((b, outward)) => Ok(Done::Body(Box::new(b), outward)),
        Err((Error::Empty, _)) => {
            let done = witnesses.refute(k);
            if let (Done::Refused(Error::EmptyRefuted { .. }), Some(crossing)) =
                (&done, empty_crossing)
            {
                return Err(SolidError::boolean("boolean::api_brep::boolean", crossing));
            }
            Ok(done)
        }
        Err((err @ (Error::NotSolid | Error::NotSolidBecause(..)), mut refused)) => {
            let found = k.with_diagnostic_query(|query| {
                probe_not_solid_operands(query, &mut refused, primary_orig_slots, &mut witnesses)
            });
            match found {
                Ok(Some(failure)) => {
                    Err(SolidError::boolean("boolean::api_brep::boolean", failure))
                }
                Err(stop) if stop.is_cancelled() => Err(stop),
                Ok(None) | Err(_) => Ok(Done::Refused(err)),
            }
        }
        Err((err, _)) => Ok(Done::Refused(err)),
    }
}

/// Runs the bounded self-intersection probe on the surviving original faces of the primary
/// operand (and on any saved copy of the second operand held in `witnesses`) after a Boolean
/// result failed the solid contract.
fn probe_not_solid_operands(
    k: &Kernel,
    result: &mut Brep,
    primary_orig_slots: u32,
    witnesses: &mut Witnesses,
) -> KernelResult<Option<BooleanFailure>> {
    const MAX_FOCUS_BOXES: usize = 64;
    let focus_primary = match witnesses
        .0
        .first()
        .map(|w| face_boxes(k, &w.against, None, MAX_FOCUS_BOXES))
    {
        Some(Ok(boxes)) => boxes,
        Some(Err(cancel)) if cancel.is_cancelled() => return Err(cancel),
        None | Some(Err(_)) => Vec::new(),
    };
    let opts = SelfIntersectionProbeOptions::default()
        .with_max_pair_tests(DEFAULT_MAX_PAIR_TESTS)
        .with_max_face_slot(Some(primary_orig_slots))
        .with_focus_boxes(focus_primary);
    if let Some(hit) = find_non_adjacent_crossing(k, result, &opts)? {
        let [face_a, face_b] = hit.faces();
        return Ok(Some(BooleanFailure::OperandSelfIntersects {
            face_a,
            face_b,
            in_other: false,
            at: hit.point(),
        }));
    }
    // Check any saved copy of the second operand (`Subtract` holds `b` at index 0; `Intersect`
    // holds `b` at index 0 and `a` at index 1).
    for (idx, check) in witnesses.0.iter_mut().enumerate() {
        let in_other = idx == 0;
        let opts =
            SelfIntersectionProbeOptions::default().with_max_pair_tests(DEFAULT_MAX_PAIR_TESTS);
        if let Some(hit) = find_non_adjacent_crossing(k, &mut check.against, &opts)? {
            let [face_a, face_b] = hit.faces();
            return Ok(Some(BooleanFailure::OperandSelfIntersects {
                face_a,
                face_b,
                in_other,
                at: hit.point(),
            }));
        }
    }
    Ok(None)
}

/// One operand's vertices (point and 3D zone tolerance) paired with a copy of the other
/// operand, which the boolean consumes, and the side of it (material or void) on which a
/// vertex proves the result is not empty.
pub struct WitnessCheck {
    points: Vec<([f64; 3], f64)>,
    against: Brep,
    material: bool,
}

/// The witness checks held across a boolean so an empty answer can be verified.
pub struct Witnesses(Vec<WitnessCheck>);

impl Witnesses {
    pub fn of(k: &Kernel, a: &Brep, b: &Brep, op: BooleanOp, expect: Expect) -> KernelResult<Self> {
        if !expect.solid() {
            return Ok(Self(Vec::new()));
        }
        let pairs: &[(&Brep, &Brep, bool)] = match op {
            BooleanOp::Union => &[],
            BooleanOp::Subtract => &[(a, b, false)],
            BooleanOp::Intersect => &[(a, b, true), (b, a, true)],
        };
        let mut held = Vec::new();
        for &(from, against, material) in pairs {
            held.push(WitnessCheck {
                points: vertices(k, from)?,
                against: against.clone_for_trial_keeping_definitions()?,
                material,
            });
        }
        Ok(Self(held))
    }

    pub fn refute(self, k: &Kernel) -> Done {
        for check in &self.0 {
            let located = locate_points_with_tolerances(k, &check.against, &check.points);
            let on_its_side = |l: &std::result::Result<Located, _>| matches!(l, Ok(Located::InRegion { material: Some(m), .. }) if *m == check.material);
            if let Some((&(at, _), _)) = check
                .points
                .iter()
                .zip(located)
                .find(|(_, l)| on_its_side(l))
            {
                return Done::Refused(Error::EmptyRefuted { at });
            }
        }
        Done::Empty
    }
}

/// Not upstream (#35905): the vertices of a union's solid operands, which its result must hold.
/// A vertex lies on its operand's boundary, so it lies in the union's material or on its
/// boundary, never in its void: where the result locates one in a void region past the
/// vertex's tolerance (the same test, and the same tolerances, as [`Witnesses`]), the result
/// has lost material of that operand, and an intersection of the operands was missed (a tube
/// whose end lay on a ball came back as the ball alone). Such a result is refused, never
/// returned. Empty for operands that are not all solids.
///
/// A vertex that also lies on another operand's boundary (located there with the same
/// tolerances) is no witness: there the two operands' faces meet or lie on each other, the
/// union rebuilds the boundary from both, and the vertex can end inside the result's material
/// where no vertex of the result is left, located only by the classifier's ray from a point on
/// geometry both operands shared. A pocket filled with a body whose walls are the pocket's
/// own walls came back whole, its volume the operands' less their common part to 1e-11 mm^3,
/// with the seam vertex of two of the pocket's walls located in the result's void, over 1.2 mm
/// from any face (#20515's run-on of a round across an arched pocket). A lost operand keeps
/// vertices clear of the other operand, as the tube's far end was.
#[derive(Default)]
pub struct Held {
    /// Each vertex: point, 3D zone tolerance, and the operand it is a vertex of.
    points: Vec<([f64; 3], f64, usize)>,
    /// Copies of the operands, which the boolean consumes.
    operands: Vec<Brep>,
}

impl Held {
    fn of(k: &mut Kernel, operands: &[&Brep], expect: Expect) -> KernelResult<Self> {
        let mut held = Self::default();
        if expect.solid() {
            for (i, b) in operands.iter().enumerate() {
                held.points
                    .extend(vertices(k, b)?.into_iter().map(|(p, tol)| (p, tol, i)));
                held.operands.push(brep_copy(k, b)?);
            }
        }
        Ok(held)
    }

    /// Whether the vertex `at` (tolerance `tol`) of operand `of` lies on another operand's
    /// boundary.
    fn on_another(&self, k: &Kernel, at: [f64; 3], tol: f64, of: usize) -> bool {
        self.operands.iter().enumerate().any(|(j, b)| {
            j != of
                && matches!(
                    locate_points_with_tolerances(k, b, &[(at, tol)]).first(),
                    Some(Ok(Located::OnBoundary))
                )
        })
    }

    /// `done` as it is, or [`Error::UnionLostMaterial`] for a result that leaves a vertex of an
    /// operand, clear of the other operands' boundaries, in its void.
    fn refute(&self, k: &Kernel, done: Done) -> Done {
        let Done::Body(result, outward) = done else {
            return done;
        };
        let points: Vec<([f64; 3], f64)> =
            self.points.iter().map(|&(p, tol, _)| (p, tol)).collect();
        let located = locate_points_with_tolerances(k, &result, &points);
        let lost = self.points.iter().zip(located).find(|(&(at, tol, of), l)| {
            matches!(
                l,
                Ok(Located::InRegion {
                    material: Some(false),
                    ..
                })
            ) && !self.on_another(k, at, tol, of)
        });
        match lost {
            Some((&(at, _, _), _)) => Done::Refused(Error::UnionLostMaterial { at }),
            None => Done::Body(result, outward),
        }
    }
}

fn vertices(k: &Kernel, b: &Brep) -> KernelResult<Vec<([f64; 3], f64)>> {
    let body_tol = brep_zone_tol_3d(k, b, SmallTopoType::NormalSize);
    b.vertex_list()
        .iter()
        .map(|&v| {
            b.vertex(v).map(|v| {
                let tol = if v.tolerance.is_finite() && v.tolerance > 0.0 {
                    zone_tol3d(k, v.tolerance)
                } else {
                    body_tol
                };
                ([v.point.x, v.point.y, v.point.z], tol.max(body_tol))
            })
        })
        .collect()
}

/// The union of `bodies` under [`Contract::Closed`], with solids touching along edges or at
/// vertices allowed. Certified-disjoint components and hub-and-spoke spoke groups are merged side
/// by side in linear time ([`sm::combine_disjoint_breps`]) without intersection work, while
/// overlapping components pair spatially in 3D Morton order ([`sm::union_all_breps`]): a plate and
/// 25 pegs that each stand in it but meet no other peg batch all 25 pegs side by side first and
/// take a single boolean against the plate instead of 5 (#21438). Each union result gets
/// [`after_boolean`]'s tolerance update, as [`boolean`] does, so a later level unions a
/// repaired operand and the result passes the same check a chain of single unions does. Where
/// a pair took a boolean, the solid result also takes the validity check (pointers and
/// `AssertValid`, no volume), beyond the topology tests of [`Contract::Closed`]: a boolean can
/// build a curve the check refuses (#26689), and the list refuses that result rather than
/// return it. A single body makes no union and is untouched.
///
/// # Errors
/// [`Error::Argument`] for no body; [`Error::Empty`] for an empty result; [`Error::NotSolid`];
/// [`Error::NotSolidBecause`] for a result of a pairwise boolean the validity check refuses;
/// the kernel's error.
pub fn union_all(bodies: Vec<Body>) -> Result<Body> {
    union_all_with(bodies, Contract::Closed)
}

/// Fit every tool outside all supports before uniting the survivors. The difference
/// distributes over the union, but only in this order can we name a tool that would
/// disappear entirely. A single tool keeps its own history without an extra union.
/// No tools give `None`.
/// The routed operations carry the caller's body handles and history through each step.
///
/// # Errors
/// The first failed operation, or `consumed` with the zero-based tool index and the
/// support whose subtraction left it empty.
pub fn trim_and_union<T, S, E>(
    mut tools: Vec<T>,
    supports: &[S],
    mut cut: impl FnMut(&T, &S) -> std::result::Result<Option<T>, E>,
    consumed: impl FnOnce(usize, &S) -> E,
    unite: impl FnOnce(&[&T]) -> std::result::Result<T, E>,
) -> std::result::Result<Option<T>, E> {
    for (index, tool) in tools.iter_mut().enumerate() {
        for support in supports {
            let Some(remainder) = cut(tool, support)? else {
                return Err(consumed(index, support));
            };
            *tool = remainder;
        }
    }
    if tools.len() < 2 {
        return Ok(tools.pop());
    }
    unite(&tools.iter().collect::<Vec<_>>()).map(Some)
}

/// Whether the kernel's certified cusp heal ([`kernel_heal_curve_cusps`]) changed `b`: it trims,
/// splits or refits B-spline edge curves and UV trims that fail `SmBSplineCurve` tests 13 and
/// 14, within the tolerances `b` already has and raising none.
///
/// # Errors
/// Cancellation; a failed heal is no change.
fn cusps_healed(k: &mut Kernel, b: &mut Brep) -> KernelResult<bool> {
    match solidcore::topology::brep::p3::edit_brep(k, b, |k, b, scope| {
        kernel_heal_curve_cusps(k, b, scope.env)
    }) {
        Ok(h) => Ok(h.any_changed()),
        Err(e) if e.is_cancelled() => Err(e),
        Err(_) => Ok(false),
    }
}

/// [`union_all`] under `contract`. Each pairwise result gets [`after_boolean`]'s update as
/// it is made, so a later level unions repaired operands.
///
/// # Errors
/// As [`union_all`]; under [`Contract::Proved`], [`Error::NotSolidBecause`] too for a result of
/// proved solids that is not proved valid and facing out.
// The operands are consumed: their bodies are taken out under the kernel's lock.
#[allow(clippy::needless_pass_by_value)]
pub fn union_all_with(bodies: Vec<Body>, contract: Contract) -> Result<Body> {
    if bodies.is_empty() {
        return Err(Error::Argument);
    }
    usable("union_all", &bodies)?;
    let d = run_taking("union_all", &operands(&bodies), |k| {
        let mut held: Vec<(Brep, Proof)> = bodies.iter().map(take).collect();
        let expect = expect_of(k, &mut held, contract)?;
        let breps: Vec<Brep> = held.into_iter().map(|(b, _)| b).collect();
        let kept = Held::of(k, &breps.iter().collect::<Vec<_>>(), expect)?;
        let booleans = AtomicBool::new(false);
        match sm::union_all_breps_with(k, breps, |kernel, pairs| {
            crate::session::run_parallel(kernel, pairs, |wk, (a, b)| {
                union_step(wk, a, b, &booleans)
            })
        })? {
            Some(mut r) => {
                // a pairwise boolean can build geometry the check refuses (#26689), which the
                // topology tests of `Contract::Closed` let through
                if contract == Contract::Closed
                    && expect.solid()
                    && booleans.load(Ordering::Relaxed)
                {
                    if let Some(test) = validity_failure(k, &mut r)? {
                        // a pairwise union's intersection curve can leave a tangent contact
                        // with a hook inside its tolerance (`SmBSplineCurve` test 14, #34109):
                        // the certified cusp heal refits such a curve within half its edge's
                        // tolerance, raising none, and the result is kept only if it then passes
                        if !cusps_healed(k, &mut r)? || validity_failure(k, &mut r)?.is_some() {
                            return Ok(Done::Refused(Error::NotSolidBecause(test)));
                        }
                    }
                }
                let done = finished(k, r, expect, contract)?;
                Ok(kept.refute(k, done))
            }
            None => Ok(Done::Empty),
        }
    })?;
    result(d, Err(Error::Empty))?.ok_or(Error::Empty)
}

/// One pairwise union step for [`union_all_with`]: bodies proved apart unite side by side, while
/// any other pair is the union [`boolean`] takes (`boolean_union_constrained`: a face copied from
/// `b` prefers a region of `a` that all its mated edges border), so a list unites a pair as
/// [`boolean`] does, and `booleans` is set. Either result gets [`after_boolean`]'s update, so
/// both routes leave the same tolerances for the next level.
fn union_step(
    k: &mut Kernel,
    mut a: Brep,
    mut b: Brep,
    booleans: &AtomicBool,
) -> KernelResult<Brep> {
    sized_tolerances(k, &mut a, &mut b)?;
    matched_tolerances(k, &mut a, &mut b)?;
    let mut r = match union_if_apart(k, a, b)? {
        Apart::United(r) => *r,
        Apart::NotProved(a, b) => {
            booleans.store(true, Ordering::Relaxed);
            sm::boolean_union_constrained(k, *a, *b)?
        }
    };
    after_boolean(k, &mut r)?;
    Ok(r)
}

/// `a` op `b` for sheets of planar faces on one plane (`SmApiBoolean2d`): `None` when either has
/// no face (where the kernel succeeds without a result) or the result is empty.
///
/// Not upstream (#27249): an operand whose faces touch with their boundaries apart
/// ([`sm::faces_that_meet`]) has each group of such faces united first ([`united_faces`]). The
/// kernel's 2D boolean relates the entities of the two operands, never those of one operand to
/// each other. A sheet of one planar face per closed outline (the copper of `PCBCraft`, made
/// with `make_face_with_curves`) gives each face its own boundary, so where two faces touch
/// at a point each keeps its own vertex there, or the touch lies inside an edge of each. A cut
/// by such a sheet related the vertex the boolean made at the touch to one face's entity and
/// was then asked for the other's ("another entity is already related to the other one",
/// refused), or classified the pieces around the touch wrongly: the cut came out empty, and
/// an intersection came out as the whole of the other operand. United, the faces share one
/// vertex at each touch, as faces that met in an earlier boolean do. As a set, an operand is
/// the union of its faces whatever its topology, so the union answers the same question; the
/// operand's faces can be fewer where touching faces were merged. An operand with no such
/// touch is used as given, with no extra work but the test ([`sm::faces_that_meet`], which
/// compares every two faces' boxes). An operand whose touching faces cannot be united is
/// refused, not used as given, as the boolean would then give the wrong result this union is
/// for.
///
/// # Errors
/// The kernel's error; those of the face test; [`Error::Refused`] (`boolean2d`, naming the
/// union of touching faces) when such a union is refused or comes out empty, the kernel's
/// words in the thread's failure detail. A cancellation, work out of fuel or a panic is
/// returned as it is.
pub fn boolean2d(a: Body, b: Body, op: BooleanOp) -> Result<Option<Body>> {
    let a = as_one_where_touching(a)?;
    let b = as_one_where_touching(b)?;
    boolean2d_as_given(a, b, op)
}

/// `x` with its touching faces united ([`united_faces`]), or `x` as given when none touch.
///
/// # Errors
/// [`boolean2d`]'s.
fn as_one_where_touching(x: Body) -> Result<Body> {
    let several = x.counts().is_ok_and(|c| c[0] > 1);
    if !several {
        return Ok(x);
    }
    Ok(united_faces(&x)?.unwrap_or(x))
}

/// Not upstream (#27249): `b` with each group of its faces that touch with their boundaries
/// apart ([`sm::faces_that_meet`]; faces that touch through others are one group) replaced by
/// their union (`SmApiBoolean2d`'s union of each face's own sheet in turn), the faces in no
/// group of two or more kept as they are; `None` when no two faces of `b` touch so. `b` is
/// unchanged. Each united face is a copy of `b` with every other face taken out, and each
/// group is folded one face at a time, then into the faces that touch nothing: the work grows
/// with the faces of `b` times those that touch, and with the number of groups times the
/// size of `b`.
///
/// # Errors
/// Those of the face test; [`Error::Refused`] when a copy or a union is refused or a union
/// comes out empty (a cancellation, work out of fuel or a panic as it is).
fn united_faces(b: &Body) -> Result<Option<Body>> {
    let order = b.own_order();
    let n = order.faces.len();
    if n < 2 {
        return Ok(None);
    }
    let groups = run_on("boolean2d_meeting_faces", &[("brep", b)], |k| {
        let g = b.lock();
        // `Some` only to make the answer one a session call can return
        sm::faces_that_meet(k, &g, &order.faces).map(Some)
    })?
    .ok_or(Error::Empty)?;
    if groups.iter().all(|group| group.len() < 2) {
        return Ok(None);
    }
    united_groups(b, &order, &groups)
        .map(Some)
        .map_err(|e| match e {
            Error::Cancelled | Error::OutOfFuel { .. } | Error::Internal(_) => e,
            _ => Error::Refused {
                operation: "boolean2d",
                reason: "an operand's faces that touch with their boundaries apart could not be \
                         united first",
            },
        })
}

/// [`united_faces`]'s union: the faces of `b` in no group of two or more as they are, then
/// each such group's faces united one by one, each from a copy of `b` with every other face
/// taken out ([`crate::trim::remove_faces`]).
///
/// # Errors
/// Those of the copies and of the unions; [`Error::Empty`] for a union that came out empty.
fn united_groups(b: &Body, order: &Order, groups: &[Vec<usize>]) -> Result<Body> {
    let n = order.faces.len();
    // `b` with only the record faces `keep`
    let only = |keep: &[usize]| -> Result<Body> {
        let mut kept = vec![false; n];
        for &i in keep {
            if let Some(slot) = kept.get_mut(i) {
                *slot = true;
            }
        }
        let others: Vec<usize> = (0..n)
            .filter(|&i| !kept.get(i).copied().unwrap_or(false))
            .collect();
        crate::trim::remove_faces(b, order, &others)
    };
    let union = |x: Body, y: Body| -> Result<Body> {
        boolean2d_as_given(x, y, BooleanOp::Union)?.ok_or(Error::Empty)
    };
    let alone: Vec<usize> = groups
        .iter()
        .filter(|group| group.len() < 2)
        .flatten()
        .copied()
        .collect();
    let mut acc = if alone.is_empty() {
        None
    } else {
        Some(only(&alone)?)
    };
    for group in groups.iter().filter(|group| group.len() > 1) {
        let mut united: Option<Body> = None;
        for &i in group {
            let face = only(&[i])?;
            united = Some(match united {
                None => face,
                Some(prev) => union(prev, face)?,
            });
        }
        if let Some(united) = united {
            acc = Some(match acc {
                None => united,
                Some(prev) => union(prev, united)?,
            });
        }
    }
    acc.ok_or(Error::Empty)
}

/// [`boolean2d`] of `b` as given, its faces not united first.
///
/// # Errors
/// The kernel's error.
fn boolean2d_as_given(a: Body, b: Body, op: BooleanOp) -> Result<Option<Body>> {
    let both = [a, b];
    usable("SmApiBoolean2d", &both)?;
    let d = run_taking("SmApiBoolean2d", &operands(&both), |k| {
        let [a, b] = &both;
        let ((ca, _), (cb, _)) = (take(a), take(b));
        if ca.face_list().is_empty() || cb.face_list().is_empty() {
            return Ok(Done::Empty);
        }
        let kind = match op {
            BooleanOp::Union => Boolean2d::Union,
            BooleanOp::Subtract => Boolean2d::Difference,
            BooleanOp::Intersect => Boolean2d::Intersection,
        };
        match sm::boolean_2d(k, ca, cb, kind)? {
            Boolean2dOutcome::Result(r) => finished(k, r, Expect::FACES, Contract::Closed),
            Boolean2dOutcome::Unassigned { .. } => Ok(Done::Empty),
        }
    })?;
    result(d, Ok(None))
}

/// The topology counts an imprint can change: faces, edges, vertices.
fn counts(b: &Brep) -> [usize; 3] {
    [
        b.face_list().len(),
        b.edge_list().len(),
        b.vertex_list().len(),
    ]
}

/// `tool`'s edges imprinted on `body` (`SmApiBooleanWithOptions(SM_BO_IMPRINT)`: cookie cutter
/// off, imprinting on, post-process off, imprint-and-classify off, keep other on) under
/// [`Contract::Closed`]: the result needs only faces left, and the imprint changed `body` when
/// its face count moved (a face cut). When it changed nothing the body comes back as the
/// kernel left it, never dropped.
///
/// # Errors
/// [`Error::Empty`] for an empty result; the kernel's error.
pub fn imprint(body: Body, tool: Body) -> Result<(Body, bool)> {
    imprint_with(body, tool, Contract::Closed)
}

/// [`imprint`] under `contract`. Under [`Contract::Proved`] the result has the result contract
/// ([`finish_proved`]: a proved solid in gives a proved solid out), and the imprint changed
/// `body` when its face, edge or vertex count moved (a face cut, an edge split).
///
/// # Errors
/// As [`imprint`]; under [`Contract::Proved`], [`Error::NotSolidBecause`] when a solid body
/// comes out not proved a solid.
pub fn imprint_with(body: Body, tool: Body, contract: Contract) -> Result<(Body, bool)> {
    let (b, before, after) = imprinted(body, tool, contract)?;
    let changed = match contract {
        Contract::Closed => after[0] != before[0],
        Contract::Proved => after != before,
    };
    Ok((b, changed))
}

/// [`imprint`], the flag saying whether the imprint placed anything on `body`: its face, edge
/// or vertex count moved. Besides a face cut, that is an edge placed inside a face without
/// cutting it (an intersection curve that ends inside the face, as where a wall swept from a
/// spline meets a face wider than it) or an edge split where the tool touches it, which
/// [`imprint`]'s flag (a face cut) leaves out (solidcore#3563). For callers that want where the
/// tool meets `body`, not only whether it cut a face.
///
/// # Errors
/// As [`imprint`].
pub fn imprint_edges(body: Body, tool: Body) -> Result<(Body, bool)> {
    let (b, before, after) = imprinted(body, tool, Contract::Closed)?;
    Ok((b, after != before))
}

/// The imprint of [`imprint_with`] and `body`'s face, edge and vertex counts before and after it.
fn imprinted(body: Body, tool: Body, contract: Contract) -> Result<(Body, [usize; 3], [usize; 3])> {
    let both = [body, tool];
    usable("SmApiBooleanWithOptions", &both)?;
    let mut before = [0; 3];
    let d = run_taking("SmApiBooleanWithOptions", &operands(&both), |k| {
        let [body, tool] = &both;
        let ((mut a, proof), (mut t, _)) = (take(body), take(tool));
        before = counts(&a);
        // an imprint under the default contract needs only faces left of its result
        let expect = match contract {
            Contract::Closed => Expect::FACES,
            Contract::Proved => Expect::under(k, &mut a, proof, contract)?,
        };
        sized_tolerances(k, &mut a, &mut t)?;
        matched_tolerances(k, &mut a, &mut t)?;
        let options = MergeOptions::new(false, true, false, false, true);
        let r = sm::boolean_with_options(k, a, t, BooleanOperation::Imprint, options)?.result;
        finished(k, r, expect, contract)
    })?;
    match d {
        Done::Body(b, outward) => {
            let after = counts(&b);
            Ok((Body::held(*b, outward), before, after))
        }
        Done::Empty => Err(Error::Empty),
        Done::Refused(e) => Err(e),
    }
}
