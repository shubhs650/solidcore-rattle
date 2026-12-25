// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p3` has in this crate, besides all that the crates below have under this name.


use super::p1::MergeOptions;
use super::p2::MergeOperand;
use super::p4::BooleanKernels;
use super::p4::ManifoldState;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError};
use crate::geom::a_object::BooleanOperation;
use crate::geom::attribute::AttributeStore;
use crate::geom::context::{with_mark_lock, MarkLock, ALL_MARKS};
use crate::geom::tol::Relation;
use crate::kernel::Kernel;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::surface::surface::Surface;
use crate::topology::brep::{p1 as bp, p7 as bp7};
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::topology_traverser::{collect_faces, Marks};
use crate::topology::{Brep, FaceId};

pub const OP: &str = "boolean::merge::p3";

/// Calls owned by the constructor and manifold-boolean units. Implementations
/// retain their canonical merge engine between `construct` and `manifold_boolean`.
/// `Operand` permits cross-arena handles as well as owned B-reps.
pub trait BooleanDriver {
    /// A non-null owned B-rep or a non-null handle in the driver's storage.
    type Operand;
    /// Whether two operands refer to the same B-rep. Owned-value drivers return
    /// false because distinct owned operands cannot alias; handle drivers compare
    /// their canonical identities, rather than geometry equality.
    fn same_operand(&self, left: &Self::Operand, right: &Self::Operand) -> bool;
    /// `SmMerge(context, primary, other, approx_tol, angle_tol, options)`.
    fn construct(
        &mut self,
        k: &mut Kernel,
        primary: &mut Option<Self::Operand>,
        other: &mut Option<Self::Operand>,
        approx_tol: f64,
        angle_tol: f64,
        options: Option<&MergeOptions>,
    ) -> Result<()>;
    /// `ManifoldBoolean(operation, result, caller_lock)`, sharing the canonical
    /// merge's manifold flag and intersector lamina-edge control. The implementation
    /// updates operand slots when upstream deletes or replaces a B-rep.
    fn manifold_boolean(
        &mut self,
        k: &mut Kernel,
        primary: &mut Option<Self::Operand>,
        other: &mut Option<Self::Operand>,
        manifold: &mut bool,
        lamina_edges: &mut u64,
        operation: BooleanOperation,
        caller_lock: Option<&mut MarkLock>,
    ) -> Result<Option<Self::Operand>>;
}

/// Evaluate all postfix trees, then append unused operands in original order.
/// Leaves transfer an operand to the stack and clear its input slot immediately.
/// Ordinary failures of `ManifoldBoolean` become `SM_ERR`; Unported propagates, and so
/// does `InvalidInput`, the port's report of undefined behaviour upstream.
/// The token array is read-only, matching upstream despite its mutable signature.
pub fn boolean_trees<D: BooleanDriver>(
    k: &mut Kernel,
    breps: &mut Vec<Option<D::Operand>>,
    trees: &[i64],
    options: Option<&MergeOptions>,
    driver: &mut D,
) -> Result<()> {
    let mut stack = Vec::new();
    for &node in trees {
        if node >= 0 {
            let index = usize::try_from(node)
                .map_err(|_| SolidError::invalid_input(OP, "B-rep index overflow"))?;
            let slot = breps
                .get_mut(index)
                .ok_or_else(|| SolidError::invalid_input(OP, "B-rep index out of range"))?;
            stack.push(slot.take());
        } else {
            if stack.len() < 2 {
                return Err(SolidError::boolean(
                    OP,
                    BooleanFailure::TreeOperatorWithoutOperands,
                ));
            }
            let mut other = stack.pop().flatten();
            let mut primary = stack.pop().flatten();
            if primary.is_none() || other.is_none() {
                return Err(SolidError::invalid_input(
                    OP,
                    "binary operation on a null tree operand",
                ));
            }
            driver.construct(k, &mut primary, &mut other, 0.0, 0.0, options)?;
            let operation = match node {
                -1 => BooleanOperation::Union,
                -2 => BooleanOperation::Intersection,
                -3 => BooleanOperation::Difference,
                -4 => BooleanOperation::Merge,
                -5 => BooleanOperation::ExclusiveOr,
                -6 => BooleanOperation::Slice,
                code => {
                    return Err(SolidError::boolean(
                        OP,
                        BooleanFailure::UnknownTreeOperator { code },
                    ))
                }
            };
            k.check_cancelled(OP)?;
            let result = driver
                .manifold_boolean(
                    k,
                    &mut primary,
                    &mut other,
                    &mut true,
                    &mut 0,
                    operation,
                    None,
                )
                .map_err(|e| {
                    // undefined behaviour the port detects (InvalidInput) keeps its
                    // error, as Unported does
                    if e.is_unported_or_cancelled()
                        || matches!(
                            e,
                            SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. }
                        )
                    {
                        e
                    } else {
                        Failure::new(OP, BooleanFailure::TreeBooleanFailed)
                            .caused_by(e)
                            .into_error()
                    }
                })?;
            stack.push(result);
        }
    }
    stack.extend(breps.iter_mut().filter_map(Option::take).map(Some));
    *breps = stack;
    Ok(())
}

/// Fold at least two distinct B-reps in the upstream last-to-first order. Operation codes
/// are 0 union, 1 intersection, 2 difference, 3 merge. Validation is non-consuming;
/// accepted input is drained before tree evaluation, including on later failure.
pub fn merge_breps<D: BooleanDriver>(
    k: &mut Kernel,
    breps: &mut Vec<D::Operand>,
    operation: u32,
    options: Option<&MergeOptions>,
    driver: &mut D,
) -> Result<D::Operand> {
    if breps.len() < 2 || operation > 3 {
        return Err(SolidError::invalid_input(
            OP,
            "fewer than two B-reps or operation outside 0..=3",
        ));
    }
    for (index, operand) in breps.iter().enumerate() {
        if breps
            .iter()
            .take(index)
            .any(|earlier| driver.same_operand(operand, earlier))
        {
            return Err(SolidError::invalid_input(OP, "duplicate B-rep operand"));
        }
    }
    let mut ordered = Vec::new();
    let mut trees = vec![0];
    while let Some(brep) = breps.pop() {
        let index = i64::try_from(ordered.len())
            .map_err(|_| SolidError::invalid_input(OP, "too many B-reps"))?;
        ordered.push(Some(brep));
        if index != 0 {
            trees.push(index);
            trees.push(-(i64::from(operation) + 1));
        }
    }
    boolean_trees(k, &mut ordered, &trees, options, driver)?;
    if ordered.len() != 1 {
        return Err(SolidError::boolean_defect(
            OP,
            BooleanStage::Tree,
            "the merge's tree did not reduce to one B-rep, though it was built with one \
             operator for each B-rep after the first, which leaves one",
        ));
    }
    ordered.pop().flatten().ok_or_else(|| {
        SolidError::boolean_defect(
            OP,
            BooleanStage::Tree,
            "the merge's tree reduced to no B-rep, though each of its operators pushes the \
             result of a Boolean, which returns its primary operand",
        )
    })
}

/// Temporarily disable manifold enforcement, set lamina intersection mode to 1,
/// and call `ManifoldBoolean`. The manifold flag is restored on every exit;
/// lamina mode deliberately remains changed, as upstream.
pub fn non_manifold_boolean<D: BooleanDriver>(
    k: &mut Kernel,
    driver: &mut D,
    primary: &mut Option<D::Operand>,
    other: &mut Option<D::Operand>,
    manifold: &mut bool,
    lamina_edges: &mut u64,
    operation: BooleanOperation,
) -> Result<Option<D::Operand>> {
    let saved = *manifold;
    *manifold = false;
    *lamina_edges = 1;
    let result =
        driver.manifold_boolean(k, primary, other, manifold, lamina_edges, operation, None);
    *manifold = saved;
    result
}

pub fn empty_brep(
    allocation_context: &mut Kernel,
    model_size_estimate: f64,
    large_small_size_ratio: f64,
    stack_context: Option<&Kernel>,
) -> Result<Brep> {
    // `new SmBrep(...)` (topology::brep::p3::new_brep; pOptContextForStack is the
    // allocating kernel, as there)
    let _ = stack_context;
    crate::topology::brep::p3::new_brep(
        allocation_context,
        model_size_estimate,
        large_small_size_ratio,
    )
}

/// The identity of a source B-rep's objects in the arena-only copy and merge: the
/// destination's scheme (`loopuse::notify_ref`, as `ArenaNotifyState`) in a namespace of
/// its own (bit 40), so a source object never shares a key with a destination object.
pub fn source_ref(e: EntityRef) -> crate::geom::object::ObjectRef {
    let r = crate::topology::loopuse::notify_ref(e);
    crate::geom::object::ObjectRef {
        type_code: r.type_code,
        key: crate::geom::attribute::ObjectKey(r.key.0 | 1 << 40),
    }
}

/// `SmBrep::MergeBrep(source, pOptCopyBrepMap, pOptReverseMap, bAddAnalytics)`
/// (`topology::brep::p3::merge_brep`), notifying as [`copy_brep`].
pub fn combine_brep(
    k: &mut Kernel,
    target: &mut Brep,
    source: &Brep,
    copy_map: Option<&mut CopyBrepMap<EntityRef>>,
    reverse_map: Option<&mut CopyBrepMap<EntityRef>>,
    add_analytics: bool,
) -> Result<()> {
    let mut records = crate::topology::topology::NotifyRecords::new();
    combine_brep_keeping(
        k,
        &mut records,
        target,
        source,
        copy_map,
        reverse_map,
        add_analytics,
    )
}

/// [`combine_brep`] for a caller that merges many B-reps into one `target` in a row
/// ([`list_operand`]), keeping the record store of one merge for the next in `records`
/// (empty before the first).
///
/// (not upstream) A merge notifies through a store that holds a default record for every
/// object of `target` and for `target` itself, and no other, when the merge starts; an
/// empty store gets them from the merge ([`combine_brep`]), which costs the size of
/// `target`, so merging N B-reps one after another visited the square of N objects. A kept
/// store is first left exactly so (`reseed_records`: what the last merge changed, added and
/// removed is visited, nothing else), and the merge then gives a record only to the objects
/// it has not seen. The store a merge starts from is the same either way.
pub fn combine_brep_keeping(
    k: &mut Kernel,
    records: &mut crate::topology::topology::NotifyRecords,
    target: &mut Brep,
    source: &Brep,
    copy_map: Option<&mut CopyBrepMap<EntityRef>>,
    reverse_map: Option<&mut CopyBrepMap<EntityRef>>,
    add_analytics: bool,
) -> Result<()> {
    use crate::topology::loopuse::{entity_of_notify_key, notify_ref};
    if !records.is_empty() {
        // the names the merge gives `target`'s objects and `target` (`ArenaNotifyState::env`
        // and `brep_ref`), under the serial the merge reads
        let scheme = crate::topology::brep::p3::KeyScheme {
            key_of: &notify_ref,
            entity_of: &entity_of_notify_key,
            brep_key: crate::topology::brep::p2::brep_ref(target).key,
            serial: k.context.issued_brep_serial(target.notify_identity()),
        };
        crate::topology::brep::p3::reseed_records(records, target, &scheme);
    }
    // (not upstream) both B-reps' own attributes, the source's under `source_ref`; the
    // target keeps those its objects end with
    let mut state = crate::topology::brep::p2::ArenaNotifyState {
        records: std::mem::take(records),
        attributes: target.take_attributes(),
    };
    let seeded = crate::topology::brep::p2::seed_brep_attributes(
        &mut state.attributes,
        source.attribute_store().clone(),
        &source_ref,
    );
    let r = seeded.and_then(|()| {
        crate::topology::brep::p3::merge_brep(
            k,
            &mut state.env(None),
            target,
            source,
            &source_ref,
            copy_map,
            reverse_map,
            add_analytics,
        )
    });
    let restored = state.restore_attributes(target);
    k.work_counters
        .add_merge_record_visits(state.records.take_visits());
    *records = state.records;
    r?;
    restored
}

pub fn shrink_geometry(k: &mut Kernel, brep: &mut Brep) -> Result<()> {
    crate::topology::brep::p4::shrink_geometry(k, brep)
}

/// The independent B-rep or planar surface outputs of [`boolean_lists`].
#[derive(Debug, Default)]
pub struct BooleanListsResult {
    /// One B-rep per separate solid, for 3D or non-planar inputs.
    pub breps: Vec<Brep>,
    /// One surface per face when every input is 2D coplanar.
    pub surfaces: Vec<Surface>,
}
