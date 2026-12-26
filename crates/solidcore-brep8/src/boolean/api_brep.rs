// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::api_brep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::boolean::api_brep::*;
pub(crate) use ::solidcore_brep6::boolean::api_brep::*;
pub(crate) use ::solidcore_brep7::boolean::api_brep::*;
use crate::methods::*;

use crate::boolean::merge::MergeOptions;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{Result, SolidError};
use crate::geom::a_object::BooleanOperation;
use crate::kernel::Kernel;
use crate::primitive::primitive_creation::model::PrimitiveModel;
use crate::primitive::primitive_creation::p1::PrimitiveCreation;
use crate::surface::surface::Surface;
use crate::topology::brep::p1::{self as brep_p1, BoundaryTessellation};
use crate::topology::brep::p2::CopyNotifyState;
use crate::topology::{Brep, EdgeId};

/// The planar 2D boolean operations of [`boolean_2d`] (`Sm2DBooleanOperationType`).
pub(crate) use crate::primitive::primitive_creation::p1::Boolean2d;

/// The outputs of [`boolean_lists`].
pub(crate) use crate::boolean::merge::p3::BooleanListsResult;

/// Merges each face of `brep2` into `brep1` in turn (`SmApiPiecewiseMerge`,
/// `SmMerge::PiecewiseMerge(NULL, FALSE, bCreateNewBrepsForFaces, rpResult)`), each
/// through a stand-alone sheet B-rep when `create_new_breps_for_faces`. `brep2` is
/// imprinted, not deleted.
///
/// # Errors
///
/// The merge's error; `SM_ERR` if the merge's result were not `brep1` (upstream's
/// `PiecewiseMerge` always returns its first operand, so this does not happen).
pub fn piecewise_merge(
    k: &mut Kernel,
    brep1: Brep,
    brep2: Brep,
    create_new_breps_for_faces: bool,
) -> Result<PiecewiseMergeOutcome> {
    use crate::sweep::topology_sweep::access::SweepAccess;
    validate_boolean_operands(BooleanOperation::PartialMerge)?;
    let mut model = PrimitiveModel::new(k, brep1);
    let other_id = model.add_brep(brep2)?;
    // SmMerge sMerge(*pContext, pBrep1, pBrep2): tolerance and angle 0, both computed
    let merge = model.new_merge(
        PrimitiveModel::MAIN,
        PrimitiveModel::MAIN,
        other_id,
        0.0,
        0.0,
    )?;
    let merged = model.piecewise_merge(merge, false, create_new_breps_for_faces);
    model.delete_merge(merge);
    let result_id = merged?;
    if result_id != PrimitiveModel::MAIN {
        // PiecewiseMerge's result is its first operand
        return Err(SolidError::boolean_defect(
            OP_PIECEWISE,
            BooleanStage::Tree,
            "the piecewise merge returned another B-rep than its first operand, though it \
             always merges into its first operand and returns it",
        ));
    }
    let mut other = model.take_brep(other_id)?;
    let mut result = model.into_brep()?;
    // (not upstream: the port's cached topology fields, true again for the caller)
    result.refresh_cached_topology();
    other.refresh_cached_topology();
    Ok(PiecewiseMergeOutcome { result, other })
}

/// The planar 2D boolean of two B-reps whose faces all lie on one plane
/// (`SmApiBoolean2d`, `SmPrimitiveCreation::Boolean2D`): union, intersection, A minus
/// B, exclusive or or merge of their regions. On success with faces on both sides the
/// first operand is modified into the result and the second consumed; an operand
/// without faces leaves both unchanged ([`Boolean2dOutcome::Unassigned`]). Both
/// operands' edge attributes ([`Brep::add_attribute`]) carry through to the
/// corresponding result edges. If coincident edges carry attributes with the same
/// identifier, only one attribute with that identifier is propagated to the
/// result edge; which operand's attribute is retained is unspecified. Use distinct
/// identifiers when both attributes must be retained. When input edges are merged,
/// attributes apply to the resulting edge and do not identify source subintervals.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for surfaces that are not coincident planes; those of
/// the boolean.
pub fn boolean_2d(
    k: &mut Kernel,
    brep1: Brep,
    brep2: Brep,
    operation: Boolean2d,
) -> Result<Boolean2dOutcome> {
    boolean_2d_observed(k, brep1, brep2, operation, None)
}

/// The same planar boolean with complete input-edge source sets carried through
/// its existing split, copy, coincidence, merge and cleanup notifications.
/// Unknown or incompletely observed history stays unknown.
///
/// # Errors
/// Those of the geometric boolean.
pub fn boolean_2d_with_edge_history(
    k: &mut Kernel,
    brep1: Brep,
    brep2: Brep,
    operation: Boolean2d,
    first: &super::edge_history::EdgeSources,
    second: &super::edge_history::EdgeSources,
    history: &mut super::edge_history::BoundaryHistory,
) -> Result<(Boolean2dOutcome, super::edge_history::EdgeSources)> {
    super::edge_history::run(k, brep1, brep2, operation, first, second, history)
}

pub fn boolean_2d_observed(
    k: &mut Kernel,
    brep1: Brep,
    brep2: Brep,
    operation: Boolean2d,
    context: Option<&mut crate::geom::context::Context>,
) -> Result<Boolean2dOutcome> {
    use crate::topology::topology_traverser::Marks;
    let mut primary = brep1;
    let mut other = brep2;
    let mut primary_marks = Marks::default();
    let mut other_marks = Marks::default();
    let mut result = None;
    {
        // Both operands carry attributes under distinct notification identities.
        let mut state = CopyNotifyState::with_attributes_of(&mut other, &mut primary)?;
        let r = PrimitiveCreation::boolean_2d_keyed(
            k,
            &mut primary,
            &mut other,
            operation,
            &mut result,
            (&mut primary_marks, &mut other_marks),
            &mut state.env(context),
            Some(&crate::topology::brep::p2::copy_source_ref),
        );
        let restored =
            state.restore_attributes(&mut other, result.as_mut().unwrap_or(&mut primary));
        r?;
        restored?;
    }
    Ok(match result {
        Some(mut result) => {
            // (not upstream: the port's cached topology fields, true again for the caller)
            result.refresh_cached_topology();
            Boolean2dOutcome::Result(result)
        }
        None => Boolean2dOutcome::Unassigned {
            brep1: primary,
            brep2: Box::new(other),
        },
    })
}

/// Booleans two lists of B-reps or surfaces (`SmApiBooleanLists`, wrapping
/// `SmMerge::BooleanLists`). `operation` is `0` intersect, `1` union, `2` exclusive
/// or, `3` A minus B, `4` B minus A. The inputs are not modified.
///
/// # Errors
///
/// The first dependency error reached by `merge::p3::boolean_lists`.
pub fn boolean_lists(
    k: &mut Kernel,
    breps1: &[Brep],
    surfaces1: &[Surface],
    breps2: &[Brep],
    surfaces2: &[Surface],
    operation: i32,
) -> Result<BooleanListsResult> {
    let mut out = crate::boolean::merge::p3::boolean_lists(
        k, breps1, surfaces1, breps2, surfaces2, operation, None,
    )?;
    // (not upstream: the port's cached topology fields, true again for the caller)
    for b in &mut out.breps {
        b.refresh_cached_topology();
    }
    Ok(out)
}
