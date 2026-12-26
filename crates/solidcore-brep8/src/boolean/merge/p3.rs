// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::boolean::merge::p3::*;
pub(crate) use ::solidcore_brep7::boolean::merge::p3::*;
use crate::methods::*;

use super::p1::{MergeOptions, MergeState};
use super::p2::MergeOperand;
use super::p4::{BooleanKernels, KernelManifoldIntersector, ManifoldState};
use crate::boolean::topology_intersector::p1::TopologyIntersector;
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

pub fn boolean_2d(
    k: &mut Kernel,
    mut primary: Brep,
    mut other: Brep,
    operation: BooleanOperation,
    notifications: Option<&mut crate::topology::edge::NotifyEnv<'_>>,
) -> Result<Brep> {
    use crate::primitive::primitive_creation::p1::{Boolean2d, PrimitiveCreation};
    let operation = match operation {
        BooleanOperation::Intersection => Boolean2d::Intersection,
        BooleanOperation::Union => Boolean2d::Union,
        BooleanOperation::ExclusiveOr => Boolean2d::ExclusiveOr,
        BooleanOperation::Difference => Boolean2d::Difference,
        BooleanOperation::Merge => Boolean2d::Merge,
        _ => return Err(SolidError::invalid_input(OP, "unsupported planar Boolean")),
    };
    let mut primitive = PrimitiveCreation::new(None, 0, false);
    let mut primary_marks = Marks::default();
    let mut other_marks = Marks::default();
    let mut result = None;
    if let Some(notify) = notifications {
        primitive.boolean_2d(
            k,
            &mut primary,
            &mut other,
            operation,
            &mut result,
            (&mut primary_marks, &mut other_marks),
            notify,
        )?;
    } else {
        // As in component copying, bare arenas have no attribute records. Seed
        // both operands, retaining caller-supplied notifications when available.
        let mut state = crate::topology::brep::p2::ArenaNotifyState::new(&primary);
        state.seed(&other);
        primitive.boolean_2d(
            k,
            &mut primary,
            &mut other,
            operation,
            &mut result,
            (&mut primary_marks, &mut other_marks),
            &mut state.env(None),
        )?;
    }
    // Upstream dereferences pBrep3 next, even when Boolean2D left it null.
    result.ok_or_else(|| SolidError::boolean(OP, BooleanFailure::OperandWithoutFaces))
}

/// Combine copies of two B-rep/surface lists, run the requested Boolean, and
/// return either planar surfaces or one B-rep per connected component. Operation
/// 0 intersection, 1 union, 2 xor, 3 A minus B, 4 B minus A. Nonempty B-rep lists
/// take precedence over surface lists; inputs remain unchanged.
pub fn boolean_lists(
    k: &mut Kernel,
    breps1: &[Brep],
    surfaces1: &[Surface],
    breps2: &[Brep],
    surfaces2: &[Surface],
    operation: i32,
    options: Option<&MergeOptions>,
) -> Result<BooleanListsResult> {
    boolean_lists_with_notifications(
        k, breps1, surfaces1, breps2, surfaces2, operation, options, None,
    )
}

/// [`boolean_lists`] with caller-owned topology records, attributes and identity
/// routing for the component-copy notifications. Without them (the arena-only entry)
/// the copy notifies through an arena-only store (`ArenaNotifyState`, a default record
/// per object of both B-reps): the arena carries no attribute records.
pub fn boolean_lists_with_notifications(
    k: &mut Kernel,
    breps1: &[Brep],
    surfaces1: &[Surface],
    breps2: &[Brep],
    surfaces2: &[Surface],
    operation: i32,
    options: Option<&MergeOptions>,
    mut notifications: Option<&mut crate::topology::edge::NotifyEnv<'_>>,
) -> Result<BooleanListsResult> {
    let (mut primary, planar1) = list_operand(k, breps1, surfaces1)?;
    let (mut other, planar2) = list_operand(k, breps2, surfaces2)?;
    let both_planar = planar1 && planar2;
    let kind = match operation {
        0 => BooleanOperation::Intersection,
        1 => BooleanOperation::Union,
        2 => BooleanOperation::ExclusiveOr,
        3 | 4 => BooleanOperation::Difference,
        _ => {
            return Err(SolidError::invalid_input(
                OP,
                "unsupported list Boolean operation",
            ))
        }
    };
    if operation == 4 {
        std::mem::swap(&mut primary, &mut other);
    }
    let mut result = if both_planar {
        boolean_2d(k, primary, other, kind, notifications.as_deref_mut())?
    } else {
        let mut primary = Some(primary);
        let mut other = Some(other);
        let mut driver = DependencyMerge::carrying_attributes();
        driver.construct(k, &mut primary, &mut other, 0.0, 0.0, options)?;
        non_manifold_boolean(
            k,
            &mut driver,
            &mut primary,
            &mut other,
            &mut true,
            &mut 0,
            kind,
        )?
        .ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Tree,
                "the list Boolean returned no result B-rep, though the Boolean leaves the \
                 result unset only for an extraction, which no list operation code maps to",
            )
        })?
    };
    shrink_geometry(k, &mut result)?;
    stitch_and_orient(k, &mut result, -0.1, false, None, None)?;
    let mut output = BooleanListsResult::default();
    if both_planar {
        for surface in bp::surfaces(&result, None)? {
            output.surfaces.push(surface.copy(k)?);
        }
    } else {
        let region = result.infinite_region().ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Tree,
                "the list Boolean's result has no infinite region, though the kernel keeps an \
                 infinite region in every B-rep",
            )
        })?;
        let shells = result.region(region)?.get_shells(None, |_, _| Ok(false))?;
        match shells.len() {
            0 => return Err(SolidError::boolean(OP, BooleanFailure::EmptyResult)),
            1 => output.breps.push(result),
            _ => {
                let mut faces = bp::faces(&result, None)?;
                let initial_faces = faces.len();
                let mut marks = Marks::default();
                for _ in 0..initial_faces {
                    if faces.is_empty() {
                        break;
                    }
                    // Reborrowed here, since Rattle proves no closure that does it to what it captured.
                    let notify_now = notifications.as_deref_mut();
                    let complete = with_mark_lock(k, ALL_MARKS, |k, mark| {
                        let mut connected = Vec::new();
                        collect_faces(
                            k,
                            &result,
                            &mut marks,
                            faces.first().copied(),
                            mark,
                            &mut connected,
                            None,
                            None,
                        )?;
                        if connected.len() == faces.len() {
                            return Ok(true);
                        }
                        let mut component = empty_brep(
                            k,
                            crate::geom::tol::USE_DEFAULT,
                            crate::geom::tol::USE_DEFAULT,
                            None,
                        )?;
                        let face_ref = |face| {
                            crate::topology::brep_cache::arena_identity(
                                crate::topology::brep_cache::CacheObject::Face(face),
                            )
                        };
                        // Defaults: pOptNewFaces=NULL, bUseMerge=TRUE,
                        // pOptMergeObject=NULL. Returned outputs are not inspected.
                        if let Some(notify) = notify_now {
                            // (not upstream: upstream's objects are their own
                            // identities) the result under the caller's names, the
                            // component's objects under their own (`notify_ref`, its
                            // faces `face_ref`), as `copy_component` names them
                            let source_key = notify.key_of;
                            let mut component_env = crate::topology::edge::NotifyEnv {
                                records: &mut *notify.records,
                                attributes: &mut *notify.attributes,
                                context: notify.context.as_deref_mut(),
                                key_of: &crate::topology::loopuse::notify_ref,
                            };
                            bp7::copy_faces_from(
                                k,
                                &mut result,
                                &connected,
                                &mut component,
                                true,
                                source_key,
                                &face_ref,
                                &mut component_env,
                            )?;
                        } else {
                            // the arena entry keeps no notification state: the copy
                            // notifies through an arena-only store (a default record per
                            // object of both B-reps, the objects the copy makes added by
                            // their makers). (not upstream) The store holds the result's
                            // own attributes under `source_ref`, distinct from the
                            // component's identities, so the copy's `SM_NO_COPY`
                            // notifications give the component's objects theirs; the
                            // component keeps them (one attribute per B-rep for a
                            // reference attribute) and the result keeps its own.
                            copy_component(k, &mut result, &connected, &mut component, &face_ref)?;
                        }
                        stitch_and_orient(k, &mut component, -0.1, false, None, None)?;
                        output.breps.push(component);
                        result.set_editing_enabled(true);
                        remove_faces(k, &mut result, &connected)?;
                        let next = bp::faces(&result, None)?;
                        if next.len() >= faces.len() {
                            return Err(SolidError::invalid_input(
                                OP,
                                "component removal made no progress",
                            ));
                        }
                        faces = next;
                        Ok(false)
                    })??;
                    if complete {
                        output.breps.push(result);
                        return Ok(output);
                    }
                }
            }
        }
    }
    Ok(output)
}
