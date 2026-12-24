// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::a_object` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::a_object::*;
use crate::methods::*;

use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::math::Vec3;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::topology;

/// `pAttr->Merge(pOrig1, pOrig2, pMerged)`: the merge-region attribute's handler
/// reads all three objects, the default one only the merged object.
fn merge_handler(
    attributes: &mut AttributeStore,
    h: AttributeHandle,
    orig1: Option<ObjectRef>,
    orig2: Option<ObjectRef>,
    merged: Option<ObjectRef>,
    regions: Option<&dyn topology::shell::RegionLookup>,
) -> Result<()> {
    let merged = need(merged, "merge without a merged object")?;
    let is_mr = attribute_of(attributes, h)?.merge_region_data().is_some();
    if is_mr {
        let o1 = need(orig1, "merge-region merge without its first object")?;
        let o2 = need(orig2, "merge-region merge without its second object")?;
        if let Some(regions) = regions {
            attributes.merge_with_regions(h, o1, o2, merged, regions)
        } else {
            attributes.merge(h, o1, o2, merged)
        }
    } else {
        // The default handler does not read the original objects.
        let o1 = orig1.map_or(merged, |r| r.key);
        let o2 = orig2.map_or(merged, |r| r.key);
        attributes.merge(h, o1, o2, merged)
    }
}

/// `SmAObject::Notify`: runs the attribute handler `operation` calls for on every
/// attribute of the source object(s), then passes the notification to the context
/// callbacks ([`object::notify`]).
///
/// Sources and handlers, per operation (`this` the notified object):
///
/// | operation              | source attributes | handler                              |
/// |------------------------|-------------------|--------------------------------------|
/// | `SplitInBrep`          | `data1`           | `Split(data1, data2, data3)`         |
/// | `MergeInBrep`          | `data1`, `data2`  | `Merge(data1, data2, data1)`         |
/// | `Coincident`           | `data2`           | `Coincident(data2, data1)`           |
/// | `ChangeGeometry`       | `data3` if `data1` | `Copy(data3, data1)`                |
/// | `Construction`         | `data2`           | `Copy(data2, this)`                  |
/// | `Copy`                 | `this`            | `Copy(this, data1)`                  |
/// | `PreEdit`              | `this`            | `Edit(this)`                         |
/// | `Split`                | `this`            | `Split(this, data1, data2)`          |
/// | `Merge`                | `data1`, `data2`  | `Merge(data1, data2, this)`          |
/// | `Destruction`          | `this`            | `Destruction(this)`                  |
/// | `RegPropagation`       | `this` (a region) | Boolean attribute propagation        |
///
/// For the two merges, an attribute of the second source whose id is also on the
/// first source's list is skipped. Other operations run no handler.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] where upstream dereferences a null or dead object
/// (a handler needing a missing data object; region propagation on a region without
/// a merge-region attribute); errors and [`SolidError::Unported`] from the handlers;
/// a region lookup context is required when the handlers query a live region;
/// use [`notify_with_regions`] for those operations.
pub fn notify(
    attributes: &mut AttributeStore,
    context: Option<&mut Context>,
    operation: NotifyOperation,
    this: ObjectRef,
    data1: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
) -> Result<()> {
    notify_with_regions(
        attributes, context, operation, this, data1, data2, data3, None,
    )
}

/// Notify with an explicit borrowed lookup for region attribute handlers.
/// Attribute and callback order is identical to [`notify`].
///
/// # Errors
/// Attribute errors, missing topology context or failed region resolution.
pub fn notify_with_regions(
    attributes: &mut AttributeStore,
    context: Option<&mut Context>,
    operation: NotifyOperation,
    this: ObjectRef,
    data1: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
    regions: Option<&dyn topology::shell::RegionLookup>,
) -> Result<()> {
    use NotifyOperation as N;
    // get all attributes from target source object
    let (src1, src2) = match operation {
        N::SplitInBrep => (data1, None),
        N::MergeInBrep | N::Merge => (data1, data2),
        N::Coincident | N::Construction => (data2, None),
        N::Copy | N::PreEdit | N::Split | N::Destruction | N::RegPropagation => (Some(this), None),
        N::ChangeGeometry => (if data1.is_some() { data3 } else { None }, None),
        _ => (None, None),
    };

    let mut attrs1: Vec<AttributeHandle> = Vec::new();
    let mut attrs2: Vec<AttributeHandle> = Vec::new();

    // for both possible source objects
    for ii in 0..2 {
        let use_second = match (ii, src1, src2) {
            (0, Some(s), _) => {
                attrs1 = attributes.attributes(s.key);
                false
            }
            (1, _, Some(s)) => {
                attrs2 = attributes.attributes(s.key);
                true
            }
            _ => {
                attrs1.clear();
                false
            }
        };

        if operation == N::RegPropagation {
            reg_propagation(attributes, this, &attrs1, &mut attrs2, regions)?;
        } else {
            let list = if use_second {
                attrs2.clone()
            } else {
                attrs1.clone()
            };
            // call the operation action function on every attribute
            for h in list {
                match operation {
                    N::SplitInBrep => {
                        let split = need(data1, "split without the split object")?;
                        let c1 = need(data2, "split without its first child")?;
                        let c2 = need(data3, "split without its second child")?;
                        attributes.split(h, split, c1, c2)?;
                    }
                    N::MergeInBrep => {
                        if do_merge_call(attributes, ii, &attrs1, h)? {
                            merge_handler(attributes, h, data1, data2, data1, regions)?;
                        }
                    }
                    N::Coincident => {
                        let from = need(data2, "coincident without its source object")?;
                        let to = need(data1, "coincident without its target object")?;
                        attributes.coincident(h, from, to)?;
                    }
                    N::ChangeGeometry => {
                        let from = need(data3, "change of geometry without the old geometry")?;
                        let to = need(data1, "change of geometry without the new geometry")?;
                        attributes.copy(h, from, to)?;
                    }
                    N::Construction => {
                        let from = need(data2, "construction without its source object")?;
                        attributes.copy(h, from, this.key)?;
                    }
                    N::Copy => {
                        let to = need(data1, "copy without its target object")?;
                        attributes.copy(h, this.key, to)?;
                    }
                    N::PreEdit => attributes.edit(h, this.key)?,
                    N::Split => {
                        let c1 = need(data1, "split without its first child")?;
                        let c2 = need(data2, "split without its second child")?;
                        attributes.split(h, this.key, c1, c2)?;
                    }
                    N::Merge => {
                        if do_merge_call(attributes, ii, &attrs1, h)? {
                            merge_handler(attributes, h, data1, data2, Some(this), regions)?;
                        }
                    }
                    N::Destruction => attributes.destruction(h, this.key)?,
                    // SM_NO_ADD_TO_BREP, SM_NO_RM_FROM_BREP, SM_NO_CHANGE_OWNER,
                    // SM_NO_POST_EDIT: nothing; SM_NO_UNKNOWN and the rest: SE_MSG only.
                    _ => {}
                }
            }
        }
    }

    // pass the call up to the base class
    object::notify(context, operation, this, data1, data2, data3);
    Ok(())
}

/// The `SM_NO_REG_PROPAGATION` branch of `SmAObject::Notify` for one pass over the
/// source objects. `attrs1` is the pass's copy of the region's attributes (empty on
/// the second pass, as upstream); `attrs2` persists across passes like upstream's
/// `sAttributes2`.
fn reg_propagation(
    attributes: &mut AttributeStore,
    this: ObjectRef,
    attrs1: &[AttributeHandle],
    attrs2: &mut Vec<AttributeHandle>,
    regions: Option<&dyn topology::shell::RegionLookup>,
) -> Result<()> {
    const OP: &str = "geom::a_object::notify";
    // error case - this obj is not a Region, skip problem cases
    if this.type_code != REGION_TYPE {
        return Ok(());
    }
    let region = this.key;
    let mr = attributes
        .find_attribute(region, ids::OTHER_REGION_ID)
        .ok_or(SolidError::InvalidInput {
            operation: OP,
            reason: "region has no merge-region attribute",
        })?;
    let data =
        attribute_of(attributes, mr)?
            .merge_region_data()
            .ok_or(SolidError::InvalidInput {
                operation: OP,
                reason: "SM_AI_OTHER_REGION_ID attribute is not a merge-region attribute",
            })?;
    let operation = BooleanOperation::from_code(data.operation());
    let other_regions = data.other_regions().to_vec();

    // See if any Other or This Attribs are propagated through booleans
    let has_other_propagated = attributes.has_any_other_propagated_attribs(mr)?;
    let mut has_this_propagated = false;
    for &a in attrs1 {
        if attribute_of(attributes, a)?.is_propagated_through_booleans() {
            has_this_propagated = true;
            break;
        }
    }

    // no work - no propagated attributes
    if !has_other_propagated && !has_this_propagated {
        return Ok(());
    }

    let tgt_region = region;
    // for every OtherSrcRegion
    for other_region in other_regions {
        let other_solid = !region_is_void(other_region, regions)?;
        let attrib1_size = attrs1.len();
        let attrib2_size = attrs2.len();
        *attrs2 = attributes.attributes(other_region);

        // for every TgtRegion and OtherSrcRegion Attribute
        for kk in 0..attrib1_size + attrib2_size {
            let (tgt_attrib, other_attrib) = if kk < attrs1.len() {
                let tgt = attrs1.get(kk).copied().ok_or(SolidError::InvalidInput {
                    operation: OP,
                    reason: "attribute index out of range",
                })?;
                let id = attribute_of(attributes, tgt)?.attribute_id();
                let other = attributes.find_attribute(other_region, id);
                // no work - not a propagated attribute
                if !attribute_of(attributes, tgt)?.is_propagated_through_booleans() {
                    continue;
                }
                (Some(tgt), other)
            } else {
                // upstream reads past the refilled list when it shrank
                let other =
                    attrs2
                        .get(kk - attrib1_size)
                        .copied()
                        .ok_or(SolidError::InvalidInput {
                            operation: OP,
                            reason: "other region attribute index out of range",
                        })?;
                let id = attribute_of(attributes, other)?.attribute_id();
                // skip cases where TgtRegion has this attribute
                if attributes.find_attribute(tgt_region, id).is_some() {
                    continue;
                }
                // no work - not a propagated attribute
                if !attribute_of(attributes, other)?.is_propagated_through_booleans() {
                    continue;
                }
                (None, Some(other))
            };

            let tgt = tgt_attrib.is_some();
            let oth = other_attrib.is_some();

            let action = match operation {
                Some(BooleanOperation::Union) => {
                    if other_solid {
                        if tgt && oth {
                            Action::Merge
                        } else if tgt {
                            Action::KeepThis
                        } else {
                            Action::SetFromOther
                        }
                    } else if tgt && oth {
                        Action::None
                    } else if tgt {
                        Action::KeepThis
                    } else {
                        Action::None
                    }
                }
                Some(BooleanOperation::Merge | BooleanOperation::PartialMerge) => {
                    if tgt {
                        if oth {
                            Action::Merge
                        } else {
                            Action::KeepThis
                        }
                    } else if oth {
                        Action::SetFromOther
                    } else {
                        Action::None
                    }
                }
                Some(BooleanOperation::Intersection) => {
                    if other_solid {
                        if tgt && oth {
                            Action::Merge
                        } else if tgt {
                            Action::KeepThis
                        } else {
                            Action::SetFromOther
                        }
                    } else {
                        Action::None
                    }
                }
                Some(BooleanOperation::ExclusiveOr) => {
                    if other_solid {
                        if tgt && oth {
                            Action::SetFromOther
                        } else if tgt {
                            Action::KeepThis
                        } else {
                            Action::SetFromOther
                        }
                    } else {
                        Action::None
                    }
                }
                // SM_BO_DIFFERENCE, SM_BO_SLICE, SM_BO_EXTRACT_SEPARATE, SM_BO_UNKNOWN
                // and any other value.
                _ => Action::None,
            };

            // set attribute values
            match action {
                Action::SetFromOther => {
                    if let Some(t) = tgt_attrib {
                        attributes.remove_attribute(region, t, false)?;
                    }
                    let o = other_attrib.ok_or(SolidError::InvalidInput {
                        operation: OP,
                        reason: "no other attribute to set",
                    })?;
                    attributes.add_attribute(region, o)?;
                }
                Action::Merge => {
                    let t = tgt_attrib.ok_or(SolidError::InvalidInput {
                        operation: OP,
                        reason: "no target attribute to merge",
                    })?;
                    attributes.propagate_regions_through_booleans(
                        t,
                        region,
                        other_region,
                        region,
                    )?;
                }
                Action::KeepThis | Action::None => {}
            }
        }
    }
    Ok(())
}

/// Native truth of the actual region's raw void flag, including UNSURE.
fn region_is_void(
    region: ObjectKey,
    regions: Option<&dyn topology::shell::RegionLookup>,
) -> Result<bool> {
    // UNPORTED(topology.shell): SmRegion::IsVoid need a caller-supplied
    // `RegionLookup`; see finding `topology.shell--borrowed-region-context-for-attribute-backedges-pr-80-issue`.
    // Callers that pass no lookup (`a_object::notify` from change-owner / geometry edits in
    // brep p6/p9/p10, edge, face, fillet) never send a region Merge or RegPropagation
    // notification, so no region handler runs without one; the `None` deferral is covered by the unit tests of this file.
    // REGION-LOOKUP(#86): no library `RegionLookup` exists yet, so a region handler
    // reached without a caller-supplied context defers here instead of inferring
    // region state. The owner of issue #86 replaces this with the real lookup
    // (grep REGION-LOOKUP).
    let lookup =
        regions.ok_or_else(|| SolidError::unported("SmRegion::IsVoid", "topology.shell"))?;
    Ok(lookup.resolve_region(region)?.void_state()? != 0)
}

// ---- NLI_Math.h -------------------------------------------------------------------

/// `NI_CPtToPtEuclid_specialized`: the Euclidean point of `pw`, with the rational and
/// planar cases chosen by the flags instead of by `pw`'s `w` / `z` (`now`: not
/// rational, use `x, y, z` as they are; `noz`: planar, `z = 0`).
#[must_use]
pub fn cpt_to_pt_euclid_specialized(noz: bool, now: bool, pw: CPoint) -> Vec3 {
    if now {
        let z = if noz { 0.0 } else { pw.z };
        Vec3::new(pw.x, pw.y, z)
    } else {
        let reciprocal_w = 1.0 / pw.w;
        let x = pw.x * reciprocal_w;
        let y = pw.y * reciprocal_w;
        let z = if noz { 0.0 } else { pw.z * reciprocal_w };
        Vec3::new(x, y, z)
    }
}

/// `NI_VectorBlendCPt_specialized`: `bw + alpha * aw`, with `z` / `w` set to
/// [`NOZ`] / [`NOW`] when the flags say the point has none.
#[must_use]
pub fn vector_blend_cpt_specialized(
    noz: bool,
    now: bool,
    alpha: f64,
    aw: CPoint,
    bw: CPoint,
) -> CPoint {
    let x = bw.x + alpha * aw.x;
    let y = bw.y + alpha * aw.y;
    let z = if noz { NOZ } else { bw.z + alpha * aw.z };
    let w = if now { NOW } else { bw.w + alpha * aw.w };
    CPoint::new(x, y, z, w)
}
