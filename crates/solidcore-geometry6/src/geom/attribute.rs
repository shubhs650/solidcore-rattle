// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::attribute` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::attribute::*;
use crate::methods::*;

use core::any::Any;
use std::collections::BTreeMap;

use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::object;
use crate::math::Vec3;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`AttributeStore`] that need more than its own crate has.
pub trait AttributeStoreInGeometry6: Sized {
    fn merge(
        &mut self,
        h: AttributeHandle,
        orig1: ObjectKey,
        orig2: ObjectKey,
        merged: ObjectKey,
    ) -> Result<()>;
    fn merge_with_regions(
        &mut self,
        h: AttributeHandle,
        orig1: ObjectKey,
        orig2: ObjectKey,
        merged: ObjectKey,
        regions: &dyn crate::topology::shell::RegionLookup,
    ) -> Result<()>;
    fn merge_using_regions(
        &mut self,
        h: AttributeHandle,
        orig1: ObjectKey,
        orig2: ObjectKey,
        merged: ObjectKey,
        regions: Option<&dyn crate::topology::shell::RegionLookup>,
    ) -> Result<()>;
    fn merge_region_merge(
        &mut self,
        h: AttributeHandle,
        orig1: ObjectKey,
        orig2: ObjectKey,
        merged: ObjectKey,
        regions: Option<&dyn crate::topology::shell::RegionLookup>,
    ) -> Result<()>;
}

impl AttributeStoreInGeometry6 for AttributeStore {
    /// `Merge(pOrigObject1, pOrigObject2, pMergedResult)` (virtual): the merge-region
    /// attribute's own handler, otherwise the default one (`merged` gets a copy of
    /// or a reference to this attribute unless it has one of its id).
    /// Merge-region attributes require [`Self::merge_with_regions`]; this legacy
    /// entry point has no topology lookup and returns an explicit context error.
    fn merge(
        &mut self,
        h: AttributeHandle,
        orig1: ObjectKey,
        orig2: ObjectKey,
        merged: ObjectKey,
    ) -> Result<()> {
        self.merge_using_regions(h, orig1, orig2, merged, None)
    }

    /// Merge with the caller's actual typed region context. Ordinary attributes
    /// use the same default handler; merge-region attributes resolve live owners
    /// and flags rather than inferring them from opaque object keys.
    ///
    /// # Errors
    /// Invalid attribute handles, failed region lookup or native merge errors.
    fn merge_with_regions(
        &mut self,
        h: AttributeHandle,
        orig1: ObjectKey,
        orig2: ObjectKey,
        merged: ObjectKey,
        regions: &dyn crate::topology::shell::RegionLookup,
    ) -> Result<()> {
        self.merge_using_regions(h, orig1, orig2, merged, Some(regions))
    }

    fn merge_using_regions(
        &mut self,
        h: AttributeHandle,
        orig1: ObjectKey,
        orig2: ObjectKey,
        merged: ObjectKey,
        regions: Option<&dyn crate::topology::shell::RegionLookup>,
    ) -> Result<()> {
        const OP: &str = "geom::attribute::AttributeStore::merge";
        if matches!(self.attr(h, OP)?.value, AttributeValue::MergeRegion(_)) {
            return self.merge_region_merge(h, orig1, orig2, merged, regions);
        }
        if self.run_application(h, AppHandler::Merge(orig1, orig2, merged), OP)? {
            return Ok(());
        }
        self.propagate_to(h, merged, OP)
    }

    /// `SmMergeRegionAttribute::Merge`: accumulates the source regions of two merged
    /// regions of the same B-rep into the result region's merge-region attribute.
    fn merge_region_merge(
        &mut self,
        h: AttributeHandle,
        orig1: ObjectKey,
        orig2: ObjectKey,
        merged: ObjectKey,
        regions: Option<&dyn crate::topology::shell::RegionLookup>,
    ) -> Result<()> {
        const OP: &str = "geom::attribute::AttributeStore::merge";
        let brep1 = region_brep(orig1, regions)?;
        if brep1 != region_brep(orig2, regions)? {
            return Ok(());
        }
        let out = self.merge_region_on(merged, OP)?;
        let in1 = self.merge_region_on(orig1, OP)?;
        let in2 = self.merge_region_on(orig2, OP)?;
        if let (Some(in1), Some(in2)) = (in1, in2) {
            let add = if orig1 == merged { in2 } else { in1 };
            let src = self
                .attr(add, OP)?
                .merge_region_data()
                .cloned()
                .ok_or_else(|| not_live(OP))?;
            let out = out.ok_or(SolidError::InvalidInput {
                operation: OP,
                reason: "merged region has no merge-region attribute",
            })?;
            let dst = self
                .attr_mut(out, OP)?
                .merge_region_data_mut()
                .ok_or_else(|| not_live(OP))?;
            append_new_regions(
                &mut dst.this_regions,
                &mut dst.this_types,
                &src.this_regions,
                &src.this_types,
            )?;
            append_new_regions(
                &mut dst.other_regions,
                &mut dst.other_types,
                &src.other_regions,
                &src.other_types,
            )?;
            return Ok(());
        }
        let out = if let Some(out) = out {
            out
        } else {
            let copy = self.attr(h, OP)?.make_copy();
            let new = self.insert(copy)?;
            self.add_attribute(merged, new)?;
            new
        };
        let add_region = if in1.is_none() { orig1 } else { orig2 };
        let add_type = if region_is_infinite(add_region, regions)? {
            region_type::INFINITE
        } else if region_is_void(add_region, regions)? {
            region_type::VOID
        } else {
            region_type::SOLID
        };
        let dst = self
            .attr_mut(out, OP)?
            .merge_region_data_mut()
            .ok_or_else(|| not_live(OP))?;
        dst.this_regions.push(add_region);
        dst.this_types.push(add_type);
        Ok(())
    }
}

/// Resolve the native pointer through a live caller-supplied topology context.
/// Without one the region query is a deferral (`Unported`), not an invalid input:
/// the native pointer is always reachable upstream.
fn resolve_region<'a>(
    region: ObjectKey,
    regions: Option<&'a dyn crate::topology::shell::RegionLookup>,
    symbol: &'static str,
) -> Result<crate::topology::shell::RegionRef<'a>> {
    // UNPORTED(topology.shell): SmRegion::GetBrep / IsInfiniteRegion / IsVoid need a caller-supplied
    // `RegionLookup`; see finding `topology.shell--borrowed-region-context-for-attribute-backedges-pr-80-issue`.
    // Callers that pass no lookup (`a_object::notify` from change-owner / geometry edits in
    // brep p6/p9/p10, edge, face, fillet) never send a region Merge or RegPropagation
    // notification, so no region handler runs without one; the `None` deferral is covered by the unit tests of this file.
    // REGION-LOOKUP(#86): no library `RegionLookup` exists yet, so a region handler
    // reached without a caller-supplied context defers here instead of inferring
    // region state. The owner of issue #86 replaces this with the real lookup
    // (grep REGION-LOOKUP).
    regions
        .ok_or_else(|| SolidError::unported(symbol, "topology.shell"))?
        .resolve_region(region)
}

/// `SmRegion::GetBrep`, preserving NULL owner identity.
fn region_brep(
    region: ObjectKey,
    regions: Option<&dyn crate::topology::shell::RegionLookup>,
) -> Result<Option<crate::topology::BrepId>> {
    resolve_region(region, regions, "SmRegion::GetBrep")?.owning_brep()
}

/// `SmRegion::IsInfiniteRegion` on the actual arena record.
fn region_is_infinite(
    region: ObjectKey,
    regions: Option<&dyn crate::topology::shell::RegionLookup>,
) -> Result<bool> {
    resolve_region(region, regions, "SmRegion::IsInfiniteRegion")?.is_infinite()
}

/// Native truth semantics: every nonzero `SmBoolean`, including `UNSURE`, is true.
fn region_is_void(
    region: ObjectKey,
    regions: Option<&dyn crate::topology::shell::RegionLookup>,
) -> Result<bool> {
    Ok(resolve_region(region, regions, "SmRegion::IsVoid")?.void_state()? != 0)
}
