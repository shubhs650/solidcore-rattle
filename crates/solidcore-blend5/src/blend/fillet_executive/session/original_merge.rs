// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::original_merge` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::original_trim::OriginalSurfaceDeletion;
use super::invalid;
use super::Attribute;
use super::Behavior;
use super::FilletBody;
use super::FilletObject;
use crate::blend::fillet_executive::p3::TopoEdgeView;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::error::{EntityRef, Result};
use crate::geom::{attribute::ids, context::Context};
use crate::kernel::Kernel;
use crate::topology::brep::{p1, p3};

/// (not upstream, WR-24294) The region of `target` the fillet faces are merged into: the
/// one the trim's opening lies in. Deleting the trimmed-off pieces of the original faces
/// joins the two regions on each side of every piece, keeping the void
/// (`topology::brep::p3`'s face deletion), so the faces round the opening have both sides
/// in that void: the infinite region for edges on the outer shell, a cavity's region for
/// edges on the shell of a cavity. The fillet body's infinite region, the side its faces
/// turn to the void, is mapped onto it, so the stitch finds the fillet faces' vertices and
/// the opening's in one region. Upstream maps it onto the infinite region always, and the
/// stitch of a fillet inside a cavity then fails (its vertices share no region). An opening
/// whose edges lie in more than one region, or none, is mapped as upstream.
pub fn opening_region(target: &crate::topology::Brep) -> Result<Option<crate::topology::RegionId>> {
    use crate::topology::edgeuse::p1 as eu1;
    let mut region = None;
    for edge in p1::edges(target, None)? {
        if !eu1::edge_is_lamina(target, edge)? {
            continue;
        }
        let Some(edgeuse) = eu1::primary_edgeuse(target, edge)? else {
            continue;
        };
        let Some(shell) = eu1::shell(target, edgeuse)? else {
            continue;
        };
        let here = eu1::shell_region(target, shell)?;
        match region {
            None => region = Some(here),
            Some(seen) if seen != here => return Ok(None),
            Some(_) => {}
        }
    }
    Ok(region.flatten())
}
