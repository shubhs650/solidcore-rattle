// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::shell` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::shell::*;
pub(crate) use ::solidcore_geometry4::topology::shell::*;
pub(crate) use ::solidcore_geometry6::topology::shell::*;

use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::context::{with_mark_lock, ALL_MARKS};
use crate::geom::object::Shape;
use crate::kernel::Kernel;
use crate::query::brep as qbrep;
use crate::topology::proto_topology::p1::owning_topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceuseId, Region, RegionId, Shell, ShellId, VertexId, VertexuseId,
};

/// Methods of [`Shell`] that need more than its own crate has.
pub trait ShellInBrep1: Sized {
    fn mated_shells(&self, kernel: &mut Kernel, brep: &Brep) -> Result<Vec<ShellId>>;
}

impl ShellInBrep1 for Shell {
    /// Distinct mate shells in first-seen face-use order. Like `SmShell::GetMatedShells`
    /// this claims and locks a context mark (`SmNewMarkAndLock`, all marks) for the
    /// duration of the call, so the context's mark counters advance.
    ///
    /// # Errors
    /// Missing native mates/owners or dangling arena references; every mark is still
    /// released.
    fn mated_shells(&self, kernel: &mut Kernel, brep: &Brep) -> Result<Vec<ShellId>> {
        let mut output = Vec::new();
        if !self.is_faceuse_shell() {
            return Ok(output);
        }
        with_mark_lock(kernel, ALL_MARKS, |kernel, mark| {
            let mut marks = Marks::default();
            for faceuse in self.get_faceuses()? {
                let mate = brep.faceuse(faceuse)?.mate.ok_or(invalid_members())?;
                let shell = brep.faceuse(mate)?.shell.ok_or(invalid_members())?;
                brep.shell(shell)?;
                if marks.is_marked(kernel, Entity::Shell(shell), mark) {
                    continue;
                }
                marks.mark(kernel, Entity::Shell(shell), mark);
                output.push(shell);
            }
            Ok(())
        })??;
        Ok(output)
    }
}

// `source->Remove(faceuse)` then `recipient->PostInsert(faceuse)`
// (`SmOwningTopology`, inline in `SmOwningTopology.h`): the member moves to the
// recipient's tail without changing either list's remaining relative order; a
// list left without members gets a NULL head. Sibling links are not refreshed.
fn remove_and_post_insert(
    brep: &mut Brep,
    faceuse: FaceuseId,
    source: ShellId,
    recipient: ShellId,
) -> Result<()> {
    let members = &mut brep.shell_mut(source)?.members;
    match members {
        ShellMembers::Faceuses(list) => {
            let index = list
                .iter()
                .position(|id| *id == faceuse)
                .ok_or(invalid_members())?;
            list.remove(index);
            if list.is_empty() {
                *members = ShellMembers::Empty;
            }
        }
        _ => return Err(invalid_members()),
    }
    let target = &mut brep.shell_mut(recipient)?.members;
    match target {
        ShellMembers::Empty => *target = ShellMembers::Faceuses(vec![faceuse]),
        ShellMembers::Faceuses(list) => list.push(faceuse),
        _ => return Err(invalid_members()),
    }
    brep.faceuse_mut(faceuse)?.shell = Some(recipient);
    Ok(())
}

/// Move one face use from its shell to the tail of `recipient`
/// (`pOldShell->Remove(pFU); pNewShell->PostInsert(pFU)` with
/// `pOldShell = pFU->GetShell()`, as `SmTopologyTraverser::FaceuseShellReplacement`
/// does). Both shells' face-use sibling links are refreshed. The caller skips a
/// face use already in `recipient`.
///
/// # Errors
/// A face use without a shell (a NULL dereference upstream), a face use missing
/// from its shell's face-use list, a recipient holding wire/vertex members, or
/// dangling ids.
pub fn move_faceuse(brep: &mut Brep, faceuse: FaceuseId, recipient: ShellId) -> Result<()> {
    // a face use taken out of its shell has none to move from: the caller's face use
    let source = brep.faceuse(faceuse)?.shell.ok_or_else(|| {
        SolidError::topology(
            "topology::shell::move_faceuse",
            TopologyFailure::FaceUseWithoutShell,
        )
    })?;
    brep.shell(recipient)?;
    remove_and_post_insert(brep, faceuse, source, recipient)?;
    refresh_faceuse_sibling_links(brep, source)?;
    refresh_faceuse_sibling_links(brep, recipient)
}

pub fn refresh_faceuse_sibling_links(brep: &mut Brep, owner: ShellId) -> Result<()> {
    let members = brep.shell(owner)?.get_faceuses()?;
    let mut previous = members.last().copied();
    for (&member, &next) in members.iter().zip(members.iter().cycle().skip(1)) {
        brep.faceuse_mut(member)?.sibling_links = Some((Some(next), previous));
        previous = Some(member);
    }
    Ok(())
}

// ---- SmShell::IsInnerShellOf ------------------------------------------------------------

/// `FALSE` of an `SmBoolean`.
pub(crate) use crate::error::SM_FALSE;
/// `TRUE` of an `SmBoolean`.
pub(crate) use crate::error::SM_TRUE;
/// `UNSURE` (`2`) of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE;
