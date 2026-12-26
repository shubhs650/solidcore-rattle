// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::shell` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::shell::*;
pub(crate) use ::solidcore_geometry4::topology::shell::*;
pub(crate) use ::solidcore_geometry6::topology::shell::*;
pub(crate) use ::solidcore_brep1::topology::shell::*;

use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::context::{with_mark_lock, ALL_MARKS};
use crate::geom::object::Shape;
use crate::kernel::Kernel;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::topology::proto_topology::p1::owning_topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceuseId, Region, RegionId, Shell, ShellId, VertexId, VertexuseId,
};

/// Wire edges of a shell, preserving native stack and first-seen order. A wire
/// shell claims and locks a context mark (`SmNewMarkAndLock`, all marks) for its
/// traversal, so the context's mark counters advance as upstream's do.
///
/// # Errors
/// Dangling topology links, native undefined pointer accesses, or the missing
/// vertex edge-list traversal; the mark is released on every path. There is no
/// recursion.
pub fn wire_edges(kernel: &mut Kernel, brep: &Brep, id: ShellId) -> Result<Vec<EdgeId>> {
    const WIRE_OP: &str = "topology::shell::wire_edges";
    let shell = brep.shell(id)?;
    let mut output = Vec::new();
    if shell.is_vertex_shell() {
        return Ok(output);
    }
    if shell.is_wire_shell() {
        with_mark_lock(kernel, ALL_MARKS, |kernel, mark| {
            let first = shell.wire_edge(brep)?.ok_or(invalid_members())?;
            let mut marks = Marks::default();
            let mut stack = vec![first];
            while let Some(edge) = stack.pop() {
                for vertex in crate::topology::edge::vertices(brep, edge, None)? {
                    // Upstream marks every listed vertex: a NULL start vertex is a
                    // NULL dereference.
                    let vertex = vertex.ok_or_else(|| {
                        Failure::new(
                            WIRE_OP,
                            TopologyFailure::Defect {
                                why: "an edge of the wire shell has no vertex at one of its ends; \
                                    the kernel makes every edge with a vertex use on a vertex at \
                                    each end",
                            },
                        )
                        .with_status(SM_ERR_NULL_POINTER)
                        .into_error()
                    })?;
                    if marks.is_marked(kernel, Entity::Vertex(vertex), mark) {
                        continue;
                    }
                    marks.mark(kernel, Entity::Vertex(vertex), mark);
                    for adjacent in crate::topology::vertex::edges(brep, vertex, None)? {
                        if marks.is_marked(kernel, Entity::Edge(adjacent), mark) {
                            continue;
                        }
                        marks.mark(kernel, Entity::Edge(adjacent), mark);
                        output.push(adjacent);
                        stack.push(adjacent);
                    }
                }
            }
            Ok(())
        })??;
        return Ok(output);
    }
    // GetBrep is required even when the edge list happens to be empty.
    let owner = shell_brep(brep, id)?.ok_or(invalid_members())?;
    // Iterate the B-rep's edge list directly without cloning all edge ids; an edge is a
    // wire edge of `id` iff its primary edge use is owned by `EdgeuseOwner::Shell(Some(id))`.
    for &edge in owner.edge_list() {
        let Some(&primary) = owner.edge(edge)?.edgeuses.first() else {
            continue;
        };
        if owner.edgeuse(primary)?.owner == crate::topology::EdgeuseOwner::Shell(Some(id)) {
            output.push(edge);
        }
    }
    Ok(output)
}

/// `delete pShell`: `~SmShell` notifies `SM_NO_DESTRUCTION` (`Notify(op, this, NULL,
/// NULL)`, which `SmShell` passes to `SmTopology::Notify`, through the shell's context,
/// `GetContext()`: the environment's, else `k`'s), whose status it ignores
/// ([`SolidError::Unported`] propagates); `~SmAObject` (`ClearAttributes`) removes it
/// from every attribute it uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; the notification's
/// [`SolidError::Unported`]; those of `ClearAttributes`.
pub fn destroy(
    k: &mut Kernel,
    brep: &mut Brep,
    id: ShellId,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<()> {
    brep.shell(id)?;
    let this = (env.key_of)(crate::error::EntityRef::Shell(id));
    crate::topology::edge::with_object_context(k, env, |n| {
        crate::error::ignore_status(crate::topology::topology::notify(
            &mut *n.records,
            &mut *n.attributes,
            n.context.as_deref_mut(),
            crate::geom::object::NotifyOperation::Destruction,
            this,
            Some(this),
            None,
            None,
        ))
    })?;
    brep.remove_shell_record(id)?;
    env.attributes.clear_attributes(this.key)
}

/// `pRegion->Remove(pShell)` (`SmOwningTopology::Remove`, inline in
/// `SmOwningTopology.h`): takes the shell off the region's list and clears its
/// owner, leaving every other shell's relative order.
///
/// # Errors
/// Native `SM_ERR` (as `InvalidInput`) when the shell is not in this region's list,
/// and dangling ids.
pub fn region_remove_shell(brep: &mut Brep, region: RegionId, shell: ShellId) -> Result<()> {
    if brep.shell(shell)?.region != Some(region) {
        return Err(invalid_members());
    }
    let list = &mut brep.region_mut(region)?.shells;
    let index = list
        .iter()
        .position(|id| *id == shell)
        .ok_or(invalid_members())?;
    list.remove(index);
    brep.shell_mut(shell)?.region = None;
    Ok(())
}

/// Move a shell's vertex, wire edges and face uses to another shell.
///
/// `wire_candidates` is the native optional list of B-rep wire edges. When it
/// is present, ownership filters it in caller order; otherwise `GetWireEdges`
/// gathers the source's wires. It is never replaced by an empty default list.
/// Nullable list entries are only rejected if the native branch reads them.
///
/// # Errors
/// Native `SM_ERR` for an illegal vertex-shell move, dangling graph links, or
/// incompatible native list classes. The caller must supply connected topology.
pub fn transfer_children(
    kernel: &mut Kernel,
    brep: &mut Brep,
    source: ShellId,
    recipient: ShellId,
    wire_candidates: Option<&[Option<EdgeId>]>,
) -> Result<()> {
    use crate::topology::edgeuse::p1;
    use crate::topology::{EdgeuseOwner, VertexuseOwner};
    const OP: &str = "topology::shell::transfer_children";
    brep.shell(source)?;
    if shell_list_size(brep, recipient)? == 0 {
        brep.shell_mut(recipient)?.shell_type = ShellType::Unknown;
        if brep.shell(source)?.is_vertex_shell() {
            let ShellMembers::Vertexuse(vertexuse) = brep.shell(source)?.members else {
                return Err(invalid_members());
            };
            brep.vertexuse(vertexuse)?;
            let target = brep.shell_mut(recipient)?;
            target.shell_type = ShellType::Vertex;
            target.members = ShellMembers::Vertexuse(vertexuse);
            brep.vertexuse_mut(vertexuse)?.owner = VertexuseOwner::Shell(Some(recipient));
            clear_shell_members(brep, source)?;
            return Ok(());
        }
    } else {
        if brep.shell(recipient)?.is_vertex_shell() {
            return if shell_list_size(brep, source)? == 0 {
                Ok(())
            } else {
                Err(SolidError::topology(
                    OP,
                    TopologyFailure::RecipientIsVertexShell,
                ))
            };
        }
        if brep.shell(source)?.is_vertex_shell() {
            return Err(SolidError::topology(
                OP,
                TopologyFailure::SourceIsVertexShell,
            ));
        }
    }

    let wires = if let Some(candidates) = wire_candidates {
        let mut wires = Vec::new();
        for &edge in candidates {
            let edge = edge.ok_or(invalid_members())?;
            let primary = p1::primary_edgeuse(brep, edge)?.ok_or(invalid_members())?;
            if brep.edgeuse(primary)?.owner == EdgeuseOwner::Shell(Some(source)) {
                wires.push(edge);
            }
        }
        wires
    } else {
        wire_edges(kernel, brep, source)?
    };
    if let Some(&first) = wires.first() {
        if brep.shell(recipient)?.is_unknown_shell() {
            let primary = p1::primary_edgeuse(brep, first)?.ok_or(invalid_members())?;
            let target = brep.shell_mut(recipient)?;
            target.members = ShellMembers::Edgeuse(primary);
            target.shell_type = ShellType::Wire;
            // UpdateListSize counts this edge's radial list; the shared arena
            // model retains that list on Edge::edgeuses rather than separately.
        }
        for edge in wires {
            // SmEdge::GetEdgeuses with neither optional filter: the native
            // circular radial list order.
            let edgeuses = crate::topology::edge::edgeuses(brep, edge, None, None)?;
            for edgeuse in edgeuses {
                brep.edgeuse_mut(edgeuse)?.owner = EdgeuseOwner::Shell(Some(recipient));
            }
        }
    }

    let faceuses = brep.shell(source)?.get_faceuses()?;
    if !faceuses.is_empty() {
        if !brep.shell(recipient)?.is_faceuse_shell() {
            let target = brep.shell_mut(recipient)?;
            target.shell_type = ShellType::Faceuse;
            target.members = ShellMembers::Empty;
        }
        for &faceuse in &faceuses {
            if brep.faceuse(faceuse)?.shell != Some(source) {
                return Err(invalid_members());
            }
        }
        if source != recipient {
            brep.shell_mut(source)?.members = ShellMembers::Empty;
            match &mut brep.shell_mut(recipient)?.members {
                ShellMembers::Empty => {
                    brep.shell_mut(recipient)?.members = ShellMembers::Faceuses(faceuses.clone());
                }
                ShellMembers::Faceuses(list) => list.extend_from_slice(&faceuses),
                _ => return Err(invalid_members()),
            }
            for &faceuse in &faceuses {
                let record = brep.faceuse_mut(faceuse)?;
                record.shell = Some(recipient);
                record.sibling_links = None;
            }
        }
        // Self-transfer clears the shell head but leaves this face-use cycle
        // connected. Preserve those native links independently of the head.
        refresh_faceuse_sibling_links(brep, recipient)?;
    }
    clear_shell_members(brep, source)
}

fn clear_shell_members(brep: &mut Brep, id: ShellId) -> Result<()> {
    let shell = brep.shell_mut(id)?;
    shell.shell_type = ShellType::Unknown;
    shell.members = ShellMembers::Empty;
    Ok(())
}

/// `SmShell::GetSize`: the shell's `m_lListSize`, recomputed from its typed members
/// (`UpdateListSize`; a wire shell counts its head edge's radial edge uses).
///
/// # Errors
/// A wire head without an edge, and dangling ids.
pub fn shell_list_size(brep: &Brep, id: ShellId) -> Result<usize> {
    match &brep.shell(id)?.members {
        ShellMembers::Empty => Ok(0),
        ShellMembers::Faceuses(members) => Ok(members.len()),
        ShellMembers::Vertexuse(_) => Ok(1),
        ShellMembers::Edgeuse(id) => {
            let edge = brep.edgeuse(*id)?.edge.ok_or(invalid_members())?;
            Ok(brep.edge(edge)?.edgeuses.len())
        }
    }
}

// ---- SmShell::IsInnerShellOf ------------------------------------------------------------

/// `FALSE` of an `SmBoolean`.
pub(crate) use crate::error::SM_FALSE;
/// `TRUE` of an `SmBoolean`.
pub(crate) use crate::error::SM_TRUE;
/// `UNSURE` (`2`) of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE;
