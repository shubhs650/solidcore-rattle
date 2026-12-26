// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Edge copying, face topology construction and region-closure testing.
//!
//! Upstream: `source/SMLib/src/SmBrep.cpp`, `source/SMLib/inc/SmBrep.h`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`copy_edges`], [`copy_edges_with_context`] | `SmBrep::CopyEdges` |
//! | [`make_face_topology`], [`FaceTopologyOptions`], [`FaceTopology`] | `SmBrep::MakeFaceTopology` |
//! | [`make_face_topology_attempt`], [`FaceTopologyAttempt`] | same, retaining native status and partial outputs |
//! | `connect_edge_loops`, `find_sector`, `assign_uv_curves` (private) | its mark-locked edge-loop block, radial-sector recovery and `cpOptUVCurves` block |
//! | [`test_closure_split_region`] | `SmBrep::TestClosureSplitRegion(SmFaceuse*)` |
//! | [`test_closure_split_region_attempt`] | same, retaining native status and partial outputs |
//! | `nest_closed_shells_as_cavities` (crate) | none: WR-442, the full-turn rotational sweep's opt-in |
//! | `every_shell_closed` (crate) | none: its WR-529 test, shared with the stitch's region nesting |
//!
//! Deviations: pointers become arena ids; optional outputs become return values.
//! Edits preserve the upstream mutations preceding an error. A closed-shell split
//! notifies through the caller's [`NotifyEnv`] ([`crate::topology::brep::p2::notify`],
//! statuses ignored; the new region gets its default `SmTopology` record when it is
//! made, as `new SmRegion`). Its ray fires (`FindAndSetInfiniteRegion`,
//! `SmShell::RayFire`) read the B-rep's geometry under the caller's names
//! ([`NotifyEnv::key_of`], the names its geometry owners carry). `IsInnerShell`'s
//! ignored failure leaves `UNSURE`, which counts as inner. Not upstream (#29713):
//! face-use distribution scans every original list position and uses the split's
//! unchanged boundary for containment, before moved pieces add boundaries. A deleted
//! region (`delete pRegion`, after `SM_NO_DESTRUCTION`) leaves its arena like a deleted
//! shell; the infinite region moves to the head of the region list.
//! Not upstream (WR-584, fork tangency-labs/smlib@69c5198): the closure test searches
//! from the face use and its mate at once ([`tr::closure_traversal_from_both_sides`]):
//! the same answer without marks, where upstream walks the shell from one side.
//! Not upstream (WR-18287): after the split the inner shell, the side of the closed
//! boundary that encloses its region, is put first in its region's list; upstream leaves
//! the old region's list as it was, a void's shell possibly ahead of it.
//! Not upstream (WR-24294): when the split's other half is a bounded region (a boundary
//! closed inside a region that is not the infinite one: a fillet's stitch on a cavity's
//! edges), the shell enclosing that half comes first in it, and the two halves take
//! alternating flags from the region beyond that shell; upstream makes the new half
//! solid and leaves the old half's flag.
//! Not upstream (WR-797): a shell to nest is sampled at its first edge use, in stored
//! order, whose step of 20 edge tolerances stays in its face's UV domain; upstream steps
//! off the first edge use of the first face use only and fails where that face is
//! narrower than the step.
//! `MakeFaceTopology`: the caller's [`Marks`] hold the objects' mark values (the
//! `SmNewMarkAndLock` block claims and releases a new mark, also on error). New objects
//! get their `SmTopology` record in the [`NotifyEnv`] under its identity, which also
//! names the face as its surface's owner. Kernel-bound construction borrows the live
//! context only at notification sites; external null or distinct contexts stay explicit.
//! `SmSurface::SetOwner`'s `SM_NO_CHANGE_OWNER`
//! is sent to the kernel's context under [`FaceTopologyOptions::surface_key`] (a caller
//! without surface identities passes `None`: not notified, and no surface argument in
//! the final `SM_NO_ADD_TO_BREP`). `new SmFace` joins the B-rep's face list at
//! allocation (part 1's `add_face_record`); upstream's later `PostInsert` is checked to
//! leave it last. A deleted shell (`delete pShell`, after `SM_NO_DESTRUCTION`) is reset
//! to `SmShell()` in its arena, off every list. The face's loops and its shell's faces
//! skeleton lists are kept as part 10 builds them. `cpOptUVCurves` is copied: upstream
//! edits the caller's curves in place and hands accepted ones to the edge uses. A
//! pointer upstream dereferences without a check (an input edge use without edge, mate,
//! shell or vertex, loop counts past the edge uses, loop vertices merged into the NULL
//! keeper shell of a face without edge loops) is [`SolidError::InvalidInput`]. A failed
//! radial-sector recovery completes the face and returns `SM_ERR`, as upstream.
//! The shell implementation comes from PR #154. Surface owner identities are
//! supplied by the caller, independently of arena indices. A null trimmed copy
//! returns a null-pointer error instead of the upstream dereference. There is no recursion;
//! the traverser uses its bounded, iterative implementation.
//! The copy notifications (`SM_NO_COPY` on each source edge and its vertices) run on a
//! `topology.brep_p2` arena state seeded from both B-reps: the callers keep no attribute
//! state, and both B-reps' objects are named by their arena identities, which overlap
//! across the two B-reps (an overlapping pair propagates nothing, as for an object
//! notified about itself). `SmEdge::Notify` and `SmVertex::Notify` pass `SM_NO_COPY`
//! straight to `SmTopology::Notify`, which is called directly (the source B-rep is only
//! read). They notify through the destination kernel's context, the only one given.
//! An attempt exposes native status separately for callers that ignore it;
//! missing dependencies and Rust representation failures remain outer errors.
pub(crate) use ::solidcore_brep2::topology::brep::p6::*;
pub(crate) use ::solidcore_brep3::topology::brep::p6::*;
pub(crate) use ::solidcore_brep5::topology::brep::p6::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ObjectKey;
use crate::geom::context::{MarkLock, MarkType, ALL_MARKS};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::intersect::point_class::PointClassification;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::Surface;
use crate::topology::brep::p1::SetRegionVoidType;
use crate::topology::brep::p2::{self as brep_p2, NotifyArg};
use crate::topology::brep::p5 as brep_p5;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{NotifyEnv, NotifyState};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p2::{self as eu2, StepOffOptions};
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::shell::{
    self, ShellMembers, ShellRayAttempt, ShellRayInput, ShellRayState, ShellType,
};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{self as tr, Entity, Marks};
use crate::topology::{
    Brep, BrepId, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse, FaceuseId, Loop,
    Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId, VertexId, Vertexuse,
    VertexuseId, VertexuseOwner,
};

/// Construct a face from ordered edge-use loops and isolated vertices
/// (`SmBrep::MakeFaceTopology`), returning the new face and the shell/region outputs.
/// `marks` holds the objects' mark values (the lock claims a new mark, as does the
/// region split); `env` names and notifies the new objects. A missing region or
/// surface fails before allocation (`SM_ERR_NULL_POINTER`).
///
/// # Errors
///
/// The native statuses of the construction (see [`make_face_topology_attempt`]);
/// [`SolidError::InvalidInput`] for loop counts past the input and links upstream
/// dereferences without a check; [`SolidError::Unported`] from the callees.
pub fn make_face_topology(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyEnv<'_>,
    surface: Option<Surface>,
    orientation: OrientType,
    options: &FaceTopologyOptions<'_>,
) -> Result<FaceTopology> {
    make_face_topology_with_state(
        k,
        brep,
        marks,
        &mut NotifyState::from_env(env),
        surface,
        orientation,
        options,
    )
}

/// [`make_face_topology`], retaining the native status and the outputs written before
/// it returns: upstream sets `rpNewFace` as soon as the face is allocated, and goes on
/// past a failed radial-sector recovery (returning `SM_ERR` with a complete face).
/// On error, allocated records remain in `brep`, as upstream retains its partial
/// edits; callers must not treat an error as an atomic rollback.
///
/// # Errors
///
/// Unported dependencies and Rust representation failures (as
/// [`make_face_topology`]); native statuses are in [`FaceTopologyAttempt::status`].
pub fn make_face_topology_attempt(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyEnv<'_>,
    surface: Option<Surface>,
    orientation: OrientType,
    options: &FaceTopologyOptions<'_>,
) -> Result<FaceTopologyAttempt> {
    make_face_topology_attempt_with_state(
        k,
        brep,
        marks,
        &mut NotifyState::from_env(env),
        surface,
        orientation,
        options,
    )
}

pub(crate) fn make_face_topology_with_state(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    state: &mut NotifyState<'_>,
    surface: Option<Surface>,
    orientation: OrientType,
    options: &FaceTopologyOptions<'_>,
) -> Result<FaceTopology> {
    let attempt = make_face_topology_attempt_with_state(
        k,
        brep,
        marks,
        state,
        surface,
        orientation,
        options,
    )?;
    attempt.status?;
    Ok(FaceTopology {
        face: deref(attempt.face)?,
        shell: attempt.shell,
        region: attempt.region,
    })
}

pub(crate) fn make_face_topology_attempt_with_state(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyState<'_>,
    surface: Option<Surface>,
    orientation: OrientType,
    options: &FaceTopologyOptions<'_>,
) -> Result<FaceTopologyAttempt> {
    let mut transfer = FaceSurfaceTransfer {
        owned: surface,
        installed_face: None,
        outside: None,
    };
    let attempt = make_face_topology_transfer_attempt_with_state(
        k,
        brep,
        marks,
        env,
        &mut transfer,
        orientation,
        options,
    );
    if let Err(error) = &attempt.status {
        if !error.is_failed_routine() {
            return Err(error.clone());
        }
    }
    Ok(attempt)
}

pub(crate) fn make_face_topology_transfer_attempt_with_state(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyState<'_>,
    transfer: &mut FaceSurfaceTransfer,
    orientation: OrientType,
    options: &FaceTopologyOptions<'_>,
) -> FaceTopologyAttempt {
    let mut attempt = FaceTopologyAttempt {
        status: Ok(()),
        face: None,
        shell: None,
        region: None,
    };
    let status = build_face(
        k,
        brep,
        marks,
        env,
        transfer,
        orientation,
        options,
        &mut attempt,
    );
    attempt.status = status;
    attempt
}

#[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one upstream routine
fn build_face(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyState<'_>,
    transfer: &mut FaceSurfaceTransfer,
    orientation: OrientType,
    options: &FaceTopologyOptions<'_>,
    out: &mut FaceTopologyAttempt,
) -> Result<()> {
    // Check for region default.
    let region = options.region.or_else(|| brep.infinite_region());

    // Check input
    let region = region.ok_or_else(|| {
        Failure::new(OP, TopologyFailure::NoInfiniteRegion)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
    })?;
    brep.region(region)?;
    if transfer.owned_surface().is_none() {
        // a transfer the caller made without a surface (`make_face_topology_attempt`'s
        // `None`) has no face either
        return Err(if transfer.installed_face().is_some() {
            broken_link(TRANSFER_INSTALLED)
        } else {
            SolidError::topology(OP, TopologyFailure::NoSurfaceGiven)
        });
    }

    // Get shell to contain new faceuses
    // If no Edgeuses given, create a new one.
    let shell = if let Some(&first) = options.edgeuses.first() {
        eu::shell(brep, first)?
    } else {
        let shell = brep.add_shell_record(Shell {
            shell_type: ShellType::Faceuse,
            ..Shell::default()
        })?;
        register(env, EntityRef::Shell(shell));
        // pRegion->PostInsert(pShell)
        brep.region_mut(region)?.shells.push(shell);
        brep.shell_mut(shell)?.region = Some(region);

        // This will also be the output shell.
        out.shell = Some(shell);
        Some(shell)
    };

    // Test orientation of the Edgeuses to see if everything is consistent
    // for every input edgeLoop
    let mut used = 0usize;
    for &count in options.edge_loops {
        // Upstream skips zero-sized loops after its release assertion.
        if count == 0 {
            continue;
        }
        let end = used
            .checked_add(count)
            .ok_or_else(|| SolidError::invalid_input(OP, "edge loop count overflow"))?;
        let loop_edges = options
            .edgeuses
            .get(used..end)
            .ok_or_else(|| SolidError::invalid_input(OP, "edge loop exceeds input edge uses"))?;
        let mut last = *deref(loop_edges.last())?;
        for &current in loop_edges {
            // Make sure that every edgeuse connects to the previous loop edgeuse
            // through a common vertex
            let mate = deref(eu::mate(brep, last)?)?;
            let current_vertex = deref(brep.edgeuse(current)?.vertexuse)?;
            let last_vertex = deref(brep.edgeuse(mate)?.vertexuse)?;
            // SE(INVALID_INPUT), not SER: inconsistent ordering only reports a
            // diagnostic upstream. Do not turn it into an early return here.
            let _connected =
                brep.vertexuse(current_vertex)?.vertex == brep.vertexuse(last_vertex)?.vertex;
            last = current;
        }
        used = end;
    }

    // Allocate new Face and Faceuses
    let shell = deref(shell)?;
    let face = brep.add_face_record(Face::new(shell))?;
    let fu1 = brep.add_faceuse_record(Faceuse::default())?;
    let fu2 = brep.add_faceuse_record(Faceuse::default())?;
    for entity in [
        EntityRef::Face(face),
        EntityRef::Faceuse(fu1),
        EntityRef::Faceuse(fu2),
    ] {
        register(env, entity);
    }

    // set outputs: the caller has access to the face in case of an error
    out.face = Some(face);

    // Connect face and faceuses
    brep.faceuse_mut(fu1)?.face = Some(face);
    brep.faceuse_mut(fu2)?.face = Some(face);
    brep.faceuse_mut(fu1)?.mate = Some(fu2);
    brep.faceuse_mut(fu2)?.mate = Some(fu1);

    // connect face to surface just temporarily to help with some radial sectoring
    // that will follow (the face is not on the face list yet).
    let face_ref = (env.key_of)(EntityRef::Face(face));
    let domain = transfer
        .owned_surface()
        .ok_or_else(|| broken_link(TRANSFER_INSTALLED))?
        .natural_uv_domain_with_nurb(k)?;
    transfer.install(brep, face)?;
    set_surface_owner(
        k,
        brep,
        env,
        face,
        Some(face_ref),
        options.surface_key,
        false,
    )?;
    brep.face_mut(face)?.uv_domain = domain;

    // Have to set the tolerance here, it might be used before we return. Default to
    // Brep tolerance (SM_OLDTOL_LINE: SetTolerance(GetTolerance()) = TRUE, TRUE).
    let tolerance = brep.tolerance();
    crate::topology::face::p3::set_tolerance(brep, face, tolerance, true, true)?;

    // pNewFU1 gets same orientation as the surface, pNewFU2 is opp to that.
    // The primary FU is the one with the same orientation as the surface.
    brep.faceuse_mut(fu1)?.orientation = orientation;
    if orientation == OrientType::Same {
        brep.face_mut(face)?.faceuse = Some(fu1); // FU1 is primary faceuse
        brep.faceuse_mut(fu2)?.orientation = OrientType::Opposite;
    } else {
        brep.face_mut(face)?.faceuse = Some(fu2); // FU2 is primary faceuse
        brep.faceuse_mut(fu2)?.orientation = OrientType::Same;
    }

    // Put face into brep's face list: `add_face_record` appended it, and no face has
    // been allocated since, so the list order is native.
    if brep.face_list().last() != Some(&face) {
        return Err(SolidError::invalid_input(
            OP,
            "new face is not last on the face list",
        ));
    }

    // Put faceuses into shell - modify existing Brep
    // Handle special case where shell goes from being wireEdge shell to face shell.
    {
        let record = brep.shell_mut(shell)?;
        if record.members != ShellMembers::Empty && record.shell_type != ShellType::Faceuse {
            record.members = ShellMembers::Empty;
            record.shell_type = ShellType::Faceuse;
        }
    }
    post_insert_faceuse(brep, shell, fu1)?;
    post_insert_faceuse(brep, shell, fu2)?;

    // construct and initialize a loop with loopuses for every input loop
    let total = options
        .edge_loops
        .len()
        .checked_add(options.loop_vertices.len())
        .ok_or_else(|| SolidError::invalid_input(OP, "loop count overflow"))?;
    let mut loopuses = NewLoopuses {
        upper: Vec::new(),
        lower: Vec::new(),
    };
    for ii in 0..total {
        // make new Loop and Loopuses
        let l = brep.add_loop_record(Loop {
            face,
            edges: Vec::new(),
            loopuse: None,
        })?;
        let lu1 = brep.add_loopuse_record(Loopuse::default())?;
        let lu2 = brep.add_loopuse_record(Loopuse::default())?;
        for entity in [
            EntityRef::Loop(l),
            EntityRef::Loopuse(lu1),
            EntityRef::Loopuse(lu2),
        ] {
            register(env, entity);
        }

        // add them to lists
        loopuses.upper.push(lu1);
        loopuses.lower.push(lu2);

        // Set faceuse, loopuse, and loops member
        let lu_orientation = if ii == 0 {
            OrientType::Same
        } else {
            OrientType::Opposite
        };
        brep.loop_mut(l)?.loopuse = Some(if orientation == OrientType::Same {
            lu1
        } else {
            lu2
        });
        // pNewFU1->PostInsert(pNewLU1); pNewFU2->PostInsert(pNewLU2)
        for (lu, mate, fu) in [(lu1, lu2, fu1), (lu2, lu1, fu2)] {
            *brep.loopuse_mut(lu)? = Loopuse {
                faceuse: Some(fu),
                loop_: Some(l),
                mate: Some(mate),
                start: LoopuseStart::Unknown,
                orientation: lu_orientation,
            };
            brep.faceuse_mut(fu)?.loopuses.push(lu);
        }
        brep.face_mut(face)?.loops.push(l);
    }

    // This is the point of no return. Any error past this point leaves the
    // partially connected topology; a radial-sector failure is noted and the
    // construction carries on.
    let mut return_stat: Result<()> = Ok(());

    // increment and lock an unlocked mark
    let mut lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
    let connected = connect_edge_loops(
        k,
        brep,
        marks,
        env,
        lock.mark_type(),
        ConnectInput {
            region,
            face,
            options,
            loopuses: &loopuses,
            surface_key: options.surface_key,
        },
        &mut return_stat,
    );
    lock.release(std::slice::from_mut(&mut k.context))?;
    let keep_shell = connected?;

    // Next
    //  - iterate over every input vertex
    //    - Build new vertexuses to connect newFace to the input vertices
    //    - remove every shell owned by a vertexuse moving all
    //      shell children to the 'keeper' shell.
    for (m, &v) in options.loop_vertices.iter().enumerate() {
        let vu1 = if crate::topology::vertex::is_shell_vertex(brep, v)? {
            // reuse the shell/vertex Vertexuse as the 1st new loopuse/vertex vertexuse
            let vu1 = deref(crate::topology::vertex::primary_vertexuse(brep, v)?)?;

            // remove the vertexuse from the shell and the shell from the vertexuse
            let VertexuseOwner::Shell(shell_vu) = brep.vertexuse(vu1)?.owner else {
                return Err(SolidError::invalid_input(
                    OP,
                    "shell vertex use without shell",
                ));
            };
            let shell_vu = deref(shell_vu)?;
            brep.shell_mut(shell_vu)?.members = ShellMembers::Empty;
            brep.vertexuse_mut(vu1)?.owner = VertexuseOwner::Shell(None);

            // remove the shell from the region (status ignored) and delete
            let shell_region = deref(eu::shell_region(brep, shell_vu)?)?;
            match shell::region_remove_shell(brep, shell_region, shell_vu) {
                // `SmOwningTopology::Remove`'s SM_ERR (not on the list) is ignored
                Ok(())
                | Err(SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. }) => {}
                Err(error) => return Err(error),
            }
            delete_shell(k, brep, env, shell_vu)?;
            vu1
        } else {
            // vertex is connected to some Edges (any combination of wires and edges):
            // make a new loopuse/vertex vertexuse
            let vu1 = brep.add_vertexuse_record(Vertexuse::default())?;
            register(env, EntityRef::Vertexuse(vu1));
            post_insert_vertexuse(brep, v, vu1)?;

            let vertex_shell = crate::topology::vertex::shell_in_region(brep, v, Some(region))?;

            // when Vertex shell does not match the keep shell - merge shells
            if let Some(vertex_shell) = vertex_shell.filter(|s| Some(*s) != keep_shell) {
                // upstream transfers to a NULL keeper (no edge loops) unchecked
                let keep = deref(keep_shell)?;
                shell::transfer_children(k, brep, vertex_shell, keep, None)?;

                // remove VertexShell from its Region->Shell list
                let reg = deref(eu::shell_region(brep, vertex_shell)?)?;
                region_remove(brep, reg, vertex_shell)?;

                // delete the shell
                delete_shell(k, brep, env, vertex_shell)?;
            }
            vu1
        };

        let vu2 = brep.add_vertexuse_record(Vertexuse::default())?;
        register(env, EntityRef::Vertexuse(vu2));
        post_insert_vertexuse(brep, v, vu2)?;
        let index = m
            .checked_add(options.edge_loops.len())
            .ok_or_else(|| SolidError::invalid_input(OP, "loop count overflow"))?;
        let lu1 = *deref(loopuses.upper.get(index))?;
        let lu2 = *deref(loopuses.lower.get(index))?;
        for (vu, lu) in [(vu1, lu1), (vu2, lu2)] {
            brep.vertexuse_mut(vu)?.owner = VertexuseOwner::Loopuse(Some(lu));
            brep.loopuse_mut(lu)?.start = LoopuseStart::Vertexuse(Some(vu));
        }
    }

    // when asked - Assign UVTrimCurves to NewFace->Edgeuses
    if options.calculate_trims {
        // create trim curves before TestClosureSplitRegion, because it might create
        // the trim curves anyway

        // clean up any given curves to use as NewFace->Edgeuse->UVTrimCurves
        if let Some(curves) = options.uv_curves {
            assign_uv_curves(k, brep, &loopuses.upper, curves)?;
        }

        // build and fix NewFace->Edgeuse->UVTrimCurves
        crate::topology::face::p3::create_uv_trim_curves(k, brep, face, true, None)?;
    }

    // Next - see if new Face splits the existing region - move shell children
    // appropriately
    if !options.edge_loops.is_empty() {
        // (not upstream) the face use its maker knows to lie outside the solid the face
        // closes, where it knows one: no ray tells the halves of a split apart
        let half = match transfer.outside() {
            Some(outside) if brep.faceuse(fu1)?.orientation == outside => InfiniteHalf::Of(fu1),
            Some(_) => InfiniteHalf::Of(fu2),
            None => InfiniteHalf::Searched,
        };
        let split = test_closure_split_region_attempt_with_state(k, brep, marks, env, half, fu2)?;
        out.shell = split.shell;
        out.region = split.region;
        split.status?;
    }

    // Notify of face construction operation (status ignored)
    let surface_type = deref(brep.face(face)?.surface.as_ref())?.type_code();
    let surface_ref = options.surface_key.map(|key| ObjectRef {
        type_code: surface_type,
        key,
    });
    env.with_env(k, |env| {
        ignore_status(brep_p2::notify(
            brep,
            env,
            None,
            NotifyOperation::AddToBrep,
            [
                Some(NotifyArg::Entity(EntityRef::Face(face))),
                Some(NotifyArg::Object(brep_p2::brep_ref(brep))),
                surface_ref.map(NotifyArg::Object),
            ],
        ))
    })?;

    return_stat
}

/// Split a region when the seed face use bounds a closed set of neighbors.
/// Returns `(new_shell, new_region)`. Already separated mates, lamina faces and
/// non-closed traversals succeed without creating either object. Closed sets move
/// to a new solid region/shell, both notified through `env`; with
/// `do_infinite_region_testing` a split infinite region is found again. Face uses
/// joined to the split only by a vertex, the old shell's wires and the old region's
/// other shells go to the side a ray fired at the inner shell finds; emptied shells
/// and regions are deleted (the outputs keep their ids, as upstream's pointers).
/// The caller's marks and kernel context persist across calls. Every acquired
/// mark lock is released on success and on error.
pub fn test_closure_split_region(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyEnv<'_>,
    do_infinite_region_testing: bool,
    start: FaceuseId,
) -> Result<(Option<ShellId>, Option<RegionId>)> {
    let attempt =
        test_closure_split_region_attempt(k, brep, marks, env, do_infinite_region_testing, start)?;
    attempt.status?;
    Ok((attempt.shell, attempt.region))
}

/// Test region closure, retaining native error status and partial output writes.
/// The outer result propagates unported dependencies and Rust representation
/// failures. Native `SmStatus` errors are in [`RegionSplitAttempt::status`], so
/// unchecked C++ callers can continue with the same partially written outputs.
pub fn test_closure_split_region_attempt(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyEnv<'_>,
    do_infinite_region_testing: bool,
    start: FaceuseId,
) -> Result<RegionSplitAttempt> {
    test_closure_split_region_attempt_telling(
        k,
        brep,
        marks,
        env,
        InfiniteHalf::testing(do_infinite_region_testing),
        start,
    )
}

/// [`test_closure_split_region_attempt`] for a caller that says how a split of the
/// infinite region tells its infinite half ([`InfiniteHalf`]).
pub(crate) fn test_closure_split_region_attempt_telling(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyEnv<'_>,
    infinite_half: InfiniteHalf,
    start: FaceuseId,
) -> Result<RegionSplitAttempt> {
    test_closure_split_region_attempt_with_state(
        k,
        brep,
        marks,
        &mut NotifyState::from_env(env),
        infinite_half,
        start,
    )
}

fn test_closure_split_region_attempt_with_state(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyState<'_>,
    infinite_half: InfiniteHalf,
    start: FaceuseId,
) -> Result<RegionSplitAttempt> {
    let mut attempt = RegionSplitAttempt {
        status: Ok(()),
        shell: None,
        region: None,
    };
    let status = split_region_into(k, brep, marks, env, infinite_half, start, &mut attempt);
    finish_split_attempt(attempt, status)
}

fn split_region_into(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyState<'_>,
    infinite_half: InfiniteHalf,
    start: FaceuseId,
    attempt: &mut RegionSplitAttempt,
) -> Result<()> {
    let seed = brep.faceuse(start)?;
    if let Some(mate) = seed.mate {
        if brep.faceuse(mate)?.shell != seed.shell {
            return Ok(());
        }
    }
    if tr::has_lamina_edge(brep, split_link(seed.face)?)? {
        return Ok(());
    }
    let mut lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
    let mut pieces = Vec::new();
    let result = split_closed(
        k,
        brep,
        marks,
        env,
        infinite_half,
        start,
        &lock,
        attempt,
        &mut pieces,
    );
    lock.release(std::slice::from_mut(&mut k.context))?;
    result?;
    split_vertex_joined_pieces(k, brep, marks, env, infinite_half, &pieces, 0)
}

/// (not upstream, #18851) The split hands each piece of the old shell joined to the rest
/// only at a vertex to one of the two shells as a whole, by a ray fire. A piece that is
/// both sides of a closed set of faces (the walls of a void that touches the rest at a
/// vertex, as a void touching a notch's wall along a line does) then has both sides in
/// one shell, the void's inside among the material's faces, and the void is lost. Each
/// such piece is split again, as the glue would have split it, had it been joined by
/// edges: the void becomes a region of its own, void where the region across its faces is
/// material (and material where that is void). A piece with a lamina edge, or whose
/// sides are already in different shells, is left as it is. `depth` bounds the nesting.
fn split_vertex_joined_pieces(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyState<'_>,
    infinite_half: InfiniteHalf,
    pieces: &[FaceuseId],
    depth: usize,
) -> Result<()> {
    const MAX_DEPTH: usize = 16;
    if depth >= MAX_DEPTH {
        return Ok(());
    }
    for &fu in pieces {
        let seed = brep.faceuse(fu)?;
        let Some(mate) = seed.mate else { continue };
        if seed.shell.is_none() || brep.faceuse(mate)?.shell != seed.shell {
            continue;
        }
        let mut attempt = RegionSplitAttempt {
            status: Ok(()),
            shell: None,
            region: None,
        };
        // (not upstream, #29713) which side the split starts from is the side the new
        // region gets: it has to be the one that encloses it. Decided before the mark lock
        // is taken, so a failure here leaves no mark claimed.
        let start = if tr::has_lamina_edge(brep, split_link(seed.face)?)? {
            None
        } else {
            Some(enclosing_side(k, brep, fu, mate)?)
        };
        let mut lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
        let mut nested = Vec::new();
        let result = if let Some(start) = start {
            split_closed(
                k,
                brep,
                marks,
                env,
                infinite_half,
                start,
                &lock,
                &mut attempt,
                &mut nested,
            )
        } else {
            Ok(())
        };
        lock.release(std::slice::from_mut(&mut k.context))?;
        // as the glue's own split, a native failure leaves the region unsplit
        if let Err(error) = result {
            if matches!(
                error,
                SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }
                    | SolidError::InvalidInput { .. }
                    | SolidError::PortInvariant { .. }
                    | SolidError::NotFound { .. }
            ) {
                return Err(error);
            }
            continue;
        }
        // The new region is across the piece's faces from the region it was split out of:
        // material where that is void, void where that is material.
        if let Some(region) = attempt.region {
            let mut across = None;
            for side in [fu, mate] {
                let shell = split_link(brep.faceuse(side)?.shell)?;
                let r = split_link(brep.shell(shell)?.region)?;
                if r != region {
                    across = Some(r);
                }
            }
            if let Some(across) = across {
                let is_void = i32::from(brep.region(across)?.is_void == 0);
                brep.region_mut(region)?.is_void = is_void;
            }
        }
        split_vertex_joined_pieces(k, brep, marks, env, infinite_half, &nested, depth + 1)?;
    }
    Ok(())
}

/// (not upstream, #29713) Of the two sides of a closed set of faces, given by a face use of
/// each, the one whose face uses look into the volume they close off. The region a split
/// makes is that volume and gets the face uses of the side it starts from; started from the
/// other side, the void would hold the material's face uses and the hollow would come out
/// inside out. `fu` where the rays cannot tell.
fn enclosing_side(
    k: &mut Kernel,
    brep: &mut Brep,
    fu: FaceuseId,
    mate: FaceuseId,
) -> Result<FaceuseId> {
    let mut side = vec![fu];
    eu::faceuse_collect_adjacent(k, brep, fu, &mut side, None)?;
    let encloses = native(tr::is_inner_shell(k, brep, &side))?.unwrap_or(true);
    Ok(if encloses { fu } else { mate })
}

#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
fn split_closed(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyState<'_>,
    infinite_half: InfiniteHalf,
    start: FaceuseId,
    lock: &MarkLock,
    attempt: &mut RegionSplitAttempt,
    pieces: &mut Vec<FaceuseId>,
) -> Result<()> {
    // Not upstream (WR-584, fork tangency-labs/smlib@69c5198): search from both sides
    // at once. Same answer; no walk across the whole shell, no marks (nothing below
    // reads the walk's marks: the replacement claims a new mark before it moves). A
    // missing radial the search meets fails here, before the new shell and region exist.
    if !tr::closure_traversal_from_both_sides(brep, start)? {
        return Ok(());
    }
    let new_shell = brep.add_shell_record(Shell {
        shell_type: ShellType::Faceuse,
        ..Shell::default()
    })?;
    let new_region = brep.add_region_record(Region {
        in_brep: true,
        shells: vec![new_shell],
        is_void: 0,
    })?;
    brep.shell_mut(new_shell)?.region = Some(new_region);
    // the new region's SmTopology members (default-constructed)
    let region_key = (env.key_of)(EntityRef::Region(new_region)).key;
    env.records.insert(region_key, Topology::default());

    let old_shell = split_link(brep.faceuse(start)?.shell)?;
    let old_region = split_link(brep.shell(old_shell)?.region)?;
    // Keep these native list queries in their upstream order; arena iteration
    // would include detached objects and change the traversal.
    let wires = shell::wire_edges(k, brep, old_shell)?;
    let faceuses = brep.shell(old_shell)?.get_faceuses()?;
    let shells = brep.region(old_region)?.shells.clone();
    let mut replaced = Vec::new();
    tr::faceuse_shell_replacement(k, brep, marks, start, new_shell, &mut replaced, lock)?;
    let mut other = Vec::new();
    tr::faceuse_traversal(
        k,
        brep,
        marks,
        split_link(brep.faceuse(start)?.mate)?,
        lock.mark_type(),
        Some(&mut other),
    )?;
    // Upstream publishes these pointers only after both traversals. They stay
    // available to unchecked callers when a later native operation fails.
    attempt.shell = Some(new_shell);
    attempt.region = Some(new_region);
    // notify this Brep and the OldRegion for attribute propagation (SmBrep.cpp:27954-5;
    // both statuses ignored)
    let this = Some(NotifyArg::Object(brep_p2::brep_ref(brep)));
    env.with_env(k, |env| {
        ignore_status(brep_p2::notify(
            brep,
            env,
            None,
            NotifyOperation::PreEdit,
            [this, None, None],
        ))
    })?;
    let region = |r| Some(NotifyArg::Entity(EntityRef::Region(r)));
    env.with_env(k, |env| {
        ignore_status(brep_p2::notify(
            brep,
            env,
            None,
            NotifyOperation::SplitInBrep,
            [region(old_region), region(old_region), region(new_region)],
        ))
    })?;

    // Build the rough B-rep bounding box and proven-owner query lazily: splits where the
    // infinite region is not searched and all other shells are bbox-culled fire no rays.
    let key_of = env.key_of;
    let keys = |object| brep_p2::caller_cache_key(key_of, object);
    let mut ray_ctx = LazySplitRayContext::new(&keys);

    // If the oldRegion was the infiniteRegion,
    // figure out which child is the new InfiniteRegion, if requested.
    if infinite_half != InfiniteHalf::Stays && Some(old_region) == brep.infinite_region() {
        // (not upstream) the half the caller's outside face use is in
        let known = match infinite_half {
            InfiniteHalf::Of(outside) => brep
                .faceuse(outside)
                .ok()
                .and_then(|faceuse| faceuse.shell)
                .and_then(|shell| brep.shell(shell).ok())
                .and_then(|shell| shell.region)
                .filter(|region| [old_region, new_region].contains(region)),
            _ => None,
        };
        if let Some(region) = known {
            // set as the search sets the half it finds
            crate::topology::brep::p1::reset_infinite_region(
                k,
                brep,
                Some(region),
                SetRegionVoidType::InfiniteRegionSwap,
            )?;
        } else {
            // Find and set the actual InfiniteRegion (using the lazily cached bbox).
            let brep_bbox = ray_ctx.bbox(k, brep)?;
            let query = ray_ctx.query(brep);
            brep_p5::find_and_set_infinite_region(
                k,
                brep,
                query,
                Some(new_shell),
                SetRegionVoidType::InfiniteRegionSwap,
                Some(&brep_bbox),
            )?;
            // Not upstream (solidcraft#37077): the ray is fired at the new shell alone and
            // answers with the region beside it. A shell inside the body (the overlap of two
            // pockets) has material beside it where the pockets' walls end on it, and that
            // region is neither half of the split. Every face merged after it then took the
            // material for the outside, and a separate piece of the body was lost in it. The
            // infinite region is one of the halves, so any other answer is asked again of the
            // whole B-rep, whose first hit is on its outside. Where that search fails, the first
            // answer stays.
            if !brep
                .infinite_region()
                .is_some_and(|region| [old_region, new_region].contains(&region))
            {
                match crate::topology::brep::p9::find_infinite_region(k, brep, query, None, None) {
                    Ok(Some(region)) => crate::topology::brep::p1::reset_infinite_region(
                        k,
                        brep,
                        Some(region),
                        SetRegionVoidType::InfiniteRegionSwap,
                    )?,
                    Err(e) if e.is_cancelled() => return Err(e),
                    Ok(None) | Err(_) => {}
                }
            }
        }
    }

    // new_shell holds `replaced` (connected to start through edge uses, marked);
    // old_shell holds `other` (connected to start's mate through edge uses, marked)
    // and any faceuses connected to start only through vertex uses (not marked).
    let mut replaced_all = replaced.clone();
    replaced_all.extend_from_slice(&other);
    let num_replaced = replaced_all.len();
    let mut shells_for_rays = None;

    // when faceuses or wires or nested shells remain to be distributed - find and
    // remember an InnerShell for upcoming ray casting
    if faceuses.len() != num_replaced || !wires.is_empty() || shells.len() > 1 {
        // Use IsInnerShell, don't always trust Infinite region. Its status is
        // ignored: a failure leaves UNSURE, which counts as inner.
        let new_is_inner = native(tr::is_inner_shell(k, brep, &replaced))?.unwrap_or(true);
        // For the raycasting to work we need to work with one InnerShell and the OtherShell
        shells_for_rays = Some(if new_is_inner {
            RayShells {
                inner: new_shell,
                other: old_shell,
            }
        } else {
            RayShells {
                inner: old_shell,
                other: new_shell,
            }
        });
    }
    let split = SplitShells {
        old_shell,
        old_region,
        new_shell,
        new_region,
    };

    // when faceuses remain to be distributed
    if faceuses.len() != num_replaced {
        let rays = split_link(shells_for_rays)?;
        distribute_faceuses(
            k,
            brep,
            marks,
            lock,
            &mut ray_ctx,
            &split,
            rays,
            &faceuses,
            &mut replaced_all,
            pieces,
        )?;
    }

    // Next, process all wire edges: classify by ray-firing again.
    if !wires.is_empty() {
        let rays = split_link(shells_for_rays)?;
        distribute_wires(k, brep, marks, lock, &mut ray_ctx, &split, rays, wires)?;
    }

    // Next do shell nesting: the other shells in the region of old_shell (wire and
    // vertex shells too).
    if shells.len() > 1 {
        let rays = split_link(shells_for_rays)?;
        nest_shells(k, brep, &mut ray_ctx, &split, rays, &shells)?;
    }

    // Not upstream (WR-18287): the inner shell's region lies inside the split's closed
    // boundary, so the inner shell encloses that region's other shells and comes first
    // (`SmBrep::AssertValid` test 12). Upstream leaves the old region's list as it was, where
    // a shell that stayed in the region, such as a void's, can come first.
    if let Some(rays) = shells_for_rays {
        let region = split_link(brep.shell(rays.inner)?.region)?;
        put_shell_first(brep, region, rays.inner)?;
        // Not upstream (WR-24294): the split of a bounded region.
        let other_region = split_link(brep.shell(rays.other)?.region)?;
        if Some(other_region) != brep.infinite_region() {
            nest_bounded_split(k, brep, rays, region, other_region)?;
        }
    }

    remove_empty_split_objects(k, brep, env, old_shell, new_shell)
}

/// Not upstream (WR-24294): the order and the flags of the two halves of a split whose
/// other half, `other_region`, is bounded: the split closed a boundary inside material
/// or inside a void that is not the infinite region (a fillet on the edges of a cavity
/// is stitched in the cavity's region, which the material joined when the fillet's trim
/// opened the cavity's shell). The other shell lies outside the boundary, a hole in its
/// region, so the shell enclosing that region is one the nesting moved there: it comes
/// first, as the inner shell does in its own region (`SmBrep::AssertValid` test 12).
/// Upstream makes the new half solid and leaves the old half's flag, which is right for
/// one half only by chance; it fixes the flags only for a split of the infinite region
/// (`FindAndSetInfiniteRegion`). Here the halves alternate as a nested solid's regions
/// do (`set_region_is_void_flags_for_nested_solids`, applied to the two halves alone,
/// as other regions keep their flags): the other half takes the flag opposite to the
/// region beyond its enclosing shell, the inner half the opposite of the other's. When
/// no closed shell of the other region is found to enclose it (a failed or unsure
/// test), the halves stay as upstream leaves them.
fn nest_bounded_split(
    k: &mut Kernel,
    brep: &mut Brep,
    rays: RayShells,
    inner_region: RegionId,
    other_region: RegionId,
) -> Result<()> {
    let mut enclosing = None;
    for shell in brep.region(other_region)?.shells.clone() {
        if shell == rays.other
            || !brep.shell(shell)?.is_faceuse_shell()
            || !brep.shell(shell)?.is_closed(brep, shell)?
        {
            continue;
        }
        let faceuses = brep.shell(shell)?.get_faceuses()?;
        if native(tr::is_inner_shell(k, brep, &faceuses))? == Some(true) {
            enclosing = Some(shell);
            break;
        }
    }
    let Some(enclosing) = enclosing else {
        return Ok(());
    };
    put_shell_first(brep, other_region, enclosing)?;
    let mut beyond = None;
    for mated in brep.shell(enclosing)?.mated_shells(k, brep)? {
        let region = split_link(brep.shell(mated)?.region)?;
        if beyond.is_some_and(|seen| seen != region) {
            // the enclosing shell borders more than one region: no single flag beyond it
            return Ok(());
        }
        beyond = Some(region);
    }
    let Some(beyond) = beyond else {
        return Ok(());
    };
    // `!IsVoid()` on the raw flag, as the nested-solid flags: an UNSURE region beyond
    // counts as void, and the other half as solid
    let other_is_void = i32::from(brep.region(beyond)?.is_void() == 0);
    brep.region_mut(other_region)?.set_is_void(other_is_void);
    brep.region_mut(inner_region)?
        .set_is_void(i32::from(other_is_void == 0));
    Ok(())
}

// Lazily initialized rough bounding box and proven-owner query for a closed-shell split.
// Splits that neither search for the infinite region nor fire rays avoid both full-B-rep scans.
struct LazySplitRayContext<'a> {
    keys: &'a dyn Fn(CacheObject) -> ObjectRef,
    bbox: Option<crate::geom::extent3d::Extent3d>,
    query: Option<qbrep::BrepQuery<'a>>,
}

impl<'a> LazySplitRayContext<'a> {
    fn new(keys: &'a dyn Fn(CacheObject) -> ObjectRef) -> Self {
        Self {
            keys,
            bbox: None,
            query: None,
        }
    }

    fn bbox(&mut self, k: &Kernel, brep: &mut Brep) -> Result<crate::geom::extent3d::Extent3d> {
        if let Some(bbox) = self.bbox {
            return Ok(bbox);
        }
        let bbox = qbrep::calculate_bounding_box(
            k,
            &mut *brep,
            BoundingBoxOptions {
                approx: true,
                tight: false,
                expand_by_zone_tol_3d: true,
            },
        )?;
        self.bbox = Some(bbox);
        Ok(bbox)
    }

    fn query(&mut self, brep: &Brep) -> &qbrep::BrepQuery<'a> {
        let keys = self.keys;
        self.query.get_or_insert_with(|| {
            qbrep::BrepQuery::with_proven_owners(
                qbrep::BrepIdentity {
                    brep_id: BrepId::from_index(0),
                    keys,
                    owner_of: &qbrep::no_owner,
                },
                brep,
            )
        })
    }

    fn query_and_radius(
        &mut self,
        k: &Kernel,
        brep: &mut Brep,
    ) -> Result<(&qbrep::BrepQuery<'a>, f64)> {
        let radius = self.bbox(k, brep)?.sphere_bound().radius;
        let query = self.query(brep);
        Ok((query, radius))
    }
}

// `pInnerShell->RayFire(pnt, vec, tol, rpRegion, sPointClass, &dBrepRadius)` under
// `SmTemporaryChangeValue<SmBoolean> sChange(m_bEditingEnabled, FALSE)`, reusing the
// prepared boundary faces across repeated rays. Distribution changes shell membership
// without changing these boundary faces.
fn fire_at_inner_target(
    k: &mut Kernel,
    brep: &mut Brep,
    query: &qbrep::BrepQuery<'_>,
    brep_radius: f64,
    target: &mut shell::ShellRayTarget,
    input: (Point3, Vec3, f64),
    state: ShellRayState<CacheObject>,
) -> ShellRayAttempt<CacheObject> {
    let (start, direction, zone_tolerance) = input;
    let editing = brep.editing_enabled();
    brep.set_editing_enabled(false);
    let attempt = target.ray_fire(
        k,
        brep,
        query,
        ShellRayInput {
            start,
            direction,
            zone_tolerance,
            sphere_bound: Some(brep_radius),
            state,
        },
    );
    brep.set_editing_enabled(editing);
    attempt
}

// Distribute the old shell's faceuses joined to the split only by a vertex. Classify
// against the boundary that closed this split, before adding any of these pieces:
// adding one side of a cavity makes that face a boundary of the destination shell,
// but it must not change the containment query for the cavity's other side.
#[allow(clippy::too_many_arguments)]
fn distribute_faceuses(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    lock: &MarkLock,
    ray_ctx: &mut LazySplitRayContext<'_>,
    split: &SplitShells,
    rays: RayShells,
    faceuses: &[FaceuseId],
    replaced_all: &mut Vec<FaceuseId>,
    pieces: &mut Vec<FaceuseId>,
) -> Result<()> {
    let mark = lock.mark_type();
    let mut more_replaced = Vec::new();
    let mut target = shell::ShellRayTarget::new(k, brep, BrepId::from_index(0), rays.inner)?;
    // for every unmarked oldShell original faceuse - ray cast to find containing shell
    let mut ii = 0;
    while let Some(&fu) = faceuses.get(ii) {
        // skip marked faceuses
        if marks.is_marked(k, Entity::Faceuse(fu), mark) {
            ii += 1;
            continue;
        }
        // arrive here when a Faceuse was found that is not yet distributed.
        // It will be a faceuse connected to start through a vertexuse not an edgeuse.
        let edgeuses = eu::faceuse_edgeuses(brep, fu, false, None)?;
        // get first edgeuse and its edge
        let Some(&first_eu) = edgeuses.first() else {
            return Err(SolidError::topology(OP, TopologyFailure::FaceWithoutEdges));
        };
        let edge = split_link(brep.edgeuse(first_eu)?.edge)?;
        let edge_zone_tol = edge_zone_tol_3d(brep, edge)?;

        // classification point locals
        let mut step_dist = 20.0 * edge_zone_tol;
        // the last native failure of a step or a ray fire, the cause if no point is placed
        let mut last_failure = None;
        let ray = Vec3::new(1.0, 0.0, 0.0);
        let mut state = ShellRayState {
            region: None,
            classification: PointClassification::<CacheObject>::new(edge_zone_tol),
        };

        // find a point to classify somewhere on the current face, for 100 iterations
        // with increasing stepOff distances, until the 1st successful rayfire (usually
        // the 1st iteration) or until we step off a sliver surface (error)
        for jj in 0..100 {
            let mut last_try = false;
            // pick a point on the Face (close to the edge)
            let parameter = brep.edge(edge)?.interval.evaluate(0.4567);
            let stepped = native_keeping(
                eu2::evaluate_binormal_step_off(
                    k,
                    brep,
                    first_eu,
                    parameter,
                    step_dist,
                    &StepOffOptions::default(),
                ),
                &mut last_failure,
            )?;
            let point = if let Some(eval) = stepped {
                eval.point
            } else {
                // stepped off the surface (or it failed to evaluate): if not the 1st
                // iteration cascade the error, else give classification one try at a
                // zero stepOffDistance point
                if jj > 0 {
                    return Err(no_classifiable_point(last_failure));
                }
                last_try = true;
                eu3::evaluate_binormal(
                    k,
                    brep,
                    first_eu,
                    parameter,
                    false,
                    &eu3::BinormalOptions::default(),
                )?
                .point
            };

            // fire a ray from faceuse to the shell known to be an InnerShell
            let (query, brep_radius) = ray_ctx.query_and_radius(k, brep)?;
            let attempt = fire_at_inner_target(
                k,
                brep,
                query,
                brep_radius,
                &mut target,
                (point, ray, edge_zone_tol),
                state,
            );
            state = attempt.state;
            if native_keeping(attempt.status, &mut last_failure)?.is_none() {
                // binormal stepoff failed (maybe a sliver surface) and classification
                // of the point projected from the edge failed: cascade the error
                if last_try {
                    return Err(no_classifiable_point(last_failure));
                }
                // else increase binormal step off distance and try again
                step_dist *= 2.0;
                continue;
            }
            break;
        }

        // The faceuse either classifies to the InnerShell or is in the OtherShell
        let move_shell = split.move_shell(rays, state.region);

        // mark and move faceuse and all faceuses connected to it through edgeuses to
        // the MoveShell
        tr::faceuse_shell_replacement(k, brep, marks, fu, move_shell, &mut more_replaced, lock)?;
        // (not upstream, #18851) the piece, for `split_vertex_joined_pieces`
        pieces.push(fu);
        // add MoreReplacedFaceuses to the list of distributed faceuses
        replaced_all.extend_from_slice(&more_replaced);

        // The replacement advances the mark. Restore it for every distributed use,
        // then continue at the next original list position: a traversal's size does
        // not identify its last position in that list.
        for &replaced in replaced_all.iter() {
            marks.mark(k, Entity::Faceuse(replaced), mark);
        }
        ii += 1;
    }
    Ok(())
}

// Distribute the old shell's wires: a ray fired from a point on each connected set of
// wires at the inner shell finds its shell.
#[allow(clippy::too_many_arguments)]
fn distribute_wires(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    lock: &MarkLock,
    ray_ctx: &mut LazySplitRayContext<'_>,
    split: &SplitShells,
    rays: RayShells,
    wires: Vec<EdgeId>,
) -> Result<()> {
    let mark = lock.mark_type();
    let mut wire_list: Vec<Option<EdgeId>> = wires.into_iter().map(Some).collect();
    // get the 1st oldShell->Wire
    let mut wire = wire_list.first().copied().flatten();
    let wire_zone_tol = edge_zone_tol_3d(brep, split_link(wire)?)?;
    let mut connected = Vec::new();

    let mut target = shell::ShellRayTarget::new(k, brep, BrepId::from_index(0), rays.inner)?;
    // wires remain to classify and place
    while let Some(current) = wire {
        // increment Mark value
        lock.new_mark(std::slice::from_mut(&mut k.context))?;
        // mark and get all wire edges connected to the wire through edge-vertex
        // connections
        tr::collect_wire_edges(k, brep, marks, Some(current), mark, &mut connected, None)?;

        // a point on the wire to classify against the Inner shell
        let primary = split_link(eu::primary_edgeuse(brep, current)?)?;
        let point = eu3::normalized_evaluate(k, brep, primary, 0.4567, false, false, true)?.point;

        // Classify the point relative to InnerShell with RayFire
        let state = ShellRayState {
            region: None,
            classification: PointClassification::<CacheObject>::new(wire_zone_tol),
        };
        let (query, brep_radius) = ray_ctx.query_and_radius(k, brep)?;
        let attempt = fire_at_inner_target(
            k,
            brep,
            query,
            brep_radius,
            &mut target,
            (point, Vec3::new(1.0, 0.0, 0.0), wire_zone_tol),
            state,
        );
        attempt.status?;
        // the point's region decides, not its classification (which may be a face,
        // an edge, ...)
        let move_shell = split.move_shell(rays, attempt.state.region);

        // for every connected wire: assign the shell to its edgeuses
        for &moved in &connected {
            let eu1 = split_link(eu::primary_edgeuse(brep, moved)?)?;
            let eu2 = split_link(eu::mate(brep, eu1)?)?;
            brep.edgeuse_mut(eu1)?.owner = EdgeuseOwner::Shell(Some(move_shell));
            brep.edgeuse_mut(eu2)?.owner = EdgeuseOwner::Shell(Some(move_shell));
        }

        // remove all edges traversed from the wire edge list; the next wire is any
        // remaining one, or none when no wires are left
        wire = None;
        for slot in &mut wire_list {
            let Some(edge) = *slot else {
                continue;
            };
            if marks.is_marked(k, Entity::Edge(edge), mark) {
                *slot = None;
            } else {
                wire = Some(edge);
            }
        }
    }
    Ok(())
}

// Shell nesting: each other shell of the old region moves to the region a ray fired
// from a point on it at the inner shell finds.
fn nest_shells(
    k: &mut Kernel,
    brep: &mut Brep,
    ray_ctx: &mut LazySplitRayContext<'_>,
    split: &SplitShells,
    rays: RayShells,
    shells: &[ShellId],
) -> Result<()> {
    // Keep track of whether we move any shells around.
    let mut moved_shell = false;
    // Built lazily after the first non-skipped `shell_point` succeeds (preserving error
    // ordering) so single-other-shell splits also benefit from `may_contain` bbox culling.
    let mut target: Option<shell::ShellRayTarget> = None;
    let brep_zone_tol = brep.tolerance();
    let ray = Vec3::new(1.0, 1.0, 1.0);
    // (a unit diagonal: Unitize cannot fail; its status is not checked)
    let ray = ray.unitize().unwrap_or(ray);
    for &shell_id in shells {
        // skip oldShell (and newShell should not be on the list)
        if shell_id == split.old_shell || shell_id == split.new_shell {
            continue;
        }
        let point = shell_point(k, brep, shell_id)?;
        let target = match target.as_mut() {
            Some(t) => t,
            None => target.insert(shell::ShellRayTarget::new(
                k,
                brep,
                BrepId::from_index(0),
                rays.inner,
            )?),
        };

        // Classify the point against InnerShell.
        // A point strictly outside the closed inner shell's bounding box lies in the outer
        // (`rays.other`) region; skip building `Shape`, `ProvenBrepIdentity` and firing a
        // ray when it is culled.
        k.check_cancelled(OP)?;
        let cull_margin = nest_cull_margin(point, brep_zone_tol);
        let found = if target.may_contain(point, cull_margin) {
            let (query, brep_radius) = ray_ctx.query_and_radius(k, brep)?;
            let hit = fire_nest_ray(ray, brep_zone_tol, |dir, state| {
                fire_at_inner_target(
                    k,
                    brep,
                    query,
                    brep_radius,
                    target,
                    (point, dir, brep_zone_tol),
                    state,
                )
            })?;

            // Default to OtherShell: if the ray-fire didn't hit anything, the shell is in
            // the OtherShell region.
            match hit {
                Some(region) => region,
                None => split_link(brep.shell(rays.other)?.region)?,
            }
        } else {
            split_link(brep.shell(rays.other)?.region)?
        };
        // Not upstream (tangency-labs/solidcore#3432): the shell lay in the region being
        // split, so it goes to one of its two halves. A ray that meets the inner shell from
        // inside reports the inner shell's region; any other answer means the point is
        // outside it, in the other half. Taking the reported region as it is moved a shell
        // into a third region when the ray crossed that region and met an inner-shell face
        // shared with it (a box merged flush onto another), making a solid lump a void.
        let inner_region = split_link(brep.shell(rays.inner)?.region)?;
        let found = if found == inner_region {
            found
        } else {
            split_link(brep.shell(rays.other)?.region)?
        };
        let old = split_link(brep.shell(shell_id)?.region)?;
        // skip the move when they are the same: it might break 'the region's 1st
        // shell is the outer shell' rule
        if old != found {
            native(region_remove(brep, old, shell_id))?;
            shell::region_post_insert_shell(brep, found, shell_id)?;
            moved_shell = true;
        }
    }

    // If we moved any shells around, make sure that the first shell is an outside
    // Faceuse shell (needed for every region but the infinite one, which is not
    // known for sure yet).
    if moved_shell {
        native(shell::order_region_shells(k, brep, split.old_region))?;
    }
    Ok(())
}

/// Not upstream (WR-442, tangency-labs/solidcore#478): makes a closed solid lying
/// inside another one that solid's cavity, for builders that make every closed shell
/// its own solid (the full-turn rotational sweep). A candidate is a solid region with
/// one shell whose mated shell is in the infinite region; a ray from a point of one
/// candidate's outside shell, fired at another candidate's inside shell (as
/// `nest_shells` fires), tells whether it lies inside. A candidate inside exactly one
/// other, itself inside none, has its outside shell moved into that solid's region,
/// its own region marked void and its faces swapped to point into the cavity.
/// Deeper nesting is left as built. A B-rep whose infinite region holds one shell, more
/// than two regions and only closed face-use shells gets its void flags from the nesting
/// instead (WR-529, [`super::p1::set_region_is_void_flags_for_nested_solids`]).
pub fn nest_closed_shells_as_cavities(
    k: &mut Kernel,
    brep: &mut Brep,
    env: &mut NotifyEnv<'_>,
) -> Result<()> {
    let Some(infinite) = brep.infinite_region() else {
        return Ok(());
    };
    // Not upstream (WR-529; the fork's tangency-labs/smlib@38b4212): the stitch may have
    // nested the shells itself (a hole in the profile: the ring it turns into lies inside
    // the ring around it, in that ring's region) and left the region inside the inner shell
    // material. Where every shell is closed the regions alternate material and void from
    // the infinite region in.
    if brep.region(infinite)?.shells.len() < 2 {
        if super::p1::regions(brep, None)?.len() <= 2 || !every_shell_closed(brep)? {
            return Ok(());
        }
        return super::p1::set_region_is_void_flags_for_nested_solids(k, brep);
    }
    // (solid region, its shell, the mated shell in the infinite region)
    let mut solids: Vec<(RegionId, ShellId, ShellId)> = Vec::new();
    for region in super::p1::regions(brep, None)? {
        if region == infinite {
            continue;
        }
        let [inner] = brep.region(region)?.shells.as_slice() else {
            continue;
        };
        let inner = *inner;
        let mated = brep.shell(inner)?.mated_shells(k, brep)?;
        let [outer] = mated.as_slice() else {
            continue;
        };
        if brep.shell(*outer)?.region == Some(infinite) {
            solids.push((region, inner, *outer));
        }
    }
    if solids.len() < 2 {
        return Ok(());
    }

    // containers[i]: the candidates candidate i lies inside
    let mut containers: Vec<Vec<usize>> = Vec::new();
    {
        let brep_bbox = qbrep::calculate_bounding_box(
            k,
            &mut *brep,
            BoundingBoxOptions {
                approx: true,
                tight: false,
                expand_by_zone_tol_3d: true,
            },
        )?;
        let brep_radius = brep_bbox.sphere_bound().radius;
        let key_of = env.key_of;
        let keys = |object| brep_p2::caller_cache_key(key_of, object);
        let query = qbrep::BrepQuery::with_proven_owners(
            qbrep::BrepIdentity {
                brep_id: BrepId::from_index(0),
                keys: &keys,
                owner_of: &qbrep::no_owner,
            },
            brep,
        );
        let brep_zone_tol = brep.tolerance();
        let ray = Vec3::new(1.0, 1.0, 1.0);
        let ray = ray.unitize().unwrap_or(ray);
        let mut targets: Vec<shell::ShellRayTarget> = Vec::new();
        for &(_, inner, _) in &solids {
            targets.push(shell::ShellRayTarget::new(
                k,
                brep,
                query.identity().brep_id,
                inner,
            )?);
        }
        for (i, &(_, _, outer)) in solids.iter().enumerate() {
            let point = shell_point(k, brep, outer)?;
            let cull_margin = nest_cull_margin(point, brep_zone_tol);
            let mut inside = Vec::new();
            for (j, &(region, _, _)) in solids.iter().enumerate() {
                if i == j {
                    continue;
                }
                let Some(target) = targets.get_mut(j) else {
                    continue;
                };
                if !target.may_contain(point, cull_margin) {
                    continue;
                }
                let hit = fire_nest_ray(ray, brep_zone_tol, |dir, state| {
                    let editing = brep.editing_enabled();
                    brep.set_editing_enabled(false);
                    let attempt = target.ray_fire(
                        k,
                        brep,
                        &query,
                        ShellRayInput {
                            start: point,
                            direction: dir,
                            zone_tolerance: brep_zone_tol,
                            sphere_bound: Some(brep_radius),
                            state,
                        },
                    );
                    brep.set_editing_enabled(editing);
                    attempt
                })?;
                if hit == Some(region) {
                    inside.push(j);
                }
            }
            containers.push(inside);
        }
    }

    let moves: Vec<(usize, usize)> = containers
        .iter()
        .enumerate()
        .filter_map(|(i, found)| match found.as_slice() {
            [j] if containers.get(*j).is_some_and(Vec::is_empty) => Some((i, *j)),
            _ => None,
        })
        .collect();
    for (i, j) in moves {
        let (Some(&(cavity, inner, outer)), Some(&(solid, _, _))) = (solids.get(i), solids.get(j))
        else {
            continue;
        };
        region_remove(brep, infinite, outer)?;
        shell::region_post_insert_shell(brep, solid, outer)?;
        shell::order_region_shells(k, brep, solid)?;
        // SmRegion::SetIsVoid(TRUE)
        brep.region_mut(cavity)?.set_is_void(1);
        // the cavity's faces now point into the solid: swap them
        for face in super::p1::faces(brep, None)? {
            let up = crate::topology::face::p2::upward_faceuse(brep, face)?
                .ok_or_else(|| broken_link(FACE_NO_UP_FU))?;
            let mate = eu::faceuse_mate(brep, up)?.ok_or_else(|| broken_link(FU_NO_MATE))?;
            if eu::faceuse_shell(brep, up)? == Some(inner)
                || eu::faceuse_shell(brep, mate)? == Some(inner)
            {
                crate::topology::face::p1::swap_uv_with_notifications(k, brep, face, env)?;
            }
        }
    }
    Ok(())
}
