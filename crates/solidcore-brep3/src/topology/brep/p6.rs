// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::topology::brep::p6::*;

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

/// A defect ([`TopologyFailure::Defect`]) with the status `SM_ERR` of the `SER` it
/// replaces.
fn defect(why: &'static str) -> SolidError {
    SolidError::topology(OP, TopologyFailure::Defect { why })
}

/// Why the wire edge just made has no vertex at an end.
pub const NEW_EDGE_NO_VERTEX: &str = "the wire edge just made has no vertex at an end, though \
                                  `create_wire_edge_from_curve` makes it with both";
/// Why an edge of the source B-rep has no vertex at an end.
pub const EDGE_NO_VERTEX: &str = "an edge has no vertex at an end, though the kernel makes every \
                              edge with its two edge uses and their vertex uses";
/// Why a face has no upward face use.
pub const FACE_NO_UP_FU: &str =
    "the face has no upward face use, though the kernel makes every face with its two face uses";
/// Why a face use has no mate.
pub const FU_NO_MATE: &str = "a face use has no mate, though the kernel makes face uses in mated pairs";

/// The edge's trimmed B-spline copy, or [`TopologyFailure::NoTrimmedBSpline`] with the
/// status `SM_ERR_NULL_POINTER` of the `NER` it replaces.
pub fn trimmed_bspline(k: &Kernel, source: &Brep, edge: EdgeId) -> Result<Curve> {
    crate::topology::edge::create_trimmed_nurbs_curve(k, source, edge)?.ok_or_else(|| {
        Failure::new(OP, TopologyFailure::NoTrimmedBSpline)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
    })
}

// The split's bare pointer dereferences have no native error status to ignore.
// Refuse missing arena links as representation errors, not synthetic SmStatus.
pub fn split_link<T>(value: Option<T>) -> Result<T> {
    value.ok_or_else(|| SolidError::invalid_input(OP, "unlinked topology in region split"))
}

/// Topology created by `MakeFaceTopology` when construction succeeds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaceTopology {
    /// Newly created face (`rpNewFace`).
    pub face: FaceId,
    /// `rpNewShell`: the shell created for an edgeless face, or the shell split off
    /// by `TestClosureSplitRegion`.
    pub shell: Option<ShellId>,
    /// `rpNewRegion`: new region when the face splits an existing region.
    pub region: Option<RegionId>,
}

/// Native status and outputs written by `MakeFaceTopology` before it returns.
#[derive(Debug)]
pub struct FaceTopologyAttempt {
    /// The native `SmStatus`, represented as success or an error (a topology failure
    /// with status `SM_ERR` after a radial-sector recovery failure, which still completes the face).
    pub status: Result<()>,
    /// `rpNewFace` once the face is allocated, even on error.
    pub face: Option<FaceId>,
    /// `rpNewShell` as last written, even on error.
    pub shell: Option<ShellId>,
    /// `rpNewRegion` as last written, even on error.
    pub region: Option<RegionId>,
}

/// Input loops, isolated vertices, and the upstream face-construction flags.
#[derive(Debug, Clone, Default)]
pub struct FaceTopologyOptions<'a> {
    /// Explicit target region; `None` selects the B-rep's infinite region.
    pub region: Option<RegionId>,
    /// Number of input edge uses in each loop, outer loop first.
    pub edge_loops: &'a [usize],
    /// Concatenated, ordered edge uses, one closed sequence per loop.
    pub edgeuses: &'a [EdgeuseId],
    /// Isolated loop vertices.
    pub loop_vertices: &'a [VertexId],
    /// Verify radial sectors; upstream default is false.
    pub verify_radial_sectors: bool,
    /// Calculate UV trims; upstream default is false.
    pub calculate_trims: bool,
    /// Optional UV curves (including null entries) for the trim stage. They are
    /// copied: upstream edits the caller's curves in place and hands accepted ones
    /// to the edge uses.
    pub uv_curves: Option<&'a [Option<crate::nurbs::b_spline_curve::BSplineCurve>]>,
    /// The identity the surface is notified under (`SM_NO_CHANGE_OWNER` when it gets
    /// or loses the new face as owner, and the `SM_NO_GET_SURFACE` argument of the
    /// final `SM_NO_ADD_TO_BREP`). `None` for a caller whose surfaces have no
    /// identity: the owner changes are then not notified and the final notification
    /// has no surface argument.
    pub surface_key: Option<ObjectKey>,
}

// A pointer upstream dereferences without a check: a missing link is a Rust
// representation error, never a native status.
pub fn deref<T>(value: Option<T>) -> Result<T> {
    value.ok_or_else(|| SolidError::invalid_input(OP, "unlinked topology in face construction"))
}

// `new (this) Sm*()`: every new topology object has its `SmTopology` part.
pub fn register(env: &mut NotifyState<'_>, entity: EntityRef) {
    env.records.or_default((env.key_of)(entity).key);
}

// `pSurface->SetOwner(pNewOwner)` on the new face's surface, with the
// `SM_NO_CHANGE_OWNER` notification `SmSurface::SetOwner` sends when the new owner
// is NULL or a face and differs from the current one. `face_listed` is whether the
// face is on the B-rep's face list yet (`SM_NO_GET_BREP(pNewF)`).
pub fn set_surface_owner(
    k: &mut Kernel,
    brep: &mut Brep,
    env: &mut NotifyState<'_>,
    face: FaceId,
    owner: Option<ObjectRef>,
    surface_key: Option<ObjectKey>,
    face_listed: bool,
) -> Result<()> {
    let surface = brep
        .face(face)?
        .surface
        .as_ref()
        .ok_or_else(|| SolidError::invalid_input(OP, "face without surface"))?;
    let old = surface.owner();
    if let Some(key) = surface_key.filter(|_| owner != old) {
        let this = ObjectRef {
            type_code: surface.type_code(),
            key,
        };
        let data2 = owner.and_then(|_| face_listed.then(|| brep_p2::brep_ref(brep)));
        crate::geom::a_object::notify(
            env.attributes,
            Some(&mut k.context),
            NotifyOperation::ChangeOwner,
            this,
            owner,
            data2,
            old,
        )?;
    }
    if let Some(surface) = brep.face_mut(face)?.surface.as_mut() {
        surface.set_owner(owner);
    }
    brep.set_geometry_owner_key(EntityRef::Face(face), owner);
    // the surface reads the face's tolerance through GetFace() once it is owned again
    brep.sync_face_surface_tolerance(face)
}

// `delete pShell` of an emptied shell: `~SmShell` notifies `SM_NO_DESTRUCTION`
// (already off its region's list), then its record leaves the arena.
pub fn delete_shell(
    k: &mut Kernel,
    brep: &mut Brep,
    env: &mut NotifyState<'_>,
    shell: ShellId,
) -> Result<()> {
    let this = (env.key_of)(EntityRef::Shell(shell));
    env.with_env(k, |env| {
        ignore_status(crate::topology::topology::notify(
            env.records,
            env.attributes,
            env.context.as_deref_mut(),
            NotifyOperation::Destruction,
            this,
            Some(this),
            None,
            None,
        ))
    })?;
    brep.remove_shell_record(shell)?;
    Ok(())
}

// `SER(pRegion->Remove(pShell))`: `SmOwningTopology::Remove`'s SM_ERR (the shell is
// not on the region's list, `InvalidInput` in the shell port) is the native status.
pub fn region_remove(brep: &mut Brep, region: RegionId, shell: ShellId) -> Result<()> {
    shell::region_remove_shell(brep, region, shell).map_err(|error| match error {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the shell names this region but is not on its list, though a \
                      region's list holds every shell that names it",
            },
        )
        .caused_by(error)
        .into_error(),
        other => other,
    })
}

// `pV->PostInsert(pVU)`.
pub fn post_insert_vertexuse(brep: &mut Brep, vertex: VertexId, vu: VertexuseId) -> Result<()> {
    brep.vertex_mut(vertex)?.vertexuses.push(vu);
    brep.vertexuse_mut(vu)?.vertex = Some(vertex);
    Ok(())
}

// `pShell->PostInsert(pFU)`: the face use joins the tail of the shell's face-use list.
pub fn post_insert_faceuse(brep: &mut Brep, shell: ShellId, fu: FaceuseId) -> Result<()> {
    shell::post_insert_faceuse(brep, shell, fu)?;
    if let Some(face) = brep.faceuse(fu)?.face {
        let record = brep.shell_mut(shell)?;
        if !record.faces.contains(&face) {
            record.faces.push(face);
        }
    }
    Ok(())
}

/// The new loop uses, one per input loop then one per loop vertex.
pub struct NewLoopuses {
    pub upper: Vec<LoopuseId>,
    pub lower: Vec<LoopuseId>,
}

/// The arguments of the edge-loop connection step.
#[derive(Clone, Copy)]
pub struct ConnectInput<'a, 'b> {
    pub region: RegionId,
    pub face: FaceId,
    pub options: &'a FaceTopologyOptions<'b>,
    pub loopuses: &'a NewLoopuses,
    pub surface_key: Option<ObjectKey>,
}

/// The arguments of one radial-sector recovery.
#[derive(Clone, Copy)]
pub struct SectorInput {
    pub edge: EdgeId,
    pub tmp: EdgeuseId,
    pub loopuse: LoopuseId,
    pub region: RegionId,
    pub face: FaceId,
    pub surface_key: Option<ObjectKey>,
}

/// What [`find_sector`] found.
pub enum SectorFound {
    /// The sector's edge use.
    Found(EdgeuseId),
    /// No sector takes the new edge use.
    Empty,
    /// The sectoring failed with a native status (upstream goes on as if none was found).
    Failed(SolidError),
}

/// Assign the caller's UV curves to the new face's edge uses in loop-use order:
/// each non-null curve is reversed for an opposite edge use, reparameterized to the
/// edge interval and set when close enough (`CheckAndSetUVTrimCurve`, statuses
/// ignored). Running out of curves stops each loop use.
pub fn assign_uv_curves(
    k: &Kernel,
    brep: &mut Brep,
    upper: &[LoopuseId],
    curves: &[Option<crate::nurbs::b_spline_curve::BSplineCurve>],
) -> Result<()> {
    let mut index = 0usize;
    for &lu in upper {
        let edgeuses = crate::topology::loopuse::edgeuses(brep, lu, None, None)?;
        for e in edgeuses {
            // check state - iUVCurve indx within cpOptUVCurves bound
            let Some(entry) = curves.get(index) else {
                break;
            };
            index += 1;

            // skip NULL entries
            let Some(curve) = entry else {
                continue;
            };
            let mut curve = curve.clone();

            // when needed - reverse pUVCurve parameterization
            if eu::orientation(brep, e)? == OrientType::Opposite {
                let interval = curve.natural_interval();
                ignore_status(curve.reverse_parameterization(&interval).map(|_| ()))?;
            }

            // set pUVCurve->ParameterRange = assoc Edgeuse->Edge->ParamRange
            let edge = deref(brep.edgeuse(e)?.edge)?;
            let interval = crate::topology::edge::interval(brep, edge)?;
            curve.edit_parameterization(&interval)?;

            ignore_status(
                crate::topology::edgeuse::p2::check_and_set_uv_trim_curve(
                    k,
                    brep,
                    e,
                    Curve::from(curve),
                    true,
                    None,
                )
                .map(|_| ()),
            )?;
        }
    }
    Ok(())
}

/// How a split of the infinite region tells which of its two halves is the infinite one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InfiniteHalf {
    /// It does not: the region that was split stays the infinite one
    /// (`bDoInfiniteRegionTesting = FALSE`).
    Stays,
    /// `FindAndSetInfiniteRegion`: a ray fired at the new shell
    /// (`bDoInfiniteRegionTesting = TRUE`).
    Searched,
    /// Not upstream. The half this face use is in: its maker knows the face use to lie on
    /// the outside of the solid whose shell closed (a primitive knows it from the surface
    /// it made). No ray is fired. A face use the edit has since removed is in neither
    /// half, and the split searches.
    Of(FaceuseId),
}

impl InfiniteHalf {
    pub const fn testing(do_infinite_region_testing: bool) -> Self {
        if do_infinite_region_testing {
            Self::Searched
        } else {
            Self::Stays
        }
    }
}

/// Native status and outputs written by `TestClosureSplitRegion` before it exits.
#[derive(Debug)]
pub struct RegionSplitAttempt {
    /// The native `SmStatus`, represented as success or an error carrying that status.
    /// A caller whose C++ counterpart ignores the status may ignore this field.
    pub status: Result<()>,
    /// New shell once the upstream output assignment is reached, even on error.
    pub shell: Option<ShellId>,
    /// New region once the upstream output assignment is reached, even on error.
    pub region: Option<RegionId>,
}

pub fn finish_split_attempt(
    mut attempt: RegionSplitAttempt,
    status: Result<()>,
) -> Result<RegionSplitAttempt> {
    match status {
        Ok(()) => Ok(attempt),
        Err(error) if error.is_failed_routine() => {
            attempt.status = Err(error);
            Ok(attempt)
        }
        // These failures do not correspond to a native status. In particular,
        // an unavailable callee or missing typed resolver must never become a
        // successful empty split just because native callers ignore SmStatus.
        Err(error) => Err(error),
    }
}

/// `SmRegion::SetList(shell)`: `region`'s circular shell list now starts at `shell`, the
/// others in their order after it; nothing changes when `shell` is not in it.
pub fn put_shell_first(brep: &mut Brep, region: RegionId, shell: ShellId) -> Result<()> {
    let list = &mut brep.region_mut(region)?.shells;
    if let Some(at) = list.iter().position(|&s| s == shell) {
        if let (Some(tail), Some(head)) = (list.get(at..), list.get(..at)) {
            *list = tail.iter().chain(head).copied().collect();
        }
    }
    Ok(())
}

// The shells and regions of a closed-shell split.
pub struct SplitShells {
    pub old_shell: ShellId,
    pub old_region: RegionId,
    pub new_shell: ShellId,
    pub new_region: RegionId,
}

// One inner shell and the other shell of the split, for the ray fires.
#[derive(Clone, Copy)]
pub struct RayShells {
    pub inner: ShellId,
    pub other: ShellId,
}

impl SplitShells {
    // The shell for a point whose ray fire at the inner shell found `region`:
    // none is the other shell.
    pub fn move_shell(&self, rays: RayShells, region: Option<RegionId>) -> ShellId {
        match region {
            None => rays.other,
            Some(r) if r == self.new_region => self.new_shell,
            Some(_) => self.old_shell,
        }
    }
}

/// [`native`], keeping the native failure it turns into `Ok(None)` in `last`.
pub fn native_keeping<T>(r: Result<T>, last: &mut Option<SolidError>) -> Result<Option<T>> {
    match r {
        Err(e) if native::<()>(Err(e.clone())).is_ok() => {
            *last = Some(e);
            Ok(None)
        }
        r => native(r),
    }
}

/// [`TopologyFailure::NoClassifiablePoint`], with the last native failure of a step or a
/// ray fire as its cause where there was one (rule 6).
pub fn no_classifiable_point(last: Option<SolidError>) -> SolidError {
    let failure = Failure::new(OP, TopologyFailure::NoClassifiablePoint);
    match last {
        Some(e) => failure.caused_by(e).into_error(),
        None => failure.into_error(),
    }
}

// A call whose native status the split ignores or handles itself: `Ok(None)` for a
// native failure; only `Unported` and the port's representation failures propagate.
pub fn native<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(value) => Ok(Some(value)),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }
            | SolidError::InvalidInput { .. }
            | SolidError::PortInvariant { .. }
            | SolidError::NotFound { .. }),
        ) => Err(e),
        Err(_) => Ok(None),
    }
}

// `SmTol::GetZoneTol3d(pEdge)`: the `SmTopology` branch of the `SmObject` overload,
// `pEdge->GetTolerance()`.
pub fn edge_zone_tol_3d(brep: &Brep, edge: EdgeId) -> Result<f64> {
    crate::topology::edge::tolerance(brep, edge)
}

/// Bounding-box cull margin around a shell classification point: covers the B-rep's zone
/// tolerance and coordinate-scale floating-point rounding without growing with
/// `EFF_ZERO_SQRT * |p|` far from the origin.
pub fn nest_cull_margin(point: Point3, brep_zone_tol: f64) -> f64 {
    brep_zone_tol * 4.0 + 16.0 * EFF_ZERO * (1.0 + point.max_dimension())
}

/// Fires a nesting ray from the exact unshifted `point` along `ray`. If `ray_fire` reports
/// [`TopologyFailure::HitAtRayStart`], retries once from the same unshifted `point` along
/// `-ray` so the start point never steps past a face excluded by the start-hit guard; if
/// `-ray` also hits at the start, returns the error.
pub fn fire_nest_ray(
    ray: Vec3,
    brep_zone_tol: f64,
    mut fire: impl FnMut(Vec3, ShellRayState<CacheObject>) -> ShellRayAttempt<CacheObject>,
) -> Result<Option<RegionId>> {
    let make_state = || ShellRayState {
        region: None,
        classification: PointClassification::<CacheObject>::new(brep_zone_tol),
    };
    let attempt = fire(ray, make_state());
    match attempt.status {
        Ok(()) => Ok(attempt.state.region),
        Err(ref e)
            if matches!(
                e.topology_failure(),
                Some(TopologyFailure::HitAtRayStart { .. })
            ) =>
        {
            let retry = fire(-ray, make_state());
            retry.status?;
            Ok(retry.state.region)
        }
        Err(e) => Err(e),
    }
}

/// Whether every shell of every region of `brep` is a closed face-use shell
/// ([`crate::topology::Shell::is_closed`]: a face use's mate lies in another shell), so
/// no wire or vertex shell and no sheet on its own. A caller that also knows no lamina
/// edge is left has a nested solid model, the region inside each closed shell the
/// opposite of the region outside it
/// ([`super::p1::set_region_is_void_flags_for_nested_solids`]).
///
/// # Errors
///
/// Those of the region, shell and closure queries.
pub fn every_shell_closed(brep: &Brep) -> Result<bool> {
    for region in super::p1::regions(brep, None)? {
        for &s in &brep.region(region)?.shells {
            let shell = brep.shell(s)?;
            if !shell.is_faceuse_shell() || !shell.is_closed(brep, s)? {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

// A point on a shell to classify: a point stepped off the first edge use, in stored
// order, whose step stays in its face's UV domain (or the vertex of the first face
// use's vertex loop), a point on its wire, or its vertex.
pub fn shell_point(k: &Kernel, brep: &mut Brep, shell_id: ShellId) -> Result<Point3> {
    let shell = brep.shell(shell_id)?;
    if shell.is_faceuse_shell() {
        let fu = shell.first_faceuse()?.ok_or_else(|| {
            broken_link(
                "a face-use shell has no face use, though the split deletes the shells it \
                 empties",
            )
        })?;
        let faceuses = shell.get_faceuses()?;
        if !eu::faceuse_edgeuses(brep, fu, false, None)?.is_empty() {
            // Not upstream (WR-797), which steps off the first edge use only and fails
            // where its face is narrower than the step. Any point of the shell serves, so
            // the point is taken at the first edge use, in stored order, whose step of 20
            // edge tolerances stays in its face's UV domain.
            let mut first_left_face = None;
            for fu in faceuses {
                for edgeuse in eu::faceuse_edgeuses(brep, fu, false, None)? {
                    let edge = split_link(brep.edgeuse(edgeuse)?.edge)?;
                    let step_dist = 20.0 * crate::topology::edge::tolerance(brep, edge)?;
                    let parameter = brep.edge(edge)?.interval.evaluate(0.4567);
                    match eu2::evaluate_binormal_step_off_or_left_face(
                        k,
                        brep,
                        edgeuse,
                        parameter,
                        step_dist,
                        &StepOffOptions::default(),
                    )? {
                        Ok(stepped) => return Ok(stepped.point),
                        Err(left_face) => first_left_face = first_left_face.or(Some(left_face)),
                    }
                }
            }
            // no face of the shell is wide enough: the first edge use's error, as before
            return Err(first_left_face.unwrap_or_else(|| {
                broken_link(
                    "no edge use of the shell was stepped off, though its first face use has \
                     edge uses",
                )
            }));
        }
        let loopuses = eu::faceuse_loopuses(brep, fu, false, None)?;
        let Some(&lu) = loopuses.first() else {
            return Err(SolidError::topology(OP, TopologyFailure::FaceWithoutEdges));
        };
        if !crate::topology::loopuse::is_vertex_loopuse(brep, lu)? {
            return Err(defect(
                "the face use's first loop has neither a vertex use nor an edge use, \
                 though the kernel makes every loop with one or the other",
            ));
        }
        let vu = split_link(crate::topology::loopuse::vertexuse(brep, lu)?)?;
        let vertex = split_link(brep.vertexuse(vu)?.vertex)?;
        return crate::topology::vertex::point(brep, vertex);
    }
    if shell.is_wire_shell() {
        let edge = shell.wire_edge(brep)?.ok_or_else(|| {
            broken_link("a wire shell has no edge, though the kernel makes it with its edge")
        })?;
        let primary = split_link(eu::primary_edgeuse(brep, edge)?)?;
        return Ok(eu3::normalized_evaluate(k, brep, primary, 0.4567, false, false, true)?.point);
    }
    if shell.is_vertex_shell() {
        let vertex = shell.vertex(brep)?.ok_or_else(|| {
            broken_link("a vertex shell has no vertex, though the kernel makes it with its vertex")
        })?;
        return crate::topology::vertex::point(brep, vertex);
    }
    // a shell of no known type leaves the point as constructed
    Ok(Point3::UNDEF)
}

// Delete the split's emptied shells and regions: the old shell, then its region, then
// the new shell, then its region. A deleted region moves the infinite region to the
// head of the region list.
pub fn remove_empty_split_objects(
    k: &mut Kernel,
    brep: &mut Brep,
    env: &mut NotifyState<'_>,
    old_shell: ShellId,
    new_shell: ShellId,
) -> Result<()> {
    for shell_id in [old_shell, new_shell] {
        let region = split_link(brep.shell(shell_id)?.region)?;
        // When the shell is empty - delete it
        if shell::shell_list_size(brep, shell_id)? == 0 {
            native(region_remove(brep, region, shell_id))?;
            delete_shell(k, brep, env, shell_id)?;
        }
        // When its region is empty - delete it
        if brep.region(region)?.shells.is_empty() {
            native(brep_remove_region(brep, region))?;
            delete_region(k, brep, env, region)?;
            // Make sure infinite region points where it should.
            let head = crate::topology::brep::p1::regions(brep, None)?
                .first()
                .copied();
            brep.set_infinite_region(head);
        }
    }
    Ok(())
}

// `this->Remove(pRegion)` (the inline `SmOwningTopology::Remove`): takes the region
// off the B-rep's region list; removing the head passes it to the next region, or
// NULL when the list empties. `SM_ERR` when the region is not on the list.
fn brep_remove_region(brep: &mut Brep, region: RegionId) -> Result<()> {
    let list = crate::topology::brep::p1::regions(brep, None)?;
    if !list.contains(&region) {
        return Err(defect(
            "a split region to delete is not on the B-rep's region list, though it is the \
             region of a shell of the B-rep",
        ));
    }
    let head = list.first().copied();
    let new_head = if head == Some(region) {
        list.get(1).copied()
    } else {
        head
    };
    brep.region_mut(region)?.in_brep = false;
    brep.set_region_list_head(new_head);
    Ok(())
}

// `delete pRegion` of an emptied region: `~SmRegion` notifies `SM_NO_DESTRUCTION`
// (already off the B-rep's list), then its record leaves the arena.
fn delete_region(
    k: &mut Kernel,
    brep: &mut Brep,
    env: &mut NotifyState<'_>,
    region: RegionId,
) -> Result<()> {
    let this = (env.key_of)(EntityRef::Region(region));
    env.with_env(k, |env| {
        ignore_status(crate::topology::topology::notify(
            env.records,
            env.attributes,
            env.context.as_deref_mut(),
            NotifyOperation::Destruction,
            this,
            Some(this),
            None,
            None,
        ))
    })?;
    brep.remove_region_record(region)?;
    Ok(())
}

/// A status upstream ignores: only [`SolidError::Unported`] and the port's
/// representation failures ([`SolidError::InvalidInput`], [`SolidError::NotFound`])
/// propagate.
pub fn ignore_status(r: Result<()>) -> Result<()> {
    match r {
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }
            | SolidError::InvalidInput { .. }
            | SolidError::PortInvariant { .. }
            | SolidError::NotFound { .. }),
        ) => Err(e),
        _ => Ok(()),
    }
}
