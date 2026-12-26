// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::shell` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::shell::*;
pub(crate) use ::solidcore_geometry4::topology::shell::*;
pub(crate) use ::solidcore_geometry6::topology::shell::*;
pub(crate) use ::solidcore_brep1::topology::shell::*;
pub(crate) use ::solidcore_brep2::topology::shell::*;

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

/// Methods of [`Region`] that need more than its own crate has.
pub trait RegionInBrep3: Sized {
    fn void_state(&self) -> Result<crate::Tri>;
}

impl RegionInBrep3 for Region {
    /// The void predicate as a three-valued boolean, preserving `UNSURE`.
    ///
    /// # Errors
    /// A raw flag other than `FALSE`, `TRUE` or `UNSURE`.
    fn void_state(&self) -> Result<crate::Tri> {
        crate::Tri::try_from(self.is_void())
    }
}

/// `pRegion->PostInsert(pShell)` (`SmOwningTopology::PostInsert`): appends the shell
/// to the tail of the region's list and makes the region its owner.
///
/// # Errors
/// `InvalidInput` when a region's list still holds the shell (this one's, or that of
/// the region it names), and dangling ids.
pub fn region_post_insert_shell(brep: &mut Brep, region: RegionId, shell: ShellId) -> Result<()> {
    let owner = brep.shell(shell)?.region;
    if brep.region(region)?.shells.contains(&shell) {
        return Err(invalid_members());
    }
    if let Some(owner) = owner {
        if brep.region(owner)?.shells.contains(&shell) {
            return Err(invalid_members());
        }
    }
    brep.region_mut(region)?.shells.push(shell);
    brep.shell_mut(shell)?.region = Some(region);
    Ok(())
}

/// `pShell->Remove(pFU)` (`SmOwningTopology::Remove`): takes the face use off the
/// shell's face-use list, clears its owner and links, and closes the list over the
/// gap (the head moves to the next member when it was the head; a list left
/// without members gets a NULL head).
///
/// # Errors
/// [`SolidError::sm_err`] (upstream's `SM_ERR` return) when the face use's owner is
/// not this shell or it is missing from the list; `InvalidInput` for a shell whose
/// head is not a face use; dangling ids.
pub fn shell_remove_faceuse(brep: &mut Brep, shell: ShellId, faceuse: FaceuseId) -> Result<()> {
    const OP: &str = "topology::shell::shell_remove_faceuse";
    if brep.faceuse(faceuse)?.shell != Some(shell) {
        return Err(SolidError::topology(OP, TopologyFailure::FaceUseNotInShell));
    }
    let members = &mut brep.shell_mut(shell)?.members;
    match members {
        ShellMembers::Faceuses(list) => {
            let index = list.iter().position(|id| *id == faceuse).ok_or_else(|| {
                Failure::new(
                    OP,
                    TopologyFailure::Defect {
                        why: "the face use names this shell as its owner but is not in the \
                            shell's list of face uses; the kernel sets a face use's owner \
                            and its list entry together",
                    },
                )
                .into_error()
            })?;
            list.remove(index);
            if list.is_empty() {
                *members = ShellMembers::Empty;
            }
        }
        ShellMembers::Empty => {
            return Err(Failure::new(
                OP,
                TopologyFailure::Defect {
                    why: "the face use names this shell as its owner but the shell's \
                        member list is empty; the kernel sets a face use's owner and \
                        its list entry together",
                },
            )
            .into_error())
        }
        _ => return Err(invalid_members()),
    }
    let record = brep.faceuse_mut(faceuse)?;
    record.shell = None;
    record.sibling_links = None;
    refresh_faceuse_sibling_links(brep, shell)
}

/// `pShell->PostInsert(pFU)` (`SmOwningTopology::PostInsert`): appends the face use
/// to the tail of the shell's face-use list and makes the shell its owner. The
/// shell type is left as it is, as upstream.
///
/// # Errors
/// `InvalidInput` when a shell's face-use list still holds the face use, or when the
/// shell's head is a wire or vertex use; dangling ids.
pub fn shell_post_insert_faceuse(
    brep: &mut Brep,
    shell: ShellId,
    faceuse: FaceuseId,
) -> Result<()> {
    if let Some(owner) = brep.faceuse(faceuse)?.shell {
        if let ShellMembers::Faceuses(list) = &brep.shell(owner)?.members {
            if list.contains(&faceuse) {
                return Err(invalid_members());
            }
        }
    }
    let target = &mut brep.shell_mut(shell)?.members;
    match target {
        ShellMembers::Empty => *target = ShellMembers::Faceuses(vec![faceuse]),
        ShellMembers::Faceuses(list) => list.push(faceuse),
        _ => return Err(invalid_members()),
    }
    brep.faceuse_mut(faceuse)?.shell = Some(shell);
    refresh_faceuse_sibling_links(brep, shell)
}

/// Remove every face use in `removed` from `shell`'s face-use list in one linear pass and
/// refresh sibling links once. Face use records may already have been deleted from the arena.
pub fn shell_retain_faceuses(
    brep: &mut Brep,
    shell: ShellId,
    removed: &std::collections::BTreeSet<FaceuseId>,
) -> Result<()> {
    if removed.is_empty() {
        return Ok(());
    }
    let changed = {
        let members = &mut brep.shell_mut(shell)?.members;
        if let ShellMembers::Faceuses(list) = members {
            let before = list.len();
            list.retain(|fu| !removed.contains(fu));
            let shrunk = list.len() != before;
            if list.is_empty() {
                *members = ShellMembers::Empty;
            }
            shrunk
        } else {
            false
        }
    };
    if changed {
        refresh_faceuse_sibling_links(brep, shell)?;
    }
    Ok(())
}

/// Replace `shell`'s face-use list with `faceuses`, updating each face use's owner shell
/// and refreshing sibling links once in `O(faceuses.len())`.
pub(crate) fn shell_set_faceuses(
    brep: &mut Brep,
    shell: ShellId,
    faceuses: Vec<FaceuseId>,
) -> Result<()> {
    for &fu in &faceuses {
        brep.faceuse_mut(fu)?.shell = Some(shell);
    }
    brep.shell_mut(shell)?.members = if faceuses.is_empty() {
        ShellMembers::Empty
    } else {
        ShellMembers::Faceuses(faceuses)
    };
    refresh_faceuse_sibling_links(brep, shell)
}

/// Move `faceuses` from `source` to `recipient` in one linear pass, preserving the relative
/// order of remaining face uses in `source` and appending unique `faceuses` in order to
/// `recipient`.
pub fn shell_move_faceuses(
    brep: &mut Brep,
    source: ShellId,
    recipient: ShellId,
    faceuses: &[FaceuseId],
) -> Result<()> {
    if faceuses.is_empty() {
        return Ok(());
    }
    for &fu in faceuses {
        if brep.faceuse(fu)?.shell != Some(source) {
            return Err(SolidError::topology(
                "topology::shell::shell_move_faceuses",
                TopologyFailure::FaceUseNotInShell,
            ));
        }
    }
    if source == recipient {
        return Ok(());
    }
    move_faceuses_to_shell(brep, faceuses, recipient)
}

/// Move every face use in `faceuses` not already owned by `recipient` to the tail of
/// `recipient` in slice order, preserving remaining relative order in every source shell
/// and refreshing each affected shell's sibling links once.
pub fn move_faceuses_to_shell(
    brep: &mut Brep,
    faceuses: &[FaceuseId],
    recipient: ShellId,
) -> Result<()> {
    use std::collections::{BTreeMap, BTreeSet};

    if faceuses.is_empty() {
        return Ok(());
    }
    let mut by_source: BTreeMap<ShellId, BTreeSet<FaceuseId>> = BTreeMap::new();
    let mut ordered: Vec<FaceuseId> = Vec::new();
    let mut seen: BTreeSet<FaceuseId> = BTreeSet::new();
    for &fu in faceuses {
        if !seen.insert(fu) {
            continue;
        }
        let source = brep.faceuse(fu)?.shell.ok_or_else(|| {
            SolidError::topology(
                "topology::shell::move_faceuse",
                TopologyFailure::FaceUseWithoutShell,
            )
        })?;
        if source == recipient {
            continue;
        }
        by_source.entry(source).or_default().insert(fu);
        ordered.push(fu);
    }
    if ordered.is_empty() {
        return Ok(());
    }
    match &brep.shell(recipient)?.members {
        ShellMembers::Empty | ShellMembers::Faceuses(_) => {}
        _ => return Err(invalid_members()),
    }
    // Validate every source shell's member list before mutating any shell so a partial
    // mismatch (e.g. `[u, v]` claiming `source` when `source` lists only `u`) never
    // leaves `u` unlinked on error.
    for (&source, moving) in &by_source {
        match &brep.shell(source)?.members {
            ShellMembers::Faceuses(list) => {
                let mut remaining = moving.clone();
                for fu in list {
                    remaining.remove(fu);
                }
                if !remaining.is_empty() {
                    return Err(invalid_members());
                }
            }
            _ => return Err(invalid_members()),
        }
    }
    for (source, moving) in by_source {
        let members = &mut brep.shell_mut(source)?.members;
        if let ShellMembers::Faceuses(list) = members {
            list.retain(|fu| !moving.contains(fu));
            if list.is_empty() {
                *members = ShellMembers::Empty;
            }
        }
        refresh_faceuse_sibling_links(brep, source)?;
    }
    {
        let target = &mut brep.shell_mut(recipient)?.members;
        match target {
            ShellMembers::Empty => *target = ShellMembers::Faceuses(ordered.clone()),
            ShellMembers::Faceuses(list) => list.extend_from_slice(&ordered),
            _ => return Err(invalid_members()),
        }
    }
    for &fu in &ordered {
        brep.faceuse_mut(fu)?.shell = Some(recipient);
    }
    refresh_faceuse_sibling_links(brep, recipient)
}

/// `pShell->PostInsert(pFU)` (`SmOwningTopology::PostInsert`, inline in
/// `SmOwningTopology.h`) of a face use not on any list: it joins the tail of the
/// shell's face-use list (a NULL head makes it the head) and gets the shell as owner.
/// Literal sibling links of the members, when any are held, are refreshed.
///
/// # Errors
/// A shell holding wire/vertex members, or dangling ids.
pub fn post_insert_faceuse(brep: &mut Brep, shell: ShellId, faceuse: FaceuseId) -> Result<()> {
    brep.faceuse(faceuse)?;
    let members = &mut brep.shell_mut(shell)?.members;
    match members {
        ShellMembers::Empty => *members = ShellMembers::Faceuses(vec![faceuse]),
        ShellMembers::Faceuses(list) => list.push(faceuse),
        _ => return Err(invalid_members()),
    }
    brep.faceuse_mut(faceuse)?.shell = Some(shell);
    let mut linked = false;
    for member in brep.shell(shell)?.get_faceuses()? {
        linked |= member != faceuse && brep.faceuse(member)?.sibling_links.is_some();
    }
    if linked {
        refresh_faceuse_sibling_links(brep, shell)?;
    }
    Ok(())
}

/// Typed adapter for a face use's native `GetNext` and `GetLast` links.
///
/// # Errors
/// A dangling id or a constructed owner vector that does not contain its member.
pub fn faceuse_sibling_links(brep: &Brep, id: FaceuseId) -> Result<FaceuseSiblingLinks> {
    let faceuse = brep.faceuse(id)?;
    if let Some(links) = faceuse.sibling_links {
        return Ok(links);
    }
    let Some(owner) = faceuse.shell else {
        return Ok((None, None));
    };
    let ShellMembers::Faceuses(members) = &brep.shell(owner)?.members else {
        return Err(invalid_members());
    };
    let mut previous = members.last().copied();
    for (&member, &next) in members.iter().zip(members.iter().cycle().skip(1)) {
        if member == id {
            return Ok((Some(next), previous));
        }
        previous = Some(member);
    }
    Err(invalid_members())
}

pub fn native_bounds(
    bounds: crate::geom::extent3d::Extent3d,
    status: Result<()>,
) -> Result<crate::geom::extent3d::Extent3d> {
    match status {
        // Native SER returns the box unioned so far.
        Ok(()) => Ok(bounds),
        Err(e) if e.is_failed_routine() || e.is_nurbs_failure() => Ok(bounds),
        // Missing dependencies and safety errors must not become ordinary native
        // status results or disappear into an initialized extent.
        Err(error) => Err(error),
    }
}

/// Outputs of a shell ray query, including writes made before an error.
#[derive(Debug, Clone)]
pub struct ShellRayState<O> {
    /// Region containing the ray start, or no region after a missed shell.
    pub region: Option<RegionId>,
    /// Classification of the selected intersection.
    pub classification: crate::intersect::point_class::PointClassification<O>,
}

/// Caller parameters and initial output values for `SmShell::RayFire`.
pub struct ShellRayInput<O> {
    /// Ray start.
    pub start: crate::math::Point3,
    /// Caller direction, before native sizing and normalization.
    pub direction: crate::math::Vec3,
    /// Intersection search tolerance.
    pub zone_tolerance: f64,
    /// Optional radius, bypassing B-rep bounding-box construction.
    pub sphere_bound: Option<f64>,
    /// Initial output values, retained on paths that do not write them.
    pub state: ShellRayState<O>,
}

/// Status and observable output state of a ray query.
pub struct ShellRayAttempt<O> {
    /// Native operation status or an explicit missing dependency.
    pub status: Result<()>,
    /// Outputs after all writes preceding that status.
    pub state: ShellRayState<O>,
}

/// Borrowed inputs for the B-rep's local sector classification.
pub struct ShellRaySector<'a, O> {
    /// Actual owner arena key.
    pub brep: crate::topology::BrepId,
    /// Actual line segment from ray start to intersection.
    pub curve: &'a crate::nurbs::b_spline_curve::BSplineCurve,
    /// Natural interval of that curve.
    pub interval: crate::geom::extent1d::Extent1d,
    /// Native opposite orientation for the incoming segment.
    pub orientation: crate::nurbs::b_spline_surface_n_lib::p2::OrientType,
    /// Classification produced by the selected intersection.
    pub classification: &'a crate::intersect::point_class::PointClassification<O>,
}

/// Sector result retaining a possible region write even on error.
pub struct ShellRaySectorAttempt {
    /// Native sector status.
    pub status: Result<()>,
    /// `None` leaves the region unchanged; `Some(None)` writes NULL.
    pub region_update: Option<Option<RegionId>>,
}

/// Distinct boundary faces of `shell_id` (excluding faces whose mate also lies in `shell_id`).
pub fn ray_faces(
    kernel: &mut Kernel,
    brep: &Brep,
    brep_id: crate::topology::BrepId,
    shell_id: ShellId,
) -> Result<Vec<crate::geom::object::FaceKey>> {
    const OP: &str = "topology::shell::ray_fire";
    // `SmNewMarkAndLock` with the default (all marks) mask, released on every path.
    with_mark_lock(kernel, ALL_MARKS, |kernel, mark| {
        let mut marks = Marks::default();
        let mut faces = Vec::new();
        for id in brep.shell(shell_id)?.get_faceuses()? {
            let faceuse = brep.faceuse(id)?;
            let face = faceuse.face.ok_or_else(|| {
                Failure::new(
                    OP,
                    TopologyFailure::Defect {
                        why: "a face use of the shell names no face; the kernel makes a \
                            face's two face uses with the face and never unlinks one from \
                            it",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error()
            })?;
            if marks.is_marked(kernel, Entity::Face(face), mark) {
                continue;
            }
            marks.mark(kernel, Entity::Face(face), mark);
            let mate = brep.faceuse(faceuse.mate.ok_or_else(|| {
                Failure::new(
                    OP,
                    TopologyFailure::Defect {
                        why: "a face use of the shell has no mate; the kernel makes a face's \
                            two face uses as a mated pair",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error()
            })?)?;
            if mate.shell != Some(shell_id) {
                faces.push((brep_id, face));
            }
        }
        Ok::<_, SolidError>(faces)
    })?
}

// ---- SmShell::IsInnerShellOf ------------------------------------------------------------

/// `FALSE` of an `SmBoolean`.
pub(crate) use crate::error::SM_FALSE;
/// `TRUE` of an `SmBoolean`.
pub(crate) use crate::error::SM_TRUE;
/// `UNSURE` (`2`) of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE;

/// The geometry behind the handles of [`is_inner_shell_of`]'s ray classification: the
/// ray line (`CacheObject::Other`) and the B-rep's edges, faces and vertices.
pub struct RayGeometry<'a> {
    pub b: &'a Brep,
    pub line: &'a crate::curve::curve::Curve,
    pub face_tol_caps: Vec<(crate::FaceId, f64)>,
}

impl crate::intersect::point_class::ClassGeometry<crate::topology::brep_cache::CacheObject>
    for RayGeometry<'_>
{
    fn curve(
        &self,
        o: crate::topology::brep_cache::CacheObject,
    ) -> Option<&crate::curve::curve::Curve> {
        use crate::topology::brep_cache::CacheObject;
        match o {
            CacheObject::Other(_) => Some(self.line),
            CacheObject::Edge(e) | CacheObject::Curve(e) => self.b.edge(e).ok()?.curve.as_ref(),
            _ => None,
        }
    }
    fn surface(
        &self,
        o: crate::topology::brep_cache::CacheObject,
    ) -> Option<&crate::surface::surface::Surface> {
        use crate::topology::brep_cache::CacheObject;
        match o {
            CacheObject::Face(f) | CacheObject::Surface(f) => self.b.face(f).ok()?.surface.as_ref(),
            _ => None,
        }
    }
    fn volume(
        &self,
        _o: crate::topology::brep_cache::CacheObject,
    ) -> Option<&crate::surface::volume::Volume> {
        None
    }
    fn point(&self, o: crate::topology::brep_cache::CacheObject) -> Option<crate::math::Point3> {
        match o {
            crate::topology::brep_cache::CacheObject::Vertex(v) => {
                Some(self.b.vertex(v).ok()?.point)
            }
            _ => None,
        }
    }
    fn classification_vertex_point(
        &self,
        vertex: crate::topology::brep_cache::CacheObject,
    ) -> Option<crate::math::Point3> {
        self.point(vertex)
    }
    fn topology_zone_tol_3d(
        &self,
        object: crate::topology::brep_cache::CacheObject,
    ) -> Option<f64> {
        use crate::topology::brep_cache::CacheObject;
        match object {
            CacheObject::Vertex(v) => Some(self.b.vertex(v).ok()?.tolerance),
            CacheObject::Edge(e) => Some(self.b.edge(e).ok()?.tolerance),
            CacheObject::Face(f) => {
                let t = self.b.face(f).ok()?.tolerance;
                Some(
                    self.face_tol_caps
                        .iter()
                        .find(|&&(id, _)| id == f)
                        .map_or(t, |&(_, cap)| t.min(cap)),
                )
            }
            _ => None,
        }
    }
    fn topology_entity(
        &self,
        object: crate::topology::brep_cache::CacheObject,
    ) -> Option<(&Brep, crate::error::EntityRef)> {
        use crate::error::EntityRef;
        use crate::topology::brep_cache::CacheObject;
        match object {
            CacheObject::Vertex(v) => Some((self.b, EntityRef::Vertex(v))),
            CacheObject::Edge(e) => Some((self.b, EntityRef::Edge(e))),
            CacheObject::Face(f) => Some((self.b, EntityRef::Face(f))),
            _ => None,
        }
    }
    fn topology_handle(
        &self,
        entity: crate::error::EntityRef,
    ) -> Option<crate::topology::brep_cache::CacheObject> {
        use crate::error::EntityRef;
        use crate::topology::brep_cache::CacheObject;
        match entity {
            EntityRef::Vertex(v) => Some(CacheObject::Vertex(v)),
            EntityRef::Edge(e) => Some(CacheObject::Edge(e)),
            EntityRef::Face(f) => Some(CacheObject::Face(f)),
            _ => None,
        }
    }
}

/// The solutions of a ray and how many object pairs the solve's local solvers solved
/// (not upstream, #26758;
/// [`crate::intersect::topology_solver::p1::TopologySolver::brep_curve_solve_counted`]).
pub type RaySolve = (
    crate::geom::solution_array::SolutionArray<crate::topology::brep_cache::CacheObject>,
    u64,
);

/// (Not upstream) Whether a ray of [`is_inner_shell_of`] has a crossing past its start that
/// is a limit root ([`crate::geom::solution_array::Solution::limit_root`]): one of two
/// crossings of a leaf whose certified pass stopped at its limit, the other perhaps
/// unreported, which would unbalance the ray's stack of shells. The start is the ray's
/// first solution, on the shell it leaves, where `start_kept` (a face use shell's face);
/// a wire or vertex shell's start (its wire edge or shell vertex) is removed before, and
/// every solution left is then a crossing.
pub fn limit_crossing<O>(
    solutions: &[crate::geom::solution_array::Solution<O>],
    start_kept: bool,
) -> bool {
    solutions
        .iter()
        .skip(usize::from(start_kept))
        .any(|s| s.limit_root)
}

/// When a ray crosses two faces of disjoint shells whose separation along the ray exceeds
/// both faces' individual tolerances (`gap > max(tol_a, tol_b)` and `> 4 * tol`, so neither
/// face's tolerance band reaches the other face) yet lies within the sum of their tolerances
/// (`gap <= (tol_a + tol_b) * (1 + 1e-6)`), returns per-face caps (`0.25 * gap`) for only
/// those qualifying faces so `CurveClassification` keeps both shell crossings distinct rather
/// than merging them into one and losing the outer crossing.
///
/// Gaps where either face's band reaches the other face (`<= max(tol_a, tol_b)`), same-shell
/// pairs, normal separations above the combined tolerances, and unrelated faces elsewhere on
/// the same ray keep their stored face tolerances unchanged.
pub fn thin_shell_face_tol_caps(
    b: &Brep,
    solutions: &[crate::geom::solution_array::Solution<crate::topology::brep_cache::CacheObject>],
    tol: f64,
) -> Result<Vec<(crate::FaceId, f64)>> {
    use crate::topology::brep_cache::CacheObject;
    struct RayFaceHit {
        t: f64,
        face: crate::FaceId,
        up_shell: Option<ShellId>,
        down_shell: Option<ShellId>,
        tolerance: f64,
    }
    let mut hits: Vec<RayFaceHit> = Vec::new();
    for sol in solutions {
        let Some(CacheObject::Face(face) | CacheObject::Surface(face)) =
            sol.objects.get(1).copied().flatten()
        else {
            continue;
        };
        let face_rec = b.face(face)?;
        let Some(up) = face_rec.faceuse else {
            continue;
        };
        let up_rec = b.faceuse(up)?;
        let Some(down) = up_rec.mate else {
            continue;
        };
        let up_shell = up_rec.shell;
        let down_shell = b.faceuse(down)?.shell;
        if up_shell == down_shell {
            continue;
        }
        let t = sol.start.param(0)?;
        hits.push(RayFaceHit {
            t,
            face,
            up_shell,
            down_shell,
            tolerance: face_rec.tolerance,
        });
    }
    let disjoint = |a: &RayFaceHit, b: &RayFaceHit| {
        let shares = |x: Option<ShellId>, y: Option<ShellId>| x.is_some() && x == y;
        !(shares(a.up_shell, b.up_shell)
            || shares(a.up_shell, b.down_shell)
            || shares(a.down_shell, b.up_shell)
            || shares(a.down_shell, b.down_shell))
    };
    let min_resolved = 4.0 * tol;
    let mut caps: Vec<(crate::FaceId, f64)> = Vec::new();
    let mut record = |face: crate::FaceId, cap: f64| {
        if let Some((_, existing)) = caps.iter_mut().find(|&&mut (id, _)| id == face) {
            *existing = existing.min(cap);
        } else {
            caps.push((face, cap));
        }
    };
    for (i, a) in hits.iter().enumerate() {
        for b in hits.get(i + 1..).unwrap_or(&[]) {
            if a.face == b.face || !disjoint(a, b) {
                continue;
            }
            let gap = (b.t - a.t).abs();
            let lower = a.tolerance.max(b.tolerance).max(min_resolved);
            let upper = (a.tolerance + b.tolerance) * (1.0 + 1e-6);
            if gap > lower && gap <= upper {
                let cap = 0.25 * gap;
                record(a.face, cap);
                record(b.face, cap);
            }
        }
    }
    Ok(caps)
}

/// The outcome of a call whose status upstream ignores (see [`checked`]).
pub enum Checked<T> {
    /// It succeeded.
    Value(T),
    /// It failed, and that decides (fork 4038552, WR-497): upstream ignores the status.
    Decides,
}

/// The status-checked variant of an ignored upstream call: an `Err` decides, except
/// [`SolidError::Unported`] or a cancellation, which propagates.
pub fn checked<T>(r: Result<T>) -> Result<Checked<T>> {
    match r {
        Ok(v) => Ok(Checked::Value(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(Checked::Decides),
    }
}
