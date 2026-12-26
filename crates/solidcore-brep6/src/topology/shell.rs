// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Shell and region topology, with typed arena links and native traversal order.
//!
//! Upstream: `source/SMLib/inc/SmShell.h`, `source/SMLib/src/SmShell.cpp`,
//! `source/SMLib/inc/SmRegion.h`, `source/SMLib/src/SmRegion.cpp`.
//! The `SmEdge`/`SmVertex` callees of wire-edge traversal are called through their
//! owners' ports (`topology::edge`, `topology::vertex`), not re-ported here;
//! `source/SMLib/inc/SmTopology.h` supplies literal sibling links and
//! `source/SMLib/inc/SmObject.h` defines the checked `SM_CAST_PTR` semantics.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`ShellType`], [`ShellMembers`] | `m_tShellType`, typed `m_pList` contents |
//! | [`Shell::new`], [`Region::new`], implicit `Drop` | constructors, destructors |
//! | [`Shell::type_string`], [`Shell::class_string`], [`Shell::is_kind_of`], [`Region::type_string`], [`Region::class_string`], [`Region::is_kind_of`] | `SM_COMMON` names and full base-class chain |
//! | [`Shell::get_faceuses`], [`Shell::first_faceuse`] | `GetFaceuses`, `GetFirstFaceuse` |
//! | [`Shell::wire_edge`], [`Shell::vertex`] | `GetWireEdge`, `GetVertex` |
//! | [`Shell::is_closed`], [`Shell::mated_shells`] | `IsClosed`, `GetMatedShells` |
//! | [`shell_region`], [`shell_brep`] | `GetRegion`, `GetBrep` |
//! | [`RegionLookup`], [`RegionRef`] | caller-supplied resolution of implicit native region pointers |
//! | [`wire_edges`] | `SmShell::GetWireEdges` |
//! | [`ray_fire`] | `SmShell::RayFire` (partial output state retained) |
//! | [`transfer_children`] | `SmShell::TransferChildrenTo` |
//! | [`move_faceuse`] | `SmOwningTopology::Remove` + `PostInsert` of a face use (typed list) |
//! | [`post_insert_faceuse`] | `SmOwningTopology::PostInsert` of a new face use (typed list) |
//! | [`shell_is_degenerate`], [`region_is_degenerate`] | `IsDegenerate` (native default tolerance) |
//! | `shell_bounds_for_degeneracy`, `region_bounds_for_degeneracy` | default-tight `CalculateBoundingBox` (`query::face::p1`), status kept beside the partial box |
//! | [`faceuse_sibling_links`] | typed `SmTopology::GetNext` / `GetLast` for face uses |
//! | `topology::edge::{vertices, edgeuses, is_wire}`, `topology::vertex::edges` | `SmEdge::GetVertices`, `GetEdgeuses`, `IsWire`, `SmVertex::GetEdges` (callees, no filters) |
//! | [`Region::get_shells`], [`Region::is_void`], [`Region::set_is_void`] | `GetShells`, `IsVoid`, `SetIsVoid` |
//! | [`Region::is_infinite_region`] | `IsInfiniteRegion` |
//! | [`Shell::is_inner_shell`], [`order_region_shells`] | `IsInnerShell`, `OrderShells` |
//! | [`region_remove_shell`] | `SmOwningTopology::Remove` of a shell from its region |
//! | [`region_post_insert_shell`] | `SmOwningTopology::PostInsert` of a shell into a region (CO-PORTED, `topology.brep_p3`) |
//! | [`shell_remove_faceuse`], [`shell_post_insert_faceuse`] | `SmOwningTopology::Remove` / `PostInsert` of one face use (CO-PORTED, `topology.brep_p3`) |
//! | [`shell_list_size`] | `SmShell::GetSize` (`m_lListSize`; CO-PORTED, `topology.brep_p3`) |
//! | [`is_inner_shell_of`], [`SM_TRUE`], [`SM_FALSE`], [`SM_UNSURE`] | `SmShell::IsInnerShellOf` (its `SmBoolean`) |
//!
//! Deviations: circular lists are typed vectors in head-first order, as in the
//! shared Brep arena model. [`Region::void_state`] and [`is_inner_shell_of_tri`]
//! expose the same three-valued predicates through [`crate::Tri`], rejecting
//! invalid raw integers without changing the original integer APIs. The
//! `GetWireEdges`, `GetMatedShells` and `RayFire` claim and
//! lock a context mark (`SmNewMarkAndLock`) and mark through
//! [`crate::topology::topology_traverser::Marks`] (per-call, as the mark values on the
//! objects are unique per claim), advancing the kernel context's mark counters as upstream. Incompatible array reinterpret casts return `InvalidInput`;
//! checked member casts retain native NULL. Native
//! notification/logging side effects are not represented by these arena records.
//! Face-use sibling links survive a cleared owner head, as in native self-transfer.
//! `SmOwningTopology::Remove` / `PostInsert` of a face use are CO-PORTED on the
//! typed face-use list (`move_faceuse`; unit `topology.proto_topology_p1` works on
//! object-key records). `SmBrep::GetEdges` (unit `topology.brep_p1`) is its owner's
//! port `topology::brep::p1::edges` (the `m_pEdgeListHead` list order), which replaced
//! the earlier co-port.
//! `TransferChildrenTo` ignores the status of `Remove`/`PostInsert` (`SE(...)`) and goes on;
//! here a face use whose owner is not the source (or a `Remove` that cannot find it)
//! returns `InvalidInput` instead. That state needs an inconsistent graph (a face use
//! listed in a shell that its back link does not name); native code would corrupt
//! the lists. Face-use sibling links, once `Some` (`Faceuse::sibling_links`), win
//! over `Shell::members`: code that edits `members` directly (e.g. a later unit that
//! rebuilds face-use lists) must keep them in step or reset them to `None`.
//! There is no recursion. Missing external callees return explicit `Unported` errors.
//! `RayFire` reaches the B-rep's geometry through a [`ShellRayWorld`] (upstream: the
//! faces' own pointers); the B-rep's is [`crate::query::brep::BrepQuery`]. Its view
//! borrows the B-rep for the shape solve only, since the sector step after it may add
//! UV trim curves.
//! The production B-rep world keeps one solve in flight, with immutable evaluation
//! geometry and live topology services for trims, caches and tolerance reads. A
//! read-only world's default adapter may instead request preparation and restart;
//! each edge-use or face request is attempted at most once.
//! The single-member `Remove` / `PostInsert` co-ports (`topology.brep_p3`, PR #204)
//! return upstream's `SM_ERR` of `Remove` (a member not in this list) as
//! [`SolidError::sm_err`], which callers that ignore it can tell apart. `PostInsert`
//! does no checks upstream; here it returns `InvalidInput` for a member that some list
//! still holds (upstream would splice it into a second list), or for a face use
//! going into a shell whose head is a wire or vertex use.
//! (Not upstream) `IsInnerShellOf` takes no answer from a ray with a crossing past its start
//! that is a limit root (`Solution::limit_root`), and tries the next sample.
pub(crate) use ::solidcore_base::topology::shell::*;
pub(crate) use ::solidcore_geometry4::topology::shell::*;
pub(crate) use ::solidcore_geometry6::topology::shell::*;
pub(crate) use ::solidcore_brep1::topology::shell::*;
pub(crate) use ::solidcore_brep2::topology::shell::*;
pub(crate) use ::solidcore_brep3::topology::shell::*;
pub(crate) use ::solidcore_brep5::topology::shell::*;
use crate::methods::*;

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

/// Methods of [`Shell`] that need more than its own crate has.
pub trait ShellInBrep6: Sized {
    fn is_inner_shell(kernel: &mut Kernel, brep: &mut Brep, id: ShellId) -> Result<bool>;
}

impl ShellInBrep6 for Shell {
    /// Classify whether shell `id` of `brep` is an inner shell:
    /// `SmTopologyTraverser::IsInnerShell` on its face uses (`GetFaceuses`), on `brep`
    /// itself (the UV trim curves its face queries make stay, as upstream's).
    ///
    /// # Errors
    /// A dangling id, invalid member classes and the errors of
    /// [`crate::topology::topology_traverser::is_inner_shell`] (its `SM_ERR` for an
    /// empty or inconclusive set, `Unported` from its ray intersections).
    fn is_inner_shell(kernel: &mut Kernel, brep: &mut Brep, id: ShellId) -> Result<bool> {
        let faceuses = brep.shell(id)?.get_faceuses()?;
        crate::topology::topology_traverser::is_inner_shell(kernel, brep, &faceuses)
    }
}

/// Select the first shell according to `SmRegion::OrderShells`, rotating the
/// circular head while preserving every other link's native relative order.
///
/// # Errors
/// Invalid arena references or an unported inner-shell classification.
pub fn order_region_shells(kernel: &mut Kernel, brep: &mut Brep, id: RegionId) -> Result<()> {
    let shells = brep.region(id)?.shells.clone();
    if shells.len() < 2 {
        return Ok(());
    }
    let first = shells.first().copied().ok_or(invalid_members())?;
    if brep.shell(first)?.is_faceuse_shell() {
        return Ok(());
    }
    let mut faceuse_shells = Vec::new();
    for &shell in &shells {
        if brep.shell(shell)?.is_faceuse_shell() {
            faceuse_shells.push(shell);
        }
    }
    let mut chosen = faceuse_shells.first().copied();
    if faceuse_shells.len() > 1 {
        for &shell in &faceuse_shells {
            if brep.shell(shell)?.is_closed(brep, shell)? {
                match Shell::is_inner_shell(kernel, brep, shell) {
                    Ok(true) => {
                        chosen = Some(shell);
                        break;
                    }
                    Err(error) if error.is_unported_or_cancelled() => return Err(error),
                    Ok(false) | Err(_) => {}
                }
            }
        }
    }
    if let Some(chosen) = chosen {
        let position = shells
            .iter()
            .position(|&shell| shell == chosen)
            .ok_or(invalid_members())?;
        brep.region_mut(id)?.shells.rotate_left(position);
    }
    Ok(())
}

/// Actual geometry and owner context needed by shell ray queries.
/// No global owner registry or duplicate geometry metadata is introduced.
/// The production world is [`crate::query::brep::BrepQuery`].
pub trait ShellRayWorld<O: Copy + PartialEq> {
    /// The topology solver's view of a B-rep's geometry.
    type Objects<'a>: crate::intersect::topology_solver::p1::TopologyObjects<O>
    where
        Self: 'a;

    /// The view of `brep` the ray's shape solve reads. It borrows the B-rep only
    /// for that solve: the sector step after it may edit the B-rep.
    ///
    /// # Errors
    /// A world that cannot view `brep`.
    fn objects<'a>(
        &'a self,
        brep: (crate::topology::BrepId, &'a Brep),
    ) -> Result<Self::Objects<'a>>;

    /// A read-only view that may request topology preparation from the mutable ray caller.
    fn objects_for_preparation<'a>(
        &'a self,
        brep: (crate::topology::BrepId, &'a Brep),
        _preparation: &'a crate::query::brep::RayPreparation,
    ) -> Result<Self::Objects<'a>> {
        self.objects(brep)
    }

    /// The shape's point solve on [`ShellRayWorld::objects_for_preparation`], which each world writes for itself:
    /// `TopologySolver::shape_point_solve(k, &self.objects_for_preparation(brep, preparation)?, shape, point, options)`.
    /// It isn't upstream's. Rattle has no proof yet for a view of a type that only the world knows, when that lends
    /// something with an `O` in it.
    fn solve_shape_on_view(
        &self,
        k: &Kernel,
        brep: (crate::topology::BrepId, &Brep),
        preparation: &crate::query::brep::RayPreparation,
        shape: &Shape,
        point: crate::math::Point3,
        options: crate::intersect::topology_solver::p2::TopologySolveOptions<'_>,
    ) -> Result<crate::geom::solution_array::SolutionArray<O>>
    where
        O: crate::geom::solution_array::SolutionObject;

    /// Solves the shell's ray. Mutable topology services may keep one solve in flight;
    /// the default releases a read-only view to service explicit preparation requests.
    fn solve_shape_ray(
        &self,
        k: &Kernel,
        brep: &mut Brep,
        brep_id: crate::topology::BrepId,
        shape: &Shape,
        point: crate::math::Point3,
        options: crate::intersect::topology_solver::p2::TopologySolveOptions<'_>,
    ) -> Result<crate::geom::solution_array::SolutionArray<O>>
    where
        O: crate::geom::solution_array::SolutionObject,
    {
        let mut preparation = crate::query::brep::RayPreparation::default();
        loop {
            let result =
                self.solve_shape_on_view(k, (brep_id, &*brep), &preparation, shape, point, options);
            match (result, preparation.take_request()) {
                (Err(SolidError::PreparationRequired { .. }), Some(request)) => {
                    preparation.prepare(k, brep, request)?;
                }
                (result, _) => return result,
            }
        }
    }

    /// The shape of the shell's boundary faces (`SmShape(sBreps, sFaces, ...)`) of
    /// `brep`. Worlds that cannot build the real shape (a harness without the B-rep's
    /// cached geometry) defer here instead of failing later.
    fn shell_ray_shape(
        &self,
        kernel: &mut Kernel,
        brep: (crate::topology::BrepId, &Brep),
        faces: &[crate::geom::object::FaceKey],
    ) -> Result<Shape> {
        Shape::new(kernel, &brep, &[], faces, &[], &[])
    }

    /// The topology entity behind a handle the shape solve returned (a vertex, edge
    /// or face of the B-rep), as `LocalCurveSector` reads its classification.
    fn class_entity(&self, object: O) -> Option<crate::EntityRef>;

    /// Classify the incoming line segment at its known intersection
    /// (`pBrep->LocalCurveSector(curve, ivl, orientation, sPC, pRegion)`, unit
    /// `topology.brep_p2`): [`crate::topology::brep::p2::local_curve_sector`] on `brep`
    /// (the sectoring may add missing UV trim curves, as upstream's `const` method does),
    /// the classification's objects mapped by [`ShellRayWorld::class_entity`]. A failure
    /// leaves the region unchanged.
    fn shell_ray_sector(
        &self,
        kernel: &Kernel,
        brep: &mut Brep,
        request: ShellRaySector<'_, O>,
    ) -> ShellRaySectorAttempt
    where
        O: crate::intersect::point_class::ClassObject + 'static,
    {
        let sector = (|| {
            let hit = request.classification.map_objects(&mut |o| {
                self.class_entity(o).ok_or(SolidError::invalid_input(
                    "topology::shell::ShellRayWorld::shell_ray_sector",
                    "intersection without a topology entity",
                ))
            })?;
            let curve = crate::curve::curve::Curve::from(request.curve.clone());
            crate::topology::brep::p2::local_curve_sector(
                kernel,
                brep,
                &curve,
                &request.interval,
                request.orientation,
                &hit,
            )
        })();
        match sector {
            Ok(region) => ShellRaySectorAttempt {
                status: Ok(()),
                region_update: Some(region),
            },
            Err(e) => ShellRaySectorAttempt {
                status: Err(e),
                region_update: None,
            },
        }
    }
}

/// Prepared boundary faces, bounding box, and lazily built ray [`Shape`] of a single shell,
/// shared across repeated ray fires against that unchanged shell (e.g. `nest_shells` and
/// `nest_closed_shells_as_cavities`).
pub struct ShellRayTarget {
    pub brep_id: crate::topology::BrepId,
    pub shell_id: ShellId,
    pub faces: Vec<crate::geom::object::FaceKey>,
    pub bbox: Option<crate::geom::extent3d::Extent3d>,
    pub shape: Option<Shape>,
}

impl ShellRayTarget {
    /// Collect `shell_id`'s distinct boundary faces and their union bounding box once.
    /// The spatial [`Shape`] is deferred until the first ray that passes the box filter.
    pub fn new(
        kernel: &mut Kernel,
        brep: &mut Brep,
        brep_id: crate::topology::BrepId,
        shell_id: ShellId,
    ) -> Result<Self> {
        let faces = ray_faces(kernel, brep, brep_id, shell_id)?;
        let mut bbox = crate::geom::extent3d::Extent3d::new();
        let mut bbox_ok = true;
        for &(_, face) in &faces {
            let mut fb = match crate::query::face::p1::calculate_bounding_box(
                kernel, &mut *brep, face, false,
            ) {
                Ok(fb) if !fb.has_negative_volume() && fb.is_defined() && fb.is_bounded() => fb,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Ok(_) | Err(_) => {
                    bbox_ok = false;
                    break;
                }
            };
            // A fitted procedural definition (`ProceduralSweep`, `ProceduralBlend`) stores a
            // B-spline net approximating the true surface within `def.bound()`, which
            // `calculate_bounding_box` does not include. Expand by that certified bound, or
            // fall back to uncullable (`bbox = None`) if the bound is unavailable or non-finite.
            if let Some(surface) = brep.face(face).ok().and_then(|f| f.surface.as_ref()) {
                if let Some(def) = surface.procedural_definition() {
                    let bound = def.bound();
                    if bound.is_finite() && bound >= 0.0 {
                        fb.expand_absolute(bound);
                    } else {
                        bbox_ok = false;
                        break;
                    }
                } else if surface.net_is_fitted() {
                    bbox_ok = false;
                    break;
                }
            } else {
                bbox_ok = false;
                break;
            }
            if fb.has_negative_volume() || !fb.is_defined() || !fb.is_bounded() {
                bbox_ok = false;
                break;
            }
            bbox = bbox.union(&fb);
        }
        Ok(Self {
            brep_id,
            shell_id,
            faces,
            bbox: bbox_ok.then_some(bbox),
            shape: None,
        })
    }

    /// Whether `point` lies within `tol` of this shell's boundary bounding box (or the box
    /// could not be bounded). Returns `false` when the shell has no boundary faces or `point`
    /// lies strictly outside the bounded box.
    #[must_use]
    pub fn may_contain(&self, point: crate::math::Point3, tol: f64) -> bool {
        if self.faces.is_empty() {
            return false;
        }
        match self.bbox {
            Some(b) => {
                !b.has_negative_volume()
                    && (!tol.is_finite() || tol < 0.0 || b.contains_point(point, tol))
            }
            None => true,
        }
    }

    /// Fire a ray against this prepared shell, building its [`Shape`] at most once and reusing
    /// it across subsequent rays.
    pub fn ray_fire<O, W>(
        &mut self,
        kernel: &mut Kernel,
        brep: &mut Brep,
        world: &W,
        input: ShellRayInput<O>,
    ) -> ShellRayAttempt<O>
    where
        O: crate::geom::solution_array::SolutionObject + crate::intersect::point_class::ClassObject + 'static,
        W: ShellRayWorld<O>,
    {
        ray_fire_inner(
            kernel,
            brep,
            self.brep_id,
            self.shell_id,
            Some((&self.faces, &mut self.shape)),
            world,
            input,
        )
    }
}

/// Fire a sized ray at this shell's distinct boundary faces (`SmShell::RayFire`).
/// Native partial output writes survive an error in the returned attempt.
/// Missing geometry queries are explicit dependency errors.
pub fn ray_fire<O, W>(
    kernel: &mut Kernel,
    brep: &mut Brep,
    brep_id: crate::topology::BrepId,
    shell_id: ShellId,
    world: &W,
    input: ShellRayInput<O>,
) -> ShellRayAttempt<O>
where
    O: crate::geom::solution_array::SolutionObject + crate::intersect::point_class::ClassObject + 'static,
    W: ShellRayWorld<O>,
{
    ray_fire_inner(kernel, brep, brep_id, shell_id, None, world, input)
}

fn ray_fire_inner<O, W>(
    kernel: &mut Kernel,
    brep: &mut Brep,
    brep_id: crate::topology::BrepId,
    shell_id: ShellId,
    cached: Option<(&[crate::geom::object::FaceKey], &mut Option<Shape>)>,
    world: &W,
    input: ShellRayInput<O>,
) -> ShellRayAttempt<O>
where
    O: crate::geom::solution_array::SolutionObject + crate::intersect::point_class::ClassObject + 'static,
    W: ShellRayWorld<O>,
{
    use crate::geom::global_solver::{SolutionRequested, SolverOperation};
    use crate::intersect::point_class::PointClassType;
    use crate::intersect::topology_solver::p2::TopologySolveOptions;
    use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
    use crate::nurbs::b_spline_curve::BSplineCurve;
    use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
    const OP: &str = "topology::shell::ray_fire";
    let mut state = input.state;
    let status = (|| {
        let radius = if let Some(radius) = input.sphere_bound {
            radius
        } else {
            shell_brep(brep, shell_id)?.ok_or_else(|| {
                Failure::new(
                    OP,
                    TopologyFailure::Defect {
                        why: "the shell the ray is fired at is in no region of the B-rep \
                            that stores it; the kernel makes a shell inside a region of \
                            its B-rep and deletes the shell when it leaves the region",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error()
            })?;
            // pBrep->CalculateBoundingBox(sBBox) (unit `query.brep`, default arguments)
            qbrep::calculate_bounding_box(kernel, &mut *brep, BoundingBoxOptions::default())?
                .sphere_bound()
                .radius
        };
        let end = input.start + input.direction * (3.01 * radius);
        let direction = (end - input.start)
            .unitize()
            // SmVector3d::Unitize returns SM_ERR_INVALID_INPUT.
            .map_err(|e| {
                Failure::new(OP, TopologyFailure::ZeroLengthVector)
                    .caused_by(e)
                    .into_error()
            })?;
        let owned_shape;
        let shape: &Shape = if let Some((faces, slot)) = cached {
            if slot.is_none() {
                *slot = Some(world.shell_ray_shape(kernel, (brep_id, &*brep), faces)?);
            }
            slot.as_ref()
                .ok_or_else(|| SolidError::invalid_input(OP, "missing prepared shell shape"))?
        } else {
            let faces = ray_faces(kernel, brep, brep_id, shell_id)?;
            owned_shape = world.shell_ray_shape(kernel, (brep_id, &*brep), &faces)?;
            &owned_shape
        };
        let vectors = [direction];
        let solutions = world.solve_shape_ray(
            &*kernel,
            brep,
            brep_id,
            shape,
            input.start,
            TopologySolveOptions {
                operation: SolverOperation::Rayfire,
                requested: SolutionRequested::All,
                tolerance_3d: input.zone_tolerance,
                best_answer_so_far_sq: BIG_DOUBLE,
                opt_vectors: &vectors,
            },
        )?;
        let mut iter = solutions.as_slice().iter();
        let Some(mut chosen) = iter.next() else {
            state.region = None;
            state
                .classification
                .set_class_object(PointClassType::Unknown, None);
            return Ok(());
        };
        let mut min_distance = chosen.start.solution_value;
        for candidate in iter {
            let distance = candidate.start.solution_value;
            if distance < min_distance - EFF_ZERO_SQRT {
                chosen = candidate;
                min_distance = distance;
            } else if distance - min_distance < EFF_ZERO_SQRT {
                if distance < min_distance {
                    min_distance = distance;
                }
                if candidate.num_variables < chosen.num_variables
                    || (candidate.num_variables == chosen.num_variables
                        && distance < chosen.start.solution_value)
                {
                    chosen = candidate;
                }
            }
        }
        let parameter = chosen.start.solution_value;
        if parameter < -EFF_ZERO {
            state.region = None;
            state
                .classification
                .set_class_object(PointClassType::Unknown, None);
        }
        let tolerance = EFF_ZERO * (1.0 + input.start.max_dimension());
        if parameter < tolerance {
            return Err(SolidError::topology(
                OP,
                TopologyFailure::HitAtRayStart {
                    distance: parameter,
                    tolerance,
                },
            ));
        }
        let object = chosen.objects.first().copied().flatten().ok_or_else(|| {
            Failure::new(
                OP,
                TopologyFailure::Defect {
                    why: "the nearest hit of the ray names no face; the ray solve is \
                        given the shell's faces as its objects and records the face of \
                        every hit it returns",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        state.classification.load_from_intersection(
            input.zone_tolerance,
            object,
            &chosen.start,
            0,
            parameter,
        )?;
        let endpoint = input.start + direction * parameter;
        shell_brep(brep, shell_id)?.ok_or_else(|| {
            Failure::new(
                OP,
                TopologyFailure::Defect {
                    why: "the shell the ray hit is in no region of the B-rep that stores \
                        it; the kernel makes a shell inside a region of its B-rep and \
                        deletes the shell when it leaves the region",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        let curve = BSplineCurve::create_line_segment(3, input.start, endpoint)?;
        let sector = world.shell_ray_sector(
            &*kernel,
            brep,
            ShellRaySector {
                brep: brep_id,
                curve: &curve,
                interval: curve.natural_interval(),
                orientation: OrientType::Opposite,
                classification: &state.classification,
            },
        );
        if let Some(region) = sector.region_update {
            state.region = region;
        }
        sector.status
    })();
    ShellRayAttempt { status, state }
}

// ---- SmShell::IsInnerShellOf ------------------------------------------------------------

/// `FALSE` of an `SmBoolean`.
pub(crate) use crate::error::SM_FALSE;
/// `TRUE` of an `SmBoolean`.
pub(crate) use crate::error::SM_TRUE;
/// `UNSURE` (`2`) of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE;

/// `SmTopologySolver::BrepCurveSolve(pBrep, line, line.GetNaturalInterval(),
/// SM_SO_INTERSECT, SM_SR_ALL, tol, 0.0, NULL, solutions)` on the B-rep's own cache.
pub fn ray_brep_solve(
    k: &Kernel,
    b: &mut Brep,
    line: &crate::curve::curve::Curve,
    tol: f64,
) -> Result<crate::geom::solution_array::SolutionArray<crate::topology::brep_cache::CacheObject>> {
    ray_brep_solve_counted(k, b, line, tol).map(|(solutions, _)| solutions)
}

/// [`ray_brep_solve`] with the solve's count of local solves (not upstream, #26758).
pub fn ray_brep_solve_counted(
    k: &Kernel,
    b: &mut Brep,
    line: &crate::curve::curve::Curve,
    tol: f64,
) -> Result<RaySolve> {
    use crate::geom::attribute::ObjectKey;
    use crate::geom::global_solver::{SolutionRequested, SolverOperation};
    use crate::geom::object::ObjectRef;
    use crate::intersect::topology_solver::p1::{CurveRef, TopologySolver};
    use crate::intersect::topology_solver::p2::TopologySolveOptions;
    use crate::topology::brep_cache::CacheObject;
    let query = crate::query::brep::BrepQuery::of_brep(b);
    let cache = query.cache(k, b)?;
    let identity = query.effective_identity();
    let objects = crate::query::brep::LiveBrepObjects::new(b, &identity, Some(cache))?;
    TopologySolver::brep_curve_solve_counted(
        k,
        &objects,
        Some(CacheObject::Brep),
        CurveRef {
            curve: line,
            handle: CacheObject::Other(ObjectRef {
                type_code: crate::curve::line::Line::TYPE,
                key: ObjectKey(0),
            }),
        },
        &line.natural_interval(),
        TopologySolveOptions {
            operation: SolverOperation::Intersect,
            requested: SolutionRequested::All,
            tolerance_3d: tol,
            best_answer_so_far_sq: 0.0,
            opt_vectors: &[],
        },
    )
}

/// [`is_inner_shell_of`] with a typed three-valued result. `Unsure` is neither
/// true nor false; all query side effects, RNG use and errors are preserved.
///
/// # Errors
/// Those of [`is_inner_shell_of`].
pub fn is_inner_shell_of_tri(
    k: &mut Kernel,
    b: &mut Brep,
    id: ShellId,
    outer: Option<ShellId>,
) -> Result<crate::Tri> {
    crate::Tri::try_from(is_inner_shell_of(k, b, id, outer)?)
}

/// `SmShell::IsInnerShellOf(pOptOuterShell)`: whether shell `id` lies directly inside
/// `outer` (simple parent-child containment, not nested deeper), or with `outer`
/// `None` is an inner shell of the infinite region. `outer` must be a closed face-use
/// shell (`ClosureTraversal` of its first face use; else [`SM_FALSE`]). Rays are cast
/// from three sample points of each face use of the shell (along its normal), or from
/// a wire shell's first edge or a vertex shell's vertex in random directions
/// (ND-1), against the whole B-rep; the first ray whose crossings are
/// all simple face crossings decides, by the stack of shells it exits and enters. (Not
/// upstream) A ray with a crossing past its start that is a limit root decides nothing, and
/// the next sample is tried.
/// Returns [`SM_TRUE`], [`SM_FALSE`] or [`SM_UNSURE`] (no ray decided).
///
/// The random directions and the face samples' dithers come from one generator the call
/// makes from the kernel's seed ([`Kernel::seeded_rng`]); the face uses draw from it in
/// the shell's face-use order, each taking the next draws, so two face uses are not
/// sampled at the same relative places. So the rays, and with them the answer, are a
/// function of the B-rep, the two shells and the seed: the same call on the same body
/// gives the same answer whatever the kernel ran before.
///
/// Upstream ignores the statuses of the closure traversal, the bounding box, the
/// sample points, the ray solve, the classification insert and the crossing face's
/// evaluations. Here (fork 4038552, WR-497) it returns [`SM_UNSURE`] when the closure,
/// the box, the sample points or a crossing face's point or normal cannot be computed,
/// and goes on to the next ray when the ray cannot be solved or classified. A face
/// with no usable sampling iso line contributes no rays. The other faces may still decide.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
/// upstream dereferences null (a wire shell without edge or edge curve, a vertex shell
/// without vertex, a crossing face without surface or face uses); the errors upstream
/// does not ignore; an [`SolidError::Unported`] or cancelled call always propagates.
#[allow(clippy::too_many_lines)] // one upstream routine
pub fn is_inner_shell_of(
    k: &mut Kernel,
    b: &mut Brep,
    id: ShellId,
    outer: Option<ShellId>,
) -> Result<i32> {
    use crate::curve::curve::Curve;
    use crate::curve::line::{BoundedLineOptions, Line};
    use crate::geom::extent1d::Extent1d;
    use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
    use crate::intersect::curve_class::p1::CurveClassification;
    use crate::intersect::curve_class::p4::ClassificationInit;
    use crate::math::{Vec3, EFF_ZERO};
    use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
    use crate::nurbs::knots::Side;
    use crate::topology::brep_cache::CacheObject;
    const OP_ISO: &str = "topology::shell::is_inner_shell_of";
    let null = |reason: &'static str| SolidError::invalid_input(OP_ISO, reason);

    // check state - if given pOptOuterShell needs to be a Faceuse_TYPE shell that is
    // closed
    if let Some(outer) = outer {
        let mut is_closed = false;
        let outer_shell = b.shell(outer)?;
        if outer_shell.is_faceuse_shell() {
            let first = outer_shell.first_faceuse()?;
            // increment and lock any unlocked mark
            let lock = crate::geom::context::MarkLock::new(
                std::slice::from_mut(&mut k.context),
                0,
                ALL_MARKS,
            )?;
            let mut marks = Marks::default();
            let r = match first {
                Some(fu) => crate::topology::topology_traverser::closure_traversal(
                    k, b, &mut marks, fu, &lock, None,
                ),
                // a face-use shell that lists no face use: the caller's outer shell is empty
                None => Err(SolidError::topology(
                    OP_ISO,
                    TopologyFailure::ShellHasNoFaceUses,
                )),
            };
            let mut lock = lock;
            lock.release(std::slice::from_mut(&mut k.context))?;
            match checked(r)? {
                Checked::Value(c) => is_closed = c,
                Checked::Decides => return Ok(SM_UNSURE),
            }
        }
        if !is_closed {
            return Ok(SM_FALSE);
        }
    }

    // get size based on Approx Brep bounding box
    let bbox = checked(qbrep::calculate_bounding_box(
        k,
        &mut *b,
        BoundingBoxOptions {
            approx: true,
            ..BoundingBoxOptions::default()
        },
    ))?;
    let mut bbox = match bbox {
        Checked::Value(x) => x,
        Checked::Decides => return Ok(SM_UNSURE),
    };
    bbox.expand_absolute(1.0);
    let size = 2.0 * bbox.size().length();
    let tol = EFF_ZERO * (1.0 + size);

    // search the faceuses of the shells for likely ray casts (those that hit only faces)
    let smp_cnt = 3u64;
    // this call's own draws, from the start of the seed's sequence: the face uses' sample
    // dithers in face-use order, or a wire or vertex shell's ray directions
    let mut rng = k.seeded_rng();
    let shell = b.shell(id)?.clone();
    let inner_vertex = shell.vertex(b)?;
    let inner_faceuses = shell.get_faceuses()?;
    let inner_wire_edges = wire_edges(k, b, id)?;
    let is_fu_shell = shell.is_faceuse_shell();
    let is_wire_shell = shell.is_wire_shell();
    let is_vertex_shell = shell.is_vertex_shell();

    let mut found_solution = false;
    let cnt = if is_fu_shell { inner_faceuses.len() } else { 1 };
    let mut smp_pv: Vec<Vec3> = Vec::new();
    let mut ii = 0;
    while ii < cnt && !found_solution {
        k.check_cancelled(OP_ISO)?;
        // sPV[0,2,4,...] = point to start ray for each SmpPoint,
        // sPV[1,3,5,...] = direction to run ray for each SmpPoint
        if is_fu_shell {
            let fu = *inner_faceuses
                .get(ii)
                .ok_or_else(|| null("face use index"))?;
            let fu_rec = b.faceuse(fu)?;
            let (f, orientation) = (
                fu_rec.face.ok_or_else(|| null("face use without face"))?,
                fu_rec.orientation,
            );
            // SmFaceuse::GetPointsInFace (which resets its outputs first; a failure
            // here leaves them empty)
            let r = crate::topology::face::p2::points_in_face_drawing(k, b, f, smp_cnt, &mut rng);
            if matches!(
                &r,
                Err(error) if error.failure().is_some_and(|failure| matches!(
                    failure.reason,
                    crate::error::Reason::Topology(TopologyFailure::NoIsoLineCrossesFace)
                ))
            ) {
                ii += 1;
                continue;
            }
            match checked(r)? {
                Checked::Value(points) => {
                    let mut pv = points.pv;
                    if orientation == OrientType::Opposite {
                        for n in pv.iter_mut().skip(1).step_by(2) {
                            *n = -*n;
                        }
                    }
                    smp_pv = pv;
                }
                Checked::Decides => return Ok(SM_UNSURE),
            }
        } else if is_wire_shell {
            let e = *inner_wire_edges
                .first()
                .ok_or_else(|| null("wire shell without edge"))?;
            let edge = b.edge(e)?;
            let ivl = edge.interval;
            let curve = edge
                .curve
                .clone()
                .ok_or_else(|| null("wire edge without curve"))?;
            for jj in 0..smp_cnt {
                // sample the curve and pick varying directions for the vector
                let point = match checked(
                    curve.evaluate_point(k, ivl.evaluate((jj + 1) as f64 / (smp_cnt + 1) as f64)),
                )? {
                    Checked::Value(p) => p,
                    Checked::Decides => return Ok(SM_UNSURE),
                };
                let mut dir = Vec3::new(
                    rng.next_signed_unit(),
                    rng.next_signed_unit(),
                    rng.next_signed_unit(),
                );
                dir = dir.unitize_or_z();
                smp_pv.push(point);
                smp_pv.push(dir);
            }
        } else if is_vertex_shell {
            let v = inner_vertex.ok_or_else(|| null("vertex shell without vertex"))?;
            let point = b.vertex(v)?.point;
            for _ in 0..smp_cnt {
                // pick varying directions for the vector
                let mut dir = Vec3::new(
                    rng.next_signed_unit(),
                    rng.next_signed_unit(),
                    rng.next_signed_unit(),
                );
                dir = dir.unitize_or_z();
                smp_pv.push(point);
                smp_pv.push(dir);
            }
        } else {
            break;
        }

        // for every sample point (a position and a direction vector)
        let mut jj = 0;
        while jj < smp_pv.len() {
            found_solution = true;
            let line_pnt = *smp_pv.get(jj).ok_or_else(|| null("sample point"))?;
            let line_vec = *smp_pv.get(jj + 1).ok_or_else(|| null("sample direction"))?;
            jj += 2;

            // build a ray line
            let line = Curve::from(Line::bounded(
                line_pnt,
                line_vec,
                &Extent1d::from_min_max(0.0, size),
                &BoundedLineOptions {
                    scale: 1.0,
                    dim: 3,
                    ..BoundedLineOptions::default()
                },
            ));

            // intersect line with Brep
            let mut solutions = match checked(ray_brep_solve(k, b, &line, tol))? {
                Checked::Value(s) => s,
                Checked::Decides => continue,
            };

            // keep things simple - only use classifications which have point
            // intersections with faces
            let mut kk = 0;
            // (not upstream) whether the ray's start, its first solution, is still the first
            let mut start_kept = true;
            while kk < solutions.len() {
                let sol = *solutions.get(kk).ok_or_else(|| null("solution index"))?;
                let object = sol.objects.get(1).copied().flatten();
                let is_kind = |kind: ObjectKind| object.is_some_and(|o| o.kind() == kind);

                // keep the first solution - but ignore (by removing from the solutions
                // array) any subseqent wireedge or vertexshell intersections
                let ignore = sol.solution_type == SolutionType::SingleValue
                    && match object {
                        Some(CacheObject::Edge(e)) => crate::topology::edge::is_wire(b, e)?,
                        Some(CacheObject::Vertex(v)) => {
                            crate::topology::vertex::is_shell_vertex(b, v)?
                                || crate::topology::vertex::is_wire_vertex(b, v)?
                        }
                        _ => false,
                    };
                if ignore {
                    start_kept &= kk != 0;
                    // remove this solution (upstream's `continue` then also steps past
                    // the solution that moves into its slot)
                    solutions.remove_at(kk, 1);
                    kk += 1;
                    continue;
                }

                // skip range solutions and intersections with anything but faces
                if sol.solution_type == SolutionType::RangeOfValues
                    || (kk == 0 && is_fu_shell && !is_kind(ObjectKind::Face))
                    || (kk == 0 && is_wire_shell && !is_kind(ObjectKind::Edge))
                    || (kk == 0 && is_vertex_shell && !is_kind(ObjectKind::Vertex))
                    || (kk > 0 && !is_kind(ObjectKind::Face))
                {
                    // skip this solution
                    found_solution = false;
                    break;
                }
                kk += 1;
            }

            // try again
            if !found_solution {
                continue;
            }
            // (not upstream) a limit root past the start: the ray decides nothing, and the
            // next sample is tried
            if limit_crossing(solutions.as_slice(), start_kept) {
                found_solution = false;
                continue;
            }

            // load solution into a CurveClassification
            let line_handle = CacheObject::Other(crate::geom::object::ObjectRef {
                type_code: Line::TYPE,
                key: crate::geom::attribute::ObjectKey(0),
            });
            let mut curve_class = CurveClassification::with_curve(
                k,
                &ClassificationInit {
                    curve: Some(line_handle),
                    interval: line.natural_interval(),
                    uv_curve: None,
                    src_zone_tol_3d: crate::geom::tol::zone_tol3d(k, tol),
                    opt_data_size: 0,
                    is_curve_owned: false,
                    is_curve_current: true,
                    surface1: None,
                    surface2: None,
                    uv_curve2: None,
                    ti: None,
                },
            )?;
            {
                let face_tol_caps = thin_shell_face_tol_caps(b, solutions.as_slice(), tol)?;
                let geometry = RayGeometry {
                    b,
                    line: &line,
                    face_tol_caps,
                };
                let r = curve_class.insert_topology_intersections(
                    k,
                    &geometry,
                    solutions.as_slice(),
                    0,
                );
                if matches!(checked(r)?, Checked::Decides) {
                    continue;
                }
            }

            // when the CurveClassification has only one interval then the ray moved into
            // the infinite region and sailed on out into space - we're done
            if curve_class.size() == 1 {
                // shell is an inner shell of the infinite region
                return Ok(if outer.is_none() { SM_TRUE } else { SM_FALSE });
            }

            // classify by the unbalanced ray/shell crossings
            let mut shell_stack: Vec<Option<ShellId>> = Vec::new();

            // for every classification but the first - it starts on the current faceuse
            for i in 1..curve_class.size() {
                let interval = curve_class.at(i)?;

                // get the face intersection point
                let face = match interval.start.face_object() {
                    Some(CacheObject::Face(f) | CacheObject::Surface(f)) => Some(f),
                    _ => None,
                };
                let uv = interval.start.uv_param();
                let Some(face) = face else {
                    // pFace->GetUpwardFaceuse() on NULL
                    return Err(null("crossing without face"));
                };
                let up = b
                    .face(face)?
                    .faceuse
                    .ok_or_else(|| null("face without face use"))?;
                let down = b
                    .faceuse(up)?
                    .mate
                    .ok_or_else(|| null("face use without mate"))?;
                let up_shell = b.faceuse(up)?.shell;
                let down_shell = b.faceuse(down)?.shell;

                // skip faces which are interior to a single shell
                if up_shell == down_shell {
                    continue;
                }

                // Evaluate the pFace->Surface
                let surface = b
                    .face(face)?
                    .surface
                    .as_ref()
                    .ok_or_else(|| null("crossing face without surface"))?;
                let pv0 = checked(surface.evaluate_point(k, uv))?;
                if matches!(pv0, Checked::Decides) {
                    return Ok(SM_UNSURE);
                }
                let normal = match checked(surface.evaluate_normal(k, uv, Side::Left, Side::Left))?
                {
                    Checked::Value(n) => n,
                    Checked::Decides => return Ok(SM_UNSURE),
                };

                // figure out which shell is being exited and which shell is being
                // entered
                let ordered = if normal.dot(line_vec) < 0.0 {
                    [up_shell, down_shell]
                } else {
                    [down_shell, up_shell]
                };

                // parse the ordered shells into the shell stack
                for s in ordered {
                    if shell_stack.last().is_some_and(|last| *last == s) {
                        // this is a balanced intersection - remove the last stack member
                        shell_stack.pop();
                    } else {
                        // this is an unbalanced intersection - add it to the stack
                        shell_stack.push(s);
                    }
                }
            }

            // check the stack to pick the return value
            if shell_stack.is_empty() {
                // this is an inner shell of the infinite region
                return Ok(if outer.is_none() { SM_TRUE } else { SM_FALSE });
            }

            // when pOptOuterShell == NULL we were testing for an infinite region inner
            // shell
            let Some(outer) = outer else {
                return Ok(SM_FALSE);
            };

            // when pOptOuterShell == sShellStack[0] then this was an inner shell of the
            // given outer shell
            return Ok(if shell_stack.first().copied().flatten() == Some(outer) {
                SM_TRUE
            } else {
                SM_FALSE
            });
        }
        ii += 1;
    }

    // arrive here when no candidate ray produced a simple set of intersections
    Ok(SM_UNSURE)
}
