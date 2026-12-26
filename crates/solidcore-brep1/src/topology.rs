// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::*;
pub(crate) use ::solidcore_geom::topology::*;
pub(crate) use ::solidcore_geometry1::topology::*;
pub(crate) use ::solidcore_geometry3::topology::*;
pub(crate) use ::solidcore_geometry4::topology::*;
pub(crate) use ::solidcore_geometry5::topology::*;
pub(crate) use ::solidcore_geometry6::topology::*;
pub(crate) use ::solidcore_geometry7::topology::*;
pub(crate) use ::solidcore_geometry8::topology::*;
pub(crate) use ::solidcore_geometry10::topology::*;

pub mod brep;
pub(crate) mod brep_constructor {
    pub(crate) use ::solidcore_geometry5::topology::brep_constructor::*;
    pub(crate) use ::solidcore_geometry10::topology::brep_constructor::*;
}
pub mod edge;
pub mod edgeuse;
pub mod face;
pub mod geometry_write;
pub mod integrity;
pub mod loopuse;
pub mod proto_topology;
pub mod shell;
#[allow(clippy::module_inception)]
pub mod topology;
pub mod topology_traverser;
pub mod trimming_tools;
pub mod vertex;
pub mod vertexuse;

pub(crate) use ids::{
    ArenaId, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, RegionId, ShellId,
    VertexId, VertexuseId,
};

use core::marker::PhantomData;
use stamped::{Origin, Stamp, Stamped, WriteLog};
use std::sync::Arc;

use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{Attribute, AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::IdentitySlot;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{USE_DEFAULT, ZONE_TOL_3D};
use crate::geom::vector2d::Point2;
use crate::heal::gap::{EdgeEdgeGap, EdgeFaceGap, VertexEdgeGap, VertexFaceGap};
use crate::math::{Point3, BIG_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::poly::PolyVertexId;
use crate::surface::surface::p2::DropCurveFail;
use crate::surface::surface::Surface;

/// The write stamps of every field of a [`Brep`] ([`Brep::write_stamps`]): equal for
/// two readings exactly when no field was mutably accessed or replaced between them.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WriteStamps([Stamp; 34]);

/// Methods of [`Brep`] that need more than its own crate has.
pub trait BrepInBrep1: Sized {
    fn write_stamps(&self) -> WriteStamps;
}

impl BrepInBrep1 for Brep {
    /// (not upstream) The stamps of every field (see [`stamped`]). Two readings are
    /// equal only when nothing wrote to the B-rep between them: no `*_mut` accessor, no
    /// record added or removed, no setter, no copy put in its place. A mutable access
    /// that changes nothing still counts.
    fn write_stamps(&self) -> WriteStamps {
        // every field, by name: a new field must be stamped to compile
        let Self {
            shells,
            faces,
            loops,
            edges,
            vertices,
            regions,
            infinite_region,
            faceuses,
            loopuses,
            edgeuses,
            vertexuses,
            validate_only,
            tolerance,
            key,
            region_list_head,
            region_order,
            face_list,
            edge_list,
            vertex_list,
            editing_enabled,
            model_size_estimate,
            large_small_size_ratio,
            deleted_surfaces,
            surface_owner_cleared,
            naming,
            locked_bounding_box,
            notify_identity,
            progress_tag,
            removals,
            geometry_owner_keys,
            attributes,
            trim_cover_raises,
            geometry_writes,
            synced_face_caches,
        } = self;
        WriteStamps([
            shells.stamp(),
            faces.stamp(),
            loops.stamp(),
            edges.stamp(),
            vertices.stamp(),
            regions.stamp(),
            infinite_region.stamp(),
            faceuses.stamp(),
            loopuses.stamp(),
            edgeuses.stamp(),
            vertexuses.stamp(),
            validate_only.stamp(),
            tolerance.stamp(),
            key.stamp(),
            region_list_head.stamp(),
            region_order.stamp(),
            face_list.stamp(),
            edge_list.stamp(),
            vertex_list.stamp(),
            editing_enabled.stamp(),
            model_size_estimate.stamp(),
            large_small_size_ratio.stamp(),
            deleted_surfaces.stamp(),
            surface_owner_cleared.stamp(),
            naming.stamp(),
            locked_bounding_box.stamp(),
            notify_identity.stamp(),
            progress_tag.stamp(),
            removals.stamp(),
            geometry_owner_keys.stamp(),
            attributes.stamp(),
            trim_cover_raises.stamp(),
            geometry_writes.stamp(),
            synced_face_caches.stamp(),
        ])
    }
}

/// Methods of [`Brep`] that need more than its own crate has.
pub trait BrepInBrep1Part2: Sized {
    fn use_arena_naming(&mut self) -> Result<()>;
    fn with_rollback_on_write<T>(
        &mut self,
        edit: impl FnOnce(BrepEdit<'_>) -> Result<T>,
        keep: impl FnOnce(&Result<T>) -> bool,
    ) -> Result<T>;
    fn with_rollback_untouched<T>(
        &mut self,
        edit: impl FnOnce(&mut Brep) -> Result<T>,
        keep: impl FnOnce(&Result<T>) -> bool,
    ) -> Result<T>;
    #[must_use]
    fn attributed_entities(&self) -> Vec<EntityRef>;
    fn refresh_cached_topology(&mut self);
    fn add_loop(&mut self, face: FaceId, edges: Vec<LoopEdge>) -> Result<LoopId>;
}

impl BrepInBrep1Part2 for Brep {
    /// Relabels geometry owned by this B-rep's own topology records under
    /// [`NamingScheme::Arena`] ([`brep_cache::arena_identity`]), preserving shared or
    /// unowned geometry and syncing face surface tolerances. An edge use's own UV trim
    /// curve takes the edge use's notification identity, the arena scheme's name for an
    /// edge use (`edgeuse::p1::owner_ref`, `check_brep`).
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling face, edge or edge use id (none in
    /// practice).
    fn use_arena_naming(&mut self) -> Result<()> {
        let edges: Vec<EdgeId> = self.edges.ids().collect();
        for edge in edges {
            let entity = EntityRef::Edge(edge);
            let arena = brep_cache::arena_identity(brep_cache::CacheObject::Edge(edge));
            let notify = loopuse::notify_ref(entity);
            let proven = self.geometry_owner_key(entity);
            let rebound = self.edge_mut(edge)?.curve.as_mut().is_some_and(|curve| {
                let matched = curve.owner().is_some_and(|o| {
                    o == arena
                        || (o.key, o.type_code) == (notify.key, notify.type_code)
                        || Some(o) == proven
                });
                if matched {
                    curve.set_owner(Some(arena), None);
                }
                matched
            });
            if rebound {
                self.set_geometry_owner_key(entity, Some(arena));
            }
        }
        let uses: Vec<EdgeuseId> = self.edgeuses.ids().collect();
        for eu in uses {
            let entity = EntityRef::Edgeuse(eu);
            let notify = loopuse::notify_ref(entity);
            let proven = self.geometry_owner_key(entity);
            let rebound = self
                .edgeuse_mut(eu)?
                .uv_trim_curve
                .as_mut()
                .is_some_and(|curve| {
                    let matched = curve
                        .owner()
                        .is_some_and(|o| o == notify || Some(o) == proven);
                    if matched {
                        curve.set_owner(Some(notify), None);
                    }
                    matched
                });
            if rebound {
                self.set_geometry_owner_key(entity, Some(notify));
            }
        }
        let faces: Vec<FaceId> = self.faces.ids().collect();
        for face in faces {
            let entity = EntityRef::Face(face);
            let arena = brep_cache::arena_identity(brep_cache::CacheObject::Face(face));
            let notify = loopuse::notify_ref(entity);
            let proven = self.geometry_owner_key(entity);
            let rebound = self
                .face_mut(face)?
                .surface
                .as_mut()
                .is_some_and(|surface| {
                    let matched = surface
                        .owner()
                        .is_some_and(|o| o == arena || o == notify || Some(o) == proven);
                    if matched {
                        surface.set_owner(Some(arena));
                    }
                    matched
                });
            if rebound {
                self.set_geometry_owner_key(entity, Some(arena));
                self.sync_face_surface_tolerance(face)?;
            }
        }
        *self.naming = NamingScheme::Arena;
        Ok(())
    }

    /// [`Brep::with_rollback`] for a query whose only writes are its lazy edits (UV trim
    /// curves, gap caches, an edge tolerance raised by a classification, the trimmed cache's
    /// tolerance growth), copy on write (not upstream): `edit` reads the B-rep through
    /// [`BrepEdit`], whose only mutable access, [`BrepEdit::edit`], takes the snapshot the
    /// first time it is called, before anything is written. A refused or panicking `edit` puts
    /// back that snapshot, so the B-rep is again exactly the one that came in, as
    /// [`Brep::with_rollback`] leaves it; one that wrote nothing has nothing to put back and
    /// took no snapshot.
    ///
    /// # Errors
    ///
    /// `edit`'s, among them those of [`Brep::snapshot`] at its first write, with nothing
    /// changed.
    fn with_rollback_on_write<T>(
        &mut self,
        edit: impl FnOnce(BrepEdit<'_>) -> Result<T>,
        keep: impl FnOnce(&Result<T>) -> bool,
    ) -> Result<T> {
        use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
        let mut saved = None;
        let run = catch_unwind(AssertUnwindSafe(|| {
            edit(BrepEdit {
                brep: &mut *self,
                saved: Some(&mut saved),
            })
        }));
        match run {
            Ok(r) => {
                if !keep(&r) {
                    if let Some(saved) = saved {
                        self.restore(saved);
                    }
                }
                r
            }
            Err(p) => {
                if let Some(saved) = saved {
                    self.restore(saved);
                }
                resume_unwind(p)
            }
        }
    }

    /// [`Brep::with_rollback`] that leaves the B-rep itself untouched until `keep` takes
    /// the result: `edit` runs on its exact copy ([`Brep::snapshot`], the surfaces' caches
    /// starting empty), and a refused or panicking edit puts back the B-rep that came in,
    /// with the caches it had (none built by `edit`). A kept edit leaves the copy, its
    /// caches built by `edit` alone. Not upstream: an operation that queries the B-rep
    /// before it edits it (and so builds caches on it, which later readers observe through
    /// the cache slots) leaves nothing of itself on a refusal.
    ///
    /// # Errors
    ///
    /// Those of [`Brep::snapshot`], before `edit` runs and with nothing changed; `edit`'s.
    fn with_rollback_untouched<T>(
        &mut self,
        edit: impl FnOnce(&mut Brep) -> Result<T>,
        keep: impl FnOnce(&Result<T>) -> bool,
    ) -> Result<T> {
        use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
        let mut saved = self.snapshot()?;
        // the copy is edited; the B-rep itself is kept aside as it came in
        std::mem::swap(self, &mut saved.0);
        match catch_unwind(AssertUnwindSafe(|| edit(&mut *self))) {
            Ok(r) => {
                if !keep(&r) {
                    self.restore(saved);
                }
                r
            }
            Err(p) => {
                self.restore(saved);
                resume_unwind(p)
            }
        }
    }

    /// Every live entity carrying at least one attribute, in identity order.
    #[must_use]
    fn attributed_entities(&self) -> Vec<EntityRef> {
        self.attributes
            .attributed_objects()
            .into_iter()
            .filter_map(loopuse::entity_of_notify_key)
            .filter(|&e| self.is_live_entity(e))
            .collect()
    }

    /// Rewrites the port's cached topology fields from the links upstream reads them
    /// through (not an upstream port: upstream stores none of them). [`Edge::vertices`]
    /// from the edge uses ([`edge::start_end_vertices`], `GetStartVertex` /
    /// `GetEndVertex`); [`Face::shell`] from the primary face use (`GetShell`);
    /// [`Face::loops`] from the primary face use's loop uses; [`Loop::face`] through the
    /// primary loop use and its face use (`GetFace`); [`Loop::edges`] from the primary
    /// loop use's edge-use cycle; [`Shell::faces`] from the shell's face uses. The public
    /// operations call it before they return, so the fields are true for their callers;
    /// topology edits inside an operation maintain only the use links. Only these
    /// fields change, and never a result: a field whose links are missing or cannot be
    /// read keeps its value.
    fn refresh_cached_topology(&mut self) {
        use crate::topology::integrity as derive;
        let ids: Vec<EdgeId> = self.edges.ids().collect();
        for e in ids {
            let has_uses = self.edges.get(e).is_some_and(|r| !r.edgeuses.is_empty());
            if !has_uses {
                continue;
            }
            if let Ok((Some(start), Some(end))) = edge::start_end_vertices(self, e) {
                if let Ok(r) = self.edge_mut(e) {
                    r.vertices = [start, end];
                }
            }
        }
        let ids: Vec<FaceId> = self.faces.ids().collect();
        for f in ids {
            let shell = derive::derived_face_shell(self, f);
            let loops = derive::derived_face_loops(self, f);
            if let Ok(r) = self.face_mut(f) {
                if let Some(shell) = shell {
                    r.shell = shell;
                }
                if let Some(loops) = loops {
                    r.loops = loops;
                }
            }
        }
        let ids: Vec<LoopId> = self.loops.ids().collect();
        for l in ids {
            let face = derive::derived_loop_face(self, l);
            let edges = derive::derived_loop_edges(self, l);
            if let Some(r) = self.loops.get_mut(l) {
                if let Some(face) = face {
                    r.face = face;
                }
                if let Some(edges) = edges {
                    r.edges = edges;
                }
            }
        }
        let ids: Vec<ShellId> = self.shells.ids().collect();
        for s in ids {
            if let Some(faces) = derive::derived_shell_faces(self, s) {
                if let Some(r) = self.shells.get_mut(s) {
                    r.faces = faces;
                }
            }
        }
    }

    /// Adds a loop to `face` from edges in traversal order. Every edge must exist and
    /// consecutive uses must share a vertex, closing back to the first. An edge's ends
    /// are read through its edge and vertex uses (`GetVertices`) when those name both
    /// ends, and from its creation-time [`Edge::vertices`] otherwise (a builder edge from
    /// [`Brep::add_edge`], before its uses are linked), so a loop built mid-operation
    /// never reads a stale pair.
    fn add_loop(&mut self, face: FaceId, edges: Vec<LoopEdge>) -> Result<LoopId> {
        const OP: &str = "topology::Brep::add_loop";
        if self.faces.get(face).is_none() {
            return Err(not_found(OP, face));
        }
        let mut ends = Vec::with_capacity(edges.len());
        for use_ in &edges {
            let e = self
                .edges
                .get(use_.edge)
                .ok_or_else(|| not_found(OP, use_.edge))?;
            // through the uses once they name both ends; a builder edge (no edge uses,
            // or edge uses whose vertex uses are not linked yet) has only its pair
            let [a, b] = match edge::start_end_vertices(self, use_.edge) {
                Ok((Some(a), Some(b))) => [a, b],
                _ => e.vertices,
            };
            ends.push(if use_.forward { (a, b) } else { (b, a) });
        }
        let closes = ends
            .iter()
            .zip(ends.iter().cycle().skip(1))
            .all(|(cur, next)| cur.1 == next.0);
        if ends.is_empty() || !closes {
            return Err(SolidError::InvalidInput {
                operation: OP,
                reason: "loop edges do not close",
            });
        }
        let id = self.loops.insert(Loop {
            face,
            edges,
            loopuse: None,
        })?;
        self.faces
            .get_mut(face)
            .ok_or_else(|| not_found(OP, face))?
            .loops
            .push(id);
        Ok(id)
    }
}
