// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::original_trim` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::invalid;
use super::FilletBody;
use super::FilletObject;
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::blend::fillet_geom::p6::{
    TrimOriginalBody, TrimOriginalSurfacesEnv, TrimOriginalSurfacesMarks,
};
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::context::{MarkLock, MarkType, ALL_MARKS};
use crate::kernel::Kernel;
use crate::topology::{
    brep::{
        p1,
        p3::{seed_records, topology_ref},
    },
    topology_traverser::Entity,
    FaceId,
};

/// `SmFilletGeom::TrimOriginalSurfaces`'s leaking-trim refusal (smlib d657afa).
pub const OP_TRIM_LEAK: &str = "blend::fillet_geom::trim_original_surfaces";

/// Face selections before the subsequent native deletion and merge operations.
#[derive(Debug, Default)]
pub struct OriginalSurfaceSelection {
    /// Intermediate faces selected for retention, in discovery order.
    pub kept: Vec<FaceId>,
    /// Target faces selected for deletion, in discovery order.
    pub deleted: Vec<FaceId>,
}

/// Body-qualified face lists retained across selection and deletion failures.
#[derive(Debug, Default)]
pub struct OriginalSurfaceDeletion {
    /// Selected intermediate faces; actual handles may be invalidated by later edits.
    pub kept: Vec<FilletObject>,
    /// Target faces first, then unkept intermediate faces in owning traversal order.
    /// Deleted handles remain diagnostic identities and must not be dereferenced.
    pub deleted: Vec<FilletObject>,
}

pub struct TrimMarks<'a> {
    pub records: &'a mut crate::topology::topology::NotifyRecords,
    pub fillet_serial: u64,
    pub target_serial: u64,
}
impl TrimMarks<'_> {
    pub fn key(&self, body: TrimOriginalBody, entity: Entity) -> crate::geom::attribute::ObjectKey {
        let entity = match entity {
            Entity::Face(id) => EntityRef::Face(id),
            Entity::Edge(id) => EntityRef::Edge(id),
            Entity::Vertex(id) => EntityRef::Vertex(id),
            Entity::Faceuse(id) => EntityRef::Faceuse(id),
            Entity::Vertexuse(id) => EntityRef::Vertexuse(id),
            Entity::Shell(id) => EntityRef::Shell(id),
        };
        topology_ref(
            match body {
                TrimOriginalBody::Fillet => self.fillet_serial,
                TrimOriginalBody::Target => self.target_serial,
            },
            entity,
        )
        .key
    }
}
impl TrimOriginalSurfacesMarks for TrimMarks<'_> {
    fn is_marked(
        &self,
        k: &Kernel,
        body: TrimOriginalBody,
        entity: Entity,
        mark: MarkType,
    ) -> bool {
        self.records
            .get(&self.key(body, entity))
            .is_some_and(|topology| topology.is_marked(&k.context, mark))
    }
    fn mark(&mut self, k: &Kernel, body: TrimOriginalBody, entity: Entity, mark: MarkType) {
        let key = self.key(body, entity);
        self.records.or_default(key).mark(Some(&k.context), mark);
    }
}
