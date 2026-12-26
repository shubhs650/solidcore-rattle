// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::brep::p5::*;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{MarkLock, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::ZONE_TOL_3D;
use crate::kernel::Kernel;
use crate::math::{max2, Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::brep::p1::SetRegionVoidType;
use crate::topology::brep::p2 as brep_p2;
use crate::topology::face::p4 as face_p4;
use crate::topology::VertexuseId;
use crate::topology::{
    vertex, Brep, EdgeId, FaceId, FaceuseId, LoopId, RegionId, ShellId, VertexId,
};
use std::collections::{BTreeMap, BTreeSet};

/// The existing topology notification environment: real records, attributes,
/// context and entity-to-object mapping, shared with edge editing.
pub(crate) use crate::topology::edge::NotifyEnv as EditNotifyEnv;
pub fn brep_faces(b: &Brep) -> Result<Vec<FaceId>> {
    crate::topology::brep::p1::faces(b, None)
}
pub fn brep_edges(b: &Brep) -> Result<Vec<EdgeId>> {
    crate::topology::brep::p1::edges(b, None)
}
pub fn brep_vertices(b: &Brep) -> Result<Vec<VertexId>> {
    crate::topology::brep::p1::vertices(b, None)
}

/// Not upstream (#22596): the geometry of a B-rep before a temporary move away, and its content
/// after it, which the move back sets back ([`transform_temporarily`]): each vertex's point,
/// each edge's curve and each face's surface, by the entity, where they have a content digest
/// ([`crate::geom::content`]) and, for a surface, keep no definition (which moves with its
/// net). The move back sets an entity back to its geometry from before the
/// move away where its geometry is still bit for bit what the move away made it: the operation
/// in between did not change it, so the move back would only round it once more. The round trip
/// then leaves it bit for bit as it was, as at the origin, where the operands do not move.
/// Elsewhere the move back transforms as any move.
pub struct KeptGeometry {
    pub vertices: BTreeMap<VertexId, (Vec3, Vec3)>,
    pub curves: BTreeMap<
        EdgeId,
        (
            crate::curve::curve::CurveKind,
            crate::geom::content::ContentId,
        ),
    >,
    pub surfaces: BTreeMap<
        FaceId,
        (
            crate::surface::surface::SurfaceKind,
            crate::geom::content::ContentId,
        ),
    >,
}

impl KeptGeometry {
    /// The geometry of `b` before the move away, with no content after it yet.
    pub fn before(b: &Brep) -> Result<Self> {
        let mut kept = Self {
            vertices: BTreeMap::new(),
            curves: BTreeMap::new(),
            surfaces: BTreeMap::new(),
        };
        for vertex in brep_vertices(b)? {
            let point = b.vertex(vertex)?.point;
            kept.vertices.insert(vertex, (point, point));
        }
        for edge in brep_edges(b)? {
            if let Some(curve) = b.edge(edge)?.curve.as_ref() {
                if let Some(id) = curve.content_id() {
                    kept.curves.insert(edge, (curve.kind().clone(), id));
                }
            }
        }
        for face in brep_faces(b)? {
            // (a surface with a kept definition moves with its net and is not set back)
            if let Some(surface) = b
                .face(face)?
                .surface
                .as_ref()
                .filter(|s| !s.keeps_definition())
            {
                if let Some(id) = surface.content_id() {
                    kept.surfaces.insert(face, (surface.kind().clone(), id));
                }
            }
        }
        Ok(kept)
    }

    /// `self` with the content of `b`'s geometry after the move away: an entity the move away
    /// gave no content or removed is not kept.
    pub fn after(mut self, b: &Brep) -> Self {
        let mut vertices = BTreeMap::new();
        for (vertex, (before, _)) in std::mem::take(&mut self.vertices) {
            if let Ok(v) = b.vertex(vertex) {
                vertices.insert(vertex, (before, v.point));
            }
        }
        let mut curves = BTreeMap::new();
        for (edge, (before, _)) in std::mem::take(&mut self.curves) {
            let id = b
                .edge(edge)
                .ok()
                .and_then(|e| e.curve.as_ref()?.content_id());
            if let Some(id) = id {
                curves.insert(edge, (before, id));
            }
        }
        let mut surfaces = BTreeMap::new();
        for (face, (before, _)) in std::mem::take(&mut self.surfaces) {
            let id = b
                .face(face)
                .ok()
                .and_then(|f| f.surface.as_ref()?.content_id());
            if let Some(id) = id {
                surfaces.insert(face, (before, id));
            }
        }
        Self {
            vertices,
            curves,
            surfaces,
        }
    }
}
