// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p3` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeHandle, ObjectKey};
use crate::geom::context::{
    is_reserved_key, Context, IdentitySlot, MarkLock, MarkType, ALL_MARKS, MAX_BREP_SERIAL,
    TOPOLOGY_KEY_BASE,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p1::OffsetParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1;
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edge;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology as topo;
use crate::topology::{
    vertex, vertexuse, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId,
    LoopuseStart, Region, RegionId, ShellId, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

// ---- the B-rep's own lists (SmOwningTopology::Remove on its list heads) ------------------

impl Brep {
    /// Removes `f` from the face list (`m_pFaceListHead->Remove`, also what deleting
    /// the face does through `~SmTopology`).
    pub fn remove_from_face_list(&mut self, f: FaceId) {
        crate::topology::remove_listed(&mut self.face_list, f);
    }

    /// Removes `e` from the edge list (`~SmTopology` of a deleted edge).
    pub fn remove_from_edge_list(&mut self, e: EdgeId) {
        crate::topology::remove_listed(&mut self.edge_list, e);
    }

    /// Removes `v` from the vertex list (`~SmTopology` of a deleted vertex).
    pub fn remove_from_vertex_list(&mut self, v: VertexId) {
        crate::topology::remove_listed(&mut self.vertex_list, v);
    }

    /// `PreInsert(pRegion)` on the B-rep's region list: the region joins the list as
    /// its new head.
    pub fn pre_insert_region(&mut self, r: RegionId) -> Result<()> {
        self.fix_region_order();
        self.region_order.retain(|&x| x != r);
        self.region_order.insert(0, r);
        self.region_mut(r)?.in_brep = true;
        *self.region_list_head = Some(r);
        Ok(())
    }

    /// `PostInsert(pRegion)` on the B-rep's region list: the region joins the list at
    /// its end (it becomes the head of an empty list).
    pub fn post_insert_region(&mut self, r: RegionId) -> Result<()> {
        let empty = !self.regions.iter().any(|(_, x)| x.in_brep);
        self.fix_region_order();
        self.region_order.retain(|&x| x != r);
        self.region_order.push(r);
        self.region_mut(r)?.in_brep = true;
        if empty {
            *self.region_list_head = Some(r);
        }
        Ok(())
    }
}

// ---- unported callees -----------------------------------------------------------------------

// ---- shells and regions (topology.shell) ----------------------------------------------------

// `SmBoolean` `TRUE`.
use crate::error::SM_TRUE as TRUE;
