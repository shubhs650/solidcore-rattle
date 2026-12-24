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
use crate::topology::topology_traverser as tt;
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

// ---- TurnToNURBS --------------------------------------------------------------------------------

/// Whether `s` is a kind of `SmBSplineSurface` (`SM_CAST_PTR(SmBSplineSurface, ..)`).
/// The B-spline part of a B-spline kind surface with its NURB
/// (`GetOrCreateGwNurbPointer`, which calls the kind's virtual `MakeNurb` when the
/// NURB is missing): borrowed when present; else a cone's, sphere's, torus's or surface
/// of revolution's is made and kept on the surface, as upstream keeps it, and an
/// extrusion's is made on a copy (nothing observable differs). A `MakeNurb` that fails leaves the
/// NULL NURB, as upstream's ignored status does; `None` for another kind.
///
/// # Errors
///
/// [`SolidError::Unported`] from a surface of revolution's `MakeNurb`.
pub fn with_nurb<'a>(k: &Kernel, s: &'a Surface) -> Result<Option<Cow<'a, BSplineSurface>>> {
    // a cone, sphere, torus or surface of revolution makes its NURB on the surface and
    // keeps it (`Surface::kind_with_nurb`, status ignored)
    if let Some(base) = s.revolution_base_with_nurb(k)? {
        return Ok(Some(Cow::Borrowed(base)));
    }
    Ok(match s.kind() {
        SurfaceKind::BSpline(x) => Some(Cow::Borrowed(x)),
        // (the fork's SmProceduralBlend: `new SmBSplineSurface(*pBSS)` slices it to its net)
        SurfaceKind::ProceduralBlend(x) => Some(Cow::Borrowed(x.net())),
        // (the fork's SmBallPatch is an SmBSplineSurface too: its net)
        SurfaceKind::BallPatch(x) => Some(Cow::Borrowed(x.net())),
        SurfaceKind::Plane(x) => Some(x.base_for_query()),
        SurfaceKind::SurfOfExtrusion(x) => {
            if x.base().gw_nurb().is_some() {
                Some(Cow::Borrowed(x.base()))
            } else {
                let mut tmp = x.as_ref().clone();
                match tmp.make_nurb(k) {
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Ok(()) | Err(_) => {}
                }
                Some(Cow::Owned(tmp.base().clone()))
            }
        }
        _ => None,
    })
}
