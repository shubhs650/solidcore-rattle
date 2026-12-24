// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p1` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use std::collections::BTreeMap;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::{SideOpen, TopologyFailure};
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::sag_is_kind_of;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::{with_mark_lock, MarkType, ALL_MARKS};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::nurbs::knots::Side;
use crate::query::brep as qbrep;
use crate::surface::surface::p2::{BlendEndType, CurvatureType, DerivSurfDefinition};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, AttributeFilter};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse;
use crate::topology::topology::Topology;
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{
    Brep, BrepEdit, EdgeId, EdgeuseId, FaceId, LoopId, RegionId, ShellId, VertexId, VertexuseId,
};

// `SmBoolean` `TRUE` / `FALSE`.
use crate::error::SM_FALSE as FALSE;
use crate::error::SM_TRUE as TRUE;

pub const OP: &str = "topology::brep::p1";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

// ---- SmBrep members (SmBrep.h inline functions) -----------------------------------------

impl Brep {
    /// `GetThisModelSizeEstimate`: the B-rep's model size estimate; with
    /// `chase_defaults` (upstream default `TRUE`) a stored [`tol::USE_DEFAULT`] is
    /// replaced by the kernel's configured default, the context's estimate
    /// (`m_cpContext->GetThisModelSizeEstimate()`, the kernel context). No operation
    /// on a B-rep writes that default: it is what the caller configured.
    #[must_use]
    pub fn this_model_size_estimate(&self, k: &Kernel, chase_defaults: bool) -> f64 {
        if !chase_defaults {
            *self.model_size_estimate
        } else if *self.model_size_estimate == tol::USE_DEFAULT {
            k.context.this_model_size_estimate(k)
        } else {
            *self.model_size_estimate
        }
    }

    /// `GetThisLargeSmallSizeRatio`: as [`Brep::this_model_size_estimate`] for the
    /// large/small size ratio (the kernel's system ratio when the context has none).
    #[must_use]
    pub fn this_large_small_size_ratio(&self, k: &Kernel, chase_defaults: bool) -> f64 {
        if !chase_defaults {
            *self.large_small_size_ratio
        } else if *self.large_small_size_ratio == tol::USE_DEFAULT {
            // SmContext::GetThisLargeSmallSizeRatio
            let ratio = k.context.stored_large_small_size_ratio();
            if ratio == tol::USE_DEFAULT {
                k.tolerances.large_small_size_ratio
            } else {
                ratio
            }
        } else {
            *self.large_small_size_ratio
        }
    }

    /// `SetThisModelSizeEstimate` (upstream default `SM_USE_DEFAULT`): stores the
    /// estimate and sets the B-rep tolerance to [`tol::size_estimate_to_zone_tol_3d`]
    /// of it; returns that tolerance. The estimate is this B-rep's alone: the kernel
    /// context keeps what its caller configured (upstream passes the estimate on to
    /// the B-rep's context, which there is one model's; the kernel context here is
    /// every B-rep's, so a write to it would change what the other B-reps answer).
    pub fn set_this_model_size_estimate(&mut self, model_size_estimate: f64) -> f64 {
        *self.model_size_estimate = model_size_estimate;
        *self.tolerance = tol::size_estimate_to_zone_tol_3d(*self.model_size_estimate);
        *self.tolerance
    }

    /// `SetThisLargeSmallSizeRatio` (upstream default `SM_USE_DEFAULT`): stores the
    /// ratio, on this B-rep alone (see [`Brep::set_this_model_size_estimate`]).
    pub fn set_this_large_small_size_ratio(&mut self, large_small_size_ratio: f64) {
        *self.large_small_size_ratio = large_small_size_ratio;
    }

    /// `SetInfiniteRegion`: makes `region` the infinite region (the raw member write;
    /// [`reset_infinite_region`] does the bookkeeping).
    pub fn set_infinite_region(&mut self, region: Option<RegionId>) {
        self.set_infinite_region_record(region);
    }

    /// `m_pFaceListHead`: the faces in list order.
    #[must_use]
    pub fn face_list(&self) -> &[FaceId] {
        &self.face_list
    }

    /// `m_pEdgeListHead`: the edges in list order.
    #[must_use]
    pub fn edge_list(&self) -> &[EdgeId] {
        &self.edge_list
    }

    /// `m_pVertexListHead`: the vertices in list order.
    #[must_use]
    pub fn vertex_list(&self) -> &[VertexId] {
        &self.vertex_list
    }

    /// Reorders the face list (an importer's friend write): `order` must hold every
    /// face record exactly once.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] otherwise.
    pub fn set_face_list(&mut self, order: Vec<FaceId>) -> Result<()> {
        check_order(&order, self.faces.ids())?;
        *self.face_list = order;
        Ok(())
    }

    /// Reorders the edge list (an importer's friend write): `order` must hold every
    /// edge record exactly once.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] otherwise.
    pub fn set_edge_list(&mut self, order: Vec<EdgeId>) -> Result<()> {
        check_order(&order, self.edges.ids())?;
        *self.edge_list = order;
        Ok(())
    }

    /// Reorders the vertex list (an importer's friend write): `order` must hold every
    /// vertex record exactly once.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] otherwise.
    pub fn set_vertex_list(&mut self, order: Vec<VertexId>) -> Result<()> {
        check_order(&order, self.vertices.ids())?;
        *self.vertex_list = order;
        Ok(())
    }

    /// The head of the B-rep's region list (`SmOwningTopology::m_pList`), `None` for
    /// the first region record.
    #[must_use]
    pub const fn region_list_head(&self) -> Option<RegionId> {
        *self.region_list_head.inner()
    }

    /// Sets the head of the B-rep's region list (the friend write `m_pList = ..`). The
    /// circular link order is kept: later appends go before the new head.
    pub fn set_region_list_head(&mut self, region: Option<RegionId>) {
        let mut order = self.region_links();
        if let Some(pos) = region.and_then(|r| order.iter().position(|&x| x == r)) {
            order.rotate_left(pos);
        }
        *self.region_order = order;
        *self.region_list_head = region;
    }

    /// The regions on the list in link order from `Brep::region_order`'s start
    /// (not rotated to the head): the recorded order, then the appended regions.
    pub fn region_links(&self) -> Vec<RegionId> {
        let on = |r: RegionId| self.regions.get(r).is_some_and(|x| x.in_brep);
        let mut order: Vec<RegionId> = self
            .region_order
            .iter()
            .copied()
            .filter(|&r| on(r))
            .collect();
        for (id, r) in self.regions.iter() {
            if r.in_brep && !order.contains(&id) {
                order.push(id);
            }
        }
        order
    }

    /// Records the current link order (rotated to the head) as `Brep::region_order`.
    pub fn fix_region_order(&mut self) {
        let mut order = self.region_links();
        if let Some(pos) = self
            .region_list_head
            .and_then(|r| order.iter().position(|&x| x == r))
        {
            order.rotate_left(pos);
        }
        *self.region_order = order;
    }

    /// `AddDeletedSurface`: keeps a surface removed from the B-rep until the operation
    /// ends (the list is created on first use upstream).
    pub fn add_deleted_surface(&mut self, surface: Surface) {
        self.deleted_surfaces.push(surface);
    }

    /// `m_pDeletedSurfaces`: the surfaces kept by [`Brep::add_deleted_surface`], in
    /// order.
    #[must_use]
    pub fn deleted_surfaces(&self) -> &[Surface] {
        &self.deleted_surfaces
    }
}

/// Whether `order` is a permutation of the live arena ids `live` (records removed by
/// `topology.brep_p4`'s deletions leave gaps in the id range).
fn check_order<I: crate::topology::ArenaId>(
    order: &[I],
    live: impl Iterator<Item = I>,
) -> Result<()> {
    let mut seen: BTreeMap<u32, bool> = live.map(|id| (id.index(), false)).collect();
    for id in order {
        match seen.get_mut(&id.index()) {
            Some(s) if !*s => *s = true,
            _ => return Err(null("list order is not a permutation of the records")),
        }
    }
    if order.len() != seen.len() {
        return Err(null("list order is not a permutation of the records"));
    }
    Ok(())
}
