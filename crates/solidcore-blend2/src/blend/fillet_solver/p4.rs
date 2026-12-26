// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_solver::p4::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use super::p2::SolverErrorObject;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletGeomType;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_intersector::{FilletIntersector, StepSolve as StepSolveFlags};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::edgeuse::p3::{self as edgeuse_p3, BinormalOptions};
use crate::topology::{Brep, EdgeId, EdgeuseId, VertexuseId};

/// `sDeletePnts`: the points this call allocates. Append-only, so a [`TsRef::Local`]
/// stays valid for the whole call (as upstream's pointers until `sObjs` deletes them).
#[derive(Debug, Clone, Default)]
pub struct TsectStore {
    pub local: Vec<TsectPnt>,
}

impl TsectStore {
    /// `new SmTsectPnt` + `sDeletePnts.Add`: stores `point` and returns its handle.
    pub fn alloc(&mut self, point: TsectPnt) -> TsRef {
        self.local.push(point);
        TsRef::Local(self.local.len() - 1)
    }

    /// `*pTsectPnt`.
    pub fn get<'a>(&'a self, fillets: &'a FilletBrep, r: TsRef) -> Result<&'a TsectPnt> {
        match r {
            TsRef::Vertexuse(vu) => Ok(fillets.fillet_vertexuse(vu)?.tsect_pnt()),
            TsRef::Local(i) => self
                .local
                .get(i)
                .ok_or_else(|| invalid("local intersection point out of range")),
        }
    }

    /// `*pTsectPnt`, for an in-place write (it lands in the vertex use for a rail-end
    /// point, as upstream's write through the pointer does).
    pub fn get_mut<'a>(
        &'a mut self,
        fillets: &'a mut FilletBrep,
        r: TsRef,
    ) -> Result<&'a mut TsectPnt> {
        match r {
            TsRef::Vertexuse(vu) => Ok(fillets.fillet_vertexuse_mut(vu)?.tsect_pnt_mut()),
            TsRef::Local(i) => self
                .local
                .get_mut(i)
                .ok_or_else(|| invalid("local intersection point out of range")),
        }
    }

    /// Copies of the points `refs` names, in order (for a callee that takes the array
    /// of points; write them back with [`TsectStore::write_back`]).
    pub fn snapshot(&self, fillets: &FilletBrep, refs: &[TsRef]) -> Result<Vec<TsectPnt>> {
        refs.iter()
            .map(|r| self.get(fillets, *r).cloned())
            .collect()
    }

    /// Writes `points` (a [`TsectStore::snapshot`] of `refs`, possibly changed) back
    /// to the storage each handle names, in order (a handle listed twice gets its last
    /// value; upstream's two pointers would alias one point).
    pub fn write_back(
        &mut self,
        fillets: &mut FilletBrep,
        refs: &[TsRef],
        points: &[TsectPnt],
    ) -> Result<()> {
        if refs.len() != points.len() {
            return Err(invalid("intersection point snapshot length changed"));
        }
        for (r, p) in refs.iter().zip(points) {
            *self.get_mut(fillets, *r)? = p.clone();
        }
        Ok(())
    }
}

/// The locals of `CalcFilletGeom` that live across the chunks.
#[derive(Debug, Clone)]
pub struct CalcState {
    // ---- C1: setup (:1499-1553) ------------------------------------------------------
    /// `pEdgeCurve`: the edge's curve (a kind derived from `SmBSplineCurve`, checked
    /// with [`bspline_curve_cast`]); virtual calls go through [`Curve`].
    pub edge_curve: Curve,
    /// `sIvl = pEdge->GetInterval()`.
    pub ivl: Extent1d,
    /// `sPVSt`: position and first derivative at `sIvl.GetMin()`.
    pub pv_start: [Vec3; 2],
    /// `sPVEn`: position and first derivative at `sIvl.GetMax()`.
    pub pv_end: [Vec3; 2],
    /// `pBaseSrf1`, `pBaseSrf2`: copies of `GetSurface(i)->GetBaseSurface()` taken at
    /// the start (upstream holds the pointers; nothing in the call replaces a base).
    pub base_surfaces: [Surface; 2],
    /// `pFilletGeom0 = m_vFilletGeoms[0]`.
    pub geom0: FilletGeomId,
    /// `bSplitOriginalFillet = pFilletGeom0->GetSplitFlag()`.
    pub split_original_fillet: bool,
    /// `pSplitTsectPnt` (`NULL` until a G1-knot point at the split parameter is made).
    pub split_tsect_pnt: Option<TsRef>,
    // ---- C1/C2: the point list (:1582-1920) ------------------------------------------
    /// `sDeletePnts` (the points this call allocates).
    pub store: TsectStore,
    /// `sTsectPnts`.
    pub tsect_pnts: Vec<TsRef>,
    /// `bDoSorting`.
    pub do_sorting: bool,
    // ---- C3: trace setup (:2028-2090) ------------------------------------------------
    /// The trace locals C3 sets and C4/C5 use.
    pub trace: TraceLocals,
}

impl CalcState {
    /// The state after setup (:1499-1553): an empty point list, sorting on, and the
    /// trace locals at neutral values until C3 sets them.
    pub fn new(
        edge_curve: Curve,
        ivl: Extent1d,
        pv_start: [Vec3; 2],
        pv_end: [Vec3; 2],
        base_surfaces: [Surface; 2],
        geom0: FilletGeomId,
        split_original_fillet: bool,
    ) -> Self {
        // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
        let domain = base_surfaces[0].natural_uv_domain_if_built();
        Self {
            edge_curve,
            ivl,
            pv_start,
            pv_end,
            base_surfaces,
            geom0,
            split_original_fillet,
            split_tsect_pnt: None,
            store: TsectStore::default(),
            tsect_pnts: Vec::new(),
            do_sorting: true,
            trace: TraceLocals {
                domains: [domain, domain],
                approx_tol_3d: 0.0,
                angle_tol: 0.0,
                dir: pv_start[1],
                reverse_tracing: false,
                extend_before: false,
                extend_after: false,
            },
        }
    }

    /// `*sTsectPnts[i]`.
    pub fn point<'a>(&'a self, fillets: &'a FilletBrep, i: usize) -> Result<&'a TsectPnt> {
        let r = *self
            .tsect_pnts
            .get(i)
            .ok_or_else(|| invalid("intersection point index out of range"))?;
        self.store.get(fillets, r)
    }
}

/// The fillet intersector of the trace: over copies of the offset surfaces, solution
/// objects unused, the solver's geometry handles.
pub type TraceIntersector<'s> = FilletIntersector<'s, 's, NoObject, FilletGeomId>;

/// The vertices a tip's rails run to.
fn rail_far_ends(
    fillets: &FilletBrep,
    tip: crate::topology::VertexId,
) -> Result<Vec<crate::topology::VertexId>> {
    let mut ends = Vec::new();
    for e in crate::topology::vertex::edges(fillets.brep(), tip, None)? {
        let (a, b) = crate::topology::vertex::edge_vertex_pair(fillets.brep(), e)?;
        ends.extend([a, b].into_iter().flatten().filter(|v| *v != tip));
    }
    Ok(ends)
}

/// Another blend's on-vertex tip shares a rail end with this one.
///
/// The tangent bore seam (#20026) chamfers two edges that meet at one point on the
/// periodic seam: their rails start at the same pair of vertices, and each tip is
/// on-vertex at its own original vertex. Two loft creases also each end on-vertex, but
/// their rails are their own, and each trace still starts at its own tip. Decided on the
/// rails' vertices, not on distances.
pub fn another_on_vertex_tip_shares_a_rail_end(
    fillets: &FilletBrep,
    vertex: crate::topology::VertexId,
) -> Result<bool> {
    let ends = rail_far_ends(fillets, vertex)?;
    for (id, other) in fillets.fillet_vertices() {
        if id != vertex
            && other.fillet_vertex_type()
                == crate::blend::fillet_geom::p1::FilletVertexType::OnVertex
            && rail_far_ends(fillets, id)?.iter().any(|v| ends.contains(v))
        {
            return Ok(true);
        }
    }
    Ok(false)
}

/// :2242-2275: the index `ii >= 1` of the first point `DoPointIntersection` missed
/// (`m_dCurveParameter < 0.0`), if any. The first point is never checked.
pub fn c4_first_missed_point(
    store: &TsectStore,
    fillets: &FilletBrep,
    refs: &[TsRef],
) -> Result<Option<usize>> {
    for (ii, r) in refs.iter().enumerate().skip(1) {
        if store.get(fillets, *r)?.curve_parameter < 0.0 {
            return Ok(Some(ii));
        }
    }
    Ok(None)
}

/// The rail edge `rail` of geometry `geom` of the pseudo B-rep.
pub fn geom_rail(pseudo: &FilletBrep, geom: FilletGeomId, rail: usize) -> Result<EdgeId> {
    pseudo
        .geom(geom)?
        .rail(rail)
        .ok_or_else(|| invalid("fillet geometry without the rail"))
}
