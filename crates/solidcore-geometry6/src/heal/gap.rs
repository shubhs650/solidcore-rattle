// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::gap` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::heal::gap::*;
pub(crate) use ::solidcore_geometry4::heal::gap::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p6::DroppedPoint;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{are_same_to_tol, eff_zero_param};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOZ;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p7::DropVerdict;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::vertexuse as vu1;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId, VertexuseId};

use crate::error::heal::HealFailure;

// ---- gap records ----------------------------------------------------------------------

/// A gap between a vertex and the end of an edge's curve it bounds
/// (`SmVertexEdgeGap`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VertexEdgeGap {
    /// `m_dGap3d`: the gap (`-SM_UNDEF_DOUBLE` when undefined).
    pub gap_3d: f64,
    /// `m_pVertexuse`: the vertex use connecting the vertex to the edge.
    pub vertexuse: Option<VertexuseId>,
    /// `m_dEdgeT`: the edge curve parameter bounding the gap.
    pub edge_t: f64,
}

impl Default for VertexEdgeGap {
    fn default() -> Self {
        Self::new()
    }
}

impl VertexEdgeGap {
    /// `SmVertexEdgeGap()`: the reset state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            gap_3d: -UNDEF_DOUBLE,
            vertexuse: None,
            edge_t: UNDEF_DOUBLE,
        }
    }

    /// `IsInit`: a vertex use is set.
    #[must_use]
    pub const fn is_init(&self) -> bool {
        self.vertexuse.is_some()
    }

    /// `ReSet`: back to the uninitialised state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }
}

/// A gap between a vertex and the face's surface point of the UV trim curve end it
/// bounds (`SmVertexFaceTrimCurveGap`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VertexFaceTrimCurveGap {
    /// `m_dGap3d`: the gap (`-SM_UNDEF_DOUBLE` when undefined).
    pub gap_3d: f64,
    /// `m_pVertexuse`: the vertex use connecting the vertex to the face through an
    /// edge.
    pub vertexuse: Option<VertexuseId>,
    /// `m_dUVTrimCurveT`: the UV trim curve parameter bounding the gap.
    pub uv_trim_curve_t: f64,
}

impl Default for VertexFaceTrimCurveGap {
    fn default() -> Self {
        Self::new()
    }
}

impl VertexFaceTrimCurveGap {
    /// `SmVertexFaceTrimCurveGap()`: the reset state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            gap_3d: -UNDEF_DOUBLE,
            vertexuse: None,
            uv_trim_curve_t: UNDEF_DOUBLE,
        }
    }

    /// `IsInit`: a vertex use is set.
    #[must_use]
    pub const fn is_init(&self) -> bool {
        self.vertexuse.is_some()
    }

    /// `ReSet`: back to the uninitialised state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }
}

/// A gap between a vertex and the surface of a face it bounds (`SmVertexFaceGap`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VertexFaceGap {
    /// `m_dGap3d`: the gap (`-SM_UNDEF_DOUBLE` when undefined).
    pub gap_3d: f64,
    /// `m_pVertexuse`: the vertex use connecting the vertex to the face.
    pub vertexuse: Option<VertexuseId>,
    /// `m_sFaceUV`: the surface parameter bounding the gap.
    pub face_uv: Point2,
}

impl Default for VertexFaceGap {
    fn default() -> Self {
        Self::new()
    }
}

impl VertexFaceGap {
    /// `SmVertexFaceGap()`: the reset state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            gap_3d: -UNDEF_DOUBLE,
            vertexuse: None,
            face_uv: Point2::UNDEF,
        }
    }

    /// `IsInit`: a vertex use is set.
    #[must_use]
    pub const fn is_init(&self) -> bool {
        self.vertexuse.is_some()
    }

    /// `ReSet`: back to the uninitialised state.
    pub fn reset(&mut self) {
        self.gap_3d = -UNDEF_DOUBLE;
        self.vertexuse = None;
        self.face_uv.set_uninitialized();
    }
}

/// A gap between an edge use's end and the next edge use's start
/// (`SmEdgeEdgeGap`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeEdgeGap {
    /// `m_dGap3d`: the gap (`-SM_UNDEF_DOUBLE` when undefined).
    pub gap_3d: f64,
    /// `m_pEdgeuse0`.
    pub edgeuse0: Option<EdgeuseId>,
    /// `m_pEdgeuse1`.
    pub edgeuse1: Option<EdgeuseId>,
    /// `m_dEdgeT0`: the first edge's curve parameter bounding the gap.
    pub edge_t0: f64,
    /// `m_dEdgeT1`: the second edge's curve parameter bounding the gap.
    pub edge_t1: f64,
}

impl Default for EdgeEdgeGap {
    fn default() -> Self {
        Self::new()
    }
}

impl EdgeEdgeGap {
    /// `SmEdgeEdgeGap()`: the reset state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            gap_3d: -UNDEF_DOUBLE,
            edgeuse0: None,
            edgeuse1: None,
            edge_t0: UNDEF_DOUBLE,
            edge_t1: UNDEF_DOUBLE,
        }
    }

    /// `IsInit`: both edge uses are set.
    #[must_use]
    pub const fn is_init(&self) -> bool {
        self.edgeuse0.is_some() && self.edgeuse1.is_some()
    }

    /// `ReSet`: back to the uninitialised state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// `SetEdgeuse(pEdgeuse, lIndx)`: names edge use `0` or (any other index) `1`.
    pub fn set_edgeuse(&mut self, edgeuse: Option<EdgeuseId>, index: usize) {
        if index == 0 {
            self.edgeuse0 = edgeuse;
        } else {
            self.edgeuse1 = edgeuse;
        }
    }
}

/// A gap between an edge's curve and the face's surface image of its UV trim curve
/// (`SmEdgeFaceTrimCurveGap`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeFaceTrimCurveGap {
    /// `m_dGap3d`: the gap (`-SM_UNDEF_DOUBLE` when undefined).
    pub gap_3d: f64,
    /// `m_pEdgeuse`: the edge use connecting the edge to the face.
    pub edgeuse: Option<EdgeuseId>,
    /// `m_dEdgeT`: the edge curve parameter bounding the gap.
    pub edge_t: f64,
    /// `m_dUVTrimCurveT`: the UV trim curve parameter bounding the gap.
    pub uv_trim_curve_t: f64,
}

impl Default for EdgeFaceTrimCurveGap {
    fn default() -> Self {
        Self::new()
    }
}

impl EdgeFaceTrimCurveGap {
    /// `SmEdgeFaceTrimCurveGap()`: the reset state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            gap_3d: -UNDEF_DOUBLE,
            edgeuse: None,
            edge_t: UNDEF_DOUBLE,
            uv_trim_curve_t: UNDEF_DOUBLE,
        }
    }

    /// `IsInit`: an edge use is set.
    #[must_use]
    pub const fn is_init(&self) -> bool {
        self.edgeuse.is_some()
    }

    /// `ReSet`: back to the uninitialised state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }
}

/// A gap between an edge's curve and its face's surface (`SmEdgeFaceGap`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeFaceGap {
    /// `m_dGap3d`: the gap (`-SM_UNDEF_DOUBLE` when undefined).
    pub gap_3d: f64,
    /// `m_pEdgeuse`: the edge use connecting the edge to the face (`None`: not set).
    pub edgeuse: Option<EdgeuseId>,
    /// `m_dEdgeT`: the edge curve parameter bounding the gap.
    pub edge_t: f64,
    /// `m_sFaceUV`: the surface parameter bounding the gap.
    pub face_uv: Point2,
}

impl Default for EdgeFaceGap {
    fn default() -> Self {
        Self::new()
    }
}

impl EdgeFaceGap {
    /// `SmEdgeFaceGap()`: the reset state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            gap_3d: -UNDEF_DOUBLE,
            edgeuse: None,
            edge_t: UNDEF_DOUBLE,
            face_uv: Point2::UNDEF,
        }
    }

    /// `IsInit`: an edge use is set.
    #[must_use]
    pub const fn is_init(&self) -> bool {
        self.edgeuse.is_some()
    }

    /// `ReSet`: back to the uninitialised state.
    pub fn reset(&mut self) {
        self.gap_3d = -UNDEF_DOUBLE;
        self.edgeuse = None;
        self.edge_t = UNDEF_DOUBLE;
        self.face_uv.set_uninitialized();
    }

    /// `SetEdgeuse`: names a different edge use (a mate sharing the gap).
    pub fn set_edgeuse(&mut self, edgeuse: Option<EdgeuseId>) {
        self.edgeuse = edgeuse;
    }
}

/// Any gap record (`SmGap*`): the virtual interface of the gap classes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Gap {
    /// `SmVertexEdgeGap`.
    VertexEdge(VertexEdgeGap),
    /// `SmVertexFaceTrimCurveGap`.
    VertexFaceTrimCurve(VertexFaceTrimCurveGap),
    /// `SmVertexFaceGap`.
    VertexFace(VertexFaceGap),
    /// `SmEdgeEdgeGap`.
    EdgeEdge(EdgeEdgeGap),
    /// `SmEdgeFaceTrimCurveGap`.
    EdgeFaceTrimCurve(EdgeFaceTrimCurveGap),
    /// `SmEdgeFaceGap`.
    EdgeFace(EdgeFaceGap),
}

impl From<VertexEdgeGap> for Gap {
    fn from(g: VertexEdgeGap) -> Self {
        Self::VertexEdge(g)
    }
}

impl From<VertexFaceTrimCurveGap> for Gap {
    fn from(g: VertexFaceTrimCurveGap) -> Self {
        Self::VertexFaceTrimCurve(g)
    }
}

impl From<VertexFaceGap> for Gap {
    fn from(g: VertexFaceGap) -> Self {
        Self::VertexFace(g)
    }
}

impl From<EdgeEdgeGap> for Gap {
    fn from(g: EdgeEdgeGap) -> Self {
        Self::EdgeEdge(g)
    }
}

impl From<EdgeFaceTrimCurveGap> for Gap {
    fn from(g: EdgeFaceTrimCurveGap) -> Self {
        Self::EdgeFaceTrimCurve(g)
    }
}

impl From<EdgeFaceGap> for Gap {
    fn from(g: EdgeFaceGap) -> Self {
        Self::EdgeFace(g)
    }
}

/// The edge of a vertex use's edge use (`m_pVertexuse->GetEdgeuse()->GetEdge()`; the
/// edge use is dereferenced).
fn vertexuse_edge(b: &Brep, vu: VertexuseId) -> Result<Option<EdgeId>> {
    let eu = vu1::edgeuse(b, vu)?.ok_or_else(|| null("GetEdge: vertex use without edge use"))?;
    eu1::edge(b, eu)
}

/// `m_pVertexuse->GetFaceuse() ? ->GetFace() : NULL`.
fn vertexuse_face(b: &Brep, vu: Option<VertexuseId>) -> Result<Option<FaceId>> {
    let Some(vu) = vu else {
        return Ok(None);
    };
    match vu1::faceuse(b, vu)? {
        Some(fu) => eu1::faceuse_face(b, fu),
        None => Ok(None),
    }
}

impl Gap {
    /// `GetLength` (`m_dGap3d`).
    #[must_use]
    pub const fn length(&self) -> f64 {
        match self {
            Self::VertexEdge(g) => g.gap_3d,
            Self::VertexFaceTrimCurve(g) => g.gap_3d,
            Self::VertexFace(g) => g.gap_3d,
            Self::EdgeEdge(g) => g.gap_3d,
            Self::EdgeFaceTrimCurve(g) => g.gap_3d,
            Self::EdgeFace(g) => g.gap_3d,
        }
    }

    pub fn length_mut(&mut self) -> &mut f64 {
        match self {
            Self::VertexEdge(g) => &mut g.gap_3d,
            Self::VertexFaceTrimCurve(g) => &mut g.gap_3d,
            Self::VertexFace(g) => &mut g.gap_3d,
            Self::EdgeEdge(g) => &mut g.gap_3d,
            Self::EdgeFaceTrimCurve(g) => &mut g.gap_3d,
            Self::EdgeFace(g) => &mut g.gap_3d,
        }
    }

    /// `operator>`: this gap is longer.
    #[must_use]
    pub fn is_greater(&self, other: &Self) -> bool {
        self.length() > other.length()
    }

    /// `operator<`: this gap is shorter.
    #[must_use]
    pub fn is_less(&self, other: &Self) -> bool {
        self.length() < other.length()
    }

    /// `IsInit`.
    #[must_use]
    pub const fn is_init(&self) -> bool {
        match self {
            Self::VertexEdge(g) => g.is_init(),
            Self::VertexFaceTrimCurve(g) => g.is_init(),
            Self::VertexFace(g) => g.is_init(),
            Self::EdgeEdge(g) => g.is_init(),
            Self::EdgeFaceTrimCurve(g) => g.is_init(),
            Self::EdgeFace(g) => g.is_init(),
        }
    }

    /// `GetType`: the class's `SmTopoTypes.h` code ([`types`]).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        match self {
            Self::VertexEdge(_) => types::VERTEX_EDGE_GAP,
            Self::VertexFaceTrimCurve(_) => types::VERTEX_FACE_TRIM_CURVE_GAP,
            Self::VertexFace(_) => types::VERTEX_FACE_GAP,
            Self::EdgeEdge(_) => types::EDGE_EDGE_GAP,
            Self::EdgeFaceTrimCurve(_) => types::EDGE_FACE_TRIM_CURVE_GAP,
            Self::EdgeFace(_) => types::EDGE_FACE_GAP,
        }
    }

    /// `IsKindOf`: the class's own code or `SmGap_TYPE`.
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        t == self.type_code() || t == types::GAP
    }

    /// `GetVertexuse`: the vertex use of a vertex gap.
    #[must_use]
    pub const fn vertexuse(&self) -> Option<VertexuseId> {
        match self {
            Self::VertexEdge(g) => g.vertexuse,
            Self::VertexFaceTrimCurve(g) => g.vertexuse,
            Self::VertexFace(g) => g.vertexuse,
            Self::EdgeEdge(_) | Self::EdgeFaceTrimCurve(_) | Self::EdgeFace(_) => None,
        }
    }

    /// `GetVertex`: the vertex of a vertex gap's vertex use.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling id.
    pub fn vertex(&self, b: &Brep) -> Result<Option<VertexId>> {
        match self.vertexuse() {
            Some(vu) => vu1::vertex(b, vu),
            None => Ok(None),
        }
    }

    /// `GetEdgeuse(lIndx)`: the edge use bounding the gap (index `0`; an edge/edge gap
    /// also index `1`).
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling id.
    pub fn edgeuse(&self, b: &Brep, index: usize) -> Result<Option<EdgeuseId>> {
        Ok(match self {
            Self::VertexEdge(VertexEdgeGap { vertexuse, .. })
            | Self::VertexFaceTrimCurve(VertexFaceTrimCurveGap { vertexuse, .. }) => {
                match (index, vertexuse) {
                    (0, Some(vu)) => vu1::edgeuse(b, *vu)?,
                    _ => None,
                }
            }
            Self::VertexFace(_) => None,
            Self::EdgeEdge(g) => match index {
                0 => g.edgeuse0,
                1 => g.edgeuse1,
                _ => None,
            },
            Self::EdgeFaceTrimCurve(g) => {
                if index == 0 {
                    g.edgeuse
                } else {
                    None
                }
            }
            Self::EdgeFace(g) => {
                if index == 0 {
                    g.edgeuse
                } else {
                    None
                }
            }
        })
    }

    /// `GetEdge(lIndx)`: the edge bounding the gap.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a
    /// vertex/edge gap whose vertex use has no edge use (upstream dereferences it).
    pub fn edge(&self, b: &Brep, index: usize) -> Result<Option<EdgeId>> {
        match self {
            Self::VertexEdge(g) => match (index, g.vertexuse) {
                (0, Some(vu)) => vertexuse_edge(b, vu),
                _ => Ok(None),
            },
            // (not overridden: the base class NULL)
            Self::VertexFaceTrimCurve(_) | Self::VertexFace(_) => Ok(None),
            Self::EdgeEdge(g) => {
                let eu = match index {
                    0 => g.edgeuse0,
                    1 => g.edgeuse1,
                    _ => None,
                };
                match eu {
                    Some(eu) => eu1::edge(b, eu),
                    None => Ok(None),
                }
            }
            Self::EdgeFaceTrimCurve(EdgeFaceTrimCurveGap { edgeuse, .. })
            | Self::EdgeFace(EdgeFaceGap { edgeuse, .. }) => match (index, edgeuse) {
                (0, Some(eu)) => eu1::edge(b, *eu),
                _ => Ok(None),
            },
        }
    }

    /// `GetFace`: the face bounding the gap.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
    /// upstream dereferences null (`GetFaceuse` / `GetFace` of the use).
    pub fn face(&self, b: &Brep) -> Result<Option<FaceId>> {
        match self {
            Self::VertexEdge(_) | Self::EdgeEdge(_) => Ok(None),
            Self::VertexFaceTrimCurve(VertexFaceTrimCurveGap { vertexuse, .. })
            | Self::VertexFace(VertexFaceGap { vertexuse, .. }) => vertexuse_face(b, *vertexuse),
            Self::EdgeFaceTrimCurve(EdgeFaceTrimCurveGap { edgeuse, .. })
            | Self::EdgeFace(EdgeFaceGap { edgeuse, .. }) => match edgeuse {
                Some(eu) => eu1::face(b, *eu),
                None => Ok(None),
            },
        }
    }

    /// `GetEdgeT(lIndx)`: the edge curve parameter bounding the gap,
    /// `SM_UNDEF_DOUBLE` when not bounded by an edge.
    #[must_use]
    pub const fn edge_t(&self, index: usize) -> f64 {
        match self {
            Self::VertexEdge(VertexEdgeGap { edge_t, .. })
            | Self::EdgeFaceTrimCurve(EdgeFaceTrimCurveGap { edge_t, .. })
            | Self::EdgeFace(EdgeFaceGap { edge_t, .. }) => {
                if index == 0 {
                    *edge_t
                } else {
                    UNDEF_DOUBLE
                }
            }
            Self::EdgeEdge(g) => {
                if index == 0 {
                    g.edge_t0
                } else {
                    g.edge_t1
                }
            }
            Self::VertexFaceTrimCurve(_) | Self::VertexFace(_) => UNDEF_DOUBLE,
        }
    }

    /// `GetUVTrimCurveT`: the UV trim curve parameter bounding the gap,
    /// `SM_UNDEF_DOUBLE` when not bounded by a face trim curve.
    #[must_use]
    pub const fn uv_trim_curve_t(&self) -> f64 {
        match self {
            Self::VertexFaceTrimCurve(g) => g.uv_trim_curve_t,
            Self::EdgeFaceTrimCurve(g) => g.uv_trim_curve_t,
            _ => UNDEF_DOUBLE,
        }
    }
}

/// The geometry pair of a gap function (the members of its derived class).
#[derive(Debug, Clone, Copy)]
pub enum GapGeometry<'a> {
    /// `SmCrvPtGapFunction`: `m_pThisCurve`, `m_sOtherPoint`.
    CrvPt {
        /// This curve.
        curve: &'a Curve,
        /// The other point.
        point: Point3,
    },
    /// `SmCrvCrvGapFunction`: `m_pThisCurve`, `m_pOtherCurve`.
    CrvCrv {
        /// This curve.
        curve: &'a Curve,
        /// The other curve.
        other: &'a Curve,
    },
    /// `SmCrvSrfGapFunction`: `m_pThisCurve`, `m_pOtherSurface`.
    CrvSrf {
        /// This curve.
        curve: &'a Curve,
        /// The other surface.
        other: &'a Surface,
    },
    /// `SmSrfPtGapFunction`: `m_pThisSurface`, `m_sOtherPoint`.
    SrfPt {
        /// This surface.
        surface: &'a Surface,
        /// The other point.
        point: Point3,
    },
    /// `SmSrfCrvGapFunction`: `m_pThisSurface`, `m_pOtherCurve`.
    SrfCrv {
        /// This surface.
        surface: &'a Surface,
        /// The other curve.
        other: &'a Curve,
    },
    /// `SmSrfSrfGapFunction`: `m_pThisSurface`, `m_pOtherSurface`.
    SrfSrf {
        /// This surface.
        surface: &'a Surface,
        /// The other surface.
        other: &'a Surface,
    },
}

impl GapGeometry<'_> {
    /// The sample type of the pair.
    #[must_use]
    pub const fn sample_type(&self) -> GapSampleType {
        match self {
            Self::CrvPt { .. } => GapSampleType::CrvPt,
            Self::CrvCrv { .. } => GapSampleType::CrvCrv,
            Self::CrvSrf { .. } => GapSampleType::CrvSrf,
            Self::SrfPt { .. } => GapSampleType::SrfPt,
            Self::SrfCrv { .. } => GapSampleType::SrfCrv,
            Self::SrfSrf { .. } => GapSampleType::SrfSrf,
        }
    }
}
