// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::gap` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::heal::gap::*;
pub(crate) use ::solidcore_geometry4::heal::gap::*;
pub(crate) use ::solidcore_geometry6::heal::gap::*;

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

/// The gap function from one shape to another, approximated by a grid of gap samples
/// (`SmGapFunction` and its derived classes).
#[derive(Debug, Clone)]
pub struct GapFunction<'a> {
    /// The shapes (the derived class and its members; `m_eSampleType`).
    pub geometry: GapGeometry<'a>,
    /// `m_sXSectTol3d`.
    pub xsect_tol_3d: f64,
    /// `m_sSampleIvlU`.
    pub sample_ivl_u: Extent1d,
    /// `m_sSampleIvlV`.
    pub sample_ivl_v: Extent1d,
    /// `m_bAreSamplesSet`.
    pub samples_set: SamplesState,
    /// `m_bIsLocalNeighborhoodSet`.
    pub local_neighborhood_set: bool,
    /// `m_lSampleCntU`.
    pub sample_cnt_u: usize,
    /// `m_lSampleCntV`.
    pub sample_cnt_v: usize,
    /// `m_sSampleGaps`, row major.
    pub samples: Vec<GapSample>,
    /// `m_lMaxSampleIndex`.
    pub max_sample_index: usize,
    /// `m_lMinSampleIndex`.
    pub min_sample_index: usize,
    /// `m_bAllNormalGaps` (`None` = `UNSURE`).
    pub all_normal_gaps: Option<bool>,
    /// `m_sOtherIvlU`.
    pub other_ivl_u: Extent1d,
    /// `m_sOtherIvlV`.
    pub other_ivl_v: Extent1d,
}

impl<'a> GapFunction<'a> {
    /// `SmGapFunction(eType, rXSectTol3d, rSampleIvlU, rSampleIvlV, lSampleCntU,
    /// lSampleCntV)`.
    fn base(
        geometry: GapGeometry<'a>,
        xsect_tol_3d: f64,
        sample_ivl_u: Extent1d,
        sample_ivl_v: Extent1d,
        sample_cnt_u: usize,
        sample_cnt_v: usize,
    ) -> Self {
        let mut g = Self {
            geometry,
            xsect_tol_3d,
            sample_ivl_u,
            sample_ivl_v,
            samples_set: SamplesState::NotSet,
            local_neighborhood_set: false,
            sample_cnt_u: 0,
            sample_cnt_v: 0,
            samples: Vec::new(),
            max_sample_index: 0,
            min_sample_index: 0,
            all_normal_gaps: None,
            other_ivl_u: Extent1d::new(),
            other_ivl_v: Extent1d::new(),
        };
        g.set_sample_cnt(sample_cnt_u, sample_cnt_v);
        g
    }

    /// A curve-type gap function over `this_ivl` (the second interval is `[0, 1]`).
    fn curve_based(
        geometry: GapGeometry<'a>,
        xsect_tol_3d: f64,
        this_ivl: &Extent1d,
        sample_cnt_u: usize,
    ) -> Self {
        let mut g = Self::base(
            geometry,
            xsect_tol_3d,
            *this_ivl,
            *this_ivl,
            sample_cnt_u,
            1,
        );
        g.sample_ivl_v = Extent1d::from_raw(0.0, 1.0);
        g
    }

    /// `SmCrvPtGapFunction(rXSectTol3d, pThisCurve, rThisIvl, pOtherPoint, lSampleCntU)`
    /// (upstream default count `20`).
    #[must_use]
    pub fn crv_pt(
        xsect_tol_3d: f64,
        curve: &'a Curve,
        this_ivl: &Extent1d,
        point: Point3,
        sample_cnt_u: usize,
    ) -> Self {
        Self::curve_based(
            GapGeometry::CrvPt { curve, point },
            xsect_tol_3d,
            this_ivl,
            sample_cnt_u,
        )
    }

    /// `SmCrvCrvGapFunction(rXSectTol3d, pThisCurve, rThisIvl, pOtherCurve,
    /// lSampleCntU)` (upstream default count `20`).
    #[must_use]
    pub fn crv_crv(
        xsect_tol_3d: f64,
        curve: &'a Curve,
        this_ivl: &Extent1d,
        other: &'a Curve,
        sample_cnt_u: usize,
    ) -> Self {
        Self::curve_based(
            GapGeometry::CrvCrv { curve, other },
            xsect_tol_3d,
            this_ivl,
            sample_cnt_u,
        )
    }

    /// `SmCrvSrfGapFunction(rXSectTol3d, pThisCurve, rThisIvl, pOtherSurface,
    /// lSampleCntU)` (upstream default count `20`).
    #[must_use]
    pub fn crv_srf(
        xsect_tol_3d: f64,
        curve: &'a Curve,
        this_ivl: &Extent1d,
        other: &'a Surface,
        sample_cnt_u: usize,
    ) -> Self {
        Self::curve_based(
            GapGeometry::CrvSrf { curve, other },
            xsect_tol_3d,
            this_ivl,
            sample_cnt_u,
        )
    }

    /// `SmSrfPtGapFunction(rXSectTol3d, pThisSurface, rThisDomain, pOtherPoint,
    /// lSampleCntU)` (one sample in `v`; upstream default count `20`).
    #[must_use]
    pub fn srf_pt(
        xsect_tol_3d: f64,
        surface: &'a Surface,
        this_domain: &Extent2d,
        point: Point3,
        sample_cnt_u: usize,
    ) -> Self {
        Self::base(
            GapGeometry::SrfPt { surface, point },
            xsect_tol_3d,
            Extent1d::from_raw(this_domain.u_min(), this_domain.u_max()),
            Extent1d::from_raw(this_domain.v_min(), this_domain.v_max()),
            sample_cnt_u,
            1,
        )
    }

    /// `SmSrfCrvGapFunction(rXSectTol3d, pThisSurface, rThisDomain, pOtherCurve,
    /// lSampleCntU)` (one sample in `v`; upstream default count `20`).
    #[must_use]
    pub fn srf_crv(
        xsect_tol_3d: f64,
        surface: &'a Surface,
        this_domain: &Extent2d,
        other: &'a Curve,
        sample_cnt_u: usize,
    ) -> Self {
        Self::base(
            GapGeometry::SrfCrv { surface, other },
            xsect_tol_3d,
            Extent1d::from_raw(this_domain.u_min(), this_domain.u_max()),
            Extent1d::from_raw(this_domain.v_min(), this_domain.v_max()),
            sample_cnt_u,
            1,
        )
    }

    /// `SmSrfSrfGapFunction(rXSectTol3d, pThisSurface, rThisDomain, pOtherSurface,
    /// lSampleCntU, lSampleCntV)` (upstream default counts `20`, `20`).
    #[must_use]
    pub fn srf_srf(
        xsect_tol_3d: f64,
        surface: &'a Surface,
        this_domain: &Extent2d,
        other: &'a Surface,
        sample_cnt_u: usize,
        sample_cnt_v: usize,
    ) -> Self {
        Self::base(
            GapGeometry::SrfSrf { surface, other },
            xsect_tol_3d,
            Extent1d::from_raw(this_domain.u_min(), this_domain.u_max()),
            Extent1d::from_raw(this_domain.v_min(), this_domain.v_max()),
            sample_cnt_u,
            sample_cnt_v,
        )
    }

    // ---- simple access ------------------------------------------------------------

    /// The shapes.
    #[must_use]
    pub const fn geometry(&self) -> &GapGeometry<'a> {
        &self.geometry
    }

    /// `GetSampleType`.
    #[must_use]
    pub const fn sample_type(&self) -> GapSampleType {
        self.geometry.sample_type()
    }

    /// `GetXSectTol3d` (and the obsolete `GetTol`).
    #[must_use]
    pub const fn xsect_tol_3d(&self) -> f64 {
        self.xsect_tol_3d
    }

    /// `SetXSectTol3d`: a different tolerance invalidates the samples.
    pub fn set_xsect_tol_3d(&mut self, xsect_tol_3d: f64) {
        if xsect_tol_3d != self.xsect_tol_3d {
            self.xsect_tol_3d = xsect_tol_3d;
            self.samples_set = SamplesState::NotSet;
            self.local_neighborhood_set = false;
        }
    }

    /// `GetSampleCntU`.
    #[must_use]
    pub const fn sample_cnt_u(&self) -> usize {
        self.sample_cnt_u
    }

    /// `GetSampleCntV`.
    #[must_use]
    pub const fn sample_cnt_v(&self) -> usize {
        self.sample_cnt_v
    }

    /// `AreSamplesSet`.
    #[must_use]
    pub const fn samples_state(&self) -> SamplesState {
        self.samples_set
    }

    /// The samples computed so far (`m_sSampleGaps`, row major; slots not yet
    /// evaluated are [`GapSample::ZERO`]).
    #[must_use]
    pub fn samples(&self) -> &[GapSample] {
        &self.samples
    }

    /// `m_lMaxSampleIndex`.
    #[must_use]
    pub const fn max_sample_index(&self) -> usize {
        self.max_sample_index
    }

    /// `m_lMinSampleIndex`.
    #[must_use]
    pub const fn min_sample_index(&self) -> usize {
        self.min_sample_index
    }

    /// `GetAllNormalGaps` (`None` = `UNSURE`, before any build).
    #[must_use]
    pub const fn all_normal_gaps(&self) -> Option<bool> {
        self.all_normal_gaps
    }

    /// `GetOtherIvlU`: the other parameters' `u` range over the samples.
    #[must_use]
    pub const fn other_ivl_u(&self) -> &Extent1d {
        &self.other_ivl_u
    }

    /// `GetOtherIvlV`.
    #[must_use]
    pub const fn other_ivl_v(&self) -> &Extent1d {
        &self.other_ivl_v
    }

    /// `GetThisIvlU`.
    #[must_use]
    pub const fn this_ivl_u(&self) -> &Extent1d {
        &self.sample_ivl_u
    }

    /// `GetThisIvlV`.
    #[must_use]
    pub const fn this_ivl_v(&self) -> &Extent1d {
        &self.sample_ivl_v
    }

    /// `GetThisCurve`.
    #[must_use]
    pub const fn this_curve(&self) -> Option<&'a Curve> {
        match self.geometry {
            GapGeometry::CrvPt { curve, .. }
            | GapGeometry::CrvCrv { curve, .. }
            | GapGeometry::CrvSrf { curve, .. } => Some(curve),
            _ => None,
        }
    }

    /// `GetThisSurface`.
    #[must_use]
    pub const fn this_surface(&self) -> Option<&'a Surface> {
        match self.geometry {
            GapGeometry::SrfPt { surface, .. }
            | GapGeometry::SrfCrv { surface, .. }
            | GapGeometry::SrfSrf { surface, .. } => Some(surface),
            _ => None,
        }
    }

    /// `GetOtherCurve`.
    #[must_use]
    pub const fn other_curve(&self) -> Option<&'a Curve> {
        match self.geometry {
            GapGeometry::CrvCrv { other, .. } | GapGeometry::SrfCrv { other, .. } => Some(other),
            _ => None,
        }
    }

    /// `GetOtherSurface`.
    #[must_use]
    pub const fn other_surface(&self) -> Option<&'a Surface> {
        match self.geometry {
            GapGeometry::CrvSrf { other, .. } | GapGeometry::SrfSrf { other, .. } => Some(other),
            _ => None,
        }
    }

    /// `GetOtherPoint`.
    #[must_use]
    pub const fn other_point(&self) -> Option<Point3> {
        match self.geometry {
            GapGeometry::CrvPt { point, .. } | GapGeometry::SrfPt { point, .. } => Some(point),
            _ => None,
        }
    }

    /// `SetSampleCnt(lSampleCntU, lSampleCntV)` (upstream defaults `20`, `1`): a
    /// changed count invalidates the samples; curve-type functions keep one sample in
    /// `v`.
    pub fn set_sample_cnt(&mut self, sample_cnt_u: usize, sample_cnt_v: usize) {
        // when CntU needs changing
        if self.sample_cnt_u != sample_cnt_u {
            self.sample_cnt_u = sample_cnt_u;
            self.samples_set = SamplesState::NotSet;
        }

        // When GapFunction has a Curve ThisGeometry - set CntV = 1
        if self.sample_type().is_curve() {
            self.sample_cnt_v = 1;
        }
        // else when CntV needs changing
        else if self.sample_cnt_v != sample_cnt_v {
            self.sample_cnt_v = sample_cnt_v;
            self.samples_set = SamplesState::NotSet;
        }
    }
}
