// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_intersector::p1::*;

use crate::blend::fillet_law::FilletLaw;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p6::DropPointCaches;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::is_zero;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::intersect::surface_drop_lib::knot_lines::KnotLines;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max2, max3, min2, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, INFINITE_PARAMETER, PI,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::{Surface, SurfaceKind};

use super::sphere_span;

/// An intersection point (`SmTsectPnt`): a point on both surfaces with its UV
/// positions and tangents, both surfaces' evaluation matrices and the 3D position and
/// tangent of the intersection curve.
#[derive(Debug, Clone, PartialEq)]
pub struct TsectPnt {
    /// `m_ePointType`.
    pub point_type: IntersectionPointType,
    /// `m_eUVParamType[srf][0 = u, 1 = v]`: the UV point against the target domain.
    pub uv_param_type: [[ExtentPointType; 2]; 2],
    /// `m_vUVCurvePV[srf][0 = uv position, 1 = uv tangent]`.
    pub uv_curve_pv: [[Vec2; 2]; 2],
    /// `m_vSurfacePV[srf][i][j]`: `[0][0]` position, `[1][0]` `Su`, `[0][1]` `Sv`,
    /// `[2][0]` `Suu`, `[1][1]` `Suv`, `[0][2]` `Svv`, `[2][2]` normal; `[1][2]` and
    /// `[2][1]` are unused.
    pub surface_pv: [[[Vec3; 3]; 3]; 2],
    /// `m_v3DCurvePV`: intersection curve position and tangent.
    pub curve_pv: [Vec3; 2],
    /// `m_dCurveParameter`.
    pub curve_parameter: f64,
    /// `m_dTangentPlaneAngleRad`: angle between the surface normals.
    pub tangent_plane_angle_rad: f64,
    /// `m_dDeviation`: largest distance to each surface.
    pub deviation: f64,
    /// `m_adUserDoubles`: per-algorithm scratch values.
    pub user_doubles: [f64; MAX_USER_DOUBLES],
    /// `m_apUserPointer[0..2]` (`None`: `NULL`). SMLib's only writer
    /// (`SmFilletGeom::MakeRailEdgeuse`) stores surfaces in them; their only reader,
    /// `SmFilletNx2Corner::AdjustTangentCorner`, went with the fork's smlib#113 (34288e5,
    /// #2400).
    pub user_pointer: [Option<UserSurface>; 2],
    /// Not upstream (#18488): the second point of a corner the trace turns on a `C0` knot
    /// line (`SurfaceIntersector::corner_at_stall`): the point before it in the curve,
    /// at the same curve parameter, seen from the line's other side.
    /// [`SurfaceIntersector::flush_curve`] starts the next span at it.
    pub corner: bool,
}

/// A surface held by an intersection point's user pointer (`(void*)pSrf`). Copies of
/// the point share it; two user pointers are equal when they hold the same surface
/// (pointer identity, as upstream compares `void*`).
#[derive(Debug, Clone)]
pub struct UserSurface(pub std::sync::Arc<Surface>);

impl PartialEq for UserSurface {
    fn eq(&self, other: &Self) -> bool {
        std::sync::Arc::ptr_eq(&self.0, &other.0)
    }
}

impl Default for TsectPnt {
    fn default() -> Self {
        Self::new()
    }
}

impl TsectPnt {
    /// The default point (`SmTsectPnt()`): type unknown, parameters zero, vectors
    /// uninitialised ([`Vec3::UNDEF`], the `SmVector3d` member initialisers).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            point_type: IntersectionPointType::Unknown,
            uv_param_type: [[ExtentPointType::Unknown; 2]; 2],
            uv_curve_pv: [[Vec2::UNDEF; 2]; 2],
            surface_pv: [[[Vec3::UNDEF; 3]; 3]; 2],
            curve_pv: [Vec3::UNDEF; 2],
            curve_parameter: 0.0,
            tangent_plane_angle_rad: 0.0,
            deviation: 0.0,
            user_doubles: [0.0; MAX_USER_DOUBLES],
            user_pointer: [None, None],
            corner: false,
        }
    }

    /// `operator=`: copies everything but the unused `[1][2]` and `[2][1]` entries of
    /// the evaluation matrices.
    pub fn assign(&mut self, other: &Self) {
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return;
        }
        self.point_type = other.point_type;
        self.uv_param_type = other.uv_param_type;
        self.uv_curve_pv = other.uv_curve_pv;
        for (dst, src) in self.surface_pv.iter_mut().zip(other.surface_pv.iter()) {
            dst[0] = src[0];
            dst[1][0] = src[1][0];
            dst[1][1] = src[1][1];
            dst[2][0] = src[2][0];
            dst[2][2] = src[2][2];
        }
        self.curve_pv = other.curve_pv;
        self.curve_parameter = other.curve_parameter;
        self.tangent_plane_angle_rad = other.tangent_plane_angle_rad;
        self.deviation = other.deviation;
        self.user_doubles = other.user_doubles;
        self.user_pointer.clone_from(&other.user_pointer);
        self.corner = other.corner;
    }

    /// Not upstream (#27201): true when the UV point on surface `srf` is classified on a
    /// side of its domain (start, end or both, in u or in v).
    #[must_use]
    pub const fn is_on_domain_side(&self, srf: SrfIndex) -> bool {
        is_boundary_type(self.u_param_type(srf)) || is_boundary_type(self.v_param_type(srf))
    }

    /// True when either UV point is classified on a natural domain boundary or
    /// outside it (`IsBounded`).
    #[must_use]
    pub fn is_bounded(&self) -> bool {
        self.uv_param_type
            .iter()
            .flatten()
            .any(|&t| t != ExtentPointType::Inside && t != ExtentPointType::Unknown)
    }

    /// `PointType()`.
    #[must_use]
    pub const fn point_type(&self) -> IntersectionPointType {
        self.point_type
    }

    /// `UParamType(srf)`.
    #[must_use]
    pub const fn u_param_type(&self, srf: SrfIndex) -> ExtentPointType {
        pick(&self.uv_param_type, srf)[0]
    }

    /// `VParamType(srf)`.
    #[must_use]
    pub const fn v_param_type(&self, srf: SrfIndex) -> ExtentPointType {
        pick(&self.uv_param_type, srf)[1]
    }

    /// `UVPos(srf)`.
    #[must_use]
    pub const fn uv_pos(&self, srf: SrfIndex) -> Point2 {
        pick(&self.uv_curve_pv, srf)[0]
    }

    /// `UVPos(srf)`, mutable.
    pub fn uv_pos_mut(&mut self, srf: SrfIndex) -> &mut Point2 {
        &mut pick_mut(&mut self.uv_curve_pv, srf)[0]
    }

    /// `UVDeriv(srf)`.
    #[must_use]
    pub const fn uv_deriv(&self, srf: SrfIndex) -> Vec2 {
        pick(&self.uv_curve_pv, srf)[1]
    }

    /// `UVDeriv(srf)`, mutable.
    pub fn uv_deriv_mut(&mut self, srf: SrfIndex) -> &mut Vec2 {
        &mut pick_mut(&mut self.uv_curve_pv, srf)[1]
    }

    /// `SrfPos(srf)`.
    #[must_use]
    pub const fn srf_pos(&self, srf: SrfIndex) -> Point3 {
        pick(&self.surface_pv, srf)[0][0]
    }

    /// `SrfPos(srf)`, mutable.
    pub fn srf_pos_mut(&mut self, srf: SrfIndex) -> &mut Point3 {
        &mut pick_mut(&mut self.surface_pv, srf)[0][0]
    }

    /// `SrfDu(srf)`.
    #[must_use]
    pub const fn srf_du(&self, srf: SrfIndex) -> Vec3 {
        pick(&self.surface_pv, srf)[1][0]
    }

    /// `SrfDu(srf)`, mutable.
    pub fn srf_du_mut(&mut self, srf: SrfIndex) -> &mut Vec3 {
        &mut pick_mut(&mut self.surface_pv, srf)[1][0]
    }

    /// `SrfDv(srf)`.
    #[must_use]
    pub const fn srf_dv(&self, srf: SrfIndex) -> Vec3 {
        pick(&self.surface_pv, srf)[0][1]
    }

    /// `SrfDv(srf)`, mutable.
    pub fn srf_dv_mut(&mut self, srf: SrfIndex) -> &mut Vec3 {
        &mut pick_mut(&mut self.surface_pv, srf)[0][1]
    }

    /// `SrfDuu(srf)`.
    #[must_use]
    pub const fn srf_duu(&self, srf: SrfIndex) -> Vec3 {
        pick(&self.surface_pv, srf)[2][0]
    }

    /// `SrfDuv(srf)`.
    #[must_use]
    pub const fn srf_duv(&self, srf: SrfIndex) -> Vec3 {
        pick(&self.surface_pv, srf)[1][1]
    }

    /// `SrfDvv(srf)`.
    #[must_use]
    pub const fn srf_dvv(&self, srf: SrfIndex) -> Vec3 {
        pick(&self.surface_pv, srf)[0][2]
    }

    /// `SrfNorm(srf)`.
    #[must_use]
    pub const fn srf_norm(&self, srf: SrfIndex) -> Vec3 {
        pick(&self.surface_pv, srf)[2][2]
    }

    /// `CrvPos()`.
    #[must_use]
    pub const fn crv_pos(&self) -> Point3 {
        self.curve_pv[0]
    }

    /// `CrvPos()`, mutable.
    pub fn crv_pos_mut(&mut self) -> &mut Point3 {
        &mut self.curve_pv[0]
    }

    /// `CrvDeriv()`.
    #[must_use]
    pub const fn crv_deriv(&self) -> Vec3 {
        self.curve_pv[1]
    }

    /// `CrvDeriv()`, mutable.
    pub fn crv_deriv_mut(&mut self) -> &mut Vec3 {
        &mut self.curve_pv[1]
    }

    /// `SrfEvalMatrix(srf)`: the evaluation matrix of a surface.
    #[must_use]
    pub const fn srf_eval_matrix(&self, srf: SrfIndex) -> &[[Vec3; 3]; 3] {
        pick(&self.surface_pv, srf)
    }

    /// `SrfEvalMatrix(srf)`, mutable.
    pub fn srf_eval_matrix_mut(&mut self, srf: SrfIndex) -> &mut [[Vec3; 3]; 3] {
        pick_mut(&mut self.surface_pv, srf)
    }

    /// Both bounded-intersection tests of `AddStartPoint`: the deviation exceeds
    /// `scaled_zero` and both UV points are on a natural boundary.
    pub fn is_bounded_start(&self, scaled_zero: f64) -> bool {
        let [[u0, v0], [u1, v1]] = self.uv_param_type;
        self.deviation > scaled_zero
            && (is_boundary_type(u0) || is_boundary_type(v0))
            && (is_boundary_type(u1) || is_boundary_type(v1))
    }
}
