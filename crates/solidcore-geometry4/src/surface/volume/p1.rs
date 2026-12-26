// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::volume::p1::*;

use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::a_object;
use crate::geom::attribute::AttributeStore;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::Context;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::vol_directional_derivs;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::matrix::Matrix;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::transform::{Transform, MAX_DERIV as GW_MAX_DERIV};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQ};
use crate::surface::b_spline_volume::VolumeParam;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;

pub const OP: &str = "surface::volume::p1::Volume";
pub const OP_EVAL: &str = "surface::volume::p1::Volume::evaluate";
pub const OP_MAP: &str = "surface::volume::p1::Volume::map";
pub const OP_ORIENT: &str = "surface::volume::p1::Volume::orient";
const OP_CONCAT: &str = "surface::volume::p1::concat_evals";
pub const OP_WITH_MAPS: &str = "surface::volume::p1::Volume::with_maps";
pub const OP_ADD_NEXT_MAP: &str = "surface::volume::p1::Volume::add_next_map";
pub const OP_PV: &str = "surface::volume::p1::FindPvIntersect::evaluate";

pub(crate) use crate::geom::assert_array::labels::{
    BEND_VOLUME_TYPE, B_SPLINE_VOLUME_TYPE, TRANSFORM_TYPE, TWIST_VOLUME_TYPE, UNBEND_VOLUME_TYPE,
    VOLUME_TYPE,
};

/// The highest derivative `Evaluate`, `Map` and `OrientDirectionalDerivs` support.
pub const MAX_DERIV: usize = 3;

/// Largest evaluation array an ignored orient-map failure hands back (`Orient`).
pub const MAX_UNDEF_ARRAY: usize = 1 << 20;

/// `(n+1)^3`, the size of an evaluation array of highest derivative `n`.
pub fn eval_size(n: usize, operation: &'static str) -> Result<usize> {
    let n1 = n
        .checked_add(1)
        .ok_or_else(|| SolidError::invalid_input(operation, "derivative order overflows"))?;
    n1.checked_mul(n1)
        .and_then(|s| s.checked_mul(n1))
        .ok_or_else(|| SolidError::invalid_input(operation, "derivative order overflows"))
}

/// Element `i` of an evaluation array.
pub fn at(a: &[Vec3], i: usize, operation: &'static str) -> Result<Vec3> {
    a.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(operation, "evaluation array too short"))
}

/// The position of a simple map's evaluation (`EvaluatePointSimple` of a
/// transform).
pub fn transform_point(t: &Transform, p: Point3) -> Result<Point3> {
    at(&t.evaluate_simple(p, 0)?, 0, OP)
}

/// Options of the compound evaluations (`Evaluate`, `Map`, `EvaluateSimple`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EvalOptions {
    /// `bUFromLeft`, `bVFromLeft`, `bWFromLeft`: evaluate a point on an interval
    /// boundary in the upper (`true`) or lower interval, per direction.
    pub from_left: [bool; 3],
    /// `bNonZeroTangents`: replace zero tangents by tolerance-sized ones.
    pub non_zero_tangents: bool,
    /// `bDoZeroSampling` (internal; always `true` upstream).
    pub do_zero_sampling: bool,
    /// `bWithCompounding`: evaluate through the next maps too.
    pub with_compounding: bool,
}

impl Default for EvalOptions {
    /// Upstream arguments `true`.
    fn default() -> Self {
        Self {
            from_left: [true; 3],
            non_zero_tangents: true,
            do_zero_sampling: true,
            with_compounding: true,
        }
    }
}

// ---- discontinuities ----------------------------------------------------------------

/// The discontinuities of a simple map along one parameter direction (the
/// `U`, `V` or `W` members of `SmDiscontinuities3d`).
#[derive(Debug, Clone, PartialEq)]
pub struct DirectionDiscontinuities {
    /// `m_bUnalignedU`: some discontinuity is not on a constant-parameter plane.
    pub unaligned: bool,
    /// `m_eMinContU`: the lowest continuity over the interior knots.
    pub min_cont: ContinuityType,
    /// `m_sParamsU`: the discontinuity parameters.
    pub params: Vec<f64>,
    /// `m_sContsU`: the continuity at each parameter.
    pub conts: Vec<ContinuityType>,
}

impl DirectionDiscontinuities {
    /// No discontinuities in this direction.
    pub const fn none() -> Self {
        Self {
            unaligned: false,
            min_cont: ContinuityType::CInfinity,
            params: Vec::new(),
            conts: Vec::new(),
        }
    }

    /// Sets `unaligned` and `min_cont` and empties the lists (`ReSet`).
    fn reset(&mut self, unaligned: bool, min_cont: ContinuityType) {
        self.unaligned = unaligned;
        self.min_cont = min_cont;
        self.params.clear();
        self.conts.clear();
    }
}

/// The parameter-space discontinuities of a simple map (`SmDiscontinuities3d`).
#[derive(Debug, Clone, PartialEq)]
pub struct Discontinuities3d {
    /// `m_bHasDiscontinuities`.
    pub has_discontinuities: bool,
    /// `m_eMinContinuity`: the lowest continuity anywhere in the map.
    pub min_continuity: ContinuityType,
    /// The `U` direction (`m_bUnalignedU`, `m_eMinContU`, `m_sParamsU`, `m_sContsU`).
    pub u: DirectionDiscontinuities,
    /// The `V` direction.
    pub v: DirectionDiscontinuities,
    /// The `W` direction.
    pub w: DirectionDiscontinuities,
}

impl Default for Discontinuities3d {
    fn default() -> Self {
        Self::new()
    }
}

impl Discontinuities3d {
    /// No discontinuities (the constructor, which runs `Init`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            has_discontinuities: false,
            min_continuity: ContinuityType::CInfinity,
            u: DirectionDiscontinuities::none(),
            v: DirectionDiscontinuities::none(),
            w: DirectionDiscontinuities::none(),
        }
    }

    /// Resets to "no discontinuities" (`Init`; also the destructor's work).
    pub fn init(&mut self) {
        self.has_discontinuities = false;
        self.min_continuity = ContinuityType::CInfinity;
        self.u.reset(false, ContinuityType::CInfinity);
        self.v.reset(false, ContinuityType::CInfinity);
        self.w.reset(false, ContinuityType::CInfinity);
    }

    /// Marks C0 discontinuities not aligned with any parameter plane
    /// (`SetUnaligned`).
    pub fn set_unaligned(&mut self) {
        self.has_discontinuities = true;
        self.min_continuity = ContinuityType::C0;
        self.u.reset(true, ContinuityType::C0);
        self.v.reset(true, ContinuityType::C0);
        self.w.reset(true, ContinuityType::C0);
    }
}

// ---- chain-rule lifts ---------------------------------------------------------------

/// `smvol_LiftFirstDerivative` (curve form): the first derivative of `D(C(s))`
/// from the curve's first derivative `cs` and the volume's first partials
/// `[Du, Dv, Dw]`.
#[must_use]
pub fn lift_first_derivative(cs: Vec3, d1: [Vec3; 3]) -> Vec3 {
    let [du, dv, dw] = d1;
    cs.x * du + cs.y * dv + cs.z * dw
}

/// `smvol_LiftSecondDerivative` (curve form): from `[C', C'']`, the first partials
/// and the second partials `[Duu, Duv, Duw, Dvv, Dvw, Dww]`.
#[must_use]
pub fn lift_second_derivative(c: [Vec3; 2], d1: [Vec3; 3], d2: [Vec3; 6]) -> Vec3 {
    let [cs, css] = c;
    let [du, dv, dw] = d1;
    let [duu, duv, duw, dvv, dvw, dww] = d2;
    cs.x * cs.x * duu
        + cs.y * cs.y * dvv
        + cs.z * cs.z * dww
        + 2.0 * cs.x * cs.y * duv
        + 2.0 * cs.x * cs.z * duw
        + 2.0 * cs.y * cs.z * dvw
        + css.x * du
        + css.y * dv
        + css.z * dw
}

/// `smvol_LiftThirdDerivative` (curve form): from `[C', C'', C''']`, the first and
/// second partials and the third partials `[Duuu, Duuv, Duuw, Duvv, Duvw, Duww,
/// Dvvv, Dvvw, Dvww, Dwww]`.
#[must_use]
pub fn lift_third_derivative(c: [Vec3; 3], d1: [Vec3; 3], d2: [Vec3; 6], d3: [Vec3; 10]) -> Vec3 {
    let [cs, css, csss] = c;
    let [du, dv, dw] = d1;
    let [duu, duv, duw, dvv, dvw, dww] = d2;
    let [duuu, duuv, duuw, duvv, duvw, duww, dvvv, dvvw, dvww, dwww] = d3;
    let mut ret = csss.x * du + csss.y * dv + csss.z * dw;

    ret += 3.0 * (css.x * cs.x) * duu
        + 3.0 * (css.x * cs.y + css.y * cs.x) * duv
        + 3.0 * (css.x * cs.z + css.z * cs.x) * duw
        + 3.0 * (css.y * cs.y) * dvv
        + 3.0 * (css.y * cs.z + css.z * cs.y) * dvw
        + 3.0 * (css.z * cs.z) * dww;

    ret += cs.x * cs.x * cs.x * duuu
        + 3.0 * cs.x * cs.x * cs.y * duuv
        + 3.0 * cs.x * cs.x * cs.z * duuw
        + 3.0 * cs.x * cs.y * cs.y * duvv
        + 6.0 * cs.x * cs.y * cs.z * duvw
        + 3.0 * cs.x * cs.z * cs.z * duww
        + cs.y * cs.y * cs.y * dvvv
        + 3.0 * cs.y * cs.y * cs.z * dvvw
        + 3.0 * cs.y * cs.z * cs.z * dvww
        + cs.z * cs.z * cs.z * dwww;

    ret
}

/// `smvol_LiftFirstDerivative` (surface form): the first partials `[Du, Dv]` of
/// `D(S(u, v))` from the surface's `[Su, Sv]` and the volume's `[Dx, Dy, Dz]`.
#[must_use]
pub fn lift_first_derivative_srf(s1: [Vec3; 2], d1: [Vec3; 3]) -> [Vec3; 2] {
    let [su, sv] = s1;
    let [dx, dy, dz] = d1;
    let du = su.x * dx + su.y * dy + su.z * dz;

    let dv = sv.x * dx + sv.y * dy + sv.z * dz;
    [du, dv]
}

/// `smvol_LiftSecondDerivative` (surface form): `[Duu, Duv, Dvv]` from the
/// surface's `[Su, Sv]` and `[Suu, Suv, Svv]`, the volume's first partials and its
/// second partials `[Dxx, Dxy, Dxz, Dyy, Dyz, Dzz]`.
#[must_use]
pub fn lift_second_derivative_srf(
    s1: [Vec3; 2],
    s2: [Vec3; 3],
    d1: [Vec3; 3],
    d2: [Vec3; 6],
) -> [Vec3; 3] {
    let [su, sv] = s1;
    let [suu, suv, svv] = s2;
    let [dx, dy, dz] = d1;
    let [dxx, dxy, dxz, dyy, dyz, dzz] = d2;
    let duu = su.x * su.x * dxx
        + su.y * su.y * dyy
        + su.z * su.z * dzz
        + 2.0 * su.x * su.y * dxy
        + 2.0 * su.x * su.z * dxz
        + 2.0 * su.y * su.z * dyz
        + suu.x * dx
        + suu.y * dy
        + suu.z * dz;

    let duv = sv.x * su.x * dxx
        + sv.y * su.y * dyy
        + sv.z * su.z * dzz
        + (sv.x * su.y + sv.y * su.x) * dxy
        + (sv.x * su.z + sv.z * su.x) * dxz
        + (sv.y * su.z + sv.z * su.y) * dyz
        + suv.x * dx
        + suv.y * dy
        + suv.z * dz;

    let dvv = sv.x * sv.x * dxx
        + sv.y * sv.y * dyy
        + sv.z * sv.z * dzz
        + 2.0 * sv.x * sv.y * dxy
        + 2.0 * sv.x * sv.z * dxz
        + 2.0 * sv.y * sv.z * dyz
        + svv.x * dx
        + svv.y * dy
        + svv.z * dz;
    [duu, duv, dvv]
}

/// `smvol_LiftThirdDerivative` (surface form): `[Duuu, Duuv, Duvv, Dvvv]` from the
/// surface's first, second and third partials `[Suuu, Suuv, Suvv, Svvv]` and the
/// volume's first, second and third partials `[Dxxx, Dxxy, Dxxz, Dxyy, Dxyz, Dxzz,
/// Dyyy, Dyyz, Dyzz, Dzzz]`. `Duuv` and `Duvv` multiply their `x z^2` outer-derivative
/// coefficient by `Dxzz`, where upstream reuses `Dxxz` (WR-45).
#[must_use]
pub fn lift_third_derivative_srf(
    s1: [Vec3; 2],
    s2: [Vec3; 3],
    s3: [Vec3; 4],
    d1: [Vec3; 3],
    d2: [Vec3; 6],
    d3: [Vec3; 10],
) -> [Vec3; 4] {
    let [su, sv] = s1;
    let [suu, suv, svv] = s2;
    let [suuu, suuv, suvv, svvv] = s3;
    let [dx, dy, dz] = d1;
    let [dxx, dxy, dxz, dyy, dyz, dzz] = d2;
    let [dxxx, dxxy, dxxz, dxyy, dxyz, dxzz, dyyy, dyyz, dyzz, dzzz] = d3;
    let duuu = suuu.x * dx
        + suuu.y * dy
        + suuu.z * dz
        + 3.0 * (suu.x * su.x) * dxx
        + 3.0 * (suu.x * su.y + suu.y * su.x) * dxy
        + 3.0 * (suu.x * su.z + suu.z * su.x) * dxz
        + 3.0 * (suu.y * su.y) * dyy
        + 3.0 * (suu.y * su.z + suu.z * su.y) * dyz
        + 3.0 * (suu.z * su.z) * dzz
        + su.x * su.x * su.x * dxxx
        + 3.0 * su.x * su.x * su.y * dxxy
        + 3.0 * su.x * su.x * su.z * dxxz
        + 3.0 * su.x * su.y * su.y * dxyy
        + 6.0 * su.x * su.y * su.z * dxyz
        + 3.0 * su.x * su.z * su.z * dxzz
        + su.y * su.y * su.y * dyyy
        + 3.0 * su.y * su.y * su.z * dyyz
        + 3.0 * su.y * su.z * su.z * dyzz
        + su.z * su.z * su.z * dzzz;

    let duuv = suuv.x * dx
        + suuv.y * dy
        + suuv.z * dz
        + (2.0 * suv.x * su.x + sv.x * suu.x) * dxx
        + (2.0 * suv.y * su.y + sv.y * suu.y) * dyy
        + (2.0 * suv.z * su.z + sv.z * suu.z) * dzz
        + (2.0 * suv.x * su.y + sv.y * suu.x + 2.0 * su.x * suv.y + sv.x * suu.y) * dxy
        + (2.0 * suv.x * su.z + sv.z * suu.x + 2.0 * su.x * suv.z + sv.x * suu.z) * dxz
        + (2.0 * suv.y * su.z + sv.z * suu.y + 2.0 * su.y * suv.z + sv.y * suu.z) * dyz
        + (sv.y * su.x * su.x + 2.0 * sv.x * su.x * su.y) * dxxy
        + (sv.z * su.x * su.x + 2.0 * sv.x * su.x * su.z) * dxxz
        + (sv.x * su.y * su.y + 2.0 * sv.y * su.x * su.y) * dxyy
        + (2.0 * sv.y * su.x * su.z + 2.0 * sv.z * su.x * su.y + 2.0 * sv.x * su.y * su.z) * dxyz
        + (sv.x * su.z * su.z + 2.0 * sv.z * su.x * su.z) * dxzz
        + (sv.z * su.y * su.y + 2.0 * sv.y * su.y * su.z) * dyyz
        + (sv.y * su.z * su.z + 2.0 * sv.z * su.y * su.z) * dyzz
        + (sv.x * su.x * su.x) * dxxx
        + (sv.y * su.y * su.y) * dyyy
        + (sv.z * su.z * su.z) * dzzz;

    let duvv = suvv.x * dx
        + suvv.y * dy
        + suvv.z * dz
        + (2.0 * suv.x * sv.x + su.x * svv.x) * dxx
        + (2.0 * suv.y * sv.y + su.y * svv.y) * dyy
        + (2.0 * suv.z * sv.z + su.z * svv.z) * dzz
        + (2.0 * suv.x * sv.y + su.y * svv.x + 2.0 * sv.x * suv.y + su.x * svv.y) * dxy
        + (2.0 * suv.x * sv.z + su.z * svv.x + 2.0 * sv.x * suv.z + su.x * svv.z) * dxz
        + (2.0 * suv.y * sv.z + su.z * svv.y + 2.0 * sv.y * suv.z + su.y * svv.z) * dyz
        + (su.y * sv.x * sv.x + 2.0 * su.x * sv.x * sv.y) * dxxy
        + (su.z * sv.x * sv.x + 2.0 * su.x * sv.x * sv.z) * dxxz
        + (su.x * sv.y * sv.y + 2.0 * su.y * sv.x * sv.y) * dxyy
        + (2.0 * su.y * sv.x * sv.z + 2.0 * su.z * sv.x * sv.y + 2.0 * su.x * sv.y * sv.z) * dxyz
        + (su.x * sv.z * sv.z + 2.0 * su.z * sv.x * sv.z) * dxzz
        + (su.z * sv.y * sv.y + 2.0 * su.y * sv.y * sv.z) * dyyz
        + (su.y * sv.z * sv.z + 2.0 * su.z * sv.y * sv.z) * dyzz
        + (su.x * sv.x * sv.x) * dxxx
        + (su.y * sv.y * sv.y) * dyyy
        + (su.z * sv.z * sv.z) * dzzz;

    let dvvv = svvv.x * dx
        + svvv.y * dy
        + svvv.z * dz
        + 3.0 * (svv.x * sv.x) * dxx
        + 3.0 * (svv.x * sv.y + svv.y * sv.x) * dxy
        + 3.0 * (svv.x * sv.z + svv.z * sv.x) * dxz
        + 3.0 * (svv.y * sv.y) * dyy
        + 3.0 * (svv.y * sv.z + svv.z * sv.y) * dyz
        + 3.0 * (svv.z * sv.z) * dzz
        + sv.x * sv.x * sv.x * dxxx
        + 3.0 * sv.x * sv.x * sv.y * dxxy
        + 3.0 * sv.x * sv.x * sv.z * dxxz
        + 3.0 * sv.x * sv.y * sv.y * dxyy
        + 6.0 * sv.x * sv.y * sv.z * dxyz
        + 3.0 * sv.x * sv.z * sv.z * dxzz
        + sv.y * sv.y * sv.y * dyyy
        + 3.0 * sv.y * sv.y * sv.z * dyyz
        + 3.0 * sv.y * sv.z * sv.z * dyzz
        + sv.z * sv.z * sv.z * dzzz;
    [duuu, duuv, duvv, dvvv]
}

/// `smvol_LiftFirstDerivative` (volume form): the first partials `[Du, Dv, Dw]` of
/// `D(F(u, v, w))` from the base volume's `[Fu, Fv, Fw]` and the compounding
/// volume's `[Dx, Dy, Dz]`.
#[must_use]
pub fn lift_first_derivative_vol(f1: [Vec3; 3], d1: [Vec3; 3]) -> [Vec3; 3] {
    let [fu, fv, fw] = f1;
    let [dx, dy, dz] = d1;
    let du = fu.x * dx + fu.y * dy + fu.z * dz;

    let dv = fv.x * dx + fv.y * dy + fv.z * dz;

    let dw = fw.x * dx + fw.y * dy + fw.z * dz;
    [du, dv, dw]
}

/// `smvol_LiftSecondDerivative` (volume form): `[Duu, Duv, Duw, Dvv, Dvw, Dww]` from
/// the base volume's first and second partials `[Fuu, Fuv, Fuw, Fvv, Fvw, Fww]` and
/// the compounding volume's first and second partials `[Dxx, Dxy, Dxz, Dyy, Dyz,
/// Dzz]`.
#[must_use]
pub fn lift_second_derivative_vol(
    f1: [Vec3; 3],
    f2: [Vec3; 6],
    d1: [Vec3; 3],
    d2: [Vec3; 6],
) -> [Vec3; 6] {
    let [fu, fv, fw] = f1;
    let [fuu, fuv, fuw, fvv, fvw, fww] = f2;
    let [dx, dy, dz] = d1;
    let [dxx, dxy, dxz, dyy, dyz, dzz] = d2;
    let duu = fu.x * fu.x * dxx
        + fu.y * fu.y * dyy
        + fu.z * fu.z * dzz
        + 2.0 * fu.x * fu.y * dxy
        + 2.0 * fu.x * fu.z * dxz
        + 2.0 * fu.y * fu.z * dyz
        + fuu.x * dx
        + fuu.y * dy
        + fuu.z * dz;

    let duv = fv.x * fu.x * dxx
        + fv.y * fu.y * dyy
        + fv.z * fu.z * dzz
        + (fv.x * fu.y + fv.y * fu.x) * dxy
        + (fv.x * fu.z + fv.z * fu.x) * dxz
        + (fv.y * fu.z + fv.z * fu.y) * dyz
        + fuv.x * dx
        + fuv.y * dy
        + fuv.z * dz;

    let duw = fw.x * fu.x * dxx
        + fw.y * fu.y * dyy
        + fw.z * fu.z * dzz
        + (fw.x * fu.y + fw.y * fu.x) * dxy
        + (fw.x * fu.z + fw.z * fu.x) * dxz
        + (fw.y * fu.z + fw.z * fu.y) * dyz
        + fuw.x * dx
        + fuw.y * dy
        + fuw.z * dz;

    let dvv = fv.x * fv.x * dxx
        + fv.y * fv.y * dyy
        + fv.z * fv.z * dzz
        + 2.0 * fv.x * fv.y * dxy
        + 2.0 * fv.x * fv.z * dxz
        + 2.0 * fv.y * fv.z * dyz
        + fvv.x * dx
        + fvv.y * dy
        + fvv.z * dz;

    let dvw = fw.x * fv.x * dxx
        + fw.y * fv.y * dyy
        + fw.z * fv.z * dzz
        + (fw.x * fv.y + fw.y * fv.x) * dxy
        + (fw.x * fv.z + fw.z * fv.x) * dxz
        + (fw.y * fv.z + fw.z * fv.y) * dyz
        + fvw.x * dx
        + fvw.y * dy
        + fvw.z * dz;

    let dww = fw.x * fw.x * dxx
        + fw.y * fw.y * dyy
        + fw.z * fw.z * dzz
        + 2.0 * fw.x * fw.y * dxy
        + 2.0 * fw.x * fw.z * dxz
        + 2.0 * fw.y * fw.z * dyz
        + fww.x * dx
        + fww.y * dy
        + fww.z * dz;
    [duu, duv, duw, dvv, dvw, dww]
}

/// `smvol_LiftThirdDerivative` (volume form): `[Duuu, Duuv, Duuw, Duvv, Duvw, Duww,
/// Dvvv, Dvvw, Dvww, Dwww]` from the base volume's first, second and third partials
/// `[Fuuu, Fuuv, Fuuw, Fuvv, Fuvw, Fuww, Fvvv, Fvvw, Fvww, Fwww]` and the
/// compounding volume's first, second and third partials. `Duuv`, `Duuw`, `Duvv`,
/// `Duww`, `Dvvw` and `Dvww` use `Dxzz` for their `x z^2` outer-derivative term, `Duww`
/// uses `Fuw` and `Fw`, and `Dvww` uses `Fvw` and `Fw`, where upstream reuses `Dxxz`
/// and builds `Duww` / `Dvww` from `Fuv`/`Fv` and `Fvv`/`Fv` (WR-45).
#[must_use]
pub fn lift_third_derivative_vol(
    f1: [Vec3; 3],
    f2: [Vec3; 6],
    f3: [Vec3; 10],
    d1: [Vec3; 3],
    d2: [Vec3; 6],
    d3: [Vec3; 10],
) -> [Vec3; 10] {
    let [fu, fv, fw] = f1;
    let [fuu, fuv, fuw, fvv, fvw, fww] = f2;
    let [fuuu, fuuv, fuuw, fuvv, fuvw, fuww, fvvv, fvvw, fvww, fwww] = f3;
    let [dx, dy, dz] = d1;
    let [dxx, dxy, dxz, dyy, dyz, dzz] = d2;
    let [dxxx, dxxy, dxxz, dxyy, dxyz, dxzz, dyyy, dyyz, dyzz, dzzz] = d3;
    let duuu = fuuu.x * dx
        + fuuu.y * dy
        + fuuu.z * dz
        + 3.0 * (fuu.x * fu.x) * dxx
        + 3.0 * (fuu.x * fu.y + fuu.y * fu.x) * dxy
        + 3.0 * (fuu.x * fu.z + fuu.z * fu.x) * dxz
        + 3.0 * (fuu.y * fu.y) * dyy
        + 3.0 * (fuu.y * fu.z + fuu.z * fu.y) * dyz
        + 3.0 * (fuu.z * fu.z) * dzz
        + fu.x * fu.x * fu.x * dxxx
        + 3.0 * fu.x * fu.x * fu.y * dxxy
        + 3.0 * fu.x * fu.x * fu.z * dxxz
        + 3.0 * fu.x * fu.y * fu.y * dxyy
        + 6.0 * fu.x * fu.y * fu.z * dxyz
        + 3.0 * fu.x * fu.z * fu.z * dxzz
        + fu.y * fu.y * fu.y * dyyy
        + 3.0 * fu.y * fu.y * fu.z * dyyz
        + 3.0 * fu.y * fu.z * fu.z * dyzz
        + fu.z * fu.z * fu.z * dzzz;

    let duuv = fuuv.x * dx
        + fuuv.y * dy
        + fuuv.z * dz
        + (2.0 * fuv.x * fu.x + fv.x * fuu.x) * dxx
        + (2.0 * fuv.y * fu.y + fv.y * fuu.y) * dyy
        + (2.0 * fuv.z * fu.z + fv.z * fuu.z) * dzz
        + (2.0 * fuv.x * fu.y + fv.y * fuu.x + 2.0 * fu.x * fuv.y + fv.x * fuu.y) * dxy
        + (2.0 * fuv.x * fu.z + fv.z * fuu.x + 2.0 * fu.x * fuv.z + fv.x * fuu.z) * dxz
        + (2.0 * fuv.y * fu.z + fv.z * fuu.y + 2.0 * fu.y * fuv.z + fv.y * fuu.z) * dyz
        + (fv.y * fu.x * fu.x + 2.0 * fv.x * fu.x * fu.y) * dxxy
        + (fv.z * fu.x * fu.x + 2.0 * fv.x * fu.x * fu.z) * dxxz
        + (fv.x * fu.y * fu.y + 2.0 * fv.y * fu.x * fu.y) * dxyy
        + (2.0 * fv.y * fu.x * fu.z + 2.0 * fv.z * fu.x * fu.y + 2.0 * fv.x * fu.y * fu.z) * dxyz
        + (fv.x * fu.z * fu.z + 2.0 * fv.z * fu.x * fu.z) * dxzz
        + (fv.z * fu.y * fu.y + 2.0 * fv.y * fu.y * fu.z) * dyyz
        + (fv.y * fu.z * fu.z + 2.0 * fv.z * fu.y * fu.z) * dyzz
        + (fv.x * fu.x * fu.x) * dxxx
        + (fv.y * fu.y * fu.y) * dyyy
        + (fv.z * fu.z * fu.z) * dzzz;

    let duuw = fuuw.x * dx
        + fuuw.y * dy
        + fuuw.z * dz
        + (2.0 * fuw.x * fu.x + fw.x * fuu.x) * dxx
        + (2.0 * fuw.y * fu.y + fw.y * fuu.y) * dyy
        + (2.0 * fuw.z * fu.z + fw.z * fuu.z) * dzz
        + (2.0 * fuw.x * fu.y + fw.y * fuu.x + 2.0 * fu.x * fuw.y + fw.x * fuu.y) * dxy
        + (2.0 * fuw.x * fu.z + fw.z * fuu.x + 2.0 * fu.x * fuw.z + fw.x * fuu.z) * dxz
        + (2.0 * fuw.y * fu.z + fw.z * fuu.y + 2.0 * fu.y * fuw.z + fw.y * fuu.z) * dyz
        + (fw.y * fu.x * fu.x + 2.0 * fw.x * fu.x * fu.y) * dxxy
        + (fw.z * fu.x * fu.x + 2.0 * fw.x * fu.x * fu.z) * dxxz
        + (fw.x * fu.y * fu.y + 2.0 * fw.y * fu.x * fu.y) * dxyy
        + (2.0 * fw.y * fu.x * fu.z + 2.0 * fw.z * fu.x * fu.y + 2.0 * fw.x * fu.y * fu.z) * dxyz
        + (fw.x * fu.z * fu.z + 2.0 * fw.z * fu.x * fu.z) * dxzz
        + (fw.z * fu.y * fu.y + 2.0 * fw.y * fu.y * fu.z) * dyyz
        + (fw.y * fu.z * fu.z + 2.0 * fw.z * fu.y * fu.z) * dyzz
        + (fw.x * fu.x * fu.x) * dxxx
        + (fw.y * fu.y * fu.y) * dyyy
        + (fw.z * fu.z * fu.z) * dzzz;

    let duvv = fuvv.x * dx
        + fuvv.y * dy
        + fuvv.z * dz
        + (2.0 * fuv.x * fv.x + fu.x * fvv.x) * dxx
        + (2.0 * fuv.y * fv.y + fu.y * fvv.y) * dyy
        + (2.0 * fuv.z * fv.z + fu.z * fvv.z) * dzz
        + (2.0 * fuv.x * fv.y + fu.y * fvv.x + 2.0 * fv.x * fuv.y + fu.x * fvv.y) * dxy
        + (2.0 * fuv.x * fv.z + fu.z * fvv.x + 2.0 * fv.x * fuv.z + fu.x * fvv.z) * dxz
        + (2.0 * fuv.y * fv.z + fu.z * fvv.y + 2.0 * fv.y * fuv.z + fu.y * fvv.z) * dyz
        + (fu.y * fv.x * fv.x + 2.0 * fu.x * fv.x * fv.y) * dxxy
        + (fu.z * fv.x * fv.x + 2.0 * fu.x * fv.x * fv.z) * dxxz
        + (fu.x * fv.y * fv.y + 2.0 * fu.y * fv.x * fv.y) * dxyy
        + (2.0 * fu.y * fv.x * fv.z + 2.0 * fu.z * fv.x * fv.y + 2.0 * fu.x * fv.y * fv.z) * dxyz
        + (fu.x * fv.z * fv.z + 2.0 * fu.z * fv.x * fv.z) * dxzz
        + (fu.z * fv.y * fv.y + 2.0 * fu.y * fv.y * fv.z) * dyyz
        + (fu.y * fv.z * fv.z + 2.0 * fu.z * fv.y * fv.z) * dyzz
        + (fu.x * fv.x * fv.x) * dxxx
        + (fu.y * fv.y * fv.y) * dyyy
        + (fu.z * fv.z * fv.z) * dzzz;

    let duvw = fuvw.x * dx
        + fuvw.y * dy
        + fuvw.z * dz
        + (fvw.x * fu.x + fw.x * fuv.x + fv.x * fuw.x) * dxx
        + (fvw.x * fu.y + fvw.y * fu.x + fw.y * fuv.x + fv.x * fuw.y + fv.y * fuw.x + fw.x * fuv.y)
            * dxy
        + (fvw.x * fu.z + fvw.z * fu.x + fw.z * fuv.x + fv.x * fuw.z + fv.z * fuw.x + fw.x * fuv.z)
            * dxz
        + (fvw.y * fu.y + fw.y * fuv.y + fv.y * fuw.y) * dyy
        + (fvw.y * fu.z + fvw.z * fu.y + fw.z * fuv.y + fv.y * fuw.z + fv.z * fuw.y + fw.y * fuv.z)
            * dyz
        + (fvw.z * fu.z + fw.z * fuv.z + fv.z * fuw.z) * dzz
        + (fw.x * fv.x * fu.x) * dxxx
        + (fw.y * fv.x * fu.x + fw.x * (fv.x * fu.y + fv.y * fu.x)) * dxxy
        + (fw.z * fv.x * fu.x + fw.x * (fv.x * fu.z + fv.z * fu.x)) * dxxz
        + (fw.x * fv.y * fu.y + fw.y * (fv.x * fu.y + fv.y * fu.x)) * dxyy
        + (fw.z * (fv.x * fu.y + fv.y * fu.x)
            + fw.y * (fv.x * fu.z + fv.z * fu.x)
            + fw.x * (fv.y * fu.z + fv.z * fu.y))
            * dxyz
        + (fw.y * fv.y * fu.y) * dyyy
        + (fw.z * fv.y * fu.y + fw.y * (fv.y * fu.z + fv.z * fu.y)) * dyyz
        + (fw.x * fv.z * fu.z + fw.z * (fv.x * fu.z + fv.z * fu.x)) * dxzz
        + (fw.y * fv.z * fu.z + fw.z * (fv.y * fu.z + fv.z * fu.y)) * dyzz
        + (fw.z * fv.z * fu.z) * dzzz;

    let duww = fuww.x * dx
        + fuww.y * dy
        + fuww.z * dz
        + (2.0 * fuw.x * fw.x + fu.x * fww.x) * dxx
        + (2.0 * fuw.y * fw.y + fu.y * fww.y) * dyy
        + (2.0 * fuw.z * fw.z + fu.z * fww.z) * dzz
        + (2.0 * fuw.x * fw.y + fu.y * fww.x + 2.0 * fw.x * fuw.y + fu.x * fww.y) * dxy
        + (2.0 * fuw.x * fw.z + fu.z * fww.x + 2.0 * fw.x * fuw.z + fu.x * fww.z) * dxz
        + (2.0 * fuw.y * fw.z + fu.z * fww.y + 2.0 * fw.y * fuw.z + fu.y * fww.z) * dyz
        + (fu.y * fw.x * fw.x + 2.0 * fu.x * fw.x * fw.y) * dxxy
        + (fu.z * fw.x * fw.x + 2.0 * fu.x * fw.x * fw.z) * dxxz
        + (fu.x * fw.y * fw.y + 2.0 * fu.y * fw.x * fw.y) * dxyy
        + (2.0 * fu.y * fw.x * fw.z + 2.0 * fu.z * fw.x * fw.y + 2.0 * fu.x * fw.y * fw.z) * dxyz
        + (fu.x * fw.z * fw.z + 2.0 * fu.z * fw.x * fw.z) * dxzz
        + (fu.z * fw.y * fw.y + 2.0 * fu.y * fw.y * fw.z) * dyyz
        + (fu.y * fw.z * fw.z + 2.0 * fu.z * fw.y * fw.z) * dyzz
        + (fu.x * fw.x * fw.x) * dxxx
        + (fu.y * fw.y * fw.y) * dyyy
        + (fu.z * fw.z * fw.z) * dzzz;

    let dvvv = fvvv.x * dx
        + fvvv.y * dy
        + fvvv.z * dz
        + 3.0 * (fvv.x * fv.x) * dxx
        + 3.0 * (fvv.x * fv.y + fvv.y * fv.x) * dxy
        + 3.0 * (fvv.x * fv.z + fvv.z * fv.x) * dxz
        + 3.0 * (fvv.y * fv.y) * dyy
        + 3.0 * (fvv.y * fv.z + fvv.z * fv.y) * dyz
        + 3.0 * (fvv.z * fv.z) * dzz
        + fv.x * fv.x * fv.x * dxxx
        + 3.0 * fv.x * fv.x * fv.y * dxxy
        + 3.0 * fv.x * fv.x * fv.z * dxxz
        + 3.0 * fv.x * fv.y * fv.y * dxyy
        + 6.0 * fv.x * fv.y * fv.z * dxyz
        + 3.0 * fv.x * fv.z * fv.z * dxzz
        + fv.y * fv.y * fv.y * dyyy
        + 3.0 * fv.y * fv.y * fv.z * dyyz
        + 3.0 * fv.y * fv.z * fv.z * dyzz
        + fv.z * fv.z * fv.z * dzzz;

    let dvvw = fvvw.x * dx
        + fvvw.y * dy
        + fvvw.z * dz
        + (2.0 * fvw.x * fv.x + fw.x * fvv.x) * dxx
        + (2.0 * fvw.y * fv.y + fw.y * fvv.y) * dyy
        + (2.0 * fvw.z * fv.z + fw.z * fvv.z) * dzz
        + (2.0 * fvw.x * fv.y + fw.y * fvv.x + 2.0 * fv.x * fvw.y + fw.x * fvv.y) * dxy
        + (2.0 * fvw.x * fv.z + fw.z * fvv.x + 2.0 * fv.x * fvw.z + fw.x * fvv.z) * dxz
        + (2.0 * fvw.y * fv.z + fw.z * fvv.y + 2.0 * fv.y * fvw.z + fw.y * fvv.z) * dyz
        + (fw.y * fv.x * fv.x + 2.0 * fw.x * fv.x * fv.y) * dxxy
        + (fw.z * fv.x * fv.x + 2.0 * fw.x * fv.x * fv.z) * dxxz
        + (fw.x * fv.y * fv.y + 2.0 * fw.y * fv.x * fv.y) * dxyy
        + (2.0 * fw.y * fv.x * fv.z + 2.0 * fw.z * fv.x * fv.y + 2.0 * fw.x * fv.y * fv.z) * dxyz
        + (fw.x * fv.z * fv.z + 2.0 * fw.z * fv.x * fv.z) * dxzz
        + (fw.z * fv.y * fv.y + 2.0 * fw.y * fv.y * fv.z) * dyyz
        + (fw.y * fv.z * fv.z + 2.0 * fw.z * fv.y * fv.z) * dyzz
        + (fw.x * fv.x * fv.x) * dxxx
        + (fw.y * fv.y * fv.y) * dyyy
        + (fw.z * fv.z * fv.z) * dzzz;

    let dvww = fvww.x * dx
        + fvww.y * dy
        + fvww.z * dz
        + (2.0 * fvw.x * fw.x + fv.x * fww.x) * dxx
        + (2.0 * fvw.y * fw.y + fv.y * fww.y) * dyy
        + (2.0 * fvw.z * fw.z + fv.z * fww.z) * dzz
        + (2.0 * fvw.x * fw.y + fv.y * fww.x + 2.0 * fw.x * fvw.y + fv.x * fww.y) * dxy
        + (2.0 * fvw.x * fw.z + fv.z * fww.x + 2.0 * fw.x * fvw.z + fv.x * fww.z) * dxz
        + (2.0 * fvw.y * fw.z + fv.z * fww.y + 2.0 * fw.y * fvw.z + fv.y * fww.z) * dyz
        + (fv.y * fw.x * fw.x + 2.0 * fv.x * fw.x * fw.y) * dxxy
        + (fv.z * fw.x * fw.x + 2.0 * fv.x * fw.x * fw.z) * dxxz
        + (fv.x * fw.y * fw.y + 2.0 * fv.y * fw.x * fw.y) * dxyy
        + (2.0 * fv.y * fw.x * fw.z + 2.0 * fv.z * fw.x * fw.y + 2.0 * fv.x * fw.y * fw.z) * dxyz
        + (fv.x * fw.z * fw.z + 2.0 * fv.z * fw.x * fw.z) * dxzz
        + (fv.z * fw.y * fw.y + 2.0 * fv.y * fw.y * fw.z) * dyyz
        + (fv.y * fw.z * fw.z + 2.0 * fv.z * fw.y * fw.z) * dyzz
        + (fv.x * fw.x * fw.x) * dxxx
        + (fv.y * fw.y * fw.y) * dyyy
        + (fv.z * fw.z * fw.z) * dzzz;

    let dwww = fwww.x * dx
        + fwww.y * dy
        + fwww.z * dz
        + 3.0 * (fww.x * fw.x) * dxx
        + 3.0 * (fww.x * fw.y + fww.y * fw.x) * dxy
        + 3.0 * (fww.x * fw.z + fww.z * fw.x) * dxz
        + 3.0 * (fww.y * fw.y) * dyy
        + 3.0 * (fww.y * fw.z + fww.z * fw.y) * dyz
        + 3.0 * (fww.z * fw.z) * dzz
        + fw.x * fw.x * fw.x * dxxx
        + 3.0 * fw.x * fw.x * fw.y * dxxy
        + 3.0 * fw.x * fw.x * fw.z * dxxz
        + 3.0 * fw.x * fw.y * fw.y * dxyy
        + 6.0 * fw.x * fw.y * fw.z * dxyz
        + 3.0 * fw.x * fw.z * fw.z * dxzz
        + fw.y * fw.y * fw.y * dyyy
        + 3.0 * fw.y * fw.y * fw.z * dyyz
        + 3.0 * fw.y * fw.z * fw.z * dyzz
        + fw.z * fw.z * fw.z * dzzz;
    [duuu, duuv, duuw, duvv, duvw, duww, dvvv, dvvw, dvww, dwww]
}

/// `smvol_ConcatEvals`: the evaluations `0..=n` (`D[u][v][w]`, `(n+1)^3` each) of
/// `Second(First(uvw))` from `first` and `second` (taken at `first`'s position),
/// with the chain rule up to third derivatives. Slots the chain rule does not fill
/// (mixed partials above order `n`) are [`Vec3::UNDEF`].
///
/// # Errors
///
/// [`SolidError::InvalidInput`] when an array is shorter than `(n+1)^3` or the size
/// overflows.
pub fn concat_evals(n: usize, first: &[Vec3], second: &[Vec3]) -> Result<Vec<Vec3>> {
    let size = eval_size(n, OP_CONCAT)?;
    if first.len() < size || second.len() < size {
        return Err(SolidError::invalid_input(
            OP_CONCAT,
            "evaluation array shorter than (n+1)^3",
        ));
    }
    let n1 = n + 1;
    let sv = |u: usize, v: usize, w: usize| (u * n1 + v) * n1 + w;
    let f = |u: usize, v: usize, w: usize| at(first, sv(u, v, w), OP_CONCAT);
    let s = |u: usize, v: usize, w: usize| at(second, sv(u, v, w), OP_CONCAT);

    let mut calc = vec![Vec3::UNDEF; size];
    let mut put = |(u, vv, w): (usize, usize, usize), v: Vec3| {
        if let Some(slot) = calc.get_mut(sv(u, vv, w)) {
            *slot = v;
        }
    };

    // compounded position
    put((0, 0, 0), s(0, 0, 0)?);

    // compounded 1st derivs
    if n >= 1 {
        let f1 = [f(1, 0, 0)?, f(0, 1, 0)?, f(0, 0, 1)?];
        let s1 = [s(1, 0, 0)?, s(0, 1, 0)?, s(0, 0, 1)?];
        let [du, dv, dw] = lift_first_derivative_vol(f1, s1);
        put((1, 0, 0), du);
        put((0, 1, 0), dv);
        put((0, 0, 1), dw);

        // 2nd derivs
        if n >= 2 {
            let f2 = [
                f(2, 0, 0)?,
                f(1, 1, 0)?,
                f(1, 0, 1)?,
                f(0, 2, 0)?,
                f(0, 1, 1)?,
                f(0, 0, 2)?,
            ];
            let s2 = [
                s(2, 0, 0)?,
                s(1, 1, 0)?,
                s(1, 0, 1)?,
                s(0, 2, 0)?,
                s(0, 1, 1)?,
                s(0, 0, 2)?,
            ];
            let [duu, duv, duw, dvv, dvw, dww] = lift_second_derivative_vol(f1, f2, s1, s2);
            put((2, 0, 0), duu);
            put((1, 1, 0), duv);
            put((1, 0, 1), duw);
            put((0, 2, 0), dvv);
            put((0, 1, 1), dvw);
            put((0, 0, 2), dww);

            // 3rd derivs
            if n >= 3 {
                let f3 = [
                    f(3, 0, 0)?,
                    f(2, 1, 0)?,
                    f(2, 0, 1)?,
                    f(1, 2, 0)?,
                    f(1, 1, 1)?,
                    f(1, 0, 2)?,
                    f(0, 3, 0)?,
                    f(0, 2, 1)?,
                    f(0, 1, 2)?,
                    f(0, 0, 3)?,
                ];
                let s3 = [
                    s(3, 0, 0)?,
                    s(2, 1, 0)?,
                    s(2, 0, 1)?,
                    s(1, 2, 0)?,
                    s(1, 1, 1)?,
                    s(1, 0, 2)?,
                    s(0, 3, 0)?,
                    s(0, 2, 1)?,
                    s(0, 1, 2)?,
                    s(0, 0, 3)?,
                ];
                let d3 = lift_third_derivative_vol(f1, f2, f3, s1, s2, s3);
                let slots = [
                    (3, 0, 0),
                    (2, 1, 0),
                    (2, 0, 1),
                    (1, 2, 0),
                    (1, 1, 1),
                    (1, 0, 2),
                    (0, 3, 0),
                    (0, 2, 1),
                    (0, 1, 2),
                    (0, 0, 3),
                ];
                for (slot, v) in slots.into_iter().zip(d3) {
                    put(slot, v);
                }
            }
        }
    }
    Ok(calc)
}
