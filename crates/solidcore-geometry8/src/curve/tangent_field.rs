// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::tangent_field` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::tangent_field::*;
pub(crate) use ::solidcore_geometry6::curve::tangent_field::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{
    self as curve_base, at, Curve, CurveEvaluate, CRV_ON_SURF_TYPE, TANGENT_FIELD_TYPE,
};
use crate::error::curve::CurveFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{EFF_ZERO, PI};
use crate::surface::surface::p2::{Surface, SurfaceEvaluate};
use crate::topology::database_io::{DatabaseReader, FileType};

/// `EvaluatePoint` on the parts of a tangent field (the borrowed [`TangentField`] and
/// the owned [`TangentFieldCurve`] share it).
pub fn field_point<S: SurfaceEvaluate>(
    k: &Kernel,
    uv_curve: &Curve,
    surface: &S,
    start_tangent: Vec3,
    end_tangent: Vec3,
    t: f64,
) -> Result<Point3> {
    // locals
    let param_tol = 1.0e-8;
    // CO-PORT(curve.crv_on_surf): SmCrvOnSurf::GetNaturalInterval
    let ivl = uv_curve.natural_interval();

    // Start Param Value - return stored StartTangent
    if t < ivl.min() + param_tol + EFF_ZERO {
        return Ok(start_tangent);
    }

    // End Param Value - return stored EndTangent
    if t > ivl.max() - param_tol - EFF_ZERO {
        return Ok(end_tangent);
    }

    // linear normalized parameter
    let mut dt = (t - ivl.min()) / ivl.length();

    // Cosine smoothed normalized parameter - dT/dParameter at 0 and 1 = 0
    // This yields a vanishing twist vector at the ends of the tangent interpolation.
    // note: dT = 1.0 at minParam and dT = 0.0 at maxParam
    dt *= PI;
    dt = 0.5 * det::cos(dt) + 0.5;

    // sTangentField(dParam) value is an interpolated value of the stored endTangentField values
    let tangent_field = start_tangent * dt + end_tangent * (1.0 - dt);

    // Get NormalPlane to m_pSurface at the m_pUVCurve(dParameter) point
    let pnt = uv_curve.evaluate_point(k, t)?;
    let uv = Point2::new(pnt.x, pnt.y);

    let unit_normal = surface_evaluate_normal(k, surface, uv)?;

    // return value = sTangentField projection onto the tangent plane
    Ok(tangent_field.project_to_plane(unit_normal))
}

/// Methods of [`TangentFieldCurve`] that need more than its own crate has.
pub trait TangentFieldCurveInGeometry8: Sized {
    fn new(
        k: &Kernel,
        uv_curve: Curve,
        surface: Surface,
        dir_type: TangentDirType,
        start_tangent: Vec3,
        end_tangent: Vec3,
        uv_domain: Option<Extent2d>,
    ) -> Result<Self>;
    fn evaluate_point_itself(&self, k: &Kernel, t: f64) -> Result<Point3>;
    fn evaluate_derivs(&self, k: &Kernel, t: f64, num_derivs: usize) -> Result<Vec<Vec3>>;
}

impl TangentFieldCurveInGeometry8 for TangentFieldCurve {
    /// The data constructor: the field of `start_tangent` .. `end_tangent` along
    /// `uv_curve` on `surface`, restricted to `uv_domain` (`None` = the surface's
    /// natural UV domain). The base shares both parts (owner flag 0).
    ///
    /// # Errors
    ///
    /// Those of [`CrvOnSurf::new`].
    fn new(
        k: &Kernel,
        uv_curve: Curve,
        surface: Surface,
        dir_type: TangentDirType,
        start_tangent: Vec3,
        end_tangent: Vec3,
        uv_domain: Option<Extent2d>,
    ) -> Result<Self> {
        Ok(Self {
            base: CrvOnSurf::new(k, uv_curve, surface, uv_domain, 0)?,
            dir_type: dir_type.code(),
            start_tangent,
            end_tangent,
        })
    }

    /// The field value at `t` (`EvaluatePoint`), as [`TangentField::evaluate_point`].
    ///
    /// # Errors
    ///
    /// Those of the UV curve's evaluation and the surface normal.
    fn evaluate_point_itself(&self, k: &Kernel, t: f64) -> Result<Point3> {
        field_point(
            k,
            self.base.uv_curve(),
            self.base.surface(),
            self.start_tangent,
            self.end_tangent,
            t,
        )
    }

    /// The field value at `t` and, for `num_derivs == 1`, its forward-difference
    /// derivative (`Evaluate`), as [`TangentField::evaluate`].
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `num_derivs > 1`; those of [`Self::evaluate_point`].
    // (the port's name, and not `evaluate`: `CurveEvaluate` has that with other arguments)
    fn evaluate_derivs(&self, k: &Kernel, t: f64, num_derivs: usize) -> Result<Vec<Vec3>> {
        field_evaluate(|t| self.evaluate_point(k, t), t, num_derivs)
    }
}

impl CurveEvaluate for TangentFieldCurve {
    fn dim(&self) -> u64 {
        self.base.dim()
    }

    fn natural_interval(&self) -> Extent1d {
        Self::natural_interval(self)
    }

    fn evaluate(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        _from_left: bool,
        _non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        Self::evaluate_derivs(self, k, t, num_derivs)
    }

    fn evaluate_point(&self, k: &Kernel, t: f64) -> Result<Point3> {
        Self::evaluate_point_itself(self, k, t)
    }

    fn as_crv_on_surf(&self) -> Option<&CrvOnSurf> {
        Some(&self.base)
    }
}

/// `m_pSurface->EvaluateNormal(uv, TRUE, TRUE, normal)`.
fn surface_evaluate_normal<S: SurfaceEvaluate>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
) -> Result<Vec3> {
    surface.evaluate_normal(
        k,
        uv,
        crate::nurbs::knots::Side::Left,
        crate::nurbs::knots::Side::Left,
    )
}
