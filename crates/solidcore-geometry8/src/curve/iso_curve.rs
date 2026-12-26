// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::iso_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::iso_curve::*;
pub(crate) use ::solidcore_geometry6::curve::iso_curve::*;
use crate::methods::*;

use crate::curve::curve::p2::{self as curve_base, ISO_CURVE_TYPE};
use crate::curve::curve::Curve;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::Surface;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`IsoCurve`] that need more than its own crate has.
pub trait IsoCurveInGeometry8: Sized {
    fn from_surface(
        k: &Kernel,
        surface: Surface,
        surf_param: SurfParamType,
        iso_parameter: f64,
        from_left: bool,
        clamp_input: bool,
    ) -> Result<Self>;
    fn create_uv_iso_line_with_nurb(&self, k: &Kernel) -> Result<Curve>;
    fn calculate_continuities(
        &self,
        k: &Kernel,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)>;
    fn evaluate_itself(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>>;
    fn evaluate_point_itself(&self, k: &Kernel, t: f64) -> Result<Point3>;
    fn knots(&self, interval: Option<&Extent1d>) -> Result<(Vec<f64>, Vec<usize>)>;
}

impl IsoCurveInGeometry8 for IsoCurve {
    /// The implicit iso curve of any concrete surface, preserving its evaluation dispatch.
    /// With `clamp_input` the iso parameter is clamped to the surface's natural domain
    /// (`GetNaturalUVDomain`, which makes a lazy analytic's missing NURB).
    ///
    /// # Errors
    ///
    /// `InvalidInput` when `surface` nests deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING) - 1;
    /// [`SolidError::Unported`] from making the NURB.
    fn from_surface(
        k: &Kernel,
        surface: Surface,
        surf_param: SurfParamType,
        iso_parameter: f64,
        from_left: bool,
        clamp_input: bool,
    ) -> Result<Self> {
        surface.check_evaluation_copy_depth(1)?;
        let clamp_domain = if clamp_input {
            Some(surface.natural_uv_domain_with_nurb(k)?)
        } else {
            None
        };
        Ok(Self::from_surface_inner(
            surface,
            surf_param,
            iso_parameter,
            from_left,
            clamp_domain,
        ))
    }

    /// [`IsoCurve::create_uv_iso_line`] over the surface's natural domain as upstream
    /// reads it (`GetNaturalUVDomain`, which makes a lazy analytic's missing NURB).
    ///
    /// # Errors
    ///
    /// Those of [`IsoCurve::create_uv_iso_line`]; [`SolidError::Unported`] from making
    /// the NURB.
    fn create_uv_iso_line_with_nurb(&self, k: &Kernel) -> Result<Curve> {
        self.uv_iso_line(self.surface.natural_uv_domain_with_nurb(k)?)
    }

    /// The minimum continuity and the continuities at the knots, inherited from the
    /// surface along the varying coordinate (`CalculateContinuities`).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] (`SmSurface::CalculateContinuities`).
    fn calculate_continuities(
        &self,
        k: &Kernel,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        surface_calculate_continuities(k, &self.surface, self.varying_direction())
    }

    /// Position and derivatives `0..=num_derivs` at `t` (`Evaluate`): the surface's
    /// derivatives along the curve direction, with `from_left` for the curve parameter
    /// and the stored flag for the iso parameter.
    ///
    /// # Errors
    ///
    /// Those of the surface evaluation ([`BSplineSurface::evaluate`]).
    fn evaluate_itself(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        let side = |left: bool| if left { Side::Left } else { Side::Right };
        let uv = self.uv(t);
        let (num_u, num_v, u_left, v_left) = if self.surf_param == SurfParamType::U {
            // Constant U curve
            (0, num_derivs, self.from_left, from_left)
        } else {
            // Constant V curve
            (num_derivs, 0, from_left, self.from_left)
        };
        let d = self.surface.evaluate(
            k,
            uv,
            num_u,
            num_v,
            EvaluateFlags {
                u_side: side(u_left),
                v_side: side(v_left),
                only_upper_half: false,
                non_zero_tangents,
            },
        )?;
        // one of the orders is zero: the flat `[nu + 1][nv + 1]` array is the curve's
        Ok(d.into_iter().flatten().collect())
    }

    /// The point at `t` (`EvaluatePoint`).
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::evaluate_point`] (`SM_ERR` without NURB).
    fn evaluate_point_itself(&self, k: &Kernel, t: f64) -> Result<Point3> {
        self.surface.evaluate_point(k, self.uv(t))
    }

    /// The distinct knots and multiplicities of the surface across the iso direction,
    /// optionally only those in `interval` (`GetKnots`).
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::knots`] (`SM_ERR` without NURB).
    fn knots(&self, interval: Option<&Extent1d>) -> Result<(Vec<f64>, Vec<usize>)> {
        self.surface.knots(self.varying_direction(), interval)
    }
}

// ---- unported callees -------------------------------------------------------------

/// `SmSurface::CalculateContinuities(eSurfParam, ..)` (not overridden by
/// `SmBSplineSurface`).
fn surface_calculate_continuities(
    k: &Kernel,
    srf: &Surface,
    surf_param: SurfParamType,
) -> Result<(ContinuityType, Vec<ContinuityType>)> {
    srf.calculate_continuities(k, surf_param)
}
