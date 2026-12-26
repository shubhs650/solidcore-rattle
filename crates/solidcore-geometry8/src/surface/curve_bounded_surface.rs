// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::curve_bounded_surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::curve_bounded_surface::*;
pub(crate) use ::solidcore_geometry6::surface::curve_bounded_surface::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::{
    self as surface_p2, check_geometry_nesting, GeometricProperties, NestedGeometry, Surface,
    SurfaceKind,
};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};
use crate::topology::geometry_write::{write_curve_at, write_surface_at};

/// Methods of [`CurveBoundedSurface`] that need more than its own crate has.
pub trait CurveBoundedSurfaceInGeometry8: Sized {
    fn evaluate_normal(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Vec3>;
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_simple(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        u_side: Side,
        v_side: Side,
        only_upper_half: bool,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_normal_at_singularity(
        &self,
        k: &Kernel,
        uv: Point2,
        tol_3d: f64,
    ) -> Result<Vec3>;
    fn evaluate_geometric(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<GeometricProperties>;
    fn evaluate_normal_section(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
        direction: Vec3,
    ) -> Result<NormalSection>;
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    fn evaluate_step(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        u_side: Side,
        v_side: Side,
        only_upper_half: bool,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_step_point(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
}

impl CurveBoundedSurfaceInGeometry8 for CurveBoundedSurface {
    /// The basis surface's unit normal at `uv` (`EvaluateNormal`).
    ///
    /// # Errors
    ///
    /// Those of the basis surface's [`Surface::evaluate_normal`].
    fn evaluate_normal(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Vec3> {
        // pass the call along
        self.basis.evaluate_normal(k, uv, u_side, v_side)
    }

    /// The basis surface's point and partial derivatives at `uv` (`Evaluate`).
    ///
    /// # Errors
    ///
    /// Those of the basis surface's [`Surface::evaluate`].
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.basis
            .evaluate(k, uv, highest_u_deriv, highest_v_deriv, flags)
    }

    /// The basis surface's derivatives at `uv` without zero-tangent adjustments
    /// (`EvaluateSimple`).
    ///
    /// # Errors
    ///
    /// Those of the basis surface's evaluation.
    fn evaluate_simple(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        u_side: Side,
        v_side: Side,
        only_upper_half: bool,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.basis.evaluate_simple(
            k,
            uv,
            highest_u_deriv,
            highest_v_deriv,
            EvaluateFlags {
                u_side,
                v_side,
                only_upper_half,
                non_zero_tangents: false,
            },
        )
    }

    /// The basis surface's normal at a singular `uv` (`EvaluateNormalAtSingularity`;
    /// upstream's default `d3dTol` is [`EFF_ZERO`]).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::evaluate_normal_at_singularity`] of the basis surface.
    fn evaluate_normal_at_singularity(
        &self,
        k: &Kernel,
        uv: Point2,
        tol_3d: f64,
    ) -> Result<Vec3> {
        self.basis().evaluate_normal_at_singularity(k, uv, tol_3d)
    }

    /// The basis surface's curvatures, fundamental forms and principal directions at
    /// `uv` (`EvaluateGeometric`).
    ///
    /// # Errors
    ///
    /// Those of the basis surface's [`Surface::evaluate_geometric`].
    fn evaluate_geometric(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<GeometricProperties> {
        self.basis.evaluate_geometric(k, uv, u_side, v_side)
    }

    /// The basis surface's normal section in `direction` at `uv`
    /// (`EvaluateNormalSection`).
    ///
    /// # Errors
    ///
    /// Those of the basis surface's [`Surface::evaluate_normal_section`].
    fn evaluate_normal_section(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
        direction: Vec3,
    ) -> Result<NormalSection> {
        let section = self
            .basis
            .evaluate_normal_section(k, uv, u_side, v_side, direction)?;
        Ok(NormalSection {
            tangent_plane_direction: section.tangent,
            curvature: section.curvature,
            normal: section.normal,
        })
    }

    /// The basis surface's point at `uv` (`EvaluatePoint`).
    ///
    /// # Errors
    ///
    /// Those of the basis surface's [`Surface::evaluate_point`].
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        self.basis.evaluate_point(k, uv)
    }

    /// The basis surface's derivatives at `uv` in its STEP parameterisation
    /// (`EvaluateSTEP`).
    ///
    /// # Errors
    ///
    /// Those of the basis surface's evaluation.
    fn evaluate_step(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        u_side: Side,
        v_side: Side,
        only_upper_half: bool,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.basis.evaluate_step(
            k,
            uv,
            highest_u_deriv,
            highest_v_deriv,
            EvaluateFlags {
                u_side,
                v_side,
                only_upper_half,
                non_zero_tangents: true,
            },
        )
    }

    /// The basis surface's point at `uv` in its STEP parameterisation
    /// (`EvaluateSTEPPoint`).
    ///
    /// # Errors
    ///
    /// Those of the basis surface's evaluation.
    fn evaluate_step_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        self.basis.evaluate_step_point(k, uv)
    }
}
