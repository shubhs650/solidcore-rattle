// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_silhouette` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_silhouette::*;
pub(crate) use ::solidcore_geometry8::intersect::surface_silhouette::*;
use crate::methods::*;

use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::circle_find_silhouette_points;
use crate::geom::global_solver::{Branch, GlobalSolver};
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::geom::tol::are_same;
use crate::geom::tree::{AuxDataType, NodeData, SurfaceAux};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_tracer::{
    BoundaryCurve, SurfaceTrace, SurfaceTracer, TracePoint, TracePointType,
};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::curve_bounded_surface::NormalSection;
use crate::surface::surface::p2::{drop_vectors, evaluate_geometric, GeometricProperties};
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_cache::SurfaceCache;

/// Methods of [`SurfaceSilhouette`] that need more than its own crate has.
pub trait SurfaceSilhouetteInGeometry9<'s>: Sized {
    fn new(
        k: &'s Kernel,
        surface: &'s Surface,
        uv_domain: &Extent2d,
        perspective: bool,
        eye: Vec3,
    ) -> Result<Self>;
}

impl<'s> SurfaceSilhouetteInGeometry9<'s> for SurfaceSilhouette<'s> {
    /// `SmSurfaceSilhouette(cpSurface, crUVDomain, bPerspective, crEye)`: the base
    /// tracer over `uv_domain`; a view direction is unitized (a zero one becomes
    /// `(0, 0, 1)`; upstream only asserts it is non-zero).
    ///
    /// # Errors
    ///
    /// Those of [`SurfaceTracer::new`].
    fn new(
        k: &'s Kernel,
        surface: &'s Surface,
        uv_domain: &Extent2d,
        perspective: bool,
        eye: Vec3,
    ) -> Result<Self> {
        let base = SurfaceTracer::new(k, surface, uv_domain)?;
        let mut eye = eye;
        if !perspective {
            eye = eye.unitize_or_z();
        }
        Ok(Self {
            kernel: k,
            base,
            perspective,
            eye,
        })
    }
}
