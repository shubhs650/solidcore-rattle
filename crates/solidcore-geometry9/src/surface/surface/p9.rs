// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p9` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p9::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p9::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p9::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p9::*;
use crate::methods::*;

use std::borrow::Cow;

use super::p1::CsiGlobalSolver;
use super::p2::{merge_double_arrays, Surface, SurfaceKind};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p3::{local_curve_intersect, PointSolveOptions};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    Branch, GlobalSolve, GlobalSolver, PreferredSolution, SolutionPairType, SolverOperation,
};
use crate::geom::solution_array::{Solution, SolutionObject, SolutionType, SortKey};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO_SQRT;
use crate::math::{max2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::surface::surface_cache::{BezierPatch, SolveModes};

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part20: Sized {
    fn create_iso_boundaries(
        &self,
        k: &Kernel,
        direction: SurfParamType,
        tolerance: f64,
    ) -> Result<Option<(Curve, Curve)>>;
}

impl SurfaceInGeometry9Part20 for Surface {
    /// Creates the curves at the minimum and maximum natural-domain boundary in
    /// `direction`. Other enumerators leave both outputs unset, as upstream.
    /// The curves keep the kind the surface's `CreateIsoParametricCurve` override
    /// builds (`SmLine` for plane lines and cone rulings, `SmCircle` for revolution
    /// sweeps): upstream's `SmBSplineCurve*` outputs dispatch on it.
    ///
    /// # Errors
    /// Those of iso-curve construction; `Unported` for unsupported surface kinds.
    fn create_iso_boundaries(
        &self,
        k: &Kernel,
        direction: SurfParamType,
        tolerance: f64,
    ) -> Result<Option<(Curve, Curve)>> {
        let domain = self.natural_uv_domain_with_nurb(k)?;
        let (min, max) = match direction {
            SurfParamType::U => (domain.min().x, domain.max().x),
            SurfParamType::V => (domain.min().y, domain.max().y),
            _ => return Ok(None),
        };
        let first = typed_iso_curve(k, self, direction, min, tolerance)?.1;
        let second = typed_iso_curve(k, self, direction, max, tolerance)?.1;
        Ok(Some((first, second)))
    }
}
