// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p1::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::curve::p3::PointSolveOptions;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::CURVE_CLASSIFICATION_TYPE;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{
    ang_tol_rad, eff_zero, eff_zero_param, xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d,
    zone_tol_3d, ScaledZero, SmallTopoType, UNINIT_TOL,
};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::math::gamma;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::normal_cone::intersection_reach;
use crate::surface::surface::Surface;
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;
use crate::EntityRef;

use crate::error::intersect::IntersectFailure;

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInGeometry7<O: ClassObject + 'static>: Sized {
    fn source_reach_in(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        working: &Curve,
    ) -> Result<SourceReach>;
    fn source_reach_at_point(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        working: &Curve,
        point: Point3,
    ) -> Result<SourceReach>;
}

impl<O: ClassObject + 'static> CurveClassificationInGeometry7<O> for CurveClassification<O> {
    /// Not upstream: how far across itself the classified curve `working` is known
    /// (docs/booleans.md, "Seams and poles"): what was set; else, for the intersection
    /// curve of the classification's two surfaces (`SetIntersectData`), its tolerance over
    /// the sine of the least angle between them along it, enclosed
    /// ([`intersection_reach`]), unbounded where none is proved; else the curve's own
    /// tolerance.
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    fn source_reach_in(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        working: &Curve,
    ) -> Result<SourceReach> {
        if let Some(reach) = self.source_reach {
            return Ok(reach);
        }
        let (Some(s1), Some(s2)) = (self.surface1, self.surface2) else {
            return Ok(SourceReach::Own);
        };
        let (Some(s1), Some(s2)) = (geometry.surface(s1), geometry.surface(s2)) else {
            return Ok(SourceReach::Unbounded);
        };
        let tolerance = xsect_tol3d(k, src_zone_tol_3d_of(k, Some(self)));
        let reach = intersection_reach(k, working, &self.interval(), s1, s2, tolerance)?;
        Ok(reach.map_or(SourceReach::Unbounded, SourceReach::Across))
    }

    /// Crossing reach of the curve's two intersecting surfaces localized to the ball about
    /// `point` ([`crate::surface::normal_cone::intersection_reach_at_point`]) when the
    /// whole-curve reach ([`Self::source_reach_in`]) is wider than the local crossing reach
    /// beyond [`crate::surface::normal_cone::FINE`]'s piece-cone slack. Keeping a whole-curve
    /// bound that is already within that discretization slack of the local reach keeps
    /// pole/seam vertex contacts consistent with seam edge intersections (`edge_solutions`);
    /// localizing when the curve bends toward tangency elsewhere (e.g. a Viviani equator)
    /// recovers the tight local reach at the pole.
    ///
    /// # Errors
    ///
    /// Those of [`Self::source_reach_in`].
    fn source_reach_at_point(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        working: &Curve,
        point: Point3,
    ) -> Result<SourceReach> {
        let curve_reach = self.source_reach_in(k, geometry, working)?;
        if matches!(curve_reach, SourceReach::Boundary | SourceReach::Own) {
            return Ok(curve_reach);
        }
        let surface_of = |h: O| -> Option<&Surface> {
            geometry.surface(h).or_else(|| {
                let (b, EntityRef::Face(f)) = geometry.topology_entity(h)? else {
                    return None;
                };
                b.face(f).ok()?.surface.as_ref()
            })
        };
        let pair = self
            .surface1
            .zip(self.surface2)
            .or_else(|| self.face.zip(self.tangency_partner));
        if let Some((h1, h2)) = pair {
            if let (Some(s1), Some(s2)) = (surface_of(h1), surface_of(h2)) {
                let tolerance = xsect_tol3d(k, src_zone_tol_3d_of(k, Some(self)));
                if let Some(local) = crate::surface::normal_cone::intersection_reach_at_point(
                    s1, s2, point, tolerance,
                ) {
                    let slack = 1.0 + 2.0 * crate::surface::normal_cone::FINE;
                    if let SourceReach::Across(whole) = curve_reach {
                        if whole <= local * slack {
                            return Ok(curve_reach);
                        }
                    }
                    return Ok(SourceReach::Across(local));
                }
            }
        }
        Ok(curve_reach)
    }
}
