// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::p2::*;
pub(crate) use ::solidcore_geometry9::surface::surf_of_extrusion::p2::*;
pub(crate) use ::solidcore_geometry10::surface::surf_of_extrusion::p2::*;
use crate::methods::*;

use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind, CurvePropertyType};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{approx_tol3d, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::curve_class::CurveClassification;
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BoundingBoxRequest as CurveBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest as SurfaceBoxRequest, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::surface::cone::Cone;
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::plane::Plane;
use crate::surface::surface::p1::SurfaceIntersectContext;
use crate::surface::surface::p2::{
    base_global_surface_intersect_in, SurfaceIntersection, TsectCurveType, CONE_TYPE,
};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::Volume;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

use super::p1::{
    gen_base, gen_with_out_of_bounds, intersect_generators, CurveOrientType, SurfOfExtrusion,
};
use super::plane_patch::{
    coincident_patch, curve_source_deviation, generator_crosses_plane, generator_in_plane,
    PatchInputs,
};

/// Methods of [`SurfOfExtrusion`] that need more than its own crate has.
pub trait SurfOfExtrusionInIntersect: Sized {
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: IntersectTarget<'_>,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<ExtrusionIntersection>;
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_on_in<O: SolutionObject + Copy + PartialEq>(
        &self,
        k: &Kernel,
        this: &Surface,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        context: Option<SurfaceIntersectContext<'_, O>>,
    ) -> Result<SurfaceIntersection>;
}

impl SurfOfExtrusionInIntersect for SurfOfExtrusion {
    /// The intersection curves of this surface over `uv_domain` with `other` over
    /// `other_uv_domain` (`GlobalSurfaceIntersect`): a plane, an `SmCone_TYPE` cone
    /// and a surface of extrusion first try their special case
    /// ([`Self::intersect_with_plane`], [`Self::intersect_with_cylinder`],
    /// [`Self::intersect_with_surf_of_extrusion`]); when that needs more, and for any
    /// other surface, the general intersection (`SmSurface::GlobalSurfaceIntersect`)
    /// runs.
    ///
    /// # Errors
    ///
    /// Those of the special cases and of the general intersection
    /// (`SmAdvSurfaceIntersector`, on ownerless [`Surface`] stand-ins of both
    /// surfaces), including an unresolved certified plane crossing at zero tolerance.
    #[allow(clippy::too_many_arguments)] // upstream's signature
    fn global_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: IntersectTarget<'_>,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<ExtrusionIntersection> {
        // (the general intersection takes the edge flags and angle tolerance)

        // switch on the other surface's type: a wrapped surface by its kind, as
        // `global_surface_intersect_on_in`
        let target = match other {
            IntersectTarget::Surface(s) => match s.kind_with_nurb(k)? {
                SurfaceKind::Plane(p) => IntersectTarget::Plane(p),
                SurfaceKind::Cone(c) => IntersectTarget::Cone(c.as_ref()),
                SurfaceKind::SurfOfExtrusion(e) => IntersectTarget::SurfOfExtrusion(e.as_ref()),
                _ => other,
            },
            _ => other,
        };
        let special = match target {
            IntersectTarget::Plane(p) => {
                Some(self.intersect_with_plane(k, uv_domain, p, other_uv_domain, approx_tol_3d)?)
            }
            // (an SmCylinder is not SmCone_TYPE: the default branch)
            IntersectTarget::Cone(c) if c.type_code() == CONE_TYPE => {
                Some(self.intersect_with_cylinder(k, c, approx_tol_3d)?)
            }
            IntersectTarget::SurfOfExtrusion(s) => {
                Some(self.intersect_with_surf_of_extrusion(k, s, approx_tol_3d)?)
            }
            _ => None,
        };

        // when bNeedNurbIntersection == TRUE, intersection was too complicated for
        // analytic intersectors
        if let Some(r) = special {
            if !r.needs_more_intersections {
                return Ok(r);
            }
        }
        // SmSurface::GlobalSurfaceIntersect of a free extrusion: the general intersection
        // of ownerless stand-ins of both surfaces (no face reaches them, as upstream for
        // free surfaces); it replaces the special case's curves
        let this = Surface::from(self.clone());
        let stand_in;
        let other = match other {
            IntersectTarget::Surface(s) => s,
            IntersectTarget::Plane(p) => {
                stand_in = Surface::from(p.clone());
                &stand_in
            }
            IntersectTarget::Cone(c) => {
                stand_in = Surface::from(c.clone());
                &stand_in
            }
            IntersectTarget::SurfOfExtrusion(s) => {
                stand_in = Surface::from(s.clone());
                &stand_in
            }
        };
        let r = base_global_surface_intersect_in::<NoObject>(
            k,
            &this,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d.map(|t| approx_tol3d(k, t)),
            ang_tol_rad,
            None,
        )?;
        if r.curves_3d.is_empty() {
            if let IntersectTarget::Plane(p) = target {
                self.check_empty_plane_fallback(k, uv_domain, p, other_uv_domain, approx_tol_3d)?;
            }
        }
        Ok(ExtrusionIntersection {
            needs_more_intersections: false,
            curves_3d: r.curves_3d,
            surface1_uv_curves: r.surface1_uv_curves,
            surface2_uv_curves: r.surface2_uv_curves,
            curve_types: r.curve_types,
            deviations: r.deviations,
        })
    }

    /// [`Self::global_surface_intersect`] of the surface `this` holding this extrusion
    /// with the surface `other` (the `SmSurface` dispatch): the special cases of a
    /// plane (with its face's tolerance), an `SmCone_TYPE` cone and a surface of
    /// extrusion, then, where they need more, the general intersection of `this` and
    /// `other` (which replaces the special case's curves).
    ///
    /// # Errors
    ///
    /// Those of [`Self::global_surface_intersect`].
    #[allow(clippy::too_many_arguments)] // upstream's signature
    fn global_surface_intersect_on_in<O: SolutionObject + Copy + PartialEq>(
        &self,
        k: &Kernel,
        this: &Surface,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        context: Option<SurfaceIntersectContext<'_, O>>,
    ) -> Result<SurfaceIntersection> {
        let special = match other.kind_with_nurb(k)? {
            SurfaceKind::Plane(p) => Some(self.intersect_with_plane_on(
                k,
                this,
                uv_domain,
                p,
                PlaneOwner::of(other)?,
                other_uv_domain,
                approx_tol_3d,
            )?),
            // (an SmCylinder is not SmCone_TYPE: the default branch)
            SurfaceKind::Cone(c) if c.type_code() == CONE_TYPE => {
                Some(self.intersect_with_cylinder(k, c, approx_tol_3d)?)
            }
            SurfaceKind::SurfOfExtrusion(s) => {
                Some(self.intersect_with_surf_of_extrusion(k, s, approx_tol_3d)?)
            }
            _ => None,
        };
        if let Some(r) = special {
            if !r.needs_more_intersections {
                return Ok(SurfaceIntersection::from(r));
            }
        }
        // (SmSurfaceIntersector::DoIntersection resets the output arrays: the special
        // case's curves are dropped; the tolerance is the SmApproxTol3d upstream passes
        // on, already converted)
        let r = base_global_surface_intersect_in(
            k,
            this,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d.map(|t| approx_tol3d(k, t)),
            ang_tol_rad,
            context,
        )?;
        if r.curves_3d.is_empty() {
            if let SurfaceKind::Plane(p) = other.kind_with_nurb(k)? {
                self.check_empty_plane_fallback(k, uv_domain, p, other_uv_domain, approx_tol_3d)?;
            }
        }
        Ok(r)
    }
}
