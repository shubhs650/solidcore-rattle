// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p2::*;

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
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p2::CONE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::Volume;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

use super::p1::gen_base;
use super::p1::gen_with_out_of_bounds;
use super::p1::CurveOrientType;
use super::p1::SurfOfExtrusion;

// ---- outputs ---------------------------------------------------------------------------

/// The outputs of the special-case intersections (`IntersectWithPlane`,
/// `IntersectWithCylinder`, `IntersectWithSurfOfExtrusion`, and
/// `GlobalSurfaceIntersect` when a special case answers): one entry per curve in each
/// array.
#[derive(Debug, Clone, Default)]
pub struct ExtrusionIntersection {
    /// `rbNeedsMoreIntersections`: the special case could not answer, use the general
    /// surface/surface intersection (always `false` from `GlobalSurfaceIntersect`).
    pub needs_more_intersections: bool,
    /// `pOpt3DCurves`: the intersection curves.
    pub curves_3d: Vec<Curve>,
    /// `pOptSurface1UVCurves`: their UV curves on this surface (`NULL` upstream).
    pub surface1_uv_curves: Vec<Option<Curve>>,
    /// `pOptSurface2UVCurves`: their UV curves on the other surface (`NULL` upstream).
    pub surface2_uv_curves: Vec<Option<Curve>>,
    /// `pOptCurveTypes`: the kind of each intersection.
    pub curve_types: Vec<TsectCurveType>,
    /// `pOptDeviations`: distance bounds from the surfaces. Coincident patch
    /// boundaries carry their certified control-net bound.
    pub deviations: Vec<f64>,
}

impl ExtrusionIntersection {
    /// The "needs the general intersection" answer with empty outputs.
    pub fn needs_more() -> Self {
        Self {
            needs_more_intersections: true,
            ..Self::default()
        }
    }

    /// Adds the `NULL` UV curves and zero deviations of every curve (the closing
    /// loop of `IntersectWithCylinder` and `IntersectWithSurfOfExtrusion`).
    pub fn finish_null_outputs(&mut self) {
        for _ in 0..self.curves_3d.len() {
            self.surface1_uv_curves.push(None);
            self.surface2_uv_curves.push(None);
            self.deviations.push(0.0);
        }
    }
}

/// The other surface of [`SurfOfExtrusion::global_surface_intersect`] (upstream's
/// `const SmSurface&`, dispatched on its type).
#[derive(Debug, Clone, Copy)]
pub enum IntersectTarget<'a> {
    /// An `SmPlane`.
    Plane(&'a Plane),
    /// An `SmCone` or `SmCylinder` (only the `SmCone_TYPE` is a special case).
    Cone(&'a Cone),
    /// An `SmSurfOfExtrusion`.
    SurfOfExtrusion(&'a SurfOfExtrusion),
    /// A surface of a ported [`SurfaceKind`].
    Surface(&'a Surface),
}

/// The geometry behind [`ClassifyHandle`]s.
pub struct ClassifyGeometry<'a> {
    pub curve: &'a Curve,
    pub surface: &'a Surface,
}

impl ClassGeometry<ClassifyHandle> for ClassifyGeometry<'_> {
    fn curve(&self, o: ClassifyHandle) -> Option<&Curve> {
        (o == ClassifyHandle::Curve).then_some(self.curve)
    }

    fn surface(&self, o: ClassifyHandle) -> Option<&Surface> {
        (o == ClassifyHandle::Surface).then_some(self.surface)
    }

    fn volume(&self, _: ClassifyHandle) -> Option<&Volume> {
        None
    }

    fn point(&self, _: ClassifyHandle) -> Option<Point3> {
        None
    }
}

impl From<ExtrusionIntersection> for SurfaceIntersection {
    fn from(x: ExtrusionIntersection) -> Self {
        Self {
            curves_3d: x.curves_3d,
            surface1_uv_curves: x.surface1_uv_curves,
            surface2_uv_curves: x.surface2_uv_curves,
            curve_types: x.curve_types,
            deviations: x.deviations,
        }
    }
}

impl SurfOfExtrusion {
    /// The generator (`m_pGenCurve`).
    pub fn gen_or_null(&self, op: &'static str) -> Result<&Curve> {
        self.gen_curve
            .as_ref()
            .ok_or_else(|| SolidError::surface(op, SurfaceFailure::SurfaceWithoutGenerator))
    }
}
