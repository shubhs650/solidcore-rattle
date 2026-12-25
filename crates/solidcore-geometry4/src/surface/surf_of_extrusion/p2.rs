// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::CurvePropertyType;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::is_zero;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BoundingBoxRequest as CurveBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest as SurfaceBoxRequest, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p2::CONE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

use super::p1::CurveOrientType;

pub const OP_PLANE: &str = "surface::surf_of_extrusion::p2::SurfOfExtrusion::intersect_with_plane";
/// The reason of the defect where the plane's line, moved into the output, is not at the index
/// it was moved to: the loop records the index and pushes the line there before its next
/// interval, so the read always finds it.
pub const MOVED_LINE_LOST: &str = "the plane intersection's line is not at the output index it \
                               was moved to, though the loop pushes it there before reading it";
pub const OP_CYL: &str = "surface::surf_of_extrusion::p2::SurfOfExtrusion::intersect_with_cylinder";
pub const OP_EXT: &str =
    "surface::surf_of_extrusion::p2::SurfOfExtrusion::intersect_with_surf_of_extrusion";
pub const OP_GLOBAL: &str = "surface::surf_of_extrusion::p2::SurfOfExtrusion::global_surface_intersect";
pub const OP_IS_NURB: &str =
    "surface::surf_of_extrusion::p2::SurfOfExtrusion::is_nurb_surface_surf_of_extrusion";
pub const OP_TRIM: &str = "surface::surf_of_extrusion::p2::SurfOfExtrusion::trim_with_domain";
pub const OP_READ: &str = "surface::surf_of_extrusion::p2::SurfOfExtrusion::read_from_db";

/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
pub const ANALYTIC_TOL_SCALE: f64 = 100.0;

/// The generator's handle in its plane intersection solutions (upstream's curve
/// pointer): the solver's duplicate test reads its natural interval.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GenHandle {
    pub ivl: Extent1d,
}

impl SolutionObject for GenHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.ivl)
    }
}

/// `TO_EUCLID(from, to)` (`SmNurbsCrv.h`): divides by the weight unless non-rational;
/// a missing `z` becomes `0`.
pub fn to_euclid(p: CPoint) -> Point3 {
    if p.w == NOW {
        let z = if p.z == NOZ { 0.0 } else { p.z };
        Point3::new(p.x, p.y, z)
    } else {
        let z = if p.z == NOZ { 0.0 } else { p.z / p.w };
        Point3::new(p.x / p.w, p.y / p.w, z)
    }
}

/// `COPY_XYZ(from, to)` (`SmNurbsCrv.h`): overwrites the stored `x`, `y`, `z`.
pub fn copy_xyz(from: Point3, to: &mut CPoint) {
    to.x = from.x;
    to.y = from.y;
    to.z = from.z;
}

/// `SM_DEG2RAD`.
pub fn deg2rad(adeg: f64) -> f64 {
    adeg * (PI / 180.0)
}

/// The handles of the classification `IntersectWithPlane` runs on this surface: the
/// plane/plane line and this surface (upstream's pointers), plus the boundary
/// temporaries the classification makes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ClassifyHandle {
    Curve,
    Surface,
    Temporary(usize, ClassObjectKind),
}

impl ClassObject for ClassifyHandle {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Curve => ClassObjectKind::Curve,
            Self::Surface => ClassObjectKind::Surface,
            Self::Temporary(_, kind) => *kind,
        }
    }

    fn temporary(index: usize, kind: ClassObjectKind) -> Option<Self> {
        Some(Self::Temporary(index, kind))
    }
}

/// The `SmCurveOrientType` of a stored code.
pub fn orientation_from_code(code: u64) -> Result<CurveOrientType> {
    Ok(match code {
        0 => CurveOrientType::NotPlanar,
        1 => CurveOrientType::Perpendicular,
        2 => CurveOrientType::Independent,
        3 => CurveOrientType::Coplanar,
        4 => CurveOrientType::Linear,
        5 => CurveOrientType::Undefined,
        _ => {
            return Err(SolidError::invalid_input(
                OP_READ,
                "orientation code outside SmCurveOrientType",
            ))
        }
    })
}
