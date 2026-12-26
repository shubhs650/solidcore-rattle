// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::face::p3::*;

use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::check_memo;
use crate::geom::content::{ContentId, Digest};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, MAX_TREES};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::intersect::curve_class::p1::SourceReach;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::mass::loop_area::LoopAreaSign;
use crate::mass::loop_moments::pieces_length;
use crate::mass::loop_moments::sign_cuts;
use crate::mass::loop_moments::CoordinatePlane;
use crate::mass::loop_moments::LoopPiece;
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p2 as qf2;
use crate::surface::surface::p2::{smos_max, TsectCurveType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::topology as topo;
use crate::topology::vertex;
use crate::topology::vertexuse as vu1;
use crate::topology::BrepId;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::LoopId;
use crate::topology::LoopuseId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;
use std::collections::BTreeMap;

const OP: &str = "topology::face::p3";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

// ---- loop orientation ---------------------------------------------------------------------

/// `sm_lLoopOrientationSampleLimit`: the sample budget of the 3D walk of
/// [`compute_loop_orientation`], shared by all its angular passes.
pub const LOOP_ORIENTATION_SAMPLE_LIMIT: usize = 65536;

/// `smos_Min(a, b)`: `a < b ? a : b`.
pub fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `SmLoopOrientationSample`: the raw drop stays in the surface domain; the shifted UV
/// follows the loop continuously across periodic boundaries.
#[derive(Debug, Clone, Copy)]
pub struct LoopOrientationSample {
    pub param: f64,
    pub raw_uv: Point2,
    pub uv: Point2,
    pub shift: Vec2,
}

impl Default for LoopOrientationSample {
    fn default() -> Self {
        // `SmPoint2d` / `SmVector2d` default-construct to `SM_UNDEF_DOUBLE`
        Self {
            param: 0.0,
            raw_uv: Point2::UNDEF,
            uv: Point2::UNDEF,
            shift: Vec2::UNDEF,
        }
    }
}

/// Upstream's `SmOrientType` code of `o`, as the check memo keeps it.
pub const fn orient_code(o: OrientType) -> u8 {
    match o {
        OrientType::Unknown => 0,
        OrientType::Same => 1,
        OrientType::Opposite => 2,
    }
}

/// The orientation of upstream's `SmOrientType` code `code` ([`orient_code`]).
pub const fn orient_of_code(code: u8) -> OrientType {
    match code {
        1 => OrientType::Same,
        2 => OrientType::Opposite,
        _ => OrientType::Unknown,
    }
}

// ---- UV trim curves -----------------------------------------------------------------------

/// The gap statistics of [`create_uv_trim_curves`].
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct UvTrimCurveGaps {
    /// `rdMeanCurveSurfaceGap`: average new UV trim curve/surface distance.
    pub mean_curve_surface_gap: f64,
    /// `rdMaxCurveSurfaceGap`: largest UV trim curve/surface distance.
    pub max_curve_surface_gap: f64,
    /// `rdMean3DVertexGap`: average vertex/edge use start distance.
    pub mean_3d_vertex_gap: f64,
    /// `rdMax3DVertexGap`: largest vertex/edge use start distance.
    pub max_3d_vertex_gap: f64,
    /// `rdMeanPSCurveCurveGap`: average UV gap between an edge use and its clockwise
    /// neighbour.
    pub mean_ps_curve_curve_gap: f64,
    /// `rdMaxPSCurveCurveGap`: largest such UV gap.
    pub max_ps_curve_curve_gap: f64,
}

/// The face and surface values `CreateUVTrimCurves` reads before it clears the surface
/// owner.
pub struct PreRescue {
    pub uv_domain: Extent2d,
    pub srf_poles: u32,
    pub srf_uv_domain: Extent2d,
}
