// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p3::construct` has in this crate, besides all that the crates below have under this name.


use super::geometry::prepare_curve_sweep;
use super::geometry::GeometryHandle;
use super::geometry::PreparedCurveSweep;
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::composite_curve::CompositeCurve;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::Curve;
use crate::error::primitive::PrimitiveFailure;
use crate::error::sweep::SweepFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::Point2;
use crate::math::{Point3, Vec3, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::SkinnedSurfaceOptions;
use crate::nurbs::knots::Side;
use crate::offset::construction::sheets::{certify_regular, Regularity};
use crate::primitive::primitive_creation::SweepOptions;
use crate::surface::procedural_sweep::ProceduralSweep;
use crate::surface::surface::assert_valid::{
    fails_net_fold_test, grid_has_non_monotonic_points_to_rounding,
};
use crate::surface::surface::{
    p2::{BlendEndType, CurvatureType, DerivSurfDefinition},
    Surface,
};
use crate::sweep::skin_ends::{
    end_tangents_of, leave_regular, leaves_of, open_end_tangents, skinned_surface_leaving,
    skinned_surface_with_chord_ends, skinned_surface_with_end_tangents, SkinEnd, SkinStarts,
};
use crate::sweep::topology_sweep::access::{FaceRef, RegionRef};
use crate::topology::{Brep, BrepId, EdgeuseId, FaceId};

use super::skin_sources::{layer_sources, LoopSpans, NotTraced, Segment, SkinSources, SkinTrace};

pub const OP: &str = "primitive::primitive_creation::p3";
