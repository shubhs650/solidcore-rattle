// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::ellipse::p1` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use core::ops::Div;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::CIRCLE_TYPE;
use crate::error::curve::{CurveFailure, JoinCheck};
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::assert_array::labels::{
    self, EDGEUSE_TYPE, EDGE_TYPE, POLAR_CONVERSION_TYPE, SURF_OF_EXTRUSION_TYPE,
    SURF_OF_REVOLUTION_TYPE,
};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::geom_utility::p1::circle_from_3_points;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::polynomial::solve_quadratic;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject};
use crate::geom::tol::{are_same, are_same_to_tol, is_zero_to_tol, tol3d};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{max2, min3, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, HALF_PI, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p2::ArcData;
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::crv_basic::ConicType;
use crate::nurbs::crv_common::{elliptical_arc_tol_with_work, EllipseArc, DEFAULT_ANGLE_TOL};
use crate::nurbs::index::at;
use crate::nurbs::math::gamma;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

use super::p2::EllipseOptions;

/// Not upstream (#17062): a STEP end converted by `Ellipse::step_to_nurbs_keeping_turns`,
/// with the magnitudes its conversion's rounded additions and subtractions work at.
pub struct ConvertedEnd {
    /// The NURBS parameter.
    pub t: f64,
    /// `Θ`: the largest angle (degrees) the conversion adds or subtracts.
    pub angle_scale: f64,
    /// `P`: the largest NURBS parameter the conversion adds or subtracts.
    pub param_scale: f64,
}

pub const OP_ADJUST: &str = "curve::ellipse::p1::Ellipse::adjust_step_interval";
pub const OP_MAKE_NURB: &str = "curve::ellipse::p1::Ellipse::make_nurb";
pub const OP_TO_2D: &str = "curve::ellipse::p1::Ellipse::convert_to_2d";
pub const OP_TO_POLAR: &str = "curve::ellipse::p1::PolarConversion::convert_to_polar_parameter";
pub const OP_IS_CURRENT: &str = "curve::ellipse::p1::PolarConversion::is_current";
pub const OP_ASSERT: &str = "curve::ellipse::p1::Ellipse::assert_valid";
pub const OP_READ_POLAR: &str = "curve::ellipse::p1::PolarConversion::read_from_db";
pub const OP_CANONICAL: &str = "curve::ellipse::p1::Ellipse::create_canonical";
pub const OP_CIRCLE_CANONICAL: &str = "curve::ellipse::p1::Ellipse::create_canonical_circle";
pub const OP_JOIN: &str = "curve::ellipse::p1::Ellipse::join_with";
pub const OP_OFFSET: &str = "curve::ellipse::p1::Ellipse::create_simple_offset";
pub const OP_IS_NURB_CURVE_CIRCLE: &str = "curve::ellipse::p1::Ellipse::is_nurb_curve_circle";
/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
pub const ANALYTIC_TOL_SCALE: f64 = 100.0;

/// `SmCircle_TYPE` (`CURV_BASE_TYPE + 21`), the class type of a circle.
pub const CIRCLE_CLASS_TYPE: i64 = CIRCLE_TYPE;

/// The handle of the ellipse in its own global solve: a curve with the given natural
/// interval (the solver's duplicate test reads it). The solutions returned name no
/// object.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SelfHandle(pub Extent1d);

impl SolutionObject for SelfHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// The `SM_ASSERT_*_REPORT` macros (`SM_LEVEL_0` tests: the predicate always runs):
/// `true` when `passed`; otherwise, with a list, a report for test `test_index` of
/// the label table `(class.0, list_index)` about `key` (whose dynamic class string is
/// `class.1`), unless an equal one is there.
pub fn report(
    list: &mut Option<&mut AssertArray>,
    key: ObjectKey,
    class: (i64, &'static str),
    list_index: u64,
    test_index: u64,
    passed: bool,
    tol: f64,
    val: f64,
) -> Result<bool> {
    if passed {
        if let Some(l) = list.as_deref_mut() {
            l.set_last_add(false);
        }
        return Ok(true);
    }
    if let Some(l) = list.as_deref_mut() {
        let r = AssertReport::new(ReportSpec {
            reporter: Some(key),
            test_index,
            test_class: class.0,
            owner: Some(key),
            owner_type: class.0,
            owner_type_string: Some(class.1),
            other: None,
            other_type: 0,
            other_type_string: Some("NULL"),
            tol3d: tol3d(tol),
            value: val,
            list_index,
            message: None,
        })?;
        l.add_unique_delete_duplicate(r);
    }
    Ok(false)
}

pub const POLAR_CLASS: (i64, &str) = (POLAR_CONVERSION_TYPE, "SmPolarConversion");

/// `is >> value` of a double: stores the extracted value unless the stream's
/// sentry fails.
pub fn extract(s: &mut InputStream, slot: &mut f64) {
    if let Some(v) = s.extract_double() {
        *slot = v;
    }
}

/// An empty NURB from NLib (upstream reads its first control point regardless).
pub const fn empty_nurb() -> SolidError {
    SolidError::InvalidInput {
        operation: OP_MAKE_NURB,
        reason: "NLib returned a curve without control points",
    }
}
