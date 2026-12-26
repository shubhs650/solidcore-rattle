// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p4::*;

#[cfg(doc)]
use crate::curve::curve::p2::FindCurveDistanceExtrema;
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::unitize_tangent;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p3::charge_query_work;
use crate::curve::ellipse::Ellipse;
use crate::curve::line::Line;
use crate::error::curve::{CurveFailure, FunctionGap, PropertyOption};
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::{labels, AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue};
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::PolarBox;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, is_zero, tol3d};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, max4, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, UNDEF_DOUBLE};
use crate::surface::plane::Plane;
use crate::surface::surface::Surface;

// ---- chaining ---------------------------------------------------------------------------

/// Result of [`fix_chain_curves_list`].
#[derive(Debug, Clone)]
pub struct ChainedCurves {
    /// The curves in chain order, each oriented head to tail (`r3DCurves` on output).
    pub curves: Vec<Curve>,
    /// Index into [`ChainedCurves::curves`] of each chain's first curve
    /// (`rChainStart`; its length is the number of chains, the return value).
    pub chain_starts: Vec<usize>,
    /// The input index of every output curve.
    pub origin: Vec<usize>,
    /// Duplicates deleted (not reported upstream).
    pub deleted: usize,
}

// ---- analytic intersections ---------------------------------------------------------------

/// An operand of [`analytic_curve_intersect`]: a curve or an ellipse (`SmEllipse`
/// is not a [`CurveKind`] yet).
#[derive(Debug, Clone, Copy)]
pub enum AnalyticOperand<'a> {
    /// A curve (only its [`Line`] kind is analytic here).
    Curve(&'a Curve),
    /// An ellipse or circle.
    Ellipse(&'a Ellipse),
}

impl<'a> AnalyticOperand<'a> {
    /// `SM_CAST_NONNULL_PTR(SmLine, p)`.
    pub fn line(self) -> Option<&'a Line> {
        match self {
            Self::Curve(c) => match c.kind() {
                CurveKind::Line(l) => Some(l),
                _ => None,
            },
            Self::Ellipse(_) => None,
        }
    }

    /// `SM_CAST_NONNULL_PTR(SmEllipse, p)`.
    pub const fn ellipse(self) -> Option<&'a Ellipse> {
        match self {
            Self::Ellipse(e) => Some(e),
            Self::Curve(c) => match c.kind() {
                CurveKind::Ellipse(e) => Some(e),
                _ => None,
            },
        }
    }
}

impl Curve {

    /// `SmCurve::AssertValid` ([`assert_valid_base`] with this curve's owner,
    /// dimension and class).
    ///
    /// # Errors
    ///
    /// Those of [`assert_valid_base`].
    pub fn assert_valid(
        &self,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
    ) -> Result<bool> {
        assert_valid_base(
            self.owner(),
            self.dim(),
            self.class_string(),
            list,
            level_given,
            key,
        )
    }
}
