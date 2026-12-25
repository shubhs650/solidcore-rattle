// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::composite_curve::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::error::curve::CurveFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::attribute::{self, ObjectKey};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{ran_past_branch_limit, SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject, SolutionType};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

use super::p1::insert_sorted_breaks;
use super::p1::trim_first_break;
use super::p1::trim_last_break;
use super::p1::OffsetCornerType;
use super::p1::OffsetMapAttribute;

pub const OP_SEG_READ: &str = "curve::composite_curve::p2::CompositeCurveSegment::read_from_db";
pub const OP_READ: &str = "curve::composite_curve::p2::CompositeCurve::read_from_db";
pub const OP_BOW: &str = "curve::composite_curve::p2::check_bow_ties";
pub const OP_OFFSETS: &str =
    "curve::composite_curve::p2::CompositeCurve::create_offsets_of_many_curves";
pub const OP_TRIM: &str = "curve::composite_curve::p2::CompositeCurve::intersect_and_trim_offsets";
pub const OP_NURB: &str = "curve::composite_curve::p2::CompositeCurve::make_composite_nurb";

/// `SM_UNDEF_ULONG`: the segment count of a composite made for reading.
pub const UNDEF_ULONG: u64 = 123_456_789;

// ---- SmCompositeCurveSegment ----------------------------------------------------------

/// `SmContinuityType` of a stored transition code.
pub fn continuity_from_code(code: u64) -> Option<ContinuityType> {
    use ContinuityType as C;
    Some(match code {
        0 => C::Undefined,
        1 => C::Discontinuous,
        2 => C::C0,
        3 => C::G1,
        4 => C::G1R,
        5 => C::G1G2,
        6 => C::G1G2G3,
        7 => C::C1,
        8 => C::C1G2,
        9 => C::C1G2G3,
        10 => C::C1C2,
        11 => C::C1C2G3,
        12 => C::C1C2C3,
        13 => C::CInfinity,
        _ => return None,
    })
}

impl OffsetMapAttribute {
    /// `MakeCopy`: an equal attribute (the copy constructor).
    #[must_use]
    pub const fn make_copy(&self) -> Self {
        *self
    }
}

// ---- solution handles -----------------------------------------------------------------

/// The handle of a curve named by the offsetters' solutions: its index among the
/// curves of the call, whether it is the cache's analytic replacement, and its
/// natural interval at the time of the call.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PieceHandle(pub usize, pub bool, pub Extent1d);

impl SolutionObject for PieceHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.2)
    }
}

/// The side to offset to, seen from the positive side of the offset plane
/// (`SmOffsetDirectionType`); the discriminant is the upstream value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum OffsetDirection {
    /// `SM_OD_RIGHT_HAND_SIDE`.
    RightHandSide = 0,
    /// `SM_OD_LEFT_HAND_SIDE`.
    LeftHandSide = 1,
    /// `SM_OD_BOTH_SIDES`.
    BothSides = 2,
    /// `SM_OD_UNKNOWN`.
    Unknown = 3,
}

/// The settings of [`CompositeCurve::create_offsets_of_many_curves`] and
/// [`CompositeCurve::create_trimmed_offsets`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OffsetParams {
    /// `dXSectTol3d`: offset end gaps at least this wide are filled with corner
    /// curves; the intersection, classification and short-piece tolerance.
    pub xsect_tol_3d: f64,
    /// `dApproxTol3d`: tolerance of the B-spline approximations of the offsets.
    pub approx_tol_3d: f64,
    /// `crOffsetPlaneNormal`: with the curve direction, defines right and left.
    pub plane_normal: Vec3,
    /// `eOffsetCornerType`: how corner gaps are filled.
    pub corner: OffsetCornerType,
    /// `bTrimResults`: intersect the raw offsets and trim them back (and drop
    /// degenerate raw offsets).
    pub trim_results: bool,
    /// `dOffsetDistance`: a negative distance swaps right and left.
    pub offset_distance: f64,
    /// `bOptMatchParameterization` of the approximations (upstream default `FALSE`).
    pub match_parameterization: bool,
}

/// The offset map attribute of a corner of composite `comp` between its original
/// curves `curve` and `other`.
pub fn corner_attribute(comp: usize, curve: usize, other: usize) -> OffsetMapAttribute {
    OffsetMapAttribute::new(
        attribute::ids::OFFSETMAP,
        true,
        false,
        comp as u64,
        curve as u64,
        other as u64,
        None,
        0.0,
    )
}
