// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::composite_curve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::composite_curve::p2::*;
pub(crate) use ::solidcore_geometry6::curve::composite_curve::p2::*;
use crate::methods::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::{Curve, CurveKind, CurvePropertyType};
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve_cache::CurveCache;
use crate::curve::offset_curve::OffsetCurve;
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
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};
use crate::topology::geometry_write::write_curve_at;

use super::p1::convert_to_bspline_curves_indexed;
use super::p1::insert_sorted_breaks;
use super::p1::trim_first_break;
use super::p1::trim_last_break;
use super::p1::CompositeCurve;
use super::p1::CompositeCurveSegment;
use super::p1::OffsetCornerType;
use super::p1::OffsetMapAttribute;
use super::p1::OrigCurveCaches;

// ---- offsetting -----------------------------------------------------------------------

/// A curve of the offsetters with its offset map attribute (`SM_AI_OFFSETMAP`), if
/// any.
#[derive(Debug, Clone)]
pub struct OffsetPiece {
    /// The curve.
    pub curve: Curve,
    /// Its `SmOffsetMapAttribute`.
    pub attribute: Option<OffsetMapAttribute>,
}

impl OffsetPiece {
    /// The piece copied ([`Curve::copy`], the attribute through
    /// [`OffsetMapAttribute::make_copy`]).
    pub fn copy(&self, k: &Kernel) -> Result<Self> {
        Ok(Self {
            curve: self.curve.copy(k)?,
            attribute: self.attribute.as_ref().map(OffsetMapAttribute::make_copy),
        })
    }
}

/// Result of [`CompositeCurve::create_offsets_of_many_curves`].
#[derive(Debug, Clone)]
pub struct TrimmedOffsets {
    /// `rTrimmedOffsets`: the B-spline approximations (`SmBSplineCurve` or an analytic
    /// curve derived from it) with the attributes of the curves they approximate.
    pub offsets: Vec<OffsetPiece>,
    /// `pOptMaxGaps3d`: the approximation error of each.
    pub max_gaps: Vec<f64>,
}
