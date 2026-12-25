// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::forms_view_queries::native_face` has in this crate, besides all that the crates below have under this name.

use super::Projection as Proj;
use crate::eval::ray_tensor::{zip, Interval};
use crate::math::Vec3;
use crate::nurbs::math::CPoint as HPoint;
pub mod enclosure;
pub mod screen;
pub mod trim;
use screen::region_contains_box;
pub use screen::{
    contains, project_hull, segment_touches_box, visibility_outside, Region, RegionBoundary,
};
pub use trim::{restrict_trim, TrimEndpoint, TrimPiece};
/// Why a native face selection could not be decided.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum QueryError {
    /// The caller stopped this selection.
    Cancelled,
    /// A required operation exceeds the remaining selection budget.
    Budget,
    /// A surface, projection or trim did not qualify for an exact decision.
    Geometry(String),
    /// Building the native surface evaluator failed.
    Surface( crate::eval::EvalError),
    /// The display visibility query could not certify a witness or hull.
    Callback(String),
    /// An interval restriction failed during trim subdivision.
    Subdivision( crate::eval::ray_tensor::ProofError),
    /// The kernel's rational trim parity proof failed.
    TrimProof( crate::eval::ray_spline::SplineError),
}

impl ::std::fmt::Display for QueryError {
    fn fmt(&self, __f: &mut ::std::fmt::Formatter<'_>) -> ::std::fmt::Result {
        match self {
            QueryError::Cancelled => __f.write_str("Form selection cancelled"),
            QueryError::Budget => __f.write_str("Form face selection exceeded its work budget"),
            QueryError::Geometry(__0) => write!(__f, "{__0}"),
            QueryError::Surface(__0) => write!(__f, "Form surface evaluation failed: {__0}"),
            QueryError::Callback(__0) => write!(__f, "{__0}"),
            QueryError::Subdivision(__0) => write!(__f, "Form trim clearance subdivision failed: {__0}"),
            QueryError::TrimProof(__0) => write!(__f, "Form trim parity could not be certified: {__0}"),
        }
    }
}

impl ::std::error::Error for QueryError {
    fn source(&self) -> Option<&(dyn ::std::error::Error + 'static)> {
        match self {
            QueryError::Cancelled => None,
            QueryError::Budget => None,
            QueryError::Geometry(..) => None,
            QueryError::Surface(__0) => Some(__0),
            QueryError::Callback(..) => None,
            QueryError::Subdivision(__0) => Some(__0),
            QueryError::TrimProof(__0) => Some(__0),
        }
    }
}

impl ::std::convert::From<crate::eval::EvalError> for QueryError {
    fn from(__source: crate::eval::EvalError) -> QueryError {
        QueryError::Surface(__source)
    }
}
impl From<crate::eval::form_guide_curves::RestrictionError<String>> for QueryError {
    fn from(error: crate::eval::form_guide_curves::RestrictionError<String>) -> Self {
        use crate::eval::form_guide_curves::RestrictionError;
        match error {
            RestrictionError::Budget => Self::Budget,
            RestrictionError::Geometry(message) => Self::Geometry(message),
        }
    }
}
impl From<&str> for QueryError {
    fn from(message: &str) -> Self {
        Self::Geometry(message.into())
    }
}
impl From<String> for QueryError {
    fn from(message: String) -> Self {
        Self::Geometry(message)
    }
}
pub type Result<T> = std::result::Result<T, QueryError>;
pub const MAX_CONTROLS: usize = 16_384;
pub const MAX_DEGREE: usize = 32;
pub fn spend(remaining: &mut usize, work: usize) -> Result<()> {
    *remaining = remaining.checked_sub(work).ok_or(QueryError::Budget)?;
    Ok(())
}
pub fn disjoint(a: [f64; 4], b: [f64; 4]) -> bool {
    a[2] < b[0] || a[3] < b[1] || a[0] > b[2] || a[1] > b[3]
}
