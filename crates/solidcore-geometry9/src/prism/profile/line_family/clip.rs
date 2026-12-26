// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile::line_family::clip` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::prism::profile::line_family::clip::*;
pub(crate) use ::solidcore_geometry7::prism::profile::line_family::clip::*;

use super::support::{HatchSeg, HatchVec};
use crate::math::Vec2;
use crate::prism::profile::{Region2, Seg2};

use super::budget::{Budget, Limits};
use super::phase::Param;
use super::{Invalid, MAX_LENGTH_MM};

/// Methods of [`ClippedLine`] that need more than its own crate has.
pub trait ClippedLineInGeometry9: Sized {
    fn dot_in_span(&self, i: usize, t: Param, budget: &mut Budget) -> Result<Option<f64>>;
}

impl ClippedLineInGeometry9 for ClippedLine {
    /// Only a certified strict interior owns a dot. Distinct zero tokens still
    /// produce distinct marks; querying another span cannot own this token too.
    fn dot_in_span(&self, i: usize, t: Param, budget: &mut Budget) -> Result<Option<f64>> {
        budget.work(1)?;
        let t_bound = Bound::parameter(t)?;
        let (start, end) = self.span_ends(i, budget)?;
        budget.work(1)?;
        let after_start = t_bound.lo > start.hi;
        budget.work(1)?;
        let before_end = t_bound.hi < end.lo;
        if after_start && before_end {
            return Ok(Some(t.nearest()));
        }
        budget.work(1)?;
        let before_start = t_bound.hi <= start.lo;
        budget.work(1)?;
        let after_end = t_bound.lo >= end.hi;
        if before_start || after_end {
            Ok(None)
        } else {
            Err(UNCERTAIN)
        }
    }
}
