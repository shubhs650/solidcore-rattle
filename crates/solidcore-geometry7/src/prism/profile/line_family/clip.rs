// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile::line_family::clip` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::prism::profile::line_family::clip::*;

use super::support::{HatchSeg, HatchVec};
use crate::math::Vec2;
use crate::prism::profile::{Region2, Seg2};

use super::budget::{Budget, Limits};
use super::phase::Param;
use super::{Invalid, MAX_LENGTH_MM};

#[derive(Debug)]
pub struct ClippedLine {
    pub spans: Vec<Span>,
    pub ends: Vec<(Bound, Bound)>,
}

impl ClippedLine {
    pub fn spans(&self) -> &[Span] {
        &self.spans
    }

    // Each endpoint visit and the ordering classification consume work. The
    // query's entry charge covers checked access and bounded value validation.
    pub fn span_ends(&self, i: usize, budget: &mut Budget) -> Result<(Bound, Bound)> {
        let &(start, end) = self
            .ends
            .get(i)
            .ok_or(Invalid("invalid clipped span index"))?;
        budget.work(1)?;
        let start = Bound::new(start.lo, start.hi)?;
        budget.work(1)?;
        let end = Bound::new(end.lo, end.hi)?;
        budget.work(1)?;
        if start.hi < end.lo {
            Ok((start, end))
        } else {
            Err(UNCERTAIN)
        }
    }

    /// Conservative cycle-search window from the retained contact enclosures.
    /// Rounded output endpoints must not determine which cycles are visited.
    pub fn span_window(&self, i: usize, budget: &mut Budget) -> Result<(f64, f64)> {
        budget.work(1)?;
        let (start, end) = self.span_ends(i, budget)?;
        Ok((start.lo, end.hi))
    }

    /// Clip an exact positive dash using enclosure dominance, retaining the
    /// selected endpoints' bounds until positive length has been certified.
    pub fn dash_in_span(
        &self,
        i: usize,
        a: Param,
        b: Param,
        budget: &mut Budget,
    ) -> Result<Option<Span>> {
        budget.work(1)?;
        let a_bound = Bound::parameter(a)?;
        let b_bound = Bound::parameter(b)?;
        budget.work(1)?;
        if a_bound.hi >= b_bound.lo {
            return Err(UNCERTAIN);
        }
        let (start, end) = self.span_ends(i, budget)?;
        budget.work(1)?;
        if b_bound.hi <= start.lo {
            return Ok(None);
        }
        budget.work(1)?;
        if a_bound.lo >= end.hi {
            return Ok(None);
        }
        let span = self
            .spans
            .get(i)
            .ok_or(Invalid("invalid clipped span index"))?;
        // Keep the existing geometric output value beside its actual bound;
        // never promote that rounded value to a singleton certificate.
        budget.work(1)?;
        let (left, output_start) = if a_bound.hi <= start.lo {
            (start, span.start)
        } else {
            budget.work(1)?;
            if a_bound.lo >= start.hi {
                (a_bound, a.nearest())
            } else {
                return Err(UNCERTAIN);
            }
        };
        budget.work(1)?;
        let (right, output_end) = if end.hi <= b_bound.lo {
            (end, span.end)
        } else {
            budget.work(1)?;
            if b_bound.hi <= end.lo {
                (b_bound, b.nearest())
            } else {
                return Err(UNCERTAIN);
            }
        };
        budget.work(1)?;
        if left.hi >= right.lo {
            budget.work(1)?;
            if left.lo == left.hi && right.lo == right.hi && left.lo == right.lo {
                return Ok(None);
            }
            return Err(UNCERTAIN);
        }
        budget.work(1)?;
        if !output_start.is_finite() || !output_end.is_finite() || output_start >= output_end {
            return Err(UNCERTAIN);
        }
        Ok(Some(Span {
            start: output_start,
            end: output_end,
        }))
    }

    /// Boundary contacts are excluded, including a zero-parity reflex vertex.
    /// A parameter inside an uncertain contact enclosure is refused, not guessed.
    #[cfg(feature = "test-support")]
    pub fn contains_strict(&self, t: f64, budget: &mut Budget) -> Result<bool> {
        // A query costs work even when there are no spans or its input is invalid.
        budget.work(1)?;
        if !t.is_finite() {
            return Err(UNCERTAIN);
        }
        for &(start, end) in &self.ends {
            budget.work(1)?;
            if t > start.hi && t < end.lo {
                return Ok(true);
            }
            for contact in [start, end] {
                if t >= contact.lo && t <= contact.hi {
                    if contact.lo == contact.hi {
                        return Ok(false);
                    }
                    return Err(UNCERTAIN);
                }
            }
        }
        Ok(false)
    }
}
