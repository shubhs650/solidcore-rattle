// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::analysis` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry3::nurbs::b_spline_curve::analysis::*;

use std::collections::{HashMap, VecDeque};
use std::sync::Arc;

use crate::geom::solution_array::SolutionEnd;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn the_memo_keeps_the_newest() {
        let mut memo = AnalysisMemo::default();
        for i in 0..(MEMO_CAPACITY as u64 + 2) {
            memo.insert(vec![i], (true, Vec::new()));
        }
        assert!(memo.get(&[0]).is_none() && memo.get(&[1]).is_none());
        assert!(memo.get(&[2]).is_some());
        assert_eq!(memo.results.len(), MEMO_CAPACITY);
    }
}
