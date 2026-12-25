// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::chain_seams` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::chain_seams::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::curve::curve::{Curve, CurveKind};
use crate::curve::step_edge::{edge_interval, EdgeVertices};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::kernel::Kernel;
use crate::surface::spline_seam::spline_seam_at;
use crate::surface::step_seam::seam_into_widest_gap;
use crate::surface::step_window::{has_exact_nurb, BoundaryEdge};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::seam_turn::{angle_about, turn_seam, turned_by, widest_gap};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p4 as face4;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId};

#[cfg(test)]
pub mod widest_free_span_middle_tests {

    use super::widest_free_span_middle;

    /// The gaps of #35658 on the domain [0, 10]: an inside gap is found past a wider end gap,
    /// and a chain that touches the seam on one side only leaves the open gap on the other.
    #[test]
    fn an_end_gap_neither_hides_an_inside_gap_nor_is_lost_when_one_side_is_touched() {
        // the chain reaches the seam at 10: the open end gap (0, 4) is the widest
        assert_eq!(
            widest_free_span_middle(vec![(8.0, 10.0), (4.0, 5.0)], 0.0, 10.0),
            Some(2.0)
        );
        // the inside gap (5, 8) wider than the end gap (0, 1)
        assert_eq!(
            widest_free_span_middle(vec![(1.0, 5.0), (8.0, 10.0)], 0.0, 10.0),
            Some(6.5)
        );
        assert_eq!(
            widest_free_span_middle(vec![(4.0, 10.0)], 0.0, 10.0),
            Some(2.0)
        );
        assert_eq!(
            widest_free_span_middle(vec![(0.0, 6.0)], 0.0, 10.0),
            Some(8.0)
        );
    }

    /// Spans that reach both ends leave only their inside gaps; spans that reach neither keep
    /// the seam in the gap across it unless an inside gap is wider than both its parts.
    #[test]
    fn the_gap_across_the_seam_counts_as_one() {
        assert_eq!(
            widest_free_span_middle(vec![(0.0, 2.0), (5.0, 10.0)], 0.0, 10.0),
            Some(3.5)
        );
        assert_eq!(widest_free_span_middle(vec![(0.0, 10.0)], 0.0, 10.0), None);
        // across: 1 + 3 = 4, inside (2, 7) is 5
        assert_eq!(
            widest_free_span_middle(vec![(1.0, 2.0), (7.0, 7.0)], 0.0, 10.0),
            Some(4.5)
        );
        // across: 3 + 3 = 6, inside (4, 7) is 3: the seam stays
        assert_eq!(
            widest_free_span_middle(vec![(3.0, 4.0), (7.0, 7.0)], 0.0, 10.0),
            None
        );
        // overlapping spans leave no gap between them
        assert_eq!(
            widest_free_span_middle(vec![(0.0, 6.0), (5.0, 10.0)], 0.0, 10.0),
            None
        );
        assert_eq!(widest_free_span_middle(Vec::new(), 0.0, 10.0), None);
    }
}
