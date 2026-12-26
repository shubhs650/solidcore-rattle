// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p7::*;

use std::borrow::Cow;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_box, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::{span, Nurbs};
use crate::curve::native_affine::exact_four_products_zero;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::expansion;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::eff_zero_ang_rad;
use crate::geom::tol::scaled_zero;
use crate::geom::tol::ScaledZero;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::intersect::point_class::Precedence;
use crate::math::{max2, min2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p1 as qf1;
use crate::query::face::p2 as qf2;
use crate::topology::edge;
use crate::topology::vertex;
use crate::topology::EdgeId;
use crate::topology::FaceId;
use crate::topology::VertexId;

use super::p1::missing_defect;
use super::p1::IntervalPosition;
use super::p1::TouchData;
use super::p1::PC_NO_OBJECT;

/// Not upstream (#27212): the stretches of curves proved to run along seam edges
/// ([`Curve::proved_near`]) during one `CleanupAndValidate`, which asks the same question
/// of a growing interval, and the stretches whose proof failed.
///
/// `CleanupAndValidate` removes one interval that passes `AreCoincidentMaybe` per pass and
/// starts again from the first interval. Where an intersection curve runs a hair beside a
/// seam (a torus cut by a plane 1e-5 beside its axis, beside two of its meridians), each
/// removal joins the next interval to the first, and the seam test of
/// `AreCoincidentMaybe` (#3339) proved the first interval, now longer, from its start
/// again. The proof bisects the curve into pieces until each lies within the tolerance,
/// and a curve 1e-5 from a seam at a tolerance of 2e-5 needs many: the passes cost the
/// square of the number of intervals, and a run longer than the proof's piece limit
/// (`MAX_PIECES`) failed after the limit on every pass, so the cut's time grew with the
/// torus's size.
///
/// Every point of a stretch proved within the tolerance of the edge's curve stays so, so
/// a run is proved by its parts that no stretch recorded for the same curve, edge and
/// tolerance covers: only those gaps are proved, each recorded as soon as it is, merged
/// with the stretches it meets (the stretches of a run are kept apart). A run no stretch
/// meets is proved whole, as before. A gap whose proof failed is recorded too, and a later
/// run whose gaps hold it is not proved, without proving again (not proving is always an
/// allowed answer: it proves nothing). A run that is not a finite interval of positive
/// length is proved whole and nothing is recorded.
///
/// A run proved in parts is proved where the whole might have run past the piece limit:
/// such a run is now taken as coincident with the seam in `CleanupAndValidate`, as a
/// shorter one always was. The other callers of `AreCoincidentMaybe` keep no record and
/// prove each run whole, so for a run that long they can still find it not proved.
#[derive(Debug)]
pub struct SeamProofs<O> {
    /// The stretches proved, each with what it was proved under.
    pub stretches: Vec<(SeamRun<O>, Extent1d)>,
    /// The stretches whose proof failed, each with what it was asked under.
    pub failed: Vec<(SeamRun<O>, Extent1d)>,
}

impl<O> Default for SeamProofs<O> {
    fn default() -> Self {
        Self {
            stretches: Vec::new(),
            failed: Vec::new(),
        }
    }
}

impl<O: ClassObject + 'static> SeamProofs<O> {

    /// The parts of `[a, b]` (finite, `a < b`) that no stretch recorded for `run` covers,
    /// in order.
    pub fn gaps(&self, run: SeamRun<O>, a: f64, b: f64) -> Vec<Extent1d> {
        // the run's stretches, in order (kept apart: none meets another)
        let mut held: Vec<(f64, f64)> = self
            .stretches
            .iter()
            .filter(|(seen, _)| *seen == run)
            .map(|(_, held)| (held.min(), held.max()))
            .collect();
        held.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut gaps = Vec::new();
        let mut from = a;
        for (c, d) in held {
            if d < from {
                continue;
            }
            if c > b {
                break;
            }
            if c > from {
                gaps.push(Extent1d::from_min_max(from, c));
            }
            from = max2(from, d);
        }
        if from < b {
            gaps.push(Extent1d::from_min_max(from, b));
        }
        gaps
    }

    /// Records `[lo, hi]` (finite, proved) for `run`, merged with the stretches it meets.
    pub fn record(&mut self, run: SeamRun<O>, lo: f64, hi: f64) {
        let (mut from, mut to) = (lo, hi);
        self.stretches.retain(|(seen, held)| {
            let meets = *seen == run && held.max() >= lo && held.min() <= hi;
            if meets {
                from = min2(from, held.min());
                to = max2(to, held.max());
            }
            !meets
        });
        self.stretches.push((run, Extent1d::from_min_max(from, to)));
    }
}
