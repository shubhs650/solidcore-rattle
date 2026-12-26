// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::composite_curve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::composite_curve::p2::*;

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

use super::p1::insert_sorted_breaks;
use super::p1::trim_first_break;
use super::p1::trim_last_break;
use super::p1::CompositeCurve;
use super::p1::CompositeCurveSegment;
use super::p1::OffsetCornerType;
use super::p1::OffsetMapAttribute;
use super::p1::OrigCurveCaches;

impl CompositeCurveSegment {
    /// `SmCompositeCurveSegment(pParentCurve, bSameSense, dGapStart, dGapEnd)`: a
    /// segment of `curve` with transition `SM_CT_C0`, not owning its curve.
    #[must_use]
    pub const fn new(curve: Curve, same_sense: bool, gap_start: f64, gap_end: f64) -> Self {
        Self {
            transition: ContinuityType::C0,
            same_sense,
            curve,
            gap_start,
            gap_end,
            owns_curve: false,
        }
    }

    /// `SmCompositeCurveSegment::WriteToDB`, the record
    /// [`CompositeCurveSegment::read_from_db`] reads: transition, sense, gaps, the
    /// has-curve flag (always set: a segment holds its curve), then the curve's type
    /// header and record, as a curve nested `depth` levels deep.
    ///
    /// # Errors
    ///
    /// Those of [`write_curve_at`] for the curve.
    pub fn write_to_db(&self, db: &mut DatabaseWriter, version: u64, depth: usize) -> Result<()> {
        let ascii = db.file_type() == FileType::Ascii;
        let transition = self.transition as u64;
        let same_sense = i32::from(self.same_sense);
        let has_curve: i32 = 1;
        if ascii {
            db.out_u64(transition);
            db.out_str(" SmCompositeCurveSegment Continuity Transition Type \n");
            db.out_i64(same_sense.into());
            db.out_str(" SmCompositeCurveSegment Same Sense \n");
            db.out_f64(self.gap_start);
            db.out_str(" SmCompositeCurveSegment Gap Start \n");
            db.out_f64(self.gap_end);
            db.out_str(" SmCompositeCurveSegment Gap End \n");
            db.out_i64(has_curve.into());
            db.out_str(" SmCompositeCurveSegment bHasCurve \n");
        } else {
            db.write_long(transition as i64);
            db.write_boolean(same_sense);
            db.write_double(self.gap_start);
            db.write_double(self.gap_end);
            db.write_boolean(has_curve);
        }

        // has curve
        if ascii {
            db.out_str(" SmCompositeCurve->CurveBeingConverted \n");
        }
        db.write_type(self.curve.type_code(), Some(self.curve.dim()));
        write_curve_at(&self.curve, db, version, depth + 1)
    }
}

/// The cache of offset `index` from `caches` when it was built for `handle` (a
/// cache names its handle in its solutions), else `None` (a stale one is dropped).
pub fn take_cache(
    caches: &mut [Option<(PieceHandle, CurveCache<PieceHandle>)>],
    index: usize,
    handle: Option<PieceHandle>,
) -> Option<CurveCache<PieceHandle>> {
    let slot = 2 * index + handle.map_or(0, |h| usize::from(h.1));
    let (built_for, cache) = caches.get_mut(slot)?.take()?;
    (Some(built_for) == handle).then_some(cache)
}

/// Puts the cache of offset `index`, built for `handle`, back into `caches`.
pub fn put_cache(
    caches: &mut [Option<(PieceHandle, CurveCache<PieceHandle>)>],
    index: usize,
    handle: Option<PieceHandle>,
    cache: Option<CurveCache<PieceHandle>>,
) {
    if let (Some(h), Some(c)) = (handle, cache) {
        let slot = 2 * index + usize::from(h.1);
        if let Some(s) = caches.get_mut(slot) {
            *s = Some((h, c));
        }
    }
}

/// The ends of the original curves meeting at a corner of composite `comp`.
pub struct CornerSite<'a> {
    pub prev: &'a Curve,
    pub prev_ivl: Extent1d,
    pub this: &'a Curve,
    pub this_ivl: Extent1d,
    /// The previous curve's end (the centre of fillet corners).
    pub corner: Point3,
    pub comp: usize,
    pub this_idx: usize,
    pub prev_idx: usize,
}

/// Witness an out-of-range point of a non-rational clamped B-spline before
/// the composite offset algorithm uses its distances. A large control point
/// alone is not sufficient: a spline can stay inside its control hull. The
/// existing point-error certificate bounds a sampled point, and the clamped
/// endpoints are exact. An inconclusive check leaves the old path alone.
pub fn offset_curve_has_outside_point(curve: &Curve) -> bool {
    use crate::limits::MAX_COORDINATE_MAGNITUDE as LIMIT;
    use crate::nurbs::math::{CPoint, NOW, NOZ};
    use crate::nurbs::nurbs_crv::crv_point_error;

    let CurveKind::BSpline(spline) = curve.kind() else {
        return false;
    };
    let Some(nurb) = spline.gw_nurb() else {
        return false;
    };
    let coords = |p: &CPoint| [p.x, p.y, if p.z == NOZ { 0.0 } else { p.z }];
    let outside = |p: &CPoint| {
        coords(p)
            .into_iter()
            .any(|x| x.is_finite() && x.abs() > LIMIT)
    };
    if !nurb.cpts().iter().any(outside)
        || !nurb
            .cpts()
            .iter()
            .all(|p| p.w == NOW && coords(p).into_iter().all(f64::is_finite))
        || nurb.counts_are_valid().is_err()
    {
        return false;
    }
    // This certificate also checks that the knot vector is continuous,
    // finite, non-decreasing and clamped at both ends.
    let Some(error) = crv_point_error(nurb) else {
        return false;
    };
    if nurb.cpts().first().is_some_and(outside) || nurb.cpts().last().is_some_and(outside) {
        return true;
    }
    let (lo, hi) = nurb.param_bounds();
    let mid = 0.5 * lo + 0.5 * hi;
    if !(lo < mid && mid < hi) {
        return false;
    }
    let Ok(point) = spline.evaluate_point(mid) else {
        return false;
    };
    [point.x, point.y, point.z]
        .into_iter()
        .any(|x| x.is_finite() && crate::geom::certified::next_down(x.abs() - error) > LIMIT)
}

impl CompositeCurve {

    /// `SmCompositeCurve::WriteToDB`, the record [`CompositeCurve::read_from_db`]
    /// reads: the segment count and the closed flag, then every segment
    /// ([`CompositeCurveSegment::write_to_db`]), as a curve nested `depth` levels deep.
    ///
    /// # Errors
    ///
    /// Those of the segments' writers (upstream ignores them; see the module docs).
    pub fn write_to_db(&self, db: &mut DatabaseWriter, version: u64, depth: usize) -> Result<()> {
        let num_segments = self.segments.len() as u64;
        let closed = i32::from(self.closed);
        if db.file_type() == FileType::Ascii {
            db.out_u64(num_segments);
            db.out_str(" SmCompositeCurve Segment Count \n");
            db.out_i64(closed.into());
            db.out_str(" SmCompositeCurve Closed Flag \n");
        } else {
            db.write_long(num_segments as i64);
            db.write_boolean(closed);
        }

        // for every CompositeCurveSegment
        for s in &self.segments {
            s.write_to_db(db, version, depth)?;
        }

        // all done
        Ok(())
    }

    /// `MakeCompositeNurb`: one B-spline joining the segments in order with their
    /// senses ([`BSplineCurve::create_by_joining`]); B-spline segments are brought to
    /// the common degree and dimension in place, as upstream (see the module docs).
    ///
    /// # Errors
    ///
    /// Those of the join; [`SolidError::InvalidInput`] for a segment that is not an
    /// `SmBSplineCurve` (upstream joins a `NULL` curve).
    pub fn make_composite_nurb(&mut self) -> Result<BSplineCurve> {
        self.composite_nurb(false).map(|(joined, _)| joined)
    }

    /// [`CompositeCurve::make_composite_nurb`], also returning where each segment lies
    /// in the joined curve ([`BSplineCurve::create_by_joining_with_breaks`]: segment `i`
    /// spans `[breaks[i], breaks[i + 1]]`, each value one of the curve's knots).
    ///
    /// # Errors
    ///
    /// Those of [`CompositeCurve::make_composite_nurb`].
    pub fn make_composite_nurb_with_breaks(&mut self) -> Result<(BSplineCurve, Vec<f64>)> {
        self.composite_nurb(true)
    }

    /// `MakeCompositeNurb`, with the join's breaks when asked (empty otherwise).
    fn composite_nurb(&mut self, with_breaks: bool) -> Result<(BSplineCurve, Vec<f64>)> {
        // get arrays of composite curve segments and their senses
        let mut bsplines = Vec::with_capacity(self.segments.len());
        let mut senses = Vec::with_capacity(self.segments.len());
        for s in &self.segments {
            let b = match s.curve.kind() {
                CurveKind::BSpline(b) => b.copy(),
                CurveKind::Line(l) => l.base_with_nurb()?.into_owned(),
                CurveKind::Ellipse(e) => e.base().copy(),
                CurveKind::Hyperbola(h) => h.base().copy(),
                CurveKind::Parabola(p) => p.base().copy(),
                _ => {
                    return Err(SolidError::invalid_input(
                        OP_NURB,
                        "segment is not an SmBSplineCurve (upstream joins NULL)",
                    ))
                }
            };
            bsplines.push(b);
            senses.push(s.same_sense);
        }

        // create the joined curve
        let (joined, breaks) = if with_breaks {
            BSplineCurve::create_by_joining_with_breaks(&mut bsplines, Some(&senses))?
        } else {
            (
                BSplineCurve::create_by_joining(&mut bsplines, Some(&senses))?,
                Vec::new(),
            )
        };

        // the join raised the B-spline segments in place
        for (s, b) in self.segments.iter_mut().zip(bsplines) {
            if let CurveKind::BSpline(x) = s.curve.kind_mut() {
                *x = b;
            }
        }
        Ok((joined, breaks))
    }
}
