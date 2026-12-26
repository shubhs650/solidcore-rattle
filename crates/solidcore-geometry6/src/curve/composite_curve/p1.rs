// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::composite_curve::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::composite_curve::p1::*;

use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::COMPOSITE_CURVE_TYPE;
use crate::curve::curve::p2::CURV_BASE_TYPE;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve_cache::CurveCache;
use crate::error::curve::CurveFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::ObjectKey;
use crate::geom::attribute;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{self, Bounded};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_line_closest_point, vector_project_to_plane,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{self, ObjectRef};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{are_same, is_zero};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, BoundingBoxRequest, BoundingBoxes, NurbCircleParam,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry};

// ---- SmCompositeCurveSegment ----------------------------------------------------------

/// One segment of a composite curve (`SmCompositeCurveSegment`).
#[derive(Debug, Clone)]
pub struct CompositeCurveSegment {
    /// `m_eTransition`: continuity at the end of this segment (`SM_CT_C0` as built).
    pub transition: ContinuityType,
    /// `m_bSameSense`: `true` takes the curve as is, `false` reversed.
    pub same_sense: bool,
    /// `m_pParentCurve`: the curve defining the segment's shape.
    pub curve: Curve,
    /// `m_dGapStart`: gap from this curve's start to the previous curve's end.
    pub gap_start: f64,
    /// `m_dGapEnd`: gap from this curve's end to the next curve's start.
    pub gap_end: f64,
    /// `m_bOwnsCurve` (the composite owns its segment curves whatever the flag says).
    pub owns_curve: bool,
}

impl CompositeCurveSegment {
    /// `GetCurve`.
    #[must_use]
    pub const fn curve(&self) -> &Curve {
        &self.curve
    }

    /// `IsKindOf` (`SM_COMMON_ONLY_BASE`): only `SmCompositeCurveSegment_TYPE`.
    #[must_use]
    pub fn is_kind_of(t: i64) -> bool {
        t == SEGMENT_TYPE
    }

    /// `operator==`: same transition and sense, equal curves and gaps equal within
    /// `SM_IS_ZERO`.
    ///
    /// # Errors
    ///
    /// Those of [`Curve::approx_eq`] (only reached when transition and sense
    /// agree).
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }
        Ok(self.transition == other.transition
            && self.same_sense == other.same_sense
            && self.curve.approx_eq(k, &other.curve)?
            && is_zero(self.gap_start - other.gap_start)
            && is_zero(self.gap_end - other.gap_end))
    }
}

// ---- SmCompositeCurve -----------------------------------------------------------------

/// A curve made of end-to-end connected curve segments (`SmCompositeCurve`). Its
/// parameter range stacks the segments' natural intervals end to end, starting at
/// the first segment's.
#[derive(Debug, Clone)]
pub struct CompositeCurve {
    pub dim: u64,
    pub segments: Vec<CompositeCurveSegment>,
    pub closed: bool,
}

impl CompositeCurve {
    /// Exact evaluation copy after the caller validates the geometry depth.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        Self {
            dim: self.dim,
            segments: self
                .segments
                .iter()
                .map(|s| CompositeCurveSegment {
                    transition: s.transition,
                    same_sense: s.same_sense,
                    curve: s.curve.clone_exact_bounded(),
                    gap_start: s.gap_start,
                    gap_end: s.gap_end,
                    owns_curve: s.owns_curve,
                })
                .collect(),
            closed: self.closed,
        }
    }
}

/// [`CompositeCurve::canonical`]: the data the composite was built from
/// (`GetCanonical`).
#[derive(Debug, Clone)]
pub struct CompositeCanonical<'a> {
    /// `rlDimension`.
    pub dim: u64,
    /// `rCurves`: the segment curves (not copies).
    pub curves: Vec<&'a Curve>,
    /// `rbClosed`.
    pub closed: bool,
    /// `pSenses`: the sense of each curve.
    pub senses: Vec<bool>,
}

/// Result of [`CompositeCurve::build_composites_from_curves`].
#[derive(Debug, Clone)]
pub struct BuiltComposites {
    /// `rComposites`: the composite curves, in the order they were closed off.
    pub composites: Vec<CompositeCurve>,
    /// The input curves no composite uses (shorter than the same point tolerance;
    /// upstream leaves them with the caller), in input order.
    pub unused: Vec<Curve>,
    /// For each composite, where each of its segments came from, in segment order: the
    /// input curve's index, or `None` for a line the builder put across a gap (not upstream:
    /// the skin's trace, tangency-labs/solidcraft#13632).
    pub sources: Vec<Vec<Option<usize>>>,
}

impl CompositeCurve {
    /// An exact evaluation copy of every segment, including its owner and flags.
    /// `depth` is the segments' depth in the shared `MAX_GEOMETRY_NESTING` (32) geometry traversal.
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        let segments = self
            .segments
            .iter()
            .map(|s| {
                Ok(CompositeCurveSegment {
                    transition: s.transition,
                    same_sense: s.same_sense,
                    curve: s.curve.clone_for_evaluation_depth(depth)?,
                    gap_start: s.gap_start,
                    gap_end: s.gap_end,
                    owns_curve: s.owns_curve,
                })
            })
            .collect::<Result<_>>()?;
        Ok(Self {
            dim: self.dim,
            segments,
            closed: self.closed,
        })
    }

    /// `SmCompositeCurve(ULONG lDim)`: a composite of dimension `dim` without
    /// segments (see the module docs).
    #[must_use]
    pub const fn new(dim: u64) -> Self {
        Self {
            dim,
            segments: Vec::new(),
            closed: false,
        }
    }

    /// `SmCompositeCurve(lDimension, crCurves, bIsClosed, cpSenses, cpGaps)`: one
    /// segment per curve, in order, with transition `SM_CT_C0`. `senses[i]` is the
    /// sense of curve `i` (all `true` when `None`). With `gaps` (the gap from each
    /// curve's end to the next curve's start), each segment's start gap is the
    /// previous end gap (the last one for a closed composite, `SM_BIG_DOUBLE` for the
    /// first segment of an open one); without, every gap is `0`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for fewer senses or gaps than curves, or gaps for a closed
    /// composite without curves (upstream reads past the arrays), or when a curve
    /// nests deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING) - 1.
    pub fn with_curves(
        dim: u64,
        curves: Vec<Curve>,
        closed: bool,
        senses: Option<&[bool]>,
        gaps: Option<&[f64]>,
    ) -> Result<Self> {
        let n = curves.len();
        if senses.is_some_and(|s| s.len() < n) {
            return Err(SolidError::invalid_input(
                OP_NEW,
                "fewer senses than curves",
            ));
        }
        if gaps.is_some_and(|g| g.len() < n) {
            return Err(SolidError::invalid_input(OP_NEW, "fewer gaps than curves"));
        }
        for curve in &curves {
            check_geometry_nesting(NestedGeometry::Curve(curve), 1, OP_NEW)?;
        }

        // for every curve segment - load the SmCompositeCurveSegment object
        let mut segments: Vec<CompositeCurveSegment> = curves
            .into_iter()
            .enumerate()
            .map(|(i, curve)| {
                let same_sense = senses.and_then(|s| s.get(i).copied()).unwrap_or(true);
                CompositeCurveSegment {
                    transition: ContinuityType::C0,
                    same_sense,
                    curve,
                    gap_start: 0.0,
                    gap_end: 0.0,
                    owns_curve: false,
                }
            })
            .collect();

        // when given gaps - load the gap values
        if let Some(gaps) = gaps {
            let mut prev_gap = if closed {
                *n.checked_sub(1).and_then(|i| gaps.get(i)).ok_or_else(|| {
                    SolidError::invalid_input(OP_NEW, "gaps for a closed composite without curves")
                })?
            } else {
                BIG_DOUBLE
            };
            for (seg, &gap) in segments.iter_mut().zip(gaps) {
                seg.gap_start = prev_gap;
                prev_gap = gap;
                seg.gap_end = gap;
            }
        }

        Ok(Self {
            dim,
            segments,
            closed,
        })
    }

    /// Image-space dimension (`GetDim`).
    #[must_use]
    pub const fn dim(&self) -> u64 {
        self.dim
    }

    /// The segments, in order.
    #[must_use]
    pub fn segments(&self) -> &[CompositeCurveSegment] {
        &self.segments
    }

    /// Replaces segment `index` (the checked replacement for mutable segment access).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an out-of-range index or when the segment's curve nests
    /// deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING) - 1.
    /// The composite is left unchanged on error.
    pub fn set_segment(&mut self, index: usize, segment: CompositeCurveSegment) -> Result<()> {
        const OP_SET: &str = "curve::composite_curve::p1::CompositeCurve::set_segment";
        let slot = self
            .segments
            .get_mut(index)
            .ok_or_else(|| SolidError::invalid_input(OP_SET, "segment index out of range"))?;
        check_geometry_nesting(NestedGeometry::Curve(&segment.curve), 1, OP_SET)?;
        *slot = segment;
        Ok(())
    }

    /// The B-spline curve of segment `index`, mutable in place; `None` out of range
    /// or for another curve kind. A B-spline owns no nested geometry, so editing it
    /// cannot break the nesting bound, and the segment curve keeps its owner.
    pub fn segment_b_spline_mut(&mut self, index: usize) -> Option<&mut BSplineCurve> {
        match self.segments.get_mut(index)?.curve.kind_mut() {
            CurveKind::BSpline(curve) => Some(curve),
            _ => None,
        }
    }

    /// `GetNumSegments`.
    #[must_use]
    pub fn num_segments(&self) -> usize {
        self.segments.len()
    }

    /// `GetCurveSegment`: segment `index`, `None` out of range.
    #[must_use]
    pub fn segment(&self, index: usize) -> Option<&CompositeCurveSegment> {
        self.segments.get(index)
    }

    /// `IsClosed` (the interval and tolerance are ignored): whether the last curve
    /// connects to the first.
    #[must_use]
    pub const fn is_closed(&self) -> bool {
        self.closed
    }

    /// `GetCanonical`: dimension, segment curves, closedness and senses.
    #[must_use]
    pub fn canonical(&self) -> CompositeCanonical<'_> {
        CompositeCanonical {
            dim: self.dim,
            curves: self.segments.iter().map(|s| &s.curve).collect(),
            closed: self.closed,
            senses: self.segments.iter().map(|s| s.same_sense).collect(),
        }
    }

    /// `operator==` (after the base check of type and dimension): same segment
    /// count and closedness, and equal segments.
    ///
    /// # Errors
    ///
    /// Those of [`CompositeCurveSegment::approx_eq`] (every segment is compared).
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }

        // first check the base
        let mut rtn = self.dim == other.dim;

        if rtn {
            // check equivalence of these objects
            rtn = self.segments.len() == other.segments.len() && self.closed == other.closed;

            // check segments (upstream ANDs every comparison, no short cut)
            if rtn {
                for (a, b) in self.segments.iter().zip(&other.segments) {
                    let same = a.approx_eq(k, b)?;
                    rtn &= same;
                }
            }
        }
        Ok(rtn)
    }

    /// `GetNaturalInterval`: the first segment's natural interval lengthened by the
    /// lengths of the others; the uninitialised interval without segments.
    #[must_use]
    pub fn natural_interval(&self) -> Extent1d {
        // no work - no segments
        let Some((first, rest)) = self.segments.split_first() else {
            return Extent1d::new();
        };

        let seg_ivl = first.curve.natural_interval();
        let mut ivl = Extent1d::from_min_max(seg_ivl.min(), seg_ivl.max());

        // for every subsequent interval
        for s in rest {
            let seg_ivl = s.curve.natural_interval();

            // increment the effective interval (status ignored upstream)
            let _ = ivl.set_min_max(ivl.min(), ivl.max() + seg_ivl.length());
        }
        ivl
    }

    /// The union of the segments' [`crate::curve::curve::Curve::certified_bounding_box`]es over the parts of
    /// `interval` they cover, as [`Self::calculate_bounding_box`] maps them (not upstream);
    /// `None` when a covered segment has none.
    ///
    /// # Errors
    ///
    /// Those of the segments' boxes.
    pub fn certified_bounding_box(
        &self,
        k: &Kernel,
        interval: &Extent1d,
    ) -> Result<Option<Extent3d>> {
        let mut bbox = Extent3d::new();
        bbox.init();
        let mut next_comp_start: Option<f64> = None;
        for s in &self.segments {
            let tgt_ivl = fixed_segment_target_interval(
                s.curve.natural_interval(),
                s.same_sense,
                *interval,
                &mut next_comp_start,
            );
            if tgt_ivl.has_negative_length() {
                continue;
            }
            let Some(segment) = s.curve.certified_bounding_box(k, &tgt_ivl)? else {
                return Ok(None);
            };
            bbox = bbox.union(&segment);
        }
        Ok(Some(bbox))
    }
}

// ---- BuildCompositesFromCurves helpers ------------------------------------------------

/// A linked-list node of `BuildCompositesFromCurves` (`SmCurveItem`); the curve
/// moves into a composite when one is built from it.
#[derive(Debug)]
pub struct CurveItem {
    /// `m_pCurve`.
    pub curve: Option<Curve>,
    /// `m_bSense`.
    pub sense: bool,
    /// `m_Start`.
    pub start: Point3,
    /// `m_End`.
    pub end: Point3,
    /// `m_pNext`.
    pub next: Option<usize>,
    /// `m_DistToNext`.
    pub dist_to_next: f64,
    /// `m_bUsed`.
    pub used: bool,
}

impl CurveItem {
    /// `SmCurveItem()` holding `curve`; the end points are undefined.
    pub const fn new(curve: Curve) -> Self {
        Self {
            curve: Some(curve),
            sense: true,
            start: Vec3::UNDEF,
            end: Vec3::UNDEF,
            next: None,
            dist_to_next: BIG_DOUBLE,
            used: false,
        }
    }
}

pub fn item(items: &[CurveItem], i: usize) -> Result<&CurveItem> {
    items
        .get(i)
        .ok_or_else(|| SolidError::invalid_input(OP_BUILD, "curve item index out of range"))
}

pub fn item_mut(items: &mut [CurveItem], i: usize) -> Result<&mut CurveItem> {
    items
        .get_mut(i)
        .ok_or_else(|| SolidError::invalid_input(OP_BUILD, "curve item index out of range"))
}

/// `AppendSeg(&sListHead, new)`.
pub fn append_after_head(items: &mut [CurveItem], head: &mut Option<usize>, new: usize) -> Result<()> {
    item_mut(items, new)?.next = *head;
    *head = Some(new);
    Ok(())
}

/// `AppendSeg(seg, new)`.
pub fn append_after(items: &mut [CurveItem], seg: usize, new: usize) -> Result<()> {
    let after = item(items, seg)?.next;
    item_mut(items, new)?.next = after;
    item_mut(items, seg)?.next = Some(new);
    Ok(())
}

/// A curve moved out of its list item (each item is flushed once).
pub fn take_curve(items: &mut [CurveItem], i: usize) -> Result<Curve> {
    item_mut(items, i)?
        .curve
        .take()
        .ok_or_else(|| SolidError::invalid_input(OP_BUILD, "curve listed twice"))
}

// ---- approximation ------------------------------------------------------------------

/// The `SmBSplineCurve` an approximation is: a B-spline, or the B-spline part of
/// an analytic curve derived from it.
pub fn bspline_part(c: Curve) -> Result<BSplineCurve> {
    match c.into_kind() {
        CurveKind::BSpline(b) => Ok(b),
        CurveKind::Line(l) => Ok(l.base_with_nurb()?.into_owned()),
        CurveKind::Ellipse(e) => Ok(e.base().clone()),
        CurveKind::Hyperbola(h) => Ok(h.base().clone()),
        CurveKind::Parabola(p) => Ok(p.base().clone()),
        _ => Err(SolidError::invalid_input(
            OP_APPROX,
            "approximation is not an SmBSplineCurve",
        )),
    }
}

/// The curves of [`create_corner`] (`rpCornerCurve1..3`).
#[derive(Debug, Clone, Default)]
pub struct CornerCurves {
    /// Extension line from `p1` (extension and chamfer corners) or the fillet arc.
    pub curve1: Option<Curve>,
    /// Extension line to (extension) or from (chamfer) `p2`.
    pub curve2: Option<Curve>,
    /// The chamfer line.
    pub curve3: Option<Curve>,
}

/// The curve caches of the original curves of [`curve_classify`]'s point solves,
/// kept across calls for the same original curves (performance only: upstream keeps
/// each cache on its curve; see [`Curve::global_point_solve_cached`]). Slot `i`
/// belongs to `orig_curves[i]`, which must not change while the slots are used.
#[derive(Debug, Default)]
pub struct OrigCurveCaches(pub Vec<Option<CurveCache<OrigHandle>>>);
