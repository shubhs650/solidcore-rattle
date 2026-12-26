// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmCompositeCurve`, part 1: the composite curve object ([`CompositeCurve`]) with
//! its segment records ([`CompositeCurveSegment`]), construction, copying, equality,
//! the curve virtuals it overrides (natural interval, knots, bounding boxes,
//! approximation by one B-spline, transformation), connecting unordered curves into
//! composites, the projected orientation of a loop of curves, the offset corner
//! builder and classifier and the sorted break-list helpers used by the offsetters
//! (unit `curve.composite_curve_p2`), the type queries of
//! `SmCompositeCurveRegion`, and the offset bookkeeping attribute
//! ([`OffsetMapAttribute`]).
//!
//! Upstream: `source/SMLib/src/SmCompositeCurve.cpp`, `source/SMLib/inc/SmCompositeCurve.h`.
//!
//! | Rust                                                   | Upstream                                              |
//! |--------------------------------------------------------|-------------------------------------------------------|
//! | [`OffsetMapAttribute`], [`OffsetMapAttribute::new`], `Clone` | `SmOffsetMapAttribute` (constructor, copy constructor, `~`) |
//! | [`OffsetMapAttribute::corner_offset`], [`OffsetMapAttribute::curve`], [`OffsetMapAttribute::other_curve`], [`OffsetMapAttribute::orig_curve`] | `GetCornerOffset`, `GetCurve`, `GetOtherCurve`, `GetOrigCurve` |
//! | [`OFFSET_MAP_ATTRIBUTE_TYPE`], [`OffsetMapAttribute::type_string`], [`OffsetMapAttribute::is_kind_of`] | `GetType`, `GetTypeString`, `IsKindOf` (`SM_COMMON`) |
//! | [`CompositeCurveSegment`], `Drop` (implicit)           | `SmCompositeCurveSegment` (data, `~`)                 |
//! | [`CompositeCurveSegment::approx_eq`]                   | `SmCompositeCurveSegment::operator==`                 |
//! | [`CompositeCurveSegment::curve`]                       | `SmCompositeCurveSegment::GetCurve`                   |
//! | [`CompositeCurveSegment::is_kind_of`]                  | `SmCompositeCurveSegment::IsKindOf` (`SM_COMMON_ONLY_BASE`) |
//! | [`REGION_TYPE`], [`REGION_TYPE_STRING`], [`REGION_CLASS_STRING`], [`region_is_kind_of`] | `SmCompositeCurveRegion::GetType`, `GetTypeString`, `GetClassString`, `IsKindOf` |
//! | [`CompositeCurve`], [`CompositeCurve::new`]            | `SmCompositeCurve`, `SmCompositeCurve(ULONG)`         |
//! | [`CompositeCurve::with_curves`]                        | `SmCompositeCurve(lDim, crCurves, bIsClosed, cpSenses, cpGaps)` |
//! | [`CompositeCurve::copy`]                               | copy constructor, `Copy`                              |
//! | `Drop` (implicit)                                      | `~SmCompositeCurve`                                   |
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`], [`is_kind_of`] | `GetType`, `GetTypeString`, `GetClassString`, `IsKindOf` |
//! | [`CompositeCurve::approx_eq`]                          | `operator==`                                          |
//! | [`CompositeCurve::segment`], [`CompositeCurve::num_segments`] | `GetCurveSegment`, `GetNumSegments`            |
//! | [`CompositeCurve::is_closed`]                          | `IsClosed`                                            |
//! | [`CompositeCurve::canonical`], [`CompositeCanonical`]  | `GetCanonical`                                        |
//! | [`CompositeCurve::natural_interval`]                   | `GetNaturalInterval`                                  |
//! | [`CompositeCurve::knots`]                              | `GetKnots`                                            |
//! | [`CompositeCurve::calculate_bounding_box`]             | `CalculateBoundingBox`                                |
//! | [`CompositeCurve::approximate_curve`], [`CompositeApproximation`] | `ApproximateCurve`                         |
//! | [`CompositeCurve::transform`]                          | `Transform`                                           |
//! | [`CompositeCurve::compute_projected_loop_orientation`] | `ComputeProjectedLoopOrientation` (static)            |
//! | [`CompositeCurve::build_composites_from_curves`], [`BuiltComposites`] | `BuildCompositesFromCurves` (static)   |
//! | `CurveItem` (private)                                  | `SmCurveItem` (constructor)                           |
//! | `flush_crv` (private)                                  | `sm_FlushCrv` (static)                                |
//! | [`convert_to_bspline_curves`]                          | `sm_convert_to_BSplineCurves` (static)                |
//! | [`create_corner`], [`CornerCurves`], [`OffsetCornerType`] | `sm_CreateCorner` (static), `SmOffsetCornerType`   |
//! | [`curve_classify`]                                     | `sm_CurveClassify` (static)                           |
//! | [`trim_first_break`], [`trim_last_break`], [`insert_sorted_breaks`] | `sm_TrimFirstBreak`, `sm_TrimLastBreak`, `sm_InsertSortedBreaks` (static) |
//!
//! Deviations:
//! - **Classifying an offset (#18514).** [`curve_classify`] discards a trimmed offset
//!   whose mid point is proved closer than `distance * (1 - SM_EFF_ZERO)` to an original
//!   curve (the distance to the solve's nearest point widened by its rounding and that
//!   point's error bound), not one whose solved distance alone is below it: an offset's
//!   mid point lies the offset distance from its own curve, and that test flipped on the
//!   distance's rounding.
//! - **Nesting.** `with_curves` and `set_segment` return `InvalidInput` when any segment curve would nest
//!   deeper than [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING)
//!   (32; upstream fixtures nest at most 3), which bounds the recursive dispatch,
//!   cloning and dropping of nested geometry (no limit upstream).
//! - **Object model.** `SmCompositeCurve` derives from `SmCurve`; here it is the
//!   [`CurveKind::Composite`] variant of [`Curve`], whose dispatch calls the
//!   overrides ported here and runs the base-class defaults for the rest (a
//!   composite does not evaluate: `Evaluate` and `EvaluatePoint` are `SM_ERR`). The
//!   segments own their curves (`~SmCompositeCurve` deletes every segment curve);
//!   `m_bOwnsCurve` is kept as a flag. A composite made by
//!   `SmCompositeCurve(ULONG lDim)` has `m_lNumSegments = SM_UNDEF_ULONG` and no
//!   segment array (every method then reads through `NULL`); [`CompositeCurve::new`]
//!   has no segments instead.
//! - **Copies.** The copy constructor ignores the status of each segment's `Copy`
//!   and leaves a `NULL` segment curve when it fails (a Hermite curve has no `Copy`),
//!   which every later use dereferences; [`CompositeCurve::copy`] returns the error.
//!   `Clone` copies the segment curves as Rust values. `SetContext` has no
//!   counterpart (no per-object contexts).
//! - **Arguments.** Out-params become return values; `SmContext` arguments only
//!   choose where upstream allocates and are dropped, as are arguments upstream does
//!   not use (`ApproximateCurve`'s breaks and flags, the five unused tolerances of
//!   `BuildCompositesFromCurves`). `GetKnots` always computes the multiplicities and
//!   `CalculateBoundingBox` always the axis aligned box (upstream writes
//!   `*pBBox` unconditionally: a request without it is [`SolidError::InvalidInput`]).
//!   `ComputeProjectedLoopOrientation` adds to the caller's 2D box, as upstream.
//!   `BuildCompositesFromCurves` takes its curves by value: the composites own the
//!   curves they use, and the curves left out (too short) are handed back
//!   ([`BuiltComposites::unused`]).
//! - **Attributes.** A [`Curve`] carries no attribute list. `sm_CurveClassify`'s
//!   `FindAttribute(SM_AI_OFFSETMAP)` / `GetOrigCurve` becomes the caller-supplied
//!   originator curve, and `sm_convert_to_BSplineCurves`' transfer of the offset map
//!   attribute to the approximation is left to the caller. [`OffsetMapAttribute`]
//!   names its originator by [`ObjectRef`]; its `MakeCopy` and `GetMemoryUsed` belong
//!   to other units (`Clone` is the copy constructor).
//! - **Undefined behaviour upstream.** These return [`SolidError::InvalidInput`]
//!   where upstream reads or writes out of bounds: `GetKnots` of two or more segments
//!   (it reads `rKnots[GetSize()]`, one past the end, for the first transition) and
//!   any `GetKnots` with an interval (its unsigned loop `ii >= 0` never ends and
//!   reads `rKnots[ULONG_MAX]`); senses or gaps shorter than the curves and gaps for a
//!   closed composite without curves; a loop polygon without points in
//!   `ComputeProjectedLoopOrientation`; fewer senses than curves there; a chamfer
//!   corner whose trimming intersections are missing (`sSolutions[0]` of an empty
//!   array). `ApproximateCurve` dereferences the joined curve even when
//!   `CreateByJoining` failed and made none (a crash); the port returns the join's
//!   error. Approximations that are analytic curves derived from
//!   `SmBSplineCurve` (lines, ellipses, ...) join through their B-spline part.
//! - **Statuses ignored upstream.** The segments' `CalculateBoundingBox` (a failed
//!   one leaves the previous segment's boxes in place), `Transform`, `GetEnds`, the
//!   chamfer's `GlobalCurveIntersect` and `ComputeCrvsNormal`, the corner's
//!   `SetCanonical`, `Unitize` and the classifier's evaluations: the port ignores
//!   the error too, except [`SolidError::Unported`], which is always propagated.
//! - **`sm_FlushCrv`** is only reachable from `BuildCompositesFromCurves` and is
//!   ported with it (the call graph lists it as unused because another file has a
//!   static function of the same name). The linked list of `SmCurveItem`s is a
//!   vector with `next` indices.
//! - `Dump`, `Draw`, `DrawParams`, `GetMemoryUsed`, `WriteToDB`, `ReadFromDB`,
//!   `AddCurve`, `MakeCompositeNurb` and the offsetters belong to other units or are
//!   unused.
//! - **Segment bounding-box intervals (WR-34).**
//!   [`CompositeCurve::calculate_bounding_box`] stacks segment spans from the first
//!   segment's `natural_interval().min()` and maps each intersected sub-interval back
//!   onto the segment's natural interval (reversing within `[min, max]` when
//!   `!same_sense`); segment box construction and unioning are otherwise unchanged.
pub(crate) use ::solidcore_geometry4::curve::composite_curve::p1::*;
pub(crate) use ::solidcore_geometry6::curve::composite_curve::p1::*;
pub(crate) use ::solidcore_geometry8::curve::composite_curve::p1::*;
use crate::methods::*;

use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::{
    at, Curve, CurveEvaluate, CurveKind, COMPOSITE_CURVE_TYPE, CURV_BASE_TYPE,
};
use crate::curve::curve::p3::compute_crvs_normal_written;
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

/// Methods of [`CompositeCurve`] that need more than its own crate has.
pub trait CompositeCurveInGeometry9: Sized {
    fn build_composites_from_curves(
        k: &Kernel,
        curves: Vec<Curve>,
        same_point_tolerance: f64,
        distance_to_create_line: f64,
    ) -> Result<BuiltComposites>;
}

impl CompositeCurveInGeometry9 for CompositeCurve {
    /// `BuildCompositesFromCurves`: connects unordered `curves` into composite
    /// curves (each 3D) by their closest end points. Starting from the first unused
    /// curve, the curve with the closest end to the chain's end is appended (taken
    /// reversed when its end is the closer), then to the chain's start; a gap above
    /// the largest tolerance (`distance_to_create_line` when positive, else
    /// `same_point_tolerance`) is not bridged. A finished chain becomes one or more
    /// composites (`sm_FlushCrv`): gaps below `same_point_tolerance` are kept as
    /// they are, gaps below `distance_to_create_line` (when not `0`) get a line
    /// segment, a chain ends at a gap of at least the largest tolerance and is
    /// closed when its end is within that tolerance of its start; a single curve
    /// shorter than `same_point_tolerance` (5-sample length) is left out.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `same_point_tolerance <= 0` or a non-zero
    /// `distance_to_create_line` not above it; those of the lengths and the gap
    /// lines; [`SolidError::Unported`] from the end points.
    fn build_composites_from_curves(
        k: &Kernel,
        curves: Vec<Curve>,
        same_point_tolerance: f64,
        distance_to_create_line: f64,
    ) -> Result<BuiltComposites> {
        // check input
        if same_point_tolerance <= 0.0 {
            return Err(SolidError::curve(
                OP_BUILD,
                CurveFailure::SamePointToleranceNotPositive {
                    tolerance: same_point_tolerance,
                },
            ));
        }
        if !(distance_to_create_line == 0.0 || distance_to_create_line > same_point_tolerance) {
            return Err(SolidError::curve(
                OP_BUILD,
                CurveFailure::LineDistanceNotAboveTolerance {
                    distance: distance_to_create_line,
                    tolerance: same_point_tolerance,
                },
            ));
        }

        // Get the max input tolerance.
        let tol = if distance_to_create_line > 0.0 {
            distance_to_create_line
        } else {
            same_point_tolerance
        };

        // init output
        let mut composites: Vec<CompositeCurve> = Vec::new();
        let mut sources: Vec<Vec<Option<usize>>> = Vec::new();

        let total = curves.len();
        if total == 0 {
            return Ok(BuiltComposites {
                composites,
                unused: Vec::new(),
                sources: Vec::new(),
            });
        }

        // create an array of link-list curve objects
        let mut items: Vec<CurveItem> = Vec::new();
        for c in curves {
            // (status ignored upstream: GetEnds returns void)
            let ends = ignored(c.ends(k))?;
            let mut item = CurveItem::new(c);
            if let Some(e) = ends {
                item.start = e.start;
                item.end = e.end;
            }
            items.push(item);
        }

        // while loop locals
        let mut l_end = 0u32; // 0 = append at the end, 1 = at the start
        let mut head: Option<usize> = None; // sListHead.m_pNext
        let mut insert_before = false;
        let mut reverse = false;
        let mut done = false;

        // Point ListHead->Next to pList[0] and set while pointers
        append_after_head(&mut items, &mut head, 0)?;
        item_mut(&mut items, 0)?.used = true;
        let mut start = 0usize;
        let mut end = 0usize;

        // while curves are not yet placed into an ordered link list
        while !done {
            let mut min_dist = BIG_DOUBLE;
            let mut found: Option<usize> = None;

            let start_pt = item(&items, start)?.start;
            let end_pt = item(&items, end)?.end;

            // for every curve - find the best curve (smallest end-gap)
            for (i, ci) in items.iter().enumerate() {
                // skip marked items
                if ci.used {
                    continue;
                }

                if l_end == 0 {
                    // this curve's start closer to the list end
                    let d = ci.start.distance(end_pt);
                    if d < min_dist {
                        insert_before = false;
                        min_dist = d;
                        reverse = false;
                        found = Some(i);
                    }
                    // this curve's end closer to the list end
                    let d = ci.end.distance(end_pt);
                    if d < min_dist {
                        insert_before = false;
                        min_dist = d;
                        reverse = true;
                        found = Some(i);
                    }
                } else {
                    // this curve's start closer to the list start
                    let d = ci.start.distance(start_pt);
                    if d < min_dist {
                        insert_before = true;
                        min_dist = d;
                        reverse = true;
                        found = Some(i);
                    }
                    // this curve's end closer to the list start
                    let d = ci.end.distance(start_pt);
                    if d < min_dist {
                        insert_before = true;
                        min_dist = d;
                        reverse = false;
                        found = Some(i);
                    }
                }
            }

            // skip out of tolerance ends
            if min_dist > tol {
                found = None;
            }

            // no curve at the end boundary - try the start boundary
            if found.is_none() && l_end == 0 {
                l_end = 1;
                continue;
            }

            let Some(f) = found else {
                // Flush the curve and reinitialize the list
                flush_crv(
                    k,
                    &mut items,
                    &mut head,
                    tol,
                    same_point_tolerance,
                    distance_to_create_line,
                    &mut composites,
                    &mut sources,
                )?;

                // Now look for 1st remaining curve segment to start another composite
                if let Some(kk) = items.iter().position(|c| !c.used) {
                    head = Some(kk);
                    item_mut(&mut items, kk)?.used = true;
                    start = kk;
                    end = kk;
                }

                // exit case - no new segments found to start another composite curve
                done = head.is_none();

                l_end = 0;
                continue;
            };

            // remember the segment has been used
            let fi = item_mut(&mut items, f)?;
            fi.used = true;

            // When curve segment needs to be reversed - reverse its data
            if reverse {
                fi.sense = false;
                core::mem::swap(&mut fi.start, &mut fi.end);
            }

            if insert_before {
                // appended to start - insert segment after the list head
                fi.dist_to_next = min_dist;
                append_after_head(&mut items, &mut head, f)?;
                start = f;
            } else {
                // appended to end - insert segment after pEnd
                item_mut(&mut items, end)?.dist_to_next = min_dist;
                append_after(&mut items, end, f)?;
                end = f;
            }
        }

        // the curves no composite took stay with the caller
        let unused = items.into_iter().filter_map(|c| c.curve).collect();
        Ok(BuiltComposites {
            composites,
            unused,
            sources,
        })
    }
}

/// `sm_FlushCrv`: turns the linked list after `head` into composite curves (see
/// [`CompositeCurve::build_composites_from_curves`]) and empties it.
fn flush_crv(
    k: &Kernel,
    items: &mut [CurveItem],
    head: &mut Option<usize>,
    tol: f64,
    same_point_tolerance: f64,
    distance_to_create_line: f64,
    composites: &mut Vec<CompositeCurve>,
    sources: &mut Vec<Vec<Option<usize>>>,
) -> Result<()> {
    // locals: the curves (by item), senses and gaps of the composite being built,
    // and the line segments filling gaps (by position)
    let mut curves: Vec<Pending> = Vec::new();
    let mut senses: Vec<bool> = Vec::new();
    let mut gaps: Vec<f64> = Vec::new();
    let mut first: Option<usize> = None;
    let mut curr: Option<usize> = None; // None is the list head

    loop {
        let next_of_curr = match curr {
            None => *head,
            Some(c) => item(items, c)?.next,
        };
        // while curve remains open
        let Some(c) = next_of_curr else {
            break;
        };

        let mut next: Option<usize> = None;
        let mut create_composite = false;
        let mut is_closed = false;

        // increment curr: curr is the last curve in the linked-list
        curr = Some(c);

        // add next curve segment to arrays
        curves.push(Pending::Item(c));
        senses.push(item(items, c)?.sense);

        // remember the first curve segment
        if curves.len() == 1 {
            first = Some(c);
        }

        let dist_to_next = item(items, c)?.dist_to_next;
        if dist_to_next < tol {
            // let next be the next input curve
            next = item(items, c)?.next;
        } else {
            // this composite curve is done
            create_composite = true;

            // a single curve composite
            if first == Some(c) {
                // Calculate Length of the segment
                let crv = item(items, c)?
                    .curve
                    .as_ref()
                    .ok_or_else(|| SolidError::invalid_input(OP_BUILD, "curve listed twice"))?;
                let ivl = crv.natural_interval();
                let (len, _) = crv.approximate_length(k, &ivl, 5, false)?;

                // skip 1st curves too small
                if len < same_point_tolerance {
                    curves.clear();
                    senses.clear();
                    gaps.clear();
                    continue;
                }
                gaps.push(dist_to_next);
            }

            // Check if it closes the composite curve.
            let f = first.ok_or_else(|| SolidError::invalid_input(OP_BUILD, "no first curve"))?;
            let d = item(items, c)?.end.distance(item(items, f)?.start);
            if d < tol {
                item_mut(items, c)?.dist_to_next = d;
                is_closed = true;
                next = Some(f);
            }
        }

        let dist_to_next = item(items, c)?.dist_to_next;
        if dist_to_next < same_point_tolerance {
            // curves will be connected as is with this gap
            gaps.push(dist_to_next);
        } else if distance_to_create_line != 0.0 && dist_to_next < distance_to_create_line {
            // fill gap with line segment
            let n = next.ok_or_else(|| {
                SolidError::invalid_input(OP_BUILD, "gap line without a next curve")
            })?;
            let line =
                BSplineCurve::create_line_segment(3, item(items, c)?.end, item(items, n)?.start)?;
            gaps.push(0.0);
            curves.push(Pending::Line(line));
            senses.push(true);
            gaps.push(0.0);
        } else {
            // the end of an open composite curve
            gaps.push(dist_to_next);
        }

        // when a composite curve needs to be created
        if create_composite {
            let use_gaps = gaps.len() == curves.len();
            let mut cs = Vec::new();
            let mut from = Vec::new();
            for p in curves.drain(..) {
                cs.push(match p {
                    Pending::Item(i) => {
                        from.push(Some(i));
                        take_curve(items, i)?
                    }
                    Pending::Line(l) => {
                        from.push(None);
                        Curve::from(l)
                    }
                });
            }
            let comp = CompositeCurve::with_curves(
                3,
                cs,
                is_closed,
                Some(&senses),
                use_gaps.then_some(gaps.as_slice()),
            )?;
            composites.push(comp);
            sources.push(from);

            // reset scratch arrays
            senses.clear();
            gaps.clear();
        }
    }

    // all done - empty input list
    *head = None;
    Ok(())
}

/// The parameters (this curve's, the other's) of the first intersection of `a`
/// with `b` (`GlobalCurveIntersect`, status ignored).
fn first_intersection(k: &Kernel, a: &Curve, b: &Curve, tol: f64) -> Result<(f64, f64)> {
    let ra = a.natural_interval();
    let rb = b.natural_interval();
    let opts = CurveIntersectOptions {
        handles: [Some(CornerHandle(0, ra)), Some(CornerHandle(1, rb))],
        analytic_handles: [Some(CornerHandle(2, ra)), Some(CornerHandle(3, rb))],
        ..CurveIntersectOptions::default()
    };
    let sols = ignored(a.global_curve_intersect(k, &ra, b, &rb, tol, &opts))?;
    let s = sols.as_ref().and_then(|s| s.get(0)).ok_or_else(|| {
        SolidError::invalid_input(
            OP_CORNER,
            "no chamfer intersection (upstream reads sSolutions[0])",
        )
    })?;
    Ok((s.start.parameters[0], s.start.parameters[1]))
}

/// `sm_CreateCorner`: the curves filling the corner between an offset ending at
/// `p1` (tangent `v1`) and the next one beginning at `p2` (tangent `v2`), for
/// `vertex_point` the original curves' common end.
///
/// - [`OffsetCornerType::LinearExtension`]: lines from `p1` to `p1 + t1 v1` and from
///   `p2 + t2 v2` to `p2`, where the extensions come closest (a line is missing when
///   its parameter is zero, e.g. a zero tangent).
/// - [`OffsetCornerType::FilletCorner`]: the quadratic arc about `vertex_point` from
///   `p1` through the angle to `p2` (in the plane of `p1 - vertex_point` and `v1`
///   when the two radius vectors are parallel).
/// - [`OffsetCornerType::LinearChamfer`]: the extension lines (the second from `p2`
///   outwards), and when both exist a chamfer line perpendicular to the direction
///   from `vertex_point` to the extensions' meeting point at `offset_distance` from
///   the vertex; the three are trimmed at their intersections (within
///   `xsect_tol_3d`).
///
/// # Errors
///
/// Those of the closest points (parallel extensions), the lines, the frame and
/// angle of the fillet, the arc and the trims; `InvalidInput` when a chamfer
/// intersection is missing; [`SolidError::Unported`] from the intersections.
pub fn create_corner(
    k: &Kernel,
    vertex_point: Point3,
    p1: Point3,
    v1: Vec3,
    p2: Point3,
    v2: Vec3,
    corner: OffsetCornerType,
    offset_distance: f64,
    xsect_tol_3d: f64,
) -> Result<CornerCurves> {
    // init output
    let mut out = CornerCurves::default();

    match corner {
        OffsetCornerType::LinearExtension => {
            // find linear extension xsect point - handle zero length tangents
            let (t1, t2) = extension_params(p1, v1, p2, v2)?;

            // when crV1 is zero length - no linear extension
            if !is_zero(t1) {
                let end1 = p1 + t1 * v1;
                out.curve1 = Some(Curve::from(BSplineCurve::create_line_segment(3, p1, end1)?));
            }

            // when crV2 is zero length - no linear extension
            if !is_zero(t2) {
                let end2 = p2 + t2 * v2;
                out.curve2 = Some(Curve::from(BSplineCurve::create_line_segment(3, end2, p2)?));
            }
        }
        OffsetCornerType::FilletCorner => {
            // Create a fillet in the corner.
            let sv1 = p1 - vertex_point;
            let sv2 = p2 - vertex_point;
            let cross = sv1.cross(sv2);

            // Handle the 180 degree case by using crV1 as the direction on the side
            // of the curve to keep.
            let [sx, sy, sz] = if cross.length_squared() < EFF_ZERO {
                sv1.make_unit_ortho_vectors(Some(v1))?
            } else {
                sv1.make_unit_ortho_vectors(Some(sv2))?
            };
            let angle = sz.ccw_angle_between(sv1, sv2)?.abs();
            let mut a2p = Axis2Placement::IDENTITY;
            // (status ignored upstream)
            let _ = a2p.set_canonical(vertex_point, sx, sy);
            let arc = BSplineCurve::create_circle_segment(
                3,
                &a2p,
                sv1.length(),
                0.0,
                angle * 180.0 / PI,
                NurbCircleParam::Quadratic,
            )?;
            out.curve1 = Some(Curve::from(arc));
        }
        OffsetCornerType::LinearChamfer => {
            // find linear extension xsect point - handle zero length tangents
            let (t1, t2) = extension_params(p1, v1, p2, v2)?;

            // Keep track of intersection between offset extensions
            let mut x_pnt = Vec3::UNDEF;

            let mut c1 = None;
            if !is_zero(t1) {
                let end1 = p1 + t1 * v1;
                c1 = Some(Curve::from(BSplineCurve::create_line_segment(3, p1, end1)?));
                x_pnt = end1;
            }

            let mut c2 = None;
            if !is_zero(t2) {
                let end2 = p2 + t2 * v2;
                c2 = Some(Curve::from(BSplineCurve::create_line_segment(3, p2, end2)?));
                x_pnt = end2;
            }

            // Both offset extensions need to exist to calculate chamfer
            let (mut c1, mut c2) = match (c1, c2) {
                (Some(a), Some(b)) => (a, b),
                (a, b) => {
                    out.curve1 = a;
                    out.curve2 = b;
                    return Ok(out);
                }
            };

            // create vector between vertex and extension intersection
            let vertex_to_x = (x_pnt - vertex_point).unitize_or_z();

            // the plane normal of the two extensions (status ignored upstream)
            let pair = [c1, c2];
            let (plane_normal, _) = compute_crvs_normal_written(k, &pair)?;
            [c1, c2] = pair;

            let chamfer_vector = vertex_to_x.cross(plane_normal);
            let chamfer_pt = vertex_point + offset_distance * vertex_to_x;

            // Now add and subtract along chamferVector
            let chamfer_start = chamfer_pt + offset_distance * chamfer_vector;
            let chamfer_end = chamfer_pt - offset_distance * chamfer_vector;
            let mut c3 = Curve::from(BSplineCurve::create_line_segment(
                3,
                chamfer_start,
                chamfer_end,
            )?);

            // trim off unnecessary pieces
            let range1 = c1.natural_interval();
            let range2 = c2.natural_interval();

            // Intersect the first offset with the chamfer; trim it
            let (s1, p31) = first_intersection(k, &c1, &c3, xsect_tol_3d)?;
            let mut trim1 = Extent1d::from_min_max(range1.min(), s1);
            c1.trim(k, &mut trim1, TrimMode::Notify)?;

            // Intersect the second offset with the chamfer; trim it
            let (s2, p32) = first_intersection(k, &c2, &c3, xsect_tol_3d)?;
            let mut trim2 = Extent1d::from_min_max(range2.min(), s2);
            c2.trim(k, &mut trim2, TrimMode::Notify)?;

            // Trim the chamfer
            let mut trim3 = Extent1d::new();
            if p31 < p32 {
                let _ = trim3.set_min_max(p31, p32);
            } else {
                let _ = trim3.set_min_max(p32, p31);
            }
            c3.trim(k, &mut trim3, TrimMode::Notify)?;

            out.curve1 = Some(c1);
            out.curve2 = Some(c2);
            out.curve3 = Some(c3);
        }
        OffsetCornerType::CurveExtension => {
            // No other corner cases implemented yet
            return Err(SolidError::curve(OP, CurveFailure::CornerByCurveExtension));
        }
    }
    Ok(out)
}

/// `sm_CurveClassify`: whether to keep the trimmed offset curve `trimmed_offset`.
/// With its `originator` (the offset map attribute's original curve), a curve whose
/// mid-parameter tangent opposes the originator's there is a bow tie (discard).
/// Otherwise the curve is discarded when its mid point is proved closer than
/// `offset_distance * (1 - SM_EFF_ZERO)` to any of `orig_curves` (minimum distance solves
/// within `offset_distance + 2 xsect_tol_3d`; the proof as `proved_closer` makes it with
/// the rounding of the solve's nearest point, a SolidCraft change for #18514; upstream
/// compares the solved distance alone).
///
/// # Errors
///
/// Those of the mid point evaluation and the point solves; [`SolidError::Unported`]
/// from the tangent evaluations (their other failures are ignored, as upstream).
pub fn curve_classify(
    k: &Kernel,
    trimmed_offset: &Curve,
    offset_distance: f64,
    xsect_tol_3d: f64,
    orig_curves: &[&Curve],
    originator: Option<&Curve>,
) -> Result<bool> {
    curve_classify_cached(
        k,
        trimmed_offset,
        offset_distance,
        xsect_tol_3d,
        orig_curves,
        originator,
        &mut OrigCurveCaches::default(),
    )
}

/// [`curve_classify`] with the original curves' caches kept in `caches` (see
/// [`OrigCurveCaches`]): a cache is built where a solve first needs it and reused by
/// later calls with the same original curves (a cache's handle is the curve's
/// natural interval, constant while the curve is).
pub fn curve_classify_cached(
    k: &Kernel,
    trimmed_offset: &Curve,
    offset_distance: f64,
    xsect_tol_3d: f64,
    orig_curves: &[&Curve],
    originator: Option<&Curve>,
    caches: &mut OrigCurveCaches,
) -> Result<bool> {
    if caches.0.len() < orig_curves.len() {
        caches.0.resize_with(orig_curves.len(), || None);
    }

    // locals
    let ivl = trimmed_offset.natural_interval();

    // Quick check of the mid point for being in a bow-tie.
    if let Some(orig) = originator {
        let mid = ivl.evaluate(0.5);
        let pv_this = ignored(trimmed_offset.evaluate(k, mid, 1, false, true))?.unwrap_or_default();
        let pv_orig = ignored(orig.evaluate(k, mid, 1, false, true))?.unwrap_or_default();
        let d_this = at(&pv_this, 1);
        let d_orig = at(&pv_orig, 1);
        if d_this.dot(d_orig) < 0.0 {
            return Ok(false);
        }
    }

    // Use something that is plenty big enough to cover numerical noise.
    let cutoff = offset_distance * (1.0 - EFF_ZERO);

    // For GlobalPointSolve:
    let min_dist = offset_distance + 2.0 * xsect_tol_3d;

    // drop the mid point onto every original curve
    let pnt = trimmed_offset.evaluate_point(k, ivl.evaluate(0.5))?;
    let samples = [pnt];

    for (orig, cache) in orig_curves.iter().zip(caches.0.iter_mut()) {
        for &p in &samples {
            let oi = orig.natural_interval();
            let opts = GlobalPointSolveOptions {
                target_distance: Some(min_dist),
                handle: Some(OrigHandle(oi)),
                ..GlobalPointSolveOptions::default()
            };
            let sols = orig.global_point_solve_cached(
                k,
                &oi,
                SolverOperation::Minimize,
                p,
                xsect_tol_3d,
                SolutionRequested::Single,
                &opts,
                cache,
            )?;
            if let Some(s) = sols.get(0) {
                let t = s.start.parameters.first().copied();
                if proved_closer(k, orig, t, p, s.start.solution_value, cutoff)? {
                    // Within offset distance of this curve.
                    return Ok(false);
                }
            }
        }
    }
    Ok(true)
}

/// Whether the point `p`, as given, is proved closer than upstream's `cutoff` (`offset
/// distance * (1 - SM_EFF_ZERO)`) to `orig`, given the point solve's nearest point on it at
/// parameter `t` and the solve's distance `solved` (SolidCraft change, #18514). The point of
/// `orig` at `t` (clamped to its natural interval) is evaluated again, and `p` is closer when
/// the distance between them, widened by its own rounding ([`certified::distance`]) and
/// twice the point's coordinate error ([`Curve::point_error_bound`]; a norm is within
/// `sqrt 3 < 2` times a coordinate's), stays below `cutoff`: that point lies on `orig`.
/// Where it is not proved, `p` is not taken as closer.
///
/// Upstream compares `solved` with `cutoff` alone. The mid point of a trimmed offset lies the
/// offset distance from its own curve, at its foot, up to the rounding of evaluating it, and
/// the rounding of that distance grows with the coordinates, not with the offset: about 1e-12
/// of an offset of 0.017 at 111 from the origin, past upstream's margin, so it dropped such
/// an offset at single offset distances. The bound is added to upstream's margin, so the
/// margin is never narrower than upstream's, and a piece inside by less than the bound,
/// which grows with the coordinates as the rounding does, is kept. `p`'s own rounding is
/// not in the bound (an offset curve has no point error bound): `p` is the point the piece
/// is built through. A curve kind with no point error bound
/// ([`Curve::point_error_bound`] is `None`: an offset or a composite, for one) keeps
/// upstream's test of `solved`, as does a solution with no parameter.
///
/// # Errors
///
/// Those of the point's evaluation.
pub fn proved_closer(
    k: &Kernel,
    orig: &Curve,
    t: Option<f64>,
    p: Point3,
    solved: f64,
    cutoff: f64,
) -> Result<bool> {
    let upstream = solved < cutoff;
    let Some(t) = t.map(|t| orig.natural_interval().clamp_value(t)) else {
        return Ok(upstream);
    };
    let Some(error) = orig.point_error_bound(t) else {
        return Ok(upstream);
    };
    let q = orig.evaluate_point(k, t)?;
    let d = certified::distance(p, q);
    let near = Bounded {
        value: d.value,
        bound: d.bound + 2.0 * error,
    };
    Ok(near.at_most(cutoff).is_yes())
}
