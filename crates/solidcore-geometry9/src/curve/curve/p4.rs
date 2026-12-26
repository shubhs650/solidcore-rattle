// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p4::*;
pub(crate) use ::solidcore_geometry6::curve::curve::p4::*;
pub(crate) use ::solidcore_geometry8::curve::curve::p4::*;
use crate::methods::*;

#[cfg(doc)]
use crate::curve::curve::p2::FindCurveDistanceExtrema;
use crate::curve::curve::p2::{
    at, unitize_tangent, Curve, CurveEvaluate, CurveKind, CurvePropertyType,
};
use crate::curve::curve::p3::{charge_query_work, eval_n};
use crate::curve::ellipse::Ellipse;
use crate::curve::line::Line;
use crate::error::curve::{CurveFailure, FunctionGap, PropertyOption};
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::{labels, AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue};
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::PolarBox;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, is_zero, tol3d};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, max4, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, UNDEF_DOUBLE};
use crate::surface::plane::Plane;
use crate::surface::surface::Surface;

/// Start, end and mid point of `curve` over its natural interval (statuses ignored);
/// `None` when one cannot be evaluated (the fork's chain then links nothing to that
/// curve, tangency-labs/smlib 8311f8e).
fn ends_and_mid(k: &Kernel, curve: &Curve) -> Result<Option<(Point3, Point3, Point3)>> {
    let domain = curve.natural_interval();
    let Some(start) = point_or_none(k, curve, domain.min())? else {
        return Ok(None);
    };
    let Some(end) = point_or_none(k, curve, domain.max())? else {
        return Ok(None);
    };
    let Some(mid) = point_or_none(k, curve, domain.evaluate(0.5))? else {
        return Ok(None);
    };
    Ok(Some((start, end, mid)))
}

/// Orders `curves` (any order and direction, `None` entries skipped) into head to
/// tail chains whose matching end points are less than `sqrt(tol*tol)` apart,
/// reversing curves as needed; with `delete_duplicates`, a curve whose start, end and
/// mid points match the chain end it would join is deleted and removed from the list
/// (`SmCurve::FixChainCurvesList`). An O(n^2) scan: each chain starts with the first
/// unused curve and grows at either end by the closest matching link until none is
/// left.
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluators.
pub fn fix_chain_curves_list(
    k: &Kernel,
    mut curves: Vec<Option<Curve>>,
    tol: f64,
    delete_duplicates: bool,
) -> Result<ChainedCurves> {
    // prepare output
    let mut chain_starts = Vec::new();

    // locals
    let mut chained: Vec<Curve> = Vec::new();
    let mut origin: Vec<usize> = Vec::new();
    let mut deleted = 0usize;
    let dtol2 = tol * tol; // length squared for point equality, else new chain

    // for every input curve - look for a new chain start
    for kk in 0..curves.len() {
        // skip NULL curves
        let Some(c0) = curves.get_mut(kk).and_then(Option::take) else {
            continue;
        };

        // remember where this next chain begins
        let loop_start = chained.len(); // will be 0 on 1st iteration
        chain_starts.push(loop_start);

        // last link Min(start), Max(end), and Mid(mid_start, mid_end) points
        let ends0 = ends_and_mid(k, &c0)?;

        // move the curve into the growing chained array
        chained.push(c0);
        origin.push(kk);

        // (with the opt-in fix a chain start that cannot be evaluated stays alone)
        let Some((mut start_point, mut end_point, mut mid_start_point)) = ends0 else {
            continue;
        };
        let mut mid_end_point = mid_start_point;

        loop {
            // REDOLOOP: persistent locals for the following scan
            let mut dist2 = BIG_DOUBLE;
            let mut case = 0u8;
            let mut next = Link::None;
            let mut tmp_start_pt = Vec3::UNDEF;
            let mut tmp_end_pt = Vec3::UNDEF;
            let mut tmp_mid_start_pt = Vec3::UNDEF;
            let mut tmp_mid_end_pt = Vec3::UNDEF;

            // for every curve - look for next link to chain at start or end
            for j in 0..curves.len() {
                // skip links already used in a chain
                let Some(c1) = curves.get(j).and_then(Option::as_ref) else {
                    continue;
                };

                // next link Min(start1), Max(end1) and Mid(mid) points (with the opt-in
                // fix a curve that cannot be evaluated links nothing)
                let Some((start_point1, end_point1, mid_point)) = ends_and_mid(k, c1)? else {
                    continue;
                };

                let d_s1e = (start_point1 - end_point).length_squared();
                let d_e1e = (end_point1 - end_point).length_squared();
                let d_e1s = (end_point1 - start_point).length_squared();
                let d_s1s = (start_point1 - start_point).length_squared();

                // delete this curve and remove it from the list too
                let mut delete = |curves: &mut [Option<Curve>]| {
                    if curves.get_mut(j).and_then(Option::take).is_some() {
                        deleted += 1;
                    }
                };

                // when links connects 1 of 4, (ThisLinkStart == LastLinkEnd to tol2)
                if d_s1e < dtol2 && d_s1e < dist2 {
                    // when deleting duplicates and next link is a duplicate
                    if delete_duplicates
                        && d_e1s < dtol2
                        && (mid_end_point - mid_point).length_squared() < dtol2
                    {
                        delete(&mut curves);
                        continue;
                    }
                    // add link to end
                    case = 1;
                    dist2 = d_s1e;
                    next = Link::Index(j);
                    tmp_end_pt = end_point1;
                    tmp_mid_end_pt = mid_point;
                }

                // when links connects 2 of 4, (ThisLinkEnd == LastLinkEnd to tol2)
                if d_e1e < dtol2 && d_e1e < dist2 {
                    if delete_duplicates
                        && d_s1s < dtol2
                        && (mid_end_point - mid_point).length_squared() < dtol2
                    {
                        delete(&mut curves);
                        continue;
                    }
                    // Reverse link and add to end
                    case = 2;
                    dist2 = d_e1e;
                    next = Link::Index(j);
                    tmp_end_pt = start_point1;
                    tmp_mid_end_pt = mid_point;
                }

                // when links connects 3 of 4, (ThisLinkEnd == LastLinkStart to tol2)
                if d_e1s < dtol2 && d_e1s < dist2 {
                    if delete_duplicates
                        && d_s1e < dtol2
                        && (mid_start_point - mid_point).length_squared() < dtol2
                    {
                        delete(&mut curves);
                        continue;
                    }
                    // insert link before start
                    case = 3;
                    dist2 = d_e1s;
                    next = Link::Index(j);
                    tmp_start_pt = start_point1;
                    tmp_mid_start_pt = mid_point;
                }

                // when links connects 4 of 4, (ThisLinkStart == LastLinkStart to tol2)
                if d_s1s < dtol2 && d_s1s < dist2 {
                    if delete_duplicates
                        && d_e1e < dtol2
                        && (mid_start_point - mid_point).length_squared() < dtol2
                    {
                        delete(&mut curves);
                    } else {
                        // reverse and insert at start
                        case = 4;
                        dist2 = d_s1s;
                        next = Link::Index(j);
                        tmp_start_pt = end_point1;
                        tmp_mid_start_pt = mid_point;
                    }
                }
            } // end iter j looking for next curve link to add to current chain

            // If we found a link, handle as needed, or start new chain
            if case == 0 {
                break;
            }
            let Link::Index(idx) = next else {
                // (a case is set only with a link)
                return Err(SolidError::InvalidInput {
                    operation: OP_CHAIN,
                    reason: "a link case without a link",
                });
            };
            let mut next_crv =
                curves
                    .get_mut(idx)
                    .and_then(Option::take)
                    .ok_or(SolidError::InvalidInput {
                        operation: OP_CHAIN,
                        reason: "chosen link already used",
                    })?;
            match case {
                1 => {
                    chained.push(next_crv);
                    origin.push(idx);
                    end_point = tmp_end_pt;
                    mid_end_point = tmp_mid_end_pt;
                }
                2 => {
                    let domain1 = next_crv.natural_interval();
                    if !reverse_ignored(k, &mut next_crv, &domain1)? {
                        // (opt-in: a curve that cannot be reversed ends the chain and
                        // stays in the list)
                        if let Some(slot) = curves.get_mut(idx) {
                            *slot = Some(next_crv);
                        }
                        break;
                    }
                    chained.push(next_crv);
                    origin.push(idx);
                    end_point = tmp_end_pt;
                    mid_end_point = tmp_mid_end_pt;
                }
                3 => {
                    chained.insert(loop_start, next_crv);
                    origin.insert(loop_start, idx);
                    start_point = tmp_start_pt;
                    mid_start_point = tmp_mid_start_pt;
                }
                _ => {
                    let domain1 = next_crv.natural_interval();
                    if !reverse_ignored(k, &mut next_crv, &domain1)? {
                        // (opt-in: as case 2)
                        if let Some(slot) = curves.get_mut(idx) {
                            *slot = Some(next_crv);
                        }
                        break;
                    }
                    chained.insert(loop_start, next_crv);
                    origin.insert(loop_start, idx);
                    start_point = tmp_start_pt;
                    mid_start_point = tmp_mid_start_pt;
                }
            }
            // if done with link, start j over since we may have stepped over next link.
        }
    } // end iter kk looking for an available start chain curve

    // all done
    Ok(ChainedCurves {
        curves: chained,
        chain_starts,
        origin,
        deleted,
    })
}

/// `ReverseParameterization(domain, domain)` with its status ignored; `false` when it
/// failed (the fork then ends the chain, tangency-labs/smlib 8311f8e).
fn reverse_ignored(k: &Kernel, curve: &mut Curve, domain: &Extent1d) -> Result<bool> {
    Ok(ignored(curve.reverse_parameterization(k, domain))?.is_some())
}

/// `SmCurve::HasPlaneCrossings`: whether the curve crosses one of `planes` (a point
/// intersection off the curve ends, or a range that is not the whole curve).
///
/// The status of `GlobalCurveIntersect` is ignored upstream (no `SER`): a failed
/// intersection leaves no solutions, so the plane is not crossed. The fork answers
/// `TRUE` then, as a crossing cannot be ruled out (tangency-labs/smlib 8311f8e).
///
/// # Errors
///
/// [`SolidError::Unported`] from [`Surface::global_curve_intersect`].
pub fn has_plane_crossings(k: &Kernel, curve: &Curve, planes: &[Plane]) -> Result<bool> {
    // locals
    let ivl = curve.natural_interval();

    // for every plane
    for plane in planes {
        // find all Curve/Plane intersections
        // (status ignored upstream: an error leaves the solution array empty; as the
        // fork a crossing cannot be ruled out then, tangency-labs/smlib 8311f8e)
        let Some(solutions) = ignored(plane_global_curve_intersect(
            k, plane, curve, &ivl, EFF_ZERO,
        ))?
        else {
            return Ok(true);
        };

        // for every solution - classify the intersection
        for (solution_type, start, end) in &solutions {
            let s0 = start.parameters.first().copied().unwrap_or(0.0);
            let e0 = end.parameters.first().copied().unwrap_or(0.0);
            // when curve intersections mark Curve/DiscontinuityPlane crossings
            if (*solution_type == SolutionType::SingleValue
                && !ivl.is_value_on_boundary(s0, EFF_ZERO).0)
                || (*solution_type == SolutionType::RangeOfValues
                    && (!ivl.is_value_on_boundary(s0, EFF_ZERO).0
                        || !ivl.is_value_on_boundary(e0, EFF_ZERO).0))
            {
                return Ok(true);
            }
        }
    }

    // arrive here when the curve does NOT cross any of the input planes
    Ok(false)
}

/// `pPlane->GlobalCurveIntersect(pPlane->GetNaturalUVDomain(), curve, ivl, tol)`:
/// the solutions' types, starts and ends.
pub fn plane_global_curve_intersect(
    k: &Kernel,
    plane: &Plane,
    curve: &Curve,
    ivl: &Extent1d,
    tol: f64,
) -> Result<Vec<(SolutionType, SolutionEnd, SolutionEnd)>> {
    let surface = Surface::from(plane.clone());
    let sols = surface.global_curve_intersect::<PlaneHandle>(
        k,
        [
            PlaneHandle::Curve(curve.natural_interval()),
            PlaneHandle::Plane(surface.natural_uv_domain_with_nurb(k)?),
        ],
        &surface.natural_uv_domain_with_nurb(k)?,
        curve,
        ivl,
        tol,
    )?;
    Ok(sols
        .as_slice()
        .iter()
        .map(|s| (s.solution_type, s.start, s.end))
        .collect())
}
