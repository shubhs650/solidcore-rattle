// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Complete finite maxima for identical native noncircular open ellipse arcs.
//!
//! Not upstream. A strict edge maximum has a zero first derivative and negative
//! second derivative. Interval exclusion covers the entire edge; strict endpoint
//! signs and a negative derivative enclose exactly one stationary maximum.
//! Deviations: a selected structural class replaces the incomplete search; at most
//! 4096 cells, depth 48 and 64 interval-Newton contractions. Endpoint/multiple-root ambiguity
//! refuses. Closed seams and distinct ellipse pairs remain outside this class.
pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_ellipse::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_ellipse::*;
pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_ellipse::*;
pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_ellipse::*;
use crate::methods::*;

use super::projected_pair::{
    bounded_domain, dot, norm_squared, project, square, sub, Candidate, Cell, Definition, Piece,
    Query,
};
use super::{Curve, CurveKind};
use crate::blend::fillet_section::certificate::curve_derivs_over;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::kernel::Kernel;
use crate::math::Vec3;

fn candidate_over(query: &Query<'_>, a: Piece, b: Piece) -> Result<MaximumCandidate> {
    let mut point = query.candidate(a.range.mid(), b.range.mid())?;
    for s in [a.range.lo, a.range.mid(), a.range.hi] {
        for t in [b.range.lo, b.range.mid(), b.range.hi] {
            let candidate = query.candidate(s, t)?;
            if candidate.upper > point.upper {
                point = candidate;
            }
        }
    }
    let mut objective = if a.range.lo == a.range.hi && b.range.lo == b.range.hi {
        Ivl::new(point.lower, point.upper)
    } else {
        let squared = query.bound(Cell { a, b, depth: 0 })?;
        if !finite(squared) {
            return Err(refused("root objective has no finite squared enclosure"));
        }
        squared.sqrt()
    };
    // Root isolation width is geometric. A second-order enclosure keeps its
    // remaining contribution explicit, rather than calling it point rounding.
    let [definition_a, definition_b] = &query.definitions;
    for (fixed, moving, fixed_definition, moving_definition) in [
        (a, b, definition_a, definition_b),
        (b, a, definition_b, definition_a),
    ] {
        if fixed.range.lo == fixed.range.hi && moving.range.lo < moving.range.hi {
            let (value, _) = fixed_definition.jet(fixed.range, fixed.knot)?;
            let taylor =
                edge_value_over(moving_definition, moving, value, query.normal, moving.range)?;
            objective = Ivl::new(objective.lo.max(taylor.lo), objective.hi.min(taylor.hi));
        }
    }
    if !finite(objective) {
        return Err(refused("finite maximum has no objective enclosure"));
    }
    Ok(MaximumCandidate { point, objective })
}

/// Complete finite local maxima for identical, regular noncircular projected
/// ellipses: strict corners, strict edge roots and opposite major-axis points.
/// Every unknown classification refuses; retention is a separate construction.
pub fn finite_candidates(query: &Query<'_>, domains: [Extent1d; 2]) -> Result<Vec<MaximumCandidate>> {
    let [ca, cb] = query.curves;
    let (CurveKind::Ellipse(ea), CurveKind::Ellipse(eb)) = (ca.kind(), cb.kind()) else {
        return Err(refused(
            "finite ellipse construction needs two native ellipses",
        ));
    };
    let [da, db] = &query.definitions;
    let (Definition::Nurbs(na), Definition::Nurbs(nb)) = (da, db) else {
        return Err(refused(
            "finite ellipse construction needs certified native forms",
        ));
    };
    if na.p != nb.p
        || na.n != nb.n
        || na.u != nb.u
        || na.pw != nb.pw
        || ea.position().origin() != eb.position().origin()
        || ea.position().x_axis() != eb.position().x_axis()
        || ea.position().y_axis() != eb.position().y_axis()
        || ea.x_radius() != eb.x_radius()
        || ea.y_radius() != eb.y_radius()
        || ea.inside_out() != eb.inside_out()
    {
        return Err(refused(
            "finite ellipse construction requires identical definitions",
        ));
    }
    let center = projected_frame(ca, da, query.normal)?;
    let [ia, ib] = domains;
    if !(ia.min() < ia.max() && ib.min() < ib.max()) {
        return Err(refused(
            "finite ellipse construction needs positive-length domains",
        ));
    }
    let fixed_piece = |t| Piece {
        range: Ivl::from(t),
        knot: None,
    };
    let mut maxima = Vec::new();
    // Equal native parameters on identical curves have zero separation and
    // cannot maximize a nondegenerate pair of positive-length intervals.
    for (s, lower_a) in [(ia.min(), true), (ia.max(), false)] {
        for (t, lower_b) in [(ib.min(), true), (ib.max(), false)] {
            if s == t {
                continue;
            }
            let a = fixed_piece(s);
            let b = fixed_piece(t);
            let ga = inward_derivative(query, a, b, true, lower_a)?;
            let gb = inward_derivative(query, a, b, false, lower_b)?;
            if ga.lo > 0.0 || gb.lo > 0.0 {
                continue;
            }
            if strict_inward(ga)? && strict_inward(gb)? {
                maxima.push(candidate_over(query, a, b)?);
            }
        }
    }
    let mut visited = 0;
    for (first, fixed_t, lower) in [
        (true, ia.min(), true),
        (true, ia.max(), false),
        (false, ib.min(), true),
        (false, ib.max(), false),
    ] {
        let (fixed_definition, moving_definition, moving_domain) =
            if first { (da, db, ib) } else { (db, da, ia) };
        let (fixed, _) = fixed_definition.jet(Ivl::from(fixed_t), None)?;
        for root in roots_over(query, moving_definition, moving_domain, fixed, &mut visited)? {
            let moving = Piece {
                range: root.root.parameter,
                knot: root.piece.knot,
            };
            let fixed = fixed_piece(fixed_t);
            let (a, b) = if first {
                (fixed, moving)
            } else {
                (moving, fixed)
            };
            if strict_inward(inward_derivative(query, a, b, first, lower)?)? {
                maxima.push(candidate_over(query, a, b)?);
            }
        }
    }
    // For an ellipse with distinct Gram eigenvalues, center-distance maxima
    // are its two major-axis points. Distinct opposite ones are precisely the
    // interior pair maxima; minor-axis antipodes are pair-objective saddles.
    let a_roots = roots_over(query, da, ia, center, &mut visited)?;
    let b_roots = roots_over(query, db, ib, center, &mut visited)?;
    let normal = V3::from_vec3(query.normal);
    for a in a_roots {
        for b in &b_roots {
            query.kernel.check_cancelled(OP)?;
            visited += 1;
            if visited > MAX_CELLS {
                return Err(refused("finite ellipse root-pair budget exhausted"));
            }
            let pa = Piece {
                range: a.root.parameter,
                knot: a.piece.knot,
            };
            let pb = Piece {
                range: b.root.parameter,
                knot: b.piece.knot,
            };
            let (va, _) = da.jet(pa.range, pa.knot)?;
            let (vb, _) = db.jet(pb.range, pb.knot)?;
            let alignment = dot(
                project(sub(va, center), normal),
                project(sub(vb, center), normal),
            );
            if finite(alignment) && alignment.lo > 0.0 {
                continue;
            }
            if !(finite(alignment) && alignment.hi < 0.0) {
                return Err(refused(
                    "major-axis roots have unresolved opposite correspondence",
                ));
            }
            maxima.push(candidate_over(query, pa, pb)?);
            if maxima.len() > MAX_CELLS {
                return Err(refused("finite ellipse candidate budget exhausted"));
            }
        }
    }
    if maxima.is_empty() {
        return Err(refused(
            "nonempty ellipse domain has no certified finite maximum",
        ));
    }
    Ok(maxima)
}

/// Construct the complete finite maximum set before applying caller retention.
/// A root representative must enclose its root objective using only its own
/// point arithmetic interval; unresolved geometry is never retention slack.
pub fn solve<O: SolutionObject>(
    kernel: &Kernel,
    curves: [&Curve; 2],
    intervals: [Extent1d; 2],
    normal: Vec3,
    tolerance: f64,
    handles: [Option<O>; 2],
    target: Option<f64>,
) -> Result<SolutionArray<O>> {
    kernel.check_cancelled(OP)?;
    if !(tolerance.is_finite()
        && tolerance >= 0.0
        && normal.x.is_finite()
        && normal.y.is_finite()
        && normal.z.is_finite())
        || target.is_some_and(|value| !value.is_finite())
    {
        return Err(refused(
            "finite ellipse query needs finite retention and projection",
        ));
    }
    let [a, b] = curves;
    let [ia, ib] = intervals;
    let domains = [bounded_domain(a, ia)?, bounded_domain(b, ib)?];
    let [da, db] = domains;
    let query = Query {
        kernel,
        curves,
        normal,
        definitions: [Definition::of(a, da)?, Definition::of(b, db)?],
    };
    let maxima = finite_candidates(&query, domains)?;
    let lower = maxima
        .iter()
        .map(|maximum| maximum.point.lower)
        .fold(target.map_or(0.0, f64::abs), f64::max);
    let exclude = (Ivl::from(lower) - Ivl::from(tolerance)).lo;
    let mut retained = Vec::new();
    for maximum in maxima {
        // A certified root-objective bound can exclude an entire local maximum
        // from the retention band before constructing its rounded representative.
        // It never permits a coarse representative to be returned.
        if maximum.objective.hi < exclude {
            continue;
        }
        let candidate = maximum.point;
        if maximum.objective.hi > candidate.upper {
            return Err(refused(
                "isolated root objective exceeds its representative enclosure",
            ));
        }
        if let Some(target) = target {
            let cutoff = Ivl::from(target.abs()) - Ivl::from(tolerance);
            if candidate.upper < cutoff.lo {
                continue;
            }
            if candidate.lower < cutoff.hi {
                return Err(refused(
                    "ellipse maximum straddles the external incumbent cutoff",
                ));
            }
        }
        retained.push(candidate);
    }
    // Each retained point encloses its root objective above. The shared
    // accumulator verifies the returned set covers every retained point bound.
    super::projected_pair_all::accumulate(&query, retained, tolerance, handles)
}
