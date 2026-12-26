// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_ellipse` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_ellipse::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_ellipse::*;

use super::projected_pair::bounded_domain;
use super::projected_pair::dot;
use super::projected_pair::norm_squared;
use super::projected_pair::project;
use super::projected_pair::square;
use super::projected_pair::sub;
use super::projected_pair::Candidate;
use super::projected_pair::Cell;
use super::projected_pair::Definition;
use super::projected_pair::Piece;
use super::{Curve, CurveKind};
use crate::blend::fillet_section::certificate::curve_derivs_over;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::kernel::Kernel;
use crate::math::Vec3;

/// Select identical native noncircular open ellipse arcs before proof.
/// Projection degeneracy, traversal and root ambiguity remain typed refusals.
pub fn supports(curves: [&Curve; 2], intervals: [Extent1d; 2]) -> bool {
    let [a, b] = curves;
    let (CurveKind::Ellipse(ea), CurveKind::Ellipse(eb)) = (a.kind(), b.kind()) else {
        return false;
    };
    let (Some(na), Some(nb)) = (ea.base().gw_nurb(), eb.base().gw_nurb()) else {
        return false;
    };
    let span = ea.step_interval().length();
    span.is_finite()
        && span > 0.0
        && span < 360.0
        && ea.step_interval() == eb.step_interval()
        && ea.x_radius() != ea.y_radius()
        && ea.x_radius() == eb.x_radius()
        && ea.y_radius() == eb.y_radius()
        && ea.position().origin() == eb.position().origin()
        && ea.position().x_axis() == eb.position().x_axis()
        && ea.position().y_axis() == eb.position().y_axis()
        && ea.inside_out() == eb.inside_out()
        && ea.base().dim() == eb.base().dim()
        && na.degree() == 2
        && nb.degree() == 2
        && na.knots() == nb.knots()
        && na.cpts() == nb.cpts()
        && curves.into_iter().zip(intervals).all(|(curve, interval)| {
            bounded_domain(curve, interval).is_ok_and(|domain| domain.min() < domain.max())
        })
}

/// Establish the regular noncircular projected conic needed by the finite
/// interior-candidate theorem. `definition` must come from `Definition::of`
/// for this same immutable curve, which already proves its analytic exact class.
pub fn projected_frame(curve: &Curve, definition: &Definition<'_>, normal: Vec3) -> Result<V3<Ivl>> {
    let (CurveKind::Ellipse(ellipse), Definition::Nurbs(net)) = (curve.kind(), definition) else {
        return Err(refused(
            "finite ellipse enumeration requires a native ellipse",
        ));
    };
    if net.p != 2 || net.n > MAX_CELLS {
        return Err(refused(
            "finite ellipse enumeration requires bounded quadratic native pieces",
        ));
    }
    let domain = curve.natural_interval();
    // A conic identity on separate pieces does not prove they meet. For
    // quadratic positive-weight NURBS, internal multiplicity <=2 guarantees
    // C0 continuity; a full-multiplicity internal break must refuse.
    if net.u.windows(3).any(|run| match run {
        [a, _, c] => a == c && domain.min() < *a && *a < domain.max(),
        _ => false,
    }) {
        return Err(refused("ellipse form has a discontinuous internal knot"));
    }
    let center = ellipse.position().origin();
    let x = ellipse.position().x_axis();
    let y = if ellipse.inside_out() {
        -ellipse.position().y_axis()
    } else {
        ellipse.position().y_axis()
    };
    let sweep = crate::surface::implicit::conic_turn(
        ellipse.base(),
        center,
        x,
        y,
        ellipse.x_radius(),
        ellipse.y_radius(),
    )?
    .ok_or_else(|| refused("ellipse form has no regular nonreversing traversal certificate"))?;
    if !(sweep > 0.0 && sweep < 360.0) {
        return Err(refused(
            "ellipse form has no regular open-arc coverage certificate",
        ));
    }
    let scaled = |axis: Vec3, radius: f64| {
        let r = Ivl::from(radius);
        V3 {
            x: Ivl::from(axis.x) * r,
            y: Ivl::from(axis.y) * r,
            z: Ivl::from(axis.z) * r,
        }
    };
    let n = V3::from_vec3(normal);
    let a = project(scaled(x, ellipse.x_radius()), n);
    let b = project(scaled(y, ellipse.y_radius()), n);
    let aa = dot(a, a);
    let ab = dot(a, b);
    let bb = dot(b, b);
    let determinant = aa * bb - ab * ab;
    let difference = aa - bb;
    let discriminant = difference * difference + Ivl::from(4.0) * ab * ab;
    if !(finite(determinant)
        && finite(discriminant)
        && determinant.lo > 0.0
        && discriminant.lo > 0.0)
    {
        return Err(refused(
            "projected ellipse is degenerate, circular or unresolved",
        ));
    }
    Ok(V3::from_vec3(center))
}

pub fn isolate_with_budget(
    kernel: &Kernel,
    initial: Ivl,
    evaluate: impl Fn(Ivl) -> Result<(Ivl, Ivl)>,
    visited: &mut usize,
) -> Result<Vec<EdgeMaximum>> {
    if !(finite(initial) && initial.lo < initial.hi) {
        return Err(refused(
            "edge parameter domain is not finite and increasing",
        ));
    }
    let mut todo = vec![(initial, 0_usize)];
    let mut maxima = Vec::new();
    while let Some((range, depth)) = todo.pop() {
        kernel.check_cancelled(OP)?;
        *visited += 1;
        if *visited > MAX_CELLS {
            return Err(refused("edge stationary-root cell budget exhausted"));
        }
        let (value, derivative) = evaluate(range)?;
        if !(finite(value) && finite(derivative)) {
            return Err(refused("edge stationary function has no finite enclosure"));
        }
        // Nonzero first derivative excludes stationarity. Positive second
        // derivative excludes a local maximum even if a minimum root is present.
        if value.lo > 0.0 || value.hi < 0.0 || derivative.lo > 0.0 {
            continue;
        }
        if derivative.hi < 0.0 {
            let (left, _) = evaluate(Ivl::from(range.lo))?;
            let (right, _) = evaluate(Ivl::from(range.hi))?;
            if !(finite(left) && finite(right)) {
                return Err(refused("edge endpoint derivative has no finite enclosure"));
            }
            if left.hi < 0.0 || right.lo > 0.0 {
                continue;
            }
            if left.lo > 0.0 && right.hi < 0.0 {
                maxima.push(EdgeMaximum {
                    parameter: contract(range, &evaluate)?,
                    #[cfg(feature = "test-support")]
                    original_bracket: range,
                });
                continue;
            }
        }
        let mid = range.mid();
        if depth >= MAX_DEPTH || !(range.lo < mid && mid < range.hi) {
            return Err(refused(
                "edge stationary root or endpoint identity is unresolved",
            ));
        }
        todo.push((Ivl::new(mid, range.hi), depth + 1));
        todo.push((Ivl::new(range.lo, mid), depth + 1));
    }
    Ok(maxima)
}
