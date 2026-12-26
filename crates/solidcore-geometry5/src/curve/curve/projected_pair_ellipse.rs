// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_ellipse` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_ellipse::*;

use super::projected_pair::dot;
use super::projected_pair::norm_squared;
use super::projected_pair::project;
use super::projected_pair::square;
use super::projected_pair::sub;
use super::projected_pair::Candidate;
use super::projected_pair::Cell;
use super::projected_pair::Definition;
use super::projected_pair::Piece;
use crate::blend::fillet_section::certificate::curve_derivs_over;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::math::Vec3;

/// Half the first and second derivatives of the squared projected edge distance.
pub fn edge_jet(
    definition: &Definition<'_>,
    piece: Piece,
    fixed: V3<Ivl>,
    normal: Vec3,
    parameter: Ivl,
) -> Result<(Ivl, Ivl)> {
    let Definition::Nurbs(net) = definition else {
        return Err(refused(
            "ellipse edge needs its certified native rational definition",
        ));
    };
    let jet = curve_derivs_over(net, parameter, 2, piece.knot)?;
    let point = *jet
        .first()
        .ok_or_else(|| refused("missing edge point enclosure"))?;
    let first = *jet
        .get(1)
        .ok_or_else(|| refused("missing edge tangent enclosure"))?;
    let second = *jet
        .get(2)
        .ok_or_else(|| refused("missing edge curvature enclosure"))?;
    let n = V3::from_vec3(normal);
    let delta = project(sub(point, fixed), n);
    let first = project(first, n);
    let second = project(second, n);
    Ok((dot(delta, first), dot(first, first) + dot(delta, second)))
}

/// Objective enclosure on a root bracket. Its geometric remainder stays in the
/// bound: only a separately evaluated point interval may supply rounding slack.
pub fn edge_value_over(
    definition: &Definition<'_>,
    piece: Piece,
    fixed: V3<Ivl>,
    normal: Vec3,
    range: Ivl,
) -> Result<Ivl> {
    let midpoint = range.mid();
    let (point, _) = definition.jet(Ivl::from(midpoint), piece.knot)?;
    let projected_delta = project(sub(point, fixed), V3::from_vec3(normal));
    let at_midpoint = norm_squared(projected_delta);
    let (first, _) = edge_jet(definition, piece, fixed, normal, Ivl::from(midpoint))?;
    let (_, second) = edge_jet(definition, piece, fixed, normal, range)?;
    let delta = range - Ivl::from(midpoint);
    let squared_delta = Ivl::checked(delta.mig() * delta.mig(), delta.mag() * delta.mag());
    let linear = Ivl::from(2.0) * first * delta;
    let quadratic = second * squared_delta;
    let original = at_midpoint + linear + quadratic;
    // The same exact Taylor terms, still outward rounded, can be grouped
    // before the final large sum. This avoids rounding the full metric again
    // merely to add a tiny geometric remainder; no remainder is discarded and
    // the feasible point's independently computed interval is never enlarged.
    let mut components = [
        square(projected_delta.x),
        square(projected_delta.y),
        square(projected_delta.z),
    ];
    components.sort_by(|a, b| a.mag().total_cmp(&b.mag()));
    let [small, middle, large] = components;
    let grouped = (((small + linear) + quadratic) + middle) + large;
    let squared = Ivl::new(original.lo.max(grouped.lo), original.hi.min(grouped.hi));
    if !finite(squared) {
        return Err(refused(
            "root Taylor enclosures have no finite intersection",
        ));
    }
    let value = squared.sqrt();
    if !finite(value) {
        return Err(refused("root objective has no finite Taylor enclosure"));
    }
    Ok(value)
}
