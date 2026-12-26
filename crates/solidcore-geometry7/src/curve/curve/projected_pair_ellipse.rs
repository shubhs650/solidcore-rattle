// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_ellipse` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_ellipse::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_ellipse::*;
pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_ellipse::*;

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

pub fn roots_over(
    query: &Query<'_>,
    definition: &Definition<'_>,
    domain: Extent1d,
    fixed: V3<Ivl>,
    visited: &mut usize,
) -> Result<Vec<RootPiece>> {
    let mut roots = Vec::new();
    for piece in definition.pieces(domain)? {
        if piece.range.lo == piece.range.hi {
            continue;
        }
        for root in isolate_with_budget(
            query.kernel,
            piece.range,
            |t| edge_jet(definition, piece, fixed, query.normal, t),
            visited,
        )? {
            roots.push(RootPiece { piece, root });
        }
    }
    Ok(roots)
}

pub fn inward_derivative(
    query: &Query<'_>,
    a: Piece,
    b: Piece,
    first: bool,
    lower: bool,
) -> Result<Ivl> {
    let [da, db] = &query.definitions;
    let (pa, va) = da.jet(a.range, a.knot)?;
    let (pb, vb) = db.jet(b.range, b.knot)?;
    let n = V3::from_vec3(query.normal);
    let delta = project(sub(pa, pb), n);
    let direction = if first {
        project(va, n)
    } else {
        project(vb, n)
    };
    let sign = if first == lower { 1.0 } else { -1.0 };
    Ok(dot(delta, direction) * Ivl::from(sign))
}
