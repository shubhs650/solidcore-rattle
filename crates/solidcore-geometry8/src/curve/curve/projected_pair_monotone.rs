// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_monotone` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_monotone::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_monotone::*;
pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_monotone::*;
pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_monotone::*;
use crate::methods::*;

use super::projected_pair::{bounded_domain, project, Definition, Piece, Query};
use super::{Curve, CurveKind};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::kernel::Kernel;
use crate::math::Vec3;

/// Construct complete finite All maxima after certifying coordinate monotonicity.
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
    if !supports(curves, intervals) {
        return Err(refused(
            "query is outside the identical single-span native NURBS class",
        ));
    }
    if !(tolerance.is_finite()
        && tolerance >= 0.0
        && normal.x.is_finite()
        && normal.y.is_finite()
        && normal.z.is_finite())
        || target.is_some_and(|value| !value.is_finite())
    {
        return Err(refused("monotone maximum needs finite options"));
    }
    let [ca, cb] = curves;
    let [ia, ib] = intervals;
    let da = bounded_domain(ca, ia)?;
    let db = bounded_domain(cb, ib)?;
    let query = Query {
        kernel,
        curves,
        normal,
        definitions: [Definition::of(ca, da)?, Definition::of(cb, db)?],
    };
    let pieces = certify(&query, [da, db])?;
    super::projected_pair_all::construct(
        &query,
        pieces,
        tolerance,
        handles,
        target,
        |_, pieces, s, t| Ok(corner_maximum(pieces, s, t)),
    )
}
