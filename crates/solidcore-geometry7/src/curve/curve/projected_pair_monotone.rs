// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Complete projected maxima for identical coordinate-monotone NURBS definitions.
//!
//! Not upstream. If each projected coordinate is monotone with a fixed sign,
//! increasing the separation of ordered parameters increases every coordinate
//! difference. Thus only opposite rectangle corners can be constrained maxima.
//! The proof uses whole-interval derivative enclosures, never sampled signs.
//! Deviations: one continuous union knot span; at most 4,096 interval visits and
//! depth 20 for sign certification. Uncertain signs or nonisolated sets refuse.
pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_monotone::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_monotone::*;
pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_monotone::*;

use super::projected_pair::{bounded_domain, project, Definition, Piece, Query};
use super::{Curve, CurveKind};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::kernel::Kernel;
use crate::math::Vec3;

/// Prove identical native NURBS definitions and fixed nonzero derivative signs
/// for every nonvanishing projected coordinate over the interval union.
/// Unresolved signs refuse when the subdivision depth or visit budget is spent.
pub fn certify(query: &Query<'_>, domains: [Extent1d; 2]) -> Result<[Piece; 2]> {
    let [a, b] = &query.definitions;
    let (Definition::Nurbs(na), Definition::Nurbs(nb)) = (a, b) else {
        return Err(refused(
            "monotone enumeration needs identical NURBS definitions",
        ));
    };
    if na.p != nb.p || na.n != nb.n || na.u != nb.u || na.pw != nb.pw {
        return Err(refused("the two exact NURBS definitions differ"));
    }
    let [da, db] = domains;
    let union = Extent1d::from_min_max(da.min().min(db.min()), da.max().max(db.max()));
    let union_piece = one_piece(a, union)?;
    let normal = query.normal;
    if normal == Vec3::ZERO {
        return Err(refused("zero projection has a nonisolated maximum set"));
    }
    // A row of n cross (v cross n) is identically zero when n is parallel to
    // that coordinate axis. This exact algebraic zero needs no numerical sign.
    let zero_rows = [
        normal.y == 0.0 && normal.z == 0.0,
        normal.x == 0.0 && normal.z == 0.0,
        normal.x == 0.0 && normal.y == 0.0,
    ];
    let mut signs = [0_i8; 3];
    let mut pending = vec![(union_piece.range, 0_usize)];
    let mut visits = 0;
    while let Some((range, depth)) = pending.pop() {
        query.kernel.check_cancelled(OP)?;
        visits += 1;
        if visits > MAX_VISITS {
            return Err(refused("monotone sign proof exhausted its interval budget"));
        }
        let (_, derivative) = a.jet(range, union_piece.knot)?;
        let projected = project(derivative, V3::from_vec3(normal));
        let mut unresolved = false;
        for ((enclosure, zero), sign) in [projected.x, projected.y, projected.z]
            .into_iter()
            .zip(zero_rows)
            .zip(signs.iter_mut())
        {
            if zero {
                continue;
            }
            if !(enclosure.lo.is_finite() && enclosure.hi.is_finite()) {
                return Err(refused("projected derivative has no finite enclosure"));
            }
            let direction = if enclosure.lo > 0.0 {
                1
            } else if enclosure.hi < 0.0 {
                -1
            } else {
                0
            };
            if direction == 0 {
                unresolved = true;
            } else if *sign != 0 && *sign != direction {
                return Err(refused("a projected coordinate derivative changes sign"));
            } else {
                *sign = direction;
            }
        }
        if unresolved {
            let mid = range.mid();
            if depth == MAX_DEPTH || !(range.lo < mid && mid < range.hi) {
                return Err(refused("projected coordinate signs remain unresolved"));
            }
            pending.push((Ivl::new(mid, range.hi), depth + 1));
            pending.push((Ivl::new(range.lo, mid), depth + 1));
        }
    }
    Ok([one_piece(a, da)?, one_piece(b, db)?])
}
