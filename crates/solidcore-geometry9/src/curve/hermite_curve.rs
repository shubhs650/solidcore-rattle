// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::hermite_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::curve::hermite_curve::*;
use crate::methods::*;

use crate::curve::curve::p2::HERMITE_CURVE_TYPE;
use crate::error::Result;
use crate::geom::assert_array::ObjectKey;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::segment_point_distance;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::{context_zone_tol_3d, is_zero, SmallTopoType};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

/// [`CubicStanding`] of the cubic Bezier curve through `points` on `[0, 1]`: its chord where
/// [`cubic_chord_bound`] is at most the model's zone tolerance (the kernel's absolute linear
/// tolerance, [`ZONE_TOL_3D`](crate::geom::tol::ZONE_TOL_3D) unless the session sets another),
/// else the verdict of [`BSplineCurve::assert_valid`] on the curve.
///
/// # Errors
///
/// Those of building the curve and of its check's analyses.
pub fn classify_cubic(k: &Kernel, points: [Point3; 4]) -> Result<CubicStanding> {
    if cubic_chord_bound(points) <= context_zone_tol_3d(k, None, SmallTopoType::NormalSize) {
        return Ok(CubicStanding::Chord);
    }
    let poles = points
        .iter()
        .map(|p| CPoint::new(p.x, p.y, p.z, NOW))
        .collect();
    let nurb = NurbCurve::new(poles, 3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0])?;
    let curve = BSplineCurve::from_nurb(nurb, 3, false);
    Ok(if curve.assert_valid(k, None, false, ObjectKey(0))? {
        CubicStanding::Curve
    } else {
        CubicStanding::Refused
    })
}

/// The cubic Bezier curve through `points` on `[0, 1]` as pieces the model can keep, in order
/// from its start: the whole curve when [`classify_cubic`] does not refuse it. A curve the
/// B-spline curve check refuses (#16190: a bend whose radius is below the check's tolerance,
/// which is relative to the curve's own size) is split exactly at parameter 1/2, and each refused
/// half again, until every piece is either a curve the check passes or lies within the zone
/// tolerance of its chord ([`CubicStanding::Chord`]). The pieces are the same curve, except that
/// a chord piece is its chord, as the model cannot tell them apart.
///
/// The whole curve is returned as [`CubicStanding::Refused`] when no such split exists: when a
/// chord piece has its ends within the zone tolerance of each other (a point, which cannot be an
/// edge: a curve refused at a zero-speed end keeps a refused piece there at every split down to
/// that size), when a chord piece does not run forward along its chord ([`runs_along_chord`]: a
/// curve that stops and turns back would become lines folded over each other), or when a piece
/// would be split more often than a parameter on `[0, 1]` resolves
/// (`f64::MANTISSA_DIGITS` halvings).
///
/// # Errors
///
/// Those of [`classify_cubic`] on the curve or a piece.
pub fn cubic_pieces(k: &Kernel, points: [Point3; 4]) -> Result<Vec<CubicPiece>> {
    let standing = classify_cubic(k, points)?;
    let whole = vec![CubicPiece { points, standing }];
    if standing != CubicStanding::Refused {
        return Ok(whole);
    }
    let zone = context_zone_tol_3d(k, None, SmallTopoType::NormalSize);
    let mut pieces = Vec::new();
    // The pieces still to classify, with their number of halvings; the next one last.
    let (first, second) = halve_cubic(points);
    let mut pending = vec![(second, 1u32), (first, 1u32)];
    while let Some((piece, depth)) = pending.pop() {
        let standing = classify_cubic(k, piece)?;
        let [start, _, _, end] = piece;
        match standing {
            CubicStanding::Refused => {
                if depth >= f64::MANTISSA_DIGITS {
                    return Ok(whole);
                }
                let (first, second) = halve_cubic(piece);
                pending.push((second, depth + 1));
                pending.push((first, depth + 1));
            }
            CubicStanding::Chord if (end - start).length() <= zone || !runs_along_chord(piece) => {
                return Ok(whole)
            }
            CubicStanding::Chord | CubicStanding::Curve => pieces.push(CubicPiece {
                points: piece,
                standing,
            }),
        }
    }
    Ok(pieces)
}
