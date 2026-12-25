// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::reach` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::station::Nurbs;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::nurbs_enclosure::nurbs_partials_over_box;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::offset::construction::sheets::Regularity;
use crate::surface::extend::SideExtension;
use crate::surface::extend::{Continuity, ExtendRefusal};
use crate::surface::side::BoxSide;

/// How many times a piece is cut in two, at most, to prove it apart from the region or
/// regular: `2^MAX_DEPTH` pieces along a side.
pub const MAX_DEPTH: usize = 8;

/// Rulings a fold is looked for on, across a piece not proved regular.
pub const FOLD_RULINGS: usize = 9;

/// How many halvings of `R` the continuation's distance starts at ([`continued_across`]).
pub const START_HALVINGS: usize = 6;

/// `2^START_HALVINGS`.
pub const START_DIVISOR: f64 = 64.0;

/// Steps along a ruling a fold is bracketed in, before it is halved down.
pub const FOLD_STEPS: usize = 64;

/// Halvings of a fold's bracket: to the rounding of the distance.
pub const FOLD_HALVINGS: usize = 60;

/// How short the normal is, against its length at the side, where a ruling's normal turns
/// against the side's for that to be a fold ([`fold_on_rulings`]): along a straight ruling the
/// normal is `a + λ b` (`a` the side's), so it turns past a right angle only once, and either
/// vanishes there (a fold: `b` against `a`, its bracket halved down to rounding, far below this)
/// or is `tan θ` of `a`'s length there (`θ` between `a` and `−b`): a regular twist.
pub const FOLD_VANISHES: f64 = 1e-6;

/// Why a side of a surface is not continued ([`continued_across`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NotContinued {
    /// The side closes to a point there: a pole or an apex.
    ClosesToPoint,
    /// The surface turns round an axis there.
    RoundAxis,
    /// Continued straight on, it folds back on itself this far past the side, before it
    /// leaves the region: its normal vanishes there, on a ruling.
    Folds(f64),
    /// Continued straight on, it is proved free of folds only this far past the side, short
    /// of leaving the region, though no fold was found: every piece of the strip nearer the side
    /// is proved regular or outside the region, and the nearest piece not proved begins here.
    NotProvedRegular(f64),
    /// Its continuation keeps positive weights only up to this distance, where one is named.
    WeightVanishes(Option<f64>),
    /// Its continuation can't be made exactly past this distance, where one is named.
    NotExact(Option<f64>),
    /// Its far side never leaves the region: the surface has no direction across the side at
    /// some point. The distance is the last one tried.
    NoDirection(f64),
    /// The surface has no NURBS form to continue (an offset, a curve-bounded surface).
    NoNet,
    /// The face is held by its definition (a round, a sweep, a ball patch), its net a certified
    /// approximation of it over the net's own box only: the net continued would stand a bare
    /// B-spline in for the definition past the box. [`continued_across`], which sees only a
    /// net, never finds this: a caller that knows the face gives it.
    HeldByDefinition,
}

/// How many times a reach of `reach` doubles before its rounding passes `tol`: the least `n`
/// with `reach 2^n ε > tol` (at least 1, at most 64). Past it a straight ruling's far end is
/// known only to more than the part's tolerance, so a far side not yet out of the region
/// never will be.
#[must_use]
pub fn doublings(reach: f64, tol: f64) -> usize {
    let ratio = tol / (reach * f64::EPSILON);
    if !(ratio.is_finite() && ratio > 1.0) {
        return 1;
    }
    let mut n = 1usize;
    let mut at = 2.0_f64;
    while at <= ratio && n < 64 {
        at *= 2.0;
        n += 1;
    }
    n
}

/// The parameter box of the strip `dom` grew past side `side` of `source`: from the source's
/// side to the grown box's, across the grown box along the side.
pub fn strip(source: &Extent2d, dom: &Extent2d, side: BoxSide) -> Extent2d {
    let (u0, u1, v0, v1) = (dom.u_min(), dom.u_max(), dom.v_min(), dom.v_max());
    match side {
        BoxSide::UMin => Extent2d::from_bounds(u0, v0, source.u_min(), v1),
        BoxSide::UMax => Extent2d::from_bounds(source.u_max(), v0, u1, v1),
        BoxSide::VMin => Extent2d::from_bounds(u0, v0, u1, source.v_min()),
        BoxSide::VMax => Extent2d::from_bounds(u0, source.v_max(), u1, v1),
    }
}

/// `b` cut in two halves across its longer side in parameters (`along_u`: across u only).
pub fn halves(b: &Extent2d, along_u: Option<bool>) -> [Extent2d; 2] {
    let cut_u = along_u.unwrap_or_else(|| b.u_max() - b.u_min() >= b.v_max() - b.v_min());
    if cut_u {
        let m = 0.5 * (b.u_min() + b.u_max());
        [
            Extent2d::from_bounds(b.u_min(), b.v_min(), m, b.v_max()),
            Extent2d::from_bounds(m, b.v_min(), b.u_max(), b.v_max()),
        ]
    } else {
        let m = 0.5 * (b.v_min() + b.v_max());
        [
            Extent2d::from_bounds(b.u_min(), b.v_min(), b.u_max(), m),
            Extent2d::from_bounds(b.u_min(), m, b.u_max(), b.v_max()),
        ]
    }
}

/// Whether the box of the piece of `net` over `b` misses `region` (an axis plane parts them);
/// `false` where no box is certain.
pub fn misses(net: &BSplineSurface, b: &Extent2d, region: &Extent3d) -> bool {
    net.piece_box(b)
        .is_some_and(|bx| bx.min_distance_squared(region) > 0.0)
}

/// Whether the far side of the strip past `side` lies outside `region` (the box holding the
/// source and what it cuts, so no ruling comes back): a thin piece along it
/// (a sixteenth of the strip across), cut along the side until each part's control points'
/// box misses the region, [`MAX_DEPTH`] cuts at most.
pub fn far_side_out(
    net: &BSplineSurface,
    source: &Extent2d,
    dom: &Extent2d,
    side: BoxSide,
    region: &Extent3d,
) -> bool {
    let s = strip(source, dom, side);
    let (u0, u1, v0, v1) = (s.u_min(), s.u_max(), s.v_min(), s.v_max());
    let thin = match side {
        BoxSide::UMin => Extent2d::from_bounds(u0, v0, u0 + (u1 - u0) / 16.0, v1),
        BoxSide::UMax => Extent2d::from_bounds(u1 - (u1 - u0) / 16.0, v0, u1, v1),
        BoxSide::VMin => Extent2d::from_bounds(u0, v0, u1, v0 + (v1 - v0) / 16.0),
        BoxSide::VMax => Extent2d::from_bounds(u0, v1 - (v1 - v0) / 16.0, u1, v1),
    };
    // cut along the side: across the other parameter
    let along_u = Some(!side.is_u());
    let mut work = vec![(thin, 0usize)];
    while let Some((b, depth)) = work.pop() {
        if misses(net, &b, region) {
            continue;
        }
        if depth >= MAX_DEPTH {
            return false;
        }
        for h in halves(&b, along_u) {
            work.push((h, depth + 1));
        }
    }
    true
}

/// Across the strip past `side` (the side at parameter `at`), how far the pieces `unproved`
/// reach: the parameter where the nearest of them begins and where the farthest ends (`None`
/// for none). The pieces cover the strip with the proved ones, so every point of the strip
/// nearer the side than the first is in a piece proved regular or apart from the region.
pub fn unproved_span(unproved: &[Extent2d], side: BoxSide, at: f64) -> Option<[f64; 2]> {
    let mut span: Option<[f64; 2]> = None;
    for b in unproved {
        let (s0, s1) = if side.is_u() {
            (b.u_min(), b.u_max())
        } else {
            (b.v_min(), b.v_max())
        };
        let (near, far) = if (s0 - at).abs() <= (s1 - at).abs() {
            (s0, s1)
        } else {
            (s1, s0)
        };
        span = Some(match span {
            None => [near, far],
            Some([n, f]) => [
                if (near - at).abs() < (n - at).abs() {
                    near
                } else {
                    n
                },
                if (far - at).abs() > (f - at).abs() {
                    far
                } else {
                    f
                },
            ],
        });
    }
    span
}
