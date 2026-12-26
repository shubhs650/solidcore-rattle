// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::side` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::surface::side::*;
pub(crate) use ::solidcore_geometry4::surface::side::*;
pub(crate) use ::solidcore_geometry6::surface::side::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::nurbs::srf_basic::Surface as Net;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::surface::{Surface, SurfaceKind};

/// The B-spline form a query on `s` measures, and its certified distance from `s` as
/// defined: 0 for a B-spline, a ball patch's net and an analytic kind's NURBS form (the
/// exact class, proved by [`AnalyticSupport::check`] first: a form off its label is
/// refused); a procedural blend's stored bound for its net.
fn form_of<'a>(
    k: &Kernel,
    s: &'a Surface,
    op: &'static str,
) -> Result<(Cow<'a, BSplineSurface>, f64)> {
    let bound = match s.kind() {
        SurfaceKind::ProceduralBlend(pb) => pb.def.bound,
        _ => 0.0,
    };
    // an analytic kind is measured on its NURBS form only once the form is proved on it
    if AnalyticSupport::of(s).is_some() {
        AnalyticSupport::check(k, s)?;
    }
    let form = crate::blend::fillet_section::station::as_b_spline(k, s)?
        .ok_or_else(|| SolidError::invalid_input(op, "the surface has no NURBS form"))?;
    Ok((form, bound))
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part3: Sized {
    fn side_diameter(&self, k: &Kernel, dom: &Extent2d, side: BoxSide) -> Result<Bracket>;
    fn length_across_side(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        side: BoxSide,
        rel: f64,
    ) -> Result<Across>;
}

impl SurfaceInGeometry9Part3 for Surface {
    /// The diameter of side `side` of the box `dom` (in the surface's NURBS parameters), as
    /// an enclosure: the side collapses to a point (a pole) within `tol` when `upper <= tol`,
    /// and does not when `lower > tol`.
    ///
    /// - **Upper:** the diameter of the control points of the side's iso curve (its Bezier
    ///   pieces cut to the side): a rational curve with positive weights lies in their hull.
    ///   At a pole the row collapses, so the bound is at rounding level.
    /// - **Lower:** the largest distance between the curve's points at the pieces' ends and
    ///   at the side's middle (SolidCraft's three points are among them).
    ///
    /// Both are widened by the rounding of making the pieces ([`Rounding`]) and, for a
    /// procedural blend measured on its net, twice its bound.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a surface without a NURBS form or with a weight not positive;
    /// those of the iso extraction and the decomposition.
    fn side_diameter(&self, k: &Kernel, dom: &Extent2d, side: BoxSide) -> Result<Bracket> {
        let (form, bound) = form_of(k, self, OP_DIAMETER)?;
        let (lo, hi) = (dom.min(), dom.max());
        let (from, to) = if side.is_u() {
            (lo.y, hi.y)
        } else {
            (lo.x, hi.x)
        };
        let mid = 0.5 * (from + to);
        let fixed = side.at(dom);
        let rounding = Rounding::of(&form, &[fixed, from, to], OP_DIAMETER)?;
        let mut pieces = Vec::new();
        let mut levels = 0;
        for (a, b) in [(from, mid), (mid, to)] {
            let (p, l) = iso_pieces(k, &form, !side.is_u(), fixed, a, b)?;
            pieces.extend(p);
            levels = levels.max(l);
        }
        let ends: Vec<Vec3> = pieces
            .iter()
            .flat_map(|p| [p.first(), p.last()])
            .flatten()
            .map(|h| euclid(*h))
            .collect();
        let hull: Vec<Vec3> = pieces.iter().flatten().map(|h| euclid(*h)).collect();
        if hull.is_empty() {
            return Err(SolidError::invalid_input(
                OP_DIAMETER,
                "the side has no extent",
            ));
        }
        let diameter = |pts: &[Vec3]| {
            let mut d = 0.0_f64;
            for (i, a) in pts.iter().enumerate() {
                for b in pts.iter().skip(i + 1) {
                    d = d.max(a.distance(*b));
                }
            }
            d
        };
        let e = 2.0 * rounding.point(levels) + 2.0 * bound;
        let (dl, du) = (diameter(&ends), diameter(&hull));
        Ok(Bracket {
            lower: (dl * (1.0 - gamma(6)) - e).max(0.0),
            upper: du * (1.0 + gamma(6)) + e,
        })
    }

    /// The length of the iso curve through the middle of side `side` of the box `dom` (in
    /// the surface's NURBS parameters), from the side across it to the end of the
    /// surface's natural domain: how far an extended surface runs past the side its face
    /// had. As an enclosure whose width is about `rel` times the length, plus rounding.
    ///
    /// **Method.** The curve's Bezier pieces are subdivided (each leaf cut from its piece
    /// directly, so the cuts' rounding does not accumulate with depth) until on every leaf
    /// the control polygon's length `q` and the chord `c` differ by at most `rel c`. The
    /// leaf's arc length `s` satisfies `c <= s <= q`: the chord is the shortest path, and a
    /// rational Bezier curve with positive weights crosses any plane no more often than its
    /// control polygon (variation diminishing), so by the Crofton formula it is no longer
    /// than the polygon.
    ///
    /// **Convergence.** On a leaf of parameter length `h` the gap `q - c` is `O(h^2)` times
    /// the leaf's length (for a circular arc of angle `t`, about `t^2 / 8` of it), so
    /// halving a leaf divides it by about 4: a quarter circle needs about `0.6 / sqrt(rel)`
    /// leaves. More than [`MAX_LEAVES`] is refused.
    ///
    /// **Rounding**, in two parts. The leaves enclose the length of the pieces as computed:
    /// each leaf's points are within its cut's rounding of that piece's (`2 p` de Casteljau
    /// levels, sized on the piece's own points), so its chord is within twice that and its
    /// polygon within `2 p` times it, and each distance rounds by `gamma_6`; over the leaves,
    /// `gamma_(N + 6 + p)` of the sums. The pieces' points are within the iso extraction's and
    /// decomposition's rounding of the exact curve's ([`Rounding`]), and the length moves by
    /// at most the integral of the derivative's change, bounded per piece in closed form
    /// ([`PieceBounds`]): a cost per piece, not per leaf, so a finer `rel` costs only the
    /// leaves' cuts.
    ///
    /// **Sized on the length, not the part.** The curve is measured on the net in difference
    /// form about one column ([`differenced`]: the joint's when the side is a knot of
    /// multiplicity `p`, an extension's joint; else the heaviest the pieces use), so every
    /// magnitude the rounding is sized by is the measured span's own: past a joint only the
    /// columns on its far side enter the pieces ([`Window`]), each `w_i (P_i - P_s)`. The
    /// level's coefficient bound reads, across, the span holding the iso's parameter (every
    /// extraction denominator spans it), not the window's least, and a point coordinate's
    /// rounding is sized by the point coordinates alone. On a rational net the measured curve
    /// is the iso less `r / w(t)` (`|r|` bounded from the reference point's own extraction):
    /// its length moves by at most `|r| int |w'| / w^2 <= |r| min(TV(w) / w_lo^2, p / w_lo)`
    /// a piece. So for an extension of length `L` from a joint the rounding is about
    /// `c(p) u L` (measured `2e-12 L` to `7e-12 L` on sides 170 from the origin, for `L` from
    /// `1e-5` to `1e-3`; a high-precision reference length is within the enclosure, its
    /// middle `1e-19` to `1e-14` off), where it was `c(p) u` times the part's size.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for `rel` not in `(0, 1)`, a procedural blend (its net's length
    /// bounds nothing of its definition's), a surface without a NURBS form or with a
    /// weight not positive; `NotConverged` past [`MAX_LEAVES`]; those of the iso
    /// extraction and the decomposition.
    fn length_across_side(
        &self,
        k: &Kernel,
        dom: &Extent2d,
        side: BoxSide,
        rel: f64,
    ) -> Result<Across> {
        if !(rel > 0.0 && rel < 1.0) {
            return Err(SolidError::invalid_input(OP_LENGTH, "rel is not in (0, 1)"));
        }
        if matches!(self.kind(), SurfaceKind::ProceduralBlend(_)) {
            return Err(SolidError::invalid_input(
                OP_LENGTH,
                "a blend's net bounds no length of its definition",
            ));
        }
        let (form, _) = form_of(k, self, OP_LENGTH)?;
        let natural = self.natural_uv_domain_with_nurb(k)?;
        let middle = side.point(dom, 0.5);
        let (fixed, from) = if side.is_u() {
            (middle.y, middle.x)
        } else {
            (middle.x, middle.y)
        };
        let to = match side {
            BoxSide::UMin => natural.min().x,
            BoxSide::UMax => natural.max().x,
            BoxSide::VMin => natural.min().y,
            BoxSide::VMax => natural.max().y,
        };
        if from == to {
            return Ok(Across {
                enclosure: Bracket {
                    lower: 0.0,
                    upper: 0.0,
                },
                truncation: 0.0,
                rounding: 0.0,
                converged: true,
                resolution: 0.0,
            });
        }
        let along_u = side.is_u();
        // the first read of the caller's surface's form (a B-spline whose data was never
        // read or set has no NURB)
        let nurb = form.gw_nurb().ok_or_else(|| {
            Failure::new(OP_LENGTH, SurfaceFailure::NoNurb)
                .with_status(SM_ERR)
                .into_error()
        })?;
        let window = Window::of(nurb, along_u, fixed, from, to);
        let rational = nurb.is_rational();
        let resolution = resolution_of(nurb, &window, OP_LENGTH)?;
        // the reference column: the joint's (its iso point the curve's at `from`), else the
        // one of the largest weight among those the pieces are made of (a difference is about
        // `w_i (P_i - P_s)`, so the heaviest column's term is the one taken out)
        let s = match window.joint {
            Some(s) => s,
            None => heaviest_column(nurb, &window),
        };
        // `C`: the iso's control point of column `s` as computed (a rational net's; a
        // polynomial net's differences do not read it), and a bound on `|r|`
        // ([`differenced`])
        let (c, r) = if rational {
            let rounding = Rounding::local(&form, &window, fixed, from, to, OP_LENGTH)?;
            let param = if along_u {
                SurfParamType::V
            } else {
                SurfParamType::U
            };
            let opts = IsoCurveOptions {
                domain: None,
                uv_iso_curve: false,
            };
            let iso = form
                .create_iso_parametric_curve(k, param, fixed, opts)?
                .curve;
            let cpts = iso
                .nurb
                .as_ref()
                .ok_or_else(|| {
                    SolidError::surface(
                        OP_LENGTH,
                        SurfaceFailure::Defect {
                            why: "the iso curve has no NURB, though the iso extraction without a domain always makes its curve from a NURB",
                        },
                    )
                })?
                .cpts();
            let columns = nurb.cpts().len();
            let columns = if along_u {
                columns
            } else {
                nurb.cpts().first().map_or(0, Vec::len)
            };
            if cpts.len() != columns {
                return Err(SolidError::port_invariant(
                    OP_LENGTH,
                    "the iso curve is not one point a column",
                ));
            }
            let h = cpts.get(s).ok_or_else(|| {
                SolidError::port_invariant(OP_LENGTH, "the reference column past the iso")
            })?;
            let w = if h.w == NOW { 1.0 } else { h.w };
            let c = Vec3::new(h.x / w, h.y / w, h.z / w);
            // `r = H_s - C w_s` (the exact control point, homogeneous): with the computed
            // `H~ = H + dH`, `w~ = w + dw` and `C = (H~ / w~)(1 + theta)` a coordinate,
            // `r = -theta H~ - dH + C dw`, so each coordinate is within `u |H~| + |dH| + |C|
            // |dw|`: the extraction's levels (at most the across degree) on the points and
            // on the weights
            let levels = form.degree(param) + 1;
            let hmax = h.x.abs().max(h.y.abs()).max(h.z.abs());
            let cmax = c.x.abs().max(c.y.abs()).max(c.z.abs());
            let r = 3f64.sqrt()
                * (crate::nurbs::math::UNIT * hmax
                    + rounding.homogeneous(levels)
                    + cmax * rounding.weight(levels))
                * (1.0 + gamma(4));
            (c, r)
        } else {
            (Vec3::new(0.0, 0.0, 0.0), 0.0)
        };
        if !(r.is_finite() && c.x.is_finite() && c.y.is_finite() && c.z.is_finite()) {
            return Err(SolidError::invalid_input(
                OP_LENGTH,
                "the iso's reference point is not bounded",
            ));
        }
        let (form, shift) = differenced(&form, &window, s, c, OP_LENGTH)?;
        let rounding = Rounding::local(&form, &window, fixed, from, to, OP_LENGTH)?;
        let (pieces, levels) = iso_pieces(k, &form, along_u, fixed, from, to)?;
        // the pieces' homogeneous points as computed, within this of the exact ones (of the
        // net differenced exactly), the differences' rounding carried through the levels'
        // convex combinations unchanged
        let made = rounding.homogeneous(levels) + shift;
        // the weights are not differenced: their own levels' rounding alone
        let made_w = rounding.weight(levels);
        let (mut chords, mut polygons, mut leaves) = (0.0_f64, 0.0_f64, 0_usize);
        let (mut chord_cuts, mut polygon_cuts, mut moved) = (0.0_f64, 0.0_f64, 0.0_f64);
        let mut offset = 0.0_f64;
        let mut converged = true;
        let (mut leaf, mut pts) = (Piece::new(), Vec::<Vec3>::new());
        for piece in &pieces {
            // a weight not proved positive past the rounding: no measurement
            let Some(bounds) = PieceBounds::of(piece, made, made_w) else {
                return Ok(Across {
                    enclosure: Bracket {
                        lower: 0.0,
                        upper: f64::INFINITY,
                    },
                    truncation: f64::INFINITY,
                    rounding: f64::INFINITY,
                    converged: false,
                    resolution: f64::INFINITY,
                });
            };
            let mut n = 0_usize;
            let mut piece_polygons = 0.0_f64;
            let mut work = vec![(0.0_f64, 1.0_f64)];
            while let Some((a, b)) = work.pop() {
                cut_into(piece, a, b, &mut leaf);
                pts.clear();
                pts.extend(leaf.iter().map(|h| euclid(*h)));
                let (Some(first), Some(last)) = (pts.first(), pts.last()) else {
                    continue;
                };
                let c = first.distance(*last);
                let q: f64 = pts
                    .iter()
                    .zip(pts.iter().skip(1))
                    .map(|(a, b)| a.distance(*b))
                    .sum();
                if q - c > rel * c {
                    if b - a > f64::EPSILON {
                        let m = 0.5 * (a + b);
                        work.push((m, b));
                        work.push((a, m));
                        continue;
                    }
                    // a leaf too short to cut again before it met `rel`
                    converged = false;
                }
                leaves += 1;
                n += 1;
                if leaves > MAX_LEAVES {
                    return Err(SolidError::NotConverged {
                        operation: OP_LENGTH,
                        iterations: u32::try_from(MAX_LEAVES).unwrap_or(u32::MAX),
                    });
                }
                chords += c;
                polygons += q;
                piece_polygons += q;
            }
            let g_piece = gamma(n + 6 + piece.len());
            #[allow(clippy::cast_precision_loss)]
            let n = n as f64;
            // each leaf's chord within 2 of its cut's point error, its polygon within 2 p
            chord_cuts += n * 2.0 * bounds.cut;
            polygon_cuts += n * 2.0 * bounds.p * bounds.cut;
            // the computed piece's length is at most its leaves' polygons, with their
            // rounding and cuts
            moved +=
                bounds.moved(piece_polygons * (1.0 + g_piece) + n * 2.0 * bounds.p * bounds.cut);
            // the measured curve is the iso translated by `C` less `r / w(t)`
            // ([`differenced`]): their lengths differ by at most `|r| int |w'| / w^2` (none
            // on a polynomial net, `w = 1`)
            if rational {
                offset += r * bounds.inverse_weight;
            }
        }
        let g = gamma(leaves + 6 + pieces.iter().map(Vec::len).max().unwrap_or(0));
        // the leaves enclose the length of the pieces as computed; the exact curve's is within
        // `moved` of it (the pieces' points' rounding, through their derivatives)
        let moved = moved + offset * (1.0 + gamma(4));
        let rounding = g * (chords + polygons) + chord_cuts + polygon_cuts + 2.0 * moved;
        Ok(Across {
            enclosure: Bracket {
                lower: (chords * (1.0 - g) - chord_cuts - moved).max(0.0),
                upper: polygons * (1.0 + g) + polygon_cuts + moved,
            },
            truncation: polygons - chords,
            rounding,
            converged,
            resolution,
        })
    }
}
