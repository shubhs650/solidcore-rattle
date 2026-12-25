// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_definition` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::recertify::transform_rounding;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::Point2;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::MAX_DERIVATIVE;
use crate::nurbs::srf_basic::Surface as Nurb;
use crate::offset::construction::sheets::AxisMap;
use crate::surface::procedural_blend::record::{OffsetDefinitionRecord, ParameterMapRecord};
use crate::surface::procedural_blend::{Proof, UNCERTIFIED_CEILING};
use crate::surface::procedural_sweep::ProceduralSweep;

pub const OP: &str = "surface::offset_definition";
/// How the net's parameters reach the base's: the base's parameter `i` is
/// `a[i] + b[i] t`, `t` the net's u for `i = 0` and its v for `i = 1`, or the other way
/// round where `swapped`.
#[derive(Debug, Clone, PartialEq)]
pub struct OffsetMap {
    pub a: [f64; 2],
    pub b: [f64; 2],
    pub swapped: bool,
}

impl Default for OffsetMap {
    fn default() -> Self {
        Self {
            a: [0.0, 0.0],
            b: [1.0, 1.0],
            swapped: false,
        }
    }
}

impl OffsetMap {
    /// The base's parameters at the net's `uv`.
    pub fn base_uv(&self, uv: Point2) -> Point2 {
        let (s, t) = if self.swapped {
            (uv.y, uv.x)
        } else {
            (uv.x, uv.y)
        };
        let [a0, a1] = self.a;
        let [b0, b1] = self.b;
        Point2::new(a0 + b0 * s, a1 + b1 * t)
    }

    /// The net `g` turned, exactly, so that its parameters reach the base's rising, and the
    /// map that then takes them there: its rows and columns exchanged where the map swaps,
    /// and a direction the map reverses (`b < 0`) reversed by negating its knots (`t -> -t`,
    /// exact) with its control points, so `a + b t = a + (-b)(-t)`. No knot is mapped here:
    /// the certificate maps the net's breakpoints and bounds the rounding of doing so
    /// ([`offset_net_bound`]).
    ///
    /// # Errors
    ///
    /// Those of making the surface.
    pub fn oriented(&self, g: &Nurb) -> Result<(Nurb, [AxisMap; 2])> {
        let (p, q) = g.degrees();
        let mut rows = g.cpts();
        let (mut ku, mut kv, mut du, mut dv) = (g.u_knots().to_vec(), g.v_knots().to_vec(), p, q);
        if self.swapped {
            let width = rows.first().map_or(0, Vec::len);
            rows = (0..width)
                .map(|j| rows.iter().filter_map(|r| r.get(j).copied()).collect())
                .collect();
            core::mem::swap(&mut ku, &mut kv);
            core::mem::swap(&mut du, &mut dv);
        }
        let negated = |k: Vec<f64>| k.into_iter().rev().map(|t| -t).collect::<Vec<f64>>();
        let [a0, a1] = self.a;
        let [b0, b1] = self.b;
        if b0 < 0.0 {
            rows.reverse();
            ku = negated(ku);
        }
        if b1 < 0.0 {
            for row in &mut rows {
                row.reverse();
            }
            kv = negated(kv);
        }
        Ok((
            Nurb::new(rows, du, dv, ku, kv)?,
            [(a0, b0.abs()), (a1, b1.abs())],
        ))
    }
}

/// How far `rotate_n_move` is from a rotation and a translation: `eps = 3 eta`, `eta` the
/// largest of `| |X|^2 - 1 |`, `| |Y|^2 - 1 |`, `|X . Y|`, enclosed with the rounding of
/// computing it, so the motion is `R + E` with `R` a rotation and `|E| <= eps`
/// ([`OffsetDefinition::transform`]).
///
/// # Errors
///
/// `InvalidInput` for a placement too far from a rotation (`eps >= 1`, NaN included).
pub fn motion_deviation(rotate_n_move: &Axis2Placement) -> Result<f64> {
    let (x, y) = (rotate_n_move.x_axis(), rotate_n_move.y_axis());
    // eta enclosed with its rounding (rounded intervals), so eps holds the exact one
    let ivl = |v: Vec3| [Ivl::from(v.x), Ivl::from(v.y), Ivl::from(v.z)];
    let dot = |[a0, a1, a2]: [Ivl; 3], [b0, b1, b2]: [Ivl; 3]| a0 * b0 + a1 * b1 + a2 * b2;
    let (xi, yi, one) = (ivl(x), ivl(y), Ivl::from(1.0));
    let eta = (dot(xi, xi) - one)
        .mag()
        .max((dot(yi, yi) - one).mag())
        .max(dot(xi, yi).mag());
    let eps = round_up(3.0 * eta);
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
    if !(eps < 1.0) {
        return Err(SolidError::invalid_input(
            OP,
            "the placement is a rotation and a translation",
        ));
    }
    Ok(eps)
}

/// The bound of a net within `bound` of an offset by `distance` after both move by
/// `rotate_n_move` after the uniform scale `f` ([`OffsetDefinition::transform`]):
/// `f (1 + eps) bound + f |d| 3 eps / (1 - eps) + rounding`, rounded up, `eps` the
/// placement's distance from a rotation ([`motion_deviation`]; the image of the normal is
/// within `eps` of the rotated one, the moved base's unit normal within `2 eps / (1 - eps)`
/// of it) and `rounding` that of moving what was moved
/// ([`crate::blend::fillet_section::recertify::transform_rounding`]).
///
/// # Errors
///
/// Those of [`motion_deviation`]; `InvalidInput` for a bound that is not finite.
pub fn moved_offset_bound(
    rotate_n_move: &Axis2Placement,
    f: f64,
    bound: f64,
    distance: f64,
    rounding: f64,
) -> Result<f64> {
    let eps = motion_deviation(rotate_n_move)?;
    let bound =
        round_up(f * bound * (1.0 + eps) + f * distance.abs() * 3.0 * eps / (1.0 - eps) + rounding);
    if !bound.is_finite() {
        return Err(SolidError::invalid_input(OP, "the moved bound is finite"));
    }
    Ok(bound)
}

/// The most partials in either parameter [`OffsetDefinition::evaluate_definition_partials`]
/// gives: the base's partials one order higher reach the B-spline evaluation's cap
/// ([`MAX_DERIVATIVE`]); three, the order an offset's normal derivative needs.
pub const MAX_PARTIAL_ORDER: usize = MAX_DERIVATIVE - 1;

/// `C(n, k)`, `k <= n <= MAX_PARTIAL_ORDER + 1`: exact as a double.
fn binomial(n: usize, k: usize) -> f64 {
    (0..k).fold(1.0, |acc, i| {
        #[allow(clippy::cast_precision_loss)] // n and i are at most MAX_PARTIAL_ORDER + 1
        let (num, den) = ((n - i) as f64, (i + 1) as f64);
        acc * num / den
    })
}

/// The partials of `O = S + d n` at one point, `n = N / L`, `N = S_u x S_v`, `L = |N|`,
/// to orders `(pu, pv)`, flat with `[p][q]` at `p (pv + 1) + q`, from the base's partials
/// `s[i][j]` to orders `(pu + 1, pv + 1)` (a rational base's, by the rational rule of
/// Piegl & Tiller A4.4, from the base's evaluation). By Leibniz's rule in increasing (p, q):
/// `N^(p,q) = sum C(p,a) C(q,c) S^(a+1,c) x S^(p-a,q-c+1)`; `L^2 = N.N` gives
/// `2 L L^(p,q) = (N.N)^(p,q) - sum' C C L^(a,c) L^(p-a,q-c)` (`sum'` past both ends) and
/// `n L = N` gives `L n^(p,q) = N^(p,q) - sum C C L^(a,c) n^(p-a,q-c)` over `(a, c) != 0`
/// (the rational derivatives of Piegl & Tiller, *The NURBS Book* §4.5, A4.4, with `L`
/// for the weight).
///
/// # Errors
///
/// `InvalidInput` for missing partials; `Degenerate` where `N` vanishes (or is not a
/// number).
pub fn offset_partials(
    s: &[Vec<Vec3>],
    d: f64,
    (pu, pv): (usize, usize),
) -> Result<Vec<Vec3>> {
    let short = || SolidError::invalid_input(OP, "the base gave too few partials");
    let sd = |i: usize, j: usize| s.get(i).and_then(|r| r.get(j)).copied().ok_or_else(short);
    let at = |v: &[Vec3], p: usize, q: usize| v.get(p * (pv + 1) + q).copied().ok_or_else(short);
    let at1 = |v: &[f64], p: usize, q: usize| v.get(p * (pv + 1) + q).copied().ok_or_else(short);
    let mut nn: Vec<Vec3> = Vec::new();
    let mut ll: Vec<f64> = Vec::new();
    let mut un: Vec<Vec3> = Vec::new();
    let mut out: Vec<Vec3> = Vec::new();
    let mut l0 = 0.0;
    for p in 0..=pu {
        for q in 0..=pv {
            let mut n_pq = Vec3::ZERO;
            for a in 0..=p {
                for c in 0..=q {
                    let w = binomial(p, a) * binomial(q, c);
                    n_pq += sd(a + 1, c)?.cross(sd(p - a, q - c + 1)?) * w;
                }
            }
            nn.push(n_pq);
            // (N.N)^(p,q) and the sum over the lower partials of L
            let mut m = 0.0;
            let mut l_sum = 0.0;
            for a in 0..=p {
                for c in 0..=q {
                    let w = binomial(p, a) * binomial(q, c);
                    m += w * at(&nn, a, c)?.dot(at(&nn, p - a, q - c)?);
                    if (a, c) != (0, 0) && (a, c) != (p, q) {
                        l_sum += w * at1(&ll, a, c)? * at1(&ll, p - a, q - c)?;
                    }
                }
            }
            if (p, q) == (0, 0) {
                l0 = m.sqrt();
                #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
                if !(l0 > 0.0) {
                    return Err(SolidError::Degenerate {
                        operation: OP,
                        entity: None,
                    });
                }
                ll.push(l0);
            } else {
                ll.push((m - l_sum) / (2.0 * l0));
            }
            // the sum over the lower partials of n, L^(p,q) now among them
            let mut n_sum = Vec3::ZERO;
            for a in 0..=p {
                for c in 0..=q {
                    if (a, c) != (0, 0) {
                        let w = binomial(p, a) * binomial(q, c);
                        n_sum += at(&un, p - a, q - c)? * (w * at1(&ll, a, c)?);
                    }
                }
            }
            let n_unit = (n_pq - n_sum) / l0;
            un.push(n_unit);
            out.push(sd(p, q)? + n_unit * d);
        }
    }
    Ok(out)
}
