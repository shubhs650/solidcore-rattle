// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair::*;

use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::native_affine::LineDefinition;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::math::Vec3;
use crate::nurbs::math::{NOW, NOZ};

pub enum Definition<'a> {
    Nurbs(NurbsCurve),
    Line(LineDefinition),
    Hermite(&'a HermiteCurve),
}

impl<'a> Definition<'a> {

    /// Validate finite homogeneous controls with positive weights, bounded
    /// degree/count and clamped native ends before copying without renormalization.
    pub fn nurbs(bs: &crate::nurbs::b_spline_curve::BSplineCurve) -> Result<Self> {
        let raw = bs
            .gw_nurb()
            .ok_or_else(|| refused("missing curve definition"))?;
        let p = raw.degree();
        let n = raw.cpts().len();
        if p == 0
            || p > MAX_DEGREE
            || n <= p
            || n > MAX_BOXES
            || n.checked_add(p).and_then(|x| x.checked_add(1)) != Some(raw.knots().len())
            || !matches!(bs.dim(), 2 | 3)
            || raw.knots().iter().any(|x| !x.is_finite())
            || raw.knots().windows(2).any(|x| x.first() > x.last())
        {
            return Err(refused("curve definition exceeds the enclosure contract"));
        }
        // The public natural domain is [U0, Um], while the NURBS enclosure
        // covers [Up, U(n+1)]. They coincide only for clamped ends. Do not
        // silently omit the remaining domain of a nonclamped definition.
        if raw.knots().first() != raw.knots().get(p) || raw.knots().last() != raw.knots().get(n) {
            return Err(refused(
                "projected pair enclosure requires clamped knot ends",
            ));
        }
        // These controls are already homogeneous. Do not divide by w
        // and multiply back: that would certify a different rounded net.
        let mut pw = Vec::new();
        for cp in raw.cpts() {
            let w = if cp.w == NOW { 1.0 } else { cp.w };
            let z = if cp.z == NOZ { 0.0 } else { cp.z };
            if !(w > 0.0 && w.is_finite() && cp.x.is_finite() && cp.y.is_finite() && z.is_finite())
            {
                return Err(refused(
                    "curve definition has no finite positive-weight enclosure",
                ));
            }
            pw.extend([cp.x, cp.y, z, w]);
        }
        Ok(Self::Nurbs(NurbsCurve {
            p,
            n,
            u: raw.knots().to_vec(),
            pw,
        }))
    }

    /// Intersect active knot spans with the domain, retaining touching endpoints
    /// and refusing an empty partition or an exceeded piece budget.
    pub fn pieces(&self, domain: Extent1d) -> Result<Vec<Piece>> {
        let range = Ivl::new(domain.min(), domain.max());
        let Self::Nurbs(net) = self else {
            return Ok(vec![Piece { range, knot: None }]);
        };
        let mut pieces = Vec::new();
        for (knot, ends) in net.u.windows(2).enumerate().skip(net.p).take(net.n - net.p) {
            let (&lo, &hi) = ends
                .first()
                .zip(ends.last())
                .ok_or_else(|| refused("missing knot span"))?;
            let a = lo.max(range.lo);
            let b = hi.min(range.hi);
            if lo < hi && a <= b {
                pieces.push(Piece {
                    range: Ivl::new(a, b),
                    knot: Some(knot),
                });
            }
            if pieces.len() > MAX_BOXES {
                return Err(refused(
                    "curve has too many knot spans for the enclosure budget",
                ));
            }
        }
        if pieces.is_empty() {
            return Err(refused("curve interval has no knot piece"));
        }
        Ok(pieces)
    }

    /// Enclose the defining point and first derivative over `range`, using the
    /// specified knot side when one is supplied.
    pub fn jet(&self, range: Ivl, knot: Option<usize>) -> Result<(V3<Ivl>, V3<Ivl>)> {
        match self {
            Self::Nurbs(net) => {
                let jet = curve_derivs_over(net, range, 1, knot)?;
                Ok((
                    *jet.first()
                        .ok_or_else(|| refused("missing curve value enclosure"))?,
                    *jet.get(1)
                        .ok_or_else(|| refused("missing curve derivative enclosure"))?,
                ))
            }
            Self::Line(line) => {
                let (point, derivative) = line.jet_over(range);
                Ok((vector(point), vector(derivative)))
            }
            Self::Hermite(h) => {
                let (c, d) = h.power_basis();
                let a = V3::from_vec3(h.start_point());
                let b = V3::from_vec3(h.start_derivative());
                let c = V3::from_vec3(c);
                let d = V3::from_vec3(d);
                Ok((
                    add(
                        a,
                        scale(add(b, scale(add(c, scale(d, range)), range)), range),
                    ),
                    add(
                        b,
                        scale(
                            add(scale(c, Ivl::from(2.0)), scale(d, Ivl::from(3.0) * range)),
                            range,
                        ),
                    ),
                ))
            }
        }
    }
}
