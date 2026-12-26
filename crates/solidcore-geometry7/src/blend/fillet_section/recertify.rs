// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::recertify` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::blend::fillet_section::recertify::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_section::recertify::*;

use crate::math::det;
use core::cmp::Ordering;

use super::certificate::NurbsCurve;
use super::certificate::SpanReuse;
use super::continuation::{growth, section_degree, section_weight_range};
use super::section::crosses_knot;
use super::section::inner_knots;
use super::section::net_of_spans;
use super::section::param;
use super::section::section_law;
use super::section::varying;
use super::section::NetForm;
use super::section::GN_THUMBWEIGHT_EQUAL_AREA;
use super::series::Trunc;
use super::station::GnStation;
use super::station::Nurbs;
use super::station::STATION_ROUNDING_ULPS;
use super::station::STATION_STEP;
use crate::error::blend::{BlendFailure, SectionInput, SectionLimit, SectionProof};
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, NOW};
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::surface::procedural_blend::ProceduralBlend;
use crate::surface::surface::Surface;

/// The net's Bezier pieces over the definition's (s, t), each net ordered by increasing s
/// and t.
pub fn pieces(pb: &ProceduralBlend, ld: usize, degree_s: usize) -> Result<Vec<Piece>> {
    let not_its = || SolidError::invalid_input(OP, "the net is not of its definition's degrees");
    let d = pb.definition();
    let nurb = pb.net().gw_nurb().ok_or_else(|| {
        SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "the definition's net has no NURBS data: a B-spline surface holds it",
            },
        )
    })?;
    let patches = decompose_to_bez(nurb)?;
    let mut out = Vec::new();
    for row in &patches {
        for patch in row {
            let (p, q) = patch.degrees();
            // (p, q) along (u, v); s is u unless the map is swapped
            let (ds, dt) = if d.swapped { (q, p) } else { (p, q) };
            if ds != degree_s || dt + 1 != ld {
                return Err(not_its());
            }
            let (Some(&u0), Some(&u1), Some(&v0), Some(&v1)) = (
                patch.u_knots().first(),
                patch.u_knots().last(),
                patch.v_knots().first(),
                patch.v_knots().last(),
            ) else {
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::Defect {
                        why: "a Bezier patch of the net has no knots: each is split with its \
                              own range",
                    },
                ));
            };
            let (ps, pt) = if d.swapped {
                ([v0, v1], [u0, u1])
            } else {
                ([u0, u1], [v0, v1])
            };
            let ([a0, a1], [b0, b1]) = (d.map_a, d.map_b);
            let mut s = [a0 + b0 * ps[0], a0 + b0 * ps[1]];
            let mut t = [a1 + b1 * pt[0], a1 + b1 * pt[1]];
            let flip_s = d.map_b[0] < 0.0;
            let flip_t = d.map_b[1] < 0.0;
            if flip_s {
                s.swap(0, 1);
            }
            if flip_t {
                t.swap(0, 1);
            }
            // [i along s][j along t]
            let mut net = vec![vec![(Vec3::ZERO, 0.0); dt + 1]; ds + 1];
            for (iu, prow) in patch.rows().enumerate() {
                for (iv, c) in prow.iter().enumerate() {
                    let (is, it) = if d.swapped { (iv, iu) } else { (iu, iv) };
                    let is = if flip_s { ds - is } else { is };
                    let it = if flip_t { dt - it } else { it };
                    // (stored weighted when rational: homogeneous either way)
                    let w = if c.w == NOW { 1.0 } else { c.w };
                    if let Some(x) = net.get_mut(is).and_then(|r| r.get_mut(it)) {
                        *x = (Vec3::new(c.x, c.y, c.z), w);
                    }
                }
            }
            out.push(Piece { net, s, t });
        }
    }
    Ok(out)
}
