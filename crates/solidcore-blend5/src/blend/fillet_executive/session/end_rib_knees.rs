// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::end_rib_knees` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::trim_at_creases::drop_on;
use crate::blend::fillet_geom::p1::EndRibKnee;
use crate::curve::curve::CurveKind;
use crate::error::Result;
use crate::heal::curve_cusps::split_sharp_edge_at;
use crate::kernel::Kernel;
use crate::topology::brep::{p1, p3};
use crate::topology::{edge, vertex, Brep, EdgeId};

/// The edge of `b` along the rib of `knee`, with the parameter of the knee's end on it:
/// among the edges on a B-spline curve with an end vertex at the rib's tangent end (within
/// that vertex's tolerance), the one whose curve passes nearest the knee's point, within the
/// edge's tolerance of it. `None` where the target has no such edge (the rib's edge was
/// merged away or trimmed short of the knee).
pub fn rib_edge(k: &Kernel, b: &Brep, knee: &EndRibKnee) -> Result<Option<(EdgeId, f64)>> {
    let mut best: Option<(f64, EdgeId, f64)> = None;
    for e in p1::edges(b, None)? {
        let Some(curve) = edge::curve(b, e)? else {
            continue;
        };
        if !matches!(curve.kind(), CurveKind::BSpline(_)) {
            continue;
        }
        let (start, end) = edge::start_end_vertices(b, e)?;
        let mut at_tangent_end = false;
        for v in [start, end].into_iter().flatten() {
            let reach = vertex::tolerance(b, v)?;
            if vertex::point(b, v)?.distance(knee.tangent_end) <= reach {
                at_tangent_end = true;
            }
        }
        if !at_tangent_end {
            continue;
        }
        let interval = edge::interval(b, e)?;
        let Some((t, dist)) = drop_on(k, curve, &interval, knee.at)? else {
            continue;
        };
        if dist <= edge::tolerance(b, e)? && best.is_none_or(|(d, _, _)| dist < d) {
            best = Some((dist, e, t));
        }
    }
    Ok(best.map(|(_, e, t)| (e, t)))
}
