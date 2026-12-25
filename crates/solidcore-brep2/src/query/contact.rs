// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::contact` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::math::det;
use cad_geom::interval::{round_down, round_up, Interval};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap};

use crate::curve::curve::{Curve, CurveKind};
use crate::error::query::QueryFailure;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{gamma, Verdict};
use crate::geom::extent1d::Extent1d;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::query::api_queries::surface_closest_point;
use crate::query::distance_bound::{plane_distance_lower_bound, BezierPatches, Piece};
use crate::surface::implicit::AnalyticSupport;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p2::{is_manifold_solid, ArenaNotifyState};
use crate::topology::face::p2::faceuses;
use crate::topology::{edge, edgeuse::p1 as eu1, loopuse, Brep, EdgeuseId, FaceId, ShellId};
use crate::{EntityRef, Result, SolidError};

/// The parts each Bézier segment of a trim curve is cut into for its boxes: a rectangle
/// that no part's box meets is proved clear of the curve.
const TRIM_PARTS: usize = 16;

/// The NURBS form of a UV trim curve, where it has one.
pub fn trim_nurb(c: &Curve) -> Option<&crate::nurbs::crv_basic::Curve> {
    match c.kind() {
        CurveKind::BSpline(x) => x.gw_nurb(),
        CurveKind::Ellipse(x) => x.base().gw_nurb(),
        CurveKind::Hyperbola(x) => x.base().gw_nurb(),
        CurveKind::Parabola(x) => x.base().gw_nurb(),
        CurveKind::Line(x) => x.base().gw_nurb(),
        _ => None,
    }
}

/// The homogeneous control points of each Bézier segment of a NURBS form ([`trim_segments`]),
/// polling once per segment after the extraction's own polls.
pub fn nurb_segments(
    c: &crate::nurbs::crv_basic::Curve,
    poll: impl Fn() -> Result<()>,
) -> Result<Option<Vec<Vec<[f64; 3]>>>> {
    use crate::nurbs::math::NOW;
    let mut out = Vec::new();
    for seg in c.decompose_bez_with_poll(&poll)? {
        poll()?;
        let pts: Vec<[f64; 3]> = seg
            .cpts()
            .iter()
            .map(|q| {
                let w = if q.w == NOW { 1.0 } else { q.w };
                [q.x, q.y, w]
            })
            .collect();
        if pts
            .iter()
            .any(|q| !(q[2] > 0.0 && q.iter().all(|v| v.is_finite())))
        {
            return Ok(None);
        }
        out.push(pts);
    }
    Ok(Some(out))
}

/// The boxes, `[u0, u1, v0, v1]`, of a UV trim curve's NURBS form. An axis-aligned line
/// needs one box. Other Bézier segments are cut in [`TRIM_PARTS`] by de Casteljau on
/// their homogeneous points. Each part's box holds its Euclidean control points and
/// includes subdivision rounding. A form without positive weights has no bound here.
pub fn nurb_boxes(
    c: &crate::nurbs::crv_basic::Curve,
    for_depth: bool,
    poll: impl Fn() -> Result<()>,
) -> Result<Option<Vec<[f64; 4]>>> {
    let Some(segments) = nurb_segments(c, &poll)? else {
        return Ok(None);
    };
    segment_boxes(segments, for_depth, &poll).map(Some)
}

/// The boxes, `[u0, u1, v0, v1]`, of Bézier segments' homogeneous points ([`nurb_boxes`]),
/// polling once per box.
fn segment_boxes(
    segments: Vec<Vec<[f64; 3]>>,
    for_depth: bool,
    poll: impl Fn() -> Result<()>,
) -> Result<Vec<[f64; 4]>> {
    let mut out = Vec::new();
    for pts in segments {
        let size = pts.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        let wmin = pts.iter().fold(f64::INFINITY, |m, q| m.min(q[2]));
        // the right part from t: de Casteljau at t on the homogeneous points
        let cut = |p: &[[f64; 3]], t: f64| -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
            let mut level = p.to_vec();
            let (mut left, mut right) = (Vec::new(), Vec::new());
            while let (Some(&f), Some(&l)) = (level.first(), level.last()) {
                left.push(f);
                right.push(l);
                level = level
                    .windows(2)
                    .filter_map(|w| match w {
                        [a, b] => Some([
                            (1.0 - t) * a[0] + t * b[0],
                            (1.0 - t) * a[1] + t * b[1],
                            (1.0 - t) * a[2] + t * b[2],
                        ]),
                        _ => None,
                    })
                    .collect();
            }
            right.reverse();
            (left, right)
        };
        let degree = pts.len().saturating_sub(1);
        let parts = match pts.as_slice() {
            [[ax, ay, aw], [bx, by, bw]] if for_depth && aw == bw && (ax == bx || ay == by) => 1,
            _ => TRIM_PARTS,
        };
        // At most `parts` levels of convex combinations: their rounding, of the size.
        let err = gamma(3 * degree * parts + 3) * size;
        let mut rest = pts;
        for i in 0..parts {
            poll()?;
            let t = 1.0 / (parts - i) as f64;
            let (part, next) = if i + 1 == parts {
                (rest.clone(), Vec::new())
            } else {
                cut(&rest, t)
            };
            rest = next;
            let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
            for q in &part {
                for (k, v) in [q[0] / q[2], q[1] / q[2]].into_iter().enumerate() {
                    if let (Some(l), Some(h)) = (lo.get_mut(k), hi.get_mut(k)) {
                        *l = l.min(v);
                        *h = h.max(v);
                    }
                }
            }
            // a quotient of coefficients within err: within err (1 + |x|) / (w - err)
            let widen = err * (1.0 + size / wmin) / (wmin - err).max(f64::MIN_POSITIVE)
                + gamma(2) * size / wmin;
            out.push([lo[0] - widen, hi[0] + widen, lo[1] - widen, hi[1] + widen]);
        }
    }
    Ok(out)
}

/// The boxes of face `f`'s own UV trim curves (each its NURBS form's parts,
/// [`nurb_boxes`], or the curve's whole box where it has none); `None` where a trim curve or
/// its box is missing.
pub fn trim_boxes(k: &Kernel, b: &Brep, f: FaceId) -> Result<Option<Vec<[f64; 4]>>> {
    trim_boxes_impl(k, b, f, false, || Ok(()))
}

pub fn trim_boxes_impl(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    for_depth: bool,
    poll: impl Fn() -> Result<()>,
) -> Result<Option<Vec<[f64; 4]>>> {
    let Some(fu) = b.face(f)?.faceuse else {
        return Ok(None);
    };
    let mut out = Vec::new();
    for lu in eu1::faceuse_loopuses(b, fu, false, None)? {
        poll()?;
        for eu in loopuse::edgeuses(b, lu, None, None)? {
            poll()?;
            // its own, or its mate's on the face's other side (the same face's parameters)
            let Some(c) = eu1::uv_trim_curve(b, eu)?.0 else {
                return Ok(None);
            };
            if let Some(n) = trim_nurb(c) {
                if let Some(boxes) = nurb_boxes(n, for_depth, &poll)? {
                    out.extend(boxes);
                    continue;
                }
            }
            let interval: Extent1d = c.natural_interval();
            let bounds = if for_depth {
                c.certified_bounding_box(k, &interval)?
            } else {
                c.calculate_bounding_box(
                    k,
                    &interval,
                    crate::nurbs::b_spline_curve::BoundingBoxRequest {
                        normal: true,
                        ..Default::default()
                    },
                    true,
                )?
                .normal
            };
            let Some(e) = bounds else {
                return Ok(None);
            };
            let (l, h) = (e.min(), e.max());
            // the box's own rounding, a few ulps of its size
            let r = 16.0 * f64::EPSILON * (l.x.abs() + h.x.abs() + l.y.abs() + h.y.abs());
            out.push([l.x - r, h.x + r, l.y - r, h.y + r]);
        }
    }
    Ok(Some(out))
}
