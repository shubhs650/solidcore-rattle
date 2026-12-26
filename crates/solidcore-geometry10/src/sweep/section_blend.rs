// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::section_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::sweep::section_blend::*;
pub(crate) use ::solidcore_geometry5::sweep::section_blend::*;
pub(crate) use ::solidcore_geometry6::sweep::section_blend::*;
pub(crate) use ::solidcore_geometry7::sweep::section_blend::*;
use crate::methods::*;

use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::math::det;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::crv_fit::p1::{interp_given_params, interp_knot_vector};
use crate::nurbs::knots::KnotVector;
use crate::nurbs::math::NOW;
use crate::surface::surface::{Surface, SurfaceKind};

/// The frames of a cross-section that is an edge chain of a body: at each station, the chain's
/// point, and the support face's shape read along `leave` there (SolidCraft's `section_frames`,
/// with its rules for the face and the stations passed in as [`FrameOptions`]).
///
/// - The chain is `chain` in order: each edge shares a vertex with the next (the first is
///   turned to run into the second).
/// - The support face is the face bounding every chain edge whose tangent plane, at the first
///   edge's middle, keeps most of the unit `leave`; refused where the most is below
///   `min_in_plane`.
/// - The stations lie at even arc length along the chain (each edge's [`Curve::length`], and its
///   parameter at a length from [`Curve::find_parameter_at_arc_length`]): where the definition is
///   read, not a certified quantity.
/// - At a station `p`, its foot on the face's surface `(u, v)` (by projection), the unit normal
///   `n`, the leave direction `w`, `leave`'s part in the tangent plane made unit, and the
///   parameter direction `(du, dv)` with `S_u du + S_v dv = w`. The surface's own derivatives to
///   third order give the parameter line's exactly: `c' = S_u du + S_v dv`,
///   `c'' = S_uu du^2 + 2 S_uv du dv + S_vv dv^2`,
///   `c''' = S_uuu du^3 + 3 S_uuv du^2 dv + 3 S_uvv du dv^2 + S_vvv dv^3`; `bend` is the curvature
///   vector `(c'' - t (t . c'')) / |c'|^2`, `t` the unit tangent, and `bend_change` its arc-length
///   derivative from `c'''`, each on the spans the line runs into where the station sits on a
///   knot. SolidCraft reads `c'`, `c''`, `c'''` by five-point differences of
///   step a thousandth of the chain: these are those derivatives without the stencils'
///   truncation.
///
/// # Errors
/// `InvalidInput` for stations or `min_in_plane` out of range, a `leave` not finite or of no
/// length, a chain that is empty or does not join end to start, an edge without a curve, no face
/// bounding the whole chain or none keeping `min_in_plane` of `leave`, a `leave` normal to the
/// face at a station, or a surface singular there; those of the lengths, projections and
/// evaluations.
pub fn section_frames(
    k: &crate::kernel::Kernel,
    b: &crate::topology::Brep,
    chain: &[crate::topology::EdgeId],
    leave: Vec3,
    opts: &FrameOptions,
) -> Result<Vec<SectionFrame>> {
    use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
    if !(MIN_STATIONS..=MAX_STATIONS).contains(&opts.stations) {
        return Err(frames_invalid("a section's frames take 2 to 257 stations"));
    }
    if !(opts.min_in_plane.is_finite() && (0.0..=1.0).contains(&opts.min_in_plane)) {
        return Err(frames_invalid(
            "the least in-plane share is between 0 and 1",
        ));
    }
    if !finite(leave) {
        return Err(frames_invalid("a leave direction that is not finite"));
    }
    let leave = leave
        .unitize()
        .map_err(|_| frames_invalid("a leave direction of no length"))?;
    let walk = walk_chain(k, b, chain)?;
    // the support face: every chain edge bounds it, and its plane keeps most of `leave`
    let mut best: Option<(f64, crate::topology::FaceId)> = None;
    for &f in &walk.faces {
        let Some(surf) = crate::topology::face::p2::surface(b, f)? else {
            continue;
        };
        let Ok(foot) = crate::query::api_queries::surface_closest_point(k, surf, walk.middle)
        else {
            continue;
        };
        let Some(&uv) = foot.uvs.first() else {
            continue;
        };
        let d = surf.evaluate(
            k,
            uv,
            1,
            1,
            EvaluateFlags {
                non_zero_tangents: false,
                ..EvaluateFlags::default()
            },
        )?;
        let (Some(su), Some(sv)) = (
            d.get(1).and_then(|r| r.first()),
            d.first().and_then(|r| r.get(1)),
        ) else {
            continue;
        };
        let Ok(n) = su.cross(*sv).unitize() else {
            continue;
        };
        let keeps = (leave - n * leave.dot(n)).length();
        if best.is_none_or(|(s, _)| keeps > s) {
            best = Some((keeps, f));
        }
    }
    let (keeps, face) = best.ok_or_else(|| frames_invalid("no face bounds the whole chain"))?;
    if keeps < opts.min_in_plane {
        return Err(frames_invalid(
            "the leave direction lies in no face at the chain: its tangent plane keeps less than the least asked",
        ));
    }
    let surf = crate::topology::face::p2::surface(b, face)?
        .ok_or_else(|| frames_invalid("the support face has no surface"))?;
    let mut out = Vec::new();
    for s in walk.stations(k, opts.stations)? {
        out.push(frame_at(k, surf, s.p, leave, SpanSide::Outgoing)?);
    }
    Ok(out)
}

/// The frames of a cross-section that is an edge chain of a body, leaving it outward: at each
/// station, the chain's point and the support face's shape read along the face's own direction
/// out across the edge there, so that a blend through the frames continues the face past its
/// edge, whichever side of the face the blend's other end lies on. The outward direction is the
/// edge use's binormal reversed ([`crate::topology::edgeuse::evaluate_binormal`]: square to the
/// edge in the face's tangent plane, into the face); with it as the leave direction, each frame
/// is as [`section_frames`] reads it.
///
/// - The chain and its stations are [`section_frames`]'s.
/// - The support face is the face bounding every chain edge. Where several do (an edge between
///   two faces), it is the one whose outward direction at the first edge's middle runs furthest
///   along `toward` (the direction the blend goes): `toward` only breaks that tie. A face using
///   an edge twice (a seam) is left across its first use.
///
/// # Errors
/// `InvalidInput` for stations out of range, a `toward` not finite or of no length, a chain that
/// is empty or does not join end to start, an edge without a curve, no face bounding the whole
/// chain, a chain edge its support face does not use, or a surface singular at a station; those
/// of the lengths, binormals, projections and evaluations.
pub fn section_frames_outward(
    k: &crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
    chain: &[crate::topology::EdgeId],
    toward: Vec3,
    stations: usize,
) -> Result<Vec<SectionFrame>> {
    if !(MIN_STATIONS..=MAX_STATIONS).contains(&stations) {
        return Err(frames_invalid("a section's frames take 2 to 257 stations"));
    }
    if !finite(toward) {
        return Err(frames_invalid(
            "a direction towards the blend that is not finite",
        ));
    }
    let toward = toward
        .unitize()
        .map_err(|_| frames_invalid("a direction towards the blend of no length"))?;
    let walk = walk_chain(k, b, chain)?;
    let at = walk.stations(k, stations)?;
    let (first, middle) = walk.first_middle;
    let faces = walk.faces;
    // the support face: the one leaving furthest along `toward` where several bound the chain
    let mut best: Option<(f64, crate::topology::FaceId)> = None;
    for f in faces {
        let along = outward(k, b, first, f, middle)?.dot(toward);
        if best.is_none_or(|(s, _)| along > s) {
            best = Some((along, f));
        }
    }
    let (_, face) = best.ok_or_else(|| frames_invalid("no face bounds the whole chain"))?;
    let leaves = at
        .iter()
        .map(|s| outward(k, b, s.edge, face, s.t))
        .collect::<Result<Vec<_>>>()?;
    let surf = crate::topology::face::p2::surface(b, face)?
        .ok_or_else(|| frames_invalid("the support face has no surface"))?;
    at.iter()
        .zip(leaves)
        .map(|(s, w)| {
            frame_at(
                k,
                surf,
                s.p,
                w,
                SpanSide::Material {
                    along_in_edge: s.along_in_edge,
                },
            )
        })
        .collect()
}

/// Face `f`'s direction out across edge `e` at the edge's parameter `t`: the binormal of `f`'s
/// first use of `e`, reversed.
fn outward(
    k: &crate::kernel::Kernel,
    b: &mut crate::topology::Brep,
    e: crate::topology::EdgeId,
    f: crate::topology::FaceId,
    t: f64,
) -> Result<Vec3> {
    use crate::topology::{edge, edgeuse};
    let mut found = None;
    for u in edge::edgeuses(b, e, None, None)? {
        if edgeuse::p1::face(b, u)? == Some(f) {
            found = Some(u);
            break;
        }
    }
    let u = found.ok_or_else(|| frames_invalid("a chain edge its support face does not use"))?;
    let into = edgeuse::evaluate_binormal(k, b, u, t, true, &edgeuse::BinormalOptions::default())?;
    Ok(-into.binormal)
}

/// An edge chain walked for its frames: what [`walk_chain`] returns, and what
/// [`Walk::station_points`] reads.
pub struct Walk {
    runs: Vec<Run>,
    /// The faces bounding every edge of the chain.
    faces: Vec<crate::topology::FaceId>,
    /// The first edge and the parameter of its middle.
    first_middle: (crate::topology::EdgeId, f64),
    /// The first edge's middle point.
    middle: Point3,
}

/// The chain `chain` of `b`: each edge turned to run on from the one before (the first to run
/// into the second), the faces bounding all of them, and the first edge's middle.
///
/// # Errors
/// `InvalidInput` for a chain that is empty or does not join end to start, or an edge without
/// a curve; those of the topology and the evaluation.
pub fn walk_chain(
    k: &crate::kernel::Kernel,
    b: &crate::topology::Brep,
    chain: &[crate::topology::EdgeId],
) -> Result<Walk> {
    use crate::topology::{edge, edgeuse::p1 as eu};
    if chain.is_empty() {
        return Err(frames_invalid("an empty chain"));
    }
    // each edge's run: its curve, interval and whether it runs backwards in the chain
    let ends = |e| -> Result<(
        Option<crate::topology::VertexId>,
        Option<crate::topology::VertexId>,
    )> { Ok((edge::start_vertex(b, e)?, edge::end_vertex(b, e)?)) };
    let mut runs = Vec::new();
    let mut at: Option<crate::topology::VertexId> = None;
    for (i, &e) in chain.iter().enumerate() {
        let (s, t) = ends(e)?;
        let backwards = match (i, at) {
            // the first runs into the second
            (0, _) => match chain.get(1) {
                Some(&next) => {
                    let (ns, nt) = ends(next)?;
                    !(t.is_some() && (t == ns || t == nt))
                }
                None => false,
            },
            (_, Some(v)) if s == Some(v) => false,
            (_, Some(v)) if t == Some(v) => true,
            _ => {
                return Err(frames_invalid(
                    "a chain whose edges do not join end to start",
                ))
            }
        };
        at = if backwards { s } else { t };
        let curve = edge::evaluation_curve(b, e)?
            .ok_or_else(|| frames_invalid("a chain edge without a curve"))?;
        let ivl = edge::interval(b, e)?;
        runs.push(Run {
            edge: e,
            curve,
            ivl,
            backwards,
        });
    }
    // the faces every chain edge bounds
    let faces_of = |e| -> Result<Vec<crate::topology::FaceId>> {
        let mut out = Vec::new();
        for u in edge::edgeuses(b, e, None, None)? {
            if let Some(f) = eu::face(b, u)? {
                if !out.contains(&f) {
                    out.push(f);
                }
            }
        }
        Ok(out)
    };
    let first = runs
        .first()
        .ok_or_else(|| frames_invalid("an empty chain"))?;
    let middle_t = first.ivl.evaluate(0.5);
    let middle = first.curve.evaluate_point(k, middle_t)?;
    let mut faces = faces_of(first.edge)?;
    for run in runs.iter().skip(1) {
        let theirs = faces_of(run.edge)?;
        faces.retain(|f| theirs.contains(f));
    }
    let first_middle = (first.edge, middle_t);
    Ok(Walk {
        runs,
        faces,
        first_middle,
        middle,
    })
}

impl Walk {
    /// `count` stations at even arc length along the chain, its ends included.
    ///
    /// # Errors
    /// `InvalidInput` for an edge whose length is not finite or a chain of no length; those of
    /// the lengths and evaluations.
    fn stations(&self, k: &crate::kernel::Kernel, count: usize) -> Result<Vec<Station>> {
        let mut lengths = Vec::new();
        for run in &self.runs {
            let chord = run
                .curve
                .evaluate_point(k, run.ivl.min())?
                .distance(run.curve.evaluate_point(k, run.ivl.max())?);
            let len = run.curve.length(k, &run.ivl, 1e-9 * (1.0 + chord))?;
            if !(len.is_finite() && len >= 0.0) {
                return Err(frames_invalid("a chain edge whose length is not finite"));
            }
            lengths.push(len);
        }
        let total: f64 = lengths.iter().sum();
        if !(total.is_finite() && total > 0.0) {
            return Err(frames_invalid("a chain of no length"));
        }
        let mut out = Vec::new();
        #[allow(clippy::cast_precision_loss)] // at most MAX_STATIONS
        let last = (count - 1) as f64;
        for i in 0..count {
            #[allow(clippy::cast_precision_loss)] // at most MAX_STATIONS
            let s = total * (i as f64) / last;
            // the run the station is on, and how far along it
            let mut left = s;
            let mut pick = 0;
            for (j, &l) in lengths.iter().enumerate() {
                pick = j;
                if left <= l || j + 1 == lengths.len() {
                    break;
                }
                left -= l;
            }
            let (run, &len) = (
                self.runs
                    .get(pick)
                    .ok_or_else(|| frames_invalid("a chain's run"))?,
                lengths
                    .get(pick)
                    .ok_or_else(|| frames_invalid("a chain's run"))?,
            );
            let (curve, ivl) = (&run.curve, &run.ivl);
            // `clamp(0.0, len)` without its panic
            let left = if left < 0.0 {
                0.0
            } else if left > len {
                len
            } else {
                left
            };
            let t = if run.backwards {
                if left >= len {
                    ivl.min()
                } else {
                    curve
                        .find_parameter_at_arc_length(k, ivl.max(), -left)?
                        .end_param
                }
            } else if left >= len {
                ivl.max()
            } else {
                curve
                    .find_parameter_at_arc_length(k, ivl.min(), left)?
                    .end_param
            };
            // `clamp(ivl.min(), ivl.max())` without its panic on a reversed or NaN interval
            let t = if t < ivl.min() {
                ivl.min()
            } else if t > ivl.max() {
                ivl.max()
            } else {
                t
            };
            let span = (ivl.max() - ivl.min()).abs();
            let end_tol = 1e-12 * span.max(1.0);
            let along_in_edge = if t <= ivl.min() + end_tol {
                curve
                    .evaluate(k, ivl.min(), 1, true, true)
                    .ok()
                    .and_then(|d| d.get(1).copied())
                    .and_then(|v| v.unitize().ok())
            } else if t >= ivl.max() - end_tol {
                curve
                    .evaluate(k, ivl.max(), 1, false, true)
                    .ok()
                    .and_then(|d| d.get(1).copied())
                    .and_then(|v| (-v).unitize().ok())
            } else {
                None
            };
            out.push(Station {
                edge: run.edge,
                t,
                p: curve.evaluate_point(k, t)?,
                along_in_edge,
            });
        }
        Ok(out)
    }

    /// The points of `count` stations at even arc length along the chain, its ends included:
    /// the stations [`section_frames`] reads its frames at.
    ///
    /// # Errors
    /// `InvalidInput` for a count outside [`MIN_STATIONS`] ..= [`MAX_STATIONS`]; those of the
    /// lengths and evaluations.
    pub fn station_points(&self, k: &crate::kernel::Kernel, count: usize) -> Result<Vec<Point3>> {
        if !(MIN_STATIONS..=MAX_STATIONS).contains(&count) {
            return Err(frames_invalid("a section's frames take 2 to 257 stations"));
        }
        Ok(self.stations(k, count)?.into_iter().map(|s| s.p).collect())
    }
}

/// The frame at `p` on `surf` leaving along `leave`'s part in the tangent plane
/// ([`section_frames`]).
fn frame_at(
    k: &crate::kernel::Kernel,
    surf: &Surface,
    p: Point3,
    leave: Vec3,
    span_side: SpanSide,
) -> Result<SectionFrame> {
    use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
    use crate::nurbs::knots::Side;
    let foot = crate::query::api_queries::surface_closest_point(k, surf, p)?;
    let uv = *foot
        .uvs
        .first()
        .ok_or_else(|| frames_invalid("a station with no foot on the support face"))?;
    // A geometrically smooth knot may change parameter speed. Choose the outgoing span
    // with its own Jacobian, then use that same span for all three derivatives.
    let mut sides = (Side::Left, Side::Left);
    for _ in 0..4 {
        let d = surf.evaluate(
            k,
            uv,
            3,
            3,
            EvaluateFlags {
                u_side: sides.0,
                v_side: sides.1,
                non_zero_tangents: false,
                ..EvaluateFlags::default()
            },
        )?;
        let at = |i: usize, j: usize| -> Result<Vec3> {
            d.get(i)
                .and_then(|r| r.get(j))
                .copied()
                .ok_or_else(|| frames_invalid("a surface's derivatives"))
        };
        let (su, sv) = (at(1, 0)?, at(0, 1)?);
        let n = su
            .cross(sv)
            .unitize()
            .map_err(|_| frames_invalid("a support surface singular at a station"))?;
        let w = (leave - n * leave.dot(n)).unitize().map_err(|_| {
            frames_invalid("a leave direction normal to the support face at a station")
        })?;
        // S_u du + S_v dv = w, by its normal equations
        let (a, bb, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let det = a * c - bb * bb;
        #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
        if !(det > 0.0) {
            return Err(frames_invalid("a support surface singular at a station"));
        }
        let du = (c * w.dot(su) - bb * w.dot(sv)) / det;
        let dv = (a * w.dot(sv) - bb * w.dot(su)) / det;
        let side = |d: f64, current| {
            if d < 0.0 {
                Side::Right
            } else if d > 0.0 {
                Side::Left
            } else {
                current
            }
        };
        let target = match span_side {
            SpanSide::Outgoing => (side(du, sides.0), side(dv, sides.1)),
            SpanSide::Material { along_in_edge } => {
                let (du_in, dv_in) = (-du, -dv);
                if let Some(along) = along_in_edge {
                    let t_proj = along - n * along.dot(n);
                    let du_a = (c * t_proj.dot(su) - bb * t_proj.dot(sv)) / det;
                    let dv_a = (a * t_proj.dot(sv) - bb * t_proj.dot(su)) / det;
                    let scale = det::hypot(du_a, dv_a);
                    let pick = |d_a: f64, d_in: f64, cur| {
                        let d = if scale > 1e-12 && d_a.abs() > 1e-9 * scale {
                            d_a
                        } else {
                            d_in
                        };
                        side(d, cur)
                    };
                    (pick(du_a, du_in, sides.0), pick(dv_a, dv_in, sides.1))
                } else {
                    (side(du_in, sides.0), side(dv_in, sides.1))
                }
            }
        };
        if target != sides {
            sides = target;
            continue;
        }
        let c1 = at(1, 0)? * du + at(0, 1)? * dv;
        let c2 = at(2, 0)? * (du * du) + at(1, 1)? * (2.0 * du * dv) + at(0, 2)? * (dv * dv);
        let c3 = at(3, 0)? * (du * du * du)
            + at(2, 1)? * (3.0 * du * du * dv)
            + at(1, 2)? * (3.0 * du * dv * dv)
            + at(0, 3)? * (dv * dv * dv);
        let (bend, bend_change) = shape(c1, c2, c3)?;
        if !(finite(bend) && finite(bend_change)) {
            return Err(frames_invalid("a station's shape is not finite"));
        }
        return Ok(SectionFrame {
            p,
            leave: w,
            bend,
            bend_change,
        });
    }
    let msg = match span_side {
        SpanSide::Outgoing => "no consistent outgoing span for the support frame",
        SpanSide::Material { .. } => "no consistent material span for the support frame",
    };
    Err(frames_invalid(msg))
}
