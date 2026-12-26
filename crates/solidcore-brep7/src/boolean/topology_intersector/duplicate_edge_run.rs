// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::duplicate_edge_run` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::boolean::topology_intersector::duplicate_edge_run::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::boolean::BooleanStage;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::intersect::curve_class::p1::{CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::math::gamma;
use crate::query::api_queries::curve_closest_point;
use crate::surface::surface::p2::SurfaceKind;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, VertexId};
use crate::EntityRef;

use super::coincident_strip::FacePairIntersection;
use super::p1::can_imprint;
use super::p2::IntersectorBrepP2;

/// Certified 3D half-space proof that the intersection curve piece `curve_3d` over `interval`
/// and its adjacent exterior interval `adj_interval` stay out of `fe_id`'s interior across a
/// planar neighbour face `Z` of edge `eid`:
/// - `E`'s curve lies in `Z`'s plane within `plane_eps <= e_tol`,
/// - every hull point of `interval` and of `adj_interval` stays at or outside `E`'s tolerance
///   band (`s <= e_tol + round_err`, so the approximate SSI curve never enters `fe_id` beyond
///   `E`'s zone), and
/// - `adj_interval`'s midpoint lies strictly outside `Z`'s tolerance band
///   (`s < -(e_tol + round_err)`).
#[allow(clippy::too_many_arguments)]
fn proved_outside_planar_neighbour<O: ClassObject + 'static>(
    k: &Kernel,
    brep: &impl IntersectorBrepP2<O>,
    b_e: &Brep,
    eid: EdgeId,
    fe_id: FaceId,
    e_tol: f64,
    binorm_3d: Vec3,
    binorm_len: f64,
    curve_3d_handle: O,
    interval: Extent1d,
    adj_interval: Extent1d,
) -> Result<bool> {
    let Some(curve_3d) = brep.curve(curve_3d_handle) else {
        return Ok(false);
    };
    let Some(hull_3d) = curve_3d.piece_hull_points(&interval) else {
        return Ok(false);
    };
    if hull_3d.is_empty() {
        return Ok(false);
    }
    let Some(adj_hull_3d) = curve_3d.piece_hull_points(&adj_interval) else {
        return Ok(false);
    };
    if adj_hull_3d.is_empty() {
        return Ok(false);
    }
    let Ok(e_rec) = b_e.edge(eid) else {
        return Ok(false);
    };
    let Some(e_curve) = e_rec.curve.as_ref() else {
        return Ok(false);
    };
    let Some(e_hull) = e_curve.piece_hull_points(&e_rec.interval) else {
        return Ok(false);
    };
    if e_hull.is_empty() {
        return Ok(false);
    }
    let q_adj_mid = curve_3d.evaluate_point(k, 0.5 * (adj_interval.min() + adj_interval.max()))?;

    let e_faces = edge::faces(b_e, eid, None)?;
    for z_id in e_faces.into_iter().filter(|&f| f != fe_id) {
        let Some(z_surf) = b_e.face(z_id)?.surface.as_ref() else {
            continue;
        };
        let SurfaceKind::Plane(plane) = z_surf.kind() else {
            continue;
        };
        let pos = plane.position();
        let n_raw = pos.z_axis();
        if !n_raw.is_initialized() {
            continue;
        }
        let n_len = n_raw.length();
        if !n_len.is_finite() || n_len <= EFF_ZERO {
            continue;
        }
        let n_z = n_raw / n_len;
        let p0 = pos.origin();

        // Orient `n_in` toward `fe`'s interior along `E`.
        let dot_b = binorm_3d.dot(n_z) / binorm_len;
        if !dot_b.is_finite() || dot_b.abs() <= 1e-3 {
            continue;
        }
        let n_in = if dot_b > 0.0 { n_z } else { -n_z };

        // Certify `E`'s curve piece lies in `Z`'s plane within `plane_eps <= e_tol`.
        let mut plane_eps = 0.0_f64;
        let mut e_in_plane = true;
        for &(h, herr) in &e_hull {
            let d = (h - p0).dot(n_in).abs() + 2.0 * herr;
            if !d.is_finite() || d > e_tol {
                e_in_plane = false;
                break;
            }
            if d > plane_eps {
                plane_eps = d;
            }
        }
        if !e_in_plane {
            continue;
        }

        let round_err = |q: Point3, err: f64| {
            let d = q - p0;
            plane_eps + 2.0 * err + (d.x.abs() + d.y.abs() + d.z.abs()) * gamma(6)
        };
        // Adjacent interval must move strictly outside `Z`'s tolerance band.
        let s_adj_mid = (q_adj_mid - p0).dot(n_in);
        if !s_adj_mid.is_finite() || s_adj_mid >= -(e_tol + round_err(q_adj_mid, 0.0)) {
            continue;
        }
        // Neither the stub nor the adjacent interval may enter `fe`'s interior past `E`'s zone.
        let stays_out_of_interior = |hull: &[(Point3, f64)]| {
            hull.iter().all(|&(q, qerr)| {
                let s = (q - p0).dot(n_in);
                let err = e_tol + round_err(q, qerr);
                s.is_finite() && err.is_finite() && s <= err
            })
        };
        if stays_out_of_interior(&hull_3d) && stays_out_of_interior(&adj_hull_3d) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Certified proof that the intersection curve piece over `interval` (and its adjacent
/// exterior interval `adj_interval`) stays out of `fe_handle`'s interior across boundary edge
/// `e_handle` and leaves strictly to the exterior side on `adj_interval`.
///
/// First tries a certified 3D half-space proof against any planar neighbour face `Z` of `E`
/// ([`proved_outside_planar_neighbour`], which handles curved planar-section boundary edges
/// such as mitre ellipses on tori/cones), and otherwise falls back to a certified UV-space
/// half-space proof when `E`'s UV trim on `fe` is a straight UV line (iso-curves and linear
/// UV trims). Returns `Ok(false)` whenever neither proof certifies exterior placement.
#[allow(clippy::too_many_arguments)]
fn proved_outside_trim<O: ClassObject + 'static>(
    k: &Kernel,
    brep: &mut impl IntersectorBrepP2<O>,
    e_handle: O,
    fe_handle: O,
    curve_3d_handle: O,
    uv_handle: Option<O>,
    e_tol: f64,
    interval: Extent1d,
    adj_interval: Extent1d,
    v_t: f64,
    v_pt: Point3,
) -> Result<bool> {
    // 1. Evaluate the exact 3D inward binormal of `fe` along `E` near `V` (requires `&mut brep`).
    let Some(eu_handle) = brep.edge_edgeuse_of_face(e_handle, fe_handle)? else {
        return Ok(false);
    };
    let Some(e_ivl) = brep.edge_interval(e_handle) else {
        return Ok(false);
    };
    let eval_t = {
        let near_min = match edge_of(brep, e_handle)
            .and_then(|(b, eid)| b.edge(eid).ok())
            .and_then(|rec| rec.curve.as_ref())
        {
            Some(c) => {
                let p0 = c.evaluate_point(k, e_ivl.min())?;
                let p1 = c.evaluate_point(k, e_ivl.max())?;
                p0.distance(v_pt) <= p1.distance(v_pt)
            }
            None => true,
        };
        let span = e_ivl.max() - e_ivl.min();
        if near_min {
            e_ivl.min() + 0.01 * span
        } else {
            e_ivl.max() - 0.01 * span
        }
    };
    let binorm_3d = match brep.edgeuse_evaluate_binormal(k, eu_handle, eval_t) {
        Ok(b) if b.is_initialized() => b,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        _ => return Ok(false),
    };
    let binorm_len = binorm_3d.length();
    if !binorm_len.is_finite() || binorm_len <= EFF_ZERO {
        return Ok(false);
    }

    let Some((b_e, eid)) = edge_of(brep, e_handle) else {
        return Ok(false);
    };
    let Some((fe_brep, fe_id)) = face_of(brep, fe_handle) else {
        return Ok(false);
    };
    if !core::ptr::eq(core::ptr::from_ref(b_e), core::ptr::from_ref(fe_brep)) {
        return Ok(false);
    }

    // 2. Certified 3D half-space proof against any planar neighbour face `Z` of `E`.
    if proved_outside_planar_neighbour(
        k,
        brep,
        b_e,
        eid,
        fe_id,
        e_tol,
        binorm_3d,
        binorm_len,
        curve_3d_handle,
        interval,
        adj_interval,
    )? {
        return Ok(true);
    }

    // 3. Certified UV-space half-space proof when `E`'s UV trim on `fe` is a straight UV line.
    let Some(uv_handle) = uv_handle else {
        return Ok(false);
    };
    let Some(eu) = single_edgeuse_on(b_e, eid, fe_id)? else {
        return Ok(false);
    };
    let Some(trim_uv) = eu1::uv_trim_curve(b_e, eu)?.0 else {
        return Ok(false);
    };
    let trim_ivl = trim_uv.natural_interval();
    let Some(trim_hull) = trim_uv.piece_hull_points(&trim_ivl) else {
        return Ok(false);
    };
    let (Some(&(a_uv, _)), Some(&(b_uv, _))) = (trim_hull.first(), trim_hull.last()) else {
        return Ok(false);
    };
    let dx = b_uv.x - a_uv.x;
    let dy = b_uv.y - a_uv.y;
    let seg_len = (dx * dx + dy * dy).sqrt();
    if !seg_len.is_finite() || seg_len <= EFF_ZERO {
        return Ok(false);
    }
    let n_left = (-dy / seg_len, dx / seg_len);
    let mut trim_eps = 0.0_f64;
    for &(h, herr) in &trim_hull {
        let dev = ((h.x - a_uv.x) * n_left.0 + (h.y - a_uv.y) * n_left.1).abs() + 2.0 * herr;
        if !dev.is_finite() {
            return Ok(false);
        }
        if dev > trim_eps {
            trim_eps = dev;
        }
    }
    if trim_eps > 1e-10 * seg_len.max(1.0) {
        return Ok(false);
    }

    let Some(surf) = b_e.face(fe_id)?.surface.as_ref() else {
        return Ok(false);
    };
    let mid_uv = Point2::new(0.5 * (a_uv.x + b_uv.x), 0.5 * (a_uv.y + b_uv.y));
    let (_, su, sv) = surf.evaluate_1st_derivatives(k, mid_uv, false, false)?;
    let d_left_3d = su * n_left.0 + sv * n_left.1;
    let d_left_len = d_left_3d.length();
    if !d_left_len.is_finite() || d_left_len <= EFF_ZERO {
        return Ok(false);
    }
    let cos_align = d_left_3d.dot(binorm_3d) / (d_left_len * binorm_len);
    if !cos_align.is_finite() || cos_align.abs() <= 0.5 {
        return Ok(false);
    }
    let n_in = if cos_align > 0.0 {
        n_left
    } else {
        (-n_left.0, -n_left.1)
    };

    let Some(uv_crv) = brep.curve(uv_handle) else {
        return Ok(false);
    };
    let Some(uv_hull) = uv_crv.piece_hull_points(&interval) else {
        return Ok(false);
    };
    if uv_hull.is_empty() {
        return Ok(false);
    }
    let Some(adj_uv_hull) = uv_crv.piece_hull_points(&adj_interval) else {
        return Ok(false);
    };
    if adj_uv_hull.is_empty() {
        return Ok(false);
    }
    let uv_tol = e_tol / d_left_len;
    if !uv_tol.is_finite() {
        return Ok(false);
    }
    let signed_inward = |q: Point3| (q.x - a_uv.x) * n_in.0 + (q.y - a_uv.y) * n_in.1;
    let round_err = |q: Point3, err: f64| {
        trim_eps + 2.0 * err + ((q.x - a_uv.x).abs() + (q.y - a_uv.y).abs()) * gamma(6)
    };

    // Ensure `uv_crv` lies on the same periodic copy of `trim_uv` at vertex `V`.
    let q_v = uv_crv.evaluate_point(k, v_t)?;
    let t_along = ((q_v.x - a_uv.x) * dx + (q_v.y - a_uv.y) * dy) / (seg_len * seg_len);
    if !t_along.is_finite()
        || !(-0.01..=1.01).contains(&t_along)
        || signed_inward(q_v).abs() > 1e-3 * seg_len.max(1.0)
    {
        return Ok(false);
    }

    // Adjacent interval must move strictly outside `fe`'s UV trim band.
    let q_adj_mid = uv_crv.evaluate_point(k, 0.5 * (adj_interval.min() + adj_interval.max()))?;
    let s_adj_mid = signed_inward(q_adj_mid);
    if !s_adj_mid.is_finite() || s_adj_mid >= -(uv_tol + round_err(q_adj_mid, 0.0)) {
        return Ok(false);
    }

    // Neither the stub nor the adjacent interval may enter `fe`'s interior past `E`'s zone.
    let stays_out_of_interior = |hull: &[(Point3, f64)]| {
        hull.iter().all(|&(q, qerr)| {
            let s = signed_inward(q);
            let err = uv_tol + round_err(q, qerr);
            s.is_finite() && err.is_finite() && s <= err
        })
    };
    Ok(stays_out_of_interior(&uv_hull) && stays_out_of_interior(&adj_uv_hull))
}

/// Drops, in each non-coincident face pair `(F1, F2)`, a grazing stub along a boundary edge
/// `E` of one face (`F_e`) right before an end vertex `V` of `E`, when:
/// - the adjacent interval across the free end `P` leaves `F_e` (`Unknown`),
/// - the intersection curve over the stub and its adjacent interval is certified by
///   convex-hull enclosure to stay out of `F_e`'s interior past `E`'s tolerance band (via a
///   planar neighbour face `Z` in 3D or a straight UV trim line) and the adjacent interval's
///   midpoint lies strictly outside `E`'s tolerance band on the exterior side
///   ([`proved_outside_trim`]),
/// - `E`'s other faces `Z` have no curve along `E` against the opposite face `F_f`, and
/// - no other curve interval in the intersection meets `P`.
///
/// The exact contact at `V` is preserved by adding `V`'s 3D point to the pair's single-point
/// intersections (if not already covered). Any case whose side cannot be certified is kept.
///
/// # Errors
///
/// Cancellation; mismatched classification lengths; curve evaluation and topology errors.
pub fn drop_grazing_edge_spurs<O: ClassObject + 'static>(
    k: &Kernel,
    brep: &mut impl IntersectorBrepP2<O>,
    intersections: &mut [FacePairIntersection<O>],
) -> Result<usize> {
    // Collect candidates under `&*brep` first so the UV side proof can borrow `&mut brep`
    // for `edgeuse_evaluate_binormal` without aliasing `intersections`.
    struct Candidate<O> {
        pi: usize,
        ci: usize,
        ll: usize,
        e_handle: O,
        fe_handle: O,
        curve_3d_handle: O,
        uv_handle: Option<O>,
        e_tol: f64,
        interval: Extent1d,
        adj_interval: Extent1d,
        v_t: f64,
        v_pt: Point3,
    }
    let mut candidates: Vec<Candidate<O>> = Vec::new();
    {
        let g = &*brep;
        for (pi, (f1, f2, are_coincident, fi, _)) in intersections.iter().enumerate() {
            if *are_coincident {
                continue;
            }
            let [cc_3d, cc_uv1, cc_uv2] = &fi.cc_curves;
            for (ci, (c1, c2)) in fi.cc1.iter().zip(fi.cc2.iter()).enumerate() {
                if c1.size() != c2.size() {
                    return Err(SolidError::boolean_defect(
                        OP_SPUR,
                        BooleanStage::Intersect,
                        "the two classifications of one curve differ in length, though the \
                         intersection homogenizes them first",
                    ));
                }
                let at = cc_3d.iter().position(|&h| Some(h) == c1.curve());
                let uv_on = |list: &[O]| at.and_then(|j| list.get(j).copied());
                for ll in 0..c1.size() {
                    k.check_cancelled(OP_SPUR)?;
                    for (e_is_1, (on_e, on_f), (fe_handle, ff_handle), uv_handle) in [
                        (true, (c1, c2), (*f1, *f2), uv_on(cc_uv1)),
                        (false, (c2, c1), (*f2, *f1), uv_on(cc_uv2)),
                    ] {
                        let Some(curve_3d_handle) = on_e.curve() else {
                            continue;
                        };
                        let ivl_e = on_e.at(ll)?;
                        let ivl_f = on_f.at(ll)?;
                        if !can_imprint(ivl_f.mid.point_class()) {
                            continue;
                        }
                        let Some(e_handle) = ivl_e.mid.object() else {
                            continue;
                        };
                        let Some(ends) = partial_edge_run(g, ivl_e) else {
                            continue;
                        };
                        let (b_e, eid, v1, v2) = ends;
                        let start_v = (ivl_e.start.point_class() == PointClassType::Vertex)
                            .then(|| ivl_e.start.object().and_then(|o| vertex_of(g, b_e, o)))
                            .flatten()
                            .filter(|&v| v == v1 || v == v2);
                        let end_v = (ivl_e.end.point_class() == PointClassType::Vertex)
                            .then(|| ivl_e.end.object().and_then(|o| vertex_of(g, b_e, o)))
                            .flatten()
                            .filter(|&v| v == v1 || v == v2);
                        let (p_is_start, v_t, p_t) = match (start_v, end_v) {
                            (Some(_), None)
                                if ivl_e.end.point_class() == PointClassType::Edge
                                    && end_on_edge(
                                        g,
                                        ends,
                                        ivl_e.end.point_class(),
                                        ivl_e.end.object(),
                                    ) =>
                            {
                                (false, ivl_e.interval.min(), ivl_e.interval.max())
                            }
                            (None, Some(_))
                                if ivl_e.start.point_class() == PointClassType::Edge
                                    && end_on_edge(
                                        g,
                                        ends,
                                        ivl_e.start.point_class(),
                                        ivl_e.start.object(),
                                    ) =>
                            {
                                (true, ivl_e.interval.max(), ivl_e.interval.min())
                            }
                            _ => continue,
                        };
                        // Adjacent interval across the free end `p_end` must leave `fe` outside.
                        let adj_ll = if p_is_start {
                            ll.checked_sub(1)
                        } else {
                            (ll + 1 < on_e.size()).then_some(ll + 1)
                        };
                        let Some(adj_ll) = adj_ll else {
                            continue;
                        };
                        let adj_ivl = on_e.at(adj_ll)?;
                        if adj_ivl.mid.point_class() != PointClassType::Unknown {
                            continue;
                        }
                        let adj_interval = adj_ivl.interval;
                        // `E` must be a non-seam manifold edge of `fe` with at least one other face `Z`.
                        let Some((fe_brep, fe_id)) = face_of(g, fe_handle) else {
                            continue;
                        };
                        if !core::ptr::eq(core::ptr::from_ref(fe_brep), core::ptr::from_ref(b_e)) {
                            continue;
                        }
                        let e_faces = edge::faces(b_e, eid, None)?;
                        if e_faces.iter().filter(|&&f| f == fe_id).count() != 1 {
                            continue;
                        }
                        let zs: Vec<FaceId> = e_faces.into_iter().filter(|&f| f != fe_id).collect();
                        if zs.is_empty() {
                            continue;
                        }
                        // Check that no `(ff, z)` pair in `intersections` runs along `E`.
                        let Some((ff_brep, ff_id)) = face_of(g, ff_handle) else {
                            continue;
                        };
                        let mut supported_by_z = false;
                        for (of1, of2, _, ofi, _) in intersections.iter() {
                            let (z_handle, f_handle, z_is_1) = if e_is_1 {
                                (*of1, *of2, true)
                            } else {
                                (*of2, *of1, false)
                            };
                            let Some((ob_f, of_id)) = face_of(g, f_handle) else {
                                continue;
                            };
                            let Some((ob_z, oz_id)) = face_of(g, z_handle) else {
                                continue;
                            };
                            if !core::ptr::eq(core::ptr::from_ref(ob_f), core::ptr::from_ref(ff_brep))
                                || of_id != ff_id
                                || !core::ptr::eq(core::ptr::from_ref(ob_z), core::ptr::from_ref(b_e))
                                || !zs.contains(&oz_id)
                            {
                                continue;
                            }
                            let ccs = if z_is_1 { &ofi.cc1 } else { &ofi.cc2 };
                            for occ in ccs {
                                for oll in 0..occ.size() {
                                    if let Some((ob, oe)) =
                                        occ.at(oll)?.mid.object().and_then(|o| edge_of(g, o))
                                    {
                                        if core::ptr::eq(core::ptr::from_ref(ob), core::ptr::from_ref(b_e)) && oe == eid {
                                            supported_by_z = true;
                                            break;
                                        }
                                    }
                                }
                                if supported_by_z {
                                    break;
                                }
                            }
                            if supported_by_z {
                                break;
                            }
                        }
                        if supported_by_z {
                            continue;
                        }
                        // Check that no other interval anywhere in `intersections` has an end near `p_pt`.
                        let Some(p_pt) = point_of(k, g, on_e, p_t)? else {
                            continue;
                        };
                        let Some(v_pt) = point_of(k, g, on_e, v_t)? else {
                            continue;
                        };
                        let e_tol = ivl_e.mid.obj_zone_tol_3d(k, g)?;
                        let mut other_event_at_p = false;
                        'scan: for (opi, (_, _, _, ofi, _)) in intersections.iter().enumerate() {
                            for (oci, (oc1, oc2)) in ofi.cc1.iter().zip(ofi.cc2.iter()).enumerate()
                            {
                                if oc1.size() != oc2.size() {
                                    continue;
                                }
                                for oll in 0..oc1.size() {
                                    if opi == pi && oci == ci && (oll == ll || oll == adj_ll) {
                                        continue;
                                    }
                                    let (oi1, oi2) = (oc1.at(oll)?, oc2.at(oll)?);
                                    if !can_imprint(oi1.mid.point_class())
                                        || !can_imprint(oi2.mid.point_class())
                                    {
                                        continue;
                                    }
                                    for (t_end, pc1, pc2) in [
                                        (oi1.interval.min(), &oi1.start, &oi2.start),
                                        (oi1.interval.max(), &oi1.end, &oi2.end),
                                    ] {
                                        if !can_imprint(pc1.point_class())
                                            || !can_imprint(pc2.point_class())
                                        {
                                            continue;
                                        }
                                        let Some(q) = point_of(k, g, oc1, t_end)? else {
                                            continue;
                                        };
                                        let q_tol = e_tol
                                            .max(pc1.obj_zone_tol_3d(k, g)?)
                                            .max(pc2.obj_zone_tol_3d(k, g)?);
                                        if q.distance(p_pt) <= q_tol {
                                            other_event_at_p = true;
                                            break 'scan;
                                        }
                                    }
                                }
                            }
                        }
                        if other_event_at_p {
                            continue;
                        }
                        candidates.push(Candidate {
                            pi,
                            ci,
                            ll,
                            e_handle,
                            fe_handle,
                            curve_3d_handle,
                            uv_handle,
                            e_tol,
                            interval: ivl_e.interval,
                            adj_interval,
                            v_t,
                            v_pt,
                        });
                        break;
                    }
                }
            }
        }
    }

    // Certify each candidate's exterior side before removing it.
    let mut drops: Vec<(usize, usize, usize, Point3)> = Vec::new();
    for cand in candidates {
        if proved_outside_trim(
            k,
            brep,
            cand.e_handle,
            cand.fe_handle,
            cand.curve_3d_handle,
            cand.uv_handle,
            cand.e_tol,
            cand.interval,
            cand.adj_interval,
            cand.v_t,
            cand.v_pt,
        )? {
            drops.push((cand.pi, cand.ci, cand.ll, cand.v_pt));
        }
    }
    // Remove in reverse index order so earlier indices stay valid.
    let mut dropped = 0;
    for (pi, ci, ll, v_pt) in drops.into_iter().rev() {
        let Some((_, _, _, fi, int_pts)) = intersections.get_mut(pi) else {
            continue;
        };
        let (Some(c1), Some(c2)) = (fi.cc1.get_mut(ci), fi.cc2.get_mut(ci)) else {
            continue;
        };
        c1.remove_at(ll)?;
        c2.remove_at(ll)?;
        let tol = crate::geom::tol::zone_tol3d(k, crate::geom::tol::USE_DEFAULT);
        if !int_pts.iter().any(|p| p.distance(v_pt) <= tol) {
            int_pts.push(v_pt);
        }
        dropped += 1;
    }
    Ok(dropped)
}
