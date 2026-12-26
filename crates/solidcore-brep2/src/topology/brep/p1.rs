// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::brep::p1::*;
pub(crate) use ::solidcore_geometry6::topology::brep::p1::*;
pub(crate) use ::solidcore_brep1::topology::brep::p1::*;
use crate::methods::*;

use std::collections::BTreeMap;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::{SideOpen, TopologyFailure};
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::sag_is_kind_of;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::{with_mark_lock, MarkType, ALL_MARKS};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::heal::face_props::LoopObject;
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::nurbs::knots::Side;
use crate::query::brep::BrepFaceServices;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::p2::{BlendEndType, CurvatureType, DerivSurfDefinition};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, AttributeFilter};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse;
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{
    Brep, BrepEdit, EdgeId, EdgeuseId, FaceId, LoopId, RegionId, ShellId, VertexId, VertexuseId,
};

// `SmBoolean` `TRUE` / `FALSE`.
use crate::error::SM_FALSE as FALSE;
use crate::error::SM_TRUE as TRUE;

/// `GetTopologicalEdges`: the edges `SmEdge::IsTopological` (default gain) accepts:
/// those removable by merging their two faces.
///
/// Not upstream (WR-792, #23077): the edges are tested on a trial copy of `b`
/// ([`Brep::clone_for_trial_keeping_definitions`], the same ids), never on `b` itself.
/// The test prepares a merge: it expands the covering face's surface in place and drops
/// that face's UV trims, and only the merge sets the face's domain anew. Upstream tests on
/// the B-rep, and a caller that keeps the edges it lists (a keep list) leaves each face it
/// covered on the expanded surface under its old domain (a revolution's NURB
/// re-parameterised, its trims off it). The copy takes the expansions instead, in the same
/// edge order, so the list is upstream's.
///
/// # Errors
///
/// Those of [`edge::is_topological`] and of the trial copy (a trimmed surface cache in
/// use: no caller asks from inside a solve).
pub fn topological_edges(k: &Kernel, b: &Brep) -> Result<Vec<EdgeId>> {
    let mut trial = b.clone_for_trial_keeping_definitions()?;
    let mut out = Vec::new();
    for e in edges(&trial, None)? {
        if edge::is_topological(k, &mut trial, e, 1.0)?.is_topological {
            out.push(e);
        }
    }
    Ok(out)
}

/// `IsDegenerate`: whether every vertex lies within `tol_3d` of the first and the
/// B-rep's bounding box is point sized to `tol_3d`.
///
/// # Errors
///
/// [`SolidError::Unported`] when the vertex check passes: the bounding box is
/// `SmBrep::CalculateBoundingBox` (unit `query.brep`), then `SmExtent3d::IsPointSized`.
pub fn is_degenerate(k: &Kernel, b: &Brep, tol_3d: f64) -> Result<bool> {
    let _ = k;
    let tol_sq = tol_3d * tol_3d;
    let verts = vertices(b, None)?;

    // Do quick cheap check on Vertices
    if let Some(&first) = verts.first() {
        let p0 = b.vertex(first)?.point;
        for &v in verts.iter().skip(1) {
            if p0.distance_squared(b.vertex(v)?.point) > tol_sq {
                return Ok(false);
            }
        }
    }

    // If Brep might be degenerate - Do expensive full check (CalculateBoundingBox's
    // status is ignored upstream: a failure leaves the default box)
    // CalculateBoundingBox(sBBox): header defaults bApprox = FALSE, bTight = FALSE,
    // bExpandByZoneTol3d = TRUE
    let Some(bbox) = ignored(qbrep::calculate_bounding_box(
        k,
        b,
        BoundingBoxOptions::default(),
    ))?
    else {
        // fork 60a8a51: without a box there is no evidence the B-rep is a point
        return Ok(false);
    };
    Ok(bbox.is_point_sized(tol_3d))
}

// ---- vertex edge intervals (SmBrep::UpdateVertexEdgeIntervals) ---------------------------

/// `UpdateVertexEdgeIntervals`: moves the end of every edge at `vertex` to the drop of
/// the vertex point onto the edge curve when that is closer than the current end
/// (notifying the edge of the pre-edit and rebuilding the UV trim curves of its edge
/// use pairs), then sets the vertex tolerance to twice the largest remaining gap.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge without curve (upstream dereferences it);
/// those of the evaluations, drops and notifications.
pub fn update_vertex_edge_intervals(
    k: &Kernel,
    b: &mut Brep,
    env: &mut edge::NotifyEnv<'_>,
    vertex: VertexId,
) -> Result<()> {
    let mut max_dist = 0.0;
    let brep_ref = ObjectRef {
        type_code: TYPE,
        key: b.key(),
    };

    // for every vertex edge
    for e in vertex::edges(b, vertex, None)? {
        // locals
        let curve = b
            .edge(e)?
            .curve
            .clone()
            .ok_or_else(|| null("UpdateVertexEdgeIntervals: edge without curve"))?;
        let vertex_point = vertex::point(b, vertex)?;
        let vertex_tol = vertex::tolerance(b, vertex)?;
        let interval = edge::interval(b, e)?;
        let mut edited_edge = false;

        let drop = |t: f64| -> Result<crate::curve::curve::p6::DroppedPoint> {
            // drop vertex point to curve (cheap LocalPointSolve with the guess)
            curve.drop_point(
                k,
                &curve.natural_interval(),
                vertex_point,
                None,
                vertex_tol,
                Some(t),
                SolverOperation::Minimize,
            )
        };
        let mut orig_dist;
        if edge::start_vertex(b, e)? == Some(vertex) {
            // eval edge's start point
            let min_t = interval.min();
            let pnt = curve.evaluate_point(k, min_t)?;

            // get edgeStart to vertex distance
            orig_dist = pnt.distance(vertex_point);

            let d = drop(min_t)?;

            // when drop point is better choice than current edgeStart point
            if d.distance < orig_dist && d.parameter < interval.max() - EFF_ZERO {
                // reset the curve interval
                let edge_ref = (env.key_of)(EntityRef::Edge(e));
                ignored(edge::notify(
                    b,
                    e,
                    env,
                    NotifyOperation::PreEdit,
                    [Some(edge_ref), Some(brep_ref), None],
                ))?; // (status not checked upstream)
                edited_edge = true;
                let ivl = Extent1d::from_min_max(d.parameter, interval.max());
                edge::set_interval(b, e, &ivl)?;
                if ivl != interval {
                    crate::geom::object::report_boundary_edit(
                        env.context.as_deref_mut(),
                        crate::geom::object::BoundaryEdit::UncertifiedExtentChanged {
                            edge: edge_ref,
                        },
                    );
                }
                orig_dist = d.distance;
            }
        } else {
            // (SM_ASSERT: the edge's other vertex is the target vertex)
            // eval EdgeEnd point
            let max_t = interval.max();
            let pnt = curve.evaluate_point(k, max_t)?;

            // get EdgeEnd to Vertex distance
            orig_dist = pnt.distance(vertex_point);

            let d = drop(max_t)?;

            // when drop point is better than current edgeEnd
            if d.distance < orig_dist && d.parameter > interval.min() + EFF_ZERO {
                // retset the edge's interval
                let edge_ref = (env.key_of)(EntityRef::Edge(e));
                ignored(edge::notify(
                    b,
                    e,
                    env,
                    NotifyOperation::PreEdit,
                    [Some(edge_ref), Some(brep_ref), None],
                ))?; // (status not checked upstream)
                edited_edge = true;
                let ivl = Extent1d::from_min_max(interval.min(), d.parameter);
                edge::set_interval(b, e, &ivl)?;
                if ivl != interval {
                    crate::geom::object::report_boundary_edit(
                        env.context.as_deref_mut(),
                        crate::geom::object::BoundaryEdit::UncertifiedExtentChanged {
                            edge: edge_ref,
                        },
                    );
                }
                orig_dist = d.distance;
            }
        }

        // when edge's interval was modified
        if edited_edge {
            // for every edgeuse mated pair
            let eus = b.edge(e)?.edgeuses.clone();
            for &eu in eus.iter().step_by(2) {
                // for edges with UVTrimCurves - rebuild UVTrimCurve
                if eu1::uv_trim_curve(b, eu)?.0.is_some() {
                    // TRUE = delete existing UVTrimCurve (statuses not checked upstream)
                    ignored(eu1::set_uv_trim_curve(
                        b,
                        eu,
                        eu1::UvTrimCurveArg::Null,
                        0.0,
                        true,
                        None,
                    ))?;
                    // (fork 60a8a51 passes this status on: `SER`)
                    if let Some(e) = get_or_create_uv_trim_curve(k, b, eu, false, false, true)? {
                        return Err(e);
                    }
                }
            }
        }

        max_dist = max2(max_dist, orig_dist);
    }

    vertex::set_tolerance(b, vertex, max_dist * 2.0, true, true)?;
    Ok(())
}

// ---- corner blends (SmBrep::CreateCornerBlend) ------------------------------------------

/// `CreateCornerBlend`: a corner blend patch over a geometrically connected (unordered)
/// set of edge uses: orders them end to end (growing the match tolerance up to a
/// hundredfold), takes trimmed copies of their curves and, where tangent to the face is
/// wanted (`tangent_to_face`, default all; never for wire edges), their UV trim curves
/// and surfaces, pads two- and three-sided inputs with point curves, and passes the
/// arrays to `SmBSplineSurface::CreateCornerBlend`.
///
/// # Errors
///
/// `SM_ERR` for fewer than two edge uses or a gap in the chain; those of the edge use
/// evaluations; [`SolidError::InvalidInput`]
/// where upstream dereferences null (an opposite edge use without mate, an edge
/// without curve, a tangent edge use without face) or reads past
/// `tangent_to_face`; those of the copies, trims and the blend.
pub fn create_corner_blend(
    k: &Kernel,
    b: &mut Brep,
    edgeuses: &[EdgeuseId],
    tangent_to_face: Option<&[bool]>,
    approx_tol_3d: f64,
    tangency_tol_radians: f64,
) -> Result<Vec<BSplineSurface>> {
    // Need at least two edges to blend
    if edgeuses.len() < 2 {
        return Err(SolidError::topology(
            OP,
            TopologyFailure::TooFewEdgeuses {
                given: edgeuses.len(),
            },
        ));
    }
    // locals
    let mut work_eus: Vec<EdgeuseId> = edgeuses.to_vec();
    let mut ordered_eus: Vec<EdgeuseId> = Vec::new();
    let mut eu_orients: Vec<OrientType> = Vec::new();

    // set sWorkTan: Copied from optional input else set to TRUE for all edgeuses
    let mut work_tan: Vec<bool> = match tangent_to_face {
        Some(t) => t.to_vec(),
        None => vec![true; edgeuses.len()],
    };

    // set sWorkEUS = list of all input edgeuses running in the SM_OT_SAME direction
    for (i, slot) in work_eus.iter_mut().enumerate() {
        let eu = *slot;
        let eu = if eu1::orientation(b, eu)? == OrientType::Opposite {
            eu1::mate(b, eu)?
                .ok_or_else(|| null("CreateCornerBlend: opposite edge use without mate"))?
        } else {
            eu
        };
        *slot = eu;
        let e =
            eu1::edge(b, eu)?.ok_or_else(|| null("CreateCornerBlend: edge use without edge"))?;
        if edge::is_wire(b, e)? {
            *work_tan
                .get_mut(i)
                .ok_or_else(|| null("CreateCornerBlend: tangent flags shorter than edge uses"))? =
                false;
        }
    }

    // locals for upcoming SmSurface::CreateCornerBlend call
    let mut tangencies: Vec<bool> = vec![*work_tan
        .first()
        .ok_or_else(|| null("CreateCornerBlend: tangent flags shorter than edge uses"))?];
    let first_eu = work_eus.remove(0);
    ordered_eus.push(first_eu);
    let mut last_eu = first_eu;
    eu_orients.push(eu1::orientation(b, first_eu)?);
    work_tan.remove(0);

    let mut tol_scale = 1.0;

    // While there are sWorkEUS - find the next one sharing an endPoint with the last
    while !work_eus.is_empty() {
        let mut found = false;

        // for every sWorkEUS edgeuse - look for one sharing a common endPoint with the last
        // (a copy to walk: the edge use found is taken out of `work_eus` before the break)
        for (i, &eu) in work_eus.clone().iter().enumerate() {
            let tan = *work_tan
                .get(i)
                .ok_or_else(|| null("CreateCornerBlend: tangent flags shorter than edge uses"))?;
            let param = if eu_orients.last() == Some(&OrientType::Same) {
                1.0
            } else {
                0.0
            };

            // lastEdgeuse endpoint (3d Eval)
            let end_point = normalized_evaluate(k, b, last_eu, param, false, false)?;

            // TestEdgeuse StartPoint
            let test_pt = normalized_evaluate(k, b, eu, 0.0, false, false)?;

            // when LastEdge EndPoint coincides with TestEdge Start
            if test_pt.distance(end_point) < approx_tol_3d * tol_scale {
                // insert this edge into local inputs in SAME orientation
                tangencies.push(tan);
                ordered_eus.push(eu);
                last_eu = eu;
                eu_orients.push(OrientType::Same);
                work_eus.remove(i);
                work_tan.remove(i);
                found = true;
                tol_scale = 1.0;
                break; // go find next connected edgeuse
            }

            // TestEdgeuse EndPoint
            let test_pt = normalized_evaluate(k, b, eu, 1.0, false, false)?;

            // When LastEdge EndPoint coincides with TestEdge End
            if test_pt.distance(end_point) < approx_tol_3d * tol_scale {
                // insert this edge into local inputs in OPPOSITE orientation
                tangencies.push(tan);
                ordered_eus.push(eu);
                last_eu = eu;
                eu_orients.push(OrientType::Opposite);
                work_eus.remove(i);
                work_tan.remove(i);
                found = true;
                tol_scale = 1.0;
                break; // go find next connected edgeuse
            }
        }

        // arrive here when none of the remaining edges connect to the growing chain within current tol

        // exit error: A gap in the input edgeuses
        if !found && tol_scale > 100.0 {
            return Err(SolidError::topology(OP, TopologyFailure::EdgeuseChainGap));
        }

        // arrive here to try again - increase check tolerance and try searching the edgeuses again.
        if !found {
            tol_scale *= 2.5;
        }
    }

    // SmSurface::CreateCornerBlend locals
    let mut ordered_uv: Vec<Option<BSplineCurve>> = Vec::new();
    let mut ordered_3d: Vec<Curve> = Vec::new();
    // (the faces whose surfaces are sOrderedSurfs)
    let mut ordered_surfs: Vec<Option<FaceId>> = Vec::new();

    // for every ordered Edgeuse - load a trimmed copy of Edgeuse->Edge->Curve to sOrdered3D
    //   and when tangency to adjacent surfaces are needed build sOrderedUV and sOrderedSurf arrays
    for (i, &eu) in ordered_eus.iter().enumerate() {
        let e =
            eu1::edge(b, eu)?.ok_or_else(|| null("CreateCornerBlend: edge use without edge"))?;
        let curve = b
            .edge(e)?
            .curve
            .as_ref()
            .ok_or_else(|| null("CreateCornerBlend: edge without curve"))?;

        // copy Edgeuse->Edge->Curve, trim the copy (may snap sIvl by tol to existing knots)
        let mut copy = curve.copy(k)?;
        let mut e_ivl = edge::interval(b, e)?;
        copy.trim(k, &mut e_ivl, TrimMode::Notify)?;

        // build the sOrdered3D array (any SmCurve, as upstream)
        ordered_3d.push(copy);

        // When Needed, put in UVTrimCurve and Surface in sOrderedUV and sOrderedSurfs arrays
        let tangent = tangencies.get(i).copied().unwrap_or(true);
        if tangent {
            // get Edgeuse->UVTrimCurve (status ignored upstream; SM_ASSERT(pUVCurve != NULL)
            // is a release no-op and the copy dereferences it), copy UVTrimCurve
            // (the status is ignored: upstream copies whatever curve it returns)
            let _ignored_status = get_or_create_uv_trim_curve(k, b, eu, false, false, true)?;
            let uv_curve = eu1::uv_trim_curve(b, eu)?.0.ok_or_else(|| {
                null("CreateCornerBlend: GetOrCreateUVTrimCurve left no UV trim curve")
            })?;
            let uv_copy = uv_curve.copy(k)?;
            let Some(uv_bspline) = bspline_part(k, &uv_copy)? else {
                return Err(Failure::new(
                    OP,
                    TopologyFailure::CurveNotBSpline {
                        entity: Some(EntityRef::Edgeuse(eu)),
                    },
                )
                .with_status(SM_ERR)
                .into_error());
            };
            ordered_uv.push(Some(uv_bspline));
            let face = eu1::face(b, eu)?.ok_or_else(|| {
                broken_link(
                    "an edge use of a non-wire edge has no face, though the kernel puts every \
                     edge use outside a wire into a loop of a face",
                )
            })?; // NER

            // pF->GetSurface(): the face's own surface (kind and owner), read below once
            // the edge uses are done editing the B-rep
            ordered_surfs.push(Some(face));
        } else {
            ordered_uv.push(None);
            ordered_surfs.push(None);
        }
    }

    // ensure input arrays have at least 4 entries by inserting degenerate 'point' curves as needed
    // assume the input always starts with at least 2 curves
    for ii in 0..2usize {
        // skip inputs that already have 4 or more curve
        if ordered_3d.len() >= 4 {
            break;
        }

        // grab the second curve - pass 1: use curve end, pass 2: use curve start
        let Some(curve_3d) = ordered_3d.get(1) else {
            return Err(defect(
                "the corner blend has no second curve, though two edge uses or more were \
                 ordered and each gave its curve",
            ));
        };
        let mut param = if eu_orients.get(1) == Some(&OrientType::Same) {
            1.0
        } else {
            0.0
        };
        if ii == 2 {
            param = 1.0 - param; // Beginning of curve second time (never: ii < 2, as upstream)
        }
        // (upstream fetches the natural interval here and leaves it unused: the
        // evaluation below takes the raw 0/1 parameter)

        // Curve EndPoint
        let pnt = curve_3d.evaluate_point(k, param)?;

        // create a degenerate 'point' curve at the second curve's endPoint (parameterized from 0 to 1)
        let top_curve = BSplineCurve::create_point_curve(pnt)?;

        // add it to the input arrays at the proper location
        ordered_3d.insert(2 - ii, Curve::from(top_curve));
        eu_orients.insert(2 - ii, OrientType::Same);
        ordered_uv.insert(2 - ii, None);
        ordered_surfs.insert(2 - ii, None);
    }

    // move the last entry of every input array to the 1st position - GWC:Why?
    ordered_3d.rotate_right(1);
    eu_orients.rotate_right(1);
    ordered_uv.rotate_right(1);
    ordered_surfs.rotate_right(1);

    // pass the call along (FALSE = bicubic patch through curves and crossTangents)
    // the neighbour surfaces are evaluation copies (keeping their owners), so the
    // drops can hold the B-rep mutably through the face services
    let mut owned: Vec<Option<Surface>> = Vec::new();
    for face in &ordered_surfs {
        let copy = match face {
            Some(f) => face2::surface(b, *f)?
                .map(Surface::clone_for_evaluation)
                .transpose()?,
            None => None,
        };
        owned.push(copy);
    }
    let handles: Vec<Option<CacheObject>> = ordered_surfs
        .iter()
        .map(|face| face.map(CacheObject::Surface))
        .collect();
    let surfs: Vec<Option<BlendNeighbour<'_>>> = owned
        .iter()
        .map(|s| s.as_ref().map(|surface| BlendNeighbour { surface }))
        .collect();
    let mut services = BrepFaceServices::new(&mut *b);
    BSplineSurface::create_corner_blend_with_context(
        k,
        &ordered_3d,
        &eu_orients,
        &ordered_uv,
        &surfs,
        approx_tol_3d,
        tangency_tol_radians,
        false,
        Some((&mut services, &handles)),
    )
}
