// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::loopuse` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::loopuse::*;
pub(crate) use ::solidcore_geometry6::topology::loopuse::*;
pub(crate) use ::solidcore_geometry7::topology::loopuse::*;
use crate::methods::*;

use std::collections::BTreeSet;
use std::ops::Deref;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_NONE};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::Surface;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p3 as face3;
use crate::topology::topology as topo;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, BrepEdit, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopId, LoopuseId,
    LoopuseStart, ShellId, VertexId, VertexuseId, VertexuseOwner,
};

/// Methods of [`QueryTopology`] that need more than its own crate has.
pub trait QueryTopologyInGeometry8: Sized {
    fn ensure_trim_curve(&mut self, k: &Kernel, eu: EdgeuseId) -> Result<bool>;
}

impl QueryTopologyInGeometry8 for QueryTopology<'_> {
    /// `GetOrCreateUVTrimCurve` with the flags used by the containment/corner walks.
    /// The result tests both its status and the presence of the returned curve;
    /// callers that ignore the upstream status may ignore this boolean too.
    fn ensure_trim_curve(&mut self, k: &Kernel, eu: EdgeuseId) -> Result<bool> {
        match self {
            Self::Mutable(b) => {
                // an existing trim is read: the fetch writes only to make a missing one
                if let Ok(Some(fetch)) =
                    crate::topology::edgeuse::p3::existing_uv_trim_curve(b, eu, false)
                {
                    return Ok(fetch.status.is_ok());
                }
                let b = b.edit()?;
                let fetch = crate::topology::edgeuse::p3::get_or_create_uv_trim_curve(
                    k, b, eu, false, false, true,
                )?;
                Ok(fetch.status.is_ok() && eu1::uv_trim_curve(b, eu)?.0.is_some())
            }
            Self::Prepared(b) => prepared_trim(b, eu, None),
            Self::Requested(b, preparation) => prepared_trim(b, eu, Some(preparation)),
        }
    }
}

/// `pEdgeuse->GetOrCreateUVTrimCurve(pUVTrimCurve)`: the curve after the call, `None`
/// when it could not be made. A failing status is no curve, as the fork has it
/// (tangency-labs/smlib 7a35f33), so the walk drops the 3D ends instead; upstream
/// ignores the status and its pointer keeps the previous edge use's curve.
fn get_or_create_uv_trim_curve(
    k: &Kernel,
    b: &mut QueryTopology<'_>,
    eu: EdgeuseId,
) -> Result<Option<Curve>> {
    if !b.ensure_trim_curve(k, eu)? {
        return Ok(None);
    }
    Ok(crate::topology::edgeuse::p1::uv_trim_curve(b, eu)?
        .0
        .cloned())
}

/// `pS->DropPoint(point, domain, NULL, bSuccess, uv, dGap, bIsMulti)` (unit
/// `surface.surface_p5`): the UV point it writes to its out-param, or `None` only when
/// it leaves the out-param unwritten. Upstream ignores both the status and `bSuccess`
/// here, so a point written by a failed drop must still be returned.
///
/// With no guess and no solution array, `DropPoint` writes `rResultUV` only when it
/// ends with `rbSuccess` set (its failed `GlobalPointSolve` returns before any write).
///
/// The fork keeps these drops' statuses ignored too (`SE`, tangency-labs/smlib 7a35f33).
fn drop_point(k: &Kernel, s: &Surface, dom: &Extent2d, p: Point3) -> Result<Option<Point2>> {
    let opts = crate::surface::surface::p5::DropPointOptions::default();
    let r = s.drop_point::<crate::surface::surface::p4::NoObject>(k, p, dom, &opts);
    let r = ignored(r)?;
    Ok(r.filter(|d| d.success).map(|d| d.result_uv))
}

/// Shared corner walk; prepared topology rejects missing trims only when visited.
pub fn uv_corner_boundaries_with_topology(
    k: &Kernel,
    b: &mut QueryTopology<'_>,
    l: LoopId,
    uv_domain: &Extent2d,
    tol: f64,
) -> Result<UvCorners> {
    // init return values
    let mut out = UvCorners {
        boundaries: SS_NONE,
        ..UvCorners::default()
    };

    // check state - no loopuse - no classification
    let Some(lu) = loop_loopuse(b, l)? else {
        return Ok(out);
    };

    // locals (carried from one edge use to the next where a point drop fails)
    let mut uv_pnt_beg = Point2::UNDEF;
    let mut uv_pnt_end = Point2::UNDEF;

    // for every edgeuse - classify the end points
    for eu in edgeuses(b, lu, None, None)? {
        // get UVTrimCurve
        let trim = get_or_create_uv_trim_curve(k, b, eu)?;

        let ivl: Extent1d;
        if let Some(trim) = trim {
            // end points
            ivl = trim.natural_interval();
            // an edge use whose ends cannot be evaluated adds no boundary (the fork's
            // `continue`, tangency-labs/smlib 7a35f33)
            let Some(uv_beg) = ignored(trim.evaluate_point(k, ivl.evaluate(0.0)))? else {
                continue;
            };
            let Some(uv_end) = ignored(trim.evaluate_point(k, ivl.evaluate(1.0)))? else {
                continue;
            };
            uv_pnt_beg = Point2::new(uv_beg.x, uv_beg.y);
            uv_pnt_end = Point2::new(uv_end.x, uv_end.y);
        } else {
            // Use point drop for problem edgeuses
            let e = eu1::edge(b, eu)?.ok_or_else(|| null("GetUVCornerBoundaries: no edge"))?;
            let f = eu1::face(b, eu)?.ok_or_else(|| null("GetUVCornerBoundaries: no face"))?;
            let face = b.face(f)?;
            let s = face
                .surface
                .as_ref()
                .ok_or_else(|| null("GetUVCornerBoundaries: no surface"))?;
            let dom = face.uv_domain;
            let edge = b.edge(e)?;
            let c = edge
                .curve
                .as_ref()
                .ok_or_else(|| null("GetUVCornerBoundaries: no curve"))?;
            ivl = edge.interval;
            let Some(beg) = ignored(c.evaluate_point(k, ivl.min()))? else {
                continue;
            };
            let Some(end) = ignored(c.evaluate_point(k, ivl.max()))? else {
                continue;
            };
            if let Some(p) = drop_point(k, s, &dom, beg)? {
                uv_pnt_beg = p;
            }
            if let Some(p) = drop_point(k, s, &dom, end)? {
                uv_pnt_end = p;
            }
        }
        let edge = eu1::edge(b, eu)?;

        // classify the BegPoint
        let these = uv_domain.point_boundaries(uv_pnt_beg, tol);
        out.boundaries |= these;
        if these != 0 {
            out.on_edges.push(edge);
            out.on_boundaries.push(these);
            out.on_params.push(ivl.evaluate(0.0));
        }

        // classify the endPoint - in a perfect world we can skip this, but allow for
        // tolerance errors
        let these = uv_domain.point_boundaries(uv_pnt_end, tol);
        out.boundaries |= these;
        if these != 0 {
            out.on_edges.push(edge);
            out.on_boundaries.push(these);
            out.on_params.push(ivl.evaluate(1.0));
        }
    }

    // all done
    Ok(out)
}
