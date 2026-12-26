// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid::edge` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::edge::*;
use crate::methods::*;

use crate::math::det;
use std::collections::{BTreeMap, BTreeSet};

use super::{base, class, curves, geometry_key, seams, Cx};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{EntityRef, Result};
use crate::geom::assert_array::{AssertArray, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::{is_zero, ScaledZero, ANG_TOL_DEG, ZONE_TOL_3D};
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, EFF_ZERO, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p3::{DerivedOverrides, EdgeEnds};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::validation::EDGE_CURVE_SPACE;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::{
    edge as tedge, vertexuse as tvu, Brep, EdgeId, EdgeuseId, EdgeuseOwner, LoopuseId, ShellId,
};

/// `SmEdge::AssertValid(SM_NO_WALK)`.
#[allow(clippy::too_many_lines)]
pub fn edge(k: &mut Kernel, b: &mut Brep, cx: &mut Cx<'_>, e: EdgeId) -> Result<bool> {
    const C: i64 = class::EDGE;
    let this = EntityRef::Edge(e);
    let mut rtn = true;

    // call the base class AssertValid
    if cx.bases() {
        rtn &= base::owning(b, cx, this)?;
    }
    let need = cx.rep.need(0);

    // 0: Edge has a curve
    let interval = b.edge(e)?.interval;
    let has_curve = b.edge(e)?.curve.is_some();
    rtn &= cx.rep.this_bool(b, C, this, 0, !need || has_curve)?;
    if let Some(c) = b.edge(e)?.curve.as_ref() {
        // 1: Edge and Curve both have the same context
        let natural = c.natural_interval();
        rtn &= cx.rep.this_bool(b, C, this, 1, true)?;
        // 2: Edge's interval is contained within the curve's Natural interval
        let ok = !need || interval.is_contained_by(&natural, EFF_ZERO);
        rtn &= cx.rep.this_bool(b, C, this, 2, ok)?;
    }

    // not upstream: the geometric tests of an edge whose neighbourhood passed them on a
    // body before are skipped ([`crate::geom::check_memo`]); the structural ones run
    let geo = !crate::geom::check_memo::edge_clean(k, e);

    // Check all connected Edgeuses (`edge_ends` is computed lazily at most once for the edge
    // and its edgeuses, only if a curve or UV trim can actually read it).
    let edgeuses = b.edge(e)?.edgeuses.clone();
    let mut shared_ends: Option<EdgeEnds> = None;

    // Check Edge->Curve
    if has_curve && geo {
        rtn &= edge_curve_check(k, b, cx, e, &mut shared_ends)?;
    }

    // 3: Edges must have uses
    rtn &= cx
        .rep
        .this_bool(b, C, this, 3, !need || !edgeuses.is_empty())?;
    // not upstream: the binormals this edge's check evaluates, each kept while the
    // B-rep is unwritten (see [`Binormals`])
    let mut binormals = Binormals::default();
    for &eu in &edgeuses {
        rtn &= edgeuse(k, b, cx, eu, &mut binormals, Some(e), &mut shared_ends)?;
    }

    let edge_tol = tedge::tolerance(b, e)?;
    if geo {
        let curve_length = {
            let c = super::super::required(b.edge(e)?.curve.as_ref())?;
            c.approximate_length(k, &interval, 5, false)?.0
        };

        // 7: Edge Length must be larger than its tolerance
        let ok = !need || curve_length >= edge_tol - EFF_ZERO;
        rtn &= cx
            .rep
            .this_value(b, C, this, 7, ok, edge_tol, || curve_length - edge_tol)?;

        // 13: Edge->Curve must be within SmTol::GetXSectTol3d(Edge, GenSurface) of all
        // Face->Surfaces (level 2)
        let xsect_tol = edge_tol + edge_tol;
        let mut max_gap = 0.0;
        let ok = !cx.rep.need(2) || {
            if k.memoize_curve_caches && sampled_edge13_passes_on_net(k, b, e, &mut cx.net_gaps)? {
                true
            } else {
                let (passed, gap) = seams::assert_test_edge13(k, b, e)?;
                max_gap = gap;
                passed
            }
        };
        rtn &= cx
            .rep
            .this_value(b, C, this, 13, ok, xsect_tol, || max_gap)?;
    }

    // 14: Edge->Edgeuse orientations must alternate, SAME-OPPO-SAME-OPPO
    let ok = !need || assert_test_edge14(b, e)?;
    rtn &= cx.rep.this_bool(b, C, this, 14, ok)?;

    // Vertex cardinality and endpoint gaps
    let vertices = tedge::vertices(b, e, None)?;
    let num_verts = vertices.len();

    // 15: closed edges can only have one vert, open edges 2
    rtn &= cx
        .rep
        .this_bool(b, C, this, 15, !need || num_verts == 1 || num_verts == 2)?;
    if (num_verts == 1 || num_verts == 2) && has_curve {
        if let Some(start) = tedge::start_vertex(b, e)? {
            let (vtx_pt, vtx_tol) = (b.vertex(start)?.point, b.vertex(start)?.tolerance);
            let edge_pt = edge_point(k, b, e, interval.min())?;
            let dist = vtx_pt.distance(edge_pt);
            // 16: start edge/vertex gap must be less than edge + vertex tolerance
            rtn &= cx
                .rep
                .this_bool(b, C, this, 16, !need || dist <= edge_tol + vtx_tol)?;
            if let Some(other) = tedge::other_vertex(b, e, Some(start))? {
                let (vtx_pt, vtx_tol) = (b.vertex(other)?.point, b.vertex(other)?.tolerance);
                let edge_pt = edge_point(k, b, e, interval.max())?;
                let dist = vtx_pt.distance(edge_pt);
                // 17: end edge/vertex gap must be less than edge + vertex tolerance
                rtn &= cx
                    .rep
                    .this_bool(b, C, this, 17, !need || dist <= edge_tol + vtx_tol)?;
            }
        }
    }

    // radial ordering of the faceuses round a manifold or spine edge
    if tedge::is_manifold(b, e)? || tedge::is_spine(b, e)? {
        let geo = geo || !radial_faces_clean(k, b, e)?;
        rtn &= radial_order(k, b, cx, e, &vertices, &mut binormals, geo)?;
    }

    // all done
    Ok(rtn)
}

/// Checks Edge test 13 (`IsOnFaceEdgeForm`) using already-cached gaps and per-sample net
/// upper bounds for procedural faces (matching the 20-sample gap measurement of
/// `seams::assert_test_edge13`, not a full-span curve enclosure). Returns `Ok(true)` only
/// when every incident face of `e` is bounded within `xsect_tol_3d` at all sample
/// parameters; returns `Ok(false)` otherwise so the caller runs exact `seams::assert_test_edge13`.
fn sampled_edge13_passes_on_net(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    net_gaps: &mut super::NetGapCache,
) -> Result<bool> {
    use crate::geom::tol::{self, SmallTopoType};
    use crate::topology::face::p2 as face2;

    let faces = tedge::faces(b, e, None)?;
    let edge_zone = tol::zone_tol3d(k, tedge::tolerance(b, e)?);
    for f in faces {
        let Some(eu) = tedge::edgeuse_of_face(b, e, Some(f))? else {
            continue;
        };
        if !eu1::has_edge_face_gap(b, eu)? {
            continue;
        }
        let face = eu1::face(b, eu)?;
        let face_zone = match face {
            Some(face) => tol::zone_tol3d(k, face2::tolerance(b, face)?),
            None => tol::zone_tol_3d(k, SmallTopoType::NormalSize),
        };
        let xsect_tol_3d = tol::xsect_tol_3d_from_zones(k, edge_zone, face_zone);
        if let Some(&upper) = net_gaps.sampled_edge_face.get(&eu) {
            if upper <= xsect_tol_3d {
                continue;
            }
        }
        let cached = b.edgeuse(eu)?.max_edge_face_gap;
        if cached.is_init() {
            if cached.gap_3d > xsect_tol_3d {
                return Ok(false);
            }
            continue;
        }
        let mate = eu1::mate(b, eu)?;
        let passed = super::brep::try_bound_sampled_edge_face_gap_on_net(
            k,
            b,
            f,
            e,
            eu,
            mate,
            xsect_tol_3d,
            net_gaps,
        )?
        .is_some();
        if !passed {
            return Ok(false);
        }
    }
    Ok(true)
}
