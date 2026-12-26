// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::brep::p7::*;

use crate::boolean::merge::p1::VertexCopy;
use crate::boolean::merge::p2::MergeContext;
use crate::boolean::merge::p2::MergeOperand;
use crate::boolean::merge::p2::TopologyCopy;
use crate::boolean::topology_intersector::p1::Relations;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::ObjectKey;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::zone_tol3d;
use crate::geom::tools::{
    find_coincident_edge, find_first_vertex_within_tol_to_pnt, CoincidentEdgeQuery, VertexMatch,
};
use crate::intersect::curve_class::p1::{CurveClassification, CurveInterval};
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::curve_class::p6::MergeContext as ClassMergeContext;
use crate::intersect::point_class::{ClassGeometry, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO, EFF_ZERO_DEG, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::InValueType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p2 as qf2;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::brep::cavity_shells;
use crate::topology::brep::p1;
use crate::topology::brep::p10::{self, MakeTopologyOptions, TopologyEnv};
use crate::topology::brep::p2;
use crate::topology::brep::p4;
use crate::topology::brep::p6;
use crate::topology::brep_data::BrepData;
use crate::topology::database_io::FileType;
use crate::topology::edge as ed;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::topology_traverser::{self as tt, Marks};
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, RegionId, ShellId, VertexId, VertexuseId,
};

// ---- unported callees ---------------------------------------------------------------------

/// `SmBrep::Notify(op, data1, data2, data3)` ([`p2::notify`] through the caller's `env`;
/// no Rust caller holds the B-rep's `SM_OC_BREP` cache). Every call site ignores the
/// status (`SmBrep.cpp:9840`, `:9854`): only [`SolidError::Unported`] and the port's
/// representation failures propagate.
pub fn brep_notify(
    b: &mut Brep,
    env: &mut ed::NotifyEnv<'_>,
    op: NotifyOperation,
    data: [Option<p2::NotifyArg>; 3],
) -> Result<()> {
    ignore_status(p2::notify(b, env, None, op, data))
}

/// `SmBrep::SetTolerance(tol, bUpdateOnlyIfLarger, bCascadeToBndries)` (`SM_USE_OLDTOL`;
/// [`p2::set_tolerance`]); the status is ignored (`SmBrep.cpp:2014`).
pub fn brep_set_tolerance(
    k: &Kernel,
    b: &mut Brep,
    tol: f64,
    update_only_if_larger: bool,
    cascade_to_boundaries: bool,
) -> Result<()> {
    ignore_status(p2::set_tolerance(
        k,
        b,
        tol,
        update_only_if_larger,
        cascade_to_boundaries,
    ))
}

/// `MakeWireEdge(region, start, end, curve, ivl, orient, rpNewEdge)`
/// ([`crate::topology::brep::p3::make_wire_edge`], unit `topology.brep_p3`), notifying
/// through `env`.
#[allow(clippy::too_many_arguments)]
pub fn make_wire_edge(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    start: VertexId,
    end: VertexId,
    curve: Curve,
    ivl: Extent1d,
    orient: OrientType,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<EdgeId> {
    crate::topology::brep::p3::make_wire_edge(k, b, env, region, start, end, curve, &ivl, orient)
}

/// `MakeWireEdgeVertex(region, start, curve, ivl, orient, endPt, rpNewEdge, rpEndVertex)`
/// ([`crate::topology::brep::p3::make_wire_edge_vertex`], unit `topology.brep_p3`), as
/// [`make_wire_edge`].
#[allow(clippy::too_many_arguments)]
pub fn make_wire_edge_vertex(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    start: VertexId,
    curve: Curve,
    ivl: Extent1d,
    orient: OrientType,
    end_pt: Point3,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<(EdgeId, VertexId)> {
    crate::topology::brep::p3::make_wire_edge_vertex(
        k, b, env, region, start, curve, &ivl, orient, end_pt,
    )
}

/// `DeleteEdge(edge)` (default `pOptSurfaceToKeep = NULL`), with the caller's
/// notification records, attributes and identities (and context, else the kernel's).
pub fn delete_edge(k: &mut Kernel, b: &mut Brep, e: EdgeId, env: &mut ed::NotifyEnv<'_>) -> Result<()> {
    let mut d = p4::DeleteEnv::from_notify(env);
    p4::delete_edge(k, b, &mut d, e, None)
}

/// `GlueVertices(survivor, other)` (default `pOptWireEdgesInBrep = NULL`), with the
/// caller's notification environment.
pub fn glue_vertices(
    k: &mut Kernel,
    b: &mut Brep,
    v1: VertexId,
    v2: VertexId,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<()> {
    super::p5::glue_with_notifications(k, b, Some(v1), Some(v2), None, Some(env))
}

// Kept at the transfer boundary so tests can simulate a copy that splits one source
// and skips another without introducing a public hook or global test state.
pub fn unstitch_with(
    k: &mut Kernel,
    b: &mut Brep,
    faces: Option<&[FaceId]>,
    mut copy: impl FnMut(&mut Kernel, &mut Brep, &[FaceId], &mut Brep) -> Result<FaceCopies>,
) -> Result<()> {
    b.with_rollback(
        |b| {
            // Copy faces one at a time so they come out separate.
            let mut second = super::p3::new_brep(k, -1.0, -1.0)?;
            brep_set_tolerance(k, &mut second, b.tolerance(), true, true)?;
            let faces = match faces {
                Some(faces) => faces.to_vec(),
                None => p1::faces(b, None)?,
            };
            let mut separated = Vec::new();
            for &face in &faces {
                separated.extend(copy(k, b, &[face], &mut second)?);
            }
            verify_face_copies(&faces, &separated, &second)?;
            let editing = b.editing_enabled();
            b.set_editing_enabled(true);
            let removed = super::p5::remove_faces(k, b, true, &faces);
            b.set_editing_enabled(editing);
            removed?;
            let back = p1::faces(&second, None)?;
            let copies = copy(k, &mut second, &back, b)?;
            verify_face_copies(&back, &copies, b)
        },
        Result::is_ok,
    )
}
