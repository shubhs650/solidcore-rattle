// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::cutting` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::topology::brep::cutting::*;
pub(crate) use ::solidcore_brep6::topology::brep::cutting::*;
use crate::methods::*;

use std::collections::BTreeSet;

use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::CurvePropertyType;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::{ids, Attribute, Behavior};
use crate::geom::context::{MarkLock, ALL_MARKS};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::geom::tol;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO_SQRT;
use crate::query::brep::{calculate_bounding_box, BoundingBoxOptions};
use crate::surface::surface::p4::NoObject;
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p10;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::brep::p3::{self as bp3, DeleteFaceOptions};
use crate::topology::brep::p4::{self as bp4, DeleteEnv};
use crate::topology::brep::p5::{self, StitchAndOrientOptions};
use crate::topology::brep::p9;
use crate::topology::brep::planar_section::{create_plane_from_bbox, face_planar_section_curves};
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::{p1 as eu1, p3 as eu3};
use crate::topology::face::p2 as face2;
use crate::topology::topology_traverser::Marks;
use crate::topology::{vertex, Brep, EdgeId, FaceId, VertexId};

/// `SmBrepCutting(b).DoCut(pCutter, d3DTolerance, bRemoveCutPortions, pOptSubsetFaces)`
/// with a plane cutter: merges the cutter's intersection into `b`
/// ([`PlaneCutter::merge_intersection`]) and, when `remove_cut_portions`, deletes the
/// classified faces, then the classified edges and vertices still there, and stitches
/// and orients the result. The B-rep's editing flag and the context's doing-Boolean
/// flag are set for the call.
///
/// # Errors
///
/// Those of [`PlaneCutter::merge_intersection`] and
/// [`PlaneCutter::classification`]; [`SolidError::Unported`] from the deletions (whose
/// other statuses are ignored, as upstream); those of the stitching and orientation
/// ([`p5::stitch_and_orient`]). Upstream ignores the stitch's status too; the port's
/// stitch passes a failed first pass on before the second pass and the orientation
/// (WR-658), so a cut that went on would hand back an unstitched, unoriented body.
/// `b` may be partly edited (cut but not stitched or oriented) when this returns `Err`.
#[allow(clippy::too_many_arguments)]
pub fn do_cut(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
    cutter: &mut PlaneCutter,
    tolerance_3d: f64,
    remove_cut_portions: bool,
    subset_faces: Option<&[FaceId]>,
) -> Result<()> {
    do_cut_with(
        k,
        b,
        env,
        curve_ref,
        cutter,
        tolerance_3d,
        remove_cut_portions,
        subset_faces,
        stitch_cut,
    )
}

/// [`do_cut`] with the closing stitch and orientation `stitch` (a test seam: production
/// passes [`stitch_cut`]).
#[allow(clippy::too_many_arguments)]
pub fn do_cut_with(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
    cutter: &mut PlaneCutter,
    tolerance_3d: f64,
    remove_cut_portions: bool,
    subset_faces: Option<&[FaceId]>,
    stitch: impl FnOnce(
        &mut Kernel,
        &mut Brep,
        &mut NotifyEnv<'_>,
        &dyn Fn(EdgeId, i64) -> ObjectRef,
    ) -> Result<()>,
) -> Result<()> {
    // set m_pBrepToCut EditingEnabled flag to TRUE for upcoming boolean
    let editing = b.editing_enabled();
    b.set_editing_enabled(true);
    let doing_boolean = k.context.doing_boolean();
    k.context.set_doing_boolean(true);
    let result = do_cut_body(
        k,
        b,
        env,
        curve_ref,
        cutter,
        tolerance_3d,
        remove_cut_portions,
        subset_faces,
        stitch,
    );
    k.context.set_doing_boolean(doing_boolean);
    b.set_editing_enabled(editing);
    result
}

/// [`do_cut`] with the flags set.
#[allow(clippy::too_many_arguments)]
fn do_cut_body(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
    cutter: &mut PlaneCutter,
    tolerance_3d: f64,
    remove_cut_portions: bool,
    subset_faces: Option<&[FaceId]>,
    stitch: impl FnOnce(
        &mut Kernel,
        &mut Brep,
        &mut NotifyEnv<'_>,
        &dyn Fn(EdgeId, i64) -> ObjectRef,
    ) -> Result<()>,
) -> Result<()> {
    // Do intersection of cutter with brep
    cutter.merge_intersection(k, b, env, curve_ref, tolerance_3d, subset_faces)?;

    // no work - when not removing cut portions
    if !remove_cut_portions {
        return Ok(());
    }

    // Now classify faces, edges, and vertices - return list of them which are to be
    // deleted from the brep.
    let to_delete = cutter.classification(k, b, env, tolerance_3d)?;

    // Now delete things which have been cutaway from the brep
    let mut deleted_edges_vertices: Vec<EntityRef> = Vec::new();

    // delete every face on sFacesToDel list from targetBrep
    for &f in &to_delete.faces {
        // (the planar cutter takes care of hanging wire edges and shell vertices)
        let mut marks = Marks::default();
        let options = DeleteFaceOptions {
            delete_edges_vertices: false,
            do_region_nesting: true,
            region_to_keep: None,
        };
        if let Some(deleted) = ignored(bp3::delete_face(k, b, env, &mut marks, f, options))? {
            deleted_edges_vertices.extend(deleted);
        }
    }

    // delete every edge on sEdgesToDel list from targetBrep
    for &e in &to_delete.edges {
        // skip already deleted edges
        if deleted_edges_vertices.contains(&EntityRef::Edge(e)) {
            continue;
        }
        let mut d = DeleteEnv::from_notify(env);
        ignore_status(bp4::delete_edge(k, b, &mut d, e, None))?;
    }

    // delete every vertex on sVerticesToDel list from targetBrep
    for &v in &to_delete.vertices {
        // skip already deleted vertices
        if deleted_edges_vertices.contains(&EntityRef::Vertex(v)) {
            continue;
        }
        let mut d = DeleteEnv::from_notify(env);
        ignore_status(bp4::delete_vertex(k, b, &mut d, v))?;
    }

    // (not upstream, which ignores the status) a failed stitch or orientation is the
    // cut's failure: the stitch returns at a failed first pass, before its second pass
    // and the orientation, so the body is not one to hand back as cut.
    stitch(k, b, env, curve_ref)
}

/// The cut's closing `StitchAndOrient`. Inside an edit that has lent the kernel context's
/// callbacks (a caller under `with_kernel_callbacks`), `StitchAndOrient`'s own edits
/// would be refused as nested: it stitches and orients through this cut's environment
/// there, naming new curves by `curve_ref`.
fn stitch_cut(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
) -> Result<()> {
    if k.context.notify_lent() {
        p5::stitch_and_orient_notified(
            k,
            b,
            &StitchAndOrientOptions::default(),
            env,
            p9::CurveIdentity::Legacy(curve_ref),
        )
    } else {
        p5::stitch_and_orient(k, b, &StitchAndOrientOptions::default())
    }
}

/// `SmApiCut(pBrep, rPlanePt, rPlaneNormal)` under the caller's notification
/// environment: cuts away the part of `b` on the side of `plane_normal` of the plane
/// through `plane_point` ([`do_cut`] with a [`PlaneCutter`], the B-rep's tolerance,
/// removing the cut portions).
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` (a [`TopologyFailure`](crate::error::topology::TopologyFailure)) for a normal `Unitize` rejects,
/// before `b` is touched; those of [`do_cut`]. `b` may be partly edited (cut but not
/// stitched or oriented) when this returns `Err`.
pub fn cut_notified(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
    plane_point: Point3,
    plane_normal: Vec3,
) -> Result<()> {
    let Ok(normal) = plane_normal.unitize() else {
        return Err(SolidError::topology(
            OP_CUT,
            TopologyFailure::ZeroLengthVector,
        ));
    };
    let mut cutter = PlaneCutter::new(plane_point, normal);
    let tolerance = b.tolerance();
    do_cut(k, b, env, curve_ref, &mut cutter, tolerance, true, None)
}

/// `SmApiCut(pBrep, rPlanePt, rPlaneNormal)`: [`cut_notified`] through an arena-only
/// notification store (the caller holds none).
///
/// # Errors
///
/// Those of [`cut_notified`].
pub fn cut(k: &mut Kernel, b: &mut Brep, plane_point: Point3, plane_normal: Vec3) -> Result<()> {
    let mut state = ArenaNotifyState::new(b);
    let mut env = state.env(None);
    let curve_ref =
        |e: EdgeId, _type_code: i64| crate::topology::loopuse::notify_ref(EntityRef::Edge(e));
    cut_notified(k, b, &mut env, &curve_ref, plane_point, plane_normal)
}
