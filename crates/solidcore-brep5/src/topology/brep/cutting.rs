// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Cutting a B-rep with an infinite plane: the plane is merged into the B-rep as new
//! edges and vertices, then everything on the plane normal's side is removed
//! (`SmBrepCutting` with an `SmPlaneCutter`, and `SmApiCut`).
//!
//! Upstream: `source/SMLib/src/SmBrepCutting.cpp`, `source/SMLib/inc/SmBrepCutting.h`,
//! `source/SMLib/src/SmCutter.cpp`, `source/SMLib/inc/SmCutter.h`,
//! `source/SM_API/src/SmApiBrep.cpp` (`SmApiCut`).
//!
//! | Rust                         | Upstream                              |
//! |------------------------------|---------------------------------------|
//! | [`PlaneCutter`]              | `SmPlaneCutter`                       |
//! | [`PlaneCutter::new`]         | `SmPlaneCutter::SmPlaneCutter`        |
//! | [`PlaneCutter::merge_intersection`] | `SmPlaneCutter::MergeIntersection` |
//! | [`PlaneCutter::classification`], [`CutClassification`] | `SmPlaneCutter::Classification` |
//! | [`do_cut`]                   | `SmBrepCutting::DoCut` (`SmBrepCutting` holds only its arguments) |
//! | [`cut`], [`cut_notified`]    | `SmApiCut`                            |
//!
//! Deviations:
//! - **Cutter kinds.** Only the plane cutter is ported: `SmApiCut` is the only caller of
//!   `SmBrepCutting`, and it cuts with a plane. `SmCutter`'s base `MergeIntersection` and
//!   `Classification` (`SE(SM_ERR)`) and `SmSurfaceBiLinearCutter` (no caller in
//!   `SM_API`, `SMLib` or the upstream tests) are not; [`do_cut`] takes the plane cutter
//!   directly, so `DoCut`'s bilinear branches (`GetType() == SmSurfaceBiLinearCutter_TYPE`)
//!   are its plane branches. The `Draw` methods and the `SM_DEBUG_CODE` blocks are
//!   omitted.
//! - **Notifications.** The edits notify through the caller's [`NotifyEnv`] (its records,
//!   attributes and identities); `curve_ref` names each new edge curve. [`cut`] uses an
//!   arena-only store ([`ArenaNotifyState`]), as `SmApiCut`'s caller holds none.
//!   `StitchAndOrient` notifies through its own kernel-context edits
//!   ([`p5::stitch_and_orient`]), or, when the caller's edit has lent the kernel
//!   context's callbacks (where those edits would be refused as nested), through the
//!   caller's environment (`p5::stitch_and_orient_notified`).
//! - **Marks.** `SmNewMarkAndLock` advances and locks an unlocked context mark as
//!   upstream ([`MarkLock`], released on every return); the edges and faces it marks are
//!   sets owned by the call (a freshly advanced mark marks nothing).
//! - **Outputs.** `m_apEdgesInCutter` (`GetCutterEdges`) is the
//!   [`PlaneCutter::cutter_edges`] list. The removal lists are [`CutClassification`].
//! - **Statuses.** The statuses upstream ignores (a face's `CalculateBoundingBox`, which
//!   then keeps the previous face's box, `MergeCurvesOnSurface` in the face loop,
//!   `DeleteFace`, `DeleteEdge`, `DeleteVertex`, `StitchAndOrient`) are ignored here too
//!   ([`SolidError::Unported`] still propagates). `SmTemporaryChangeValue`s of the B-rep's
//!   editing flag and the context's doing-Boolean flag are a set and a restore, also on
//!   error.
//! - No recursion.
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

pub const OP_MERGE: &str = "topology::brep::cutting::PlaneCutter::merge_intersection";
const OP_CLASSIFY: &str = "topology::brep::cutting::PlaneCutter::classification";
pub const OP_CUT: &str = "topology::brep::cutting::cut";

/// A defect of the B-rep's own links ([`TopologyFailure::Defect`]) in `op`, with the status
/// `SM_ERR_NULL_POINTER` of the `NER` it replaces.
pub fn broken_link(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, TopologyFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// Why an edge has no vertex at an end.
pub const EDGE_NO_VERTEX: &str = "an edge has no vertex at an end, though the kernel makes every \
                              edge with its two edge uses and their vertex uses";

/// `SmPlaneCutter`: the infinite plane through [`PlaneCutter::plane_point`] with unit
/// normal [`PlaneCutter::plane_normal`]; the part of a B-rep on the normal's side is
/// cut away.
#[derive(Debug, Clone, PartialEq)]
pub struct PlaneCutter {
    /// `m_vPlanePoint`: a point on the cutting plane.
    pub plane_point: Point3,
    /// `m_vPlaneNormal`: the plane's unit normal, pointing to the side removed.
    pub plane_normal: Vec3,
    /// `m_apEdgesInCutter`: the B-rep edges [`PlaneCutter::merge_intersection`] made of
    /// (or found for) the section curves.
    pub cutter_edges: Vec<EdgeId>,
}

/// The removal lists of [`PlaneCutter::classification`] (`rFacesToRemove`,
/// `rEdgesToRemove`, `rVerticesToRemove`), in the order found.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CutClassification {
    /// The faces to delete.
    pub faces: Vec<FaceId>,
    /// The edges to delete.
    pub edges: Vec<EdgeId>,
    /// The vertices to delete.
    pub vertices: Vec<VertexId>,
}

impl PlaneCutter {
    /// `SmPlaneCutter(crPlanePoint, crPlaneNormal)`: the normal is unitized (a zero
    /// normal, which upstream only asserts against, stays zero: `Unitize` leaves it).
    #[must_use]
    pub fn new(plane_point: Point3, plane_normal: Vec3) -> Self {
        // SM_ASSERT(m_vPlaneNormal.LengthSquared() > SM_EFF_ZERO_SQ) is compiled out
        let plane_normal = plane_normal.unitize().unwrap_or(plane_normal);
        PlaneCutter {
            plane_point,
            plane_normal,
            cutter_edges: Vec::new(),
        }
    }

    /// `SmPlaneCutter::Classification(pTgtBrep, dXSectTol3d, ..)`: the faces, edges and
    /// vertices of `b` to delete. A vertex above the plane (on the normal's side, beyond
    /// `xsect_tol_3d`) is removed with the edges and faces at it (the faces get an
    /// `SM_AI_BOOLEAN_DELETE` attribute); a vertex on the plane only when it bounds one
    /// face. An edge not reached from such a vertex is classified by points at `0.45678`
    /// (and `0.65432` when the first is near the plane) of its interval, with its faces;
    /// an edge in the plane only when its single face carries the delete attribute. A face
    /// reached by neither is classified by the edge use binormals of its upward face use.
    /// Increments and locks an unlocked context mark for the call.
    ///
    /// # Errors
    ///
    /// Those of the B-rep lists, the curve evaluations and `EvaluateBinormal`; of the mark
    /// lock; of the attribute store.
    pub fn classification(
        &self,
        k: &mut Kernel,
        b: &mut Brep,
        env: &mut NotifyEnv<'_>,
        xsect_tol_3d: f64,
    ) -> Result<CutClassification> {
        // Set a new mark increment and lock an unlocked mark - we are using marking to
        // prevent retracing things
        let mut mark = MarkLock::new(core::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
        let result = self.classify_marked(k, b, env, xsect_tol_3d);
        let released = mark.release(core::slice::from_mut(&mut k.context));
        let out = result?;
        released?;
        Ok(out)
    }

    /// [`PlaneCutter::classification`] once the mark is held; the marked edges and faces
    /// are local sets.
    fn classify_marked(
        &self,
        k: &Kernel,
        b: &mut Brep,
        env: &mut NotifyEnv<'_>,
        xsect_tol_3d: f64,
    ) -> Result<CutClassification> {
        // init output
        let mut out = CutClassification::default();
        let mut marked_edges: BTreeSet<EdgeId> = BTreeSet::new();
        let mut marked_faces: BTreeSet<FaceId> = BTreeSet::new();

        // for every vertex
        for v in bp1::vertices(b, None)? {
            // get vector from point to plane point
            let vec_to_point = vertex::point(b, v)? - self.plane_point;
            let signed_dist = vec_to_point.dot(self.plane_normal);

            // if the vertex is on the cutting plane AND ONLY on the one face then remove
            // the vertex. This happens when the cutting plane did not split a face
            if signed_dist.abs() < xsect_tol_3d {
                if vertex::faces(b, v)?.len() == 1 {
                    out.vertices.push(v);
                }
                continue;
            }

            // This vertex is definitely above or below the plane. Classify it and all of
            // its connected edges and faces.

            // Classify vertex:
            if signed_dist > 0.0 {
                // Above the plane: place vertex on remove list
                out.vertices.push(v);
            }

            // Classify all edges attached to pVertex:
            for e in vertex::edges(b, v, None)? {
                // skip already processed edges
                if !marked_edges.insert(e) {
                    continue;
                }

                // When edge is attached to vertex above the cutting plane - add edge to
                // remove list
                if signed_dist > 0.0 {
                    out.edges.push(e);
                }
            }

            // Classify all Faces attached to pVertex:
            for f in vertex::faces(b, v)? {
                if !marked_faces.insert(f) {
                    continue;
                }

                // When face is connected to a vertex above the cutting plane - mark plane
                // for deletion
                if signed_dist > 0.0 {
                    // Add attribute to mark it deleted for future use
                    let key = (env.key_of)(EntityRef::Face(f)).key;
                    let attribute = env.attributes.insert(Attribute::long(
                        ids::BOOLEAN_DELETE,
                        1,
                        Behavior::Reference,
                    ))?;
                    env.attributes.add_attribute(key, attribute)?;
                    out.faces.push(f);
                }
            }
        }

        // Now look at every edge that wasn't classified from vertex connections.
        for e in bp1::edges(b, None)? {
            // Skip marked edges: already classified in the Vertex loop.
            if !marked_edges.insert(e) {
                continue;
            }

            // evaluate a nearMid Edge Point - project that to the plane
            let edge_tol = edge::tolerance(b, e)?;
            let ivl = edge::interval(b, e)?;
            let point_at = |t: f64| -> Result<Point3> {
                b.edge(e)?
                    .curve
                    .as_ref()
                    .ok_or_else(|| {
                        SolidError::topology(OP_CLASSIFY, TopologyFailure::EdgeWithoutCurve)
                    })?
                    .evaluate_point(k, ivl.evaluate(t))
            };
            let mut signed_dist = (point_at(0.45678)? - self.plane_point).dot(self.plane_normal);

            // Be loose with this tolerance, because they will be caught when checking
            // faces.
            if signed_dist.abs() < edge_tol + xsect_tol_3d {
                // Try one more interior point to make sure.
                signed_dist = (point_at(0.65432)? - self.plane_point).dot(self.plane_normal);

                // Edge is contained in plane: if edge has only one face then cutting
                // plane did not split a face so remove the edge
                if signed_dist.abs() < edge_tol + xsect_tol_3d {
                    let faces = edge::faces(b, e, None)?;
                    if let [face] = faces.as_slice() {
                        // Check for previously applied attribute on face to remove
                        let key = (env.key_of)(EntityRef::Face(*face)).key;
                        if env
                            .attributes
                            .find_attribute(key, ids::BOOLEAN_DELETE)
                            .is_some()
                        {
                            out.edges.push(e);
                        }
                    }
                    continue;
                }
            }

            // This Edge is definitely above or below the plane. Classify it and all of
            // its connected faces.

            // Classify this edge:
            if signed_dist > 0.0 {
                // Above the plane: remove this Edge.
                out.edges.push(e);
            }

            // Classify all Faces attached to this Edge:
            for f in edge::faces(b, e, None)? {
                if !marked_faces.insert(f) {
                    continue;
                }

                // Classify this face:
                if signed_dist > 0.0 {
                    out.faces.push(f);
                }
            }
        }

        // Finally we have to pick up faces which have no edge or vertices that are not
        // on the plane. These are the dome cases where a dome of a face is cut with the
        // plane. Since all of their edges and vertices are in the plane, we'll look at
        // the binormals of the edges: pointing up or down w.r.t the plane.
        for f in bp1::faces(b, None)? {
            // skip faces already marked; remember this face has been processed
            if !marked_faces.insert(f) {
                continue;
            }

            // for every edgeuse on the face's upward faceuse
            let fu = face2::upward_faceuse(b, f)?.ok_or_else(|| {
                broken_link(
                    OP_CLASSIFY,
                    "the face has no upward face use, though the kernel makes every face with \
                     its two face uses",
                )
            })?;
            for eu in eu1::faceuse_edgeuses(b, fu, false, None)? {
                // get edgeuse midPoint binormal vector
                let e = eu1::edge(b, eu)?.ok_or_else(|| {
                    broken_link(
                        OP_CLASSIFY,
                        "an edge use has no edge, though the kernel links every edge use to its \
                         edge",
                    )
                })?;
                let mid = edge::interval(b, e)?.evaluate(0.5);
                let binormal =
                    eu3::evaluate_binormal(k, b, eu, mid, false, &eu3::BinormalOptions::default())?
                        .binormal;

                // classify the binormal direction against the plane's normal direction
                let dot = binormal.dot(self.plane_normal);

                // skip edges where the binormal vector is nearly tangent to the plane
                if dot.abs() < EFF_ZERO_SQRT {
                    // too close to call try another edge
                    continue;
                }

                // when face is above plane
                if dot > 0.0 {
                    out.faces.push(f);
                }

                break; // go to next face
            }

            // arrive here when all edgesuse midPoint binormals are tangent to the plane.
        }

        // all done
        Ok(out)
    }
}
