// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::cutting` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::topology::brep::cutting::*;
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

/// Methods of [`PlaneCutter`] that need more than its own crate has.
pub trait PlaneCutterInBrep6: Sized {
    fn merge_intersection(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        env: &mut NotifyEnv<'_>,
        curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
        xsect_tol_3d: f64,
        subset_faces: Option<&[FaceId]>,
    ) -> Result<()>;
}

impl PlaneCutterInBrep6 for PlaneCutter {
    /// `SmPlaneCutter::MergeIntersection(pTgtBrep, dXSectTol3d, pOptSubsetFaces)`:
    /// sections every face of `b` (or of `subset_faces`) whose box lies within
    /// `xsect_tol_3d` of the plane and merges the section curves into the face
    /// (`MergeCurvesOnSurface`, through the plane bounded to the B-rep's box), keeping
    /// their edges in [`PlaneCutter::cutter_edges`]; then splits every wire edge where it
    /// crosses the plane away from its ends.
    ///
    /// # Errors
    ///
    /// Those of the bounding boxes, [`create_plane_from_bbox`], the face sections,
    /// `GlobalPropertyAnalysis`, the curve evaluations and `MakeVertexSplitEdge` (its
    /// `SM_ERR` included); [`SolidError::Unported`] from the curve merge.
    fn merge_intersection(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        env: &mut NotifyEnv<'_>,
        curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
        xsect_tol_3d: f64,
        subset_faces: Option<&[FaceId]>,
    ) -> Result<()> {
        // init state
        self.cutter_edges.clear();

        // make temporary nurb plane which is larger than the Brep BBox.
        let bbox = calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?;
        let plane = create_plane_from_bbox(k, &bbox, self.plane_point, self.plane_normal, 0.0)?;

        // get target Brep faces
        let faces = match subset_faces {
            Some(subset) => subset.to_vec(),
            None => bp1::faces(b, None)?,
        };

        // (upstream's face box is declared outside the loop: a failed box keeps the last)
        let mut face_box = Extent3d::new();

        // split every target Brep face with this plane
        for f in faces {
            // locals for plane/surface intersections
            let surface = face2::surface(b, f)?
                .ok_or_else(|| SolidError::topology(OP_MERGE, TopologyFailure::FaceWithoutSurface))?
                .clone_for_evaluation()?;
            let uv_domain = face2::uv_domain(b, f)?;

            // Skip Faces far from cutting plane
            if let Some(bx) = ignored(crate::query::face::p1::calculate_bounding_box(
                k, &mut *b, f, false,
            ))? {
                face_box = bx;
            }
            let dist = face_box.distance_to_plane(self.plane_point, self.plane_normal);
            if dist.abs() > xsect_tol_3d {
                continue;
            }

            // XSect plane with Face->Surface
            let approx_tol_3d = tol::approx_tol3d(k, tol::approx_tol3d(k, xsect_tol_3d) / 4.0);
            let section = face_planar_section_curves(
                k,
                b,
                f,
                &surface,
                &uv_domain,
                self.plane_point,
                self.plane_normal,
                Some(approx_tol_3d),
                None,
            )?;
            let mut curves_3d = section.curves_3d;
            // (one UV entry per 3D curve, as upstream indexes them; `None` where the
            // intersector made none, upstream's null entry)
            let mut uv_curves = section.uv_curves;
            uv_curves.resize_with(curves_3d.len(), || None);

            // no work - no cuts
            if curves_3d.is_empty() {
                continue;
            }

            // Now classify and merge intersections into the Brep
            let merged = p10::merge_curves_on_surface_through_surface(
                k,
                b,
                env,
                curve_ref,
                f,
                xsect_tol_3d,
                &mut curves_3d,
                Some(&uv_curves),
                plane.clone(),
            );

            // skip Merge calls that failed - Don't abort the entire operation because of a
            // failure here [070310]
            let Some((_new_faces, edges_in_brep)) = ignored(merged)? else {
                continue;
            };

            // accumulate list of Edges added to TgtBrp
            self.cutter_edges.extend(edges_in_brep);
        }

        // wire edges

        // get modified targetBrep edges
        let wire_edges = bp1::wire_edges(b, None)?;

        // split every targetBrep wireEdge with this plane
        for wire in wire_edges {
            let mut wire_edge = wire;

            // for wire edges
            if !edge::is_wire(b, wire_edge)? {
                continue;
            }
            let plane_d = -self.plane_point.dot(self.plane_normal);
            let vectors = [self.plane_normal];
            let solutions = {
                let e = b.edge(wire_edge)?;
                let curve = e.curve.as_ref().ok_or_else(|| {
                    SolidError::topology(OP_MERGE, TopologyFailure::EdgeWithoutCurve)
                })?;
                // find wire/plane intersection points
                curve
                    .global_property_analysis::<NoObject>(
                        k,
                        &e.interval,
                        CurvePropertyType::PlaneIntersection,
                        xsect_tol_3d,
                        &PropertyAnalysisOptions {
                            property_value: Some(plane_d),
                            opt_vectors: &vectors,
                            want_comb: false,
                            handle: None,
                        },
                    )?
                    .solutions
            };

            // For every solution - merge points not on the cutplane into TgtBrep
            for sol in solutions.as_slice() {
                let param = sol.start.param(0)?;
                let v1 = edge::vertex(b, wire_edge)?
                    .ok_or_else(|| broken_link(OP_MERGE, EDGE_NO_VERTEX))?;
                let v2 = edge::other_vertex(b, wire_edge, Some(v1))?
                    .ok_or_else(|| broken_link(OP_MERGE, EDGE_NO_VERTEX))?;

                // get edge endPoints, Curve, and SolutionPoint
                let new_v_pnt = b
                    .edge(wire_edge)?
                    .curve
                    .as_ref()
                    .ok_or_else(|| {
                        SolidError::topology(OP_MERGE, TopologyFailure::EdgeWithoutCurve)
                    })?
                    .evaluate_point(k, param)?;

                // when solutionPoint is not close to endPoints
                if new_v_pnt.distance(vertex::point(b, v1)?)
                    > xsect_tol_3d + vertex::tolerance(b, v1)?
                    && new_v_pnt.distance(vertex::point(b, v2)?)
                        > xsect_tol_3d + vertex::tolerance(b, v2)?
                {
                    // split the wire edge with the solutionPoint
                    let split = p9::make_vertex_split_edge(k, b, wire_edge, param, env, curve_ref)?;
                    if !split.split {
                        return Err(SolidError::topology(
                            OP_MERGE,
                            TopologyFailure::EdgeNotSplit,
                        ));
                    }
                    let (Some([_new_e1, new_e2]), Some(new_v)) = (split.edges, split.vertex) else {
                        return Err(broken_link(
                            OP_MERGE,
                            "the split reports an edge split without its new edges or vertex, \
                             though it makes them when it splits",
                        ));
                    };
                    // SM_OLDTOL_LINE pNewV->SetTolerance(SM_XSECT_TO_ZONETOL3D(dXSectTol3d))
                    let zone = tol::zone_tol3d(k, tol::zone_tol3d(k, xsect_tol_3d) / 2.0);
                    vertex::set_tolerance(b, new_v, zone, true, true)?;

                    // Change Edge to point to second edge in split - this is because
                    // solutions are sorted in ascending order.
                    wire_edge = new_e2;
                }
            }
        }

        // all done
        Ok(())
    }
}
