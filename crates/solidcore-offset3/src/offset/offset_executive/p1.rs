// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset1::offset::offset_executive::p1::*;
pub(crate) use ::solidcore_offset2::offset::offset_executive::p1::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use crate::blend::fillet_section::interval::Ivl;
use crate::boolean::merge::p4::KernelManifoldIntersector;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::offset::OffsetFailure;
use crate::error::{
    ignore_status, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::assert_array::ObjectKey as AssertKey;
use crate::geom::attribute::{ids, Attribute, Behavior};
use crate::geom::context::{Context, MarkType};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{Solution, SolutionArray};
use crate::geom::tol::Relation;
use crate::geom::vector2d::Point2;
use crate::heal::stitch::p1::{BorrowedStitchEdits, StitchEditContext};
use crate::heal::stitch::p2 as stitch;
use crate::intersect::topology_solver::p1::TopologySolver;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::offset::offset_geometry_creation::{MateSsiAhead, OffsetGeometryCreation, SsiData};

use crate::query::curve_surface_gap::point_face_gap_bound;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1::{self as bp1, SetRegionVoidType};
use crate::topology::brep::p4::shrink_geometry;
use crate::topology::brep::p7::{self as bp7, FaceCurvesInput, SelfIntersectionCurve};
use crate::topology::brep::p9::CurveIdentity;
use crate::topology::brep_cache::{
    arena_identity, make_brep_cache, BrepCache, BrepObjects, CacheObject, CacheSource,
};
use crate::topology::edge::{self, NotificationStores, NotifyEnv, NotifyState};
use crate::topology::edgeuse::{p1 as eu, p2 as eu2, p3 as eu3};
use crate::topology::face::{p2 as face, p3 as face3};
use crate::topology::topology;
use crate::topology::topology_traverser::face_edges;
use crate::topology::trimming_tools::iso_curve_seam;
use crate::topology::{loopuse, vertex, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, VertexId};

use super::edgeuse::{CapNotifications, MarkSource, ThreadCylinderSectionCache};
use super::p2::OffsetNotifications;
use super::reach::Held;

/// Methods of [`OffsetExecutive`] that need more than its own crate has.
pub trait OffsetExecutiveInOffset3Part2: Sized {
    fn piecewise_merge(
        &mut self,
        kernel: &mut Kernel,
        original: &mut Brep,
        notifications: Option<&mut OffsetNotifications<'_>>,
    ) -> Result<Brep>;
}

impl OffsetExecutiveInOffset3Part2 for OffsetExecutive {
    /// Stitches or merges the assembled offset (`PiecewiseMerge`).
    ///
    /// On the non-merge path the B-rep is taken and relations are cleared *before*
    /// stitching, as upstream. A deferred stitch therefore leaves `offset_brep()` empty.
    /// The merge path builds a new merge B-rep and runs `SmMerge::PiecewiseMerge` over
    /// the offset temporary in the caller's `notifications` stores (`None` refuses it);
    /// the temporary stays in `offset_brep()`, as `m_pOffsetBrep` upstream.
    ///
    /// # Errors
    ///
    /// Those of the stitch and of the merge; [`SolidError::InvalidInput`] for a merge
    /// without `notifications` or without their merge identities.
    fn piecewise_merge(
        &mut self,
        kernel: &mut Kernel,
        original: &mut Brep,
        mut notifications: Option<&mut OffsetNotifications<'_>>,
    ) -> Result<Brep> {
        self.mark_offset_roles(original, notifications.as_deref_mut())?;
        if !self.merge_results {
            return self.stitch_assembled_offset(kernel, notifications, self.create_offset_solid);
        }

        // Surfaces are face-owned concrete values. Face ids identify the two sides
        // of each surface pair; no geometry is copied to build this heuristic.
        let result = self.required_offset_brep()?;
        let mut no_ssi: Relation<FaceId, FaceId> = Relation::default();
        let faceuses = self.faceuse_to_faces.all_firsts();
        for &faceuse in &faceuses {
            let face = input_faceuse_face(original, faceuse)?;
            for offset_face in self.faceuse_to_faces.seconds(faceuse) {
                for edge_id in face_edges(original, face)? {
                    let edge_faces = self.edge_to_faces.seconds(edge_id);
                    for &edge_face in &edge_faces {
                        for blended in self.blend_to_faces.seconds(edge_face) {
                            relate_surface_pair(result, &mut no_ssi, blended, edge_face)?;
                        }
                        relate_surface_pair(result, &mut no_ssi, offset_face, edge_face)?;
                        let start = edge::vertex(original, edge_id)?;
                        let end = edge::other_vertex(original, edge_id, start)?;
                        for vertex in [start, end].into_iter().flatten() {
                            if let Some(vertex_face) = self.vertex_to_faces.second(vertex) {
                                relate_surface_pair(result, &mut no_ssi, edge_face, vertex_face)?;
                            }
                        }
                    }
                    if !edge_faces.is_empty() {
                        continue;
                    }
                    if edge::is_manifold(original, edge_id)? {
                        let primary =
                            present(eu::primary_edgeuse(original, edge_id)?, EDGE_NO_EDGEUSE)?;
                        // Not upstream (WR-344, tangency-labs/solidcore#469): see
                        // `relates_mated_offsets`.
                        let unmated = edge::edgeuses(original, edge_id, None, None)?
                            .iter()
                            .any(|eu| self.unmated_edgeuses.contains(eu));
                        // (not upstream: a kept edge's offsets keep their own curves)
                        let kept = self.kept_edges.contains(&edge_id);
                        // (not upstream, solidcraft#26414) whether the edge is a smooth seam by
                        // the tangency test itself, not taken as mated for another reason
                        let mut smooth = false;
                        if kept
                            || relates_mated_offsets(self.extend_convex_edges(), unmated, || {
                                smooth = eu2::is_tangent_sector(
                                    kernel,
                                    original,
                                    primary,
                                    self.tangency_tol_degrees(),
                                    false,
                                    true,
                                )?;
                                Ok(smooth)
                            })?
                        {
                            let start = edge::vertex(original, edge_id)?;
                            let end = edge::other_vertex(original, edge_id, start)?;
                            for edgeuse in edge::edgeuses(original, edge_id, None, None)? {
                                if eu::faceuse(original, edgeuse)? == Some(faceuse) {
                                    let radial = input_edgeuse_radial(original, edgeuse)?;
                                    let radial_faceuse = input_edgeuse_faceuse(original, radial)?;
                                    let beside = input_faceuse_face(original, radial_faceuse)?;
                                    for radial_face in self.faceuse_to_faces.seconds(radial_faceuse)
                                    {
                                        // (not upstream, solidcore#3454) the two meet again,
                                        // away from this edge: the merge finds that cut
                                        if self.opening_cuts_again(
                                            original,
                                            result,
                                            [(face, offset_face), (beside, radial_face)],
                                        )? {
                                            continue;
                                        }
                                        relate_surface_pair(
                                            result,
                                            &mut no_ssi,
                                            offset_face,
                                            radial_face,
                                        )?;
                                    }
                                    if !smooth {
                                        continue;
                                    }
                                    // (not upstream, solidcraft#26414) at an end of a smooth
                                    // seam where no vertex face is built, this offset meets
                                    // the edge faces of the face across the seam only at
                                    // that end, where that is proved
                                    // (`offset_clears_edge_round`): no curve to find
                                    let across = input_faceuse_face(original, radial_faceuse)?;
                                    for v in [start, end].into_iter().flatten() {
                                        if self.vertex_to_faces.second(v).is_some() {
                                            continue;
                                        }
                                        for other in vertex::edges(original, v, Some(across))? {
                                            let edge_faces = self.edge_to_faces.seconds(other);
                                            if edge_faces.is_empty()
                                                || !self.offset_clears_edge_round(
                                                    kernel, original, faceuse, other,
                                                )?
                                            {
                                                continue;
                                            }
                                            for edge_face in edge_faces {
                                                relate_surface_pair(
                                                    result,
                                                    &mut no_ssi,
                                                    offset_face,
                                                    edge_face,
                                                )?;
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                for vertex in face_vertices(original, face)? {
                    if let Some(vertex_face) = self.vertex_to_faces.second(vertex) {
                        relate_surface_pair(result, &mut no_ssi, offset_face, vertex_face)?;
                    }
                }
            }
        }
        // (not in the fork, solidcore#3329) a wall and the strip carrying it on share a
        // surface
        for &(wall, strip) in &self.wall_extensions {
            relate_surface_pair(result, &mut no_ssi, wall, strip)?;
        }
        // A short edge can put distinct corners within the merge's coincidence reach.
        // Where every pair of planes is mated or disjoint, the inset needs only stitching.
        if self.inset()
            && self.extend_convex_edges()
            && self.create_offset_solid()
            && self.shell_faces().is_empty()
            && self.unmated_edgeuses.is_empty()
            && faceuses.len() == original.face_list().len()
            && result.face_list().len() == faceuses.len()
            && faceuses
                .iter()
                .all(|&faceuse| self.faceuse_to_faces.seconds(faceuse).len() == 1)
            && crate::topology::brep::p2::is_manifold_solid(original)?
            && has_edge_within_merge_reach(kernel, result)?
        {
            if let Some(trimmed) = planar_inset_ready_for_stitch(kernel, result, &no_ssi)? {
                self.offset_brep = Some(trimmed);
                return self.stitch_assembled_offset(kernel, notifications, false);
            }
        }
        self.clear_relations();
        // Shrink the geometry - this helps some for self intersections
        shrink_geometry(kernel, present(self.offset_brep.as_mut(), NO_OFFSET)?)?;
        // Now Get things ready for piecewise merge (cpp:2453–2474)
        let notifications = notifications.ok_or_else(|| {
            SolidError::invalid_input(OP, "a merging PiecewiseMerge needs notification stores")
        })?;
        let offset = present(self.offset_brep.take(), NO_OFFSET)?;
        let (result, offset) = super::merge::merge_offset(
            kernel,
            offset,
            original.tolerance(),
            &no_ssi,
            notifications,
        );
        self.offset_brep = offset;
        result
    }
}
