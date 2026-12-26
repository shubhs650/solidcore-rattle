// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::topology::proto_topology::p3::*;

use crate::curve::curve::p2::Curve;
use crate::curve::curve::p6::is_measurable_box;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::CurveKind;
use crate::error::boolean::BooleanFailure;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{circle_coplanar_circle_intersect_in_contact, CircleCircle};
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{
    coincidence_reach_3d, contact_tol_3d, xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d,
    USE_DEFAULT,
};
use crate::intersect::curve_class::p5::ExtractOptions;
use crate::intersect::curve_class::{ClassificationInit, CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    periodic_trim_witness, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::knots::Side;
use crate::query::face::p2 as face_p2;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::surface::p6::COINCIDENT_TANGENT_SINE;

use super::p1::proto::{are_connected, can_imprint, find_position_from_pcs, topo_dimension};
use super::p1::DeclaredContact;
use super::p1::{
    EdgeDefId, ProtoEdgeId, ProtoFaceId, ProtoTopologyManager, ProtoVertexId, VertexDefId,
};

// ---- the manager's members ------------------------------------------------------------

impl<O: ClassObject + 'static> ProtoTopologyManager<O> {

    /// Sets an edge definition's interval.
    pub fn set_ed_interval(&mut self, ed: EdgeDefId, ivl: Extent1d) -> Result<()> {
        self.ed_meta_mut(ed)
            .ok_or(dangling("edge definition is deleted"))?
            .set_xsect_interval(ivl);
        Ok(())
    }

    /// Sets an edge definition's 3D curve.
    pub fn set_ed_curve_3d(&mut self, ed: EdgeDefId, curve: Option<O>) -> Result<()> {
        self.ed_meta_mut(ed)
            .ok_or(dangling("edge definition is deleted"))?
            .set_xsect_curve_3d(curve);
        Ok(())
    }

    /// An edge definition's 3D curve (`which` 0) or UV curve `which` (1, 2).
    pub fn ed_curve(&self, ed: EdgeDefId, which: i32) -> Result<Option<O>> {
        let d = self
            .edge_def(ed)
            .ok_or(dangling("edge definition is deleted"))?;
        Ok(if which == 0 {
            d.xsect_curve_3d()
        } else {
            d.xsect_uv_curve(which)
        })
    }

    /// Not upstream: of `pieces` (a proto edge and the pieces split off it so far in
    /// [`Self::split_intersecting_proto_edges`], all in its curve's parameters), the first
    /// not deleted whose interval holds `ta` and `tb`, each within `tol` of it (a negative
    /// `tol` asks for a value inside it by that much).
    pub fn piece_holding(
        &self,
        pieces: &[ProtoEdgeId],
        ta: f64,
        tb: f64,
        tol: f64,
    ) -> Option<ProtoEdgeId> {
        pieces.iter().copied().find(|&p| {
            self.proto_edge(p).is_some_and(|e| {
                let iv = e.xsect_interval();
                iv.contains_value(ta, tol) && iv.contains_value(tb, tol)
            })
        })
    }

    /// The combine-and-delete step of `SplitIntersectingProtoEdges`: when both proto
    /// vertices exist and differ, combines the second into the first and deletes it.
    pub fn combine_and_delete_pvs(
        &mut self,
        pv1: Option<ProtoVertexId>,
        pv2: Option<ProtoVertexId>,
    ) -> Result<()> {
        if let (Some(a), Some(b)) = (pv1, pv2) {
            if a != b {
                self.combine_proto_vertex(a, b)?;
                self.pv_meta_mut(b)
                    .ok_or(dangling("proto vertex is deleted"))?
                    .clear_vertex_definitions();
                self.remove_proto_vertex(b)?;
                self.delete_proto_vertex_object(b);
            }
        }
        Ok(())
    }

    /// Not upstream (#18927): the error that refuses the operation when replacing an
    /// overlapping proto edge group failed part way. A port-side error (unported,
    /// cancelled, preparation required) is returned as it is; any other becomes the cause
    /// of a [`BooleanFailure::OverlapGroupNotReplaced`], which is also kept for the
    /// Boolean ([`ProtoTopologyManager::take_self_loop_refusal`]): it must not go on from
    /// the half-replaced intersection.
    pub fn refuse_unreplaced_group(&mut self, cause: SolidError) -> SolidError {
        if cause.is_unported_or_cancelled()
            || matches!(cause, SolidError::PreparationRequired { .. })
        {
            return cause;
        }
        let refusal = Failure::new(
            OP_RESOLVE_OVERLAPPING,
            BooleanFailure::OverlapGroupNotReplaced,
        )
        .caused_by(cause)
        .into_error();
        self.note_self_loop_refusal(refusal.clone());
        refusal
    }

    /// The part of `SmProtoTopologyManager::ResolveOverlappingProtoEdges()` that takes the proto
    /// edges of `group` out: out of the proto faces' coincident lists, their edge definitions
    /// and the proto edges deleted, and the proto vertices left without proto edges with them.
    /// The curves deleted are added to `deleted_curves`. Returns every proto face that listed
    /// a proto edge of the group as coincident.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted object.
    pub fn take_out_proto_edges(
        &mut self,
        group: &[ProtoEdgeId],
        deleted_curves: &mut Vec<O>,
    ) -> Result<Vec<ProtoFaceId>> {
        // PFs keep a list of coincident PEs. Check every ProtoFace: the group can be
        // coincident with more than one, and its PEs are deleted below.
        // every ProtoFace that listed a PE of the group
        let mut replace_pfs: Vec<ProtoFaceId> = Vec::new();
        let pfs: Vec<ProtoFaceId> = self.proto_faces().to_vec();
        for &pf in &pfs {
            let face = self
                .proto_face_mut(pf)
                .ok_or(dangling("proto face is deleted"))?;
            let list = face.coinc_proto_edges_mut();
            let size = list.len();
            list.retain(|p| !group.contains(p));
            if list.len() != size {
                replace_pfs.push(pf);
            }
        }

        // Delete all OverlappingPE->EdgeDef and any PV that has no remaining PEs
        let mut overlap_pvs: Vec<ProtoVertexId> = Vec::new();
        for &overlap in group {
            let (start, end, eds) = {
                let e = self
                    .proto_edge(overlap)
                    .ok_or(dangling("proto edge is deleted"))?;
                (
                    e.start_proto_vertex(),
                    e.end_proto_vertex(),
                    e.edge_definitions().to_vec(),
                )
            };
            let start = start.ok_or(dangling("proto edge has no start proto vertex"))?;
            let end = end.ok_or(dangling("proto edge has no end proto vertex"))?;
            if !overlap_pvs.contains(&start) {
                overlap_pvs.push(start);
            }
            if !overlap_pvs.contains(&end) {
                overlap_pvs.push(end);
            }

            // Remove and delete all EdgeDefs from this OverlappingPE
            for ed in eds {
                self.remove_edge_definition(ed, false)?;
                deleted_curves.extend(
                    self.ed_meta_mut(ed)
                        .ok_or(dangling("edge definition is deleted"))?
                        .destruct(),
                );
                deleted_curves.extend(self.delete_edge_definition(ed));
            }

            // remove PE from End and Start ProtoVertex->PE list
            self.pv_meta_mut(start)
                .ok_or(dangling("proto vertex is deleted"))?
                .remove_proto_edge(overlap)?;
            self.pv_meta_mut(end)
                .ok_or(dangling("proto vertex is deleted"))?
                .remove_proto_edge(overlap)?;

            // remove the OverlappingPEs from this PE; clear the end vertices
            {
                let e = self
                    .pe_meta_mut(overlap)
                    .ok_or(dangling("proto edge is deleted"))?;
                e.clear_overlapping_pes();
                e.set_start_proto_vertex(None);
                e.set_end_proto_vertex(None);
            }

            // remove OverlapPE from ProtoTopoMgr, then delete it
            self.remove_proto_edge(overlap)?;
            self.forget_proto_edge(overlap);
            deleted_curves.extend(self.delete_proto_edge_object(overlap));
        }

        // for every accumulated end ProtoVertex with no other PEs, delete it after
        // removing and deleting all its VertexDefs
        for &opv in &overlap_pvs {
            let v = self
                .proto_vertex(opv)
                .ok_or(dangling("proto vertex is deleted"))?;
            if v.num_proto_edges() == 0 {
                let vds: Vec<VertexDefId> = v.vertex_definitions().to_vec();
                for vd in vds {
                    // TRUE = delete ProtoVertexOwner when its count goes to zero
                    self.remove_vertex_definition(vd, true)?;
                    self.delete_vertex_definition(vd);
                }
            }
        }
        Ok(replace_pfs)
    }
}

impl<O: ClassObject + 'static> ProtoTopologyManager<O> {
    /// Not upstream (#17527): adds to an overlapping proto edge `group` whose lowest source
    /// topology is an edge in one B-rep and a face in the other (`topo1`, `topo2`, either
    /// way round) every other listed proto edge that has definitions and all of whose
    /// definitions come from that edge and that face. Each such definition was classified
    /// on the edge and in the face; [`Self::resolve_overlapping_proto_edges`] replaces the
    /// group with every piece of the edge that lies in the face, so a piece left out would
    /// stand beside its own replacement, and the two would be related to one edge of the
    /// other B-rep. Overlap is found by the ends of one piece dropped on the other within the
    /// zone tolerance, so where the edge lies further than that from the face's own curve
    /// (an edge within its tolerance of the face, off it by more than the system zone
    /// tolerance) a piece can share the edge and the face with the group without being
    /// found overlapping it. Groups of any other kind are left as they are.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted proto edge or edge definition.
    pub fn absorb_pieces_of_edge_in_face(
        &self,
        group: &mut Vec<ProtoEdgeId>,
        topo1: Option<O>,
        topo2: Option<O>,
    ) -> Result<()> {
        let (Some(t1), Some(t2)) = (topo1, topo2) else {
            return Ok(());
        };
        let kinds = (t1.class_kind(), t2.class_kind());
        if kinds != (ClassObjectKind::Edge, ClassObjectKind::Face)
            && kinds != (ClassObjectKind::Face, ClassObjectKind::Edge)
        {
            return Ok(());
        }
        for &pe in self.proto_edges() {
            if group.contains(&pe) {
                continue;
            }
            let eds = self
                .proto_edge(pe)
                .ok_or(dangling("proto edge is deleted"))?
                .edge_definitions();
            if eds.is_empty() {
                continue;
            }
            let mut all = true;
            for &ed in eds {
                let d = self
                    .edge_def(ed)
                    .ok_or(dangling("edge definition is deleted"))?;
                if as_topology(d.src_topo(1)) != topo1 || as_topology(d.src_topo(2)) != topo2 {
                    all = false;
                    break;
                }
            }
            if all {
                group.push(pe);
            }
        }
        Ok(())
    }

    /// Not upstream (tangency-labs/solidcraft#30859): deletes every spur of the intersection
    /// loop that lies on an edge of one B-rep and in a face of the other (each of its
    /// definitions comes from one such edge and face). A spur ends at a
    /// proto vertex no other proto edge reaches, and starts at one the loop runs through
    /// without it: an even number of other proto edges, at least two. A face pair's curve that
    /// runs within the edge's tolerance of an edge of its face is classified on that edge
    /// there, and where its gap to the edge grows past the tolerance it leaves the edge
    /// outward: off the face, it ends. The edge's other face meets the face in a curve of its
    /// own, which reaches the edge only where it crosses or touches it, not where the first
    /// curve's gap reached the tolerance. So the piece's end there joins nothing, and imprinted
    /// it left the loop open (a tube's hole rim up to 0.0095 under an M4 thread's flank, at its
    /// tolerance of 0.01: the flank's curve in the hole's wall ran on the rim from -13° to -54°
    /// about the hole and stopped there, while the flank's curve in the tube's outside meets
    /// the rim at -15° and -82° only, and goes on through -15°). A piece with both ends loose
    /// (two bodies touching along a line), or one that continues a chain (one other proto edge
    /// at its other end), may be what the merge closes the loop with, and stays; so does a piece
    /// coincident with a proto face, an edge a coincident face pair copies whole onto the
    /// other body's face of the same surface (a bore recut coaxially at its own radius), and a
    /// piece whose loose end is on a vertex of its edge or on the boundary of its face: there
    /// the edge or the face ends, so the piece is the whole of a line the bodies touch along,
    /// not a curve that left the edge, which ends inside both (a channel wall's seam on the
    /// line where a column standing in the channel is tangent to the wall, up to the column's
    /// top circle, which touches the seam in that one point). One pass
    /// finds them all: deleting a spur leaves its loose proto vertex without proto edges and an
    /// odd number of others at its other one, so it makes no new spur, and a spur found before
    /// is checked again before it goes. The caller runs it only where both B-reps are closed
    /// and manifold: other bodies' curves may end on an open boundary, where such a piece is
    /// the loop's own end (the shell an offset rounds an inset with keeps its pieces). Returns
    /// the curves deleted.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted object; [`SolidError::Cancelled`].
    pub fn drop_loose_edge_in_face_pieces(&mut self, k: &Kernel) -> Result<Vec<O>> {
        let mut spurs = Vec::new();
        for &pe in self.proto_edges() {
            k.check_cancelled("topology::proto_topology::p3::drop_loose_edge_in_face_pieces")?;
            if self.is_loose_edge_in_face_piece(pe)? {
                spurs.push(pe);
            }
        }
        let mut deleted_curves = Vec::new();
        for pe in spurs {
            k.check_cancelled("topology::proto_topology::p3::drop_loose_edge_in_face_pieces")?;
            if self.proto_edge(pe).is_some() && self.is_loose_edge_in_face_piece(pe)? {
                self.take_out_proto_edges(&[pe], &mut deleted_curves)?;
            }
        }
        Ok(deleted_curves)
    }

    /// Whether `pe` lies on an edge of one B-rep and in a face of the other, by every one of
    /// its definitions, and is a spur of the loop: one of its two (distinct) proto vertices has
    /// no other proto edge, the other an even number of others, at least two; it coincides with
    /// no proto face, and its loose end lies inside its edge and inside its face
    /// ([`Self::drop_loose_edge_in_face_pieces`]).
    fn is_loose_edge_in_face_piece(&self, pe: ProtoEdgeId) -> Result<bool> {
        let e = self
            .proto_edge(pe)
            .ok_or(dangling("proto edge is deleted"))?;
        let (Some(start), Some(end)) = (e.start_proto_vertex(), e.end_proto_vertex()) else {
            return Ok(false);
        };
        if start == end {
            return Ok(false);
        }
        let eds = e.edge_definitions();
        let Some(&first) = eds.first() else {
            return Ok(false);
        };
        let d = self
            .edge_def(first)
            .ok_or(dangling("edge definition is deleted"))?;
        let topos = (as_topology(d.src_topo(1)), as_topology(d.src_topo(2)));
        let edge_in_face = |(t1, t2): (Option<O>, Option<O>)| {
            (as_kind(t1, ClassObjectKind::Edge).is_some()
                && as_kind(t2, ClassObjectKind::Face).is_some())
                || (as_kind(t1, ClassObjectKind::Face).is_some()
                    && as_kind(t2, ClassObjectKind::Edge).is_some())
        };
        if !edge_in_face(topos) {
            return Ok(false);
        }
        for &ed in eds {
            let d = self
                .edge_def(ed)
                .ok_or(dangling("edge definition is deleted"))?;
            if (as_topology(d.src_topo(1)), as_topology(d.src_topo(2))) != topos {
                return Ok(false);
            }
        }
        let count = |pv: ProtoVertexId| -> Result<usize> {
            Ok(self
                .proto_vertex(pv)
                .ok_or(dangling("proto vertex is deleted"))?
                .num_proto_edges())
        };
        let (at_start, at_end) = (count(start)?, count(end)?);
        // one end reaches no other proto edge; the other is on a loop without this one: an even
        // number of others, at least two, run through it
        let on_loop = |n: usize| n >= 3 && (n - 1) % 2 == 0;
        let loose = if at_start == 1 && on_loop(at_end) {
            start
        } else if at_end == 1 && on_loop(at_start) {
            end
        } else {
            return Ok(false);
        };
        // a piece that coincides with a proto face is a copy of an edge onto a face of the same
        // surface, which coincident face pairs place whole: it is no curve's spur
        if !e.coinc_proto_faces().is_empty() {
            return Ok(false);
        }
        // a curve that left the edge's tolerance ends inside the edge and inside the face; a
        // loose end on the edge's vertex or on the face's boundary is where the edge or the face
        // ends, so the piece is a whole line of contact there
        let (edge_side, face_side) = if as_kind(topos.0, ClassObjectKind::Edge).is_some() {
            (1, 2)
        } else {
            (2, 1)
        };
        let vds = self
            .proto_vertex(loose)
            .ok_or(dangling("proto vertex is deleted"))?
            .vertex_definitions();
        let mut inside = !vds.is_empty();
        for &vd in vds {
            let v = self
                .vertex_def(vd)
                .ok_or(dangling("vertex definition is deleted"))?;
            inside = inside
                && v.src_topo_type(edge_side) == PointClassType::Edge
                && v.src_topo_type(face_side) == PointClassType::Face;
        }
        Ok(inside)
    }
}
