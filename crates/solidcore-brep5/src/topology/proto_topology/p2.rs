// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::proto_topology::p2::*;
pub(crate) use ::solidcore_brep4::topology::proto_topology::p2::*;

use cad_geom::interval::{box3, Ivl};

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::BooleanFailure;
use crate::error::topology::TopologyFailure;
use crate::error::EntityRef;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{xsect_tol3d, zone_tol3d, ScaledZero};
use crate::intersect::curve_class::p3::curve_runs_along;
use crate::intersect::curve_class::p6::MergeContext;
use crate::intersect::curve_class::{CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassObject, ClassObjectKind, MergeOutputs, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, max3, max4, min2, Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::surface::surface::exact_pieces::{common_trim_interval, trim_unsnapped};
use crate::surface::surface::p2::SurfaceKind;
use crate::topology::brep::p5::EdgeInFace;
use crate::topology::VertexId;

use super::p1::proto::{
    are_connected, can_imprint, find_position_from_pcs, seam_curve, topo_dimension, ED_TOL_FACTOR,
};
use super::p1::EdgeDefId;
use super::p1::EdgeDefinition;
use super::p1::ProtoEdgeId;
use super::p1::ProtoTopology;
use super::p1::ProtoTopologyManager;
use super::p1::ProtoVertex;
use super::p1::ProtoVertexId;
use super::p1::SeamStraddle;
use super::p1::VertexDefId;
use super::p1::VertexDefinition;

impl<O: ClassObject + 'static> ProtoTopologyManager<O> {
    pub fn vd_ref(&self, vd: VertexDefId) -> Result<&VertexDefinition<O>> {
        self.vertex_def(vd)
            .ok_or(dangling("vertex definition is deleted"))
    }

    pub fn vd_mut(&mut self, vd: VertexDefId) -> Result<&mut VertexDefinition<O>> {
        self.vd_meta_mut(vd)
            .ok_or(dangling("vertex definition is deleted"))
    }

    pub fn ed_ref(&self, ed: EdgeDefId) -> Result<&EdgeDefinition<O>> {
        self.edge_def(ed)
            .ok_or(dangling("edge definition is deleted"))
    }

    pub fn ed_mut(&mut self, ed: EdgeDefId) -> Result<&mut EdgeDefinition<O>> {
        self.ed_meta_mut(ed)
            .ok_or(dangling("edge definition is deleted"))
    }

    pub fn pv_live(&self, pv: Option<ProtoVertexId>) -> Result<ProtoVertexId> {
        pv.filter(|&pv| self.proto_vertex(pv).is_some())
            .ok_or(dangling("proto vertex is null or deleted"))
    }

    pub fn pe_live(&self, pe: Option<ProtoEdgeId>) -> Result<ProtoEdgeId> {
        pe.filter(|&pe| self.proto_edge(pe).is_some())
            .ok_or(dangling("proto edge is null or deleted"))
    }

    /// Deletes the edge definition `ed` after `Destruct` (`pED->Destruct(); delete
    /// pED;`): the curves deleted.
    pub fn destruct_and_delete(&mut self, ed: EdgeDefId) -> Vec<O> {
        let mut deleted = self
            .ed_meta_mut(ed)
            .map(EdgeDefinition::destruct)
            .unwrap_or_default();
        deleted.extend(self.delete_edge_definition(ed));
        deleted
    }

    /// Not upstream (#16637): records `absorbed` (the computed points of definitions combined
    /// away, `absorbed_points_of`) at `pv` and covers every point it has absorbed where it
    /// is, without moving it ([`ProtoVertex::cover_absorbed`]), unless that grows it into
    /// another vertex definition (#18312, [`Self::set_grown_proto_vertex`]).
    pub fn cover_in_place(
        &mut self,
        k: &Kernel,
        pv: ProtoVertexId,
        absorbed: &[Point3],
        bounded: bool,
    ) -> Result<()> {
        let mut grown = self
            .proto_vertex(pv)
            .ok_or(dangling("proto vertex is deleted"))?
            .clone();
        grown.absorb(absorbed, bounded);
        grown.cover_absorbed();
        self.set_grown_proto_vertex(k, pv, grown)
    }

    /// Not upstream (#18312): writes `grown`, the proto vertex `pv` placed or covering what
    /// it absorbed (#16637), unless its grown tolerance reaches, from where `grown` is, a
    /// vertex definition of another proto vertex that `pv`'s tolerance kept clear of from
    /// where `pv` was ([`Self::growth_reaches_another`]; the placement is ours, not
    /// upstream's, so "clear before" is judged before it; `pv`'s own definitions are what it
    /// stands for).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when `pv` is deleted; the refusal
    /// ([`Self::refuse_growth_overlap`]) of a growth into another definition, with `pv`
    /// unchanged.
    pub fn set_grown_proto_vertex(
        &mut self,
        k: &Kernel,
        pv: ProtoVertexId,
        grown: ProtoVertex,
    ) -> Result<()> {
        let v = self
            .proto_vertex(pv)
            .ok_or(dangling("proto vertex is deleted"))?;
        if self.growth_reaches_another(
            k,
            v.position(),
            v.tolerance(k),
            grown.position(),
            grown.tolerance(k),
            None,
            v.vertex_definitions(),
        )? {
            return Err(self.refuse_growth_overlap(grown.tolerance(k)));
        }
        *self
            .pv_meta_mut(pv)
            .ok_or(dangling("proto vertex is deleted"))? = grown;
        self.pv_spatial_update(pv);
        Ok(())
    }

    /// Not upstream (WR-306): the hull points the definition `from`, about to be combined
    /// away, recorded for the self-loops it absorbed go to `to`, which grows to cover them
    /// where it is ([`VertexDefinition::take_over_hull`]). Nothing changes when `from` holds
    /// none. Not upstream (#18312): nor when the growth would reach another vertex
    /// definition `to`'s tolerance kept clear of ([`Self::growth_reaches_another`]); the
    /// combine is refused then.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted definition; [`SolidError::Failed`] when
    /// a point lies at no finite distance from `to`, and the refusal
    /// ([`Self::refuse_growth_overlap`]) of a growth into another definition (`to` is
    /// unchanged in both).
    pub fn hand_over_hull(&mut self, k: &Kernel, from: VertexDefId, to: VertexDefId) -> Result<()> {
        let hull = self.vd_ref(from)?.absorbed_hull().to_vec();
        if hull.is_empty() {
            return Ok(());
        }
        let current = self.vd_ref(to)?;
        let mut grown = current.clone();
        grown.take_over_hull(k, &hull)?;
        if self.growth_reaches_another(
            k,
            current.position(),
            current.tolerance(k),
            grown.position(),
            grown.tolerance(k),
            current.proto_vertex(),
            &[to, from],
        )? {
            return Err(self.refuse_growth_overlap(grown.tolerance(k)));
        }
        *self
            .vertex_def_mut(to)
            .ok_or(dangling("vertex definition is deleted"))? = grown;
        Ok(())
    }

    /// Sets the vertex definitions listed at `pv`.
    pub fn write_vertex_definitions(
        &mut self,
        pv: ProtoVertexId,
        vds: &[Option<VertexDefId>],
    ) -> Result<()> {
        let keep = vds.iter().flatten().copied().collect();
        self.pv_set_vertex_defs(pv, keep)
    }

    /// Not upstream (WR-306): the refusal of a split that would move a definition holding
    /// an absorbed curve where its tolerance cannot cover that curve without reaching
    /// another vertex definition, of its own proto vertex or of any other listed one (or
    /// to no finite distance from it: `needed` is `None`), kept
    /// for the Boolean to return as the other self-loop refusals are.
    pub fn refuse_moving_absorbed(&mut self, needed: Option<f64>) -> SolidError {
        let refusal = SolidError::boolean(
            OP_RESOLVE_PE,
            BooleanFailure::SelfLoopSplitReachesVertex { needed },
        );
        self.note_self_loop_refusal(refusal.clone());
        refusal
    }

    /// Not upstream (#18312): the refusal of a resolution that would grow a vertex
    /// definition or a proto vertex, to cover what it absorbed, to tolerance `needed` and
    /// into another vertex definition its tolerance kept clear of
    /// ([`Self::growth_reaches_another`]), kept for the Boolean to return as the self-loop
    /// refusals are.
    pub(crate) fn refuse_growth_overlap(&mut self, needed: f64) -> SolidError {
        let refusal = SolidError::boolean(
            OP_RESOLVE_PV,
            BooleanFailure::AbsorbedCoverReachesVertex { needed },
        );
        self.note_self_loop_refusal(refusal.clone());
        refusal
    }

    /// Not upstream (WR-306, #18312): whether a tolerance ball of radius `old_tol` at
    /// `before`, grown to radius `grown` at `centre`, reaches a vertex definition that the
    /// ball before kept clear of ([`grown_into`]): one of the proto vertex `own`, or of any
    /// other listed one, other than `skip` (the definitions the ball stands for) and deleted
    /// ones. An overlap the growth does not cause is left as upstream leaves it.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when `own` is deleted.
    #[allow(clippy::too_many_arguments)]
    pub fn growth_reaches_another(
        &self,
        k: &Kernel,
        before: Point3,
        old_tol: f64,
        centre: Point3,
        grown: f64,
        own: Option<ProtoVertexId>,
        skip: &[VertexDefId],
    ) -> Result<bool> {
        let mut pvs = Vec::new();
        if let Some(own) = own {
            self.proto_vertex(own)
                .ok_or(dangling("proto vertex is deleted"))?;
            pvs.push(own);
        }
        pvs.extend(self.proto_vertices().iter().filter(|&&pv| Some(pv) != own));
        for pv in pvs {
            // (a deleted proto vertex or definition holds no vertex)
            let Some(v) = self.proto_vertex(pv) else {
                continue;
            };
            for &x in v.vertex_definitions() {
                if skip.contains(&x) {
                    continue;
                }
                if let Some(d) = self.vertex_def(x) {
                    if grown_into(before, old_tol, centre, grown, d.position(), d.tolerance(k)) {
                        return Ok(true);
                    }
                }
            }
        }
        Ok(false)
    }

    pub fn pe_eds_len(&self, pe: ProtoEdgeId) -> Result<usize> {
        Ok(self
            .proto_edge(pe)
            .ok_or(dangling("proto edge is deleted"))?
            .num_edge_definitions())
    }

    pub fn pe_ed_at(&self, pe: ProtoEdgeId, i: usize) -> Result<Option<EdgeDefId>> {
        Ok(self
            .proto_edge(pe)
            .ok_or(dangling("proto edge is deleted"))?
            .edge_definitions()
            .get(i)
            .copied())
    }

    /// The listed proto vertex containing `position`, or a new listed one there with
    /// the manager's tolerance (`FindOrCreateProtoVertex`); and whether it was
    /// created. Not upstream: a proto vertex is found only within the combined tolerance
    /// of the two points ([`ProtoTopologyManager::find_proto_vertex_within`], the point's
    /// being the manager's tolerance it would be created with).
    ///
    /// # Errors
    ///
    /// Those of [`ProtoTopologyManager::find_proto_vertex_within`].
    pub fn find_or_create_proto_vertex(
        &mut self,
        k: &Kernel,
        position: Point3,
    ) -> Result<(ProtoVertexId, bool)> {
        let found =
            self.find_proto_vertex_within(k, position, zone_tol3d(k, self.raw_tolerance()), None)?;
        if let Some(pv) = found {
            return Ok((pv, false));
        }
        let pv = self.new_proto_vertex(position, self.raw_tolerance())?;
        self.add_proto_vertex(pv);
        Ok((pv, true))
    }

    /// Unlists the edge definition `ed` from its proto edge (not deleted), and with
    /// `remove_owner_if_empty` unlists and deletes that proto edge when it has no
    /// definitions left (`RemoveEdgeDefinition`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for deleted objects or no proto edge; the removals'
    /// `SM_ERR` (passed on as the fork does, bcc6f01).
    pub fn remove_edge_definition(
        &mut self,
        ed: EdgeDefId,
        remove_owner_if_empty: bool,
    ) -> Result<()> {
        let owner = self.pe_live(self.ed_ref(ed)?.proto_edge())?;

        // status ignored upstream (passed on as the fork does)
        self.pe_remove_edge_def(owner, ed)?;

        let is_empty = self
            .proto_edge(owner)
            .is_some_and(|o| o.num_edge_definitions() < 1);
        if remove_owner_if_empty && is_empty {
            self.remove_proto_edge(owner)?;
            // SolidCraft fix 93efd6d (UB-239): drop the references to it first
            self.forget_proto_edge(owner);
            let _ = self.delete_proto_edge_object(owner);
        }
        Ok(())
    }

    /// Not upstream (#31189): whether one of two exactly placed definitions of one proto
    /// vertex is a corner both operands have (a vertex `v1` of B-rep 1 on a vertex `v2` of
    /// B-rep 2) and the other the crossing of two line edges `e1`, `e2` that end there,
    /// which can only be that corner.
    ///
    /// The proof is on B-rep 2's own lines. Let `e1` be coincident with another edge `e3` of
    /// B-rep 2 that also ends at `v2` ([`ProtoTopologyManager::set_coincident_edges`]: end
    /// for end within their intersection tolerance, so everywhere). `e2` and `e3` are two
    /// lines through `v2`, and two lines meet once. The result has one edge for `e1` and
    /// `e3`, so `e2` meets that edge at `v2` and nowhere else. The computed crossing of `e2`
    /// with `e1` lies off the corner only because `e1` lies a gap `g` within the tolerance
    /// off `e3`: at `g / sin θ` along it, for edges at the angle `θ`, which passes the summed
    /// tolerances for a shallow `θ` (2.2e-5 for 3.5e-6 at 9 degrees). Kept as a second place
    /// it splits `e1` and `e2` beside the corner and not `e3`, which leaves `e3` two mates.
    /// The same holds with the B-reps' roles swapped.
    ///
    /// Without such an `e3` the crossing is kept: two edges that leave a corner at a shallow
    /// angle and cross beyond it are one edge up to the crossing and two past it. So is a
    /// crossing too far off for a vertex to cover within the check's limit.
    ///
    /// It is kept too where a face of `e1` and a face of `e2` are flush ([`flush_faces`]:
    /// one plane, facing one way), as the caps of two bodies of one height are: there the
    /// merge can refuse, with the crossing gone, what it builds with the crossing kept.
    ///
    /// # Errors
    ///
    /// Those of [`are_connected`] and [`flush_faces`]; [`SolidError::InvalidInput`] for
    /// deleted definitions.
    pub fn crossing_at_shared_corner(
        &self,
        k: &Kernel,
        topology: &impl ProtoTopology<O>,
        vd1: VertexDefId,
        vd2: VertexDefId,
    ) -> Result<bool> {
        let (d1, d2) = (self.vd_ref(vd1)?, self.vd_ref(vd2)?);
        if d1.proto_vertex().is_none() || d1.proto_vertex() != d2.proto_vertex() {
            return Ok(false);
        }
        let on = |d: &VertexDefinition<O>, kind: ClassObjectKind| {
            let (a, b) = (d.src_topo(1)?, d.src_topo(2)?);
            (a.class_kind() == kind && b.class_kind() == kind).then_some((a, b))
        };
        let corner_and_crossing = |c: &VertexDefinition<O>, x: &VertexDefinition<O>| {
            Some((
                on(c, ClassObjectKind::Vertex)?,
                on(x, ClassObjectKind::Edge)?,
            ))
        };
        let Some((corner, ((v1, v2), (e1, e2)))) = corner_and_crossing(d1, d2)
            .map(|found| (d1, found))
            .or_else(|| corner_and_crossing(d2, d1).map(|found| (d2, found)))
        else {
            return Ok(false);
        };
        let gap = d1.position().distance(d2.position());
        // the corner stays, so the cover is measured there, whichever definition came first
        let cover = crate::geom::tol::vertex_tol_covering_gap(gap, corner.position());
        let coverable = cover < self.wide_vertex_limit();
        if !coverable
            || !are_connected(topology, Some(v1), Some(e1))?
            || !are_connected(topology, Some(v2), Some(e2))?
        {
            return Ok(false);
        }
        // one place: within the two definitions' tolerances, as for two points
        let reach = d1.tolerance(k) + d2.tolerance(k);
        if flush_faces(k, topology, e1, e2, reach)? {
            return Ok(false);
        }
        for &(a, b) in self.coincident_edge_pairs() {
            if (a == e1 && b != e2 && are_connected(topology, Some(v2), Some(b))?)
                || (b == e2 && a != e1 && are_connected(topology, Some(v1), Some(a))?)
            {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Whether two vertex definitions can be combined, and which to delete
    /// (`CanCombineVertexDefinitions`; 0 neither, 1 the first, 2 the second): for
    /// connected source pairs within five times their tolerances of each other, the
    /// one on higher-dimensional topology; otherwise, when both are on the same
    /// vertex in either B-rep or on the same objects in both, the one with the larger
    /// gap.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for a definition without a topology source object; those
    /// of the `topology` walks of [`are_connected`]; [`SolidError::InvalidInput`] for
    /// deleted definitions.
    pub fn can_combine_vertex_definitions(
        &self,
        k: &Kernel,
        topology: &impl ProtoTopology<O>,
        vd1: VertexDefId,
        vd2: VertexDefId,
    ) -> Result<u64> {
        self.can_combine_vertex_definitions_within(k, topology, vd1, vd2, VD_TOL_FACTOR)
    }

    /// [`ProtoTopologyManager::can_combine_vertex_definitions`] with the distance allowed
    /// between the two definitions `factor` times their summed tolerances (upstream's 5,
    /// or [`EXACT_TOL_FACTOR`] for exactly placed definitions).
    pub fn can_combine_vertex_definitions_within(
        &self,
        k: &Kernel,
        topology: &impl ProtoTopology<O>,
        vd1: VertexDefId,
        vd2: VertexDefId,
        factor: f64,
    ) -> Result<u64> {
        let v1 = self.vd_ref(vd1)?;
        let v2 = self.vd_ref(vd2)?;
        let null = || {
            SolidError::topology(
                OP_COMBINE_VD,
                TopologyFailure::DefinitionWithoutSourceTopology,
            )
        };
        let t11 = v1.src_topo(1).ok_or_else(null)?;
        let t12 = v1.src_topo(2).ok_or_else(null)?;
        let t21 = v2.src_topo(1).ok_or_else(null)?;
        let t22 = v2.src_topo(2).ok_or_else(null)?;

        // If both VDs are on the same Vertex in either Brep, then definitely combine.
        let mut force_combine = false;
        let is_vertex = |t: O| t.class_kind() == ClassObjectKind::Vertex;
        if is_vertex(t11) && t11 == t21 {
            force_combine = true;
        }
        if is_vertex(t12) && t12 == t22 {
            force_combine = true;
        }

        // Now, if they're sitting on the same topology in both Breps, combine.
        if t11 == t21 && t12 == t22 {
            force_combine = true;
        }

        // If either pair is not connected in their Brep, can't combine.
        if !are_connected(topology, Some(t11), Some(t21))? {
            return Ok(0);
        }
        if !are_connected(topology, Some(t12), Some(t22))? {
            return Ok(0);
        }

        // Check distance: if they're too far apart, we can't combine them — unless both
        // definitions sit on the exact same topology in both B-reps with at least one on a
        // face, belong to one proto vertex with no self-loop proto edge connecting them,
        // and that proto vertex's uncertainty regions (or a declared contact) did not prove
        // them apart (docs/booleans.md, "One point or two"). On `(Edge, Edge)` pairs the
        // existing operand edges (and any self-loop proto edges split by `resolve_proto_edge`)
        // already connect distinct crossings along the edge; on a face without a self-loop,
        // leaving both definitions uncombined imprints two isolated vertices in the face
        // interior so attached edges dangle as unsplit spurs.
        // Not upstream (#31189): nor can two definitions be two places when one is a corner
        // both operands have and the other a crossing of two edges that end there, one of
        // them coincident with the other's neighbour (`crossing_at_shared_corner`).
        let dist = v1.position().distance(v2.position());
        let mut tol = v1.tolerance(k) + v2.tolerance(k);
        tol *= factor;
        if dist > tol
            && !(factor <= EXACT_TOL_FACTOR
                && self.crossing_at_shared_corner(k, topology, vd1, vd2)?)
        {
            let on_face = t11.class_kind() == ClassObjectKind::Face
                || t12.class_kind() == ClassObjectKind::Face;
            let same_contact = if on_face && t11 == t21 && t12 == t22 {
                match (v1.proto_vertex(), v2.proto_vertex()) {
                    (Some(pv1), Some(pv2))
                        if pv1 == pv2 && !self.proto_vertex_has_self_loop(pv1) =>
                    {
                        self.points_not_proved_apart_at(
                            k,
                            pv1,
                            v1.position(),
                            v1.tolerance(k),
                            v2.position(),
                            v2.tolerance(k),
                        )?
                    }
                    _ => false,
                }
            } else {
                false
            };
            if !same_contact {
                return Ok(0);
            }
        }

        // get rid of the ones on the higher-dimensional Brep objects.
        let dim11 = topo_dimension(t11);
        let dim12 = topo_dimension(t12);
        let dim21 = topo_dimension(t21);
        let dim22 = topo_dimension(t22);

        let mut can_delete = 0;
        if dim11 < dim21 && dim12 <= dim22 {
            can_delete = 2;
        }
        if dim21 < dim11 && dim22 <= dim12 {
            can_delete = 1;
        }
        if dim12 < dim22 && dim11 <= dim21 {
            can_delete = 2;
        }
        if dim22 < dim12 && dim21 <= dim11 {
            can_delete = 1;
        }

        // Keep the one with the tighter gap.
        if force_combine && can_delete == 0 {
            can_delete = if v1.gap() > v2.gap() { 1 } else { 2 };
        }
        Ok(can_delete)
    }
}
