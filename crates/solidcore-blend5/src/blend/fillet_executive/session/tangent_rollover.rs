// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::tangent_rollover` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend4::blend::fillet_executive::session::tangent_rollover::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use super::ball_regular::{ball_section_at, ball_section_from, set_ball_radius};
use super::{FilletObject, FilletSession, SessionObjects, SolverObject};
use crate::blend::edge_support::{
    edge_support, EdgeSupport, FanParameter, CURVE_TOL, LINE_SAMPLES,
};
use crate::blend::fillet_custom_solver::{OffsetSurface, SurfaceId};
use crate::blend::fillet_geom::p1::{FilletBrep, FilletSolverId, FilletVertexType};
use crate::blend::fillet_solver::p1::{
    test_manifold_tangent_rollover, FilletSolver, FilletSurfaceGenerator,
    FilletSurfaceGeneratorType, OffsetSurfaceSlot, RolledEdge, RolloverProof, SeamDomain,
};
use crate::blend::fillet_solver::p5::{edge_bounds_material, is_concave_edge};
use crate::blend::fillet_tangent_rollover::{tangent_rollover_supports, Rollover};
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ANG_TOL_RAD;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::knots::Side as KnotSide;
use crate::query::api_queries::face_normal_at_uv;
use crate::surface::offset_surface::SS_UNKNOWN;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p1 as face_p1;
use crate::topology::face::p4 as face_p4;
use crate::topology::{edge, Brep, EdgeId, FaceId, VertexId};

impl FilletSession<'_> {
    /// A constant round of circular section, or a chamfer (the linear section on the same two
    /// offsets, #3465), whose ball's contact lies past a smooth far edge
    /// of a face beside it, all along its edge, rolls on the face beyond: that side's solver
    /// offset surface is replaced by one of the same offset (its sign following the faces'
    /// normals across the edge) on the face beyond's surface, owned by that face, in the solver
    /// and in its fillet geometries, so the rail is traced, classified and trimmed on the face it
    /// lies on. A lone round is decided in closed form, along a straight edge between faces each
    /// a plane or a circular cylinder parallel to it only ([`tangent_rollover_supports`]). So is
    /// a round of several along such an edge that no other round meets ([`Self::round_apart`];
    /// #18411: both rims of a pocket; #18830: the two sides of a slot beside a hole's seam,
    /// one rolling onto the wall the other stands on), its rollover not proved again after the trace
    /// ([`RolloverProof::ClosedForm`]) where each face it rolls onto is a plane or a cylinder
    /// parallel to the edge ([`Rollover::prismatic_beyond`]); any other round of several, such as one of a chain, from
    /// its ball's sections ([`rails_wholly_past`]). A rail that lies past the edge only partway
    /// is left to the rollover recovery after the trace (`ProcessRollOver`).
    ///
    /// # Errors
    /// Those of the topology queries, of the tangency test, of [`tangent_rollover_supports`] and
    /// of [`rails_wholly_past`].
    pub(super) fn roll_over_tangent_edges(&mut self, k: &Kernel) -> Result<()> {
        let lone = self.executive.solvers.len() == 1;
        let ids: Vec<FilletSolverId> = self
            .executive
            .solvers
            .iter()
            .filter_map(|object| match object {
                FilletObject::Solver(id) => Some(*id),
                _ => None,
            })
            .collect();
        // a session that builds the pieces of an edge split at a tangent seam marks its
        // solvers so, for the corners where the pieces meet
        // (`FilletSolver::seam_split`)
        let seam_split = self.executive.seam_split;
        for &id in &ids {
            self.objects.solver_mut(id)?.base_mut().seam_split = seam_split;
        }
        let ends = self.rounds_ends(&ids)?;
        self.objects.rolled_ends_unbuilt.clear();
        // each round's closed-form decision, made once on the faces as they are before any
        // round rolls (rolling changes a solver's offset surfaces, not the body): the round's
        // own where it is lone or apart, and for the others' apart test, where a decision
        // that is `None` (outside the sections it decides, or no inputs) or fails is taken
        // as a round that may roll anywhere. A round that is not apart rolls by its ball's
        // sections instead; on the faces the closed form decides (planes and cylinders
        // parallel to a straight edge) every section across the edge is the same, so for a
        // smooth far edge that spans the round's edge the sections find the contact on the
        // same side of it as the closed form's one section does. The closed form looks only at
        // far edges that span the round's edge and takes the first it rolls over; the
        // sections take the first smooth far edge with no span test, so a far edge split into
        // pieces along the round's edge (a seam cut in two) may be decided differently.
        let all_inputs: Vec<Option<Inputs>> = ids
            .iter()
            .map(|&id| self.rollover_inputs(id))
            .collect::<Result<_>>()?;
        let mut own_decisions: Vec<Option<Result<Decision>>> = all_inputs
            .iter()
            .map(|own| {
                own.as_ref().map(|own| {
                    tangent_rollover_supports(
                        k,
                        &mut *self.objects.target,
                        own.edge,
                        own.faces,
                        own.offsets,
                        own.tangency,
                    )
                })
            })
            .collect();
        for decision in &mut own_decisions {
            // only a cancellation or an unported step stops here, as `probe` lets through;
            // any other failure is the round's own to report where it is decided
            if let Some(Err(error)) = decision.as_ref() {
                if error.is_unported_or_cancelled() {
                    if let Some(Err(error)) = decision.take() {
                        return Err(error);
                    }
                }
            }
        }
        let decided: Vec<Decision> = own_decisions
            .iter()
            .map(|d| match d {
                Some(Ok(sides)) => *sides,
                _ => None,
            })
            .collect();
        // each edge's tangency, asked by every round's apart test of the faces beside it: worked
        // out once for all the rounds (the body does not change in this loop), not once a round
        // (a plate's face beside 408 rims has their 1632 edges: #6478)
        let mut tangency = Tangency::default();
        for (i, &id) in ids.iter().enumerate() {
            self.objects.solver_mut(id)?.base_mut().rollover_proof = RolloverProof::AfterTrace;
            let Some(inputs) = all_inputs.get(i).and_then(Option::as_ref) else {
                continue;
            };
            let apart = if lone {
                Apart::No
            } else {
                self.round_apart(k, i, ends.as_deref(), inputs, &decided, &mut tangency)?
            };
            let closed = if lone || apart != Apart::No {
                match own_decisions.get_mut(i).and_then(Option::take) {
                    Some(decision) => decision?,
                    None => {
                        return Err(defect(
                            "a round's own roll-over decision is not there: one is made for \
                             each round with inputs, and each is taken once",
                            SM_ERR,
                        ))
                    }
                }
            } else {
                None
            };
            // a round main leaves unrolled (its closed form rolls no side, or a straight
            // edge it does not decide) goes to its sections only by a sharp far edge
            let sharp = !self.executive.classify_only
                && !inputs.chamfer
                && (lone || apart != Apart::No)
                && match &closed {
                    Some(r) => r.iter().all(Option::is_none),
                    None => !edge_is_curved(k, &*self.objects.target, inputs.edge)?,
                }
                && sharp_far_edge(k, &*self.objects.target, inputs)?;
            let onto_edge_only = sharp && closed.is_some();
            let mut rollovers = if let Some(rollovers) = closed.filter(|_| !sharp) {
                // the section is every section only on a face beyond that is prismatic
                // along the edge too; elsewhere the rolled rails are proved after the trace
                // (a lone round's as on main)
                let exact = rollovers.iter().flatten().all(|r| r.prismatic_beyond);
                if lone || exact {
                    self.objects.solver_mut(id)?.base_mut().rollover_proof =
                        RolloverProof::ClosedForm;
                }
                // the other round's band on the face this one rolls onto is compared
                // with its rolled rail by the bands' check (#19242)
                rollovers
            } else if lone
                && (self.executive.classify_only
                    || (!sharp && !edge_is_curved(k, &*self.objects.target, inputs.edge)?))
            {
                [None, None]
            } else {
                // a round main leaves unrolled is probed on a copy: the probe's tests build edge
                // uses' UV trims
                let mut copy = if sharp {
                    Some(self.objects.target.clone_standing_for_self()?)
                } else {
                    None
                };
                let Some(solver) = self
                    .objects
                    .solvers
                    .get_mut(id.0 as usize)
                    .and_then(Option::as_mut)
                else {
                    return Err(defect(
                        "a rolling round's solver is not held by the session: it was \
                         read at the same id at the start of the step",
                        SM_ERR,
                    ));
                };
                let on: &mut Brep = match copy.as_mut() {
                    Some(copy) => copy,
                    None => &mut *self.objects.target,
                };
                // where the closed form decided, it rolls onto an edge only
                // (T-4583) a round of several whose rail lies past its face all along, over a
                // smooth edge onto a face that no face at an open end of its edge meets: noted
                // with the largest radius whose rail does not
                if !lone && !onto_edge_only {
                    if let Some(limit) = rolled_end_unbuilt(
                        k,
                        on,
                        solver,
                        inputs,
                        i,
                        ends.as_deref(),
                        &mut tangency,
                    )? {
                        self.objects.rolled_ends_unbuilt.push((id, limit));
                    }
                }
                rails_wholly_past(k, on, solver, inputs, onto_edge_only, &mut tangency)?
            };
            if apart == Apart::No && rollovers.iter().all(Option::is_none) && ids.len() >= 3 {
                if let Some(pair) = probe(crossed_contacts(
                    k,
                    self.objects.target,
                    inputs,
                    &all_inputs,
                ))?
                .flatten()
                {
                    let base = self.objects.solver_mut(id)?.base_mut();
                    base.crossed_seams = Some(pair.map(|r| r.edge));
                    base.rollover_proof = RolloverProof::AfterTrace;
                    rollovers = pair.map(Some);
                }
            }

            for (rail, rollover) in rollovers.into_iter().enumerate() {
                if let Some(rollover) = rollover {
                    self.roll_rail_over(k, id, rail, rollover)?;
                }
            }
        }
        Ok(())
    }

    /// Whether the round `i` of a blend of several, of `ends` (each round's edge's vertices,
    /// [`Self::rounds_ends`]), is apart from the others: no other round's edge has a vertex on
    /// its edge, nor on a face beside it that has a smooth far edge T (one tangent to the face
    /// beyond within `inputs.tangency`, a side it may roll off). On the face beyond T (one it
    /// may roll onto) another round's edge may have a vertex only where that round touches the
    /// face beyond as a face of its own, away from T: it has no vertex at T's ends, where this
    /// round's rolled rail ends, and `decided` (each round's closed-form decision,
    /// [`tangent_rollover_supports`]) shows it does not roll over T itself. Nothing of another
    /// round then lies at its ends or on the face it may roll off, and another round's band
    /// on the face beyond is a band on a face both rounds' rails lie on, which the bands'
    /// check (`geometry_bands_clear_other_rails`) compares with this round's rolled rail.
    /// [`Apart::No`] where `ends` is `None`. `tangency` holds each edge's tangency test once
    /// made, for the other rounds' tests on the same body.
    ///
    /// # Errors
    /// Those of the topology queries and of the tangency test.
    fn round_apart(
        &mut self,
        k: &Kernel,
        i: usize,
        ends: Option<&[Vec<VertexId>]>,
        inputs: &Inputs,
        decided: &[Decision],
        tangency: &mut Tangency,
    ) -> Result<Apart> {
        let Some(ends) = ends else {
            return Ok(Apart::No);
        };
        let others: Vec<VertexId> = ends
            .iter()
            .enumerate()
            .filter(|&(j, _)| j != i)
            .flat_map(|(_, own)| own.iter().copied())
            .collect();
        let met = |vertices: &[VertexId]| vertices.iter().any(|v| others.contains(v));
        if ends.get(i).is_none_or(|own| met(own)) {
            return Ok(Apart::No);
        }
        let target = &mut *self.objects.target;
        for &face in &inputs.faces {
            // a tangency test that fails (an edge with no mate, as on a sheet) finds no
            // smooth edge, as in the sections' probe ([`sides_wholly_off`])
            for (e, _) in smooth_edges(k, target, face, inputs.tangency, tangency)? {
                if e == inputs.edge {
                    continue;
                }
                let t_ends: Vec<VertexId> = edge::vertices(target, e, None)?
                    .into_iter()
                    .flatten()
                    .collect();
                for f in edge::faces(target, e, None)? {
                    let on_face = face_vertices(target, f)?;
                    if f == face {
                        if met(&on_face) {
                            return Ok(Apart::No);
                        }
                        continue;
                    }
                    for (j, own) in ends.iter().enumerate() {
                        if j == i || !own.iter().any(|v| on_face.contains(v)) {
                            continue;
                        }
                        let rolls_over_t = match decided.get(j).copied().flatten() {
                            Some(sides) => sides.iter().flatten().any(|r| r.edge == e),
                            None => true,
                        };
                        if rolls_over_t || own.iter().any(|v| t_ends.contains(v)) {
                            return Ok(Apart::No);
                        }
                    }
                }
            }
        }
        Ok(Apart::Clear)
    }

    /// The vertices of each solver's edge of `ids`, in order; `None` where a solver has no
    /// edge.
    ///
    /// # Errors
    /// Those of the topology queries.
    fn rounds_ends(&self, ids: &[FilletSolverId]) -> Result<Option<Vec<Vec<VertexId>>>> {
        let target = &*self.objects.target;
        let mut ends: Vec<Vec<VertexId>> = Vec::new();
        for &id in ids {
            let base = self.objects.solver(id)?.base();
            let Some(edge) = base
                .edgeuses
                .into_iter()
                .flatten()
                .next()
                .map(|u| eu1::edge(target, u))
                .transpose()?
                .flatten()
            else {
                return Ok(None);
            };
            ends.push(
                edge::vertices(target, edge, None)?
                    .into_iter()
                    .flatten()
                    .collect(),
            );
        }
        Ok(Some(ends))
    }

    /// The edge, faces, offsets and tangency of solver `id` when it is a constant round of
    /// circular section, or a chamfer's linear one, with an edge use on each side, else `None`.
    pub(super) fn rollover_inputs(&self, id: FilletSolverId) -> Result<Option<Inputs>> {
        let object = self.objects.solver(id)?;
        let base = object.base();
        // a chamfer is the linear section between the feet of the same point, a fixed offset
        // from each face (`ChamferDefinition::offsets`), so it rolls over as a round does
        // (#3465)
        let section = base
            .fsg
            .as_ref()
            .map(FilletSurfaceGenerator::fillet_surface_generator_type);
        let rolls = matches!(
            section,
            Some(FilletSurfaceGeneratorType::Circular | FilletSurfaceGeneratorType::Linear)
        );
        if !matches!(object, SolverObject::ConstantRadius(_)) || !rolls {
            return Ok(None);
        }
        let tangency = base.tangency_tolerance;
        let uses = base.edgeuses;
        let mut offsets = [0.0; 2];
        for (offset, rail) in offsets.iter_mut().zip(0..2) {
            *offset = base
                .surface(rail)?
                .ok_or_else(|| defect(SOLVER_OFFSETS, SM_ERR_NULL_POINTER))?
                .surface
                .offset_distance();
        }
        let target = &*self.objects.target;
        let [Some(u0), Some(u1)] = uses else {
            return Ok(None);
        };
        let Some(edge) = eu1::edge(target, u0)? else {
            return Ok(None);
        };
        let face_of = |u| -> Result<FaceId> {
            eu1::faceuse(target, u)?
                .map(|fu| eu1::faceuse_face(target, fu))
                .transpose()?
                .flatten()
                .ok_or_else(|| {
                    defect(
                        "an edge use a round's solver rolls on has no face: the solver is set \
                         up on the edge uses of the two faces it blends",
                        SM_ERR_NULL_POINTER,
                    )
                })
        };
        let faces = [face_of(u0)?, face_of(u1)?];
        Ok(Some(Inputs {
            edge,
            faces,
            offsets,
            tangency,
            chamfer: section == Some(FilletSurfaceGeneratorType::Linear),
            seam_split: self.executive.seam_split,
        }))
    }

    /// Solver `id`'s rail `rail` rolls on `rollover.face`: its offset surface there, in the
    /// solver and in its fillet geometries, of the same offset, its sign (and the solver's
    /// orientation on that side) following the faces' normals across the edge.
    fn roll_rail_over(
        &mut self,
        k: &Kernel,
        id: FilletSolverId,
        rail: usize,
        rollover: Rollover,
    ) -> Result<()> {
        let geoms = self.objects.solver(id)?.base().fillet_geoms();
        // a rail rolled onto an edge takes the support its trial carried, from the same inputs
        let (support, rollover, fan) = if rollover.onto_edge {
            let inputs = self.rollover_inputs(id)?.ok_or_else(|| {
                defect(
                    "a round rolled onto an edge has no roll-over inputs: its sections were \
                     solved from them",
                    SM_ERR,
                )
            })?;
            let (surface, fan, rolled, _) =
                onto_edge_roll(k, &*self.objects.target, &inputs, rail, rollover)?.ok_or_else(
                    || {
                        defect(
                            "a round rolled onto an edge has no support: its trial built one",
                            SM_ERR,
                        )
                    },
                )?;
            (surface, rolled, Some(fan))
        } else {
            let face_surface =
                crate::topology::face::p2::surface(self.objects.target, rollover.face)?
                    .ok_or_else(|| {
                        Failure::new(OP, BlendFailure::FaceHasNoSurface)
                            .with_status(SM_ERR_NULL_POINTER)
                            .at(EntityRef::Face(rollover.face))
                            .into_error()
                    })?
                    .clone_for_evaluation()?;
            (face_surface, rollover, None)
        };
        let solver = self.objects.solver_mut(id)?.base_mut();
        roll_solver_surface(k, solver, rail, &support, rollover, fan)?;
        let sign = if rollover.opposite_normals { -1.0 } else { 1.0 };
        for &g in &geoms {
            let Some(slot) = self.objects.pseudo.geom_mut(g)?.off_surfs.get_mut(rail) else {
                continue;
            };
            let Some(own) = slot.as_ref() else {
                continue;
            };
            let (distance, extends) = (
                own.surface.offset_distance() * sign,
                own.surface.allow_extension(),
            );
            let mut copy = OffsetSurface::new(
                k,
                distance,
                support.clone_for_evaluation()?,
                SurfaceId::Face(rollover.face),
                SS_UNKNOWN,
            )?;
            copy.surface.set_allow_extension(extends);
            *slot = Some(copy);
        }
        Ok(())
    }
}

impl SessionObjects<'_> {
    /// Whether every rail of solver `id` rolled over a smooth far edge of its face before the
    /// trace ([`rails_wholly_past`]) lies on the face beyond, proved on the rail as traced and
    /// trimmed ([`rail_within_face`]): the acceptance of that rollover, which the sections
    /// [`rails_wholly_past`] solves only propose. `false` where a rail is not proved so, also
    /// where its proof fails ([`probe`]). A rollover decided in closed form
    /// ([`tangent_rollover_supports`], [`RolloverProof::ClosedForm`]) is not taken again here.
    ///
    /// # Errors
    /// [`SolidError::Unported`] and a cancellation from the proofs; those of the lookups.
    pub(super) fn rolled_rails_on_their_faces(
        &mut self,
        k: &Kernel,
        id: FilletSolverId,
    ) -> Result<bool> {
        let (rolled, rolled_edges, proof, geoms, fit, edgeuses, crossed, seam_split) = {
            let base = self.solver(id)?.base();
            (
                base.rolled_faces,
                base.rolled_edges,
                base.rollover_proof,
                base.fillet_geoms(),
                base.approx_tol_3d,
                base.edgeuses,
                base.crossed_seams,
                base.seam_split,
            )
        };
        if proof == RolloverProof::ClosedForm || rolled.iter().all(Option::is_none) {
            return Ok(true);
        }
        for g in geoms {
            for (which, onto) in rolled.iter().enumerate() {
                let Some(onto) = *onto else {
                    continue;
                };
                let Some(rail) = self.pseudo.geom(g)?.rail(which) else {
                    return Ok(false);
                };
                let orig_face = match edgeuses.get(which).copied().flatten() {
                    Some(eu) => eu1::face(self.target, eu)?,
                    None => None,
                };
                let within = match rolled_edges.get(which).copied().flatten() {
                    Some(rolled) => {
                        rail_on_edge(k, &*self.target, &self.pseudo, rail, rolled.edge, fit)
                    }
                    None => rail_within_face(
                        k,
                        self.target,
                        &self.pseudo,
                        rail,
                        onto,
                        orig_face,
                        crossed.and_then(|seams| seams.get(which).copied()),
                        fit,
                        seam_split,
                    ),
                };
                if probe(within)? != Some(true) {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }
}
