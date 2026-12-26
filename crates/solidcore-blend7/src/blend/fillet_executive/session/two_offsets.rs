// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Per-edge two-offset preparation using the session's existing solver lifecycle.
//!
//! Upstream: `source/SMLib/src/SmFilletExecutive.cpp`,
//! `source/SMLib/src/SmFilletStandardSolver.cpp`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`FilletSession::prepare_per_edge_two_offsets`] | `SetFilletParameters` setup with `SmConstantRadiusFS::pdOptSecondRadius` |
//! | [`FilletSession::prepare_chamfers`] | not upstream (#2486): chamfers by their sizes, kept in their definitions |
//! | [`FilletSession::prepare_chamfers_along`] | not upstream: the same, each first size along a face the caller names |
//!
//! Deviations: explicit generator descriptors replace cross-section type codes.
//! List sizes and live edges are checked before changing session state. A knife edge's
//! chamfer of distances has no wedge for its definition: it is the linear section on the
//! offsets whose feet are those distances along the faces' curves from the edge
//! ([`crate::blend::chamfer_section::knife`]); or, for designs saved before, the linear
//! section on the ball of radius the distance (#2793,
//! `FilletSession::set_chamfers_as_before`). No recursion.
pub(crate) use ::solidcore_blend5::blend::fillet_executive::session::two_offsets::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{FilletBody, FilletObject, FilletSession, FilletSurfaceGenerator};
use crate::blend::blend_refusal::{chains_among, setback_below_resolution, BlendRefusal};
use crate::blend::chamfer_section;
use crate::blend::chamfer_side::{
    narrowest_wedge_station, widest_wedge_bound, widest_wedge_station,
};
use crate::blend::fillet_executive::p2::FilletParametersAccess;
use crate::blend::fillet_geom::p1::{FilStatus, FilletErrorType};
use crate::blend::fillet_solver::p5::is_knife_edge;
use crate::geom::tol::zone_tol3d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::math::det;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::procedural_blend::chamfer::{ChamferDefinition, ChamferSize};
use crate::surface::surface::SurfaceKind;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::{edge, EdgeId, EdgeuseId};
use crate::{EntityRef, Kernel, Result, SolidError};

impl FilletSession<'_> {
    /// Prepare constant-radius solvers with independent offsets for their first
    /// and second support surfaces. Use [`FilletSurfaceGenerator::Linear`] for
    /// two-distance chamfers. Each list has either one entry for all edges or one
    /// entry per edge. The offsets follow [`Self::blend_edgeuse`]'s surface order.
    ///
    /// Resets the same execution switches and preparation bookkeeping as
    /// `SetFilletParameters` (including disabling global merge), and splits the filleted
    /// edges' vertices by fans as it does. Solvers use four times the edge tolerance for
    /// approximation, 20 degrees for angle and 10 degrees for tangency. A shared
    /// generator is retained before loading; per-edge generators are retained
    /// after loading each solver. Initialization is set only when all loads
    /// succeed. Set execution switches after preparation, as for the existing
    /// per-edge preparation helpers.
    ///
    /// # Errors
    /// [`BlendFailure::NoEdgesGiven`](crate::error::blend::BlendFailure::NoEdgesGiven),
    /// [`BlendFailure::PerEdgeListLength`](crate::error::blend::BlendFailure::PerEdgeListLength)
    /// for a list neither one entry nor one per edge,
    /// [`BlendFailure::EdgeNotInTarget`](crate::error::blend::BlendFailure::EdgeNotInTarget)
    /// for a dead edge, and those of [`Self::blendable_edgeuse`] for an edge without a blend
    /// edge use. Constructor and loader errors propagate, leaving
    /// prior successful loads in the session, as in `SetFilletParameters`.
    pub fn prepare_per_edge_two_offsets(
        &mut self,
        k: &Kernel,
        edges: &[EdgeId],
        first: &[f64],
        second: &[f64],
        generators: &[FilletSurfaceGenerator],
    ) -> Result<()> {
        self.prepare_two_offsets(k, edges, first, second, generators, &[], &[])
    }

    fn prepare_two_offsets(
        &mut self,
        k: &Kernel,
        edges: &[EdgeId],
        first: &[f64],
        second: &[f64],
        generators: &[FilletSurfaceGenerator],
        chamfers: &[Option<ChamferDefinition>],
        on_curves: &[bool],
    ) -> Result<()> {
        check_lists(
            OP,
            edges.len(),
            &[
                (first.len(), false),
                (second.len(), false),
                (generators.len(), false),
                (chamfers.len(), true),
            ],
        )?;
        let live_edges = crate::topology::brep::edges(self.target(), None)?;
        if let Some(index) = edges.iter().position(|id| !live_edges.contains(id)) {
            return Err(SolidError::blend(
                OP,
                crate::error::blend::BlendFailure::EdgeNotInTarget { index },
            ));
        }

        self.executive.initialized = false;
        self.executive.reset_parameter_state();
        let objects: Vec<_> = edges
            .iter()
            .map(|&id| FilletObject::Topology(FilletBody::Target, EntityRef::Edge(id)))
            .collect();
        let points = self.objects.parameters_split_blended_vertex_fans(
            k,
            FilletObject::Body(FilletBody::Target),
            &objects,
        )?;
        self.executive.fan_split_points.extend(points);

        let shared = if generators.len() == 1 {
            Some(self.add_surface_generator(value(OP, generators, 0)?)?)
        } else {
            None
        };
        for (index, &id) in edges.iter().enumerate() {
            let edgeuse = self.blendable_edgeuse(k, id)?;
            let approx_tol =
                4.0 * edge::tolerance(self.target(), id)? * self.executive.tolerance_factor;
            let chamfer = if chamfers.is_empty() {
                None
            } else {
                value(OP, chamfers, index)?
            };
            let r1 = value(OP, first, index)?;
            let angle = 20.0 * (crate::math::PI / 180.0);
            let solver = if chamfer
                .and_then(ChamferDefinition::station_setbacks)
                .is_some()
            {
                // The constant-distance solver seeds a radius of chord / sqrt(2).
                // Use the radius from this edge's reference wedge as the seed.
                self.new_constant_distance_solver(
                    k,
                    edgeuse,
                    r1 * std::f64::consts::SQRT_2,
                    approx_tol,
                    angle,
                    TANGENCY,
                )?
            } else {
                self.new_constant_radius_solver_with_second(
                    k,
                    edgeuse,
                    r1,
                    value(OP, second, index)?,
                    approx_tol,
                    angle,
                    TANGENCY,
                )?
            };
            if let Some(definition) = chamfer {
                let keeps_own_offset = self.objects.own_offset_chamfers.contains(&id);
                let retained = self.objects.solver_mut(solver)?;
                if let super::SolverObject::ConstantRadius(cr) = retained {
                    // The surfaces already carry the signed offsets from the edge sector.
                    // The tracer takes lengths and the normal directions towards their centre.
                    for (r, side) in cr.fillet_radii.iter_mut().zip(&mut cr.solver.orientations) {
                        if *r < 0.0 {
                            *r = -*r;
                            *side = -*side;
                        }
                    }
                }
                retained.base_mut().chamfer = Some(definition);
                retained.base_mut().chamfer_keeps_own_offset = keeps_own_offset;
                retained.base_mut().chamfer_on_curves =
                    on_curves.get(index).copied().unwrap_or(false);
                self.prepare_closed_chamfer_supports(k, id, solver)?;
            }
            self.load_solver(k, solver)?;
            let generator = match shared {
                Some(generator) => generator,
                None => self.add_surface_generator(value(OP, generators, index)?)?,
            };
            self.set_solver_generator(solver, generator)?;
            if value(OP, generators, index)? == FilletSurfaceGenerator::Conic {
                self.check_conic_room(k, id, solver, r1.abs())?;
            }
            // (T-7073) a chamfer held at every station is checked before its trace: its band
            // holds its setback right up to a face's boundary, where a trace with one offset
            // would have failed, so the room on its faces is measured by the setback it holds
            if chamfer
                .and_then(ChamferDefinition::station_setbacks)
                .is_some()
                && self.objects.open_held_chamfers.contains(&id)
            {
                self.check_station_room(k, id, solver)?;
            }
        }
        self.executive.initialized = true;
        Ok(())
    }

    /// The refusal of a chamfer of `edge` that `face` beside it is in the way of.
    fn larger_than_face(&mut self, edge: EdgeId, face: crate::topology::FaceId) -> SolidError {
        use crate::blend::fillet_executive::NoRoomReason;
        use crate::error::blend::BlendFailure;

        let object = |e| FilletObject::Topology(FilletBody::Target, e);
        let error = &mut self.executive.error;
        error.note_edge_error(
            Some(object(EntityRef::Edge(edge))),
            FilStatus::Failure,
            FilletErrorType::NoRoom,
            Some("Fillet Error: the chamfer's line would run through a face beside its edge"),
        );
        error.no_room = Some(NoRoomReason::RailLeavesFace);
        error.side_face = Some(object(EntityRef::Face(face)));
        SolidError::blend_at(
            OP_ALONG,
            BlendFailure::NoRoom(NoRoomReason::RailLeavesFace),
            EntityRef::Edge(edge),
        )
    }

    /// The offsets, in the order of the edge uses `uses`, of knife edge `id`'s chamfer of
    /// `distances` (the first along `uses[1]`'s face where `on_second`, else `uses[0]`'s):
    /// [`chamfer_section::knife`] on the faces' curves at the edge's middle. Refused where the
    /// faces do not part there to second order (no section to measure the size on), and
    /// where a foot is not on its face (a distance longer than the face's curve is across, or
    /// one past the face's end) or the feet cross: there is no chamfer of that size, and no
    /// other size is built in its place.
    fn knife_offsets(
        &mut self,
        k: &Kernel,
        id: EdgeId,
        [u0, u1]: [EdgeuseId; 2],
        distances: [f64; 2],
        on_second: bool,
    ) -> Result<[f64; 2]> {
        let target: &mut crate::Brep = &mut *self.objects.target;
        let middle = target.edge(id)?.interval.evaluate(0.5);
        let Some((bends, toward)) = knife_bends(k, target, u0, u1, middle)? else {
            return Err(size_invalid(id));
        };
        let d = if on_second {
            [distances[1], distances[0]]
        } else {
            distances
        };
        // where the section is exactly a circle or a line on each face, the feet are points of
        // the faces themselves, and one past its face's end is no foot of that face; elsewhere
        // the faces' circles at the edge stand for them, and only their reach is checked
        let target: &mut crate::Brep = &mut *self.objects.target;
        let exact = section_is_exact(k, target, id, u0, u1)?;
        for (own, on) in [(u0, 0), (u1, 1)] {
            let (bend, along) = (value(OP_ALONG, &bends, on)?, value(OP_ALONG, &d, on)?);
            let towards = value(OP_ALONG, &toward, on)?;
            let target: &mut crate::Brep = &mut *self.objects.target;
            let reaches = match chamfer_section::arc_at(bend, along) {
                Some(s) if exact => face_holds(k, target, own, middle, towards, bend, s)?.is_some(),
                Some(_) => true,
                None => false,
            };
            if !reaches {
                let face =
                    eu1::face(target, own)?.ok_or_else(|| defect(OP_ALONG, RADIAL_OF_BLENDABLE))?;
                return Err(self.larger_than_face(id, face));
            }
        }
        match chamfer_section::knife(bends, d)? {
            chamfer_section::Section::Fits(r) => Ok(r),
            chamfer_section::Section::NoChamfer(_) => Err(size_invalid(id)),
        }
    }

    /// A conic's rails must stay on their own faces. Use the two-offset fit
    /// witness on the far boundaries before the blend can remove one of them.
    fn check_conic_room(
        &mut self,
        k: &Kernel,
        edge: EdgeId,
        solver: crate::blend::fillet_geom::p1::FilletSolverId,
        offset: f64,
    ) -> Result<()> {
        use crate::blend::fillet_executive::{FitKind, NoRoomReason};
        use crate::error::blend::BlendFailure;

        let current = self
            .objects
            .solvers
            .get_mut(solver.0 as usize)
            .and_then(Option::as_mut)
            .ok_or_else(|| defect(OP, "the conic solver was just loaded"))?;
        let Some(fit) =
            super::fit_size::largest_size_on_its_faces(k, self.objects.target, current, None)?
        else {
            return Ok(());
        };
        let asked = match fit.kind {
            FitKind::Scale => 1.0,
            FitKind::Radius => offset,
            FitKind::Chord => return Ok(()),
        };
        if fit.size < asked {
            return Err(SolidError::blend_at(
                OP,
                BlendFailure::NoRoom(NoRoomReason::RailLeavesFace),
                fit.face.map_or(EntityRef::Edge(edge), EntityRef::Face),
            ));
        }
        Ok(())
    }

    /// Not upstream (T-7073): a chamfer held at every station must keep its band on its faces:
    /// the largest factor of its setbacks that does ([`super::fit_size::largest_size_on_its_faces`],
    /// sized by the setback its ball holds at a boundary point) below 1 refuses it, naming that
    /// face; the fit is reported as that factor.
    fn check_station_room(
        &mut self,
        k: &Kernel,
        edge: EdgeId,
        solver: crate::blend::fillet_geom::p1::FilletSolverId,
    ) -> Result<()> {
        use crate::blend::fillet_executive::{FitKind, NoRoomReason};
        use crate::error::blend::BlendFailure;

        let current = self
            .objects
            .solvers
            .get_mut(solver.0 as usize)
            .and_then(Option::as_mut)
            .ok_or_else(|| defect(OP, "the chamfer's solver was just loaded"))?;
        if let Some(fit) =
            super::fit_size::largest_size_on_its_faces(k, self.objects.target, current, None)?
        {
            if fit.kind == FitKind::Scale && fit.size < 1.0 {
                let at = fit.face.map_or(EntityRef::Edge(edge), EntityRef::Face);
                let reason = Some(NoRoomReason::RailLeavesFace);
                self.executive.error.code = FilletErrorType::NoRoom as i32;
                self.executive.error.no_room = reason;
                // the factor of its setbacks that keeps the band on its faces, an open bound
                // (at it the band reaches the boundary), less the fit margin (a thousand of the
                // edge's tolerances) in the factor's units, the margin over its setback
                let setback = current
                    .base()
                    .station_setbacks()
                    .map_or(0.0, |[a, b]| a.max(b));
                let size =
                    fit.size - 1000.0 * edge::tolerance(self.objects.target, edge)? / setback;
                if setback.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
                    || size.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
                {
                    return Err(SolidError::blend_at(
                        OP,
                        BlendFailure::NoRoom(NoRoomReason::RailLeavesFace),
                        at,
                    ));
                }
                let fit = crate::blend::fillet_executive::FitSize {
                    size,
                    edge: Some(edge),
                    kind: FitKind::Scale,
                };
                self.executive.note_fit_radius(
                    size,
                    Some(FilletObject::Topology(
                        FilletBody::Target,
                        EntityRef::Edge(edge),
                    )),
                    fit.kind,
                );
                return Err(SolidError::FilletRefused {
                    operation: OP,
                    code: crate::error::SM_ERR,
                    entity: Some(at),
                    reason,
                    fit,
                });
            }
        }
        self.check_station_end_peaks(k, edge, solver)
    }

    /// Not upstream (T-7073): at an end of a chamfer held at every station, a side edge of one
    /// of its faces F that leaves the end and comes back onto its other face G (a sloped boss's
    /// top cut by a slot: the top's edge along the slot joins the rim's two ends) bounds its
    /// band on F: the band's rail reaches that edge only where a ball touching F on it and G
    /// holds a setback over the one asked. Where none along the edge does (the edge's peak, its
    /// greatest such setback, is no more than the one asked), the rail misses the edge and the
    /// chamfer cannot end on it: refused, as a round there is (`blend_corner::end`'s
    /// `max_ball_over_side_edge`), naming F. Equal setbacks only.
    fn check_station_end_peaks(
        &mut self,
        k: &Kernel,
        edge: EdgeId,
        solver: crate::blend::fillet_geom::p1::FilletSolverId,
    ) -> Result<()> {
        use crate::blend::fillet_executive::NoRoomReason;
        use crate::error::blend::BlendFailure;
        const SAMPLES: u32 = 48;

        // (#36895) each whole, past the splits of its faces' surfaces
        let sides = super::fit_size::whole_side_edges(k, self.objects.target, edge)?;
        let target = &*self.objects.target;
        let fs = self
            .objects
            .solvers
            .get(solver.0 as usize)
            .and_then(Option::as_ref)
            .ok_or_else(|| defect(OP, "the chamfer's solver was just loaded"))?
            .base();
        let Some([d, d2]) = fs.station_setbacks() else {
            return Ok(());
        };
        if d != d2 {
            return Ok(());
        }
        let (start, end) = edge::start_end_vertices(target, edge)?;
        if start.is_none() || start == end {
            return Ok(());
        }
        let mut faces = [None, None];
        for (rail, slot) in faces.iter_mut().enumerate() {
            if let Some(eu) = fs.edgeuse(rail)? {
                *slot = eu1::face(target, eu)?;
            }
        }
        let [Some(f0), Some(f1)] = faces else {
            return Ok(());
        };
        for (f_index, (face, other)) in [(f0, f1), (f1, f0)].into_iter().enumerate() {
            for (pieces, far) in &sides {
                let bounds = |&side: &EdgeId| -> Result<bool> {
                    Ok(edge::faces(target, side, None)?.contains(&face))
                };
                let Some(first) = pieces.first() else {
                    continue;
                };
                if !bounds(first)? {
                    continue;
                }
                // its far end lies back on G
                let at = crate::topology::vertex::point(target, *far)?;
                let gap =
                    crate::blend::fillet_cliff_overflow::distance_to_surface(k, target, other, at)?;
                if gap > 10.0 * target.tolerance() {
                    continue;
                }
                let mut peak = 0.0_f64;
                for &side in pieces {
                    let Some(curve) = edge::evaluation_curve(target, side)? else {
                        continue;
                    };
                    let ivl = target.edge(side)?.interval;
                    for i in 1..SAMPLES {
                        k.check_cancelled(OP)?;
                        let q = curve
                            .evaluate_point(k, ivl.evaluate(f64::from(i) / f64::from(SAMPLES)))?;
                        match crate::blend::blend_corner::end::ball_touching_on(
                            k, target, fs, f_index, other, q, None,
                        ) {
                            Ok((false, _, held)) if held.is_finite() => peak = peak.max(held),
                            Err(e) if e.is_unported_or_cancelled() => return Err(e),
                            Ok(_) | Err(_) => {}
                        }
                    }
                }
                if peak > 0.0 && peak <= d {
                    // the largest setback whose rail still lands on the edge: the peak, an
                    // open bound (at it the rail touches the edge), less the fit margin (a
                    // thousand of the edge's tolerances), in the setback's own units: a
                    // station-held chamfer's radius fit is its setback
                    // (`FilletSession::chamfer_fit`)
                    let size = peak - 1000.0 * edge::tolerance(target, edge)?;
                    let at = EntityRef::Face(face);
                    let reason = Some(NoRoomReason::RailLeavesFace);
                    self.executive.error.code = FilletErrorType::NoRoom as i32;
                    self.executive.error.no_room = reason;
                    if size.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
                        return Err(SolidError::blend_at(
                            OP,
                            BlendFailure::NoRoom(NoRoomReason::RailLeavesFace),
                            at,
                        ));
                    }
                    let fit = crate::blend::fillet_executive::FitSize {
                        size,
                        edge: Some(edge),
                        kind: crate::blend::fillet_executive::FitKind::Radius,
                    };
                    self.executive.note_fit_radius(
                        size,
                        Some(FilletObject::Topology(
                            FilletBody::Target,
                            EntityRef::Edge(edge),
                        )),
                        fit.kind,
                    );
                    return Err(SolidError::FilletRefused {
                        operation: OP,
                        code: crate::error::SM_ERR,
                        entity: Some(at),
                        reason,
                        fit,
                    });
                }
            }
        }
        Ok(())
    }

    /// The rails of a closed edge return to the same vertex. An interpolation of a
    /// smooth offset wall can give different normals on the two sides of its seam.
    /// Recover its defining surface from the target face: the solver's evaluation
    /// copy deliberately leaves construction definitions behind.
    fn prepare_closed_chamfer_supports(
        &mut self,
        k: &Kernel,
        edge: EdgeId,
        solver_id: crate::blend::fillet_geom::p1::FilletSolverId,
    ) -> Result<()> {
        use crate::blend::fillet_custom_solver::SurfaceId;
        use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};

        let (start, end) = edge::start_end_vertices(self.target(), edge)?;
        if start.is_none() || start != end {
            return Ok(());
        }
        let tolerance = self.target().tolerance();
        let solver = self
            .objects
            .solvers
            .get_mut(solver_id.0 as usize)
            .and_then(Option::as_mut)
            .ok_or_else(|| defect(OP, "the solver was just constructed"))?
            .base_mut();
        let mut replacements = [None, None];
        for (slot, replacement) in solver.surfaces.iter().zip(&mut replacements) {
            let Some(slot) = slot else { continue };
            let SurfaceId::Face(face) = slot.surface.base_id else {
                continue;
            };
            let Some(original) = self.objects.target.face(face)?.surface.as_ref() else {
                continue;
            };
            let Some(definition) = original.offset_definition() else {
                continue;
            };
            let offset = &slot.surface.surface;
            let Some(mut support) = definition.closed_chamfer_support(
                k,
                original,
                offset.offset_distance(),
                tolerance,
            )?
            else {
                continue;
            };
            support.restore_owner_state(original);
            let mut rebuilt = OffsetSurface::new(
                k,
                offset.offset_distance(),
                support,
                offset.owns_surface(),
                SS_UNKNOWN,
            )?;
            rebuilt.set_allow_extension(offset.allow_extension());
            *replacement = Some(rebuilt);
        }
        if replacements.iter().any(Option::is_some) {
            for (slot, rebuilt) in solver.surfaces.iter_mut().zip(replacements) {
                if let (Some(slot), Some(rebuilt)) = (slot, rebuilt) {
                    slot.surface.surface = rebuilt;
                }
            }
            // The selected edge's clearance admits its old trim. Fit the new
            // rails and section at the accuracy required of the result body.
            solver.approx_tol_3d = solver.approx_tol_3d.min(tolerance);
            solver.finish_construction(k, &mut self.objects.pseudo)?;
        }
        Ok(())
    }

    /// Chamfers `edges` by their sizes (`sizes`: one for all edges or one per edge): two
    /// distances, a distance and an angle, or a chord. Each edge's sizes are converted to
    /// its two offsets at the wedge between its faces (the angle between the directions
    /// into them, [`ChamferDefinition::offsets`]); the edges of one size on a tangent chain
    /// ([`chains_among`]) are one chamfer, measured at the wedge of its edges between planes
    /// (at their middles), else at the narrowest of its edges' wedges: on a closed chain
    /// where each is narrowest along its edge ([`narrowest_wedge`], not where its vertices
    /// put its middle, #25530), on an open one at their middles; moved up to where no station
    /// folds ([`unfolded_wedge`]), so their rails meet where they run on into each
    /// other. If the planar wedges require different offsets, a symmetric chamfer on
    /// the intervening curved faces keeps its setback at every station. The linear
    /// section joins its rails and the solver keeps the sizes: the
    /// chamfer's surface is its definition, the
    /// chord of order 0, and keeps them too. A distance is along the edge's blend edge
    /// use's face (support 1) or its radial mate's (support 2); an angle is to support 1.
    /// With fixed offsets on a curved face, the sizes hold where the wedge was
    /// measured ([`crate::surface::procedural_blend::chamfer`]). Not upstream (solidcore's, #2486).
    ///
    /// # Errors
    ///
    /// Those of [`Self::prepare_per_edge_two_offsets`], at
    /// `blend::fillet_executive::session::prepare_chamfers_along`;
    /// [`BlendFailure::ChamferSizeInvalid`](crate::error::blend::BlendFailure::ChamferSizeInvalid)
    /// at the edge for faces that do not make a wedge there (tangent, or folded back other
    /// than a knife edge chamfered by distances, whose feet are those distances along the
    /// faces' curves from the edge), sizes or setbacks that are not finite and positive, or
    /// normal offsets that overflow;
    /// [`BlendFailure::NoRoom`](crate::error::blend::BlendFailure::NoRoom) at the edge for a
    /// knife edge's distance with no foot on its face;
    /// [`BlendRefusal::ChamferAngleTooLarge`] for an angle past the wedge's room;
    /// [`BlendFailure::SizeBelowResolution`](crate::error::blend::BlendFailure::SizeBelowResolution)
    /// at the edge for a setback (a distance, or one computed from an angle or a chord at
    /// the wedge) below eight times the body's tolerance, along either face.
    pub fn prepare_chamfers(
        &mut self,
        k: &Kernel,
        edges: &[EdgeId],
        sizes: &[ChamferSize],
    ) -> Result<()> {
        self.prepare_chamfers_along(k, edges, sizes, &[])
            .map(|_| ())
    }

    /// `edges`, `sizes` and the support each edge's first size is along, with the edges the
    /// chamfers run on into across seams' vertices (`super::runs_on_across_seams`): each
    /// takes its picked edge's size along the same face, so a chamfer never ends at a seam
    /// (#2864). Where `along` is empty a picked edge's size is along its support 1, and a
    /// run-on edge's along its support 1 or, where its blend edge use lies on the picked
    /// edge's other face, its support 2.
    fn chamfers_run_on(
        &mut self,
        k: &Kernel,
        edges: &[EdgeId],
        sizes: &[ChamferSize],
        along: &[crate::topology::FaceId],
    ) -> Result<(Vec<EdgeId>, Vec<ChamferSize>, Vec<Along>)> {
        let run_ons = super::runs_on_across_seams(
            k,
            self.objects.target,
            edges,
            crate::math::rad_to_deg(TANGENCY),
        )?;
        let (mut edges, mut sizes) = (edges.to_vec(), sizes.to_vec());
        let mut supports: Vec<Along> = if along.is_empty() {
            vec![Along::Support { second: false }; edges.len()]
        } else {
            along.iter().map(|&face| Along::Face(face)).collect()
        };
        for run_on in run_ons {
            edges.push(run_on.edge);
            if sizes.len() != 1 {
                sizes.push(value(OP_ALONG, &sizes, run_on.source)?);
            }
            supports.push(match value(OP_ALONG, &supports, run_on.source)? {
                Along::Face(face) => Along::Face(face),
                Along::Support { second } => Along::Support {
                    second: second != run_on.flipped,
                },
            });
        }
        Ok((edges, sizes, supports))
    }

    /// [`Self::prepare_chamfers`], with each edge's first size along the face `along` names
    /// (empty: support 1 for every edge; else one face per edge, either face of its edge),
    /// and the offsets each edge's solver was given, `[support 1, support 2]` per edge (those
    /// of `edges` in order, then those of the edges they run on into across seams' vertices,
    /// `chamfers_run_on`). A
    /// size along support 2 is kept as it was asked when it is two distances (swapped onto
    /// the supports); a distance and an angle to support 2 is kept as its two setbacks at the
    /// wedge, as no size names an angle to support 2. Not upstream (solidcore's).
    ///
    /// # Errors
    ///
    /// Those of [`Self::prepare_chamfers`];
    /// [`BlendFailure::PerEdgeListLength`](crate::error::blend::BlendFailure::PerEdgeListLength)
    /// for `along` neither empty nor one face per edge, and
    /// [`BlendFailure::ChamferFaceNotOfEdge`](crate::error::blend::BlendFailure::ChamferFaceNotOfEdge)
    /// at the edge for a face that is neither of its edge's.
    pub fn prepare_chamfers_along(
        &mut self,
        k: &Kernel,
        edges: &[EdgeId],
        sizes: &[ChamferSize],
        along: &[crate::topology::FaceId],
    ) -> Result<Vec<[f64; 2]>> {
        self.prepare_sized_offsets(k, edges, sizes, along, FilletSurfaceGenerator::Linear)
    }

    /// Prepare a tangent conic on the rails of two face setbacks.
    ///
    /// # Errors
    /// As for [`Self::prepare_chamfers_along`], or an edge whose offsets cross a support.
    pub fn prepare_conics_along(
        &mut self,
        k: &Kernel,
        edges: &[EdgeId],
        sizes: &[ChamferSize],
        along: &[crate::topology::FaceId],
    ) -> Result<()> {
        self.prepare_sized_offsets(k, edges, sizes, along, FilletSurfaceGenerator::Conic)
            .map(|_| ())
    }

    fn prepare_sized_offsets(
        &mut self,
        k: &Kernel,
        edges: &[EdgeId],
        sizes: &[ChamferSize],
        along: &[crate::topology::FaceId],
        generator: FilletSurfaceGenerator,
    ) -> Result<Vec<[f64; 2]>> {
        let conic = generator == FilletSurfaceGenerator::Conic;
        check_lists(OP_ALONG, edges.len(), &[(sizes.len(), false)])?;
        if !(along.is_empty() || along.len() == edges.len()) {
            return Err(SolidError::blend(
                OP_ALONG,
                crate::error::blend::BlendFailure::PerEdgeListLength {
                    edges: edges.len(),
                    given: along.len(),
                },
            ));
        }
        let (edges, sizes, along) = if conic {
            let supports = if along.is_empty() {
                vec![Along::Support { second: false }; edges.len()]
            } else {
                along.iter().copied().map(Along::Face).collect()
            };
            (edges.to_vec(), sizes.to_vec(), supports)
        } else {
            self.chamfers_run_on(k, edges, sizes, along)?
        };
        let (edges, sizes, along) = (edges.as_slice(), sizes.as_slice(), along.as_slice());
        let mut wedges = Vec::new();
        let mut between_planes = Vec::new();
        let mut knife = Vec::new();
        let knife_tol = k.tolerances.ang_tol_deg * (crate::math::PI / 180.0);
        for &id in edges {
            let u0 = self.blendable_edgeuse(k, id)?;
            let target: &mut crate::Brep = &mut *self.objects.target;
            let u1 =
                eu1::radial(target, u0)?.ok_or_else(|| defect(OP_ALONG, RADIAL_OF_BLENDABLE))?;
            // a knife edge has no wedge: none to measure, and none its chain could take
            let is_knife = is_knife_edge(k, target, id, knife_tol)?;
            knife.push(is_knife);
            if is_knife {
                wedges.push(0.0);
                between_planes.push(false);
                continue;
            }
            let t = target
                .edge(id)
                .map_err(|_| {
                    defect(
                        OP_ALONG,
                        "the edge's blend edge use was just found, so the edge is live",
                    )
                })?
                .interval
                .evaluate(0.5);
            wedges.push(wedge_at(k, target, u0, u1, t)?);
            between_planes.push(on_plane(target, u0)? && on_plane(target, u1)?);
        }
        let target: &mut crate::Brep = &mut *self.objects.target;
        let chains = chains_among(k, target, edges, TANGENCY)?;
        // an edge of a closed chain with no planar edge of its size is measured where its
        // wedge is narrowest, not at its middle, which its vertices place (#25530); an open
        // chain keeps its middles, as before (its narrowest is a separate change)
        let mut closed_unanchored = vec![false; edges.len()];
        for index in 0..edges.len() {
            let size = value(OP_ALONG, sizes, index)?;
            let mut anchored = false;
            let mut ends: Vec<Option<crate::topology::VertexId>> = Vec::new();
            for other in 0..edges.len() {
                if chains.get(index) != chains.get(other)
                    || knife.get(other).copied().unwrap_or(false)
                    || value(OP_ALONG, sizes, other)? != size
                {
                    continue;
                }
                anchored |= between_planes.get(other).copied().unwrap_or(false);
                let id = edges
                    .get(other)
                    .copied()
                    .ok_or_else(|| defect(OP_ALONG, ONE_PER_EDGE))?;
                let (start, end) = edge::start_end_vertices(target, id)?;
                ends.extend([start, end]);
            }
            // closed: every end of the chain's edges is another's (or the same edge's) start
            let closed = ends
                .iter()
                .all(|v| v.is_some() && ends.iter().filter(|w| *w == v).count() == 2);
            if anchored || !closed || knife.get(index).copied().unwrap_or(false) {
                continue;
            }
            if let Some(slot) = closed_unanchored.get_mut(index) {
                *slot = true;
            }
            let (Some(&id), Some(middle)) = (edges.get(index), wedges.get(index).copied()) else {
                return Err(defect(OP_ALONG, ONE_PER_EDGE));
            };
            if let Some((narrowest, gap)) = narrowest_wedge(k, target, id, size)? {
                // the search's gap or the rounding of an angle from two unit vectors: an edge
                // whose wedge is constant to within either keeps its middle's
                let room = gap.max(64.0 * f64::EPSILON) / det::sin(middle);
                if narrowest < middle - room {
                    if let Some(slot) = wedges.get_mut(index) {
                        *slot = narrowest;
                    }
                }
            }
        }
        // An edge beside a curved face whose wedge is one angle all along it (a straight edge
        // where a spline face is flat) holds its size with one offset, as an edge between planes
        // does. Where the chain's edges between planes ask for another offset, taking theirs
        // makes it another size (#36730): it keeps its own, and the chain's other edges are held
        // station by station, as between two edges between planes that differ.
        if !conic && !super::open_chains_one_offset() {
            let steady = steady_beside_planes(
                k,
                target,
                edges,
                sizes,
                &chains,
                [&between_planes, &knife],
                &wedges,
            )?;
            if !steady.is_empty() {
                super::note_open_chain_stationwise();
            }
            for index in steady {
                if let Some(slot) = between_planes.get_mut(index) {
                    *slot = true;
                }
                if let Some(&id) = edges.get(index) {
                    self.objects.own_offset_chamfers.push(id);
                }
            }
        }
        // each edge's wedge: its chain's, past where unequal sizes fold (`unfolded_wedge`)
        let mut measured = Vec::new();
        // (T-7073) the edges of open chains held station by station here, which main keeps on
        // one offset: only their chamfers take the held room checks (`check_station_room`);
        // a closed chain held station by station is main's and keeps main's checks
        let mut open_held: Vec<EdgeId> = Vec::new();
        let mut widest: Vec<Option<f64>> = vec![None; edges.len()];
        for index in 0..edges.len() {
            if knife.get(index).copied().unwrap_or(false) {
                measured.push((0.0, false));
                continue;
            }
            let size = value(OP_ALONG, sizes, index)?;
            let alike = |other: usize| -> Result<bool> {
                Ok(chains.get(index) == chains.get(other)
                    && !knife.get(other).copied().unwrap_or(false)
                    && value(OP_ALONG, sizes, other)? == size)
            };
            let (mut wedge, mut conflicting_planes) =
                chain_wedge(&wedges, &between_planes, index, alike)?;
            if conflicting_planes {
                if let Some(anchor) = planar_anchor_within_tolerance(
                    &wedges,
                    &between_planes,
                    size,
                    0.5 * target.tolerance(),
                    alike,
                )? {
                    wedge = anchor;
                    conflicting_planes = false;
                }
            }
            let mut on_chain = Vec::new();
            let mut uniform = true;
            for other in 0..edges.len() {
                if alike(other)? {
                    on_chain.push(other);
                } else if chains.get(index) == chains.get(other) {
                    // A differently sized chamfer or a knife edge still has a fixed
                    // offset at a Join. Keep the existing compatibility check there.
                    uniform = false;
                }
            }
            let planes = |i: &usize| between_planes.get(*i).copied().unwrap_or(false);
            let setbacks = ChamferDefinition::new(size, wedge).map(|c| c.setbacks());
            if let (false, Ok([d1, d2])) = (on_chain.iter().any(planes), setbacks) {
                if d1 != d2 {
                    let mut tolerance = 0.0_f64;
                    for &other in &on_chain {
                        let id = edges.get(other).copied().ok_or_else(|| {
                            defect(OP_ALONG, "the chain's members are indices of the edges")
                        })?;
                        tolerance = tolerance.max(edge::tolerance(target, id)?);
                    }
                    // the bound's gap moves the fold test's numerator by at most `|d_2 - d_1
                    // cos a| <= d_1 + d_2` times it: by one tolerance at most, a thousandth of
                    // the margin
                    let gap = tolerance / (d1 + d2);
                    let mut opens = wedge;
                    for &other in &on_chain {
                        let id = edges.get(other).copied().ok_or_else(|| {
                            defect(OP_ALONG, "the chain's members are indices of the edges")
                        })?;
                        let w = match widest.get(other).copied().flatten() {
                            Some(w) => w,
                            None => widest_wedge_bound(k, target, id, gap)?.wedge,
                        };
                        if let Some(slot) = widest.get_mut(other) {
                            *slot = Some(w);
                        }
                        opens = opens.max(w);
                    }
                    let margin = FOLD_MARGIN * tolerance;
                    wedge = unfolded_wedge(wedge, [d1, d2], opens, margin);
                }
            }
            // Different planar wedges cannot share an offset while retaining the requested
            // setback. Between these anchors — or on a closed unanchored uniform
            // equal-distance chamfer chain whose edges' wedges require different offsets
            // beyond tolerance (for example, a rim crossing from a flat face onto rounds,
            // #30528) — solve the offset at each station so every edge keeps its setback
            // and meets its neighbours at their common wedge.
            // two distances, equal or not (T-7073): each held at every station where the
            // wedge varies
            let equal_chamfer = uniform
                && match size {
                    ChamferSize::Distances([a, b]) if a == b => true,
                    // two setbacks that differ at a wedge sharper than `acos(smaller/larger)`
                    // put one offset at or below 0 (#31223): the chain keeps its one offset
                    ChamferSize::Distances(_) => on_chain.iter().all(|&other| {
                        wedges.get(other).copied().is_some_and(|w| {
                            matches!(
                                ChamferDefinition::new(size, w).and_then(|c| c.offsets()),
                                Ok([r1, r2]) if r1 > 0.0 && r2 > 0.0
                            )
                        })
                    }),
                    _ => false,
                };
            let mut varying_chain = conflicting_planes;
            if !conic
                && equal_chamfer
                && !varying_chain
                && closed_unanchored.get(index).copied().unwrap_or(false)
                && unanchored_chain_offsets_vary(
                    &wedges,
                    &on_chain,
                    size,
                    0.5 * target.tolerance(),
                )?
            {
                varying_chain = true;
                wedge = wedges
                    .get(index)
                    .copied()
                    .ok_or_else(|| defect(OP_ALONG, ONE_PER_EDGE))?;
            }
            // An open chain or a single edge (or a chain anchored by a planar edge) keeps one
            // offset for all of it, measured at one wedge: where the wedge varies along its
            // curved edges, that offset holds the size asked only where the wedge is the measured
            // one, and the setback changes with it elsewhere (T-7073: 0.55 to 4.2 for 3). Where
            // the offsets the size asks for at the chain's edges' narrowest, middle and end
            // wedges differ by more than half the tolerance, it is solved at every station too,
            // as a closed chain is, so the setback holds everywhere; a chain whose wedge is
            // constant keeps its one offset, as before. So is a closed chain whose edges'
            // measured wedges agree though the wedge varies along an edge (a slanted rim of one
            // closed edge, or of two mirror-image arcs, #36151): its widest wedge is compared
            // too, as its ends and middle can all lie where it is narrowest.
            let closed = closed_unanchored.get(index).copied().unwrap_or(false);
            if !conic && equal_chamfer && !varying_chain && !super::open_chains_one_offset() {
                let tol = 0.5 * target.tolerance();
                let mut low = f64::INFINITY;
                let mut high = f64::NEG_INFINITY;
                // a wedge the size has no positive offsets at: the faces tangent (the chain runs
                // out into a tangent end, where no setback can be held: its offsets grow
                // without bound there), or, for two setbacks that differ, a wedge so sharp that
                // the offsets' meeting point lies on a face (#31223: no ball touches both feet).
                // The chain keeps its one offset there, as before.
                let mut runs_out = false;
                // COMPROMISE (T-7073): a chain that shares a face with another blend of the call
                // keeps its one offset, as before. The check that bands sharing a face stay
                // apart (`BandsClearOtherRails`) does not yet see a band held station by
                // station reach into another's (fillets/18823-…-s1p9-top4p98-d0p4: the chain's
                // band, 0.4 off its straight edge, reaches 0.010 into the window chamfer's, and
                // it built)
                if shares_a_face_with_another(target, edges, &on_chain)? {
                    runs_out = true;
                }
                // COMPROMISE (T-7073): a chain of more than one edge keeps its one offset, as
                // before. Where its pieces join, a piece's run-on past its own edge lies beside
                // the next edge but still holds its setback against its own faces, so the band
                // there is not the size asked (#34345): 18823's slot wall chained into a round
                // and a groove removed 0.2502 held so, where its setbacks held from the real
                // edge remove about 0.32 to 0.36 (the case's derivation) and main's one offset
                // 0.4438. A single open edge is held, and so is a closed chain, as one whose
                // edges' measured wedges differ is above. So is one edge in pieces, split only
                // where a surface beside it is (a cylinder's seam ends on it, #36895): each
                // piece's run-on lies on the next one's own surfaces, and holds its setback there.
                if on_chain.len() > 1 && !closed {
                    let mut whole = Vec::new();
                    if let Some(&id) = on_chain.first().and_then(|&i| edges.get(i)) {
                        whole = super::fit_size::whole_edge(k, target, id)?.0;
                    }
                    runs_out = runs_out
                        || !on_chain
                            .iter()
                            .all(|&i| edges.get(i).is_some_and(|id| whole.contains(id)));
                }
                for &other in &on_chain {
                    if runs_out {
                        break;
                    }
                    if planes(&other) {
                        // a planar edge's wedge is its middle's all along it
                        if let Some(w) = wedges.get(other).copied() {
                            match ChamferDefinition::new(size, w).and_then(|c| c.offsets()) {
                                Ok([r, r2]) if r > 0.0 && r2 > 0.0 => {
                                    low = low.min(r);
                                    high = high.max(r);
                                }
                                _ => runs_out = true,
                            }
                        }
                        continue;
                    }
                    let id = edges.get(other).copied().ok_or_else(|| {
                        defect(OP_ALONG, "the chain's members are indices of the edges")
                    })?;
                    // the station-by-station chamfer's surface is built only between faces the
                    // section's definition takes (`definition_surface`: planes, B-splines,
                    // revolved, extruded, cones, spheres and tori); on any other (a round's
                    // face) the chain keeps its one offset, as before
                    if !station_supports(target, id)? {
                        runs_out = true;
                        break;
                    }
                    let mut samples =
                        wedge_samples(k, target, id, size, wedges.get(other).copied())?;
                    if closed && samples.len() > 1 {
                        samples.extend(widest_wedge(k, target, id, size)?);
                    }
                    for w in samples {
                        match ChamferDefinition::new(size, w).and_then(|c| c.offsets()) {
                            Ok([r, r2]) if r > 0.0 && r2 > 0.0 => {
                                low = low.min(r);
                                high = high.max(r);
                            }
                            _ => runs_out = true,
                        }
                    }
                }
                if !runs_out && low.is_finite() && high.is_finite() && high - low > tol {
                    super::note_open_chain_stationwise();
                    // a closed chain has no ends and keeps main's room checks
                    for &other in on_chain.iter().filter(|_| !closed) {
                        if let Some(&e) = edges.get(other) {
                            open_held.push(e);
                        }
                    }
                    varying_chain = true;
                    wedge = wedges
                        .get(index)
                        .copied()
                        .ok_or_else(|| defect(OP_ALONG, ONE_PER_EDGE))?;
                }
            }
            let stationwise = varying_chain && equal_chamfer && !planes(&index);
            measured.push((wedge, stationwise));
        }
        self.objects.open_held_chamfers.extend(open_held);
        // each edge's chamfers (`None` for a knife)
        let mut built: Vec<Option<Prepared>> = Vec::new();
        let mut knife_sizes: Vec<Option<[f64; 2]>> = Vec::new();
        let mut knives = Vec::new();
        for (index, &id) in edges.iter().enumerate() {
            let u0 = self.blendable_edgeuse(k, id)?;
            let target: &crate::Brep = &*self.objects.target;
            let u1 =
                eu1::radial(target, u0)?.ok_or_else(|| defect(OP_ALONG, RADIAL_OF_BLENDABLE))?;
            // the support the first size is along: 1 unless `along` names support 2
            let on_second = match value(OP_ALONG, along, index)? {
                Along::Support { second } => second,
                Along::Face(face) => {
                    let face_of = |u| -> Result<Option<crate::topology::FaceId>> {
                        Ok(match eu1::faceuse(target, u)? {
                            Some(fu) => target.faceuse(fu)?.face,
                            None => None,
                        })
                    };
                    if face_of(u0)? == Some(face) {
                        false
                    } else if face_of(u1)? == Some(face) {
                        true
                    } else {
                        return Err(SolidError::blend_at(
                            OP_ALONG,
                            crate::error::blend::BlendFailure::ChamferFaceNotOfEdge,
                            EntityRef::Edge(id),
                        ));
                    }
                }
            };
            let size = value(OP_ALONG, sizes, index)?;
            // a knife edge has no wedge: its distances are straight lines from the edge to
            // their feet on the faces' curves, as on any other edge, and the chamfer is the
            // linear section on the offsets that stand off both faces at those feet
            // (`chamfer_section::knife`); an angle or a chord has no wedge to be read at. By
            // the ball (`set_chamfers_as_before`), equal distances are the chord between
            // the contacts of the ball of that radius, the linear section on those offsets.
            if knife.get(index).copied().unwrap_or(false) {
                let ChamferSize::Distances([d1, d2]) = size else {
                    return Err(size_invalid(id));
                };
                // by the ball (designs saved before the distances were measured along the
                // faces): equal distances only, the offsets the distance
                let by_ball = self.objects.measure == super::ChamferMeasure::AsBefore;
                if conic
                    || !([d1, d2].iter().all(|d| d.is_finite() && *d > 0.0))
                    || (by_ball && d1 != d2)
                {
                    return Err(size_invalid(id));
                }
                setback_below_resolution(OP_ALONG, id, [d1, d2], self.objects.target.tolerance())?;
                let r = if by_ball {
                    knives.push(id);
                    [d1, d2]
                } else {
                    self.knife_offsets(k, id, [u0, u1], [d1, d2], on_second)?
                };
                built.push(None);
                knife_sizes.push(Some(r));
                continue;
            }
            let (wedge, stationwise) = measured
                .get(index)
                .copied()
                .ok_or_else(|| defect(OP_ALONG, ONE_PER_EDGE))?;
            let asked =
                ChamferDefinition::new(size, wedge).map_err(|_| refused_size(id, size, wedge))?;
            // a size whose setbacks at this wedge are not both positive and finite (an angle
            // so small its second setback underflows to 0, a setback that overflows) is not
            // one the edge can take, whichever face it is along: refused before the swap, so
            // both supports name it alike and the swapped size below always checks
            let [a, b] = asked.setbacks();
            if !(a.is_finite() && a > 0.0 && b.is_finite() && b > 0.0) {
                return Err(size_invalid(id));
            }
            // a setback is how far a rail lies from the edge along its face, whether it was
            // given as a distance or computed from an angle or a chord: one below the
            // smallest size a fillet builds (an angle so small its second setback is far
            // below the body's tolerance) puts the rail on the edge within tolerance, a
            // sliver, refused as such a distance is; before the swap, so either face the
            // first size is along names it alike
            setback_below_resolution(
                OP_ALONG,
                id,
                asked.setbacks(),
                self.objects.target.tolerance(),
            )?;
            let chamfer = if on_second {
                let size = match asked.size {
                    ChamferSize::Distances(_) | ChamferSize::DistanceAngle { .. } => {
                        ChamferSize::Distances([b, a])
                    }
                    // a chord's setbacks are equal: the same along either face
                    chord @ ChamferSize::Chord(_) => chord,
                };
                ChamferDefinition::new(size, wedge)
                    .map_err(|_| {
                        defect(
                            OP_ALONG,
                            "the setbacks were checked positive and finite just above, and the wedge was accepted",
                        )
                    })?
            } else {
                asked
            };
            let curved = {
                let own = wedges.get(index).copied().unwrap_or(f64::NAN);
                let target: &mut crate::Brep = &mut *self.objects.target;
                let middle = target.edge(id)?.interval.evaluate(0.5);
                // A face that bends in the section: the sizes are measured along its curve, not
                // on the straight section the planar offsets read, where that section is exactly
                // a circle or a line on each face and the same all along the edge
                // (`exact_section`, from the faces' kinds), and the edge is measured at its own
                // wedge. Elsewhere (a face of another kind, a section that is no circle or that
                // varies along the edge, an edge measured at its chain's wedge) the sizes are
                // read on the straight section at the measured wedge, as before.
                let exact = (own - wedge).abs() <= 1e-5 && section_is_exact(k, target, id, u0, u1)?;
                let bends = if exact {
                    section_bends(k, target, u0, u1, middle)?
                } else {
                    None
                };
                match bends {
                    Some(bends) if bends.iter().any(|x| x.abs() > chamfer_section::STRAIGHT) => {
                        let bends = if on_second {
                            [bends[1], bends[0]]
                        } else {
                            bends
                        };
                        // No chamfer of these sizes on the exact section (the angle's line
                        // misses the other face, the distances fold on the faces' curves, the
                        // chord does not fit, the offsets' setbacks on the straight section
                        // fold at this wedge), so the size is measured on the straight section:
                        // the exact section refuses a chamfer the straight section builds only
                        // where a face is in the way of the one asked
                        // (`chamfer_section::blocked_by`) and the one built would land on that
                        // face all the same, at another size than the one asked.
                        match chamfer_section::offsets(wedge, bends, size)? {
                            chamfer_section::Section::Fits(along_first) => {
                                let r = if on_second {
                                    [along_first[1], along_first[0]]
                                } else {
                                    along_first
                                };
                                let c = ChamferDefinition::of_offsets(r, wedge).map_err(|_| {
                                    defect(
                                        OP_ALONG,
                                        "the section's offsets were checked to give positive setbacks at this wedge",
                                    )
                                })?;
                                Some((c, along_first))
                            }
                            chamfer_section::Section::NoChamfer(_) if conic => {
                                // a two-distance round's conic stands on the same section: with
                                // no chamfer of these sizes there, the straight section's would
                                // be another round, built without a word (3 on a bored ball and
                                // 0.1 down its bore came out 3% off, its conic out of the ball).
                                // Refused.
                                return Err(size_invalid(id));
                            }
                            chamfer_section::Section::NoChamfer(_) => {
                                let landing = chamfer_section::blocked_by(wedge, bends, size)
                                    .zip(asked.offsets().ok())
                                    .and_then(|(on, r)| {
                                        let foot =
                                            chamfer_section::foot_of_offsets(wedge, bends, r, on)?;
                                        Some((on, foot))
                                    });
                                if let Some((on, along)) = landing {
                                    let uses = if (on == 1) == on_second {
                                        [u0, u1]
                                    } else {
                                        [u1, u0]
                                    };
                                    let bend = value(OP_ALONG, &bends, on)?;
                                    let target: &mut crate::Brep = &mut *self.objects.target;
                                    if let Some(face) =
                                        face_reaches(k, target, uses, middle, bend, along)?
                                    {
                                        return Err(self.larger_than_face(id, face));
                                    }
                                }
                                None
                            }
                        }
                    }
                    _ => None,
                }
            };
            built.push(Some(Prepared {
                straight: chamfer,
                curved,
                stationwise,
            }));
            knife_sizes.push(None);
        }
        // The offsets on curves are taken only by a whole tangent chain, one decision for the
        // chain (`chain_takes_curved`): by every edge on it when each of them has them and they
        // agree (a circle, or one split at a seam), compared in the sizes' frame, the first
        // size's face first, as `alike` compares the sizes for the chain's wedge: an edge's own
        // face order can differ along a chain (a cut face first on one edge and second on the
        // next), and offsets in that order would never agree there. An edge on a chain whose
        // other edges keep straight sections, or other offsets, would meet them at a smooth join
        // with offsets they do not have, and the chamfer would find no room there: then the
        // whole chain keeps its straight sections. They agree within half the body's tolerance,
        // as `planar_anchor_within_tolerance` takes planar offsets to.
        let chain_tol = 0.5 * self.objects.target.tolerance();
        let curved_offsets = |i: usize| -> Option<[f64; 2]> {
            built
                .get(i)
                .copied()
                .flatten()
                .and_then(|p| p.curved)
                .map(|(_, r)| r)
        };
        let mut chamfers = Vec::new();
        let mut on_curves = Vec::new();
        let mut first = Vec::new();
        let mut second = Vec::new();
        for (index, &id) in edges.iter().enumerate() {
            let entry = built
                .get(index)
                .copied()
                .ok_or_else(|| defect(OP_ALONG, ONE_PER_EDGE))?;
            let Some(Prepared {
                straight,
                curved,
                stationwise,
            }) = entry
            else {
                let [r1, r2] = knife_sizes
                    .get(index)
                    .copied()
                    .flatten()
                    .ok_or_else(|| defect(OP_ALONG, "a knife edge's offsets were kept"))?;
                first.push(r1);
                second.push(r2);
                chamfers.push(None);
                on_curves.push(false);
                continue;
            };
            let whole_chain = chain_takes_curved(
                (0..edges.len())
                    .filter(|&other| chains.get(other) == chains.get(index))
                    .map(curved_offsets),
                chain_tol,
            );
            let (chamfer, on_curve) = match curved {
                Some((c, _)) if whole_chain && !stationwise => (c, true),
                _ => (straight, false),
            };
            on_curves.push(on_curve);
            let [r1, r2] = chamfer.offsets().map_err(|_| size_invalid(id))?;
            // A negative offset (an acute wedge with unequal setbacks, #31223) puts the
            // offsets' meeting point past one face; the conic takes it (`tangent_conic`
            // turns that face's normal back inside the wedge). A zero one puts it on a rail,
            // where it gives the section no normal.
            if conic && !(r1.abs() > 0.0 && r2.abs() > 0.0) {
                return Err(SolidError::Unsupported {
                    operation: "two-distance fillet",
                    reason: "these setbacks put the offset intersection on a face",
                });
            }
            first.push(r1);
            second.push(r2);
            chamfers.push(Some(if stationwise {
                chamfer.at_every_station()?
            } else {
                chamfer
            }));
        }
        let offsets: Vec<[f64; 2]> = first.iter().zip(&second).map(|(&a, &b)| [a, b]).collect();
        self.prepare_two_offsets(
            k,
            edges,
            &first,
            &second,
            &[generator],
            &chamfers,
            &on_curves,
        )?;
        self.objects.knife_chamfers.extend(knives);
        Ok(offsets)
    }
}
