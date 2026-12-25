// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The cliff overflow trimmed at its creases on the live session (not upstream): the
//! fork's `SmFilletExecutive::TrimAtCreases` (`source/SMLib/src/SmFilletOverflow.cpp`,
//! tangency-labs/smlib#79 step 6 at 5e8c9c1: 99e57b8, 668fe9f, bacd0bb, 2d4b154, bc8c44d,
//! de5df14, 8832ead; WR-695, unconditional since `fillet_overflow_trim_at_creases` was
//! removed). The geometry steps
//! are in [`crate::blend::fillet_overflow`].
//!
//! | Rust                                | Fork                                 |
//! |-------------------------------------|--------------------------------------|
//! | `FilletSession::trim_at_creases`    | `SmFilletExecutive::TrimAtCreases`   |
//! | `is_tangent_edge` (private)         | `SmFilletSolver::IsTangentEdge` (bacd0bb) |
//! | `FilletSession::has_open_setback`   | `SmFilletExecutive::HasOpenSetBack` (ef57570) |
//! | `open_setback_springs` (private)    | `TrimAtCreases`' open setback corners' spring curves and hole edges (ef57570) |
//!
//! Deviations:
//! - **Bounded sheets before sewing.** Open ends are cut and capped before the first
//!   stitch, so independent sheets never sew their coincident continuations together.
//! - **The sheet leaves the session.** As in the removed `subtract_removal_region`, the
//!   sheet (the intermediate body) is taken out of the session first and edited on its own; the
//!   target is edited in place through the session's notifications, as the fork edits
//!   it, and put back as it was when the trim fails (the fork leaves whatever it reached).
//! - **Sets.** The fork's pointer-keyed `std::set` / `std::map` are `BTreeSet` /
//!   `BTreeMap` keyed by ids, for membership; every loop follows a vector in the bodies'
//!   own orders. The faces taken off are deleted in the order they were reached (the
//!   fork's in address order).
//! - **Fit sizes.** The three refusals step 5 sizes (`NoteFitOnFace` after the tangent
//!   edge and the extension, `NoteFitRadius` from `sm_CornerTakesPerRadius` after the
//!   whole edge; tangency-labs/smlib a3d6d81, 49f393d) note them (WR-696, #2278).
//! - **Section ends (not the fork's).** A round with WR-674's section ends is trimmed here
//!   (WR-706, #2223): each such end is cut by its section's plane and closed by the
//!   section's flat face, and a side of that face that lies along an edge of the body is
//!   sewn to the edge's piece the rail's imprint cuts off, not imprinted.
//! - **Creases along an edge (not the fork's).** (WR-717, #2385; once the flag
//!   `fillet_overflow_crease_along_edge`) A crease that runs along an edge of the face it
//!   crosses, within the trim's tolerance, is that edge: the sheet is split along it, and
//!   the edge stands as its imprint, so the material taken off stops there and the sheet
//!   is sewn to it. The fork drops such a crease as not inside the face, leaves the
//!   sheet's piece past the face, and refuses at the sewing (a disc 2 high rounded 2.001:
//!   the crease runs 2.5e-7 inside the bottom edge).
//! - **A strip below resolution (not the fork's, #2404).** A body edge that runs along the
//!   kept sheet, just off it, leaves a strip whose sides the trim's tolerances cannot tell
//!   apart: refused (`NoRoomReason::StripBelowResolution`), not left to fail at the sewing or
//!   to fall in two.
//! - **Open setbacks and each round's side (the fork's ef57570, ce748fa; smlib#125).** An
//!   open G1 setback corner's spring curves are imprinted with the sheet's boundary and its
//!   hole's `3 n` edges stay free; a concave round's sheet lies in the void it fills.
//! - **The Roll-over's certified creases (not the fork's, #10876).** In the blend corner's
//!   Roll-over second pass (`FilletSession::set_roll_over_pass`), a crease of an exact torus
//!   with a cliff face parallel to its axis (a plane, or a cylinder touching the convex
//!   round) is the certified graph over the face's profile
//!   ([`crate::blend::blend_corner::rollover::geometry::torus_creases`]), within the body's
//!   tolerance of the torus, not the general intersection.
//! - **Split imprint edges (not the fork's, #12342).** The fork takes the imprint as the
//!   edges `MergeCurvesOnSurface` names; a later imprint that splits one of them keeps only
//!   one piece named. Here every piece of a face's edges along one of its imprint curves is
//!   the imprint, whichever way the edge runs.
//! - **A bore only just past a rail (not the fork's, #32233).** Where a hole square to a
//!   round reaches so little past its rail that the round is still within the trim's
//!   tolerance of the hole's end plane, the crease is the closed form
//!   ([`crate::blend::fillet_overflow::shallow_bore_creases`]): the general intersection
//!   follows only part of it, and the sheet was not cut at the hole's wall. The piece of the
//!   sheet inside the hole is told by its edges, not by a probe, which lies nearer the
//!   hole's rim than the classification tells apart.
//! - **A shallow crossing ends on the meet.** A crease that meets a boundary edge at a
//!   shallow angle is classified short of that meet, by more than the trim's tolerance,
//!   and the two edges there do not sew. Each curve lies in a tube of that tolerance, so
//!   the meet can sit `2 tol / sin(theta)` past the classified end. The end moves onto
//!   the crossing the edge's curve makes with the face.
pub use ::solidcore_blend2::blend::fillet_executive::session::trim_at_creases::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use super::cliff_overflow::SOLVER_EDGE;
use super::{invalid, FilletBody, FilletExecutive, FilletObject, FilletSession, SessionObjects};
use crate::blend::fillet_cliff_overflow::{
    continued_surface, cut_fillet_at_open_end, section_edge, section_end, section_end_face,
    Refusal, SectionEnd,
};
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_executive::p3::NoRoomReason;
use crate::blend::fillet_geom::p1::{
    FilletEdgeType, FilletErrorType, FilletGeomId, FilletSurfaceStorage,
};
use crate::blend::fillet_overflow::{
    continued_cone_covering, creases, creases_with_surface, edge_curve, edge_on_continued_wall,
    edge_on_surface, extend, in_material, make_extension_face, plane_of, shallow_bore_creases,
    ContinuedWall, ExtendOutcome, Extension, Rail,
};
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::blend::{BlendFailure, CliffInput, CreaseTrimStop, CrossingInput, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ids;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve::{BSplineCurve, ControlPointForm};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::iges::clamp_curve;
use crate::nurbs::knots::Side;
use crate::nurbs::nurbs_crv::is_clamped;
use crate::query::brep::BrepIdentity;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::NetScope;
use crate::surface::recognise::analytic_of;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p3::{self, delete_face, with_kernel_callbacks, DeleteFaceOptions};
use crate::topology::brep::trim_extend::is_straight;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::NotifyEnv;
use crate::topology::topology_traverser::Marks;
use crate::topology::{edge, edgeuse::p1 as eu1, face, vertex, Brep, BrepId, EdgeId, FaceId};

impl SessionObjects<'_> {
    /// Whether the intermediate sheet has an open G1 setback hole.
    fn has_open_setback(&self, executive: &FilletExecutive<FilletObject>) -> bool {
        executive.corners.iter().any(|c| {
            matches!(c, FilletObject::Corner(id)
                if self.corners.get(id.0 as usize).is_some_and(FilletCorner::is_setback_open))
        })
    }

    /// Bound every open-ended sheet before sewing: sheets on the same continuation
    /// may overlap away from their own end planes, where they must never share topology.
    /// The retained faces remain the owning faces of their fillet geometries.
    #[allow(clippy::too_many_lines)] // the existing end cuts and section caps form one stage
    pub(super) fn bound_open_fillet_ends(
        &mut self,
        k: &mut Kernel,
        executive: &mut FilletExecutive<FilletObject>,
    ) -> Result<()> {
        if !executive.cliff_overflow
            && !executive.open_ends.iter().any(|end| end.section)
            && !self.has_open_setback(executive)
        {
            return Ok(());
        }
        let solvers = executive.solvers.clone();
        for &solver in &solvers {
            if !self.holds_its_law(k, solver)? {
                executive.note_trim_refusal(refusal(
                    FilletErrorType::NoRoom,
                    Some(NoRoomReason::CliffLawNotHeld),
                    "Fillet Error: a variable round traced on its faces' continuations does not hold its radius law",
                ));
                return Err(no_room(NoRoomReason::CliffLawNotHeld));
            }
        }

        let mut faces_of = BTreeMap::new();
        let mut approx = Vec::new();
        for &solver in &solvers {
            let FilletObject::Solver(id) = solver else {
                return Err(invalid("object is not a solver"));
            };
            approx.push(self.solver(id)?.base().approx_tol_3d);
            faces_of.insert(solver, self.fillet_faces(solver)?);
        }
        let open_ends = executive.open_ends.clone();
        let body = self.intermediate_identity(EntityRef::Brep(BrepId::from_index(0)))?;
        let mut sheet = self.intermediate.take().ok_or_else(|| {
            defect(
                "the session has no fillet body when its open ends are bounded: the \
                     executive bounds the open ends of the fillet body it has just made",
            )
        })?;
        let bounded = (|| {
            // the ends the corners left uncut, cut off by their end faces' surfaces continued
            // (an end's event: the end face cuts the blend whatever lies past it, a lip over a
            // wall's top)
            let mut note = None;
            let mut section_ends: Vec<(SectionEnd, bool)> = Vec::new();
            // each section end's solver, whose round it ends (#2314)
            let mut section_solvers: Vec<FilletObject> = Vec::new();
            for end in &open_ends {
                let FilletObject::Solver(id) = end.solver else {
                    return Err(invalid("open end solver is not a solver"));
                };
                let (
                    FilletObject::Topology(FilletBody::Target, EntityRef::Vertex(v)),
                    FilletObject::Topology(FilletBody::Target, EntityRef::Face(end_face)),
                ) = (end.vertex, end.end_face)
                else {
                    return Err(invalid("open end is not target topology"));
                };
                let base = self.solver(id)?.base();
                let solver_tol = base.approx_tol_3d;
                let ang_tol = base.this_ang_tol_rad();
                let tangency_tol = base.tangency_tolerance();
                let eu = base.edgeuse(0)?.ok_or_else(|| null_defect(SOLVER_EDGE))?;
                let fil_edge =
                    eu1::edge(&*self.target, eu)?.ok_or_else(|| null_defect(SOLVER_EDGE))?;
                let edge_mid = edge::curve(&*self.target, fil_edge)?
                    .ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?
                    .evaluate_point(k, edge::interval(&*self.target, fil_edge)?.evaluate(0.5))?;
                let mut cut_vertex_point = vertex::point(&*self.target, v)?;
                // whether a non-planar end face's surface is continued past the fillet
                let mut continued = false;
                let end_surface = if end.section {
                    // WR-706: a section end (WR-674) is cut by the section through the vertex,
                    // normal to the filleted edge
                    let section = section_end(k, &*self.target, fil_edge, v)?.ok_or_else(|| {
                        SolidError::blend(
                            OP,
                            BlendFailure::CreaseTrimNotBuilt(
                                CreaseTrimStop::NoSectionThroughEndVertex,
                            ),
                        )
                    })?;
                    section_ends.push((section, true));
                    section_solvers.push(end.solver);
                    Surface::from(Plane::from_normal(cut_vertex_point, section.normal))
                } else {
                    let sheet_faces: Vec<FaceId> = faces_of
                        .get(&end.solver)
                        .map_or(&[][..], Vec::as_slice)
                        .iter()
                        .filter_map(|&(_, f)| f)
                        .collect();
                    let several = executive.took_concave_overflow_trim && !executive.roll_over_pass;
                    let fit_tol = smos_min(solver_tol, self.target.tolerance()) * SECTION_FIT;
                    let on_tol = 10.0 * approx.iter().fold(0.0, |tol, &a| smos_max(tol, a));
                    // an end this cannot tell, or cannot cap, is cut by its end face as before
                    let narrow_cap = match narrow_end_cap_section(
                        k,
                        &mut *self.target,
                        fil_edge,
                        v,
                        end_face,
                        &sheet,
                        &sheet_faces,
                        solver_tol,
                        ang_tol,
                        tangency_tol,
                    ) {
                        Err(e) if e.is_cancelled() => return Err(e),
                        Ok(Some(cap))
                            if cap_section_closes(
                                k,
                                &sheet,
                                faces_of.get(&end.solver).map_or(&[][..], Vec::as_slice),
                                &cap,
                                several,
                                edge_mid,
                                solver_tol,
                                fit_tol,
                                on_tol,
                            )? =>
                        {
                            Some(cap)
                        }
                        _ => None,
                    };
                    if let Some(cap) = narrow_cap {
                        section_ends.push((cap, false));
                        section_solvers.push(end.solver);
                        cut_vertex_point = cap.at;
                        Surface::from(Plane::from_normal(cap.at, cap.normal))
                    } else {
                        let target = &*self.target;
                        let surface = face::p2::surface(target, end_face)?
                            .ok_or_else(|| input_missing(OverflowInput::FaceSurface))?;
                        if plane_of(k, surface)?.is_some()
                            || !OffsetSurface::continues_as_itself(surface)
                        {
                            surface.clone_for_evaluation()?
                        } else {
                            // not the fork's: an end face that is not planar but continues as
                            // itself (a cylinder, cone, sphere or torus) cuts the fillet by its
                            // surface continued past the fillet's corners
                            let mut corners = Vec::new();
                            for &f in &sheet_faces {
                                for v in face::p4::vertices(&sheet, f, None, false, None)? {
                                    corners.push(vertex::point(&sheet, v)?);
                                }
                            }
                            let surface =
                                continued_surface(k, target, end_face, &corners, solver_tol)?;
                            continued = surface.exact;
                            surface.surface
                        }
                    }
                };
                let entry = faces_of.get_mut(&end.solver).ok_or_else(|| {
                    null_defect(
                        "an open end's solver has no fillet faces: each open end is noted \
                             for a solver of the executive, and every solver's faces are read \
                             before the ends are bounded",
                    )
                })?;
                let mut faces: Vec<Option<FaceId>> = entry.iter().map(|&(_, f)| f).collect();
                let cut = cut_fillet_at_open_end(
                    k,
                    &mut sheet,
                    &mut faces,
                    &end_surface,
                    continued,
                    // (#24779) several pieces only for the concave overflow trim's chamfers
                    executive.took_concave_overflow_trim && !executive.roll_over_pass,
                    cut_vertex_point,
                    edge_mid,
                    solver_tol,
                    smos_min(solver_tol, self.target.tolerance()) * SECTION_FIT,
                    &mut note,
                );
                for (slot, f) in entry.iter_mut().zip(faces) {
                    if slot.1 != f {
                        self.pseudo.geom_mut(slot.0)?.fillet_surface =
                            f.map(|face| FilletSurfaceStorage::ManagedFace { body, face });
                        slot.1 = f;
                    }
                }
                // not the fork's (#2401, WR-696): an open end the end face does not cut is an
                // overflow's, absent below the size at which the end's blend stays on its
                // faces: that size (open)
                if note.is_some() && cut.is_err() {
                    executive.note_fit_on_its_faces(k, self, end.solver)?;
                }
                if let Some(refused) = note.take() {
                    executive.note_trim_refusal(refused);
                }
                cut?;
            }

            // WR-706: each section end closed by its flat face, from the round's section to the
            // vertex (WR-674's, as the subtraction closes it)
            if !section_ends.is_empty() {
                let mut tol = 0.0;
                for &a in &approx {
                    tol = smos_max(tol, a);
                }
                for ((end, is_tangent_section), solver) in section_ends.iter().zip(&section_solvers)
                {
                    // the end's own round's faces, as the cut left them
                    let faces: Vec<FaceId> = faces_of
                        .get(solver)
                        .map_or(&[][..], Vec::as_slice)
                        .iter()
                        .filter_map(|&(_, f)| f)
                        .collect();
                    let Some(section) = section_edge(k, &sheet, end, &faces, 10.0 * tol)? else {
                        let (reason, comment) = if *is_tangent_section {
                            (
                                NoRoomReason::TangentContinuationEndUnsupported,
                                "Fillet Error: a round ending where its edge runs on tangentially has no single section there",
                            )
                        } else {
                            (
                                NoRoomReason::CliffEndNotCut,
                                "Fillet Error: the narrow end's section plane does not cut a single section edge",
                            )
                        };
                        executive.note_trim_refusal(refusal(
                            FilletErrorType::NoRoom,
                            Some(reason),
                            comment,
                        ));
                        return Err(no_room(reason));
                    };
                    section_end_face(k, &mut sheet, end, section, 10.0 * tol)?;
                }
            }

            Ok(())
        })();
        // Standalone cuts return geometry under the body's naming scheme. The live
        // session stitches and shrinks under its issued identities, including the
        // retained faces recorded by ManagedFace above. Restore those identities on
        // failure too, preserving the boundary construction's original error.
        let rebound = (|| {
            let serial = sheet
                .notify_serial()
                .ok_or_else(|| invalid("intermediate body has no kernel identity"))?;
            let naming = sheet.naming();
            p3::rebind_geometry_owners(
                &mut sheet,
                |e| crate::topology::scheme_owner_identity(naming, e),
                |e| p3::topology_ref(serial, e),
            )
        })();
        self.intermediate = Some(sheet);
        bounded.and(rebound)
    }
}

impl FilletSession<'_> {
    /// `SmFilletExecutive::HasOpenSetBack` (the fork's ef57570): whether a corner is an
    /// open G1 setback (its hole made by the trim's imprint, no patches).
    pub(super) fn has_open_setback(&self) -> bool {
        self.objects.has_open_setback(&self.executive)
    }

    /// The open G1 setback corners' spring curves (`SM_FE_PRECOMPUTED` edges with a
    /// curve), each with the face it lies on, and the edges their holes leave free: `3 n`
    /// for each (its `n` sections and `2 n` spring halves).
    fn open_setback_springs(&self) -> Result<(Vec<(FaceId, Curve)>, u32)> {
        let mut springs = Vec::new();
        let mut free = 0_u32;
        for c in &self.executive.corners {
            let FilletObject::Corner(id) = *c else {
                continue;
            };
            let Some(corner) = self
                .objects
                .corners
                .get(id.0 as usize)
                .filter(|corner| corner.is_setback_open())
            else {
                continue;
            };
            for &e in &corner.edges {
                let fe = self.objects.pseudo.fillet_edge(e)?;
                let Some(face) = fe.original_face() else {
                    continue;
                };
                if fe.fillet_edge_type() != FilletEdgeType::Precomputed {
                    continue;
                }
                if let Some(curve) = edge::curve(self.objects.pseudo.brep(), e)? {
                    springs.push((face, curve.clone()));
                }
            }
            if let Some(all) = corner.all_eus.as_ref() {
                let n = u32::try_from(all.len()).map_err(|_| invalid("corner too large"))?;
                free = free.saturating_add(n.saturating_mul(3));
            }
        }
        Ok((springs, free))
    }

    /// The fork's fit for a blend whose corners take the whole of its edge (a3d6d81): for a
    /// constant ball, the edge's length over what its corners take per unit radius at both
    /// ends (`sm_CornerTakesPerRadius`, over the solvers of the same radius), less the fit
    /// margin, noted where some corner takes any. Returns the refusal's reason: corners that
    /// take the edge, or, where no corner takes any of it, an overflow that keeps nothing.
    fn note_fit_of_corners_taking_the_edge(
        &mut self,
        k: &mut Kernel,
        solver: FilletObject,
        solvers: &[FilletObject],
    ) -> Result<NoRoomReason> {
        let FilletObject::Solver(id) = solver else {
            return Err(invalid("object is not a solver"));
        };
        let current = self.objects.solver(id)?;
        let Some(eu) = current.base().edgeuse(0)? else {
            return Ok(NoRoomReason::CornersTakeWholeEdge);
        };
        let Some(e) = eu1::edge(self.objects.target, eu)? else {
            return Ok(NoRoomReason::CornersTakeWholeEdge);
        };
        let (rolls, on_edge) = super::ball_regular::rolls_a_ball(current);
        if !rolls || on_edge {
            return Ok(NoRoomReason::CornersTakeWholeEdge);
        }
        let offset = |o: &super::SolverObject| -> Result<f64> {
            Ok(o.base()
                .surface(0)?
                .ok_or_else(|| null_defect(SOLVER_OFFSET))?
                .surface
                .offset_distance())
        };
        let own = offset(current)?;
        let mut blended = BTreeSet::new();
        for &other in solvers {
            let FilletObject::Solver(oid) = other else {
                return Err(invalid("object is not a solver"));
            };
            let o = self.objects.solver(oid)?;
            let (r, law) = super::ball_regular::rolls_a_ball(o);
            if r && !law && (offset(o)? - own).abs() <= crate::math::EFF_ZERO * (1.0 + own.abs()) {
                if let Some(oeu) = o.base().edgeuse(0)? {
                    if let Some(oe) = eu1::edge(self.objects.target, oeu)? {
                        blended.insert(oe);
                    }
                }
            }
        }
        let target: &Brep = self.objects.target;
        let v0 = edge::vertex(target, e)?;
        let v1 = edge::other_vertex(target, e, v0)?;
        let mut per = [0.0_f64; 2];
        for (slot, v) in per.iter_mut().zip([v0, v1]) {
            if let Some(v) = v {
                *slot = super::fit_size::corner_takes_per_radius(k, target, v, e, &blended)?;
            }
        }
        let curve = edge::evaluation_curve(target, e)?
            .ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
        let length = curve.length(k, &edge::interval(target, e)?, crate::math::EFF_ZERO)?;
        if per[0] + per[1] > 0.0 {
            let margin = 1000.0 * edge::tolerance(target, e)?;
            let fit = smos_max(0.0, length / (per[0] + per[1]) - margin);
            self.executive.note_fit_radius(
                fit,
                Some(FilletObject::Topology(
                    FilletBody::Target,
                    EntityRef::Edge(e),
                )),
                crate::blend::fillet_executive::FitKind::Radius,
            );
            Ok(NoRoomReason::CornersTakeWholeEdge)
        } else {
            // not the fork's (#15250): a knife edge's equal chamfer between a plane and a
            // cylinder tangent to it keeps nothing past the distance its chord's sweep takes
            // the whole body at, computed from the geometry; open, so less the fit margin.
            // The radius that fits is its distance (`FilletSession::chamfer_fit`). Named
            // only below the size asked: a chamfer that keeps nothing short of that limit
            // fails for another cause, and keeps the overflow's own bound.
            let margin = 1000.0 * edge::tolerance(target, e)?;
            let knife = if self.objects.knife_chamfers.contains(&e) {
                super::fit_size::knife_chamfer_keeps_nothing(k, target, e)?
                    .map(|limit| smos_max(0.0, limit - margin))
                    .filter(|&fit| fit < own.abs())
            } else {
                None
            };
            if let Some(fit) = knife {
                self.executive.note_fit_radius(
                    fit,
                    Some(FilletObject::Topology(
                        FilletBody::Target,
                        EntityRef::Edge(e),
                    )),
                    crate::blend::fillet_executive::FitKind::Radius,
                );
            } else {
                // not the fork's (#2401): no corner takes any of the edge (its ends are open
                // ends the round runs out to), so the trim took it all: the overflow's own
                // bound, where its rails stay on their faces
                self.executive
                    .note_fit_on_its_faces(k, &mut self.objects, solver)?;
            }
            Ok(NoRoomReason::OverflowKeepsNothing)
        }
    }

    /// Not the fork's (#2404): whether an edge of the target other than the blended ones runs
    /// along the sheet just off it, on the side the sheet keeps: at its quarter points off
    /// the sheet by more than the body's tolerance (on the sheet, it is a crease) and less
    /// than the trim's `tol` and the body's together, a sheet vertex's and a body vertex's
    /// tolerances, across which the strip's two sides are one. An edge on the side of the
    /// blended edges goes with the material they take off (a crease that stands for it,
    /// WR-717), and leaves no strip.
    fn strip_below_resolution(
        &self,
        k: &Kernel,
        sheet: &Brep,
        blended: &[EdgeId],
        tol: f64,
    ) -> Result<bool> {
        let target = &*self.objects.target;
        let body_tol = target.tolerance();
        // answered to the trim's tolerance: a reopened round's net holds it (#2510)
        let _scope = NetScope::within(k, tol);
        let sheet_faces = crate::topology::brep::p1::faces(sheet, None)?;
        let mut taken = Vec::new();
        for &e in blended {
            let curve = edge_curve(k, target, e)?;
            taken.push(curve.evaluate_point(k, curve.natural_interval().evaluate(0.5))?);
        }
        // the signed drop of `p` on face `s`: its gap, and its side of the surface
        let drop_on_face = |s: FaceId, p: Point3| -> Result<Option<(f64, f64)>> {
            let surface = face::p2::surface(sheet, s)?
                .ok_or_else(|| input_missing(OverflowInput::FaceSurface))?;
            let domain = face::p2::uv_domain(sheet, s)?;
            let dropped =
                surface.drop_point::<NoObject>(k, p, &domain, &DropPointOptions::default())?;
            if !dropped.success {
                return Ok(None);
            }
            let normal = surface.evaluate_normal(k, dropped.result_uv, Side::Left, Side::Left)?;
            let foot = surface.evaluate_point(k, dropped.result_uv)?;
            Ok(Some((dropped.gap, (p - foot).dot(normal))))
        };
        for e in crate::topology::brep::p1::edges(target, None)? {
            if blended.contains(&e) {
                continue;
            }
            let Some(curve) = edge::curve(target, e)? else {
                continue;
            };
            let ivl = edge::interval(target, e)?;
            let mut along = true;
            for quarter in [0.25, 0.5, 0.75] {
                let p = curve.evaluate_point(k, ivl.evaluate(quarter))?;
                let mut nearest: Option<(FaceId, f64, f64)> = None;
                for &s in &sheet_faces {
                    if let Some((gap, side)) = drop_on_face(s, p)? {
                        if nearest.is_none_or(|(_, best, _)| gap < best) {
                            nearest = Some((s, gap, side));
                        }
                    }
                }
                let Some((s, gap, side)) = nearest else {
                    along = false;
                    break;
                };
                if gap <= body_tol || gap >= tol + body_tol {
                    along = false;
                    break;
                }
                let mut toward = None;
                let mut closest = f64::INFINITY;
                for &m in &taken {
                    let d = m.distance(p);
                    if d < closest {
                        closest = d;
                        toward = Some(m);
                    }
                }
                let Some(m) = toward else {
                    along = false;
                    break;
                };
                let kept = drop_on_face(s, m)?.is_some_and(|(_, other)| other * side < 0.0);
                if !kept {
                    along = false;
                    break;
                }
            }
            if along {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// The fit of [`Self::strip_below_resolution`]'s refusal: the least constant ball of the
    /// blends, less the fit margin of a blended edge (a thousand of its tolerances). None
    /// where no constant ball rolls.
    fn note_fit_of_the_strip(
        &mut self,
        solvers: &[FilletObject],
        blended: &[EdgeId],
    ) -> Result<()> {
        let mut size = f64::INFINITY;
        for &solver in solvers {
            let FilletObject::Solver(id) = solver else {
                return Err(invalid("object is not a solver"));
            };
            let object = self.objects.solver(id)?;
            let (rolls, on_law) = super::ball_regular::rolls_a_ball(object);
            if rolls && !on_law {
                let surface = object
                    .base()
                    .surface(0)?
                    .ok_or_else(|| null_defect(SOLVER_OFFSET))?;
                size = smos_min(size, surface.surface.offset_distance().abs());
            }
        }
        let Some(&e) = blended.first() else {
            return Ok(());
        };
        if size.is_finite() {
            let margin = 1000.0 * edge::tolerance(self.objects.target, e)?;
            self.executive.note_fit_radius(
                smos_max(0.0, size - margin),
                Some(FilletObject::Topology(
                    FilletBody::Target,
                    EntityRef::Edge(e),
                )),
                crate::blend::fillet_executive::FitKind::Radius,
            );
        }
        Ok(())
    }

    /// Runs `edit` on the target through the session's notifications (its records and
    /// attribute store, under the target's identities), with the identity its queries
    /// resolve the target's records by, as the session's own stitch of the target does.
    fn with_target_env<R>(
        &mut self,
        k: &mut Kernel,
        edit: impl FnOnce(&mut Kernel, &mut Brep, &mut NotifyEnv<'_>, BrepIdentity<'_>) -> Result<R>,
    ) -> Result<R> {
        with_target_env_of(&mut self.objects, k, edit)
    }

    /// WR-706: whether the lamina edge `e` of `sheet` is a side of a section's flat face
    /// (`section_ends`) that runs from the end's vertex along an edge of the target at that
    /// vertex (its samples on the section's plane and its middle on the edge, within ten
    /// times `tol`): its two end points if so.
    fn seam_side(
        &self,
        k: &Kernel,
        sheet: &Brep,
        e: EdgeId,
        section_ends: &[SectionEnd],
        tol: f64,
    ) -> Result<Option<(Point3, Point3)>> {
        let on_tol = 10.0 * tol;
        let (sv, ev) = (
            edge::start_vertex(sheet, e)?
                .ok_or_else(|| input_missing(OverflowInput::EdgeStartVertex))?,
            edge::end_vertex(sheet, e)?
                .ok_or_else(|| input_missing(OverflowInput::EdgeEndVertex))?,
        );
        let (a, b) = (vertex::point(sheet, sv)?, vertex::point(sheet, ev)?);
        let curve = edge_curve(k, sheet, e)?;
        let ivl = curve.natural_interval();
        let mid = curve.evaluate_point(k, ivl.evaluate(0.5))?;
        let target = &*self.objects.target;
        for end in section_ends {
            if a.distance(end.at) > on_tol && b.distance(end.at) > on_tol {
                continue;
            }
            let on_plane = |p: Point3| (p - end.at).dot(end.normal).abs() <= on_tol;
            if !(on_plane(a) && on_plane(b) && on_plane(mid)) {
                continue;
            }
            for te in crate::topology::brep::p1::edges(target, None)? {
                if edge::start_vertex(target, te)? != Some(end.vertex)
                    && edge::end_vertex(target, te)? != Some(end.vertex)
                {
                    continue;
                }
                let t_curve = edge::curve(target, te)?
                    .ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
                if let Some((_, dist)) = drop_on(k, t_curve, &edge::interval(target, te)?, mid)? {
                    if dist <= on_tol {
                        return Ok(Some((a, b)));
                    }
                }
            }
        }
        Ok(None)
    }

    /// The fork's `SmFilletExecutive::TrimAtCreases` (WR-695): in a cliff overflow, trim
    /// the blends along their creases with the faces beyond the cliffs and sew them into
    /// the target: the blends built on their faces' continuations, the sharp edges moved
    /// to where they meet the body.
    ///
    /// Each variable round on planes holds its law and each open end is already bounded
    /// by its end plane before sewing ([`SessionObjects::bound_open_fillet_ends`]).
    /// Each sheet face is sectioned by every
    /// face of the target near it whose surface holds none of its boundary ([`creases`]); a
    /// crease is kept where it lies inside the face it is on and the sheet face
    /// ([`crate::blend::fillet_overflow::pieces_in_face`]), and the sheet face is split along all of them at once; a
    /// piece whose inner point lies inside the target is kept, the others go. A support
    /// face whose kept rail runs past its boundary into the material is carried on along
    /// its plane ([`extend`]). The kept pieces' lamina edges are imprinted on the target
    /// faces they lie on; the target faces reached from the blended edges without crossing
    /// an imprinted edge (or a piece of an edge an extension runs along) are deleted; the
    /// sheet is merged in, the extensions made, all stitched, the sewn edges held to the
    /// sheet's accuracy, the body oriented, and the edges between sewn faces on one surface
    /// removed.
    ///
    /// Refused (`NoRoom`): a law not held; a crease on a face that runs on tangentially
    /// from a face the sheet rolls on; a blend that keeps no face of its edge; a rail into
    /// the material that [`extend`] does not build. `BadMerge`: a piece on the body's
    /// boundary, nothing or everything taken off, a sheet that does not sew into a
    /// manifold solid. Each refusal is noted in the error info.
    ///
    /// # Errors
    /// The refusals as `SM_ERR`: a blend too large as [`BlendFailure::NoRoom`] with the
    /// reason noted, any other as a [`BlendFailure::CreaseTrimNotBuilt`] naming why
    /// ([`CreaseTrimStop`]); a face or edge read without its geometry,
    /// [`BlendFailure::OverflowInputMissing`]; those of the steps.
    #[allow(clippy::too_many_lines)] // one fork routine
    pub(super) fn trim_at_creases(&mut self, k: &mut Kernel) -> Result<()> {
        crate::profile::profile_scope!(k, "blend::session::trim_at_creases");
        if self.objects.intermediate.is_none() {
            return Err(null_defect(INTERMEDIATE));
        }
        let solvers = self.executive.solvers.clone();
        // What the trim reads of the solvers, before the sheet leaves the session.
        let mut faces_of: BTreeMap<FilletObject, Vec<(FilletGeomId, Option<FaceId>)>> =
            BTreeMap::new();
        let mut approx = Vec::new();
        let mut tangency = Vec::new();
        let mut face_tangency = 0.0;
        let mut blended_edges: Vec<EdgeId> = Vec::new();
        for &solver in &solvers {
            let FilletObject::Solver(id) = solver else {
                return Err(invalid("object is not a solver"));
            };
            let active_solver = self.objects.solver(id)?;
            let base = active_solver.base();
            approx.push(base.approx_tol_3d);
            let budget = if let Some(offsets) = active_solver.constant_offsets()? {
                base.constant_offset_rollover_tolerance(k, self.objects.target, offsets)
            } else {
                base.tangency_tolerance()
            };
            tangency.push(budget);
            face_tangency = smos_max(face_tangency, base.tangency_tolerance());
            let eu = base.edgeuse(0)?.ok_or_else(|| null_defect(SOLVER_EDGE))?;
            blended_edges
                .push(eu1::edge(self.objects.target, eu)?.ok_or_else(|| null_defect(SOLVER_EDGE))?);
            faces_of.insert(solver, self.objects.fillet_faces(solver)?);
        }

        let sheet = self
            .objects
            .intermediate
            .take()
            .ok_or_else(|| null_defect(INTERMEDIATE))?;

        // These ends were already built and capped before sewing. Losing their solver
        // topology or section here is a stage defect, not a geometric refusal.
        let mut section_ends = Vec::new();
        for end in self.executive.open_ends.iter().filter(|end| end.section) {
            let FilletObject::Solver(id) = end.solver else {
                return Err(invalid("open end solver is not a solver"));
            };
            let FilletObject::Topology(FilletBody::Target, EntityRef::Vertex(v)) = end.vertex
            else {
                return Err(invalid("open end is not a target vertex"));
            };
            let eu = self
                .objects
                .solver(id)?
                .base()
                .edgeuse(0)?
                .ok_or_else(|| defect(SECTION_END_SOLVER))?;
            let edge =
                eu1::edge(self.objects.target, eu)?.ok_or_else(|| defect(SECTION_END_SOLVER))?;
            section_ends.push(
                section_end(k, self.objects.target, edge, v)?.ok_or_else(|| {
                    defect(
                        "a section end has no section through its vertex: the bound of the open \
                     ends found that section on the same edge and vertex of the unchanged \
                     target before sewing",
                    )
                })?,
            );
        }
        let mut note = None;
        let mut site = None;

        // the target is trimmed in place; a failed trim puts it back as it was, from a
        // snapshot that keeps its geometry's owners (#2715: a clone's surfaces have none)
        let kept = self.objects.target.snapshot()?;
        let trimmed = self.trim_sheet_into(
            k,
            sheet,
            &solvers,
            &faces_of,
            &blended_edges,
            &approx,
            &tangency,
            face_tangency,
            &section_ends,
            &mut note,
            &mut site,
        );
        if let Some(refused) = note.take() {
            self.note_refusal(refused);
            if let Some((edge, at)) = site {
                self.executive.error.edge = Some(FilletObject::Topology(
                    FilletBody::Target,
                    EntityRef::Edge(edge),
                ));
                self.executive.error.location = Some(at);
            }
        }
        if trimmed.is_err() {
            self.objects.target.restore(kept);
        }
        trimmed
    }

    /// The two creases that touch at the seam of a closed strip end on different
    /// parameter sides. Cut it at an interior section first so the following
    /// face splits retain both arcs of the closed contact rail at the seam.
    fn divide_closed_cliff_strips(
        &mut self,
        k: &mut Kernel,
        sheet: &mut Brep,
        solvers: &[FilletObject],
        round_of: &mut BTreeMap<FaceId, usize>,
        tol: f64,
    ) -> Result<()> {
        if self.executive.continued_cliffs.is_empty() {
            return Ok(());
        }
        for (face, index) in round_of.clone() {
            let Some(solver) = solvers.get(index) else {
                continue;
            };
            if !self.executive.continued_cliffs.contains_key(solver) {
                continue;
            }
            let domain = face::p2::uv_domain(sheet, face)?;
            let surface = face::p2::surface(sheet, face)?.ok_or_else(|| {
                SolidError::blend(
                    OP,
                    BlendFailure::CliffInputMissing {
                        face,
                        input: CliffInput::Surface,
                    },
                )
            })?;
            if !surface.is_periodic(k, &domain, SurfParamType::U)? {
                continue;
            }
            let section = surface
                .create_iso_parametric_curve(
                    k,
                    SurfParamType::U,
                    domain.evaluate(0.5, 0.5).x,
                    tol,
                    Some(&domain),
                    false,
                )?
                .curve;
            let (extra, _) = with_kernel_callbacks(k, sheet, |k, b, env| {
                merge_curves(k, b, env, face, tol, vec![section], None)
            })?;
            if extra.is_empty() {
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::ClosedCliffWouldNotSplit { face },
                ));
            }
            self.copy_divided_blend_face_mark(sheet, face, &extra)?;
            round_of.extend(extra.into_iter().map(|part| (part, index)));
        }
        Ok(())
    }

    /// The fork's `TrimAtCreases` from its tolerances on: `sheet` (the open ends cut)
    /// trimmed and sewn into the target. A refusal is written to `note`.
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one fork routine
    fn trim_sheet_into(
        &mut self,
        k: &mut Kernel,
        mut sheet: Brep,
        solvers: &[FilletObject],
        faces_of: &BTreeMap<FilletObject, Vec<(FilletGeomId, Option<FaceId>)>>,
        blended_edges: &[EdgeId],
        approx: &[f64],
        tangency: &[f64],
        face_tangency: f64,
        section_ends: &[SectionEnd],
        note: &mut Option<Refusal>,
        site: &mut Option<(EdgeId, Point3)>,
    ) -> Result<()> {
        // a refusal for a blend too large, noted with its reason and failing with it
        let refuse_no_room =
            |note: &mut Option<Refusal>, reason: NoRoomReason, comment| -> Result<()> {
                *note = Some(refusal(FilletErrorType::NoRoom, Some(reason), comment));
                Err(no_room(reason))
            };
        // a refusal with no reason a size decides, noted under `code` and failing with `stop`
        let refuse = |note: &mut Option<Refusal>,
                      code: FilletErrorType,
                      stop: CreaseTrimStop,
                      comment|
         -> Result<()> {
            *note = Some(refusal(code, None, comment));
            Err(SolidError::blend(
                OP,
                BlendFailure::CreaseTrimNotBuilt(stop),
            ))
        };
        let mut tol = sheet.tolerance();
        for &a in approx {
            tol = smos_max(tol, a);
        }
        let on_tol = 10.0 * tol;

        // Not the fork's (#2404): the strip a blend leaves on an edge of the body, thinner than
        // the part resolves, has no topology to build
        if self.strip_below_resolution(k, &sheet, blended_edges, tol)? {
            self.note_fit_of_the_strip(solvers, blended_edges)?;
            return refuse_no_room(note, NoRoomReason::StripBelowResolution, "Fillet Error: a blend past its faces would leave a strip of the body along an edge thinner than the part resolves: a smaller blend keeps it");
        }
        // the blended edges' curves, to find their pieces after the imprint
        let mut blended_curves = Vec::new();
        for &e in blended_edges {
            blended_curves.push(edge_curve(k, self.objects.target, e)?);
        }

        let target_faces = crate::topology::brep::p1::faces(self.objects.target, None)?;
        // the faces the blends roll on: those of the blended edges (not the end faces they
        // end on)
        let mut rolled_on: BTreeSet<FaceId> = BTreeSet::new();
        for &e in blended_edges {
            rolled_on.extend(edge::faces(self.objects.target, e, None)?);
        }
        let mut target_boxes = Vec::new();
        for &f in &target_faces {
            target_boxes.push(crate::query::face::p1::calculate_bounding_box(
                k,
                &*self.objects.target,
                f,
                false,
            )?);
        }

        // each blended edge's own fillet faces (not its corners')
        let mut round_of: BTreeMap<FaceId, usize> = BTreeMap::new();
        for (i, solver) in solvers.iter().enumerate() {
            for &(_, f) in faces_of.get(solver).map_or(&[][..], Vec::as_slice) {
                if let Some(f) = f {
                    round_of.insert(f, i);
                }
            }
        }
        self.divide_closed_cliff_strips(k, &mut sheet, solvers, &mut round_of, tol)?;
        let mut kept_rounds: BTreeSet<usize> = BTreeSet::new();
        // #18646: each kept piece of a round's face, with its round
        let mut piece_round: BTreeMap<FaceId, usize> = BTreeMap::new();
        // #33398: for concave overflow trims, a cap or corner face of `sheet` adjacent to a
        // round face with `continued_cliffs` inherits those continued walls so the cap is
        // clipped flush to the same outer wall and its crease chains cleanly with the round's.
        let mut adjacent_cliff_solvers: BTreeMap<FaceId, Vec<usize>> = BTreeMap::new();
        if self.executive.took_concave_overflow_trim && !self.executive.roll_over_pass {
            for s in crate::topology::brep::p1::faces(&sheet, None)? {
                if round_of.contains_key(&s) {
                    continue;
                }
                let mut adj = Vec::new();
                for e in face::p4::edges(&sheet, s, None, false, None)? {
                    for nb in edge::faces(&sheet, e, None)? {
                        if nb == s {
                            continue;
                        }
                        if let Some(&i) = round_of.get(&nb) {
                            if solvers.get(i).is_some_and(|sol| {
                                self.executive.continued_cliffs.contains_key(sol)
                            }) && !adj.contains(&i)
                            {
                                adj.push(i);
                            }
                        }
                    }
                }
                if !adj.is_empty() {
                    adjacent_cliff_solvers.insert(s, adj);
                }
            }
        }
        let mut cap_cliff_walls: BTreeMap<FaceId, Vec<FaceId>> = BTreeMap::new();

        // each round's side of the body (the fork's ce748fa): a
        // convex blend's sheet lies in the material it takes off, a concave blend's (an open
        // setback corner's concave rounds) in the void it fills. A sheet face of no round (a
        // corner's) takes the blends' one side.
        let mut adds = vec![false; solvers.len()];
        let (mut any_adds, mut any_takes) = (false, false);
        for (a, &e) in adds.iter_mut().zip(blended_edges) {
            *a = is_concave_edge(k, self.objects.target, e)?;
            if *a {
                any_adds = true;
            } else {
                any_takes = true;
            }
        }
        let (open_springs, open_free) = self.open_setback_springs()?;

        // 1, 2: each sheet face split along its creases, the pieces outside the body
        // (beyond the cliffs, or past an end) deleted, whether a crease split it or not
        let body_tol = self.objects.target.tolerance();
        // WR-717: the creases that run along an edge of the face they cross
        let mut edge_creases: Vec<Curve> = Vec::new();
        // #17633: each such crease with the face it crosses
        let mut face_creases: Vec<(FaceId, Curve)> = Vec::new();
        let mut continued_walls: BTreeMap<FaceId, BTreeSet<EdgeId>> = BTreeMap::new();
        let mut continued_wall_geoms: BTreeMap<FaceId, ContinuedWall> = BTreeMap::new();
        let mut all_obstacle_walls: BTreeSet<FaceId> = BTreeSet::new();
        // WR-717: the body's edges those creases stand for
        let mut crease_edges: Vec<EdgeId> = Vec::new();
        for s in crate::topology::brep::p1::faces(&sheet, None)? {
            // Each round uses its own section budget; a shared corner must meet all.
            let tangent_budget = if let Some(&i) = round_of.get(&s) {
                tangency.get(i).copied()
            } else {
                tangency.iter().copied().reduce(f64::min)
            }
            .ok_or_else(|| {
                SolidError::blend_crossing_input_missing(OP, CrossingInput::SheetFaceTangencyBudget)
            })?;
            let mut sheet_box =
                crate::query::face::p1::calculate_bounding_box(k, &sheet, s, false)?;
            sheet_box.expand_absolute(on_tol);
            let sheet_edges = face::p4::edges(&sheet, s, None, false, None)?;
            let mut cliffs: BTreeMap<FaceId, Option<ContinuedWall>> = BTreeMap::new();
            let cliff_solvers: Vec<usize> = if let Some(&i) = round_of.get(&s) {
                vec![i]
            } else {
                adjacent_cliff_solvers.get(&s).cloned().unwrap_or_default()
            };
            for i in cliff_solvers {
                let Some(crossings) = solvers
                    .get(i)
                    .and_then(|solver| self.executive.continued_cliffs.get(solver))
                else {
                    continue;
                };
                for &(rim, wall) in crossings {
                    continued_walls.entry(wall).or_default().insert(rim);
                    if let std::collections::btree_map::Entry::Vacant(entry) = cliffs.entry(wall) {
                        // Planar, cylindrical and conical continued walls use their exact analytic
                        // outward distance (`ContinuedWall::of`, #31695); any other curved
                        // wall (#24779, a concave blend's floor consumed up to a round
                        // outline) falls back to `outward_face_side`.
                        let geom = ContinuedWall::of(k, self.objects.target, wall)?;
                        if let Some(geom) = geom {
                            continued_wall_geoms.insert(wall, geom);
                        }
                        entry.insert(geom);
                    }
                }
            }
            let mut pieces: Vec<Curve> = Vec::new();
            // the sheet edges the pieces meet, each at the meet's parameter on it
            let mut meet_splits: Vec<(EdgeId, f64)> = Vec::new();
            let mut only: Option<Surface> = None;
            // #32233: the bores that reach only just past a rail and crease the sheet
            let mut shallow_bores: Vec<ContinuedWall> = Vec::new();
            let mut crossed = 0_usize;
            // the faces the sheet face rolls on or ends on: each holds one of its boundary
            // edges
            let mut supports: BTreeSet<FaceId> = BTreeSet::new();
            // WR-717: the supports that hold one of the edges to the trim's own tolerance
            let mut held: BTreeSet<FaceId> = BTreeSet::new();
            // those of them the sheet meets across, not tangentially, along every edge they hold
            let mut held_across: BTreeSet<FaceId> = BTreeSet::new();
            for (&f, bx) in target_faces.iter().zip(&target_boxes) {
                if bx.are_disjoint(&sheet_box, on_tol) {
                    continue;
                }
                let mut holds = false;
                for &e in &sheet_edges {
                    if holds && !held_across.contains(&f) {
                        break;
                    }
                    if !edge::is_lamina(&sheet, e)? {
                        continue;
                    }
                    if holds {
                        // #37479: a round may meet a face across at its end and still touch it
                        // tangentially along its rail (a cylinder's side, by a rim with
                        // notches). Beside that rail a fitted round is through the face and back
                        // by less than its tolerance: no crossing.
                        if edge_on_surface(k, &sheet, e, self.objects.target, f, on_tol)?
                            && !meets_across_at_rail(
                                k,
                                &sheet,
                                s,
                                e,
                                self.objects.target,
                                f,
                                face_tangency,
                            )?
                        {
                            held_across.remove(&f);
                        }
                        continue;
                    }
                    holds = edge_on_surface(k, &sheet, e, self.objects.target, f, on_tol)?;
                    if holds && edge_on_surface(k, &sheet, e, self.objects.target, f, tol)? {
                        held.insert(f);
                        if meets_across_at_rail(
                            k,
                            &sheet,
                            s,
                            e,
                            self.objects.target,
                            f,
                            face_tangency,
                        )? {
                            held_across.insert(f);
                        }
                    }
                }
                if holds {
                    supports.insert(f);
                }
            }
            let s_adds = round_of
                .get(&s)
                .and_then(|&i| adds.get(i).copied())
                .unwrap_or(any_adds && !any_takes);
            let obstacle_walls = if s_adds {
                BTreeSet::new()
            } else {
                curved_obstacle_walls_for_sheet_face(
                    k,
                    &sheet,
                    s,
                    &sheet_edges,
                    self.objects.target,
                    &supports,
                    &rolled_on,
                    blended_edges,
                    tol,
                    on_tol,
                )?
            };
            all_obstacle_walls.extend(obstacle_walls.iter().copied());
            for (&f, bx) in target_faces.iter().zip(&target_boxes) {
                // WR-717: a face that holds a rail only to the looser `on_tol` (a rail that
                // runs past it by less than that, beside the edge where the sheet crosses
                // it) is still looked at for creases. One that holds a rail to `tol` is too
                // where the sheet meets it across that rail, not tangentially (a chamfer's, not
                // a round's), for a crossing away from the rail (below).
                let continues = cliffs.contains_key(&f);
                let is_obstacle = obstacle_walls.contains(&f);
                if !continues
                    && !is_obstacle
                    && (bx.are_disjoint(&sheet_box, on_tol)
                        || (held.contains(&f) && !held_across.contains(&f)))
                {
                    continue;
                }
                // fitted to a thousandth of the body's accuracy (#17673, `SECTION_FIT`), so
                // that creases meeting at a corner of the sheet (on two faces past a cliff)
                // meet there well within it; exact sections stay exact
                // Where a roll-over or continued cliff meets a torus parallel to its axis,
                // use the certified creases over the face's profile (#10876).
                let certified = if self.executive.roll_over_pass || continues {
                    match (
                        face::p2::surface(&sheet, s)?,
                        face::p2::surface(self.objects.target, f)?,
                    ) {
                        (Some(torus), Some(cliff)) => {
                            crate::blend::blend_corner::rollover::geometry::torus_creases(
                                k, torus, cliff, tol, body_tol,
                            )?
                        }
                        _ => None,
                    }
                } else {
                    None
                };
                let shallow = if continues || is_obstacle || s_adds || certified.is_some() {
                    None
                } else {
                    creases_with_shallow_bore(
                        k,
                        &sheet,
                        s,
                        &sheet_edges,
                        self.objects.target,
                        f,
                        tol,
                        body_tol * SECTION_FIT,
                    )?
                };
                let (certified, bore) = match shallow {
                    Some((curves, wall)) => (Some(curves), Some(wall)),
                    None => (certified, None),
                };
                let found = match certified {
                    Some(found) => found,
                    None => match cliffs.get(&f).copied().flatten() {
                        Some(ContinuedWall::Cone {
                            origin,
                            axis,
                            radius,
                            tan_angle,
                            ..
                        }) => {
                            let (lo, hi) = (sheet_box.min, sheet_box.max);
                            let corners = [
                                Point3::new(lo.x, lo.y, lo.z),
                                Point3::new(hi.x, lo.y, lo.z),
                                Point3::new(lo.x, hi.y, lo.z),
                                Point3::new(hi.x, hi.y, lo.z),
                                Point3::new(lo.x, lo.y, hi.z),
                                Point3::new(hi.x, lo.y, hi.z),
                                Point3::new(lo.x, hi.y, hi.z),
                                Point3::new(hi.x, hi.y, hi.z),
                            ];
                            let extended = continued_cone_covering(
                                k,
                                self.objects.target,
                                f,
                                origin,
                                axis,
                                radius,
                                tan_angle,
                                &corners,
                                tol,
                            )?;
                            creases_with_surface(
                                k,
                                &mut sheet,
                                s,
                                &extended,
                                body_tol * SECTION_FIT,
                            )?
                        }
                        _ => creases(
                            k,
                            &mut sheet,
                            s,
                            self.objects.target,
                            f,
                            body_tol * SECTION_FIT,
                        )?,
                    },
                };
                // each crease where it lies inside both faces
                let mut in_face = Vec::new();
                let mut along = Vec::new();
                let mut seam_events = Vec::new();
                if continues || is_obstacle {
                    in_face = found;
                } else {
                    for c in &found {
                        seam_events.extend(pieces_in_face_to_ends(
                            k,
                            c,
                            self.objects.target,
                            f,
                            tol,
                            &mut in_face,
                            &mut along,
                        )?);
                    }
                }
                // A face that holds a rail is creased only where the sheet crosses it away
                // from its own boundary: a crease piece that lies along the sheet face's
                // edges, or off the sheet, its whole length (the rail the face holds, and its
                // line past the sheet's corner) crosses no sheet, and is never split along.
                // The sheet of a chamfer wider than the tooth between two notches ends on the
                // rim at one end and crosses the same rim again past the tooth; that crossing
                // is a crease like any other.
                if held_across.contains(&f) && !continues && !is_obstacle {
                    let mut kept = Vec::new();
                    for c in in_face {
                        if !stays_out_of_sheet_face(k, &mut sheet, s, &c, on_tol)? {
                            kept.push(c);
                        }
                    }
                    in_face = kept;
                    let mut kept = Vec::new();
                    for (c, taken) in along {
                        if !stays_out_of_sheet_face(k, &mut sheet, s, &c, on_tol)? {
                            kept.push((c, taken));
                        }
                    }
                    along = kept;
                }
                // Not the fork's (WR-717, #2385): a crease that runs along an edge of the
                // face, within tolerance, is that edge. The sheet is split along it as along
                // any crease, and the edge stands as its imprint (below). #17673: a run a
                // piece was run on over is split along once, in that piece; it still stands
                // for its edge.
                for (c, taken) in along {
                    edge_creases.push(c.copy(k)?);
                    face_creases.push((f, c.copy(k)?));
                    if !taken {
                        in_face.push(c);
                    }
                }
                let before = pieces.len();
                for c in &in_face {
                    // #17673: each piece that ends on the sheet face's boundary ends where
                    // that edge crosses the face
                    pieces_ending_at_meets(
                        k,
                        c,
                        &mut sheet,
                        s,
                        self.objects.target,
                        f,
                        tol,
                        &mut pieces,
                        &mut meet_splits,
                    )?;
                }
                if pieces.len() > before {
                    // A face past a cliff meets the face the rail leaves (one the blend
                    // rolls on) at a sharp edge. One that runs on from it tangentially (a
                    // round already on the face) is no cliff: the rail would roll over
                    // onto it, and the ball does not fit between.
                    let rolled_supports: BTreeSet<FaceId> =
                        supports.intersection(&rolled_on).copied().collect();
                    if let Some((g, r)) = crease_across_tangent_edge(
                        k,
                        self.objects.target,
                        f,
                        &seam_events,
                        &rolled_supports,
                        tangent_budget,
                        face_tangency,
                    )? {
                        // the fork's NoteFitOnFace(g) (49f393d, WR-696)
                        let face = FilletObject::Topology(FilletBody::Target, EntityRef::Face(g));
                        self.executive
                            .note_fit_on_face(k, &mut self.objects, face)?;
                        return refuse_no_room(
                            note,
                            NoRoomReason::CreaseAcrossTangentEdge,
                            r.comment,
                        );
                    }
                    crossed += 1;
                    shallow_bores.extend(bore);
                    only = Some(
                        face::p2::surface(self.objects.target, f)?
                            .ok_or_else(|| input_missing(OverflowInput::FaceSurface))?
                            .clone_for_evaluation()?,
                    );
                }
            }
            let orig_domain = face::p2::uv_domain(&sheet, s)?;
            let mut new_faces = Vec::new();
            if !pieces.is_empty() {
                split_sheet_edges_at_meets(k, &mut sheet, &meet_splits, tol)?;
                let intersection = if crossed == 1 { only } else { None };
                new_faces = with_kernel_callbacks(k, &mut sheet, |k, b, env| {
                    merge_curves(k, b, env, s, tol, pieces, intersection)
                })?
                .0;
            }
            self.copy_divided_blend_face_mark(&sheet, s, &new_faces)?;
            // keep the pieces inside the target
            let mut all = vec![s];
            all.extend(new_faces);
            let mut kept_of_s: Vec<(FaceId, crate::geom::extent2d::Extent2d)> = Vec::new();
            for p in all {
                if piece_in_a_bore(k, &sheet, p, &shallow_bores, tol)? {
                    with_kernel_callbacks(k, &mut sheet, |k, b, env| delete(k, b, env, p))?;
                    continue;
                }
                // a piece keeps the domain of the face it was split from: its own, from its
                // trims
                let domain = face::p1::calculate_uv_domain_from_uv_trim_curves(
                    k, &mut sheet, p, true, false, false,
                )?
                .domain;
                face::p2::set_uv_domain(&mut sheet, p, &domain)?;
                let inner = face::p2::calculate_an_internal_point(k, &mut sheet, p)?;
                let (mut inside, mut on_boundary) = in_material(k, self.objects.target, inner)?;
                if on_boundary {
                    // #19696: a probe next to the piece's own edges is no evidence
                    let clearance =
                        brep_zone_tol_3d(k, self.objects.target, SmallTopoType::NormalSize)
                            + on_tol;
                    if let Some(class) = classify_clear_of_piece_edges(
                        k,
                        &mut sheet,
                        p,
                        self.objects.target,
                        inner,
                        clearance,
                    )? {
                        (inside, on_boundary) = class;
                    }
                }
                if on_boundary {
                    if let Some(&i) = round_of.get(&s) {
                        if let (Some(&edge_id), Some(curve)) =
                            (blended_edges.get(i), blended_curves.get(i))
                        {
                            if let Ok(mid) =
                                curve.evaluate_point(k, curve.natural_interval().evaluate(0.5))
                            {
                                *site = Some((edge_id, mid));
                            }
                        }
                    }
                    return refuse(
                        note,
                        FilletErrorType::BadMerge,
                        CreaseTrimStop::PieceOnBoundaryAwayFromCreases,
                        "Fillet Error: a blend past its faces lies on the body's boundary away from its creases",
                    );
                }
                let mut piece_adds = any_adds;
                if let Some(&i) = round_of.get(&s) {
                    piece_adds = adds.get(i).copied().unwrap_or(false);
                } else if any_adds && any_takes {
                    return refuse(
                        note,
                        FilletErrorType::CornerUnsupported,
                        CreaseTrimStop::CornerBetweenAddingAndTaking,
                        "Fillet Error: a corner's face between blends that add and blends that take off material, past their faces or at an open setback, is not built",
                    );
                }
                let mut beyond_cliff = false;
                for (&wall, geom) in &cliffs {
                    beyond_cliff = match *geom {
                        Some(geom) => geom.signed_outward_distance(inner) > tol,
                        None => {
                            outward_face_side(k, self.objects.target, wall, inner, tol)?
                                == Some(crate::query::continuity::FaceSide::Front)
                        }
                    };
                    if beyond_cliff {
                        break;
                    }
                }
                let mut inside_obstacle = false;
                for &wall in &obstacle_walls {
                    if outward_face_side(k, self.objects.target, wall, inner, tol)?
                        == Some(crate::query::continuity::FaceSide::Back)
                    {
                        inside_obstacle = true;
                        break;
                    }
                }
                if beyond_cliff || inside_obstacle || if piece_adds { inside } else { !inside } {
                    with_kernel_callbacks(k, &mut sheet, |k, b, env| delete(k, b, env, p))?;
                } else if let Some(&i) = round_of.get(&s) {
                    kept_rounds.insert(i);
                    piece_round.insert(p, i);
                    kept_of_s.push((p, domain));
                } else if !cliffs.is_empty() {
                    cap_cliff_walls.insert(p, cliffs.keys().copied().collect());
                }
            }
            if kept_of_s.len() > 1 {
                if let Some(&i) = round_of.get(&s) {
                    if let (Some(&blended_edge), Some(blended_curve)) =
                        (blended_edges.get(i), blended_curves.get(i))
                    {
                        prune_detached_extension_pieces(
                            k,
                            &mut sheet,
                            &orig_domain,
                            &kept_of_s,
                            blended_edge,
                            blended_curve,
                            self.objects.target,
                            &mut piece_round,
                        )?;
                    }
                }
            }
        }

        // A blended edge whose blend keeps no face in the body has no length left: its
        // corners take the whole of it (a 20 cube's corner rounded R20: the corner's ball
        // reaches the far faces, the rounds lie past them). Larger than the faces allow,
        // so a fit can reduce it.
        for i in 0..solvers.len() {
            let has = round_of.values().any(|&r| r == i);
            if has && !kept_rounds.contains(&i) {
                // the largest radius that keeps a length of the edge: its corners take
                // r <u, e> at each end (sm_CornerTakesPerRadius), the edge's length L in all
                // at r = L / (s0 + s1); open, so less the fit margin (the fork's a3d6d81,
                // WR-696)
                let reason = match solvers.get(i) {
                    Some(&solver) => {
                        self.note_fit_of_corners_taking_the_edge(k, solver, solvers)?
                    }
                    None => NoRoomReason::CornersTakeWholeEdge,
                };
                let comment = if reason == NoRoomReason::OverflowKeepsNothing {
                    "Fillet Error: a blend past its faces keeps no length of its edge: no corner takes any of it, the trim takes the whole of it (the blend is larger than the faces allow)"
                } else {
                    "Fillet Error: a blend past its faces keeps no length of its edge: its corners take the whole of it (the blend is larger than the faces allow)"
                };
                return refuse_no_room(note, reason, comment);
            }
        }

        // the support faces continued to the kept rails that run past them into the
        // material
        let sheet_edges = crate::topology::brep::p1::edges(&sheet, None)?;
        let mut lamina_edges = Vec::new();
        for &e in &sheet_edges {
            if edge::is_lamina(&sheet, e)? {
                lamina_edges.push(e);
            }
        }
        // WR-706: a side of a section's flat face that runs from the end's vertex along an
        // edge of the body (the seam where the corner's cylinder runs on tangentially into
        // the flat side) is sewn to that edge's piece, not imprinted on its faces
        let mut seam_sides: Vec<(Point3, Point3)> = Vec::new();
        if !section_ends.is_empty() {
            let mut kept_lamina = Vec::new();
            for &e in &lamina_edges {
                let side = self.seam_side(k, &sheet, e, section_ends, tol)?;
                match side {
                    Some(ends) => seam_sides.push(ends),
                    None => kept_lamina.push(e),
                }
            }
            lamina_edges = kept_lamina;
        }
        // #18646: a rail on a face of its own blended edge extends only that edge's faces.
        // Matching another face's surface does not make that face a support of this round,
        // whether the faces share a surface or merely meet along the rail. Creases and
        // section ends with no own-face match keep all the faces they lie on.
        let mut on_faces: Vec<Vec<FaceId>> = Vec::new();
        for &e in &lamina_edges {
            let mut on = Vec::new();
            for &f in &target_faces {
                let on_wall = match continued_wall_geoms.get(&f) {
                    Some(wall) => edge_on_continued_wall(k, &sheet, e, wall, on_tol)?,
                    None => edge_on_surface(k, &sheet, e, self.objects.target, f, on_tol)?,
                };
                if on_wall {
                    on.push(f);
                }
            }
            let mut own: Vec<FaceId> = Vec::new();
            for s in edge::faces(&sheet, e, None)? {
                let round = piece_round.get(&s).or_else(|| round_of.get(&s));
                if let Some(&be) = round.and_then(|&i| blended_edges.get(i)) {
                    own.extend(edge::faces(self.objects.target, be, None)?);
                }
            }
            if on.iter().any(|f| own.contains(f)) {
                on.retain(|f| own.contains(f));
            }
            on_faces.push(on);
        }
        let mut extensions: Vec<Extension> = Vec::new();
        let mut along: Vec<Curve> = Vec::new();
        let mut void_loops: Vec<Curve> = Vec::new();
        for &f in &target_faces {
            let mut rails = Vec::new();
            let mut cliff_rails = Vec::new();
            let rim = continued_walls.get(&f);
            for (&e, on) in lamina_edges.iter().zip(&on_faces) {
                if on.contains(&f) {
                    let start = edge::start_vertex(&sheet, e)?
                        .ok_or_else(|| input_missing(OverflowInput::EdgeStartVertex))?;
                    let end = edge::end_vertex(&sheet, e)?
                        .ok_or_else(|| input_missing(OverflowInput::EdgeEndVertex))?;
                    let rail = Rail {
                        curve: edge_curve(k, &sheet, e)?,
                        start,
                        end,
                        start_point: vertex::point(&sheet, start)?,
                        end_point: vertex::point(&sheet, end)?,
                    };
                    // A shared target face can carry an ordinary rail from a
                    // different span. Only this span's crease extends into void.
                    let fills_void = rim.is_some()
                        && edge::faces(&sheet, e, None)?.iter().any(|face| {
                            piece_round
                                .get(face)
                                .and_then(|&i| solvers.get(i))
                                .and_then(|solver| self.executive.continued_cliffs.get(solver))
                                .is_some_and(|cs| cs.iter().any(|&(_, wall)| wall == f))
                                || cap_cliff_walls
                                    .get(face)
                                    .is_some_and(|walls| walls.contains(&f))
                        });
                    if fills_void {
                        cliff_rails.push(rail);
                    } else {
                        rails.push(rail);
                    }
                }
            }
            for (rails, rim) in [(&rails, None), (&cliff_rails, rim)] {
                if rails.is_empty() {
                    continue;
                }
                match extend(
                    k,
                    self.objects.target,
                    f,
                    rails,
                    blended_edges,
                    tol,
                    rim,
                    rim.is_some() || all_obstacle_walls.contains(&f),
                )? {
                    ExtendOutcome::Refused(why) => {
                        // the fork's NoteFitOnFace(f) (49f393d, WR-696)
                        let face = FilletObject::Topology(FilletBody::Target, EntityRef::Face(f));
                        self.executive
                            .note_fit_on_face(k, &mut self.objects, face)?;
                        return refuse_no_room(
                            note,
                            NoRoomReason::RailRunsPastFaceIntoMaterial,
                            why,
                        );
                    }
                    ExtendOutcome::Extended(made) => {
                        for ext in &made {
                            for &e in &ext.along {
                                along.push(edge_curve(k, self.objects.target, e)?);
                            }
                            if rim.is_some() {
                                for piece in &ext.lp {
                                    void_loops.push(piece.curve.copy(k)?);
                                }
                            }
                        }
                        extensions.extend(made);
                    }
                }
            }
        }

        // #17633 (WR-717): each body edge a crease runs along moves onto the crease
        // first, so that the sheet's boundary is imprinted on its faces and sewn where it
        // lies, not drawn the crease's gap to the edge (a section's end on an end face
        // drawn to the old vertex skews the end face's outline by that gap)
        // (each edge once: a second crease along it, on its other face, is left to the
        // imprint)
        let mut moves = MovedEdges::default();
        for (f, c) in &face_creases {
            for e in face::p4::edges(self.objects.target, *f, None, false, None)? {
                if moves.moved.contains(&e) {
                    continue;
                }
                // a candidate: the edge's ends and midpoint within the trim's tolerance of
                // the crease (the move itself is decided on a bound over the whole edge)
                let curve = edge_curve(k, self.objects.target, e)?;
                let ivl = edge::interval(self.objects.target, e)?;
                let mut along = true;
                for at in [0.0, 0.5, 1.0] {
                    let p = curve.evaluate_point(k, ivl.evaluate(at))?;
                    along = matches!(
                        drop_on(k, c, &c.natural_interval(), p)?,
                        Some((_, dist)) if dist <= tol
                    );
                    if !along {
                        break;
                    }
                }
                if !along {
                    continue;
                }
                self.with_target_env(k, |k, b, env, _| {
                    move_edge_onto_crease(k, b, env, *f, e, c, tol, on_tol, &mut moves)
                })?;
            }
        }

        // 4: the kept sheet's boundary imprinted on the target faces it lies on
        let mut imprinted: BTreeSet<EdgeId> = BTreeSet::new();
        // each face's imprint curves, with the faces they split it into
        let mut imprints: Vec<(Vec<FaceId>, Vec<Curve>)> = Vec::new();
        for &f in &target_faces {
            let mut on = Vec::new();
            for &e in &lamina_edges {
                if edge_on_surface(k, &sheet, e, self.objects.target, f, on_tol)? {
                    on.push(edge_curve(k, &sheet, e)?);
                }
            }
            // an extension's runs from a chain's end to its foot lie on the walls beside it;
            // with the sheet's section there they fence what the blend takes off that wall
            // (else the section ends inside the wall and the material taken off reaches
            // every face)
            for ext in &extensions {
                for run in &ext.foot_runs {
                    if crate::blend::fillet_overflow::curve_on_surface(
                        k,
                        run,
                        self.objects.target,
                        f,
                        on_tol,
                    )? {
                        on.push(run.copy(k)?);
                    }
                }
            }
            // an open G1 setback corner's spring curves on this face: with the rails they
            // bound the corner's hole on it (the fork's ef57570)
            for (sf, curve) in &open_springs {
                if *sf == f {
                    on.push(curve.clone());
                }
            }
            if on.is_empty() {
                continue;
            }
            let curves = on.clone();
            let (new_faces, on_edges) =
                self.with_target_env(k, |k, b, env, _| merge_curves(k, b, env, f, tol, on, None))?;
            imprinted.extend(on_edges);
            imprints.push(([vec![f], new_faces].concat(), curves));
        }
        // not the fork's (#12342): an edge a curve classified to can be split by a later
        // imprint, on its face or on the face beyond, and only one of its pieces keeps its
        // edge; which one follows the edge's direction. Every piece of a face's edges along
        // one of its imprint curves is that imprint, so the trim does not depend on which
        // way the body's edges run. Require both endpoints and the midpoint to stay within
        // `tol` and span along `c`, so a short transverse edge or near-tangent corner leg
        // meeting `c` at one end is not misclassified as an imprint edge.
        for (faces, curves) in &imprints {
            for &g in faces {
                for e in face::p4::edges(self.objects.target, g, None, false, None)? {
                    if imprinted.contains(&e) {
                        continue;
                    }
                    let target = &*self.objects.target;
                    let curve = edge::curve(target, e)?
                        .ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
                    let ivl = edge::interval(target, e)?;
                    let start = curve.evaluate_point(k, ivl.min())?;
                    let mid = curve.evaluate_point(k, ivl.evaluate(0.5))?;
                    let end = curve.evaluate_point(k, ivl.max())?;
                    let chord = start.distance(end);
                    for c in curves {
                        let c_ivl = c.natural_interval();
                        let Some((t_start, d_start)) = drop_on(k, c, &c_ivl, start)? else {
                            continue;
                        };
                        if d_start > tol {
                            continue;
                        }
                        let Some((_, d_mid)) = drop_on(k, c, &c_ivl, mid)? else {
                            continue;
                        };
                        if d_mid > tol {
                            continue;
                        }
                        let Some((t_end, d_end)) = drop_on(k, c, &c_ivl, end)? else {
                            continue;
                        };
                        if d_end > tol {
                            continue;
                        }
                        if chord > 0.0 {
                            let proj_chord = c
                                .evaluate_point(k, t_start)?
                                .distance(c.evaluate_point(k, t_end)?);
                            if proj_chord < 0.5 * chord {
                                continue;
                            }
                        }
                        imprinted.insert(e);
                        break;
                    }
                }
            }
        }
        // WR-706: the pieces of the body's edges a section's side lies along, cut off at
        // the rails' ends by the imprint
        for &(a, b) in &seam_sides {
            let target = &*self.objects.target;
            let mut found = false;
            for e in crate::topology::brep::p1::edges(target, None)? {
                let (sv, ev) = (
                    edge::start_vertex(target, e)?
                        .ok_or_else(|| input_missing(OverflowInput::EdgeStartVertex))?,
                    edge::end_vertex(target, e)?
                        .ok_or_else(|| input_missing(OverflowInput::EdgeEndVertex))?,
                );
                let (s_pt, e_pt) = (vertex::point(target, sv)?, vertex::point(target, ev)?);
                if (s_pt.distance(a) <= on_tol && e_pt.distance(b) <= on_tol)
                    || (s_pt.distance(b) <= on_tol && e_pt.distance(a) <= on_tol)
                {
                    imprinted.insert(e);
                    found = true;
                }
            }
            if !found {
                return refuse(
                    note,
                    FilletErrorType::BadMerge,
                    CreaseTrimStop::SectionEndAlongUncutEdge,
                    "Fillet Error: a round's section end lies along an edge of the body that its rail does not cut",
                );
            }
        }

        // the faces round the blended edges, up to the imprint and the extensions' edges
        // along the body: the material the blends take off
        let target = &*self.objects.target;
        let target_edges = crate::topology::brep::p1::edges(target, None)?;
        for &e in &target_edges {
            let (sv, ev) = (
                edge::start_vertex(target, e)?
                    .ok_or_else(|| input_missing(OverflowInput::EdgeStartVertex))?,
                edge::end_vertex(target, e)?
                    .ok_or_else(|| input_missing(OverflowInput::EdgeEndVertex))?,
            );
            let (s_pt, e_pt) = (vertex::point(target, sv)?, vertex::point(target, ev)?);
            // a piece of an edge an extension runs along, cut at its crossing by the imprint
            for ext in &extensions {
                for &(a, b) in &ext.along_pieces {
                    if (s_pt.distance(a) <= 10.0 * tol && e_pt.distance(b) <= 10.0 * tol)
                        || (s_pt.distance(b) <= 10.0 * tol && e_pt.distance(a) <= 10.0 * tol)
                    {
                        imprinted.insert(e);
                    }
                }
            }
            if along.is_empty() && edge_creases.is_empty() {
                continue;
            }
            let curve =
                edge::curve(target, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
            let mid = curve.evaluate_point(k, edge::interval(target, e)?.evaluate(0.5))?;
            for c in &along {
                if let Some((_, dist)) = drop_on(k, c, &c.natural_interval(), mid)? {
                    if dist <= tol {
                        imprinted.insert(e);
                        break;
                    }
                }
            }
            // WR-717: an edge a crease runs along is that crease's imprint
            for c in &edge_creases {
                if let Some((_, dist)) = drop_on(k, c, &c.natural_interval(), mid)? {
                    if dist <= tol {
                        imprinted.insert(e);
                        crease_edges.push(e);
                        break;
                    }
                }
            }
        }
        // WR-717: a sheet edge that lies along an edge a crease stands for (the sheet not
        // split there, the crease within tolerance of its own rail too) is sewn to it across
        // the gap between them: at twice that gap, as the stitch glues within half its
        // tolerance, and never past `on_tol`, the distance `edge_on_surface` already took
        // the sheet edge to be on the face at
        let mut sew_tol = tol;
        for &e in &lamina_edges {
            let curve =
                edge::curve(&sheet, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
            let ivl = edge::interval(&sheet, e)?;
            let mut worst = 0.0_f64;
            let mut along_one = !crease_edges.is_empty();
            let mut i = 0_u32;
            while i <= 4 && along_one {
                let p = curve.evaluate_point(k, ivl.evaluate(f64::from(i) / 4.0))?;
                i += 1;
                let mut best = f64::INFINITY;
                for &ce in &crease_edges {
                    let c = edge::curve(target, ce)?
                        .ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
                    if let Some((_, dist)) = drop_on(k, c, &edge::interval(target, ce)?, p)? {
                        best = smos_min(best, dist);
                    }
                }
                along_one = best <= on_tol;
                worst = smos_max(worst, best);
            }
            if along_one {
                sew_tol = smos_max(sew_tol, smos_min(on_tol, 2.0 * worst));
            }
        }
        let mut gone: BTreeSet<FaceId> = BTreeSet::new();
        let mut gone_order: Vec<FaceId> = Vec::new();
        let mut front: Vec<FaceId> = Vec::new();
        // the faces the blend cuts: they hold a blended edge or the sheet's boundary
        let mut cut: BTreeSet<FaceId> = BTreeSet::new();
        for &e in &target_edges {
            let curve =
                edge::curve(target, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
            let mid = curve.evaluate_point(k, edge::interval(target, e)?.evaluate(0.5))?;
            let mut on_blended = false;
            for c in &blended_curves {
                if let Some((_, dist)) = drop_on(k, c, &c.natural_interval(), mid)? {
                    if dist <= tol {
                        on_blended = true;
                        break;
                    }
                }
            }
            if imprinted.contains(&e) {
                cut.extend(edge::faces(target, e, None)?);
                continue;
            }
            if !on_blended {
                continue;
            }
            for g in edge::faces(target, e, None)? {
                cut.insert(g);
                if gone.insert(g) {
                    gone_order.push(g);
                    front.push(g);
                }
            }
        }
        while let Some(f) = front.pop() {
            for e in face::p4::edges(target, f, None, false, None)? {
                if imprinted.contains(&e) {
                    continue;
                }
                for g in edge::faces(target, e, None)? {
                    if gone.insert(g) {
                        gone_order.push(g);
                        front.push(g);
                    }
                }
            }
        }
        // T-5609 (not the fork's): the material a blend past its faces takes off lies between
        // its sheet and the blended edges, so a face reached past the box of the two is a face
        // the creases and rails leave open, not one they enclose: a part of the body standing
        // on the band that the trim would take off whole with it (a bar joined on a tube's
        // rim when a chamfer as wide as the wall leaves no rim face under it). The faces the
        // blend cuts are its own to take, whole where it rolls past them (#32370).
        let bounds = blended_curves.iter().chain(&void_loops);
        if takes_off_past_the_sheet(k, target, &sheet, bounds, &gone_order, &cut, on_tol)? {
            return refuse(
                note,
                FilletErrorType::BadMerge,
                CreaseTrimStop::TakesOffPastTheSheet,
                "Fillet Error: a blend past its faces would take off part of the body beyond its sheet (its creases and rails do not cut the body there)",
            );
        }
        if gone.is_empty() {
            return refuse(
                note,
                FilletErrorType::BadMerge,
                CreaseTrimStop::TakesOffNothing,
                "Fillet Error: a blend past its faces takes off nothing round its blended edges",
            );
        }
        if gone.len() >= crate::topology::brep::p1::num_faces(target) {
            return refuse(
                note,
                FilletErrorType::BadMerge,
                CreaseTrimStop::ReachesEveryFace,
                "Fillet Error: a blend past its faces reaches every face of the body (its creases and rails enclose no part of it)",
            );
        }
        self.with_target_env(k, |k, b, env, _| {
            for f in gone_order {
                delete(k, b, env, f)?;
            }
            Ok(())
        })?;
        // #17633: what an edge's move onto its crease left off its old geometry is taken off
        // with the faces past the creases; anything left of it is refused, not kept
        // within a larger tolerance ([`move_leftovers_kept`])
        {
            let kept_off = move_leftovers_kept(k, self.objects.target, &moves, tol)?;
            if kept_off {
                return refuse(
                    note,
                    FilletErrorType::BadMerge,
                    CreaseTrimStop::MovedEdgeLeavesGeometry,
                    "Fillet Error: a body edge moved onto a blend's crease leaves geometry the trim does not take off",
                );
            }
        }

        // the fillet edges' attribute stays with the executive's own B-reps
        if let (Some(serial), Some(FilletObject::Attribute(handle))) =
            (sheet.notify_serial(), self.executive.edge_attribute)
        {
            for e in crate::topology::brep::p1::edges(&sheet, None)? {
                let key = p3::topology_ref(serial, EntityRef::Edge(e)).key;
                if self
                    .objects
                    .attributes
                    .find_attribute(key, ids::ALL_FILLET_EDGES)
                    == Some(handle)
                {
                    self.objects
                        .attributes
                        .remove_attribute(key, handle, false)?;
                }
            }
        }

        // The sheet's boundary is cut where an extension's loop meets it: a rib that passes
        // under a lip runs on the end face, under the lip (the extension's edge) and on the
        // end face again, three edges of the body for one of the sheet's.
        for ext in &extensions {
            for c in &ext.lp {
                let ivl = c.curve.natural_interval();
                let ends = [
                    c.curve.evaluate_point(k, ivl.min())?,
                    c.curve.evaluate_point(k, ivl.max())?,
                ];
                for p in ends {
                    let mut found = None;
                    for e in crate::topology::brep::p1::edges(&sheet, None)? {
                        if found.is_some() {
                            break;
                        }
                        let (sv, ev) = (
                            edge::start_vertex(&sheet, e)?
                                .ok_or_else(|| input_missing(OverflowInput::EdgeStartVertex))?,
                            edge::end_vertex(&sheet, e)?
                                .ok_or_else(|| input_missing(OverflowInput::EdgeEndVertex))?,
                        );
                        if !edge::is_lamina(&sheet, e)?
                            || vertex::point(&sheet, sv)?.distance(p) <= 10.0 * tol
                            || vertex::point(&sheet, ev)?.distance(p) <= 10.0 * tol
                        {
                            continue;
                        }
                        let curve = edge::curve(&sheet, e)?
                            .ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
                        if let Some((t, dist)) = drop_on(k, curve, &edge::interval(&sheet, e)?, p)?
                        {
                            if dist <= 10.0 * tol {
                                found = Some((e, t));
                            }
                        }
                    }
                    if let Some((e, t)) = found {
                        with_kernel_callbacks(k, &mut sheet, |k, b, env| {
                            let key_of = env.key_of;
                            let curve_ref = |e: EdgeId, kind: i64| ObjectRef {
                                key: key_of(EntityRef::Edge(e)).key,
                                type_code: kind,
                            };
                            crate::topology::brep::p9::make_vertex_split_edge(
                                k, b, e, t, env, &curve_ref,
                            )
                        })?;
                    }
                }
            }
        }

        // the sheet sewn in, and the body oriented. The sheet is merged in as the fillet's
        // normal path merges it (SmBrep::MergeBrep, surfaces kept as they are): its edges
        // keep their own tolerances and the body its own.
        let roll_over_pass = self.executive.roll_over_pass;
        self.with_target_env(k, |k, b, env, identity| {
            let before: BTreeSet<FaceId> =
                crate::topology::brep::p1::faces(b, None)?.into_iter().collect();
            let source_key = |e: EntityRef| notify_key(&sheet, e);
            p3::merge_brep(k, env, b, &sheet, &source_key, None, None, false)?;
            let mut copies: Vec<FaceId> = crate::topology::brep::p1::faces(b, None)?
                .into_iter()
                .filter(|f| !before.contains(f))
                .collect();
            for ext in extensions {
                copies.push(make_extension_face(k, b, env, ext, tol)?);
            }
            let listed: Vec<Option<FaceId>> = copies.iter().copied().map(Some).collect();
            let stitched = {
                let mut edits = crate::heal::stitch::p1::BorrowedStitchEdits {
                    env: &mut *env,
                    curve_identity: crate::topology::brep::p9::CurveIdentity::Actual(
                        &crate::topology::brep::p9::issue_curve_identity,
                    ),
                };
                // A Roll-over second pass whose End cap spans two cliff faces across their
                // tangent seam without a seam-cap split (`rollover::seam_end`) must not have
                // its single cap edge split across the seam vertex during stitching; keep
                // upstream candidate-list semantics there while enabling per-entity candidate
                // splitting for ordinary crease trims.
                if roll_over_pass {
                    crate::topology::brep::p4::stitch_faces_with_context(
                        k,
                        b,
                        sew_tol,
                        Some(&listed),
                        false,
                        Some(identity),
                        Some(&mut edits),
                    )?
                } else {
                    crate::topology::brep::p4::stitch_faces_splitting_candidates_with_context(
                        k,
                        b,
                        sew_tol,
                        Some(&listed),
                        false,
                        Some(identity),
                        Some(&mut edits),
                    )?
                }
            };
            // the edges the sheet is sewn along hold it to its own accuracy
            let sewn_tol = smos_max(
                sew_tol,
                smos_max(
                    stitched.max_vertex_edge_gap,
                    stitched.max_edge_face_trim_curve_gap,
                ),
            );
            for &f in &copies {
                for e in face::p4::edges(b, f, None, false, None)? {
                    edge::set_tolerance(b, e, sewn_tol, true, true)?;
                }
            }
            // an open G1 setback corner's hole: its n sections and 2 n spring halves stay
            // free (the fork's ef57570)
            let mut maybe_open = false;
            if stitched.lamina_edges == open_free {
                let mut marks = Marks::default();
                let oriented =
                    p3::orient_trimmed_surfaces(k, b, env, &mut marks, true, false, None)?;
                maybe_open = oriented.maybe_not_closed_solid;
            }
            if stitched.lamina_edges != open_free
                || (open_free == 0
                    && (maybe_open || !crate::topology::brep::p2::is_manifold_solid(b)?))
            {
                if let Ok(found) =
                    failing_blended_edge(k, b, &copies, blended_edges, &blended_curves)
                {
                    *site = found;
                }
                return refuse(
                    note,
                    FilletErrorType::BadMerge,
                    CreaseTrimStop::NotSewn,
                    "Fillet Error: a blend past its faces does not sew into the body along its creases and rails",
                );
            }

            // Faces sewn on one surface are one face, as a boolean's post-process leaves
            // them (only the edges it made are looked at, SmMerge::BooleanPostProcess): a
            // corner's end face on the end wall's plane carried on over a rim is that wall,
            // past the edges the blend sewed in. Every other edge and vertex of the body
            // stays.
            let mut sewn_edges: BTreeSet<EdgeId> = BTreeSet::new();
            let mut sewn_vertices = BTreeSet::new();
            for &f in &copies {
                for e in face::p4::edges(b, f, None, false, None)? {
                    sewn_edges.insert(e);
                    if let Some(v) = edge::start_vertex(b, e)? {
                        sewn_vertices.insert(v);
                    }
                    if let Some(v) = edge::end_vertex(b, e)? {
                        sewn_vertices.insert(v);
                    }
                }
            }
            let keep_edges: Vec<EdgeId> = crate::topology::brep::p1::edges(b, None)?
                .into_iter()
                .filter(|e| !sewn_edges.contains(e))
                .collect();
            let keep_vertices: Vec<_> = crate::topology::brep::p1::vertices(b, None)?
                .into_iter()
                .filter(|v| !sewn_vertices.contains(v))
                .collect();
            crate::topology::brep::p5::remove_topological_with_notifications(
                k,
                b,
                Some(&keep_edges),
                Some(&keep_vertices),
                Some(env),
            )
        })
    }
}

/// [`FilletSession`]'s target edit through its notifications, on its objects alone (for
/// the session's other steps, which hold other fields of the session meanwhile).
pub(super) fn with_target_env_of<R>(
    objects: &mut SessionObjects<'_>,
    k: &mut Kernel,
    edit: impl FnOnce(&mut Kernel, &mut Brep, &mut NotifyEnv<'_>, BrepIdentity<'_>) -> Result<R>,
) -> Result<R> {
    let serial = objects.target_serial;
    let key_of = |entity| p3::topology_ref(serial, entity);
    let keys = |object| match object {
        CacheObject::Brep => key_of(EntityRef::Brep(BrepId::from_index(0))),
        CacheObject::Other(owner) => owner,
        object => crate::topology::brep::p2::caller_cache_key(&key_of, object),
    };
    let owner_of = |_: ObjectRef| None;
    let identity = BrepIdentity {
        brep_id: BrepId::from_index(
            u32::try_from(serial)
                .map_err(|_| invalid("target body identity exceeds query domain"))?,
        ),
        keys: &keys,
        owner_of: &owner_of,
    };
    let SessionObjects {
        target,
        notification_records,
        attributes,
        ..
    } = objects;
    if k.context.issued_brep_serial(target.notify_identity_slot()) != Some(serial) {
        return Err(invalid(
            "target body belongs to another notification context",
        ));
    }
    crate::geom::context::Context::with_notification_context(k, |k, context| {
        p3::seed_records(notification_records, target, &key_of);
        let mut env = NotifyEnv {
            records: notification_records,
            attributes,
            context: Some(context),
            key_of: &key_of,
        };
        edit(k, target, &mut env, identity)
    })?
}
