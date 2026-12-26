// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::trim_at_creases` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::trim_at_creases::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use super::cliff_overflow::SOLVER_EDGE;
use super::invalid;
use super::FilletBody;
use super::FilletExecutive;
use super::FilletObject;
use super::SessionObjects;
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
    pub fn has_open_setback(&self, executive: &FilletExecutive<FilletObject>) -> bool {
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

/// [`FilletSession`]'s target edit through its notifications, on its objects alone (for
/// the session's other steps, which hold other fields of the session meanwhile).
pub fn with_target_env_of<R>(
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
