// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_faces` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset1::offset::offset_faces::*;
pub(crate) use ::solidcore_offset2::offset::offset_faces::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

#[allow(unused_imports)]
use ::solidcore_blend::methods::*;


use crate::blend::band_islands::{holds_more, lost_island, watch_islands, WatchedIsland};
use crate::blend::feature_executive::{
    defeature_and_rebuild, is_open_base_refusal, remove_patch_rims, FeatureExecutive,
    RebuildBrepType,
};
use crate::blend::fillet_executive::p1::is_radius_supported;
use crate::blend::fillet_executive::session::FilletSession;
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::blend::fillet_removal::ring::RingFilletRemoval;
use crate::blend::fillet_removal::FilletRemoval;
use crate::blend::fillet_section::station::as_b_spline;
use crate::blend::fillet_solver::p1::FilletSolverType;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::identify_fillet::{identify_fillet, IdentifyFilletOptions};
use crate::boolean::api_brep::boolean_union;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::CurveKind;
use crate::error::offset::OffsetFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT, SM_ERR_NULL_POINTER,
};
use crate::query::api_queries::face_get_boundary_loops;
use std::collections::{BTreeMap, BTreeSet};

use crate::geom::attribute::{
    ids, ApplicationValue, Attribute, AttributeHandle, AttributeHandlers, AttributeValue,
    AttributeView, Behavior, ObjectKey, Placement,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::knots::Side;
use crate::nurbs::math::gamma;
use crate::nurbs::srf_tool::p1::extract_patch;
use crate::offset::offset_executive::consumed;
use crate::offset::offset_executive::p2::local_operation_simple;
use crate::offset::offset_geometry_creation::{FaceOffsetBrep, OffsetGeometryCreation};
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::offset_definition::sheet_bound;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p5::{
    remove_splits_of_one_surface, remove_topological_edges_and_vertices, stitch_and_orient,
    StitchAndOrientOptions,
};
use crate::topology::brep::validation::assert_valid;
use crate::topology::edgeuse::p1::primary_edgeuse;
use crate::topology::edgeuse::p3::normalized_evaluate;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, VertexId};

pub mod holes;
pub mod pockets;

pub(crate) use crate::error::offset::OffsetFacesRefusal;

/// Methods of [`OffsetFacesExecutive`] that need more than its own crate has.
pub trait OffsetFacesExecutiveInOffset3: Sized {
    fn move_faces(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        distance: f64,
        tol: f64,
    ) -> Result<()>;
    fn move_by(&mut self, k: &mut Kernel, b: &mut Brep, distance: f64, tol: f64) -> Result<()>;
    fn try_prepared_screw_offset(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        moved: &[FaceId],
        distance: f64,
        tol: f64,
    ) -> Result<bool>;
    fn offset_across_rounded_seam(
        &mut self,
        k: &mut Kernel,
        body: &mut Brep,
        seam: super::screw_reach::rounded_seam::RoundedSeam,
        moved: &[FaceId],
        distance: f64,
        tol: f64,
    ) -> Result<bool>;
    fn apply_prepared_screw(
        &mut self,
        k: &mut Kernel,
        body: &mut Brep,
        replacements: Vec<(FaceId, Surface)>,
        moved: &[FaceId],
        tol: f64,
        rounded_seam_joined: bool,
    ) -> Result<()>;
}

impl OffsetFacesExecutiveInOffset3 for OffsetFacesExecutive {
    /// `OffsetFaces` step 4: the faces marked [`MARK_MOVED`] moved, each onto its
    /// surface's offset by `distance` along its outward normal (inward from its mate),
    /// the faces around extended or trimmed to meet it (`SmBrep::LocalOperation`); some
    /// face must then lie on one of the new surfaces.
    ///
    /// Not in the fork: where the move closes a face beside a moved plane to nothing short
    /// of `distance` ([`first_closing`], a chamfer between a pocket's floor and its wall
    /// once the floor rises by the chamfer's height), the faces move that far first. The
    /// face closes there, the local operation squeezes it out (WR-566), and the faces move
    /// the rest of the way on the body without it, one such event at a time, as a moving
    /// front of offset planes passes its events (the straight skeleton's wavefront). Moved
    /// in one step, the face beside would be carried past its own far edges and turned
    /// inside out. The next event is found again before each pass. Every pass but the
    /// last removes the face that closes, so there are at most as many as the body has
    /// faces; the passes check for cancellation.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` for a moved face without face use; `SM_ERR` for a face
    /// whose offset is no surface (collapsed onto its spine, or not made); those of
    /// `FaceuseOffset` and of the local operation; `SM_ERR` with
    /// [`OffsetFacesRefusal::NoEffect`] when no face lies on a new surface.
    fn move_faces(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        distance: f64,
        tol: f64,
    ) -> Result<()> {
        let passes = crate::topology::brep::p1::faces(b, None)?.len();
        let mut left = distance;
        for _ in 0..passes {
            k.check_cancelled(OP)?;
            let Some(step) = first_closing(k, b, &marked_moved(b)?, left, tol)? else {
                break;
            };
            self.move_by(k, b, step, tol)?;
            left -= step;
        }
        self.move_by(k, b, left, tol)
    }

    /// One pass of [`Self::move_faces`]: the faces marked [`MARK_MOVED`] moved by
    /// `distance` in one local operation.
    fn move_by(&mut self, k: &mut Kernel, b: &mut Brep, distance: f64, tol: f64) -> Result<()> {
        let moved = marked_moved(b)?;
        let make = OffsetGeometryCreation::new(distance.abs(), tol);
        if self.try_prepared_screw_offset(k, b, &moved, distance, tol)? {
            return Ok(());
        }
        let mut faces = Vec::new();
        let mut surfaces = Vec::new();
        for f in moved {
            let surface = ordinary_face_offset(k, b, &make, f, distance)?;
            faces.push(f);
            surfaces.push(surface);
        }
        let targets: Vec<Surface> = surfaces.clone();
        // The local operation takes the surfaces over, also when it fails.
        local_operation_simple(k, b, &faces, surfaces)?;

        self.join_across_closed_walls(k, b, &targets, tol)
    }

    /// Try the prepared screw operation transactionally. A refusal leaves the
    /// existing face-offset algorithms a body in its original state.
    fn try_prepared_screw_offset(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        moved: &[FaceId],
        distance: f64,
        tol: f64,
    ) -> Result<bool> {
        let geometry = OffsetGeometryCreation::new(distance.abs(), tol);
        let make = &geometry;
        let exact = super::screw_reach::prepare_offset(k, b, moved, distance, |id| {
            ordinary_face_offset(k, b, make, id, distance)
        });
        match exact {
            Ok(Some(replacements)) => {
                let seam =
                    crate::error::ignored(super::screw_reach::rounded_seam::RoundedSeam::crossed(
                        k,
                        b,
                        moved,
                        &replacements,
                    ))?
                    .flatten();
                let refusal = self.refusal;
                let reason = self.reason.clone();
                if let Some(seam) = seam {
                    let rejoined = b.with_rollback(
                        |body| self.offset_across_rounded_seam(k, body, seam, moved, distance, tol),
                        |result| matches!(result, Ok(true)),
                    );
                    match rejoined {
                        Ok(true) => return Ok(true),
                        Ok(false) => {
                            self.refusal = refusal;
                            self.reason.clone_from(&reason);
                        }
                        Err(error) => {
                            self.refusal = refusal;
                            self.reason = reason;
                            return Err(error);
                        }
                    }
                }
                let result = b.with_rollback(
                    |body| self.apply_prepared_screw(k, body, replacements, moved, tol, false),
                    Result::is_ok,
                );
                match result {
                    Ok(()) => return Ok(true),
                    Err(e) if super::screw_reach::refuses_move(&e) => return Err(e),
                    Err(_) => {
                        self.refusal = refusal;
                        self.reason = reason;
                    }
                }
            }
            Err(e) if super::screw_reach::refuses_move(&e) => return Err(e),
            Ok(None) | Err(_) => {}
        }
        Ok(false)
    }

    fn offset_across_rounded_seam(
        &mut self,
        k: &mut Kernel,
        body: &mut Brep,
        seam: super::screw_reach::rounded_seam::RoundedSeam,
        moved: &[FaceId],
        distance: f64,
        tol: f64,
    ) -> Result<bool> {
        const PICKED: i64 = -6;
        let Some(&first_moved) = moved.first() else {
            return Ok(false);
        };
        for &face in moved {
            FollowedBlendMark::add(body, Some(EntityRef::Face(face)), PICKED)?;
        }
        let joined = seam.joins_charts();
        if !seam.rechart(k, body)? {
            return Ok(false);
        }
        let mut selected = Vec::new();
        for face in crate::topology::brep::p1::faces(body, None)? {
            let id = EntityRef::Face(face);
            let Some((handle, mark)) = FollowedBlendMark::on(body, id) else {
                continue;
            };
            if mark.codes.contains(&PICKED) {
                let mut codes = mark.codes.clone();
                codes.retain(|&code| code != PICKED);
                body.remove_attribute(id, handle)?;
                if !codes.is_empty() {
                    body.add_attribute(id, FollowedBlendMark::attribute(codes))?;
                }
                selected.push(face);
            }
        }
        let geometry = OffsetGeometryCreation::new(distance.abs(), tol);
        let Some(replacements) =
            super::screw_reach::prepare_offset(k, body, &selected, distance, |id| {
                ordinary_face_offset(k, body, &geometry, id, distance)
            })?
        else {
            return Err(failed(OffsetFailure::ReachUncertified {
                face: first_moved,
            }));
        };
        self.apply_prepared_screw(k, body, replacements, &selected, tol, joined)?;
        Ok(true)
    }

    fn apply_prepared_screw(
        &mut self,
        k: &mut Kernel,
        body: &mut Brep,
        replacements: Vec<(FaceId, Surface)>,
        moved: &[FaceId],
        tol: f64,
        rounded_seam_joined: bool,
    ) -> Result<()> {
        let targets = replacements
            .iter()
            .filter(|(id, _)| moved.contains(id))
            .map(|(_, surface)| surface.clone())
            .collect::<Vec<_>>();
        let (faces, surfaces): (Vec<_>, Vec<_>) = replacements.into_iter().unzip();
        super::offset_executive::p2::local_operation_simple_for_thread(
            k,
            body,
            &faces,
            surfaces,
            rounded_seam_joined,
        )?;
        self.join_across_closed_walls(k, body, &targets, tol)
    }
}

/// Methods of [`OffsetFacesExecutive`] that need more than its own crate has.
pub trait OffsetFacesExecutiveInOffset3Part2: Sized {
    fn offset_faces(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        distance: f64,
    ) -> Result<()>;
    fn move_onto(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        surfaces: Vec<Surface>,
    ) -> Result<()>;
    fn move_draft_onto(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        surfaces: Vec<Surface>,
    ) -> Result<()>;
    fn move_draft_onto_once(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        surfaces: Vec<Surface>,
    ) -> Result<()>;
    fn move_onto_past(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        surfaces: &[Surface],
        feature: &[FaceId],
    ) -> Result<()>;
    fn move_onto_without(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        surfaces: &[Surface],
        features: &[(Vec<FaceId>, Standing)],
        tol: f64,
    ) -> Result<()>;
    fn move_marked_onto(k: &mut Kernel, b: &mut Brep, surfaces: &[Surface]) -> Result<()>;
    fn offset_faces_editing(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        distance: f64,
    ) -> Result<()>;
    fn follow_with_picked(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        picked: Vec<Followed>,
        how: Move<'_>,
        tol: f64,
    ) -> Result<()>;
    fn follow(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        blends: Vec<Followed>,
        how: Move<'_>,
    ) -> Result<()>;
    fn follow_once(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        blends: Vec<Followed>,
        how: Move<'_>,
    ) -> Result<()>;
}

impl OffsetFacesExecutiveInOffset3Part2 for OffsetFacesExecutive {
    /// `OffsetFaces(crFaces, dDistance)`: moves `faces` of `b` `distance` along their
    /// outward normals (negative: into the body), the tangent blends on them following
    /// (the steps of [`Self::collect`], [`Self::keep_and_mark`], [`Self::take_off`],
    /// [`Self::move_faces`], [`Self::reblend`] and [`Self::restore`]). Editing is enabled
    /// for the call. On failure the B-rep is left in an unspecified state (as for
    /// `SmBrep::LocalOperation`): work on a copy.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` for no faces or a zero (or not finite) distance; the
    /// refusals of the steps ([`Self::refusal`], [`Self::reason`]); those of the steps.
    fn offset_faces(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        distance: f64,
    ) -> Result<()> {
        self.refusal = OffsetFacesRefusal::None;
        self.reason.clear();
        self.followed = 0;
        let distance_ok = distance.abs() > 0.0;
        if faces.is_empty() || !distance_ok {
            return Err(failed(OffsetFailure::FaceMoveEmpty {
                faces: faces.len(),
                distance,
            }));
        }
        // (SmTemporaryChangeValue on m_bEditingEnabled)
        let editing = b.editing_enabled();
        b.set_editing_enabled(true);
        let r = self.offset_faces_editing(k, b, faces, distance);
        b.set_editing_enabled(editing);
        // (not upstream: the port's cached topology fields, true for the caller)
        b.refresh_cached_topology();
        r
    }

    /// Not in the fork: each face `faces[i]` moved onto `surfaces[i]` by the local operation
    /// (`SmBrep::LocalOperation`, as a draft moves its faces), the tangent blends on the moved
    /// faces following as they follow [`Self::offset_faces`]: the body is
    /// `blend(move(unblend(body)))`, steps 1 to 6 with step 4 this move. A blend beside a
    /// moved face cannot be extended to meet the face's new surface: rolled on the old
    /// surface, it lies off the new one (a round of a cylinder's rim beside the cone the
    /// cylinder is drafted to), so it comes off with its faces met at the sharp edge, the
    /// faces move, and the new sharp edge is blended again at the blend's size. With no
    /// blend to follow, the move is the local operation alone. Each surface is that of the
    /// face as it stands, extended or trimmed by the local operation, so it is the same
    /// surface for the face once its blends are off (their removal extends the face on its
    /// own surface). A plane given for a face on a plane must share that plane's parameters
    /// (a draft's is the face's plane turned): it is continued over the face's own plane's
    /// natural domain before the move, as that domain stands once the blends, or a feature
    /// the move passes whole, are off. A boss or pad standing on a plane that stays, across the contact line of
    /// a round between that plane and a moved face (#24990), comes off first and goes back on
    /// where it was after (`standing_features` with `StandsOn::Stays`): the body as
    /// modelled with the round before the feature. On failure the B-rep is left in an
    /// unspecified state: work on a copy.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` for no faces, or not one surface for each; the refusals of
    /// the steps ([`Self::refusal`], [`Self::reason`]) and of a feature that cannot come off
    /// or go back on; those of the steps and of the local operation.
    fn move_onto(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        surfaces: Vec<Surface>,
    ) -> Result<()> {
        self.refusal = OffsetFacesRefusal::None;
        self.reason.clear();
        self.followed = 0;
        if faces.is_empty() || faces.len() != surfaces.len() {
            return Err(Failure::new(
                OP,
                OffsetFailure::FaceMoveSurfacesUnmatched {
                    faces: faces.len(),
                    surfaces: surfaces.len(),
                },
            )
            .with_status(SM_ERR_INVALID_INPUT)
            .into_error());
        }
        let tol = b.tolerance();
        // (not in the fork, #18252) a feature the move passes whole (a notch through a drafted
        // side's rim, past which the side leans in): off first, for good. Tangent blends that
        // follow the moved faces (such as concave root rounds, which lie on the outward side of
        // an inward-leaning draft face) are never passed features (#26102). If `collect` fails
        // with an ordinary error, skip the passed-feature pass rather than risking removal of a
        // tangent blend, letting the main `collect` call below handle the error.
        let followed_blends = match self.collect(k, b, faces, tol) {
            Ok(blends) => Some(
                blends
                    .into_iter()
                    .filter_map(|rb| rb.blend)
                    .collect::<Vec<_>>(),
            ),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => None,
        };
        self.refusal = OffsetFacesRefusal::None;
        self.reason.clear();
        self.followed = 0;
        if let Some(excluded) = followed_blends {
            let passed = passed_features(k, b, faces, &surfaces, &excluded, tol)?;
            if let Some(feature) = passed.first() {
                let tried = b.with_rollback(
                    |b| self.move_onto_past(k, b, faces, &surfaces, feature),
                    Result::is_ok,
                );
                match tried {
                    Ok(()) => return Ok(()),
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    // not taken off, or the move without it failed: the move as before
                    Err(_) => {
                        self.refusal = OffsetFacesRefusal::None;
                        self.reason.clear();
                        self.followed = 0;
                    }
                }
            }
        }
        // (not in the fork, #24990) features standing on a plane that stays, across a blend
        // that follows: off first, and back on after where they were
        let features = self.standing_features(k, b, faces, tol, StandsOn::Stays)?;
        // (not in the fork, #25310) and those on such a plane that the blend, put back
        // beside the moved face, will reach: off too, unless taking them off or putting
        // them back fails, when the move goes as without them
        let reached = match Self::reached_features(k, b, faces, &surfaces, tol, &features) {
            Ok(reached) => reached,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => Vec::new(),
        };
        if !reached.is_empty() {
            let mut all = features.clone();
            all.extend(reached);
            let tried = b.with_rollback(
                |b| self.move_onto_without(k, b, faces, &surfaces, &all, tol),
                Result::is_ok,
            );
            match tried {
                Ok(()) => return Ok(()),
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => {
                    self.refusal = OffsetFacesRefusal::None;
                    self.reason.clear();
                    self.followed = 0;
                }
            }
        }
        if !features.is_empty() {
            return self.move_onto_without(k, b, faces, &surfaces, &features, tol);
        }
        // 1. The blends that follow.
        let blends = self.collect(k, b, faces, tol)?;
        if blends.is_empty() {
            // a face a passed feature's removal grew (`move_onto_past`) goes onto its plane
            // continued as far, as after its blends come off (`move_marked_onto`)
            let surfaces = faces
                .iter()
                .zip(surfaces)
                .map(|(&f, s)| continued_as_far(k, b, &[f], &s))
                .collect::<Result<Vec<_>>>()?;
            return local_operation_simple(k, b, faces, surfaces);
        }
        for (i, &f) in faces.iter().enumerate() {
            FollowedBlendMark::add(b, Some(EntityRef::Face(f)), MARK_MOVED)?;
            FollowedBlendMark::add(b, Some(EntityRef::Face(f)), onto_code(i))?;
        }
        let editing = b.editing_enabled();
        b.set_editing_enabled(true);
        let r = self.follow(k, b, blends, Move::Onto(&surfaces));
        b.set_editing_enabled(editing);
        b.refresh_cached_topology();
        r
    }

    /// Move Draft faces onto their new surfaces. A certified capped-cylinder
    /// rim transition is rebuilt by slicing instead of extending the old corner.
    ///
    /// (not in the fork, #32349) A draft that refuses is made again from the body as it was,
    /// with the plain pockets opening on a face beside the drafted faces filled first and cut
    /// again after ([`pockets`]): drafted faces leaning in past such a pocket's walls close off
    /// the face it opens on, which the local operation cannot take away. That failing too,
    /// the first refusal stands.
    ///
    /// # Errors
    ///
    /// The selected route's error, or a reach refusal if slicing cannot preserve
    /// the input face ancestry and the neutral chord.
    fn move_draft_onto(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        surfaces: Vec<Surface>,
    ) -> Result<()> {
        // without a pocket to fill, the draft as it always was (and the body as it came in on
        // an error, untouched)
        let tol = b.tolerance();
        let pockets = match Self::closed_pockets(k, b, faces, tol) {
            Ok(found) => !found.is_empty(),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => false,
        };
        if !pockets {
            return self.move_draft_onto_once(k, b, faces, surfaces);
        }
        let tried = b.with_rollback(
            |b| self.move_draft_onto_once(k, b, faces, surfaces.clone()),
            Result::is_ok,
        );
        let first = match tried {
            Ok(()) => return Ok(()),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(e) => e,
        };
        let (refusal, reason, followed) = (self.refusal, self.reason.clone(), self.followed);
        self.refusal = OffsetFacesRefusal::None;
        self.reason.clear();
        self.followed = 0;
        match b.with_rollback(
            |b| self.draft_without_pockets(k, b, faces, &surfaces, tol),
            Result::is_ok,
        ) {
            Ok(()) => Ok(()),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => {
                self.refusal = refusal;
                self.reason = reason;
                self.followed = followed;
                Err(first)
            }
        }
    }

    /// [`Self::move_draft_onto`] once, the pockets left as they are: one plane face with a
    /// certified rim transition by slicing ([`draft_rim`]), any other by [`Self::move_onto`].
    ///
    /// # Errors
    ///
    /// Those of [`Self::move_draft_onto`].
    fn move_draft_onto_once(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        surfaces: Vec<Surface>,
    ) -> Result<()> {
        let ([face], [surface]) = (faces, surfaces.as_slice()) else {
            return self.move_onto(k, b, faces, surfaces);
        };
        let SurfaceKind::Plane(plane) = surface.kind() else {
            return self.move_onto(k, b, faces, surfaces);
        };
        self.refusal = OffsetFacesRefusal::None;
        self.reason.clear();
        self.followed = 0;
        let point = plane.position().origin();
        let Some(plan) = draft_rim(k, b, *face, point, plane.evaluate_normal())? else {
            return self.move_onto(k, b, faces, surfaces);
        };
        let definition = match surface.procedural_blend() {
            Some(crate::surface::procedural_blend::BlendRef::Draft { draft, .. }) => Some(draft),
            _ => None,
        };
        apply_draft_rim(k, b, *face, point, plan, definition)
    }

    /// [`Self::move_onto`] with `feature`, which the move passes whole
    /// ([`passed_features`]), taken off first and left off: its faces defeatured, the void
    /// filled by its neighbours run on across it ([`RebuildBrepType::ExtendSurface`]), the
    /// patches run into the faces they continue ([`remove_patch_rims`]), and the move made
    /// on what is left, the moved faces found again by their marks. Each pass takes a
    /// feature's faces out, so the faces left are fewer each time.
    ///
    /// # Errors
    ///
    /// `SM_ERR` with [`OffsetFacesRefusal::Unsupported`] for a feature that does not come
    /// off, or leaves no fewer faces; a defect for a moved face that names no surface; those
    /// of the move.
    fn move_onto_past(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        surfaces: &[Surface],
        feature: &[FaceId],
    ) -> Result<()> {
        for (i, &f) in faces.iter().enumerate() {
            FollowedBlendMark::add(b, Some(EntityRef::Face(f)), MARK_MOVED)?;
            FollowedBlendMark::add(b, Some(EntityRef::Face(f)), onto_code(i))?;
        }
        let before = crate::topology::brep::p1::faces(b, None)?;
        let editing = b.editing_enabled();
        b.set_editing_enabled(true);
        let made = defeature_and_rebuild(
            k,
            b,
            feature,
            RebuildBrepType::ExtendSurface,
            RebuildBrepType::PlanarCap,
        );
        let taken = match made {
            Ok(Some(_)) => {
                b.refresh_cached_topology();
                let (patches, supports): (Vec<FaceId>, Vec<FaceId>) =
                    crate::topology::brep::p1::faces(b, None)?
                        .into_iter()
                        .partition(|f| !before.contains(f) || feature.contains(f));
                let rims = remove_patch_rims(k, b, &supports, &patches);
                b.refresh_cached_topology();
                rims.map(|()| true)
            }
            Ok(None) => Ok(false),
            Err(e) => Err(e),
        };
        b.set_editing_enabled(editing);
        let left = crate::topology::brep::p1::faces(b, None)?;
        match taken {
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Ok(true) if left.len() < before.len() => {}
            r => {
                return Err(self.refuse_after(
                    OffsetFacesRefusal::Unsupported,
                    "a feature the move passes whole could not be taken off",
                    None,
                    r.err(),
                ));
            }
        }
        // the moved faces again, each with its surface
        let mut moved = Vec::new();
        let mut onto = Vec::new();
        for f in left {
            let e = Some(EntityRef::Face(f));
            if !FollowedBlendMark::has(b, e, MARK_MOVED) {
                continue;
            }
            let surface = surfaces
                .iter()
                .enumerate()
                .find(|(i, _)| FollowedBlendMark::has(b, e, onto_code(*i)))
                .map(|(_, s)| s.clone())
                .ok_or_else(|| defect(MOVED_FACE_WITHOUT_SURFACE, SM_ERR))?;
            // Removing a passed feature can extend `f` past its pre-defeature UV domain; rebuild
            // a drafted replacement surface from the extended face so `local_operation` does not
            // clamp the lifted loop back to the pre-defeature boundary (#33411).
            let surface = match surface.procedural_blend() {
                Some(crate::surface::procedural_blend::BlendRef::Draft { draft, .. }) => {
                    match crate::offset::draft::draft_surface(k, b, f, draft.draft())? {
                        Ok(redrafted) => redrafted,
                        Err(why) => {
                            FollowedBlendMark::remove_from_topology(b)?;
                            b.refresh_cached_topology();
                            return Err(self.refuse_after(
                                OffsetFacesRefusal::Unsupported,
                                "a drafted face's surface could not be rebuilt after taking off a passed feature",
                                Some(&format!("{why:?}")),
                                None,
                            ));
                        }
                    }
                }
                _ => surface,
            };
            moved.push(f);
            onto.push(surface);
        }
        FollowedBlendMark::remove_from_topology(b)?;
        b.refresh_cached_topology();
        self.move_onto(k, b, &moved, onto)
    }

    /// [`Self::move_onto`] with `features` taken off first and put back after
    /// ([`Self::move_without_features`]), each moved face `faces[i]` marked to go onto
    /// `surfaces[i]`, editing enabled for the call.
    ///
    /// # Errors
    ///
    /// Those of [`Self::move_without_features`] and of the marks.
    fn move_onto_without(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        surfaces: &[Surface],
        features: &[(Vec<FaceId>, Standing)],
        tol: f64,
    ) -> Result<()> {
        for (i, &f) in faces.iter().enumerate() {
            FollowedBlendMark::add(b, Some(EntityRef::Face(f)), MARK_MOVED)?;
            FollowedBlendMark::add(b, Some(EntityRef::Face(f)), onto_code(i))?;
        }
        let editing = b.editing_enabled();
        b.set_editing_enabled(true);
        let r = self.move_without_features(k, b, features, Move::Onto(surfaces), None, tol);
        b.set_editing_enabled(editing);
        b.refresh_cached_topology();
        r
    }

    /// Step 4 of [`Self::move_onto`]: each face marked [`MARK_MOVED`] (the moved faces, or
    /// the pieces of them that taking the blends off left) moved onto the surface its
    /// [`MARK_ONTO`] code names, by the local operation.
    ///
    /// # Errors
    ///
    /// A defect for a moved face that names no surface; those of the local operation.
    fn move_marked_onto(k: &mut Kernel, b: &mut Brep, surfaces: &[Surface]) -> Result<()> {
        let mut faces = Vec::new();
        let mut codes = Vec::new();
        for f in crate::topology::brep::p1::faces(b, None)? {
            let e = Some(EntityRef::Face(f));
            if !FollowedBlendMark::has(b, e, MARK_MOVED) {
                continue;
            }
            let i = (0..surfaces.len())
                .find(|&i| FollowedBlendMark::has(b, e, onto_code(i)))
                .ok_or_else(|| defect(MOVED_FACE_WITHOUT_SURFACE, SM_ERR))?;
            faces.push(f);
            codes.push(i);
        }
        // each surface continued over all the pieces that go onto it
        let mut continued = Vec::new();
        for (i, s) in surfaces.iter().enumerate() {
            let pieces: Vec<FaceId> = faces
                .iter()
                .zip(&codes)
                .filter(|&(_, &c)| c == i)
                .map(|(&f, _)| f)
                .collect();
            continued.push(continued_as_far(k, b, &pieces, s)?);
        }
        let onto = codes
            .iter()
            .map(|&i| {
                continued
                    .get(i)
                    .cloned()
                    .ok_or_else(|| defect(MOVED_FACE_WITHOUT_SURFACE, SM_ERR))
            })
            .collect::<Result<Vec<_>>>()?;
        local_operation_simple(k, b, &faces, onto)
    }

    fn offset_faces_editing(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        distance: f64,
    ) -> Result<()> {
        let tol = b.tolerance();
        // A circular thread end can retain its round directly on the two
        // supporting surfaces. Its trimmed faces need not be taken off first.
        let mut picked_round = false;
        let mut picked_screw = false;
        for &face in faces {
            if let Some(surface) = b.face(face)?.surface.as_ref() {
                picked_screw |= surface.kept_sweep().is_some();
                picked_round |=
                    crate::surface::procedural_blend::exact::circle_round_torus(surface)?.is_some();
            }
        }
        if picked_round
            && picked_screw
            && self.try_prepared_screw_offset(k, b, faces, distance, tol)?
        {
            return Ok(());
        }

        // (not in the fork, solidcraft#23043) a picked face that is a clean round is no face
        // to move: it is taken off and put back at a new radius; every other picked face moves
        let (picked, faces) = self.picked_rounds(k, b, faces, distance, tol)?;
        let faces = faces.as_slice();

        // The faces to move, marked: taking blends off can replace a face by another
        // piece of it.
        for &f in faces {
            FollowedBlendMark::add(b, Some(EntityRef::Face(f)), MARK_MOVED)?;
        }
        let how = if faces.is_empty() {
            Move::Nowhere
        } else {
            Move::By { distance, tol }
        };

        // (not in the fork, #22810) features standing on the blends come off first, and
        // back on after; the picked rounds marked, as taking a feature off can replace a
        // face, and found again once the features are off
        let features = self.standing_features(k, b, faces, tol, StandsOn::Moved)?;
        if !features.is_empty() {
            for round in &picked {
                FollowedBlendMark::add(b, round.blend.map(EntityRef::Face), MARK_PICKED)?;
            }
            let rounds = (!picked.is_empty()).then_some(distance);
            return self.move_without_features(k, b, &features, how, rounds, tol);
        }

        // (not in the fork, #24675) with a plain hole opening on a moved plane, a move that
        // refuses is made again from the body as it was, the holes filled first and drilled
        // again after (`holes`); that failing too, the first refusal stands. (Not with a
        // picked round, solidcraft#23043: the move without holes knows no picked rounds.)
        if picked.is_empty() && !Self::plain_holes(k, b, faces, tol)?.is_empty() {
            let kept = crate::boolean::merge::p3::copy_brep(k, b, None, None, true, true)?;
            let blends = self.collect(k, b, faces, tol)?;
            let first = match self.follow(k, b, blends, Move::By { distance, tol }) {
                Ok(()) => return Ok(()),
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(e) => e,
            };
            let (refusal, reason, followed) = (self.refusal, self.reason.clone(), self.followed);
            crate::topology::brep::p10::remove_all_topology(k, b)?;
            b.refresh_cached_topology();
            crate::boolean::merge::p3::combine_brep(k, b, &kept, None, None, true)?;
            b.refresh_cached_topology();
            self.refusal = OffsetFacesRefusal::None;
            self.reason.clear();
            return match self.move_without_holes(k, b, distance, tol) {
                Ok(()) => Ok(()),
                Err(e) if e.is_unported_or_cancelled() => Err(e),
                Err(_) => {
                    self.refusal = refusal;
                    self.reason = reason;
                    self.followed = followed;
                    Err(first)
                }
            };
        }

        // 1. The blends that follow, and the picked rounds.
        self.follow_with_picked(k, b, faces, picked, how, tol)
    }

    /// Steps 1 to 6 for the moved `faces` and the `picked` rounds
    /// ([`Self::picked_rounds`]): the blends that follow the faces, and the picked rounds at
    /// their new radii (a picked round beside a moved face follows it too, at its new
    /// radius) with the rounds at their ends ([`Self::with_rounds_at_their_ends`]), taken off
    /// and put back about the move `how`.
    ///
    /// # Errors
    ///
    /// Those of [`Self::collect`], [`Self::with_rounds_at_their_ends`] and [`Self::follow`].
    fn follow_with_picked(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
        picked: Vec<Followed>,
        how: Move<'_>,
        tol: f64,
    ) -> Result<()> {
        let mut blends = self.collect(k, b, faces, tol)?;
        blends.retain(|x| !picked.iter().any(|p| p.blend == x.blend));
        let first_picked = blends.len();
        blends.extend(picked);
        self.with_rounds_at_their_ends(k, b, &mut blends, first_picked, faces, tol)?;
        self.followed = blends.len();
        if blends.is_empty() {
            return self.follow(k, b, blends, how);
        }
        // (not in the fork) a move whose sharp edges cut into the rounds behind them (a bend's
        // outside round, the wall thinner than its inside round's corner reaches) is made
        // again with those rounds off too; that failing too, the first refusal stands
        let again = blends.clone();
        let first = match b.with_rollback(|b| self.follow(k, b, blends, how), Result::is_ok) {
            Err(e) if loops_crossed(&e) && !e.is_unported_or_cancelled() => e,
            r => return r,
        };
        let (refusal, reason, followed) = (self.refusal, self.reason.clone(), self.followed);
        self.refusal = OffsetFacesRefusal::None;
        self.reason.clear();
        let second = match Self::rounds_behind(k, b, &again, faces, tol) {
            Ok(behind) if behind.is_empty() => {
                return self.stand_by(first, refusal, reason, followed)
            }
            Ok(behind) => {
                let mut all = again;
                self.behind_from = Some(all.len());
                all.extend(behind);
                self.followed = all.len();
                let r = self.follow(k, b, all, how);
                self.behind_from = None;
                r
            }
            Err(e) => Err(e),
        };
        match second {
            Err(e) if !e.is_unported_or_cancelled() => {
                self.stand_by(first, refusal, reason, followed)
            }
            r => r,
        }
    }

    /// Steps 2 to 6 for the blends `blends` that follow the faces marked [`MARK_MOVED`],
    /// step 4 the move `how`; every mark removed at the end ([`Self::follow_once`]).
    ///
    /// (not in the fork, tangency-labs/solidcraft#36575) A move refused after the plain join of
    /// the faces extended over the mitred blends is made again from the body as it was with the
    /// wider join ([`Self::take_off`]); that failing too, the first refusal stands.
    fn follow(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        blends: Vec<Followed>,
        how: Move<'_>,
    ) -> Result<()> {
        self.join_splits = false;
        self.joined_plainly = false;
        let again = blends.clone();
        let first = match b.with_rollback(|b| self.follow_once(k, b, blends, how), Result::is_ok) {
            Err(e) if self.joined_plainly && !e.is_unported_or_cancelled() => e,
            r => return r,
        };
        let (refusal, reason) = (self.refusal, self.reason.clone());
        self.refusal = OffsetFacesRefusal::None;
        self.reason.clear();
        self.join_splits = true;
        let second = self.follow_once(k, b, again, how);
        self.join_splits = false;
        match second {
            Err(e) if !e.is_unported_or_cancelled() => {
                self.refusal = refusal;
                self.reason = reason;
                Err(first)
            }
            r => r,
        }
    }

    /// One pass of [`Self::follow`].
    fn follow_once(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        mut blends: Vec<Followed>,
        how: Move<'_>,
    ) -> Result<()> {
        // 2. What each stands for, kept, and marks on the faces around it.
        self.keep_and_mark(b, &mut blends)?;
        // 3. Each taken off, its faces met at the sharp edge.
        self.take_off(k, b, &mut blends)?;
        // 4. The faces moved.
        match how {
            Move::By { distance, tol } => self.move_faces(k, b, distance, tol)?,
            Move::Onto(surfaces) => Self::move_marked_onto(k, b, surfaces)?,
            Move::Nowhere => {}
        }
        if blends.is_empty() {
            return FollowedBlendMark::remove_from_topology(b);
        }
        // 5. The sharp edges blended again, all in one call.
        self.reblend(k, b, &blends)?;
        // 6. The new blend faces stand for the blends they replace.
        Self::restore(b, &blends)?;
        FollowedBlendMark::remove_from_topology(b)
    }
}

/// Methods of [`OffsetFacesExecutive`] that need more than its own crate has.
pub trait OffsetFacesExecutiveInOffset3Part3: Sized {
    fn move_without_features(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        features: &[(Vec<FaceId>, Standing)],
        how: Move<'_>,
        rounds: Option<f64>,
        tol: f64,
    ) -> Result<()>;
}

impl OffsetFacesExecutiveInOffset3Part3 for OffsetFacesExecutive {
    /// (not in the fork, #22810) [`Self::offset_faces`] or [`Self::move_onto`] (step 4 the
    /// move `how`) where features stand on the moved faces' blends
    /// ([`Self::standing_features`]): each feature taken off, its footprint capped with the
    /// plane it stands on on both sides ([`defeature_and_rebuild`]), the cap of the body run
    /// into the face it stands on ([`remove_patch_rims`]); the faces moved with their blends
    /// as without the features; and each feature joined back on, its underside moved with the
    /// face it stands on when that face moved, where it was when the face stays (#24990). That
    /// is the body as modelled with the blends before the features: a blend put back by the
    /// fillet with a feature standing in its band would have the feature's wall cut it, where
    /// the feature overhangs it. With `rounds`, the distance of [`Self::offset_faces`], the
    /// faces marked [`MARK_PICKED`] are the picked rounds (solidcraft#23043): found again
    /// once the features are off ([`Self::picked_rounds`]) and put back at their new radii
    /// with the blends that follow.
    ///
    /// # Errors
    ///
    /// `SM_ERR` with [`OffsetFacesRefusal::Unsupported`] for a feature that does not come
    /// off, whose cap does not run into the face it stands on, whose underside does not move
    /// or that does not join back on, or for picked rounds no longer found rounds with the
    /// features off; the refusals and errors of the move.
    fn move_without_features(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        features: &[(Vec<FaceId>, Standing)],
        how: Move<'_>,
        rounds: Option<f64>,
        tol: f64,
    ) -> Result<()> {
        // the faces that stay with a feature on them, marked: taking a feature off can
        // replace the face by another piece of it
        for (_, standing) in features {
            if let Some(stays) = standing.stays {
                FollowedBlendMark::add(b, Some(EntityRef::Face(stays)), MARK_STANDS)?;
            }
        }
        let mut taken: Vec<(Brep, Standing)> = Vec::new();
        for (feature, standing) in features {
            let before = crate::topology::brep::p1::faces(b, None)?;
            let made = match defeature_and_rebuild(
                k,
                b,
                feature,
                RebuildBrepType::PlanarCap,
                RebuildBrepType::PlanarCap,
            ) {
                Ok(Some(made)) => made,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                r => {
                    return Err(self.refuse_after(
                        OffsetFacesRefusal::Unsupported,
                        "a feature standing on a blend on a moved face could not be taken off",
                        None,
                        r.err(),
                    ));
                }
            };
            b.refresh_cached_topology();
            // the face it stands on run on across the footprint: the cap's rim taken out
            let (caps, supports): (Vec<FaceId>, Vec<FaceId>) =
                crate::topology::brep::p1::faces(b, None)?
                    .into_iter()
                    .partition(|f| !before.contains(f) || feature.contains(f));
            remove_patch_rims(k, b, &supports, &caps)?;
            b.refresh_cached_topology();
            let stands_on = if standing.stays.is_some() {
                MARK_STANDS
            } else {
                MARK_MOVED
            };
            for f in crate::topology::brep::p1::faces(b, None)? {
                if caps.contains(&f)
                    && !FollowedBlendMark::has(b, Some(EntityRef::Face(f)), stands_on)
                {
                    return Err(self.refuse(
                        OffsetFacesRefusal::Unsupported,
                        "a feature standing on a blend on a moved face came off leaving its footprint apart from the face it stands on",
                        None,
                    ));
                }
            }
            taken.push((made, *standing));
        }

        // the faces moved, their blends following, and the picked rounds put back at their
        // new radii, as without the features
        let moved = marked_moved(b)?;
        let picked = match rounds {
            Some(distance) => {
                let marked: Vec<FaceId> = crate::topology::brep::p1::faces(b, None)?
                    .into_iter()
                    .filter(|&f| FollowedBlendMark::has(b, Some(EntityRef::Face(f)), MARK_PICKED))
                    .collect();
                let (picked, others) = self.picked_rounds(k, b, &marked, distance, tol)?;
                if marked.is_empty() || !others.is_empty() {
                    return Err(self.refuse(
                        OffsetFacesRefusal::Unsupported,
                        "a picked round is no round once the features standing beside the moved faces are off",
                        None,
                    ));
                }
                picked
            }
            None => Vec::new(),
        };
        self.follow_with_picked(k, b, &moved, picked, how, tol)?;

        for (mut made, standing) in taken {
            FollowedBlendMark::remove_from_topology(&mut made)?;
            made.refresh_cached_topology();
            // its underside, one face on the plane it stands on
            let bottom = self.underside(k, &mut made, standing.plane, tol)?;
            if standing.stays.is_none() {
                // moved with that plane
                let Move::By { distance, .. } = how else {
                    // (a move onto given surfaces looks only for features on faces that stay)
                    return Err(self.refuse(
                        OffsetFacesRefusal::Unsupported,
                        "a feature standing on a blend on a moved face cannot move onto the face's new surface",
                        None,
                    ));
                };
                // (its underside faces the other way: moved by the opposite distance)
                let mut under = OffsetFacesExecutive::new();
                if let Err(e) = under.offset_faces(k, &mut made, &[bottom], -distance) {
                    if e.is_unported_or_cancelled() {
                        return Err(e);
                    }
                    return Err(self.refuse_after(
                        OffsetFacesRefusal::Unsupported,
                        "a feature standing on a blend on a moved face could not move with the face",
                        None,
                        Some(e),
                    ));
                }
            }
            let body = std::mem::take(b);
            *b = match boolean_union(k, body, made) {
                Ok(joined) => joined,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(e) => {
                    return Err(self.refuse_after(
                        OffsetFacesRefusal::Unsupported,
                        "a feature standing on a blend on a moved face could not be joined back on",
                        None,
                        Some(e),
                    ));
                }
            };
            b.refresh_cached_topology();
            if !crate::topology::brep::p2::is_manifold_solid(b)? {
                return Err(self.refuse(
                    OffsetFacesRefusal::Unsupported,
                    "a feature standing on a blend on a moved face, joined back on, left no closed solid",
                    None,
                ));
            }
        }
        Ok(())
    }
}
