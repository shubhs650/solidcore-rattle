// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A round turning at its radius law's corners, split there on the live session (not
//! upstream): the fork's `SmFilletExecutive::NoteRadiusCornerSurfaces`,
//! `SplitFilletFacesAtRadiusCorners` and `sm_ReplaceIsoCrvOnSurf`
//! (`source/SMLib/src/SmFilletExecutive.cpp`, tangency-labs/smlib@6eecf04, with 58d03ef's
//! copy of the pieces; WR-685's law-corner addendum, #2273).
//!
//! The circular section skins a round whose radius law has a corner piece by piece and
//! joins the pieces C0 there ([`crate::blend::fillet_standard_solver::p1::CircularCrossSectionFsg::piecewise_surface`]);
//! SMLib's check refuses a face (and the edges round it) with such a kink inside. The
//! merge gives the target copies of the fillet faces and drops the fillet B-rep, so the
//! surfaces are noted before it (with the pieces kept for them, where a corner dips or
//! peaks) and found again after it by their equality: each face on one is split at its
//! law's corners, its surface cut back to the side it lies on, and the new edges
//! along the turn given the iso curve of the surface they lie on, exactly. Where a corner
//! dips or peaks, the faces are then rebuilt as the union of the balls (`BuildLawCorners`,
//! 7babe17 with 62fcc82 and 58d03ef): each side its exact piece, the corner ball's zone a
//! face of its own at a dip, the sides ending on their crossing at a peak.
//!
//! | Rust | Fork |
//! |------|------|
//! | `FilletSession::note_radius_corner_surfaces` (crate) | `SmFilletExecutive::NoteRadiusCornerSurfaces` |
//! | `FilletSession::split_fillet_faces_at_radius_corners` (crate) | `SmFilletExecutive::SplitFilletFacesAtRadiusCorners` |
//! | `FilletSession::build_law_corners` (private) | `SmFilletExecutive::BuildLawCorners` |
//! | `replace_iso_crv_on_surf` (private) | `sm_ReplaceIsoCrvOnSurf` |
//! | `faces_of_pieces` (private) | `sm_PieceOfFace`, in `BuildLawCorners`' two loops |
//! | `edge_between` (private) | `sm_EdgeBetween` |
//!
//! Deviations: the noted copies and their pieces are one list
//! (`m_vRadiusCornerSurfaces`, `m_vRadiusCornerPieces`), owned by the session and emptied
//! by the split. Not the fork's (#22141): a round is noted where pieces are kept for it,
//! and its faces split at the pieces' joints, the law's corners exactly, where the fork
//! splits them at the C0 knots its continuity search finds
//! (`SmBrep::SubdivideFaceAtDiscontinuities`). That search samples the surface and takes a
//! kink whose normals are within one degree for G1; both sides of a law corner touch the
//! corner ball, so their normals there differ only by the angle between the two touch
//! circles, and a corner where the law's slope jumps a little was missed: one face turning
//! inside, its exact pieces dropped. Not the fork's (#16651): a chamfer by its definition whose chord creases
//! where a foot crosses a face's G1-only knot line
//! ([`crate::surface::procedural_blend::ProceduralBlend::chord_creases`]) is noted too,
//! with those knots, and split at them alone; each side keeps the definition, its net
//! trimmed to the side. The split's loop passes over a face the rebuild of an earlier one removed
//! (the fork's list would hold a deleted face there). With `Kernel::blend_face_log` on, a
//! dip's zone is marked as a corner ball's patch (#2489; not the fork's). Not the fork's
//! (not #16651's either): a round whose rails turn at a station of its net
//! ([`crate::surface::procedural_blend::ProceduralBlend::rail_creases`]) is noted too, but
//! split only in a body the solid check refuses for kinks alone, and only where the split makes
//! it pass (`split_at_rail_creases`): a round it takes whole stays whole, as does one the split
//! cannot take. Not the fork's
//! (#22021): a dip's zone is made through its circles' points taken onto the corner ball's
//! sphere, so that it lies on the sphere its definition names. No recursion.
pub(crate) use ::solidcore_blend5::blend::fillet_executive::session::law_corners::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::trim_at_creases::with_target_env_of;
use super::{FilletSession, SolverObject};
use crate::blend::definition_check::{BlendFaceKind, CornerKind};
use crate::blend::fillet_corner::p1::nurbs_curve;
use crate::blend::law_corners::{
    curve_between, find_law_corner_pieces, sphere_zone, LawCornerKind, LawCornerPieces,
};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, LawCornerSearch};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1::faces as brep_faces;
use crate::topology::brep::p2::OldSurface;
use crate::topology::brep::p3::brep_copy;
use crate::topology::brep::p3::{self, orient_trimmed_surfaces};
use crate::topology::brep::p4::stitch_faces;
use crate::topology::brep::p7::{make_face_with_curves, unstitch, FaceCurvesInput};
use crate::topology::brep::{outward_solid_failure, solid_allowing_kinks_failure, SolidTest};
use crate::topology::edge::{self, NotificationStores};
use crate::topology::face::p1::{calculate_uv_domain_from_uv_trim_curves, shrink_geometry};
use crate::topology::topology_traverser::Marks;
use crate::topology::vertex;
use crate::topology::{Brep, EdgeId, FaceId};

impl FilletSession<'_> {
    /// `NoteRadiusCornerSurfaces` (the fork's 6eecf04, 58d03ef): copies of the fillet
    /// surfaces of the solvers whose radius has a corner, those skinned piece by piece
    /// (matched to their kept pieces by their corners, [`find_law_corner_pieces`]), each
    /// with the corners as the knots to split it at (#22141) and a copy of its pieces where
    /// a corner dips or peaks.
    ///
    /// # Errors
    ///
    /// Those of the solvers' corners, the geometries' surfaces and the pieces' match.
    pub(super) fn note_radius_corner_surfaces(&mut self, k: &Kernel) -> Result<()> {
        let mut noted = Vec::new();
        for index in 0..self.objects.solvers.len() {
            // `GetRadiusCornerParameters` (virtual): the variable radius solver's
            let geoms = match self.objects.solvers.get(index).and_then(Option::as_ref) {
                Some(SolverObject::VariableRadius(vr)) => {
                    if vr.radius_corner_parameters()?.is_empty() {
                        continue;
                    }
                    vr.curve_based.solver.fillet_geoms()
                }
                _ => continue,
            };
            for geom in geoms {
                // (the surface is the intermediate body's face's by now)
                let Some(surface) = self.objects.fillet_surface(geom)? else {
                    continue;
                };
                let copy = surface.clone();
                // the pieces kept with the same corners: the surface turns at their joints
                let base = self
                    .objects
                    .solvers
                    .get_mut(index)
                    .and_then(Option::as_mut)
                    .ok_or_else(|| {
                        defect(
                            "a solver whose fillet surfaces are noted at their law corners is \
                             gone: it was read at the same index just before",
                            SM_ERR_NULL_POINTER,
                        )
                    })?
                    .base_mut();
                let Some(kept) = find_law_corner_pieces(k, &mut base.law_corner_pieces, &copy)?
                    .and_then(|i| base.law_corner_pieces.get(i))
                else {
                    // (skinned whole: no corner inside it)
                    continue;
                };
                noted.push(RadiusCornerSurface {
                    surface: copy,
                    knots: (kept.corner_knots(), Vec::new()),
                    // the exact round where a law corner dips or peaks
                    pieces: kept.has_dip_or_peak().then(|| kept.clone()),
                    noted_for: NotedFor::LawCorners,
                });
            }
        }
        // (not the fork's, #16651) a chamfer by its definition whose feet's s-derivatives
        // jump where a face is only G1 creases along the chord there
        // ([`ProceduralBlend::chord_creases`]): its face is split there as at a radius
        // corner, each side keeping the definition (the net trimmed to it)
        for index in 0..self.objects.solvers.len() {
            let geoms = match self.objects.solvers.get(index).and_then(Option::as_ref) {
                Some(SolverObject::VariableRadius(_)) | None => continue,
                Some(solver) => solver.base().fillet_geoms(),
            };
            for geom in geoms {
                let Some(surface) = self.objects.fillet_surface(geom)? else {
                    continue;
                };
                let SurfaceKind::ProceduralBlend(pb) = surface.kind() else {
                    continue;
                };
                // a chamfer at its chord's creases; a round where a rail turns at a station
                // of its net (a tangent chain's vertex where its edges meet at a small angle)
                let (creases, noted_for) = if pb.chamfer().is_some() {
                    (pb.chord_creases()?, NotedFor::ChordCreases)
                } else {
                    match pb.rail_creases() {
                        Ok(creases) => (creases, NotedFor::RailCreases),
                        Err(e) if e.is_cancelled() => return Err(e),
                        // a net its creases are not read on is left whole
                        Err(_) => continue,
                    }
                };
                if creases.0.is_empty() && creases.1.is_empty() {
                    continue;
                }
                noted.push(RadiusCornerSurface {
                    surface: surface.clone(),
                    pieces: None,
                    knots: creases,
                    noted_for,
                });
            }
        }
        self.objects.radius_corner_surfaces.extend(noted);
        Ok(())
    }

    /// `SplitFilletFacesAtRadiusCorners` (the fork's 6eecf04): each face of the target on
    /// a surface noted by [`Self::note_radius_corner_surfaces`] split at its noted knots
    /// (the fork's `SmBrep::SubdivideFaceAtDiscontinuities` at the surface's C0 knots; here
    /// the law's corners exactly, #22141), each resulting face's surface cut
    /// at the turns to the side the face lies on and the face shrunk back to it, and the
    /// split's edges given the iso curves they lie along. Empties the noted list.
    ///
    /// # Errors
    ///
    /// Those of the surface equality, the split, the knot search, the trims, the shrink and
    /// the curve replacement.
    pub(super) fn split_fillet_faces_at_radius_corners(&mut self, k: &mut Kernel) -> Result<()> {
        crate::profile::profile_scope!(k, "blend::session::split_at_radius_corners");
        let noted = std::mem::take(&mut self.objects.radius_corner_surfaces);
        if noted.is_empty() {
            return Ok(());
        }
        // the keys a caller-named target recorded before the split name its entities
        // afterwards; the split's new edge curves are named by the session's identity, as
        // the merge's are, and rebound to the target's naming after it (as `merge_fillet`
        // does, tangency-labs/solidcore#423), also after an error
        let recorded = self.objects.target.geometry_owner_keys().clone();
        let (rails, noted): (Vec<_>, Vec<_>) = noted
            .into_iter()
            .partition(|n| n.noted_for == NotedFor::RailCreases);
        let result = self
            .split_noted_faces(k, &noted)
            .and_then(|()| self.split_at_rail_creases(k, &rails));
        let naming = self.objects.target.naming();
        let serial = self.objects.target_serial;
        let session_owner = |e| p3::topology_ref(serial, e);
        let restored =
            super::piecewise::normalize_session_owners(self.objects.target, session_owner, |e| {
                super::piecewise::naming_owner(naming, recorded.get(&e).copied(), e)
                    .unwrap_or_else(|| session_owner(e))
            });
        result.and(restored)
    }

    /// Splits the rounds noted at their rail creases (`rails`), where the target is a solid
    /// but for kinks (its check refuses it for them alone, [`solid_but_for_kinks`]) and the
    /// split makes it pass. A kink is no fault of a round's shape, only of one edge or face
    /// holding it, so a round in a body the check takes, and one in a body it refuses for more
    /// than kinks (or that had them already), stays whole, as it does where the split fails.
    ///
    /// # Errors
    ///
    /// Those of the snapshot, and a cancellation.
    fn split_at_rail_creases(
        &mut self,
        k: &mut Kernel,
        rails: &[RadiusCornerSurface],
    ) -> Result<()> {
        if rails.is_empty() || !solid_but_for_kinks(k, self.objects.target)? {
            return Ok(());
        }
        let whole = self.objects.target.snapshot()?;
        let attributes = self.objects.attributes.clone();
        let split = self
            .split_noted_faces(k, rails)
            .and_then(|()| passes_solid_check(k, self.objects.target));
        if !matches!(split, Ok(true)) {
            self.objects.target.restore(whole);
            self.objects.attributes = attributes;
        }
        match split {
            Err(e) if e.is_cancelled() => Err(e),
            Ok(_) | Err(_) => Ok(()),
        }
    }

    /// The body of [`Self::split_fillet_faces_at_radius_corners`] on the noted surfaces.
    fn split_noted_faces(&mut self, k: &mut Kernel, noted: &[RadiusCornerSurface]) -> Result<()> {
        let serial = self.objects.target_serial;
        let mut found = vec![false; noted.len()];
        let key_of = move |entity| p3::topology_ref(serial, entity);
        for face in brep_faces(self.objects.target, None)? {
            // (a face of a round rebuilt at its law's corners below is gone)
            if !self.objects.target.face_list().contains(&face) {
                continue;
            }
            // the merge gives the target an exact copy of each fillet surface
            let Some(surface) = crate::topology::face::p2::surface(self.objects.target, face)?
            else {
                continue;
            };
            let mut fillet = None;
            for (index, entry) in noted.iter().enumerate() {
                // (one noted at its creases, #16651, by its net and definition too: only
                // those, a round noted at its law's corners is matched as before)
                if entry.surface.approx_eq(k, surface)?
                    || (entry.noted_for != NotedFor::LawCorners
                        && same_procedural_blend(k, &entry.surface, surface)?)
                {
                    fillet = Some(index);
                    break;
                }
            }
            let Some(index) = fillet else {
                continue;
            };
            if let Some(slot) = found.get_mut(index) {
                *slot = true;
            }
            let Some(entry) = noted.get(index) else {
                continue;
            };
            let (u_knots, v_knots) = &entry.knots;
            let mut pieces = with_target_env_of(&mut self.objects, k, |k, b, env, _| {
                let key_of = env.key_of;
                let curve_ref = |e: EdgeId, kind: i64| ObjectRef {
                    key: key_of(EntityRef::Edge(e)).key,
                    type_code: kind,
                };
                crate::topology::brep::p10::subdivide_face_at_knots(
                    k, b, env, &curve_ref, face, u_knots, v_knots,
                )
            })?;
            if !pieces.contains(&face) {
                pieces.push(face);
            }
            // Each face's surface is cut at the turns to the side the face lies on, so the
            // turn is its boundary, then back to the face (whose trims end within tolerance
            // of the turn).
            let target = &mut *self.objects.target;
            for &piece in &pieces {
                let bx =
                    calculate_uv_domain_from_uv_trim_curves(k, target, piece, true, false, false)?
                        .domain;
                let mid = bx.mid();
                let surface = crate::topology::face::p2::surface(target, piece)?
                    .ok_or_else(|| defect(SPLIT_FACE_SURFACE, SM_ERR_NULL_POINTER))?;
                let domain = surface.natural_uv_domain_with_nurb(k)?;
                let (mut lo, mut hi) = (domain.min(), domain.max());
                for &knot in u_knots {
                    if knot <= lo.x || knot >= hi.x {
                        continue;
                    }
                    if knot < mid.x {
                        lo.x = knot;
                    } else {
                        hi.x = knot;
                    }
                }
                for &knot in v_knots {
                    if knot <= lo.y || knot >= hi.y {
                        continue;
                    }
                    if knot < mid.y {
                        lo.y = knot;
                    } else {
                        hi.y = knot;
                    }
                }
                let mut side = Extent2d::from_bounds(lo.x, lo.y, hi.x, hi.y);
                if side != domain {
                    target
                        .face_mut(piece)?
                        .surface
                        .as_mut()
                        .ok_or_else(|| defect(SPLIT_FACE_SURFACE, SM_ERR_NULL_POINTER))?
                        .trim_with_domain(k, &mut side)?;
                }
                shrink_geometry(k, target, piece, &key_of)?;
            }

            // The split's edges lie along iso lines of the surface as it was, as curves on
            // that surface (with its turn inside); each becomes that iso curve itself.
            let mut edges = Vec::new();
            for &piece in &pieces {
                for e in crate::topology::face::p4::edges(target, piece, None, false, None)? {
                    if !edges.contains(&e) {
                        edges.push(e);
                    }
                }
            }
            let super::SessionObjects {
                target,
                notification_records,
                attributes,
                ..
            } = &mut self.objects;
            let mut stores = NotificationStores {
                records: notification_records,
                attributes,
                key_of: &key_of,
            };
            for e in edges {
                replace_iso_crv_on_surf(k, target, &mut stores, e)?;
            }

            // where the law dips or peaks, the exact round there (the faces are rebuilt)
            if let Some(kept) = entry.pieces.as_ref() {
                self.build_law_corners(k, &pieces, kept)?;
            }
        }
        // (#16651) a chamfer noted at its creases whose face is not found again would keep
        // its crease inside one face: the split stage failed (a typed cause), not left for
        // the check to find
        for (entry, found) in noted.iter().zip(&found) {
            if entry.noted_for == NotedFor::ChordCreases && !found {
                return Err(defect(
                    "a chamfer noted at its creases is not found again after the merge, so \
                     the split would leave its crease inside one face: the merge gives the \
                     target an exact copy of each fillet surface",
                    SM_ERR,
                ));
            }
        }
        Ok(())
    }

    /// `BuildLawCorners` (the fork's 7babe17, with 62fcc82's new faces after the unstitch
    /// and 58d03ef's corner edge tolerances): the exact round at the corners of a radius
    /// law where it dips or peaks, on `faces`, the faces of one round split there, with
    /// `kept` its exact pieces and corners.
    ///
    /// The round is the union of its balls. Each side of a corner is its own piece; the
    /// joined surface the faces were made on took one boundary row at each corner, while
    /// the sides end on the corner ball's touch circles of their own, through the same two
    /// rail points. Where the law dips the ball's sphere fills the zone between the two
    /// circles, a face of its own whose edges are the circles; where it peaks the sides run
    /// past each other and each ends on their crossing curve. The faces are unstitched,
    /// given their pieces and their corner edges, the zones added, and the lot stitched and
    /// oriented again. G1 at a dip, G0 at a peak: the shape the law's corner gives.
    ///
    /// # Errors
    ///
    /// A [`BlendFailure::Defect`] (`SM_ERR`) for pieces, corners and joined ends that do not
    /// match, for a face that is no piece's or a piece with two faces, and for lamina edges
    /// left by the stitch, and (`SM_ERR_NULL_POINTER`, the fork's `NER`) for a piece without
    /// a face or a zone face not made; [`BlendFailure::LawCornerNotFound`] for a corner whose
    /// faces share no edge or have no edge between its rail points, a peak whose pieces have
    /// no crossing between them, or a corner curve that does not run between its edge's
    /// ends; those of the steps. After the unstitch, an error leaves the round's faces
    /// unstitched, as the fork's does.
    fn build_law_corners(
        &mut self,
        k: &mut Kernel,
        faces: &[FaceId],
        kept: &LawCornerPieces,
    ) -> Result<()> {
        let count = kept.pieces.len();
        if count < 2 || kept.corners.len() + 1 != count || kept.joined_ends.len() != count {
            return Err(defect(
                "a round's law corner pieces do not match their corners: the pieces are \
                 kept with one corner between each pair and one joined end each",
                SM_ERR,
            ));
        }
        if !kept.has_dip_or_peak() {
            return Ok(());
        }
        let serial = self.objects.target_serial;
        let key_of = move |entity| p3::topology_ref(serial, entity);

        // each piece's face
        let target = &mut *self.objects.target;
        let of = faces_of_pieces(k, target, faces.iter().copied(), kept)?;

        // each corner's rail points: the ends of the edge its two faces share
        let mut tol = kept.tol_3d;
        let mut rails = Vec::new();
        // (`of` holds a face per piece, one more than the corners: each corner lies between
        // the faces of the pieces on either side)
        let sides = of.iter().zip(of.iter().skip(1));
        for (i, (corner, (&before, &after))) in kept.corners.iter().zip(sides).enumerate() {
            let mut ends = (Point3::ZERO, Point3::ZERO);
            if corner.kind != LawCornerKind::Matching {
                let mut shared = None;
                for e in face_edges(target, before)? {
                    if edge::faces(target, e, None)?.contains(&after) {
                        shared = Some(e);
                        break;
                    }
                }
                let shared = shared.ok_or_else(|| not_found(i, LawCornerSearch::SharedEdge))?;
                ends = edge_ends(target, shared)?;
                tol = tol.max(edge::tolerance(target, shared)?);
            }
            rails.push(ends);
        }

        // the faces around the round, which it is stitched back to
        let mut stitch: Vec<FaceId> = Vec::new();
        for &f in &of {
            for e in face_edges(target, f)? {
                for g in edge::faces(target, e, None)? {
                    if !faces.contains(&g) && !stitch.contains(&g) {
                        stitch.push(g);
                    }
                }
            }
        }

        // unstitch the round's faces: they are deleted and come back as new faces, which may
        // take the old ones' ids, so the new ones are those not among the faces that stayed
        let stayed: Vec<FaceId> = brep_faces(target, None)?
            .into_iter()
            .filter(|f| !of.contains(f))
            .collect();
        // (not the fork's, #2489: with the blend face log on, each new face keeps its old
        // face's mark, which the session's store holds by the old face)
        let kinds = of
            .iter()
            .map(|&f| self.target_blend_face_kind(k, f))
            .collect::<Result<Vec<_>>>()?;
        let target = &mut *self.objects.target;
        unstitch(k, target, Some(&of))?;
        let after: Vec<FaceId> = brep_faces(target, None)?
            .into_iter()
            .filter(|f| !stayed.contains(f))
            .collect();
        let of = faces_of_pieces(k, target, after.into_iter(), kept)?;
        for (&f, kind) in of.iter().zip(kinds) {
            if let Some(kind) = kind {
                self.mark_target_blend_face(k, f, kind)?;
            }
        }
        stitch.extend_from_slice(&of);

        // each corner's edges, on the face before and the face after
        let mut zones = Vec::new();
        // (a face and a piece on either side of each corner, as above)
        let sides = of.iter().zip(of.iter().skip(1));
        let side_pieces = kept.pieces.iter().zip(kept.pieces.iter().skip(1));
        for (i, (((corner, &(start, end)), (&before, &after)), (first, second))) in kept
            .corners
            .iter()
            .zip(&rails)
            .zip(sides)
            .zip(side_pieces)
            .enumerate()
        {
            if corner.kind == LawCornerKind::Matching {
                continue;
            }
            let target = &mut *self.objects.target;
            let corner_edge = || not_found(i, LawCornerSearch::CornerEdge);
            let edges = [
                edge_between(target, before, start, end, tol)?.ok_or_else(corner_edge)?,
                edge_between(target, after, start, end, tol)?.ok_or_else(corner_edge)?,
            ];

            // the curve of each side's corner edge
            let curves: [Curve; 2] = if corner.kind == LawCornerKind::Dip {
                // each side's touch circle: its piece's end section at the corner
                let section = |piece: &Surface, before: bool| -> Result<Curve> {
                    let domain = piece.natural_uv_domain_with_nurb(k)?;
                    let u = if before {
                        domain.max().x
                    } else {
                        domain.min().x
                    };
                    Ok(piece
                        .create_iso_parametric_curve(k, SurfParamType::U, u, 0.0, None, false)?
                        .curve)
                };
                [section(first, true)?, section(second, false)?]
            } else {
                // where the sides cross: the one curve from rail point to rail point
                let found = first.global_surface_intersect(
                    k,
                    &first.natural_uv_domain_with_nurb(k)?,
                    second,
                    &second.natural_uv_domain_with_nurb(k)?,
                    [true, true],
                    Some(kept.tol_3d / 4.0),
                    Some(20.0_f64.to_radians()),
                )?;
                let mut crossing = None;
                for curve in &found.curves_3d {
                    if crossing.is_some() {
                        break;
                    }
                    crossing = curve_between(k, curve, start, end, tol)?;
                }
                let crossing = crossing.ok_or_else(|| not_found(i, LawCornerSearch::Crossing))?;
                let copy = crossing.copy(k)?;
                [crossing, copy]
            };

            // each runs from its edge's start vertex to its end vertex
            {
                let super::SessionObjects {
                    target,
                    notification_records,
                    attributes,
                    ..
                } = &mut self.objects;
                let mut stores = NotificationStores {
                    records: notification_records,
                    attributes,
                    key_of: &key_of,
                };
                for (&e, curve) in edges.iter().zip(&curves) {
                    let (from, to) = edge_ends(target, e)?;
                    let oriented = curve_between(k, curve, from, to, tol)?
                        .ok_or_else(|| not_found(i, LawCornerSearch::CurveBetweenEnds))?;
                    crate::topology::brep::p2::replace_curve(k, target, e, oriented, &mut stores)?;
                }
            }
            if corner.kind != LawCornerKind::Dip {
                continue;
            }

            // the zone of the corner ball's sphere between the two circles, a face of its
            // own: the sphere through both circles, which share their ends (the rails'
            // points at the corner)
            let [first, second] = &curves;
            // (not the fork's, #22021) each point the zone is made through is taken onto the
            // corner ball's sphere along its radius: the circles are the pieces' nets' end
            // sections, which lie within the pieces' accuracy of the ball's circles, not on
            // them (a piece by its definition evaluates its net), and the zone through them
            // would lie on another sphere than the definition it keeps. Each point moves by
            // its distance from the sphere, at most that accuracy (`kept.tol_3d`, else the
            // section is not the ball's circle and the corner is refused); the zone's edges
            // take the corner's tolerance, at least that, below.
            let on_ball = |p: Point3| -> Result<Point3> {
                let d = p - corner.centre;
                let length = d.length();
                // (a NaN fails the comparison as well)
                if !(length > 0.0 && (length - corner.radius).abs() <= kept.tol_3d) {
                    return Err(defect(
                        "a dip's touch circle lies off its corner ball by more than the \
                         pieces' accuracy: each piece's end section is the ball's circle \
                         within it",
                        SM_ERR,
                    ));
                }
                Ok(corner.centre + d * (corner.radius / length))
            };
            let middle = |c: &Curve| -> Result<Point3> {
                let ivl = c.natural_interval();
                on_ball(c.evaluate_point(k, 0.5 * (ivl.min() + ivl.max()))?)
            };
            let ivl = first.natural_interval();
            let two = on_ball(first.evaluate_point(k, ivl.min())?)?;
            let one = on_ball(first.evaluate_point(k, ivl.max())?)?;
            let mut zone = Surface::from(sphere_zone(
                corner.centre,
                corner.radius,
                one,
                two,
                middle(first)?,
                middle(second)?,
            )?);
            // outer loop, counterclockwise in (u, v): up the second circle (u = 1), down the
            // first
            let mut curves_3d = Vec::new();
            let mut uv_curves = Vec::new();
            let mut orientations = Vec::new();
            for (j, u) in [1.0, 0.0].into_iter().enumerate() {
                let iso = zone
                    .create_iso_parametric_curve(k, SurfParamType::U, u, 0.0, None, false)?
                    .curve;
                let ivl = iso.natural_interval();
                let line = BSplineCurve::create_line_segment(
                    2,
                    Point3::new(u, ivl.min(), 0.0),
                    Point3::new(u, ivl.max(), 0.0),
                )?;
                curves_3d.push(Some(iso));
                uv_curves.push(Curve::from(line));
                orientations.push(if j == 0 {
                    OrientType::Same
                } else {
                    OrientType::Opposite
                });
            }
            // the zone keeps its corner definition (#2357), as every corner ball's patch does:
            // the ball's sphere and the zone's own loop, certified on it
            let boundary = curves_3d
                .iter()
                .flatten()
                .map(|c| nurbs_curve(c).cloned())
                .collect::<Result<Vec<_>>>()?;
            let definition = CornerDefinition::ball(corner.centre, corner.radius, boundary)?;
            definition.recertify(k, &zone)?;
            zone.set_corner_definition(definition);
            let input = FaceCurvesInput {
                loops: vec![2],
                curves_3d: Some(curves_3d),
                uv_curves: Some(uv_curves),
                orientations,
                loop_points: Vec::new(),
            };
            let domain = zone.natural_uv_domain_with_nurb(k)?;
            let made = with_target_env_of(&mut self.objects, k, |k, b, env, _| {
                let key_of = env.key_of;
                let face_ref = |f| key_of(EntityRef::Face(f));
                make_face_with_curves(
                    k,
                    b,
                    None,
                    input,
                    zone,
                    &domain,
                    OrientType::Same,
                    None,
                    &face_ref,
                    env,
                )
            })?;
            let zone_face = made.face.ok_or_else(|| {
                defect(
                    "the face made on a dip's sphere zone is not there: the zone's loop of \
                     its two circles makes a face",
                    SM_ERR_NULL_POINTER,
                )
            })?;
            // (not the fork's, #2489) with the blend face log on, the zone is marked as a
            // corner ball's patch, as the session marks the faces it made before the merge
            self.mark_target_blend_face(k, zone_face, BlendFaceKind::Corner(CornerKind::Ball))?;
            zones.push(zone_face);
            stitch.push(zone_face);
        }

        // each side its exact piece, cut down to the face (as the split cut the joined
        // surface: a piece runs on past the edge's ends, where its law carries on)
        for (piece, &f) in kept.pieces.iter().zip(&of) {
            with_target_env_of(&mut self.objects, k, |k, b, env, _| {
                let face_ref = (env.key_of)(EntityRef::Face(f));
                crate::topology::brep::p2::replace_surface(
                    k,
                    b,
                    env,
                    f,
                    piece.clone(),
                    face_ref,
                    OldSurface::Delete,
                    true,
                )
            })?;
            shrink_geometry(k, self.objects.target, f, &key_of)?;
        }

        // stitched back into the solid, and oriented
        let list: Vec<Option<FaceId>> = stitch.iter().copied().map(Some).collect();
        let stitched = stitch_faces(k, self.objects.target, tol, Some(&list), false)?;
        if stitched.lamina_edges != 0 {
            return Err(defect(
                "the law corner pieces leave lamina edges when stitched back into the solid: \
                 each side's corner edge was given the curve the next side's shares, within \
                 the stitch tolerance",
                SM_ERR,
            ));
        }
        with_target_env_of(&mut self.objects, k, |k, b, env, _| {
            orient_trimmed_surfaces(k, b, env, &mut Marks::default(), true, false, None)
        })?;

        // the corners' edges, and their ends, are as near their faces as the pieces'
        // sections are to the balls' circles (the zone itself is exact, a crossing is traced
        // within a quarter of that)
        let target = &mut *self.objects.target;
        for (i, ((corner, &(start, end)), &before)) in
            kept.corners.iter().zip(&rails).zip(&of).enumerate()
        {
            if corner.kind != LawCornerKind::Peak {
                continue;
            }
            let crossing = edge_between(target, before, start, end, tol)?
                .ok_or_else(|| not_found(i, LawCornerSearch::CornerEdge))?;
            edge::set_tolerance(target, crossing, tol, true, true)?;
        }
        for &zone in &zones {
            for e in face_edges(target, zone)? {
                edge::set_tolerance(target, e, tol, true, true)?;
            }
        }
        Ok(())
    }
}
