// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::local_operation` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset2::topology::brep::local_operation::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet};

use crate::blend::fillet_section::interval::Ivl;
use crate::error::offset::OffsetFailure;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::expansion as exact;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::kernel::Kernel;
use crate::mass::enclosure::VolumeSign;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::p1::{BSplineSurface, SurfParamType};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW};
use crate::offset::offset_executive::p1::{EliminatedBand, OffsetExecutive, OffsetOperation};
use crate::offset::offset_executive::p2::OffsetNotifications;
use crate::query::brep::{calculate_bounding_box, BoundingBoxOptions};
use crate::surface::implicit::{self, AnalyticSupport};
use crate::surface::plane::Plane;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p2;
use crate::topology::brep::p5;
use crate::topology::brep::p9;
use crate::topology::brep::validation::{self, FailureClass};
use crate::topology::edge::NotificationStores;
use crate::topology::face::p2 as face_ops;
use crate::topology::face::p4 as face4;
use crate::topology::{Brep, EdgeId, FaceId};

pub use crate::offset::offset_executive::p2::local_operation_simple;

/// `SmBrep::LocalOperation(rFaces, rNewSurfaces)`: `surfaces[i]` becomes the surface of
/// `faces[i]` (turned about if its normal opposes the old one's), every other face
/// keeping a copy of its surface (as an analytic one when possible), and the faces are
/// rebuilt by an extended offset that extends the surfaces to intersect. (Not upstream) a
/// face whose B-spline surface has a pole at a vertex of a moved face, and lies on a plane,
/// continues as that plane (`continued_planes`).
///
/// To find where `surfaces[i]` went, mark `faces[i]` before the call
/// ([`Brep::add_attribute`], [`Behavior::Copy`](crate::geom::attribute::Behavior::Copy))
/// and look for the mark on the result's faces: upstream callers mark the `SmSurface`
/// itself, but the port names a surface by its owning face, and `faces[i]`'s offset face
/// takes `surfaces[i]`, so the mark travels with it as upstream's does with the surface
/// (tangency-labs/solidcore#1875; the one difference, a merge keeping an unpicked
/// survivor, is finding `topology.brep_local_operation--1875-face-mark-for-surface-mark`).
///
/// # Errors
///
/// The extended offset's own error, its status and reason, when it fails (not upstream,
/// which returns `SM_ERR`); `InvalidInput` where upstream dereferences
/// null (a surface list shorter than the face list, a face without surface);
/// [`OffsetFailure::SeamOpened`] (not upstream) when a face that meets itself across
/// edges (seams) is given a surface its seams' two UV lines do not lift to one curve on
/// (not closed in the seam's direction, or the lines not on its seam: `keeps_seams`),
/// before anything changes (a cone or cylinder given a coaxial one of its semi-angle takes
/// its own surface offset onto it instead, which keeps its parameters:
/// `coaxial_cone_on_own_parameters`, #13721); [`OffsetFailure::Unsound`] (not upstream)
/// when the body built fails what `b` did not (`refuse_unsound`: a check failure class
/// `b`'s check has fewer lines of, a geometry the check could not reach, a manifold solid lost, a volume not
/// positive); those of the callees ([`crate::offset::offset_executive::p2`], the surfaces'
/// normals, reversal and analytic copy, the bounding box). On every error `b` is as it
/// came in, the caches its surfaces had included (the operation edits a copy of it), and
/// so are `notifications.records` and `notifications.attributes`; a panic puts them all
/// back before it goes on.
pub fn local_operation(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    surfaces: Vec<Surface>,
    notifications: &mut OffsetNotifications<'_>,
) -> Result<()> {
    local_operation_for_thread(k, b, faces, surfaces, notifications, false)
}

pub(crate) fn local_operation_for_thread(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    surfaces: Vec<Surface>,
    notifications: &mut OffsetNotifications<'_>,
    rounded_seam_joined: bool,
) -> Result<()> {
    if surfaces.len() < faces.len() {
        return Err(SolidError::topology(
            OP,
            TopologyFailure::TooFewSurfaces {
                faces: faces.len(),
                surfaces: surfaces.len(),
            },
        ));
    }
    // Try the input's own cone/cylinder/torus seam parameterisations first, as `shell_brep_simple_reporting`
    // tries `Clearance::Features` only after the unturned attempt is refused: a seam turned clear
    // of a feature can meet another of the offset's limits where the input's seam did not, so
    // every operation that already builds keeps its parameterisation and result unchanged.
    // For the same reason trims off their seam are taken last (#27457), and only where a seam
    // is what the first attempt was refused for.
    let again = b
        .face_list()
        .iter()
        .any(|&f| {
            b.face(f)
                .ok()
                .and_then(|face| face.surface.as_ref())
                .is_some_and(|s| matches!(s.kind(), SurfaceKind::Cone(_) | SurfaceKind::Torus(_)))
        })
        .then(|| surfaces.clone());
    // (not upstream, tangency-labs/solidcraft#36673) moved edges end on the kept edge of two
    // faces that meet nearly tangentially first; refused so, the operation is tried as it was
    // before, and its result or refusal is the one given.
    let blunt_end = Cell::new(false);
    let before = surfaces.clone();
    let first = attempted(
        k,
        b,
        faces,
        surfaces,
        notifications,
        Attempt::BluntEndsExact(&blunt_end),
        rounded_seam_joined,
    );
    let first = match first {
        Err(e) if blunt_end.get() && !e.is_cancelled() => attempted(
            k,
            b,
            faces,
            before,
            notifications,
            Attempt::AsGiven,
            rounded_seam_joined,
        ),
        r => r,
    };
    let refused = match first {
        Ok(Some(())) => return Ok(()),
        Ok(None) => {
            return Err(broken(
                "unturned local_operation_on returned None without cone-seam clearing",
            ));
        }
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(e) => e,
    };
    let seam_opened = matches!(
        refused.failure().map(|f| &f.reason),
        Some(crate::error::Reason::Offset(
            OffsetFailure::SeamOpened { .. }
        ))
    );
    let off_the_seam = again.clone().filter(|_| seam_opened);
    for (surfaces, attempt) in [
        (again, Attempt::SeamsTurnedClear),
        (off_the_seam, Attempt::TrimsOffTheirSeam),
    ] {
        let Some(surfaces) = surfaces else { continue };
        match attempted(
            k,
            b,
            faces,
            surfaces,
            notifications,
            attempt,
            rounded_seam_joined,
        ) {
            Ok(Some(())) => return Ok(()),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Ok(None) | Err(_) => {}
        }
    }
    Err(refused)
}

/// One `attempt` of [`local_operation`]. (not upstream) A refusal or a failure leaves `b` as it
/// came in, the caches its surfaces had included (the operation runs on its copy), and the
/// caller's notification stores as they were; a panic puts them back too before it goes on, as
/// `with_rollback_untouched` puts the body back.
fn attempted(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    surfaces: Vec<Surface>,
    notifications: &mut OffsetNotifications<'_>,
    attempt: Attempt<'_>,
    rounded_seam_joined: bool,
) -> Result<Option<()>> {
    use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
    let records = notifications.records.clone();
    let attributes = notifications.attributes.clone();
    let done = catch_unwind(AssertUnwindSafe(|| {
        b.with_rollback_untouched(
            |b| {
                local_operation_on(
                    k,
                    b,
                    faces,
                    surfaces,
                    &mut *notifications,
                    attempt,
                    rounded_seam_joined,
                )
            },
            |r| matches!(r, Ok(Some(()))),
        )
    }));
    if !matches!(done, Ok(Ok(Some(())))) {
        *notifications.records = records;
        *notifications.attributes = attributes;
    }
    match done {
        Ok(done) => done,
        Err(panic) => resume_unwind(panic),
    }
}

/// [`local_operation`] on the copy of `b` it edits. [`Attempt::SeamsTurnedClear`] turns
/// periodic cone, cylinder and torus seams clear first and returns `Ok(None)` without running
/// the executive if no seam was turned.
fn local_operation_on(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    surfaces: Vec<Surface>,
    notifications: &mut OffsetNotifications<'_>,
    attempt: Attempt<'_>,
    rounded_seam_joined: bool,
) -> Result<Option<()>> {
    // (not upstream) the input as it was before anything changes, its standing measured only
    // where the final gate (`refuse_unsound`) needs it to hold the operation to what it adds
    let mut input = InputStanding::of(b)?;
    // Make a new list of all surfaces in this Brep: for every face, the new surface if it
    // is in the list to be replaced (turned to the original's side), else a copy of its own.
    let all_faces = bp1::faces(b, None)?;
    let mut given: Vec<Option<Surface>> = surfaces.into_iter().map(Some).collect();
    let mut new_list = Vec::new();
    // (not upstream) the faces whose surfaces move: a face given its own surface again keeps
    // a copy of its own surface, as the faces not given one do, and so keeps its edges
    let mut moved = Vec::new();
    // (not upstream) the faces given another surface, and the planes faces that keep
    // theirs continue as beside them (`continued_planes`)
    let mut moving = Vec::new();
    for &face in &all_faces {
        let index = faces.iter().position(|&f| f == face);
        let own = face_ops::surface(b, face)?
            .ok_or_else(|| SolidError::topology(OP, TopologyFailure::FaceWithoutSurface))?;
        if let Some(new) = index.and_then(|i| given.get(i)).and_then(Option::as_ref) {
            if !is_own_surface(own, new) {
                moving.push(face);
            }
        }
    }
    clear_torus_gap_seams(k, b, &all_faces, &moving, TorusWay::Tube)?;
    if attempt == Attempt::SeamsTurnedClear {
        let cones = clear_cone_seams(k, b, &all_faces, &moving, faces, &mut given)?;
        let rings = clear_torus_gap_seams(k, b, &all_faces, &moving, TorusWay::Axis)?;
        let rims = clear_torus_rim_seams(k, b, &all_faces, &moving, faces, &mut given)?;
        if !(cones || rings || rims) {
            return Ok(None);
        }
    }
    clear_sphere_poles(k, b, &all_faces, &moving, (faces, &given))?;
    // (not upstream) a sphere placed again can have a face split at its new seam: the list
    // is read again, so every face of the body has a surface below
    let all_faces = bp1::faces(b, None)?;
    let mut continued = continued_planes(k, b, &all_faces, &moving)?;
    for &face in &all_faces {
        let index = faces.iter().position(|&f| f == face);
        let own = face_ops::surface(b, face)?
            .ok_or_else(|| SolidError::topology(OP, TopologyFailure::FaceWithoutSurface))?;
        let replacement = match index {
            Some(index) if moving.contains(&face) => {
                Some(given.get_mut(index).and_then(Option::take).ok_or_else(|| {
                    broken(
                        "a moving face's given surface is gone, though only faces given a \
                             surface move and each takes its own once",
                    )
                })?)
            }
            _ => continued.remove(&face),
        };
        let surface = if let Some(mut new) = replacement {
            moved.push(face);
            // (not upstream) a lone lamina face's boundary is its own UV trims lifted onto
            // its surface (`build_contained_offset_faces`): a replacement plane exactly
            // parallel and the same way round as its own plane takes the face's own
            // surface moved along its normal onto that plane, so the lift is the pointwise
            // normal translation; the given plane's unrelated frame would turn the
            // boundary about its normal. Any other surface is used as it came.
            if a_lone_lamina_face(b, face)? {
                // not this construction (the given surface is no exactly parallel plane
                // of the face's own): it is used as it came
                if let Some(on_the_own_frame) = moved_surface_on_own_frame(k, own, &new)? {
                    new = on_the_own_frame;
                }
            }
            let domain = new.natural_uv_domain_if_built();
            let old = own;
            let old_uv = b.face(face)?.uv_domain.evaluate(0.5, 0.5);
            // (not upstream, #32076) two cylinders compare sides without a shared
            // point: whether each normal points away from its own axis. Once a bore
            // moves more than its radius toward the old face's middle, that middle can
            // lie across the new axis, and the normal at the nearest point opposes the
            // old one though both cylinders face their axes the same way.
            let sides = match (cylinder_axis(old), cylinder_axis(&new)) {
                (Some(o), Some(n)) => (
                    away_from_axis(k, old, &o, old_uv)?,
                    away_from_axis(k, &new, &n, domain.evaluate(0.5, 0.5))?,
                ),
                _ => (None, None),
            };
            let opposed = if let (Some(o), Some(n)) = sides {
                o != n
            } else {
                // (not upstream, which takes the middle of the new surface's domain)
                // the new normal where the new surface passes nearest the old face's
                // middle: a full cylinder's domain middle is across the axis from a
                // round's middle, so the two normals there oppose though the surfaces
                // face the same way. Where there is no nearest point, or no normal at
                // it (a cone's apex), upstream's point is kept: the new rule only
                // replaces it where it applies.
                // (`EvaluateNormal(uv, TRUE, TRUE, ..)`: from the left)
                let nearest = match new.drop_point::<NoObject>(
                    k,
                    old.evaluate_point(k, old_uv)?,
                    &domain,
                    &DropPointOptions::default(),
                ) {
                    Ok(dropped) if dropped.success => {
                        Some(new.evaluate_normal(k, dropped.result_uv, Side::Left, Side::Left))
                    }
                    Ok(_) => None,
                    Err(e) => Some(Err(e)),
                };
                let new_normal = match nearest {
                    Some(Ok(n)) => n,
                    Some(Err(e)) if e.is_unported_or_cancelled() => return Err(e),
                    _ => {
                        new.evaluate_normal(k, domain.evaluate(0.5, 0.5), Side::Left, Side::Left)?
                    }
                };
                let old_normal = old.evaluate_normal(k, old_uv, Side::Left, Side::Left)?;
                // when surface normals oppose - reverse the input surface's orientation
                old_normal.dot(new_normal) < 0.0
            };
            if opposed {
                new.reverse(k, SurfParamType::U)?;
            }
            // (not upstream, #21188) a cone moved toward its axis keeps the face's
            // parameters at S + d n, and its apex can pass the image of an edge: that edge
            // then lifts onto no surface and is lost. The same cone is the face's own moved
            // along its axis and run on to its apex, on which the face's loops lift whole
            if let Some(reanchored) = moved_cone_past_its_apex(
                k,
                old,
                &new,
                &b.face(face)?.uv_domain,
                b.tolerance(),
                false,
            )? {
                new = reanchored;
            }
            // (not upstream) a face that meets itself across seams keeps its UV loops on
            // the surface it takes (turned as it will be): each seam's two lines must lift
            // to one curve there, or it has no edge: refused before anything is changed.
            // (#13721) A full turn of a cone or cylinder given a coaxial one of another
            // radius takes its own surface offset onto the given one instead, whose
            // parameters are its own, so its loops and seam lift whole
            let kept = if attempt == Attempt::TrimsOffTheirSeam {
                seams_kept(k, b, face, &new, true)?
            } else {
                keeps_seams(k, b, face, &new)?
            };
            if !kept {
                // (read again: the seam check borrowed the body to make its scratch copy)
                let own = face_ops::surface(b, face)?
                    .ok_or_else(|| SolidError::topology(OP, TopologyFailure::FaceWithoutSurface))?;
                let on_own = coaxial_cone_on_own_parameters(
                    k,
                    own,
                    &new,
                    &b.face(face)?.uv_domain,
                    b.tolerance(),
                )?;
                match on_own {
                    Some(on_own) if keeps_seams(k, b, face, &on_own)? => new = on_own,
                    _ => {
                        return Err(
                            Failure::new(OP, OffsetFailure::SeamOpened { face }).into_error()
                        )
                    }
                }
            }
            new
        } else {
            // copy the face's current surface, when possible as an analytic one
            own.copy_and_add_analytics(k)?
        };
        new_list.push(surface);
    }

    // (not upstream, #19904) a band between two faces that the move closes is refused
    // by name before anything is built: its edges would pass over each other and turn it
    // inside out, which only the final check would find, without saying which face or how far
    // (not upstream, #19904) a band that does not move itself, of one edge on each of its
    // two neighbours, is closed by the move before it ends: past that its neighbours meet
    // directly (the edge event of the meridian's wavefront), so it gets no offset face and
    // they are mated across it. Any other band that closes, or a second event once one band
    // is gone, is refused as before
    let mut gone: Vec<(FaceId, [FaceId; 2])> = Vec::new();
    let mut bands: Vec<EliminatedBand> = Vec::new();
    while let Some((face, beside, largest)) = closing_band(b, &all_faces, &new_list, &gone)? {
        let rails = if gone.is_empty() && !moving.contains(&face) {
            band_pairs(k, b, face, beside, notifications)?
        } else {
            None
        };
        let Some(rails) = rails else {
            return Err(Failure::new(
                OP,
                OffsetFailure::FaceCloses {
                    face,
                    beside,
                    largest,
                },
            )
            .into_error());
        };
        gone.push((face, beside));
        bands.push(EliminatedBand {
            face,
            beside,
            pairs: rails,
        });
    }

    // the Brep's bounding sphere gives the executive an offset distance it does not use
    let bbox = calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?;
    let radius = bbox.sphere_bound().radius;
    let tolerance = b.tolerance();
    let mut executive = OffsetExecutive::new(
        OffsetOperation::LocalOperation,
        radius / 2.0,
        tolerance / 2.0,
    );
    // (the geometry creator's constructor tolerance, half a degree under WR-666's opt-in)
    executive.use_creator_tangency_tol(k);
    // A face's surface is extended as far as its neighbours' new surfaces meet it, and as
    // far again as they moved beside it (not upstream, whose margin is five half-radii of
    // the sphere bounding the box: `local_extension_reach`). The edges whose faces and
    // vertices' faces all keep their surfaces are kept as they are, not intersected again
    // (`OffsetExecutive::keeps_edge`).
    if all_faces.iter().zip(&new_list).any(|(face, surface)| {
        moved.contains(face)
            && surface
                .kept_sweep()
                .is_some_and(|definition| definition.normal_offset_source().is_some())
    }) {
        let reach = crate::offset::screw_reach::thread_extension_reach(
            k, b, &all_faces, &new_list, &moved,
        )?
        .ok_or_else(|| {
            SolidError::invalid_input(
                OP,
                "the screw offset's adjacent supports do not have a certified reach",
            )
        })?;
        executive.set_thread_reach(reach, rounded_seam_joined);
    }
    executive.set_local_surfaces(&all_faces, new_list, &moved);
    executive.find_carries_round(k, b)?;
    executive.set_eliminated_bands(&bands);
    if matches!(attempt, Attempt::BluntEndsExact(_)) {
        executive.set_exact_blunt_ends();
    }
    // the shell faces get copied without being offset: none
    executive.set_shell_faces(&[]);
    // extend/intersect to fill new convex edge gaps rather than adding a fillet
    executive.set_extend_convex_edges(true);

    // (not upstream) `b`'s own attributes go to the offset under the original
    // identities, as upstream's live on the faces it copies (`SM_NO_COPY` of each
    // source face); the caller's store does not keep them afterwards
    let seeded: BTreeSet<ObjectKey> = b
        .attributed_entities()
        .into_iter()
        .map(|e| (notifications.original_key_of)(e).key)
        .collect();
    p2::seed_brep_attributes(
        notifications.attributes,
        b.attribute_store().clone(),
        notifications.original_key_of,
    )?;

    // Build a new Brep by merging in all the faces with their new surfaces; (not upstream,
    // whose status is then `SM_ERR`) the offset's error is the operation's, with its own
    // status and reason, as the reach's and the final gate's refusals are
    let offset = executive.do_extended_offset(k, Some(&mut *b), notifications);
    if let Attempt::BluntEndsExact(made) = attempt {
        made.set(executive.blunt_end_made());
    }
    drop(executive);
    let new_brep = offset.and_then(|mut new_brep| {
        // the offset B-rep's objects carry what the offset gave them
        p2::restore_keyed_attributes(
            &mut new_brep,
            notifications.attributes,
            notifications.result_key_of,
        )?;
        Ok(new_brep)
    });
    if !seeded.is_empty() {
        notifications
            .attributes
            .retain_rekeyed(&|key| (!seeded.contains(&key)).then_some(key))?;
    }
    let mut new_brep = new_brep?;

    // (not upstream) a face given a surface whose offset has no closed form (a face moved
    // onto `S + d n` of a B-spline or an extrusion) was mitred on that implicit offset
    // surface; it gets the offset's certified net within the input's tolerance, which keeps
    // the offset as its definition, as a shell's offset faces do before its boolean. The
    // final gate proves the volume's sign on the faces' NURBS forms, and an implicit offset
    // has none. A body with no such face is left as the offset built it: the replacement
    // first shrinks every surface and curve to what its faces and edges use, which the net
    // needs (it is certified over the face's own part of a base extended far past it) and a
    // body without one does not.
    let mut implicit = false;
    for f in bp1::faces(&new_brep, None)? {
        implicit = implicit
            || matches!(
                new_brep.face(f)?.surface.as_ref().map(Surface::kind),
                Some(SurfaceKind::OffsetSurface(_))
            );
    }
    if implicit {
        OffsetExecutive::replace_implicit_offsets(
            k,
            &mut new_brep,
            b.tolerance(),
            &mut NotificationStores {
                records: &mut *notifications.records,
                attributes: &mut *notifications.attributes,
                key_of: notifications.result_key_of,
            },
        )?;
    }

    // remove all faces from this Brep, then move all faces of the new Brep into it
    // (`CopyFaces` with a merge, which also grows this Brep's tolerance to the new one's);
    // (not upstream) a body that is not sound, or a failed move, is refused
    // (`local_operation` puts `b` back)
    let editing = b.editing_enabled();
    b.set_editing_enabled(true);
    let moved = move_faces(k, b, &mut new_brep);
    b.set_editing_enabled(editing);
    // (not upstream: the port's cached topology fields, true again for the caller)
    b.refresh_cached_topology();
    moved?;
    // (not upstream, #18570) copying the faces in can split a cavity that touched the
    // outside along a line (a notch's wall tangent to it) into a region of its own, made
    // material: its void flag is read from the faces again (`p5::set_alternating_void_flags`)
    p5::set_alternating_void_flags(b)?;
    refuse_unsound(k, b, &mut input)?;
    Ok(Some(()))
}
