// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset2::offset::offset_executive::p2::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use super::attributes;
use super::meeting_index::MeetingIndex;
use super::open_splits::OpenSplits;
use super::p1::{
    EliminatedBand, OffsetExecutive, OffsetOperation, EDGE_NO_VERTEX, NO_NEW_FACE, NO_OFFSET,
    OFFSET_FACE_NO_SURFACE,
};
use crate::boolean::merge::p4::{
    BooleanKernels, KernelManifoldIntersector, ManifoldKernelAdapter, ManifoldNotificationKeys,
    ManifoldState,
};
use crate::error::offset::OffsetFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT, SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::BooleanOperation;
use crate::geom::attribute::AttributeStore;
use crate::geom::context::{with_mark_lock, MarkType, ALL_MARKS};
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{FaceKey, NotifyOperation, ObjectRef};
use crate::heal::stitch::p1::{BorrowedStitchEdits, DefaultStitchCallback, Stitch};
use crate::heal::stitch::p2 as stitch;
use crate::heal::stitch::p2::MinGapRequest;
use crate::heal::tolerance_defects::collapse_short_edge_onto;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::api_queries::{brep_is_closed_manifold, brep_is_manifold_solid, BrepRef};
use crate::query::trim_onto_domain::trim_onto_domain;

use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p3 as bp3;
use crate::topology::brep::p4::{shrink_geometry, stitch_faces_with_context};
use crate::topology::brep::p7::{make_face_with_curves_with_kernel_context, FaceCurvesInput};
use crate::topology::brep::p9::CurveIdentity;
use crate::topology::brep::validation::{lost_manifold, standing};
use crate::topology::proto_topology::p1::CopyBrepMap;

#[cfg(feature = "test-support")]
use crate::geom::attribute::ObjectKey;
use crate::offset::offset_geometry_creation::make_edges_on_analytics_exact;
use crate::offset::shell_seams::SeamReport;
use crate::sweep::topology_sweep::store::SweepIdentities;
use crate::topology::edge::{NotificationStores, NotifyState};
use crate::topology::edgeuse::{p1 as eu, p2 as eu2};
use crate::topology::face::p2 as face;
use crate::topology::topology::Topology;
use crate::topology::{
    Brep, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, ShellId, VertexId,
};

/// Static offset entry point, with a non-null original and an owned result.
///
/// Only ordinary inner failures collapse to native `SM_ERR` (1001).
/// [`SolidError::Unported`] propagates so missing dependencies remain deferred.
/// Mutable input permits lazy UV trim geometry updates in the caller's arena.
pub fn offset_brep(
    kernel: &mut Kernel,
    original: &mut Brep,
    options: OffsetOptions,
    notifications: &mut OffsetNotifications<'_>,
) -> Result<Brep> {
    let mut executive = configured_executive(original, options);
    // (not upstream) a runaway fit's offset is built to a coarser tolerance, which its result
    // states ([`super::p1::runaway_fit_tolerance`]); any other keeps the body's
    let runaway = super::p1::runaway_fit_tolerance(
        kernel,
        original,
        options.distance,
        options.extend_convex_edges,
        &[],
    )?;
    if let Some(coarse) = runaway {
        executive.set_approximation_tol_3d(coarse);
    }
    // before `collapse_offset_status`, which would make the refusal a generic failure
    executive.check_resolvable(OP_OFFSET, original)?;
    // (not upstream) the source's own attributes go to the caller's stores, as
    // upstream's live on the objects the offset copies
    attributes::seed_attributes(
        original,
        notifications.original_key_of,
        notifications.attributes,
    )?;
    attributes::clear_offset_roles_in_store(
        original,
        notifications.original_key_of,
        notifications.attributes,
    )?;
    let original_key = original.key();
    // (not upstream) an offset of a manifold solid is a manifold solid or a refusal (the
    // ops contract, `finish`): upstream hands back, e.g., the loop gaps of a box with three
    // chamfers meeting at a corner, volume 0. Only a merged offset is held to that: without
    // the merge the overlapping offsets stay as they are, which is what the caller asked
    // for (`OffsetBrep`'s `bDoSelfInt`).
    executive.use_creator_tangency_tol(kernel);
    let mut result = collapse_offset_status(executive.do_solid_offset(
        kernel,
        Some(&mut *original),
        SolidOffsetOptions::default(),
        notifications,
    ))?;
    // A result with no faces (the solid offset to nothing, #2092) is returned.
    if options.merge_results && !result.face_list().is_empty() {
        if let Some(what) = lost_manifold(brep_is_closed_manifold(&result)?, || {
            brep_is_manifold_solid(original)
        })? {
            let separated_face = if options.extend_convex_edges && options.distance > 0.0 {
                executive.separated_mitre_face(kernel, original, options.distance)?
            } else {
                None
            };
            if let Some(face) = separated_face {
                return Err(
                    Failure::new(OP_OFFSET, OffsetFailure::FacesApart { face }).into_error()
                );
            }
            return Err(Failure::new(OP_OFFSET, OffsetFailure::Unsound { what }).into_error());
        }
    }
    // (not upstream) a runaway fit's result states the coarser tolerance on the body and every
    // face, also where its offset faces stay exact (a sheet's implicit offsets): such a face is
    // fitted again when it is written to a record, to a quarter of its tolerance, and at the
    // body's own that fit is the runaway one, and its net too finely split to prove tangent
    // continuous at a joint
    if let Some(coarse) = runaway.filter(|&coarse| result.tolerance() < coarse) {
        result.set_tolerance(coarse);
        crate::topology::face::p3::raise_faces_to_body_tolerance(&mut result)?;
    }
    // (not upstream) the attributes the notifications left on the result's objects
    attributes::finish_attributes(&mut result, original_key, notifications)?;
    Ok(result)
}

/// Methods of [`OffsetExecutive`] that need more than its own crate has.
pub trait OffsetExecutiveInOffset3Part3: Sized {
    fn shell_brep(
        kernel: &mut Kernel,
        original: Brep,
        options: ShellOptions,
        faces: &[FaceId],
        notifications: &mut OffsetNotifications<'_>,
    ) -> ShellOutcome;
    fn shell_brep_as(
        kernel: &mut Kernel,
        original: Brep,
        options: ShellOptions,
        faces: &[FaceId],
        notifications: &mut OffsetNotifications<'_>,
        splits: OpenSplits,
    ) -> ShellOutcome;
    fn do_solid_offset(
        &mut self,
        kernel: &mut Kernel,
        original: Option<&mut Brep>,
        options: SolidOffsetOptions,
        notifications: &mut OffsetNotifications<'_>,
    ) -> Result<Brep>;
    fn do_extended_offset(
        &mut self,
        kernel: &mut Kernel,
        original: Option<&mut Brep>,
        notifications: &mut OffsetNotifications<'_>,
    ) -> Result<Brep>;
}

impl OffsetExecutiveInOffset3Part3 for OffsetExecutive {
    /// Ownership-reporting static shell entry point (the thin overload needs no
    /// separate Rust method). `faces` are ids in the owned input, not in a copy.
    ///
    /// The manifold query deliberately precedes the strict distance guard. No
    /// caller-visible input is discarded on an early error. Unlike static offset,
    /// ordinary inner errors are returned unchanged. The owned input is borrowed
    /// mutably for lazy UV trim geometry; any retained input keeps those updates.
    fn shell_brep(
        kernel: &mut Kernel,
        original: Brep,
        options: ShellOptions,
        faces: &[FaceId],
        notifications: &mut OffsetNotifications<'_>,
    ) -> ShellOutcome {
        Self::shell_brep_as(
            kernel,
            original,
            options,
            faces,
            notifications,
            OpenSplits::Joined,
        )
    }

    /// [`Self::shell_brep`] with the pieces of one surface among `faces` as `splits` says.
    fn shell_brep_as(
        kernel: &mut Kernel,
        original: Brep,
        options: ShellOptions,
        faces: &[FaceId],
        notifications: &mut OffsetNotifications<'_>,
        splits: OpenSplits,
    ) -> ShellOutcome {
        let original_key = original.key();
        // the input while the shell holds it: put in place first, so no step finds it gone
        let mut input: Option<Brep> = None;
        // (not upstream) the Boolean difference leaves `doing_boolean` set on its error
        // exits (SmMerge.cpp:2551, 3114, 4148); a refused shell hands the kernel back as
        // it came, as `with_doing_boolean` does, so a reused kernel carries no stale flag.
        let doing_boolean = kernel.context.doing_boolean();
        let result = (|| {
            let original = input.insert(original);
            // (not upstream) the source's own attributes go to the caller's stores, as
            // upstream's live on the objects the shell copies and edits
            attributes::seed_attributes(
                original,
                notifications.original_key_of,
                notifications.attributes,
            )?;
            attributes::clear_offset_roles_in_store(
                original,
                notifications.original_key_of,
                notifications.attributes,
            )?;
            // cpp:206–215: do not move the guard before this real query.
            let radius = options.offset.distance.abs();
            let tolerance = original.tolerance();
            let input_is_manifold = brep_is_manifold_solid(original)?;
            check_shell_radius(radius, tolerance)?;

            // cpp:217–251: the helper's scope drops any separately retained
            // executive temporary before querying the result's manifold status.
            // (not upstream, solidcraft#22791) a face whose loop passes through one vertex twice
            // (a pad's corner on its face's edge) is offset from a working copy where that loop
            // is cut into two at the vertex and the vertex comes apart into one per fan of faces
            // (`split_pinched_loops`): the offsets of the two fans meet in two points, which one
            // vertex cannot stand for. The difference below takes the input as it is.
            let mut unpinched = if crate::topology::brep::vertex_fans::has_pinched_loop(original)? {
                let mut copy = original.clone_standing_for_self_keeping_definitions()?;
                crate::topology::brep::vertex_fans::split_pinched_loops(
                    kernel,
                    &mut copy,
                    options.offset.distance,
                )?;
                Some(copy)
            } else {
                None
            };
            // (not upstream, #25732) a feature standing on an opened face that overhangs a face
            // tangent to it would be held only along a curve: refused by name, before the offset
            if options.offset.distance < 0.0 && !faces.is_empty() {
                if let Some(at) = super::overhang::overhang_on_opening(kernel, original, faces)? {
                    return Err(failed(
                        OP_SHELL,
                        OffsetFailure::ShellFeatureOverhangsRound {
                            at: [at.x, at.y, at.z],
                        },
                    ));
                }
            }
            let source = match unpinched.as_mut() {
                Some(copy) => copy,
                None => &mut *original,
            };
            let mut shell =
                run_shell_offset(kernel, source, options, faces, notifications, splits)?;
            // (not upstream, solidcore#3762) a sharp inward shell that is no manifold solid
            // where a neck narrower than two walls joins two heads (the neck's faces' insets
            // run back over the heads' faces): the cavity is made again from the body with
            // the neck cut out (`consumed::bridge_cut`), the wall keeping the neck solid
            if options.offset.distance < 0.0
                && options.offset.extend_convex_edges
                && input_is_manifold
                && bp1::num_faces(&shell) > 0
                && !brep_is_manifold_solid(&shell)?
            {
                if let Some(again) =
                    shell_cutting_necks(kernel, source, options, faces, notifications)?
                {
                    shell = again;
                }
            }
            // Not upstream (WR-454, #380; tangency-labs/smlib@fbe43bb): an inset of a solid
            // whose offset leaves nothing has no cavity to take away (the difference would
            // hand the input back unhollowed). Its non-empty non-manifold case is the shell
            // guard below.
            if options.offset.distance < 0.0 && input_is_manifold && bp1::num_faces(&shell) == 0 {
                let distance = options.offset.distance;
                return Err(failed(
                    OP_SHELL,
                    OffsetFailure::ShellLeavesNoCavity { distance },
                ));
            }
            // WR-578: keep the conservative manifold-solid gate. A closed one-region
            // offset is not yet a labelled solid suitable for the shell's Boolean.
            if let Some(what) =
                lost_manifold(brep_is_manifold_solid(&shell)?, || Ok(input_is_manifold))?
            {
                return Err(Failure::new(OP_SHELL, OffsetFailure::Unsound { what }).into_error());
            }
            if !brep_is_manifold_solid(&shell)? && !options.create_offset_solid {
                return Ok(shell);
            }
            // (a runaway fit's shell states its coarser tolerance: its nets are fitted to it)
            let fit_tolerance = tolerance.max(shell.tolerance());
            OffsetExecutive::replace_implicit_offsets(
                kernel,
                &mut shell,
                fit_tolerance,
                &mut NotificationStores {
                    records: &mut *notifications.records,
                    attributes: &mut *notifications.attributes,
                    key_of: notifications.result_key_of,
                },
            )?;

            if options.create_offset_solid && !input_is_manifold {
                // Continuation cpp:300–325: only after MergeBrep succeeds is the
                // original consumed. StitchFaces starts at tolerance / 10.0 and
                // runs at most four times, multiplying by 10.0 after each call;
                // stop when no lamina edges remain or the next tolerance exceeds
                // abs(distance) / 2.0. Preserve retained input on MergeBrep error,
                // but report ownership transferred on a later stitch error.
                // the sheet's faces as copied into the shell (#978, #1599: every wall goes
                // onto its plane, WR-564)
                let mut sheet_faces: Vec<FaceId> = Vec::new();
                {
                    let source: &Brep = original;
                    let original_key_of = notifications.original_key_of;
                    let mut stores = NotificationStores {
                        records: &mut *notifications.records,
                        attributes: &mut *notifications.attributes,
                        key_of: notifications.result_key_of,
                    };
                    // SER(pBrepShell->MergeBrep(*pBrepToShell)): default maps (NULL)
                    // and bAddAnalytics = TRUE; not upstream, the sheet-to-copy map is kept
                    // (the fork's MergeBrep(*pBrepToShell, NULL, &sSheetToCopy): original to copy)
                    let mut sheet_to_copy = CopyBrepMap::new();
                    let reverse_map = Some(&mut sheet_to_copy);
                    NotifyState::from_kernel_stores(&mut stores).with_kernel_env(
                        kernel,
                        |kernel, env| {
                            bp3::merge_brep(
                                kernel,
                                env,
                                &mut shell,
                                source,
                                original_key_of,
                                None,
                                reverse_map,
                                true,
                            )
                        },
                    )?;
                    for f in bp1::faces(source, None)? {
                        match sheet_to_copy.get_at(Some(EntityRef::Face(f)))? {
                            Some(EntityRef::Face(copy)) => sheet_faces.push(copy),
                            _ => {
                                return Err(defect(
                                    OP_SHELL,
                                    SHEET_FACE_NOT_COPIED,
                                    SM_ERR_NULL_POINTER,
                                ));
                            }
                        }
                    }
                }
                // delete pBrepToShell; rbInputOwnershipTransferred = TRUE
                input = None;

                // Stitch lamina edges, for 4 progressively larger tolerances (or up
                // to half the offset distance). SER_DELETE drops the shell.
                let mut lamina = 1;
                let mut stitch_tol_3d = tolerance / 10.0;
                let mut ii = 0;
                while ii < 4 && lamina > 0 {
                    kernel.check_cancelled(OP_SHELL)?;
                    // pBrepShell->StitchFaces(dStitchTol3d): the glues notify the shell's
                    // own objects, whose attributes the MergeBrep above left in the
                    // caller's stores, so the stitch runs on those (#1973)
                    let key_of = notifications.result_key_of;
                    let curve_ref = notifications.result_curve_ref;
                    let (records, attributes) =
                        (&mut *notifications.records, &mut *notifications.attributes);
                    lamina = crate::geom::context::Context::with_notification_context(
                        kernel,
                        |kernel, context| {
                            let mut env = crate::topology::edge::NotifyEnv {
                                records,
                                attributes,
                                context: Some(context),
                                key_of,
                            };
                            let mut edits = BorrowedStitchEdits {
                                env: &mut env,
                                curve_identity: CurveIdentity::Legacy(curve_ref),
                            };
                            stitch_faces_with_context(
                                kernel,
                                &mut shell,
                                stitch_tol_3d,
                                None,
                                false,
                                None,
                                Some(&mut edits),
                            )
                        },
                    )??
                    .lamina_edges;
                    stitch_tol_3d *= 10.0;
                    if stitch_tol_3d > options.offset.distance.abs() / 2.0 {
                        break;
                    }
                    ii += 1;
                }
                // SER_DELETE: an error drops the shell
                merge_sheet_side_walls(
                    kernel,
                    &mut shell,
                    &sheet_faces,
                    options.merge_sheet_side_walls,
                    notifications,
                )?;
                make_shell_edges_exact(kernel, &mut shell, notifications)?;
                return Ok(shell);
            }

            let mut shell = shell_difference(
                kernel,
                &mut input,
                shell,
                options.offset.distance,
                tolerance,
                notifications,
            )?;
            // (not upstream) a shell of a manifold solid is a manifold solid or a refusal (the
            // ops contract, `finish`): the guard above refuses a shell that is no closed
            // manifold solid where the shell is the result, and this final gate refuses a
            // result the difference leaves that way (a ruled square-to-circle loft shelled
            // inward: ten faces, not manifold, volume 0; a box's chamfer left open by an
            // inset of its two sides' width, which the cavity meets along a line only). The
            // ungated return above is a sheet input's offset: with `create_offset_solid`
            // false it is the sheet the caller asked for, and its thickening has its own
            // path.
            if let Some(what) =
                lost_manifold(brep_is_closed_manifold(&shell)?, || Ok(input_is_manifold))?
            {
                return Err(Failure::new(OP_SHELL, OffsetFailure::Unsound { what }).into_error());
            }
            collapse_short_shell_edges(kernel, &mut shell, notifications)?;
            make_shell_edges_exact(kernel, &mut shell, notifications)?;
            Ok(shell)
        })();
        if result.is_err() {
            kernel.context.set_doing_boolean(doing_boolean);
        }
        // (not upstream) the attributes the notifications left on the result's objects
        let result = result.and_then(|mut shell| {
            attributes::finish_attributes(&mut shell, original_key, notifications)?;
            // (not upstream) the port's cached topology, true again for the caller, as the
            // API shell and offset wrappers ensure for theirs: the Boolean difference, the
            // stitch and the exact-edge pass maintain only the use links, so a field
            // derived from them (a loop's edges, a shell's faces, an edge's end vertices)
            // can still say what the body held before they ran. Only those derived fields
            // are rewritten: no geometry, tolerance or geometry owner changes.
            shell.refresh_cached_topology();
            Ok(shell)
        });
        ShellOutcome {
            result,
            retained_input: input,
        }
    }

    /// Builds a rounded solid-offset prefix, or dispatches to extended offset first.
    ///
    /// A null original returns native 1006. With extended dispatch the Boolean
    /// context flag is untouched, and `skip_stitch_merge` is not examined. Otherwise
    /// the flag is true throughout the operation and restored on every result.
    /// Even an empty input reaches `SmBrep::ShrinkGeometry`, before the skip flag.
    /// Mutable input allows copied-face queries to create lazy UV trim geometry in
    /// the original arena; the constructive prefix remains partial.
    fn do_solid_offset(
        &mut self,
        kernel: &mut Kernel,
        original: Option<&mut Brep>,
        options: SolidOffsetOptions,
        notifications: &mut OffsetNotifications<'_>,
    ) -> Result<Brep> {
        // cpp:411–418: dispatch must precede NER and the Boolean scope.
        if self.extend_convex_edges() {
            return self.do_extended_offset(kernel, original, notifications);
        }
        let original = given(original, OP_SOLID, SM_ERR_NULL_POINTER)?;
        self.check_resolvable(OP_SOLID, original)?;
        with_doing_boolean(kernel, |kernel| {
            self.allocate_offset_brep(kernel, notifications)?;
            // `sLoopPoints` keeps the last copied shell face's vertex-loop points
            // (CreateCurvesFromFace resets it); the vertex caps reuse it below.
            let mut loop_points = Vec::new();
            let faces = bp1::faces(original, None)?;
            for id in faces {
                kernel.check_cancelled(OP_SOLID)?;
                if self.shell_faces().contains(&id) {
                    loop_points =
                        self.copy_shell_face_prefix(kernel, original, id, false, notifications)?;
                } else {
                    self.offset_face_prefix(kernel, original, id, false, notifications)?;
                }
            }

            // cpp:608 is unconditional, even with zero faces and skip=true.
            let mut temporary = present(self.take_offset_brep(), OP_SOLID, NO_OFFSET)?;
            let status = shrink_geometry(kernel, &mut temporary);
            self.set_offset_brep(temporary);
            status?;

            // cpp:651–672: every edge use of every original edge, in GetEdges and
            // GetEdgeuses order, once the use relation holds any pair at all
            // (upstream tests `m_vEUToEU.GetAllSeconds`, not this use's seconds).
            let any_mapped = !self.mapped_original_edgeuses().is_empty();
            let mut offset_edgeuses = Vec::new();
            for edge in bp1::edges(original, None)? {
                for edgeuse in crate::topology::edge::edgeuses(original, edge, None, None)? {
                    if any_mapped {
                        offset_edgeuses.push(edgeuse);
                    }
                }
            }

            // cpp:684–722: the claimed mark only tags original edge uses here.
            with_mark_lock(kernel, ALL_MARKS, |kernel, mark_type| {
                let mut marked = BTreeSet::new();
                for &edgeuse in &offset_edgeuses {
                    kernel.check_cancelled(OP_SOLID)?;
                    marked.insert(edgeuse);
                    let mut radial = input_edgeuse_radial(original, edgeuse, OP_SOLID)?;
                    if marked.contains(&radial) {
                        continue;
                    }
                    // FindElement of a null mate finds nothing.
                    let mate = eu::mate(original, radial)?;
                    if let Some(mate) = mate.filter(|mate| {
                        offset_edgeuses.contains(mate) && !offset_edgeuses.contains(&radial)
                    }) {
                        radial = mate;
                        if marked.contains(&radial) {
                            continue;
                        }
                    }
                    // SE upstream: propagate Unported, ignore other errors but a defect. Not
                    // upstream (#13685): a folding tube's refusal is passed on, never dropped.
                    let status = self.mapped_edge_prefix(
                        kernel,
                        original,
                        edgeuse,
                        radial,
                        mark_type,
                        &marked,
                        notifications,
                    );
                    if let Err(e) = status {
                        if is_tube_refusal(&e) {
                            return Err(e);
                        }
                        super::p1::ignored_unless_defect(Err::<(), _>(e))?;
                    }
                }
                self.mate_pending_periodic_edges(
                    kernel,
                    original,
                    mark_type,
                    &marked,
                    notifications,
                    OP_SOLID,
                )
            })??;

            // cpp:745–753: ruled side walls for lamina edges (SE).
            if self.create_offset_solid() {
                for &edgeuse in &offset_edgeuses {
                    kernel.check_cancelled(OP_SOLID)?;
                    let edge = input_edgeuse_edge(original, edgeuse, OP_SOLID)?;
                    if eu::edge_is_lamina(original, edge)? {
                        let mut stores = NotificationStores {
                            records: &mut *notifications.records,
                            attributes: &mut *notifications.attributes,
                            key_of: notifications.result_key_of,
                        };
                        super::p1::ignored_unless_defect(self.build_side_wall_of_edgeuse_with(
                            kernel,
                            original,
                            Some(edgeuse),
                            Some(&mut NotifyState::from_kernel_stores(&mut stores)),
                        ))?;
                    }
                }
            }

            // cpp:776–846: vertex caps, in GetVertices order (SER).
            for vertex in bp1::vertices(original, None)? {
                kernel.check_cancelled(OP_SOLID)?;
                let cap = self.build_offset_of_vertex(kernel, original, Some(vertex))?;
                let Some(surface) = cap.surface else {
                    continue;
                };
                let mut stores = NotificationStores {
                    records: &mut *notifications.records,
                    attributes: &mut *notifications.attributes,
                    key_of: notifications.result_key_of,
                };
                let new_face = self.make_cap_face(
                    kernel,
                    surface,
                    cap.trim_curves,
                    cap.curve_orientations,
                    &loop_points,
                    &mut NotifyState::from_kernel_stores(&mut stores),
                )?;
                self.relate_vertex_face(vertex, new_face);
            }

            // cpp:874–882: hand over the temporary unstitched.
            if options.skip_stitch_merge {
                return present(self.take_offset_brep(), OP_SOLID, NO_OFFSET);
            }

            // cpp:887–902: a failed merge drops its partial result.
            let mut result = self.piecewise_merge(kernel, original, Some(&mut *notifications))?;
            // cpp:965: the stitch status is only asserted.
            crate::error::ignore_status(stitch::stitch_into_solid(kernel, &mut result))?;
            // (not upstream, solidcraft#33641) a rounded inset keeps the regions that are
            // cavity, as the extended one does (WR-667): where an edge's tube or a face's
            // offset crosses the planes' offsets beyond a corner of the body (a hole's offset
            // reaching past a corner's two walls), the merge closes a region between them
            // outside the cavity, and kept it as a lump of its own
            let cavities = self.inset_cavities(kernel, original, &mut result)?;
            // cpp:1009–1027: label the regions only when MakeManifold succeeds.
            if crate::error::ignored(crate::topology::brep::p5::make_manifold(
                kernel,
                &mut result,
                cavities.as_deref(),
                false,
            ))?
            .is_some()
            {
                for region in bp1::regions(&result, None)? {
                    let is_void = Some(region) == result.infinite_region();
                    result.region_mut(region)?.is_void = i32::from(is_void);
                }
            }
            // cpp:1046: delete the temporary, if PiecewiseMerge left one.
            let _ = self.take_offset_brep();
            Ok(result)
        })
    }

    /// Builds an extended-offset prefix with the original's face-selection order.
    ///
    /// Unlike rounded offset, this does not set `doing_boolean`. Empty inputs still
    /// claim/release a traversal mark, remove excess faces when requested and call
    /// p1's real `piecewise_merge`; they never bypass stitching with an empty result.
    /// Mutable input keeps lazy UV trim geometry from copied-face and tangency
    /// queries in the original arena, without adding constructive capability.
    fn do_extended_offset(
        &mut self,
        kernel: &mut Kernel,
        original: Option<&mut Brep>,
        notifications: &mut OffsetNotifications<'_>,
    ) -> Result<Brep> {
        let original = given(original, OP_EXTENDED, SM_ERR_NULL_POINTER)?;
        self.check_resolvable(OP_EXTENDED, original)?;
        // (not upstream, solidcraft#18301) a local operation's moved face whose loops touch
        // at a vertex has that vertex split into one per fan first: the moved surface meets
        // each side's walls in its own point (`split_moved_face_pinches`). The input here is
        // the local operation's own copy, which the built faces replace
        if self.operation() == OffsetOperation::LocalOperation {
            self.split_moved_face_pinches(kernel, original)?;
        }
        // Not upstream (solidcraft#29963): the bands of revolution whose inset is empty
        // between their two neighbours (a cylinder's rim chamfer under a wall thicker than
        // it can survive) are found before any face is offset: their sides are cut at the
        // same angles first, which splits edges of the source
        if self.inset()
            && self.extend_convex_edges()
            && self.local_faces.is_empty()
            && self.operation() != OffsetOperation::LocalOperation
        {
            self.eliminate_closed_bands(kernel, original, notifications)?;
        }
        // Not upstream (#18239): an inset whose opposite planar walls meet (a square boss
        // inset by half its width) is refused, as a round's collapse is below, unless the
        // walls are a branch certified empty below, whose offsets meet only on one plane and
        // hold no cavity (#22783). The planar faces' trims are settled first (T-2004), the
        // walls are read before any offset face is built from the source, and the decision
        // waits for the extinct branches.
        let meeting = if self.inset()
            && self.extend_convex_edges()
            && self.local_faces.is_empty()
            && self.operation() != OffsetOperation::LocalOperation
            && brep_is_manifold_solid(original)?
        {
            settle_planar_trims(kernel, original, OP_EXTENDED)?;
            let wall = self.offset_distance();
            let open = self.shell_faces().to_vec();
            Some((
                meeting_planar_insets(
                    kernel,
                    original,
                    &open,
                    wall,
                    self.create_offset_solid(),
                    OP_EXTENDED,
                )?,
                wall,
            ))
        } else {
            None
        };
        self.allocate_offset_brep(kernel, notifications)?;
        // (not upstream, solidcraft#18252) the recesses the move covers, before any reach
        if self.operation() == OffsetOperation::LocalOperation {
            self.find_covered_recesses(kernel, original)?;
        }
        let faces = bp1::faces(original, None)?;
        for id in faces {
            kernel.check_cancelled(OP_EXTENDED)?;
            if self.shell_faces().contains(&id) {
                // DoExtendedOffset builds no vertex caps from these loop points.
                let _ = self.copy_shell_face_prefix(kernel, original, id, true, notifications)?;
            } else {
                self.offset_face_prefix(kernel, original, id, true, notifications)?;
            }
        }
        // Not upstream (solidcraft#13704): the tangent edges of open faces whose wall's
        // offset, run straight on, crosses the open face are mated, not bridged
        self.record_open_face_crossings(kernel, original)?;

        let extinct = self.remove_extinct_branches(kernel, original, notifications)?;
        if let Some((meeting, wall)) = &meeting {
            meeting.refuse(&extinct, *wall, OP_EXTENDED)?;
        }
        let mapped = order_edgeuses_by_brep(original, &self.mapped_original_edgeuses())?;
        // (not upstream) a local operation's edges whose surfaces all stay are kept
        self.keep_unmoved_edges(original)?;
        with_mark_lock(kernel, ALL_MARKS, |kernel, mark_type| {
            // The same claimed mark reaches both mapped-edge passes. Source and
            // result keys stay disjoint through p1's synchronization and Copy calls.
            let mut marked = BTreeSet::new();
            // Not upstream (WR-346): mate the faces beside each collapsed face across it,
            // the round's rails becoming one sharp edge (their ends are trimmed by
            // TrimExtendedEdge, which also looks across collapsed faces).
            // the first collapsed face the mating could not bridge
            let mut unbridged: Option<FaceId> = None;
            let mut squeezed_extras: BTreeSet<EdgeuseId> = BTreeSet::new();
            if !self.eliminated_strip_extras.is_empty() {
                self.squeeze_eliminated_strip_extras(
                    kernel,
                    original,
                    &mapped,
                    &mut marked,
                    &mut squeezed_extras,
                    notifications,
                )?;
            }
            if !self.collapsed_faces.is_empty() {
                for &edgeuse in &mapped {
                    kernel.check_cancelled(OP_EXTENDED)?;
                    let Some(radial) = eu::radial(original, edgeuse)? else {
                        continue;
                    };
                    if radial == edgeuse {
                        continue;
                    }
                    let Some(collapsed) = self.radial_collapsed_face(original, radial)? else {
                        continue;
                    };
                    if !self.is_collapsed_rail(kernel, original, radial)?
                        || marked.contains(&edgeuse)
                    {
                        continue;
                    }
                    let across =
                        self.edgeuse_across_collapsed_face(kernel, original, Some(radial), None)?;
                    let offset_edgeuse = self.offset_edgeuse(edgeuse);
                    let offset_across = across.and_then(|a| self.offset_edgeuse(a));
                    let (Some(across), Some(offset_edgeuse), Some(offset_across)) =
                        (across, offset_edgeuse, offset_across)
                    else {
                        unbridged = unbridged.or(Some(collapsed));
                        continue;
                    };
                    let mut stores = NotificationStores {
                        records: &mut *notifications.records,
                        attributes: &mut *notifications.attributes,
                        key_of: notifications.original_key_of,
                    };
                    let mated =
                        super::p1::ignored_unless_defect(self.mate_edges_across_with_marked(
                            kernel,
                            original,
                            edgeuse,
                            across,
                            offset_edgeuse,
                            offset_across,
                            mark_type,
                            &marked,
                            &mut stores,
                            notifications.result_key_of,
                        ))?;
                    if mated.is_none() {
                        unbridged = unbridged.or(Some(collapsed));
                        continue;
                    }
                    marked.insert(edgeuse);
                    marked.insert(input_edgeuse_mate(original, edgeuse, OP_EXTENDED)?);
                    marked.insert(across);
                    marked.insert(input_edgeuse_mate(original, across, OP_EXTENDED)?);
                }
            }
            // On an inset shell with selected open faces (`shell_faces`), a tangent
            // edge between an open shell face (offset 0) and a kept face (offset inward
            // by `d`) becomes a `d`-wide step rather than a tangent intersection. Skip
            // those pairs in the convex-tangent extension pass and defer them until
            // after non-shell-tangent mapped edges run so adjacent wall mitres settle
            // the shared offset vertices first (`marked.insert(edgeuse)` in the main
            // loop stays unchanged for every edge use).
            // Not upstream (solidcraft#13704): where the kept face's offset, run straight
            // on, crosses the open face (`record_open_face_crossings`), there is no step:
            // the edge is mated with the others.
            let shell_faces_list = self.shell_faces().to_vec();
            let tan_tol = self.tangency_tol_degrees();
            let is_inset = self.inset();
            let crossing: BTreeSet<EdgeuseId> = mapped
                .iter()
                .copied()
                .filter(|&u| self.crosses_at_edgeuse(u))
                .collect();
            let is_shell_tangent =
                |k: &Kernel, orig: &mut Brep, eu: EdgeuseId, rad: EdgeuseId| -> Result<bool> {
                    if !is_inset || shell_faces_list.is_empty() {
                        return Ok(false);
                    }
                    if crossing.contains(&eu) || crossing.contains(&rad) {
                        return Ok(false);
                    }
                    let f1 = eu::face(orig, eu)?;
                    let f2 = eu::face(orig, rad)?;
                    let in1 = f1.is_some_and(|f| shell_faces_list.contains(&f));
                    let in2 = f2.is_some_and(|f| shell_faces_list.contains(&f));
                    if in1 == in2 {
                        return Ok(false);
                    }
                    let tan = eu2::is_tangent_sector(k, orig, eu, tan_tol, false, true)?;
                    Ok(tan)
                };

            if self.extend_convex_edges() {
                for &edgeuse in &mapped {
                    kernel.check_cancelled(OP_EXTENDED)?;
                    let radial = input_edgeuse_radial(original, edgeuse, OP_EXTENDED)?;
                    // (WR-346: mated across it above)
                    if self.radial_collapsed_face(original, radial)?.is_some() {
                        continue;
                    }
                    if marked.contains(&radial) {
                        continue;
                    }
                    let Some(radial) = select_radial(original, radial, &mapped, &marked)? else {
                        continue;
                    };
                    if is_shell_tangent(kernel, original, edgeuse, radial)? {
                        continue;
                    }
                    if eu2::is_tangent_sector(
                        kernel,
                        original,
                        edgeuse,
                        self.tangency_tol_degrees(),
                        false,
                        true,
                    )? {
                        self.mapped_edge_prefix(
                            kernel,
                            original,
                            edgeuse,
                            radial,
                            mark_type,
                            &marked,
                            notifications,
                        )?;
                        marked.insert(radial);
                        marked.insert(input_edgeuse_mate(original, radial, OP_EXTENDED)?);
                        marked.insert(edgeuse);
                        marked.insert(input_edgeuse_mate(original, edgeuse, OP_EXTENDED)?);
                    }
                }
            }

            // Not upstream: the intersections of the mates this loop is about to make worked
            // out ahead on the kept workers, each taken by its mate only where its inputs
            // read as they did here (`edgeuse::work_out_mates_ahead`). The pairs are the
            // loop's own, found by the same reads of the input with the marks it will set;
            // a pair that is not mated, or is mated otherwise, is only work done for
            // nothing. Nothing here writes to the B-reps, and a failed read only leaves
            // the mates to work their intersections out themselves.
            if let Ok(pairs) = (|| -> Result<Vec<(EdgeuseId, EdgeuseId)>> {
                let mut will_mark = marked.clone();
                let mut pairs = Vec::new();
                for &edgeuse in &mapped {
                    let radial = input_edgeuse_radial(original, edgeuse, OP_EXTENDED)?;
                    if self.radial_collapsed_face(original, radial)?.is_some() {
                        continue;
                    }
                    will_mark.insert(edgeuse);
                    if will_mark.contains(&radial) {
                        continue;
                    }
                    let edge = input_edgeuse_edge(original, edgeuse, OP_EXTENDED)?;
                    // (a lamina edge is extended, not mated)
                    if eu::edge_is_lamina(original, edge)? {
                        continue;
                    }
                    if let Some(radial) = select_radial(original, radial, &mapped, &will_mark)? {
                        pairs.push((edgeuse, radial));
                    }
                }
                Ok(pairs)
            })() {
                let _ = super::edgeuse::work_out_mates_ahead(
                    kernel,
                    self,
                    original,
                    &pairs,
                    notifications.result_key_of,
                );
            }

            let mut deferred_shell_tangents = Vec::new();
            let open_lenses = self.open_lens_candidates(original)?;
            let mut after_open_lenses = Vec::new();
            let mut opening_tubes = Vec::new();
            for &edgeuse in &mapped {
                kernel.check_cancelled(OP_EXTENDED)?;
                let mut radial = input_edgeuse_radial(original, edgeuse, OP_EXTENDED)?;
                // (WR-346: mated across it above)
                if self.radial_collapsed_face(original, radial)?.is_some() {
                    continue;
                }
                marked.insert(edgeuse);
                if marked.contains(&radial) {
                    continue;
                }
                let edge = input_edgeuse_edge(original, edgeuse, OP_EXTENDED)?;
                if !eu::edge_is_lamina(original, edge)? {
                    let Some(selected) = select_radial(original, radial, &mapped, &marked)? else {
                        continue;
                    };
                    radial = selected;
                }
                if let Some(tube) = self.opening_tube(kernel, original, edgeuse, radial)? {
                    self.refuse_closing_opening(original, &tube, &opening_tubes)?;
                    opening_tubes.push(tube);
                    continue;
                }
                if is_shell_tangent(kernel, original, edgeuse, radial)? {
                    deferred_shell_tangents.push((edgeuse, radial));
                    continue;
                }
                let mut spans = false;
                for lens in &open_lenses {
                    spans = spans || lens.spans(original, edge)?;
                }
                if spans {
                    after_open_lenses.push((edgeuse, radial));
                    continue;
                }
                self.mapped_edge_prefix(
                    kernel,
                    original,
                    edgeuse,
                    radial,
                    mark_type,
                    &marked,
                    notifications,
                )?;
            }

            // (not upstream, #24625) an edge where an open face's tangent step and another
            // neighbour part: the edges between its ends run on past it, trimmed once it is
            self.note_open_lenses(original, &open_lenses)?;
            for (edgeuse, radial) in after_open_lenses {
                kernel.check_cancelled(OP_EXTENDED)?;
                self.mapped_edge_prefix(
                    kernel,
                    original,
                    edgeuse,
                    radial,
                    mark_type,
                    &marked,
                    notifications,
                )?;
            }
            for (edgeuse, radial) in deferred_shell_tangents {
                kernel.check_cancelled(OP_EXTENDED)?;
                if self.around_open_lens(original, edgeuse, radial)? {
                    self.open_lens_steps.push((edgeuse, radial));
                    continue;
                }
                self.mapped_edge_prefix(
                    kernel,
                    original,
                    edgeuse,
                    radial,
                    mark_type,
                    &marked,
                    notifications,
                )?;
            }

            self.mate_pending_periodic_edges(
                kernel,
                original,
                mark_type,
                &marked,
                notifications,
                OP_EXTENDED,
            )?;
            // (those no mate took)
            self.mate_ssis_ahead.clear();

            for tube in opening_tubes {
                kernel.check_cancelled(OP_EXTENDED)?;
                self.build_opening_tube(kernel, &tube, notifications)?;
            }

            // Not upstream (WR-346): the offset of an edge along a collapsed face's end now
            // runs from the corner where the mated faces meet back to that corner: squeeze
            // it out. A collapsed face that could not be bridged leaves the offset open:
            // refuse it rather than build a body with holes.
            if !self.collapsed_faces.is_empty() {
                let strip_ends = self.strip_ends_to_merge(kernel, original, &mapped)?;
                for &edgeuse in &mapped {
                    kernel.check_cancelled(OP_EXTENDED)?;
                    let Some(radial) = eu::radial(original, edgeuse)? else {
                        continue;
                    };
                    if radial == edgeuse {
                        continue;
                    }
                    let Some(collapsed) = self.radial_collapsed_face(original, radial)? else {
                        continue;
                    };
                    if strip_ends.contains(&edgeuse)
                        || squeezed_extras.contains(&edgeuse)
                        || self.is_collapsed_rail(kernel, original, radial)?
                    {
                        continue;
                    }
                    if !self.squeeze_collapsed_end_edge(kernel, edgeuse, notifications)? {
                        unbridged = unbridged.or(Some(collapsed));
                    }
                }
                if let Some(face) = unbridged {
                    let distance = self.offset_distance();
                    let displacement = self
                        .collapsed_displacements
                        .iter()
                        .find(|&&(f, _)| f == face)
                        .map(|&(_, d)| d);
                    return Err(collapses(kernel, original, face, distance, displacement));
                }
            }

            // (not upstream) a face of two edges whose offset is empty is taken out, its
            // neighbours' offsets mated across it (the offset eliminates it)
            self.eliminate_empty_lenses(kernel, original, mark_type, &marked, notifications)?;
            // (not upstream, #24625) past an edge where an open face's tangent step and
            // another neighbour part, the offsets rebuilt with the step carried on
            self.rebuild_around_open_lenses(kernel, original, notifications)?;
            // (not upstream, #33621) a step up to an open face that a face's offset runs on
            // through: the step cut by it, and that face carried up to the opening
            self.rebuild_cut_open_steps(kernel, original, notifications)?;
            // (not upstream, solidcraft#18252) the recesses the move covers, closed
            self.rebuild_covered_recesses(kernel, original, notifications)?;

            // (not upstream, the executor's own split flags are the only path since
            // #2981: fork tangency-labs/smlib 5d428ae, 7ff0a94, 2e1bb8c): close the
            // loop gaps the offset leaves (a local operation's step walls' ends, a solid
            // offset's vertex where two consecutive edges' offsets run parallel), then split
            // the edges that run past a step wall's corner or a gap segment's end (after
            // WR-531's caps below, in the fork's order)
            self.reconstruct_periodic_boundaries(kernel, original, notifications)?;
            let gap_ends = self.close_loop_gaps(kernel, original, notifications)?;

            // Not upstream (WR-531; the fork's tangency-labs/smlib@d5dadaa): a vertex where
            // one face closes on itself to a point (a cone's apex, the tip of a drilled hole:
            // the seam is its only edge) has no edges whose offsets could meet there, and its
            // face's offset ends short of the point, on the circle the point's normals sweep
            // out. The point's offset is the sphere about it through that circle, as the
            // unextended offset builds it (BuildOffsetOfVertex: a strut vertex with one arc
            // to blend), a face of its whole surface the merge joins to the offset face along
            // the circle. (A local operation moves faces onto new surfaces and builds no
            // vertex offsets: there is no offset distance about a point to cap.)
            let capped = if self.operation() == OffsetOperation::LocalOperation {
                Vec::new()
            } else {
                bp1::vertices(original, None)?
            };
            for vertex in capped {
                kernel.check_cancelled(OP_EXTENDED)?;
                let edges = crate::topology::vertex::edges(original, vertex, None)?;
                let [only] = edges.as_slice() else {
                    continue;
                };
                // Not upstream (solidcraft#13704): a point where an open face closes on
                // itself (an open dome's pole) is not offset: the face stays where it is
                // and ends on no circle about the point. Its copy's edges are not the
                // boundary of a cap (a wall mated to the dome near its pole leaves a small
                // circle there, which is the wall's end).
                let uses = crate::topology::edge::edgeuses(original, *only, None, None)?;
                let mut open = !uses.is_empty();
                for edgeuse in uses {
                    open &= eu::face(original, edgeuse)?
                        .is_some_and(|f| self.shell_faces().contains(&f));
                }
                if open {
                    continue;
                }
                let cap = self.build_offset_of_vertex(kernel, original, Some(vertex))?;
                let Some(surface) = cap.surface else {
                    continue;
                };
                let mut stores = NotificationStores {
                    records: &mut *notifications.records,
                    attributes: &mut *notifications.attributes,
                    key_of: notifications.result_key_of,
                };
                let new_face = self.make_cap_face(
                    kernel,
                    surface,
                    Vec::new(),
                    Vec::new(),
                    &[],
                    &mut NotifyState::from_kernel_stores(&mut stores),
                )?;
                self.relate_vertex_face(vertex, new_face);
            }

            if self.operation() == OffsetOperation::LocalOperation {
                self.split_edges_at_step_corners(kernel, &gap_ends, notifications)?;
            }

            // Not upstream (WR-341, tangency-labs/solidcore#977): the excess faces are found
            // after the merge only, where each merged face lies wholly on the offset or
            // wholly in the excess. Upstream also removes them here (cpp:1580), where an
            // offset face is not trimmed yet, so one that bounds the offset can have an edge
            // inside the excess and be taken.

            if self.create_offset_solid() {
                for &edgeuse in &mapped {
                    kernel.check_cancelled(OP_EXTENDED)?;
                    let edge = input_edgeuse_edge(original, edgeuse, OP_EXTENDED)?;
                    if eu::edge_is_lamina(original, edge)? {
                        // SE, not SER, upstream: propagate Unported, ignore other errors but
                        // a defect.
                        let mut stores = NotificationStores {
                            records: &mut *notifications.records,
                            attributes: &mut *notifications.attributes,
                            key_of: notifications.result_key_of,
                        };
                        super::p1::ignored_unless_defect(self.build_side_wall_of_edgeuse_with(
                            kernel,
                            original,
                            Some(edgeuse),
                            Some(&mut NotifyState::from_kernel_stores(&mut stores)),
                        ))?;
                    }
                }
                self.side_walls_to_apexes(kernel, original, &mapped, notifications)?;
            }

            // cpp:1613–1703: retain owning-list order and the active face mark.
            // Temporarily replace each eligible surface before computing unrestricted
            // trim bounds; restore the original before reporting an out-of-domain error.
            self.extend_result_faces_prefix(kernel, mark_type, notifications)?;

            // Not upstream (WR-345, tangency-labs/solidcore#854): an offset face whose loops
            // cross (an inner loop's offset grown past the outer loop's) is rebuilt from the
            // stretches of its loops that bound it, before the merge sees it.
            self.resolve_crossing_loops(kernel, original, notifications)?;

            // (not upstream) each kept edge is the original edge on both its faces
            self.restore_kept_edges(kernel, original, notifications)?;

            // Opposing inset patches contribute no cavity where they coincide.
            // Preserve their non-overlapping regions before stitching the sheets.
            // Only a merged result trims: the stitch-only path takes its sheets as given.
            if self.inset()
                && self.merge_results()
                && self.operation() == OffsetOperation::SolidOffset
            {
                let mut temporary = present(self.take_offset_brep(), OP_EXTENDED, NO_OFFSET)?;
                let status = super::cancel::coincident_opposites(
                    self,
                    kernel,
                    original,
                    &mut temporary,
                    notifications,
                );
                self.set_offset_brep(temporary);
                status?;
            }

            // Not upstream (#21674): unmerged, an inset whose opposite planar walls' insets
            // crossed (a floor thinner than two walls) would keep the input's topology with
            // its faces crossing; it is refused, as walls meeting exactly are above.
            if self.inset()
                && !self.merge_results()
                && self.local_faces.is_empty()
                && self.operation() != OffsetOperation::LocalOperation
            {
                let mut offsets: Vec<(FaceId, Vec<FaceId>)> = Vec::new();
                for faceuse in self.faceuse_to_faces.all_firsts() {
                    let Some(face) = original.faceuse(faceuse)?.face else {
                        continue;
                    };
                    offsets.push((face, self.faceuse_to_faces.seconds(faceuse)));
                }
                let wall = self.offset_distance();
                let open = self.shell_faces().to_vec();
                let steps = self.crossing_witness_steps();
                if let Some(built) = self.offset_brep() {
                    refuse_crossing_planar_insets(
                        kernel,
                        original,
                        &open,
                        wall,
                        &offsets,
                        built,
                        steps,
                        OP_EXTENDED,
                    )?;
                }
            }

            // (not upstream, #32412) a local operation's moved face that breaks out through the
            // interior of a non-neighbour face without crossing any loop edge is merged so the
            // penetrated wall opens cleanly and material regions are selected by winding number.
            let breakthrough = self.operation() == OffsetOperation::LocalOperation
                && !self.merge_results()
                && notifications.merge_identities.is_some()
                && brep_is_manifold_solid(original)?
                && super::breakthrough::moved_breaks_through_non_neighbour(self, kernel, original)?;
            if breakthrough {
                super::breakthrough::mark_void_side_orientations(self, original, notifications)?;
                self.set_merge_results(true);
            }
            // (not upstream) stitched, not merged, a local operation's faces keep their ids
            let moved_skin = if self.operation() == OffsetOperation::LocalOperation
                && !self.merge_results()
                && brep_is_manifold_solid(original)?
            {
                super::breakthrough::skin_of_moved(self, original)?
            } else {
                BTreeMap::new()
            };

            let mut result = self.piecewise_merge(kernel, original, Some(&mut *notifications))?;
            // (WR-341: this also runs for a solid input whatever `m_bCreateOffsetSolid`
            // says: a sheet's side walls, built for an offset solid, run from the sheet
            // itself and would be taken for excess; a solid has none. A local operation has no
            // uniform offset distance, so excess faces are pruned by winding number below.)
            let remove_after_merge = self.operation() != OffsetOperation::LocalOperation
                && (!self.create_offset_solid() || brep_is_manifold_solid(original)?);
            if remove_after_merge {
                self.remove_excess_faces(kernel, original, &mut result)?;
            }
            // cpp:1772 is called even after stitching in PiecewiseMerge. Its
            // ordinary status is only asserted, but Unported must still defer.
            // Continuation cpp:1836–1920: MakeManifold status is ignored; on success
            // FindAndSetInfiniteRegion when >1 region (editing temporarily false),
            // refresh regions, set void flags by infinite-region identity, then
            // transfer result ownership and clear the executive temporary.
            // WR-455 (#855; tangency-labs/smlib@601d804): [`stitch_merged_offset`].
            let to_be_solid = self.create_offset_solid() || brep_is_manifold_solid(original)?;
            stitch_merged_offset(kernel, &mut result, to_be_solid)?;
            // WR-667 (tangency-labs/smlib@37af643): an inset keeps the regions that are
            // cavity, not every finite region (upstream's TODO here: "we will need to
            // select regions to keep"). Where the body is no thicker than the wall, the
            // offsets of a floor's two faces cross and the merge closes the region
            // between them, touching the cavity's pieces along edges; kept, the cavity
            // was no manifold solid and the shell failed (1001). (SER.)
            //
            // Only a choice between two or more finite regions can select anything: with
            // one, `make_manifold` keeps it whether it is cavity or not (a lone cavity
            // region is every region; a lone other region leaves no cavity to keep), so
            // the body's point solves are not run for it, nor the live classification
            // whose trims, caches and tolerance growth they would leave on `result`.
            let cavities = self.inset_cavities(kernel, original, &mut result)?;
            let select = cavities.is_some();
            // (not upstream, #18570) a local operation (Offset Face, Draft) keeps the body's
            // cavities: `make_manifold` with no regions given keeps every finite region and
            // deletes the faces between two of them, the walls of a hollowed body's cavity
            // among them, which filled the cavity in. The regions kept are the material
            // ones, read from the faces ([`p5::alternating_void_flags`]); the cavity's
            // walls stay, between a kept region and one that is not.
            let (material, has_winding) = if !select
                && self.operation() == OffsetOperation::LocalOperation
            {
                if breakthrough {
                    let winding =
                        super::breakthrough::material_regions_by_winding(&result, notifications);
                    super::breakthrough::clear_void_side_orientations(&result, notifications)?;
                    (winding?, true)
                } else {
                    let alt = crate::topology::brep::p5::alternating_void_flags(&result)?
                        .filter(|flags| flags.values().filter(|&&v| v).count() > 1)
                        .map(|flags| {
                            flags
                                .into_iter()
                                .filter(|&(_, v)| !v)
                                .map(|(r, _)| r)
                                .collect()
                        })
                        .unwrap_or_default();
                    (alt, false)
                }
            } else {
                (Vec::new(), false)
            };
            let keep = if let Some(cavities) = cavities.as_deref() {
                Some(cavities)
            } else if has_winding || !material.is_empty() {
                Some(material.as_slice())
            } else {
                None
            };
            // MakeManifold exists in p5, but its remaining metadata/topology
            // adapters must still propagate Unported even though native ignores
            // ordinary errors. Do not turn that partial path into empty success.
            let manifold_ok = if has_winding {
                // On the breakthrough winding path, propagate every `make_manifold` error
                // (empty material selection as `NoRegionsToKeepGiven`, or any extraction
                // failure on a nonempty selection) so region labelling runs only after
                // extraction succeeds.
                crate::topology::brep::p5::make_manifold(kernel, &mut result, keep, false)?;
                true
            } else {
                crate::error::ignored(crate::topology::brep::p5::make_manifold(
                    kernel,
                    &mut result,
                    keep,
                    false,
                ))?
                .is_some()
            };
            if manifold_ok {
                if bp1::regions(&result, None)?.len() > 1 {
                    let previous = result.editing_enabled();
                    result.set_editing_enabled(false);
                    let status = stitch::find_and_set_infinite_region(
                        kernel,
                        &mut result,
                        None,
                        bp1::SetRegionVoidType::InfiniteRegionSwap,
                        None,
                    );
                    result.set_editing_enabled(previous);
                    status?;
                }
                for region in bp1::regions(&result, None)? {
                    let is_void = Some(region) == result.infinite_region();
                    result.region_mut(region)?.is_void = i32::from(is_void);
                }
                // (not upstream, #18570) the cavities kept above are void again
                if !material.is_empty() {
                    crate::topology::brep::p5::set_alternating_void_flags(&mut result)?;
                }
                // (not upstream) the outer skin did not close and was dropped, and the hollows
                // of the body or its other pieces were kept as the body: refused as the same skin
                // alone is
                if super::breakthrough::moved_skin_lost(&result, &moved_skin)? {
                    let what = crate::error::offset::Unsoundness::NotManifoldSolid;
                    return Err(SolidError::offset(
                        OP_EXTENDED,
                        OffsetFailure::Unsound { what },
                    ));
                }
            }
            let _ = self.take_offset_brep();
            Ok(result)
        })?
    }
}

/// Pure shell API: NER, then validate each selected face before copying.
///
/// Each selection is `Some((origin_brep_id, face_id))`; `None` represents native
/// null. The caller must assign distinct `BrepId`s to distinct live B-reps, and
/// selections must be faces of the identified source (native 1007 otherwise, checked
/// before the copy, including when the distance is too small). Duplicates and order
/// are kept.
/// The source is copied with the real `SmBrep` copy constructor (attributes copied,
/// analytics added, as its defaults) under `copy`'s identities, each selection is
/// mapped to its copy through the original-to-copy map (`SM_ERR` for a missing or
/// non-face mapping), and [`OffsetExecutive::shell_brep`] runs on the copy with the
/// options unchanged. The working copy is dropped unless the shell consumed or
/// returned it; the source is never modified.
///
/// # Errors
///
/// Native 1007 for a null source or an invalid selection; those of the copy and of
/// the shell, unchanged (`SER`).
pub fn api_shell_brep_full(
    kernel: &mut Kernel,
    original: Option<BrepRef<'_, BrepId>>,
    options: ShellOptions,
    faces: &[Option<FaceKey>],
    copy: &ShellCopyIdentities<'_>,
    notifications: &mut OffsetNotifications<'_>,
) -> Result<Brep> {
    api_shell_brep_full_as(
        kernel,
        original,
        options,
        faces,
        copy,
        notifications,
        OpenSplits::Joined,
    )
}

/// [`api_shell_brep_full`] with the pieces of one surface among `faces` as `splits` says.
fn api_shell_brep_full_as(
    kernel: &mut Kernel,
    original: Option<BrepRef<'_, BrepId>>,
    options: ShellOptions,
    faces: &[Option<FaceKey>],
    copy: &ShellCopyIdentities<'_>,
    notifications: &mut OffsetNotifications<'_>,
    splits: OpenSplits,
) -> Result<Brep> {
    crate::profile::profile_scope!(kernel, "offset::shell");
    let original = given(original, OP_API_SHELL, SM_ERR_INVALID_INPUT)?;
    validate_shell_faces(original, faces)?;

    // cpp:2389–2393: SmCopyBrepMap sOriginalToCopyMap; new SmBrep(*pBrep, NULL,
    // &sOriginalToCopyMap) with bCopyAttributes = bAddAnalytics = TRUE.
    let mut original_to_copy = CopyBrepMap::new();
    // (not upstream) the source's own attributes go to the caller's stores, so the
    // copy's Copy notifications carry them to the working copy (bCopyAttributes)
    attributes::seed_attributes(
        original.brep,
        notifications.original_key_of,
        notifications.attributes,
    )?;
    let mut working = {
        let source_key = notifications.original_key_of;
        let mut stores = NotificationStores {
            records: &mut *notifications.records,
            attributes: &mut *notifications.attributes,
            key_of: copy.key_of,
        };
        NotifyState::from_kernel_stores(&mut stores).with_kernel_env(kernel, |kernel, env| {
            bp3::copy_brep(
                kernel,
                env,
                original.brep,
                source_key,
                None,
                Some(&mut original_to_copy),
                true,
                true,
            )
        })?
    };

    // (not upstream) the working copy's attributes are those the copy notified into the
    // caller's stores; the shell must not seed them a second time
    working.set_attributes(AttributeStore::default());

    // cpp:2395–2404: map every selection in order.
    let mut working_faces = Vec::with_capacity(faces.len());
    for (_, face) in faces.iter().flatten() {
        match original_to_copy.get_at(Some(EntityRef::Face(*face)))? {
            Some(EntityRef::Face(mapped)) => working_faces.push(mapped),
            _ => return Err(defect(OP_API_SHELL, SELECTION_NOT_COPIED, SM_ERR)),
        }
    }

    // cpp:2406–2420: the working copy is the shell's original. A copy the shell
    // neither consumed nor returned is dropped with the outcome's retained input.
    let source_lists = |result: bool, region: RegionId| {
        if result {
            (notifications.boolean_source_lists)(true, region)
        } else {
            (copy.boolean_source_lists)(region)
        }
    };
    let mut working_notifications = OffsetNotifications {
        records: &mut *notifications.records,
        attributes: &mut *notifications.attributes,
        original_key_of: copy.key_of,
        result_key_of: notifications.result_key_of,
        original_curve_ref: copy.curve_ref,
        result_curve_ref: notifications.result_curve_ref,
        boolean_source_lists: &source_lists,
        result_brep: notifications.result_brep,
        merge_identities: notifications.merge_identities,
    };
    let outcome = OffsetExecutive::shell_brep_as(
        kernel,
        working,
        options,
        &working_faces,
        &mut working_notifications,
        splits,
    );
    let mut result = outcome.result?;
    // `shell_brep` already rewrote the port's cached topology at its hand-back, after
    // the Boolean, the stitch and the exact-edge pass; the only later step is the
    // tolerance growth below, which never changes the use links those fields derive
    // from (`offset_brep`, unlike the shell, does not refresh its own result, so its
    // wrapper keeps its refresh).
    update_result_tolerances(kernel, &mut result)?;
    // (not upstream, #2136 / #2372: a cancel a status-ignoring helper absorbed still
    // ends the shell as `Cancelled`, never `Ok`)
    kernel.check_cancelled(OP_API_SHELL)?;
    Ok(result)
}

/// Full-offset API: guard native null with 1007, then call the static executive.
/// Unlike the shell API this wrapper does not make a topology copy; lazy UV trim
/// geometry updates require mutable access to the caller's original arena.
pub fn api_offset_brep_full(
    kernel: &mut Kernel,
    original: Option<&mut Brep>,
    options: OffsetOptions,
    notifications: &mut OffsetNotifications<'_>,
) -> Result<Brep> {
    crate::profile::profile_scope!(kernel, "offset::offset");
    let original = given(original, OP_API_OFFSET, SM_ERR_INVALID_INPUT)?;
    let mut result = offset_brep(kernel, original, options, notifications)?;
    // (not upstream: the port's cached topology, true again for the caller)
    result.refresh_cached_topology();
    update_result_tolerances(kernel, &mut result)?;
    // (not upstream, #2136 / #2372: a cancel a status-ignoring helper absorbed still
    // ends the offset as `Cancelled`, never `Ok`)
    kernel.check_cancelled(OP_API_OFFSET)?;
    Ok(result)
}

/// (not upstream) [`api_offset_brep_full`] with notification identities of its own:
/// for a caller that keeps no notification stores. The source's attributes
/// ([`Brep::add_attribute`]) reach the result as upstream's notifications carry them
/// (each offset face copies its source face's, `SmOffsetExecutive.cpp:1237`); the
/// source keeps its own, and its [`Brep::key`] is restored.
///
/// # Errors
///
/// Those of [`api_offset_brep_full`].
pub fn offset_brep_simple(
    kernel: &mut Kernel,
    original: &mut Brep,
    options: OffsetOptions,
) -> Result<Brep> {
    let saved_key = original.key();
    original.set_key(attributes::original_key(EntityRef::Brep(BrepId::from_index(0))).key);
    let mut records = attributes::simple_records(original);
    let mut store = AttributeStore::default();
    let mut notifications = OffsetNotifications {
        records: &mut records,
        attributes: &mut store,
        original_key_of: &attributes::original_key,
        result_key_of: &attributes::result_key,
        original_curve_ref: &attributes::original_curve,
        result_curve_ref: &attributes::result_curve,
        boolean_source_lists: &attributes::source_lists,
        result_brep: attributes::result_key(EntityRef::Brep(BrepId::from_index(0))),
        merge_identities: Some(&attributes::SimpleIdentities),
    };
    let result = api_offset_brep_full(kernel, Some(original), options, &mut notifications);
    original.set_key(saved_key);
    result
}

/// (not upstream) [`local_operation`](crate::topology::brep::local_operation::local_operation)
/// with notification identities of its own, as [`offset_brep_simple`]: for a caller that
/// keeps no notification stores (`SmBrep::LocalOperation` on a B-rep of the caller's).
/// The B-rep's attributes stay on its faces as upstream's notifications carry them; its
/// [`Brep::key`] is restored. A complete inward cylindrical or conical draft with fixed
/// axial end planes uses its exact closed radial removal volume before the executive;
/// this also trims intervening walls against the drafted support.
///
/// # Errors
///
/// Those of [`local_operation`](crate::topology::brep::local_operation::local_operation).
pub fn local_operation_simple(
    kernel: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    surfaces: Vec<crate::surface::surface::Surface>,
) -> Result<()> {
    local_operation_simple_for_thread(kernel, b, faces, surfaces, false)
}

pub(crate) fn local_operation_simple_for_thread(
    kernel: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    surfaces: Vec<crate::surface::surface::Surface>,
    rounded_seam_joined: bool,
) -> Result<()> {
    if crate::topology::brep::local_operation::contract_complete_cone(kernel, b, faces, &surfaces)?
        .is_some()
    {
        return Ok(());
    }
    let saved_key = b.key();
    b.set_key(attributes::original_key(EntityRef::Brep(BrepId::from_index(0))).key);
    let mut records = attributes::simple_records(b);
    let mut store = AttributeStore::default();
    let mut notifications = OffsetNotifications {
        records: &mut records,
        attributes: &mut store,
        original_key_of: &attributes::original_key,
        result_key_of: &attributes::result_key,
        original_curve_ref: &attributes::original_curve,
        result_curve_ref: &attributes::result_curve,
        boolean_source_lists: &attributes::source_lists,
        result_brep: attributes::result_key(EntityRef::Brep(BrepId::from_index(0))),
        merge_identities: Some(&attributes::SimpleIdentities),
    };
    let result = crate::topology::brep::local_operation::local_operation_for_thread(
        kernel,
        b,
        faces,
        surfaces,
        &mut notifications,
        rounded_seam_joined,
    );
    b.set_key(saved_key);
    result
}

/// (not upstream) [`shell_brep_simple_reporting`]'s body, without its report of the seam
/// turns that failed: such a turn moves no point of the body (`shell_seams`), so a caller
/// that only takes the body loses nothing of it.
///
/// # Errors
///
/// Those of [`shell_brep_simple_reporting`].
pub fn shell_brep_simple(
    kernel: &mut Kernel,
    original: &Brep,
    options: ShellOptions,
    faces: &[FaceId],
) -> Result<Brep> {
    shell_brep_simple_reporting(kernel, original, options, faces).map(|made| made.shell)
}

/// (not upstream) [`api_shell_brep_full`] with notification identities of its own,
/// on faces of `original` (`faces` removed: open faces; empty: a closed shell). The
/// source's attributes reach the result as upstream's notifications carry them; the
/// source is not changed. The working copy's cones and cylinders have their seams turned
/// clear of the holes in them first, and the faces the shell keeps are turned back after
/// it (`shell_seams`, solidcore#3353). A turn that fails leaves its face's seam where it
/// was and is reported with its cause in [`SimpleShell::seams`]; it refuses nothing.
///
/// Where that shell is refused, it is made again with the seams also turned clear of the
/// features that break their faces' rims (a notch cut into a cylinder's rim), and with the
/// faces a seam splits apart joined first (#18285): a seam whose end the notch's offset
/// moves off the rim, or a sliver beside a seam whose offset is empty, refuses the offset.
/// Where that still fails, ring-torus bands can also turn their meridians clear of a
/// notched rim (#25115), and after that a sphere whose rims do not run round its axis is
/// placed about the axis they do (#31454), that shell kept only where it passes the full
/// check. Each retry must turn a new seam. The first shell
/// that builds is kept, and if none builds the first refusal stands, unless a retry was
/// cancelled; the last retry's own refusal follows its message, so a reader sees how far the
/// retry got (#22792).
///
/// Where all of these are refused and open faces are pieces of one surface, which the shell
/// joins (`open_splits`), they are made again with the pieces kept apart: walls whose insets
/// meet each other before they reach the opening (a block open at a round along its edge) build
/// with the round in two pieces and are refused with it in one (solidcraft#33991).
///
/// # Errors
///
/// Those of [`api_shell_brep_full`]; a cancellation, or an unported step, of a seam's turn.
pub fn shell_brep_simple_reporting(
    kernel: &mut Kernel,
    original: &Brep,
    options: ShellOptions,
    faces: &[FaceId],
) -> Result<SimpleShell> {
    kernel.work_counters.add_shell();
    let refused =
        match shell_trying_clearances(kernel, original, options, faces, OpenSplits::Joined) {
            Err(e) if !e.is_cancelled() => e,
            r => return r,
        };
    if options.offset.distance >= 0.0 {
        return Err(refused);
    }
    match super::open_splits::any(kernel, original, faces) {
        Ok(false) => return Err(refused),
        Err(e) if e.is_cancelled() => return Err(e),
        // where even finding them fails, it fails the join too
        Ok(true) | Err(_) => {}
    }
    match shell_trying_clearances(kernel, original, options, faces, OpenSplits::Apart) {
        Err(e) if !e.is_cancelled() => Err(refused),
        r => r,
    }
}

/// [`shell_brep_simple_reporting`] with the open faces' pieces as `splits` says: the shell,
/// and where it is refused the retries with the seams turned clear.
fn shell_trying_clearances(
    kernel: &mut Kernel,
    original: &Brep,
    options: ShellOptions,
    faces: &[FaceId],
    splits: OpenSplits,
) -> Result<SimpleShell> {
    use crate::offset::shell_seams::Clearance;
    let refused = {
        let (mut source, mut cleared) = cleared_source(kernel, original, faces, Clearance::Holes)?;
        match shell_of_cleared(kernel, &mut source, &mut cleared, options, faces, splits) {
            Err(e) if !e.is_unported_or_cancelled() => e,
            r => return r,
        }
    };
    match shell_with_rim_clearance(kernel, original, options, faces, splits) {
        Ok(Ok(shell)) => Ok(shell),
        Err(e) if e.is_cancelled() => Err(e),
        Ok(Err(Some(retry))) => Err(refused.with_retry("with the seams turned clear", retry)),
        _ => Err(refused),
    }
}

/// Try the cone and cylinder rim clearance first so a shell it can already build keeps
/// its parameterisation. Apply the toroidal clearance to the same working copy only after
/// that attempt, and place the spheres' poles on a fresh copy last: the rim clearance can run
/// a half ball's seam across its face, pole to pole, and then neither part of the face has the
/// rim's axis (#31454). A shell made with a seam turned so keeps poles on its rim; it is the
/// answer only where the one with the sphere placed is refused. `Ok(Err(_))` means no further
/// shell was built: it holds the last retry's refusal, `None` where no clearance turned a seam
/// to try or no try was refused for a reason of its own (an unported step, work given up).
fn shell_with_rim_clearance(
    kernel: &mut Kernel,
    original: &Brep,
    options: ShellOptions,
    faces: &[FaceId],
    splits: OpenSplits,
) -> Result<core::result::Result<SimpleShell, Option<SolidError>>> {
    use crate::offset::shell_seams::{seams_clear_of_loops, Clearance};
    let tori = Clearance::TorusRims(options.offset.distance);
    let (mut source, mut cleared) = cleared_source(kernel, original, faces, Clearance::Features)?;
    let mut tried = cleared.features;
    let mut refusal = None;
    let mut pole_on_rim = None;
    for clearance in [Clearance::Features, tori, Clearance::SpherePoles] {
        if clearance == Clearance::SpherePoles {
            (source, cleared) = match cleared_source(kernel, original, faces, clearance) {
                Err(e) if !e.is_cancelled() => break,
                r => r?,
            };
            tried = cleared.features;
        }
        if clearance == tori || (clearance == Clearance::SpherePoles && tried > 0) {
            let more = match seams_clear_of_loops(kernel, &mut source, faces, tori) {
                Err(e) if !e.is_cancelled() => break,
                r => r?,
            };
            if clearance == tori {
                tried = more.features;
            }
            cleared.turned.extend(more.turned);
            cleared.not_cleared.extend(more.not_cleared);
        }
        if tried == 0 {
            continue;
        }
        match shell_of_cleared(kernel, &mut source, &mut cleared, options, faces, splits) {
            // A ball whose rim another face breaks (at a block's corner) can close about its new
            // axis with a vertex off its faces: the first refusal says more than that body's.
            Ok(made) if clearance == Clearance::SpherePoles => {
                let mut copy = made.shell.clone_standing_for_self()?;
                let checked = crate::error::ignored(standing(kernel, &mut copy))?;
                if checked.is_some_and(|s| s.check.failures().next().is_none()) {
                    return Ok(Ok(made));
                }
            }
            Ok(made) if cleared.pole_on_rim => {
                pole_on_rim.get_or_insert(made);
            }
            Ok(made) => return Ok(Ok(made)),
            Err(e) if e.is_cancelled() => return Err(e),
            Err(e) if e.is_unported_or_cancelled() => break,
            Err(e) => refusal = Some(e),
        }
    }
    Ok(pole_on_rim.ok_or(refusal))
}

/// The shell of the working copy `source` ([`cleared_source`]), its seams turned back by
/// `cleared` on the faces the shell keeps.
///
/// # Errors
///
/// Those of [`api_shell_brep_full`]; a cancellation, or an unported step, of a seam's turn.
fn shell_of_cleared(
    kernel: &mut Kernel,
    source: &mut Brep,
    cleared: &mut crate::offset::shell_seams::SeamsCleared,
    options: ShellOptions,
    faces: &[FaceId],
    splits: OpenSplits,
) -> Result<SimpleShell> {
    let source_id = BrepId::from_index(0);
    source.set_key(attributes::original_key(EntityRef::Brep(source_id)).key);
    let mut records = attributes::simple_records(source);
    let mut store = AttributeStore::default();
    let mut notifications = OffsetNotifications {
        records: &mut records,
        attributes: &mut store,
        original_key_of: &attributes::original_key,
        result_key_of: &attributes::result_key,
        original_curve_ref: &attributes::original_curve,
        result_curve_ref: &attributes::result_curve,
        boolean_source_lists: &attributes::source_lists,
        result_brep: attributes::result_key(EntityRef::Brep(source_id)),
        merge_identities: Some(&attributes::SimpleIdentities),
    };
    let selections: Vec<Option<FaceKey>> = faces.iter().map(|&f| Some((source_id, f))).collect();
    let mut shell = api_shell_brep_full_as(
        kernel,
        Some(BrepRef {
            brep: source,
            handle: source_id,
        }),
        options,
        &selections,
        &ShellCopyIdentities {
            key_of: &attributes::copy_key,
            curve_ref: &attributes::copy_curve,
            boolean_source_lists: &attributes::copy_source_lists,
        },
        &mut notifications,
        splits,
    )?;
    let not_restored = crate::offset::shell_seams::seams_back(kernel, &mut shell, &cleared.turned)?;
    Ok(SimpleShell {
        shell,
        seams: SeamReport {
            not_cleared: core::mem::take(&mut cleared.not_cleared),
            not_restored,
        },
    })
}

/// Not upstream (solidcore#3762): the sharp inset of the solid `b` (`options` an inward
/// offset with its convex edges extended) made from `b` with every neck narrower than two
/// insets cut out ([`super::consumed::bridge_cut`]): each head's inset, the neck holding
/// none. `None` where `options` is no sharp inset or `b` has no such neck. For a caller
/// whose plain inset of `b` was refused.
///
/// # Errors
///
/// Those of the cut and of the offset of what is left.
pub fn inset_cutting_necks(
    kernel: &mut Kernel,
    b: &Brep,
    options: OffsetOptions,
) -> Result<Option<Brep>> {
    if !(options.distance < 0.0 && options.extend_convex_edges) {
        return Ok(None);
    }
    let t = -options.distance;
    // keeping the faces' definitions: every face the inset keeps is offset by its own
    // definition (a round by its radius), as the plain inset offsets `b` itself
    let mut source = b.clone_standing_for_self_keeping_definitions()?;
    let mut cut_any = false;
    for _ in 0..b.face_list().len() {
        let Some(cut) = super::consumed::bridge_cut(kernel, &source, &[], t)? else {
            break;
        };
        source = cut;
        cut_any = true;
    }
    if !cut_any {
        return Ok(None);
    }
    offset_brep_simple(kernel, &mut source, options).map(Some)
}

/// Not upstream (solidcore#3762): the cavity of the sharp inward shell of `original` made
/// from `original` with its necks narrower than two walls cut out
/// ([`super::consumed::regularize_with`]), the openings `faces` found again on their planes;
/// `None` where it has no such neck or that offset fails too (the caller keeps its own).
fn shell_cutting_necks(
    kernel: &mut Kernel,
    original: &Brep,
    options: ShellOptions,
    faces: &[FaceId],
    notifications: &mut OffsetNotifications<'_>,
) -> Result<Option<Brep>> {
    let t = -options.offset.distance;
    let mut attributed = original.clone_standing_for_self_keeping_definitions()?;
    attributes::write_back_attributes(
        &mut attributed,
        notifications.original_key_of,
        notifications.attributes,
    )?;
    let Some((mut source, open)) =
        super::consumed::regularize_with(kernel, &attributed, faces, t, true)?
    else {
        return Ok(None);
    };
    match super::isolated::shell_offset(kernel, &mut source, options, &open, false, notifications) {
        Ok(made) if brep_is_manifold_solid(&made)? => Ok(Some(made)),
        Err(e) if e.is_cancelled() => Err(e),
        _ => Ok(None),
    }
}

pub fn run_shell_offset(
    kernel: &mut Kernel,
    original: &mut Brep,
    options: ShellOptions,
    faces: &[FaceId],
    notifications: &mut OffsetNotifications<'_>,
    splits: OpenSplits,
) -> Result<Brep> {
    // Both a consumed protrusion and a chart seam crossed by an expanding bore
    // change the cavity's boundary, not the skin shell_difference subtracts from.
    let regularized = if options.offset.distance < 0.0
        && options.offset.extend_convex_edges
        && brep_is_manifold_solid(original)?
    {
        let t = -options.offset.distance;
        let mut attributed = original.clone_standing_for_self_keeping_definitions()?;
        attributes::write_back_attributes(
            &mut attributed,
            notifications.original_key_of,
            notifications.attributes,
        )?;
        // (not upstream, solidcore#3454) an edge whose inset passes the opening's plane:
        // the source is cut at that plane and each side's cavity made on its own
        if let Some(cavity) =
            super::past_opening::cavity(kernel, &attributed, faces, options, notifications)?
        {
            return Ok(cavity);
        }
        let clipped = super::consumed::regularize(kernel, &attributed, faces, t)?;
        let was_clipped = clipped.is_some();
        let (mut source, mut open) = clipped.unwrap_or_else(|| (attributed, faces.to_vec()));
        // (not upstream, solidcraft#33991) an open face that ends before a wall's offset meets
        // its surface, at a split from the next open face on that surface
        let joined = splits == OpenSplits::Joined
            && super::open_splits::join(kernel, &mut source, &mut open, t)?;
        let sharpened = super::cancel::privately(kernel, |kernel| {
            crate::offset::offset_faces::sharpen_inside_rounds(kernel, &mut source, &open, t)
        })?;
        let seams = super::spline_seams::clear_crossed_seams(kernel, &mut source, &open, t)?;
        let triangles = !open.is_empty() && chart_planar_triangles(kernel, &mut source, &open)?;
        (was_clipped || joined || sharpened || seams || triangles)
            .then_some((source, open, triangles))
    } else {
        None
    };
    let Some((mut source, open, triangles)) = regularized else {
        let mut executive = configured_shell_executive(original, options, faces);
        // (not upstream) a runaway fit's offset is built to a coarser tolerance, which its
        // result states ([`super::p1::runaway_fit_tolerance`]); any other keeps the body's
        if let Some(coarse) = super::p1::runaway_fit_tolerance(
            kernel,
            original,
            options.offset.distance,
            options.offset.extend_convex_edges,
            faces,
        )? {
            executive.set_approximation_tol_3d(coarse);
        }
        executive.use_creator_tangency_tol(kernel);
        return executive.do_solid_offset(
            kernel,
            Some(original),
            SolidOffsetOptions::default(),
            notifications,
        );
    };
    super::isolated::shell_offset(
        kernel,
        &mut source,
        options,
        &open,
        triangles,
        notifications,
    )
}
