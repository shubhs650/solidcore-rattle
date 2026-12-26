// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::feature_executive` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::feature_executive::*;
pub(crate) use ::solidcore_blend2::blend::feature_executive::*;
pub(crate) use ::solidcore_blend3::blend::feature_executive::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use crate::boolean::merge::p3::BooleanDriver;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::boolean::BooleanFailure;
use crate::error::defeature::DefeatureFailure;
use crate::error::{
    ignore_status, EntityRef, Failure, Reason, Result, SolidError, SM_ERR, SM_ERR_ASSERT_FAILURE,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::BooleanOperation;
use crate::geom::context::{with_mark_lock, MarkType, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{self, SmallTopoType};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_drop_lib::boundary_moves::refused_projection;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::topology::brep::p1 as bp1;
use crate::topology::face::p3::{
    FaceBreps, FaceIntersectOptions, FaceIntersection, IntersectObjects,
};
use crate::topology::topology_traverser::{self as traverser, Entity, Marks};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, LoopId, VertexId};

pub mod annular;
pub mod trim_neighbours;

/// Methods of [`FeatureExecutive`] that need more than its own crate has.
pub trait FeatureExecutiveInBlend4<'a>: Sized {
    fn annular_supports(&self, k: &Kernel, feature: usize) -> Result<Option<[FaceId; 2]>>;
    fn do_defeature(&mut self, k: &mut Kernel) -> Result<Vec<KeptFeature>>;
    fn take_off(&mut self, k: &mut Kernel) -> Result<Vec<KeptFeature>>;
}

impl<'a> FeatureExecutiveInBlend4<'a> for FeatureExecutive<'a> {
    /// The two retained supports whose surfaces can span a feature's circular
    /// boundary loops. Call after adding the feature, before partitioning the base.
    /// [`Self::do_defeature`] checks the extension lengths and the other retained faces.
    ///
    /// # Errors
    ///
    /// An invalid feature index, or failure to read its boundary geometry.
    fn annular_supports(&self, k: &Kernel, feature: usize) -> Result<Option<[FaceId; 2]>> {
        let feature = self
            .features
            .get(feature)
            .ok_or_else(|| SolidError::invalid_input(OP, "the feature index is out of range"))?;
        Ok(annular::Closure::of(k, self.base, feature)?.map(|c| c.supports()))
    }

    /// `DoDefeature`: partitions each feature, builds its patches and applies them
    /// (their statuses ignored); the base B-rep is edited in place.
    ///
    /// Not upstream (WR-656): a feature that was not partitioned, or whose base patch could
    /// not be built, is not taken off. Upstream leaves its hole open, with success, for the
    /// caller to put back with `RestoreFeatures`. A batch containing an annular closure
    /// puts a refused partition back immediately so subsequent closures see a closed
    /// body. Other batches restore their kept features at the end. The kept features are returned,
    /// each naming the base loop edge of its open hole and, when its patch's construction
    /// said, why it was not built ([`KeptFeature::limit`], #3218), and the executive drops
    /// them, as `RestoreFeatures` does. When no feature comes off, the call is refused at the
    /// first kept feature's loop edge, with its limit ([`Reason::Defeature`]) or `SM_ERR`; a feature that cannot be put back (one whose
    /// partition failed part way has nothing to restore) refuses the call too. Every exit
    /// that is not a success, these refusals, an unported callee and a cancellation, puts the
    /// base B-rep back as it was (a [`Brep::snapshot`] taken first, on every call: a copy of
    /// the base is the price of that guarantee) and drops the executive's features, so a
    /// failed call leaves the base untouched.
    ///
    /// After a partial success the kept features are gone from [`Self::features`], so the
    /// indices [`KeptFeature::feature`] names (those when the call began) no longer index it.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from a callee and [`SolidError::Cancelled`]; dangling ids;
    /// [`SolidError::Failed`] with [`Reason::Defeature`] (the first kept feature's limit),
    /// or `SM_ERR` where its construction named none, at a loop edge of the base when no
    /// feature comes off and one was kept; `SM_ERR` when a kept feature cannot be put back.
    /// The base is put back as it was in each case.
    fn do_defeature(&mut self, k: &mut Kernel) -> Result<Vec<KeptFeature>> {
        let saved = self.base.snapshot()?;
        match self.take_off(k) {
            Ok(kept) => Ok(kept),
            Err(e) => {
                self.put_back(saved);
                Err(e)
            }
        }
    }

    /// [`Self::do_defeature`]'s work on the base, which the caller puts back on any error.
    fn take_off(&mut self, k: &mut Kernel) -> Result<Vec<KeptFeature>> {
        let mut kept: Vec<KeptFeature> = Vec::new();
        let mut untouched = Vec::new();
        let mut off = 0;
        // A joint patch needs a closed base. Find out before any partition can open
        // it, but compute each closure on the current body when its turn comes.
        let mut batch_has_annular_closure = false;
        if self.features.len() > 1 {
            for feature in &self.features {
                if annular::Closure::of(k, self.base, feature)?.is_some() {
                    batch_has_annular_closure = true;
                    break;
                }
            }
        }
        for i in 0..self.features.len() {
            let Some((feature, pending)) =
                self.features.get_mut(i..).and_then(<[_]>::split_first_mut)
            else {
                continue;
            };
            // The base already carries its cut and no extracted patch is
            // pending. Its old rims were coalesced on the first execution.
            if feature.trimmed_crossing_base_patches
                && feature.base_was_applied
                && (feature.feat_was_applied || !feature.feat_rebuilt)
            {
                off += 1;
                continue;
            }
            if let Some(closure) = annular::Closure::of(k, self.base, feature)? {
                if let Some(limit) = closure.remove(k, self.base, feature, &mut self.patches)? {
                    untouched.push(i);
                    kept.push(KeptFeature {
                        feature: i,
                        open_loop: open_loop_edge(feature),
                        limit: Some(limit),
                    });
                } else {
                    off += 1;
                }
                continue;
            }
            // Select whole-neighbour reconstruction directly from the pre-partition geometry
            // when a planar neighbour must shrink (e.g. an oblique face flared out by a concave
            // root round): `ext_surface_rebuild`'s `manifold_xor` punches a hole out of shrinking
            // neighbours, so this branch handles that geometric class directly without attempting
            // and catching the growing-neighbour patch builder.
            if trim_neighbours::has_shrinking_neighbour(k, self.base, feature)? {
                if trim_neighbours::remove(k, self.base, feature, pending)? {
                    off += 1;
                } else {
                    untouched.push(i);
                    kept.push(KeptFeature {
                        feature: i,
                        open_loop: open_loop_edge(feature),
                        limit: None,
                    });
                }
                continue;
            }
            // Partition cuts the selected faces out even when no patch can be built.
            // Only a batch with a joint patch needs the original arena ids put back here.
            let before = if batch_has_annular_closure {
                Some(self.base.snapshot()?)
            } else {
                None
            };
            let first_patch = self.patches.len();
            let material_faces = retained_material_faces(self.base, feature);
            keep_unported(partition_feature(k, self.base, feature))?;
            build_patches(k, self.base, feature, &mut self.patches)?;
            // `build_patches` marks the feature rebuilt before it refuses an unpartitioned
            // one, so both are read
            if feature.is_partitioned && feature.base_rebuilt {
                // Only a proved joint reconstruction needs the original material
                // boundary. Independent caps use their established rebuild path.
                let material_faces = if feature.trimmed_crossing_base_patches {
                    material_faces?
                } else {
                    Vec::new()
                };
                let applied =
                    apply_patches(k, self.base, feature, &mut self.patches, &material_faces);
                if feature.trimmed_crossing_base_patches {
                    applied?;
                } else {
                    keep_unported(applied)?;
                }
                if feature.base_rebuilt {
                    off += 1;
                    continue;
                }
            }
            // Its unfilled hole stays open until RestoreFeature puts it back below.
            kept.push(KeptFeature {
                feature: i,
                open_loop: open_loop_edge(feature),
                limit: open_loop(feature)
                    .and_then(|l| l.limit)
                    .or_else(|| feature.loops.iter().find_map(|l| l.limit)),
            });
            // Only a completed partition with the separated body could have been
            // restored. A failure during partition still refuses the batch below.
            if let Some(before) = before.filter(|_| {
                feature.is_partitioned && feature.can_restore && feature.fbrep.is_some()
            }) {
                self.base.restore(before);
                self.patches.truncate(first_patch);
                untouched.push(i);
            }
        }
        if kept.is_empty() {
            return Ok(kept);
        }
        let first = kept.first();
        let at = first.and_then(|f| f.open_loop).map(EntityRef::Edge);
        let refusal = if let (Some(limit), Some(at)) = (first.and_then(|f| f.limit), at) {
            // the kept feature's limit (#3218), at its open loop edge, keeping the error the
            // construction that named it failed with (the loop the limit was read from)
            let cause = first
                .and_then(|f| self.features.get(f.feature))
                .and_then(|feature| {
                    open_loop(feature)
                        .filter(|l| l.limit.is_some())
                        .or_else(|| feature.loops.iter().find(|l| l.limit.is_some()))
                })
                .and_then(|l| l.cause.clone());
            let f = Failure::new(OP, Reason::Defeature(limit)).at(at);
            match cause {
                Some(c) => f.caused_by(c).into_error(),
                None => f.into_error(),
            }
        } else {
            let cause = first
                .and_then(|f| self.features.get(f.feature))
                .and_then(|feature| {
                    open_loop(feature)
                        .and_then(|l| l.cause.clone())
                        .or_else(|| feature.loops.iter().find_map(|l| l.cause.clone()))
                });
            kept_feature_refusal(at, cause)
        };
        if off == 0 {
            return Err(refusal);
        }
        // in descending order, so each kept index is still its feature's when it is removed
        for f in kept.iter().rev() {
            let Some(feature) = self.features.get_mut(f.feature) else {
                return Err(refusal);
            };
            // A refused joint patch or a rolled-back partition left the feature intact.
            if !untouched.contains(&f.feature) {
                match restore_feature(k, self.base, feature) {
                    Ok(true) => {}
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Ok(false) | Err(_) => return Err(refusal),
                }
            }
            self.features.remove(f.feature);
        }
        Ok(kept)
    }
}

/// `DefeatureAndRebuild(crContext, prOriginalBrep, rFeatureFace, rLoopEdges,
/// prFeatureBrep, eRBBaseType, eRBFeatureType)`: one feature of `face` bounded by
/// `loop_edges` is defeatured from `original`; its feature B-rep.
///
/// # Errors
///
/// `SM_ERR_ASSERT_FAILURE` when no feature is made; those of
/// [`FeatureExecutive::do_defeature`].
pub fn defeature_and_rebuild_with_edges(
    k: &mut Kernel,
    original: &mut Brep,
    face: FaceId,
    loop_edges: &[EdgeId],
    base_rb_type: RebuildBrepType,
    feature_rb_type: RebuildBrepType,
) -> Result<Option<Brep>> {
    let mut ex = FeatureExecutive::new(k, original)?;
    let made = ex.add_feature_with_edges(k, face, loop_edges, base_rb_type, feature_rb_type)?;
    if made.is_none() {
        return Err(input_error(
            BlendFailure::NoFeatureMade,
            SM_ERR_ASSERT_FAILURE,
        ));
    }
    ex.do_defeature(k)?;
    Ok(ex.into_feature_breps().into_iter().next().flatten())
}

/// `DefeatureAndRebuild(crContext, prOriginalBrep, rFeatureFaces, prFeatureBrep,
/// eRBBaseType, eRBFeatureType)`: one feature of the contiguous `faces` is defeatured
/// from `original`; its feature B-rep.
///
/// # Errors
///
/// As [`defeature_and_rebuild_with_edges`].
pub fn defeature_and_rebuild(
    k: &mut Kernel,
    original: &mut Brep,
    faces: &[FaceId],
    base_rb_type: RebuildBrepType,
    feature_rb_type: RebuildBrepType,
) -> Result<Option<Brep>> {
    let mut ex = FeatureExecutive::new(k, original)?;
    let made = ex.add_feature(k, faces, base_rb_type, feature_rb_type)?;
    if made.is_none() {
        return Err(input_error(
            BlendFailure::NoFeatureMade,
            SM_ERR_ASSERT_FAILURE,
        ));
    }
    ex.do_defeature(k)?;
    Ok(ex.into_feature_breps().into_iter().next().flatten())
}

/// `SmFeature::BuildPatches`: a base patch for every loop that has none (joined when
/// some fail and there are several loops), then the feature patches: the joined base
/// patch when every loop rebuilds the feature from the base, else one per loop.
fn build_patches(
    k: &mut Kernel,
    base: &mut Brep,
    feature: &mut Feature,
    patches: &mut Vec<Option<Brep>>,
) -> Result<()> {
    if let Err(e) = build_base_patches(k, base, feature, patches) {
        return keep_unported(Err(e));
    }
    if !feature.is_partitioned {
        return Ok(());
    }
    // A successful empty face/face intersection leaves the individual caps in
    // place. A failure to classify the sheets is a solver error, not an empty
    // intersection. Only old patch-building statuses are handled as upstream.
    let crossing = feature.base_rebuilt && closed_patches_cross(k, &feature.loops, patches)?;
    match finish_patches(k, base, feature, patches, crossing) {
        Err(e) if refused_projection(&e) => {
            feature.refuse_projection(e);
            Ok(())
        }
        Err(e) if crossing => {
            let Some(limit) = limit_of(&e) else {
                return Err(e);
            };
            feature.base_rebuilt = false;
            feature.trimmed_crossing_base_patches = false;
            for l in &mut feature.loops {
                l.limit.get_or_insert(limit);
            }
            Ok(())
        }
        status => keep_unported(status),
    }
}

fn build_base_patches(
    k: &mut Kernel,
    base: &mut Brep,
    feature: &mut Feature,
    patches: &mut Vec<Option<Brep>>,
) -> Result<()> {
    feature.base_rebuilt = true;
    feature.feat_rebuilt = true;

    // Feature must have been partitioned (the caller reads `is_partitioned`, and passes on
    // only an unported or cancelled error from here)
    if !feature.is_partitioned {
        return Ok(());
    }
    // Rebuild for the base
    for ii in 0..feature.loops.len() {
        let has_patch = feature
            .loops
            .get(ii)
            .ok_or_else(|| defect(LOOP_INDEX_PAST_LOOPS))?
            .base_patch
            .is_some();
        // Skip loops that already have patches
        let stat = if has_patch {
            Ok(true)
        } else {
            build_patch(k, base, feature, patches, true, ii)
        };
        keep_unported(stat.clone().map(drop))?;
        let ok = matches!(stat, Ok(true));
        let l = feature
            .loops
            .get_mut(ii)
            .ok_or_else(|| defect(LOOP_INDEX_PAST_LOOPS))?;
        l.cause = stat.err();
        if ok {
            l.use_b_patch = true;
        } else {
            feature.base_rebuilt = false;
            l.use_b_patch = false;
        }
    }

    Ok(())
}

pub fn finish_patches(
    k: &mut Kernel,
    base: &mut Brep,
    feature: &mut Feature,
    patches: &mut Vec<Option<Brep>>,
    crossing: bool,
) -> Result<()> {
    let n_loops = feature.loops.len();
    if crossing {
        feature.base_rebuilt = false;
        join_patches(k, base, feature, patches, Side::Base, true)?;
        feature.trimmed_crossing_base_patches = true;
    } else if !feature.base_rebuilt {
        // Joining surviving patches cannot close a missing end of a bore.
        if n_loops < 2 || feature.loops.iter().any(|l| l.base_patch.is_none()) {
            return Ok(());
        }
        join_patches(k, base, feature, patches, Side::Base, false)?;
    }

    // Check if we are using the base patch for the feature
    feature.use_b_patch_for_f = true;
    for l in &feature.loops {
        if !feature.use_b_patch_for_f {
            break;
        }
        if l.feat_rb_type != RebuildBrepType::FromOtherBrep {
            feature.use_b_patch_for_f = false;
        }
    }

    if feature.joined_patches && feature.use_b_patch_for_f {
        // Get all edges from feature
        let mut edges = Vec::new();
        for l in &feature.loops {
            edges.extend_from_slice(&l.feat_edges);
        }
        let first = feature.loops.first().ok_or_else(|| defect(NO_FIRST_LOOP))?;
        let base_patch = first.base_patch;
        // Use merged patch if it will work for feature
        let fbrep = feature
            .fbrep
            .as_mut()
            .ok_or_else(|| defect(FEATURE_BREP_GONE))?;
        let curves = edge_curves(fbrep, &edges)?;
        let pid = base_patch.ok_or_else(|| broken_link(JOINED_PATCH_GONE))?;
        let mut patch = take_patch(patches, pid)?;
        let r = validate_patch(
            k,
            fbrep,
            &mut patch,
            &curves,
            None,
            feature.trimmed_crossing_base_patches,
        );
        put_patch(patches, pid, patch)?;
        feature.feat_rebuilt = r.is_ok();
        match r {
            Ok(()) => {
                if let Some(first) = feature.loops.first_mut() {
                    first.feat_patch = first.base_patch;
                }
            }
            Err(e) if crossing => return Err(e),
            Err(e) => check_patch_status(Err(e))?,
        }
    } else {
        // Rebuild for the feature
        for ii in 0..n_loops {
            let has_patch = feature
                .loops
                .get(ii)
                .ok_or_else(|| defect(LOOP_INDEX_PAST_LOOPS))?
                .feat_patch
                .is_some();
            let stat = if has_patch {
                Ok(true)
            } else {
                build_patch(k, base, feature, patches, false, ii)
            };
            check_patch_status(stat.clone().map(drop))?;
            let ok = matches!(stat, Ok(true));
            let l = feature
                .loops
                .get_mut(ii)
                .ok_or_else(|| defect(LOOP_INDEX_PAST_LOOPS))?;
            if ok {
                l.use_f_patch = true;
            } else {
                feature.feat_rebuilt = false;
                l.use_f_patch = false;
            }
        }
        if !feature.feat_rebuilt
            && n_loops > 1
            && feature.loops.iter().all(|l| l.feat_patch.is_some())
        {
            check_patch_status(join_patches(
                k,
                base,
                feature,
                patches,
                Side::Feature,
                false,
            ))?;
        }
    }
    Ok(())
}

/// `SmFeature::BuildPatch`: a patch for loop `li` of the base (`base_brep`) or of the
/// feature B-rep: an empty one for [`RebuildBrepType::None`], else the cached patch of
/// the source B-rep (itself, or a copy when the base patch is not reused for the
/// feature), else a new one ([`rebuild_brep`]); it is saved, then validated against the
/// target (the validation's status is returned). False, with nothing built, where a
/// rebuild with extended surfaces already failed for the loop (upstream `SM_ERR`, which
/// every caller turns into "not rebuilt").
fn build_patch(
    k: &mut Kernel,
    base: &mut Brep,
    feature: &mut Feature,
    patches: &mut Vec<Option<Brep>>,
    base_brep: bool,
    li: usize,
) -> Result<bool> {
    let l = feature
        .loops
        .get(li)
        .ok_or_else(|| defect(LOOP_INDEX_PAST_LOOPS))?;
    let base_edges = l.base_edges.clone();
    let feature_edges = l.feat_edges.clone();
    let base_ext_dist = l.base_ext_dist;
    let feature_ext_dist = l.feat_ext_dist;

    // set the rebuild method
    let rebuild_type = if base_brep {
        l.base_rb_type
    } else {
        l.feat_rb_type
    };

    // Get the pointer to the brep we are operating on
    let target = if base_brep { Side::Base } else { Side::Feature };
    let base_is_source = base_brep ^ (rebuild_type == RebuildBrepType::FromOtherBrep);
    let source = if base_is_source {
        Side::Base
    } else {
        Side::Feature
    };
    let ext_dist = if base_is_source {
        base_ext_dist
    } else {
        feature_ext_dist
    };
    let op_edges = if base_is_source {
        base_edges
    } else {
        feature_edges
    };

    // No work
    if rebuild_type == RebuildBrepType::None {
        // Save empty patch
        let patch = new_brep(k)?;
        let pid = add_patch(patches, patch);
        let l = feature
            .loops
            .get_mut(li)
            .ok_or_else(|| defect(LOOP_INDEX_PAST_LOOPS))?;
        if base_brep {
            l.base_patch = Some(pid);
        } else {
            l.feat_patch = Some(pid);
        }
        return Ok(true);
    }

    // Translate from the LoopEdges to the edges in the SourceBrep
    let edges = {
        let src = side_brep(base, feature, source)?;
        let mut ids = Vec::new();
        for &e in &op_edges {
            ids.push(edge_number_in_brep(src, e)?);
        }
        let all = bp1::edges(src, None)?;
        let mut edges = Vec::new();
        for i in ids {
            edges.push(*all.get(i).ok_or_else(|| {
                broken_link(
                    "an edge's index in its B-rep is past that B-rep's edges, though the \
                     index was read from the same list",
                )
            })?);
        }
        edges
    };

    // Have we already built and cached this patch?
    let l = feature
        .loops
        .get(li)
        .ok_or_else(|| defect(LOOP_INDEX_PAST_LOOPS))?;
    let ext_rebuild = rebuild_type == RebuildBrepType::FromOtherBrep
        || rebuild_type == RebuildBrepType::ExtendSurface;
    let use_b_patch = base_is_source && l.base_patch.is_some() && ext_rebuild;
    let use_f_patch = !base_is_source && l.feat_patch.is_some() && ext_rebuild;
    // (some exactly when one of the two is used)
    let cached = if use_b_patch {
        l.base_patch
    } else if use_f_patch {
        l.feat_patch
    } else {
        None
    };

    let mut extended_by = None;
    let pid = if let (Some(pid), true) = (cached, feature.use_b_patch_for_f) {
        // If the patch we want has already been built.
        pid
    } else if let Some(to_copy) = cached {
        let copy = copy_patch(k, patches, to_copy)?;
        add_patch(patches, copy)
    } else if ext_rebuild && l.tried_ext_surf {
        // We already tried this and it didn't work.
        // SER_MSG(SM_ERR, "Trying to rebuild with extended surfaces, known to fail. Skipping")
        return Ok(false);
    } else {
        // (the distance the faces were extended by, when they were: `extended_by`)
        // Attempt to build the patch
        if let Some(l) = feature.loops.get_mut(li) {
            l.tried_ext_surf |= ext_rebuild;
        }
        let tol = tol::brep_zone_tol_3d(
            k,
            side_brep(base, feature, target)?,
            SmallTopoType::default(),
        );
        let mut patch = new_brep(k)?;
        crate::topology::brep::p2::set_tolerance(k, &mut patch, tol, true, true)?;
        let save_patch = patch.editing_enabled();
        patch.set_editing_enabled(true);
        // the caps name faces of the base: only a patch built from the base takes them
        let caps = if base_is_source {
            feature.end_caps.clone()
        } else {
            Vec::new()
        };
        let src = side_brep_mut(base, feature, source)?;
        let r = rebuild_brep(k, &mut patch, &edges, rebuild_type, ext_dist, &caps, src);
        patch.set_editing_enabled(save_patch);
        // SER_MSG(.., "Could not build patch for void"): the patch is deleted
        match r {
            Ok(by) => extended_by = by,
            Err(e) => {
                // (the base patch's limit: the one a kept feature names)
                if let (true, Some(l)) = (base_brep, feature.loops.get_mut(li)) {
                    l.limit = limit_of(&e);
                }
                return Err(e);
            }
        }
        add_patch(patches, patch)
    };

    // Check that the patch successfully fills the void
    let stat = {
        let curves = edge_curves(side_brep(base, feature, source)?, &edges)?;
        let mut patch = take_patch(patches, pid)?;
        let tgt = side_brep_mut(base, feature, target)?;
        let r = validate_patch(k, tgt, &mut patch, &curves, extended_by, false);
        put_patch(patches, pid, patch)?;
        match r {
            Err(e) => Err(extension_within_tolerance(
                k,
                side_brep(base, feature, source)?,
                &edges,
                tol::brep_zone_tol_3d(
                    k,
                    side_brep(base, feature, target)?,
                    SmallTopoType::default(),
                ),
                None,
                e,
            )?),
            ok => ok,
        }
    };
    check_patch_status(stat.clone())?;

    // Save patch
    let l = feature
        .loops
        .get_mut(li)
        .ok_or_else(|| defect(LOOP_INDEX_PAST_LOOPS))?;
    if base_brep {
        l.base_patch = Some(pid);
    } else {
        l.feat_patch = Some(pid);
    }
    if let (true, Err(e)) = (base_brep, &stat) {
        l.limit = limit_of(e);
    }
    stat.map(|()| true)
}

/// `SmFeatureExecutive::RebuildBrep`: dispatches on the rebuild type
/// ([`RebuildBrepType::FromOtherBrep`] rebuilds by extended surfaces).
fn rebuild_brep(
    k: &mut Kernel,
    patch: &mut Brep,
    loop_edges: &[EdgeId],
    rebuild_type: RebuildBrepType,
    ext_dist: f64,
    caps: &[EndCap],
    source: &mut Brep,
) -> Result<Option<f64>> {
    // If rebuilding from surface, use the InnerLoop method if possible
    let rebuild_type = if rebuild_type == RebuildBrepType::FromOtherBrep {
        RebuildBrepType::ExtendSurface
    } else {
        rebuild_type
    };
    match rebuild_type {
        RebuildBrepType::PlanarCap => {
            let curves = edge_curves(source, loop_edges)?;
            // not upstream (#3218): a cap no plane takes is the loop's limit
            planar_cap_rebuild(k, patch, &curves).map_err(|e| {
                if e.is_unported_or_cancelled() {
                    e
                } else {
                    limit_error(DefeatureFailure::LoopNotPlanar, Some(e))
                }
            })?;
            Ok(None)
        }
        RebuildBrepType::ExtendSurface => {
            ext_surface_rebuild(k, patch, source, loop_edges, ext_dist, caps).map(Some)
        }
        RebuildBrepType::None | RebuildBrepType::FromOtherBrep => Ok(None),
    }
}

/// `SmFeatureExecutive::ExtSurfaceRebuild`: for each source face along the loop edges
/// a patch face: the face itself with its loop-edge inner loop as outer loop when the
/// loop edges are not on its outer loop, else its surface extended by `ext_dist` (or
/// twice the loop's box size) less the face; the faces are merged into `patch`,
/// trimmed ([`trim_patches`]), stitched and shrunk.
fn ext_surface_rebuild(
    k: &mut Kernel,
    patch: &mut Brep,
    source: &mut Brep,
    loop_edges: &[EdgeId],
    ext_dist: f64,
    caps: &[EndCap],
) -> Result<f64> {
    let tol = source.tolerance();
    let mut faces: Vec<FaceId> = Vec::new();
    // the first loop edge each face uses, in `loop_edges`' order
    let mut face_loop_edge: Vec<EdgeId> = Vec::new();
    let mut test_merge_at_end = false;
    let mut extended = false;
    let mut temp_patch = new_brep(k)?;

    // Get all faces that use rLoopEdges
    for &e in loop_edges {
        for f in edge::faces(source, e, None)? {
            if !faces.contains(&f) {
                faces.push(f);
                face_loop_edge.push(e);
            }
        }
    }

    // Set the distance to extend surfaces
    let ext = extension_distance(k, source, loop_edges, ext_dist);
    // not upstream: a cap reaches as far round its centre as the extensions reach past the loop
    let cap_reach = {
        let mut bounds = Extent3d::new();
        for &e in loop_edges {
            bounds = edge_box(k, source, e).union(&bounds);
        }
        ext + bounds.max_length()
    };

    for (&face, &pe) in faces.iter().zip(&face_loop_edge) {
        // make a brep for the new face
        let mut face_brep = new_brep(k)?;
        crate::topology::brep::p2::set_tolerance(k, &mut face_brep, tol, true, true)?;
        face_brep.set_editing_enabled(true);

        // Check if this is part of inner loop
        let outer_edges = face_edges(source, face, true)?;
        let common: Vec<EdgeId> = loop_edges
            .iter()
            .copied()
            .filter(|e| outer_edges.contains(e))
            .collect();

        if let Some(cap) = caps.iter().find(|c| c.face == face) {
            // not upstream: a flat cap in the plane across the face's end, square round its
            // centre, in place of the face's extension; the trim cuts it to the loop
            planar_face(k, &mut face_brep, &cap_square(cap, cap_reach)?, tol)?;
            let mut section = new_brep(k)?;
            crate::topology::brep::p2::set_tolerance(k, &mut section, tol, true, true)?;
            section.set_editing_enabled(true);
            planar_face(k, &mut section, &[cap_section(k, cap)?], tol)?;
            face_brep = manifold_xor(k, face_brep, section)?;
        } else if common.is_empty() {
            // Get an edge on this face that is part of crLoopEdges: `pe`, the first loop
            // edge the face was collected from

            // Get the loops of the face to copy
            let loops = crate::topology::face::p2::loops(source, face, false, None)?;

            // For the face to copy, remove all loops except the inner loop that shares an
            // edge w/ crLoopEdges. Make that one loop the outer loop by flipping it.
            let mut this_loop: Option<LoopId> = None;
            for &lp in &loops {
                let l_edges = crate::topology::loopuse::loop_edges(source, lp)?;
                if l_edges.contains(&Some(pe)) {
                    crate::topology::loopuse::flip_loop_orientation(source, lp)?;
                    this_loop = Some(lp);
                } else {
                    crate::topology::face::p1::remove_loop(source, face, lp)?;
                }
            }

            // Place a copy of this face into pFaceBrep
            keep_unported(copy_faces_carrying(k, source, &[face], &mut face_brep, true).map(drop))?;

            // Put the face back together for subsequent testing
            let this_loop = this_loop.ok_or_else(|| {
                broken_link(
                    "no loop of the face holds the loop edge it was collected from, though \
                     that edge is one of the face's edges",
                )
            })?;
            crate::topology::loopuse::flip_loop_orientation(source, this_loop)?;
            crate::topology::face::p1::remove_loop(source, face, this_loop)?;
            for &lp in &loops {
                crate::topology::face::p1::insert_loop(source, face, lp)?;
            }
        } else {
            // Extend the surface (status ignored; upstream dereferences the NULL result)
            let surface = source.face(face)?.surface.clone().ok_or_else(|| {
                input_error(
                    BlendFailure::FaceWithoutSurface { face },
                    SM_ERR_NULL_POINTER,
                )
            })?;
            let new_surf = surface
                .extended_sides(
                    k,
                    &crate::surface::side::BoxSide::ALL,
                    crate::surface::extend::Continuity::Tangent,
                    ext,
                )
                .map(|e| e.surface)
                .map_err(|e| {
                    if e.is_unported_or_cancelled() {
                        e
                    } else {
                        // not upstream (#3218): the extension's refusal is the loop's limit
                        limit_error(
                            DefeatureFailure::ExtensionRefused { distance: ext },
                            Some(e),
                        )
                    }
                })?;

            extended = true;
            // Make a face from pSurface
            keep_unported(
                crate::blend::fillet_executive::api::create_face_from_surface(
                    k,
                    &mut face_brep,
                    &new_surf,
                )
                .map(drop),
            )?;

            // Make the outer loop of pFace into an inner loop of pNewFace
            let mut remove_brep = new_brep(k)?;
            keep_unported(
                copy_faces_carrying(k, source, &[face], &mut remove_brep, true).map(drop),
            )?;
            face_brep = manifold_xor(k, face_brep, remove_brep)?;
        }

        // Copy faces from pFaceBrep to pTempPatch
        let these = bp1::faces(&face_brep, None)?;
        keep_unported(
            copy_faces_carrying(k, &mut face_brep, &these, &mut temp_patch, true).map(drop),
        )?;
        test_merge_at_end = true;
    }

    if test_merge_at_end {
        let patch_zone = patch.tolerance();
        let taken = std::mem::replace(patch, Brep::new());
        let (merged, _temp, stat) = piecewise_merge(k, taken, temp_patch, tol)?;
        if let Err(e) = stat {
            // Caps and copies of faces with inner loops may be the
            // only operands. Only name a distance we actually extended.
            if !extended {
                return Err(e);
            }
            // Neither operand is usable after an interrupted merge.
            return Err(extension_within_tolerance(
                k,
                source,
                loop_edges,
                patch_zone,
                Some(ext),
                e,
            )?);
        }
        *patch = merged;
    }

    // Delete the faces we don't want in the patch
    let curves = edge_curves(source, loop_edges)?;
    keep_unported(trim_patches(k, patch, &curves, source, &faces))?;

    // Stitch and orient locals
    ignore_status(stitch_and_orient(k, patch))?;

    // Extended surfaces are likely much larger than the faces, so fix this.
    ignore_status(crate::topology::brep::p4::shrink_geometry(k, patch))?;
    Ok(ext)
}
