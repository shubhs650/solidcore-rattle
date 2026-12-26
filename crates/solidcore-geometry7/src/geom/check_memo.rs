// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::check_memo` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::check_memo::*;
pub(crate) use ::solidcore_geometry6::geom::check_memo::*;
use crate::methods::*;

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex, PoisonError};

use crate::geom::content::{Content, ContentId, Digest};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, VertexId};
use crate::Kernel;

/// What every digest of one check is taken under: the scope and the kernel's inputs
/// (tolerances, context scalars, fixes and the blend net tolerance); the level is in the key
/// ([`at_level`]). `None` when the memo is off.
pub fn salt(k: &Kernel, stitched: bool) -> Option<ContentId> {
    let kernel = crate::curve::curve::p5::CurveMemoKey::of_kernel(k)?;
    let mut d = Digest::new();
    d.tag(0x5A18);
    d.bool(stitched);
    // the kernel inputs are plain numbers and flags; their derived form writes every one
    kernel.write_debug(k, &mut d);
    d.f64(k.blend_net_tolerance.get());
    Some(d.finish())
}

/// Not upstream: the orientation code the 3D walk of a face loop keyed `key` found before, if
/// kept.
pub fn loop_walk(k: &Kernel, key: ContentId) -> Option<u8> {
    k.check_memo.borrow().walks.get(&key).copied()
}

/// Not upstream: keeps the orientation code the 3D walk of a face loop keyed `key` found.
pub fn keep_loop_walk(k: &Kernel, key: ContentId, found: u8) {
    let mut memo = k.check_memo.borrow_mut();
    if memo.walks.len() >= MOST_WALKS {
        memo.walks.clear();
    }
    memo.walks.insert(key, found);
}

/// Starts the check of a body whose digests are `stars`: which of them are clean is read
/// from the kernel's memo, for [`face_clean`], [`edge_clean`] and [`vertex_clean`].
pub fn begin(k: &Kernel, mut stars: Stars) {
    let mut memo = k.check_memo.borrow_mut();
    stars.mark(&lock(&memo.clean));
    memo.last_clean = [
        stars.clean_faces_count,
        stars.clean_edges_count,
        stars.clean_vertices_count,
    ];
    memo.current = Some(stars);
}

/// Ends the check begun by [`begin`]. When the body was found valid with no report at all
/// (`passed`), its digests as the check began on it and those of `after` (its digests as the
/// check left it, `None` when the check wrote nothing to it, so they are the same) are kept as
/// clean: each describes everything the skipped tests read, and the check passed
/// both. The first is the one the next operation's body usually shares: the gaps its kept
/// entities cached are the ones the operation cached, not the ones a check filled in.
pub fn end(k: &Kernel, passed: bool, after: Option<&Stars>) {
    let mut memo = k.check_memo.borrow_mut();
    let before = memo.current.take();
    if passed {
        let mut ids: Vec<ContentId> = after.into_iter().flat_map(Stars::all).collect();
        if let Some(before) = &before {
            ids.extend(before.all());
        }
        let mut clean = lock(&memo.clean);
        if clean.len() + ids.len() > MOST_CLEAN {
            clean.clear();
        }
        clean.extend(ids);
    }
}

/// Whether the tests using face `f`'s geometry key passed on a body before.
pub fn face_clean(k: &Kernel, f: FaceId) -> bool {
    k.check_memo
        .borrow()
        .current
        .as_ref()
        .is_some_and(|s| s.is_face_clean(f))
}

/// Whether a previous clean body check recorded this face's gap-sensitive key.
pub fn face_tolerances_clean(k: &Kernel, f: FaceId) -> bool {
    k.check_memo
        .borrow()
        .current
        .as_ref()
        .is_some_and(|s| s.is_face_tolerances_clean(f))
}

/// Not upstream: which of `faces` the tolerance pass of a check of `b` at `level` would skip
/// ([`face_tolerances_clean`]). Reads those faces' digests before the check so callers can
/// omit gap precomputation on a hit. `stitched` selects the stitch check scope.
pub fn clean_faces_before_check(
    k: &Kernel,
    b: &Brep,
    faces: &[FaceId],
    level: u8,
    stitched: bool,
) -> HashSet<FaceId> {
    let Some(salt) = salt(k, stitched) else {
        return HashSet::new();
    };
    let salt = body_salt(b, salt);
    let parts = Parts::default();
    let memo = k.check_memo.borrow();
    let clean = lock(&memo.clean);
    let mut scratch_eus = Vec::new();
    faces
        .iter()
        .copied()
        .filter(|&f| {
            face_digest_with(b, f, salt, &parts, &mut scratch_eus)
                .is_some_and(|d| clean.contains(&at_level(d.tolerances, level)))
        })
        .collect()
}

/// Whether loop `l`'s geometric tests passed on a body before: its face's did.
pub fn loop_clean(k: &Kernel, l: LoopId) -> bool {
    let memo = k.check_memo.borrow();
    memo.current
        .as_ref()
        .and_then(|s| s.loop_face(l).map(|f| s.is_face_clean(f)))
        .unwrap_or(false)
}

/// Whether edge `e`'s geometric tests passed on a body before.
pub fn edge_clean(k: &Kernel, e: EdgeId) -> bool {
    k.check_memo
        .borrow()
        .current
        .as_ref()
        .is_some_and(|s| s.is_edge_clean(e))
}

/// Whether vertex `v`'s geometric tests passed on a body before.
pub fn vertex_clean(k: &Kernel, v: VertexId) -> bool {
    k.check_memo
        .borrow()
        .current
        .as_ref()
        .is_some_and(|s| s.is_vertex_clean(v))
}

// ---- the tolerance update a boolean's result gets ---------------------------------------------

/// What every pair digest of one tolerance update ([`update_pair_digest`]) is taken under: the
/// kernel's inputs, the update's level and the body's own scalars. `None` when the memo is off
/// ([`Kernel::memoize_curve_caches`]).
pub fn update_salt(k: &Kernel, b: &Brep, level: u8) -> Option<ContentId> {
    let check = salt(k, false)?;
    let mut d = Digest::new();
    d.tag(0x0BD7);
    d.hashed(&check);
    // (the update's own level: its pair digests are level by level, as before)
    d.hashed(&level);
    Some(body_salt(b, d.finish()))
}

/// Whether a tolerance update found the edge use pair with digest `d` ([`update_pair_digest`]) with no
/// gap over its tolerance before: the update then grows nothing there and reports nothing.
pub fn update_clean(k: &Kernel, d: ContentId) -> bool {
    let mut memo = k.check_memo.borrow_mut();
    let clean = lock(&memo.clean).contains(&d);
    if clean {
        memo.update_skips = memo.update_skips.saturating_add(1);
    }
    clean
}

/// Keeps `d` as an edge use pair a tolerance update found with no gap over its tolerance.
pub fn keep_update_clean(k: &Kernel, d: ContentId) {
    let memo = k.check_memo.borrow();
    let mut clean = lock(&memo.clean);
    if clean.len() >= MOST_CLEAN {
        clean.clear();
    }
    clean.insert(d);
}
