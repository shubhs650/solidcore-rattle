// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::bounds_memo` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::face::bounds_memo::*;
use crate::methods::*;

use std::collections::HashMap;
use std::sync::{Mutex, PoisonError};

use crate::curve::curve::Curve;
use crate::geom::certificates;
use crate::geom::content::{Content, ContentId, Digest};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, FaceId};
use crate::Kernel;

/// Diagnostic counts `(entries, hits, misses)` for cached face boxes.
#[allow(dead_code)]
pub(crate) fn stats(k: &Kernel) -> (usize, u64, u64) {
    let memo = lock(&k.caches.face_box_memo);
    (memo.entries.len(), memo.hits, memo.misses)
}

/// Content digest of everything [`Curve::calculate_tight_bounding_box`] reads: the kernel's
/// tolerances, the curve's recorded owner zone tolerance, the curve's geometry, and `interval`.
///
/// Returns `None` when [`Kernel::memoize_curve_caches`] is off or the curve kind has no content
/// digest.
pub fn curve_digest(k: &Kernel, curve: &Curve, interval: &Extent1d) -> Option<ContentId> {
    let kernel = crate::curve::curve::p5::CurveMemoKey::of_kernel(k)?;
    let mut d = Digest::new();
    d.tag(0xCB08);
    kernel.write_debug(k, &mut d);
    d.f64(k.blend_net_tolerance.get());
    match curve.owner_zone_tol_3d() {
        Some(tol) => {
            d.bool(true);
            d.f64(tol);
        }
        None => d.bool(false),
    }
    curve.content(&mut d)?;
    interval.content(&mut d)?;
    Some(d.finish())
}

/// Look up a cached curve tight box for `digest`, recording a hit or miss.
pub fn lookup_curve(k: &Kernel, digest: ContentId) -> Option<Extent3d> {
    let mut memo = lock(&k.caches.face_box_memo);
    if let Some(&entry) = memo.curve_entries.get(&digest) {
        memo.curve_hits = memo.curve_hits.saturating_add(1);
        Some(entry)
    } else {
        memo.curve_misses = memo.curve_misses.saturating_add(1);
        None
    }
}

/// Store a curve's exact tight box `bbox` under `digest`.
pub fn insert_curve(k: &Kernel, digest: ContentId, bbox: Extent3d) {
    let mut memo = lock(&k.caches.face_box_memo);
    if memo.curve_entries.len() >= MOST_CURVE_BOXES && !memo.curve_entries.contains_key(&digest) {
        memo.curve_entries.clear();
    }
    memo.curve_entries.insert(digest, bbox);
}

/// Diagnostic counts `(entries, hits, misses)` for cached curve tight boxes.
#[allow(dead_code)]
pub(crate) fn curve_stats(k: &Kernel) -> (usize, u64, u64) {
    let memo = lock(&k.caches.face_box_memo);
    (memo.curve_entries.len(), memo.curve_hits, memo.curve_misses)
}
