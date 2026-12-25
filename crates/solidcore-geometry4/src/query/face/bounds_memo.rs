// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::bounds_memo` has in this crate, besides all that the crates below have under this name.


use std::collections::HashMap;
use std::sync::{Mutex, PoisonError};
use crate::geom::certificates;
use crate::geom::content::{Content, ContentId, Digest};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::FaceId;

/// Cap on cached curve tight boxes; cleared on overflow so memory stays bounded.
pub const MOST_CURVE_BOXES: usize = 1 << 16;

/// What the memo keeps for a digested face.
#[derive(Clone, Copy, Debug)]
pub enum FaceBox {
    /// Exact tight bounding box of the face (from `calculate_tight_bounding_box_into`), valid
    /// for unioning directly into any B-rep's tight box or returning from a face tight-box query.
    Exact(Extent3d),
    /// Certified upper bound on the face's tight bounding box (its vertices and edges' loose
    /// boxes unioned with its exact interior analytic extrema, computed without solving edge
    /// tight boxes). Whenever `upper.is_contained_by(&brep_bbox, 0.0)`, the face is proved to
    /// add nothing to `brep_bbox`; otherwise the caller falls through to the exact path.
    Contained(Extent3d),
}

/// Content-keyed memo of per-face and per-curve tight boxes, shared across kernels via
/// [`crate::kernel::SharedMemos`].
#[derive(Default)]
pub struct FaceBoxMemo {
    pub entries: HashMap<ContentId, FaceBox>,
    pub hits: u64,
    pub misses: u64,
    pub curve_entries: HashMap<ContentId, Extent3d>,
    pub curve_hits: u64,
    pub curve_misses: u64,
}

impl std::fmt::Debug for FaceBoxMemo {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "FaceBoxMemo({} faces [{}h/{}m], {} curves [{}h/{}m])",
            self.entries.len(),
            self.hits,
            self.misses,
            self.curve_entries.len(),
            self.curve_hits,
            self.curve_misses
        )
    }
}

pub fn lock(memo: &Mutex<FaceBoxMemo>) -> std::sync::MutexGuard<'_, FaceBoxMemo> {
    memo.lock().unwrap_or_else(PoisonError::into_inner)
}
