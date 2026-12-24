// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::check_memo` has in this crate, besides all that the crates below have under this name.


use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex, PoisonError};

use crate::geom::content::{Content, ContentId, Digest};
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::LoopId;
use crate::topology::VertexId;

/// The most clean digests a set keeps (16 bytes each); past it the set starts again.
pub const MOST_CLEAN: usize = 1 << 20;

/// The clean digests, shared by every kernel that holds the same [`CleanDigests`].
pub type CleanDigests = Arc<Mutex<HashSet<ContentId>>>;

/// The clean digests a kernel reads and keeps (its own, or a set it shares with other
/// kernels: [`CheckMemo::share_clean`]), and the digests of the body its check is running on.
#[derive(Default)]
pub struct CheckMemo {
    pub clean: CleanDigests,
    pub current: Option<Stars>,
    pub last_clean: [usize; 3],
    pub update_skips: usize,
    /// The orientations the 3D walk of a face loop found (upstream's `SmOrientType` codes), by
    /// the digest of what it reads ([`crate::topology::face::p3`]'s `loop_walk_key`).
    pub walks: HashMap<ContentId, u8>,
}

impl std::fmt::Debug for CheckMemo {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "CheckMemo({} clean)", self.len())
    }
}

/// The set `clean` holds, locked; a panic elsewhere while it was held left only whole
/// digests in it (each insert is one), so the set is read on.
pub fn lock(clean: &CleanDigests) -> std::sync::MutexGuard<'_, HashSet<ContentId>> {
    clean.lock().unwrap_or_else(PoisonError::into_inner)
}

impl CheckMemo {
    /// The clean digests the memo keeps.
    #[must_use]
    pub fn len(&self) -> usize {
        lock(&self.clean).len()
    }

    /// The clean digests this memo reads and keeps, to hand to another kernel's memo
    /// ([`CheckMemo::share_clean`]).
    #[must_use]
    pub fn clean_digests(&self) -> CleanDigests {
        Arc::clone(&self.clean)
    }

    /// A memo reading and keeping the clean digests in `clean`, with no check running.
    #[must_use]
    pub fn sharing(clean: &CleanDigests) -> Self {
        CheckMemo {
            clean: Arc::clone(clean),
            ..CheckMemo::default()
        }
    }

    /// Reads and keeps the clean digests in `clean` from now on, a set other kernels may
    /// share. A digest is a fact about content under the kernel inputs in its salt, true on
    /// any kernel, so a hit from another kernel's check skips only tests that would pass.
    pub fn share_clean(&mut self, clean: &CleanDigests) {
        self.clean = Arc::clone(clean);
    }

    /// How many face, edge and vertex geometry keys the last check found clean at its start.
    #[must_use]
    pub fn last_clean(&self) -> [usize; 3] {
        self.last_clean
    }

    /// How many edge use pairs the tolerance updates after booleans skipped as found clean before
    /// ([`crate::topology::brep::validation::update_tolerances_after_boolean`]), all told.
    #[must_use]
    pub fn update_skips(&self) -> usize {
        self.update_skips
    }

    /// Whether it keeps none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        lock(&self.clean).is_empty()
    }
}

/// The digests of one body's faces, edges and vertices, and which of them were clean when
/// its check began.
#[derive(Default)]
pub struct Stars {
    /// The level of the check the digests are for (0 to 2): the level their keys are read at.
    pub level: u8,
    pub faces: Vec<(FaceId, FaceDigests)>,
    pub edges: Vec<(EdgeId, ContentId)>,
    pub vertices: Vec<(VertexId, ContentId)>,
    pub loops: Vec<Option<FaceId>>,
    pub loops_overflow: HashMap<LoopId, FaceId>,
    pub clean_faces: Vec<bool>,
    pub clean_faces_overflow: HashSet<FaceId>,
    pub clean_faces_count: usize,
    pub clean_face_tolerances: Vec<bool>,
    pub clean_face_tolerances_overflow: HashSet<FaceId>,
    pub clean_edges: Vec<bool>,
    pub clean_edges_overflow: HashSet<EdgeId>,
    pub clean_edges_count: usize,
    pub clean_vertices: Vec<bool>,
    pub clean_vertices_overflow: HashSet<VertexId>,
    pub clean_vertices_count: usize,
}

impl Stars {

    pub fn is_face_clean(&self, f: FaceId) -> bool {
        self.clean_faces
            .get(f.index() as usize)
            .copied()
            .unwrap_or_else(|| self.clean_faces_overflow.contains(&f))
    }

    pub fn is_face_tolerances_clean(&self, f: FaceId) -> bool {
        self.clean_face_tolerances
            .get(f.index() as usize)
            .copied()
            .unwrap_or_else(|| self.clean_face_tolerances_overflow.contains(&f))
    }

    pub fn is_edge_clean(&self, e: EdgeId) -> bool {
        self.clean_edges
            .get(e.index() as usize)
            .copied()
            .unwrap_or_else(|| self.clean_edges_overflow.contains(&e))
    }

    pub fn is_vertex_clean(&self, v: VertexId) -> bool {
        self.clean_vertices
            .get(v.index() as usize)
            .copied()
            .unwrap_or_else(|| self.clean_vertices_overflow.contains(&v))
    }

    pub fn loop_face(&self, l: LoopId) -> Option<FaceId> {
        match self.loops.get(l.index() as usize) {
            Some(&face) => face,
            None => self.loops_overflow.get(&l).copied(),
        }
    }

    /// Marks which entities `clean` names at this check's level.
    pub fn mark(&mut self, clean: &HashSet<ContentId>) {
        let level = self.level;
        for &(f, d) in &self.faces {
            if clean.contains(&at_level(d.tolerances, level)) {
                if let Some(slot) = self.clean_face_tolerances.get_mut(f.index() as usize) {
                    *slot = true;
                } else {
                    self.clean_face_tolerances_overflow.insert(f);
                }
            }
            if clean.contains(&at_level(d.geometry, level)) {
                let inserted = if let Some(slot) = self.clean_faces.get_mut(f.index() as usize) {
                    let was = *slot;
                    *slot = true;
                    !was
                } else {
                    self.clean_faces_overflow.insert(f)
                };
                if inserted {
                    self.clean_faces_count += 1;
                }
            }
        }
        for &(e, d) in &self.edges {
            if clean.contains(&at_level(d, level)) {
                let inserted = if let Some(slot) = self.clean_edges.get_mut(e.index() as usize) {
                    let was = *slot;
                    *slot = true;
                    !was
                } else {
                    self.clean_edges_overflow.insert(e)
                };
                if inserted {
                    self.clean_edges_count += 1;
                }
            }
        }
        for &(v, d) in &self.vertices {
            if clean.contains(&at_level(d, level)) {
                let inserted = if let Some(slot) = self.clean_vertices.get_mut(v.index() as usize) {
                    let was = *slot;
                    *slot = true;
                    !was
                } else {
                    self.clean_vertices_overflow.insert(v)
                };
                if inserted {
                    self.clean_vertices_count += 1;
                }
            }
        }
    }

    /// The keys a pass of this check keeps: each digest at this check's level and at every
    /// lower one (see the module documentation).
    pub fn all(&self) -> impl Iterator<Item = ContentId> + '_ {
        self.faces
            .iter()
            .flat_map(|(_, d)| [d.geometry, d.tolerances])
            .chain(self.edges.iter().map(|&(_, d)| d))
            .chain(self.vertices.iter().map(|&(_, d)| d))
            .flat_map(move |d| (0..=self.level).map(move |l| at_level(d, l)))
    }
}

/// The most loop orientations [`CheckMemo`] keeps from the 3D walk; past it the map starts
/// again.
pub const MOST_WALKS: usize = 4096;

/// The clean-set key of neighbourhood digest `d` for a check at `level`.
pub fn at_level(d: ContentId, level: u8) -> ContentId {
    let mut out = Digest::new();
    out.tag(0x1E7E);
    out.hashed(&d);
    out.hashed(&level);
    out.finish()
}

#[derive(Clone, Copy)]
pub struct FaceDigests {
    pub geometry: ContentId,
    pub tolerances: ContentId,
}

#[derive(Clone, Copy, Default)]
pub enum Cached<T> {
    #[default]
    Unset,
    None,
    Some(T),
}

impl<T> Cached<T> {
    pub fn from_option(opt: Option<T>) -> Self {
        match opt {
            Some(v) => Self::Some(v),
            None => Self::None,
        }
    }
}

#[derive(Clone, Copy)]
pub struct VertexDigests {
    pub geometry: ContentId,
    pub with_face_gaps: ContentId,
}
