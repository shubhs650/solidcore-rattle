// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Non-manifold topology sweeps and the geometry-creation base shared by both sweep kinds.
//!
//! Upstream: `source/SMLib/inc/SmSweepGeometryCreation.h`,
//! `source/SMLib/src/SmSweepGeometryCreation.cpp`,
//! `source/SMLib/inc/SmTopologySweep.h`, `source/SMLib/src/SmTopologySweep.cpp`,
//! `SmSweepCheckType` of
//! `source/SMLib/inc/SmTypes.h`.
//!
//! | Rust                                         | Upstream                                    |
//! |----------------------------------------------|---------------------------------------------|
//! | [`SweepGeometryCreation`]                    | `SmSweepGeometryCreation` (data members)    |
//! | [`SweepGeometryCreation::new`]               | `SmSweepGeometryCreation(dEps)`             |
//! | [`SweepGeometryCreation::set_make_analytics`] | `SetMakeAnalytics`                         |
//! | [`TopologySweep`] | `SmTopologySweep` |
//! | [`TopologySweep::set_same`] | `SetSame` |
//! | [`TopologySweep::set_higher`] | `SetHigher` |
//! | [`TopologySweep::select_topology_to_keep`] | `SmSweepStitchCallback::SelectTopologyToKeep` |
//! | [`SweepCheckType`]                           | `SmSweepCheckType`                          |
//!
//! Deviations: typed, B-rep-qualified arena identities replace pointers; ordered
//! maps replace pointer hash tables. Output parameters become return values except
//! where partial outputs must survive errors. The geometry creator is an explicit
//! argument; the unused closed-sweep constructor parameter is omitted. A whole-B-rep
//! sweep can nest a single explicit-target wire sweep (maximum call depth two).
//! Repetitions above 4096 and back-face traversals that make no marking progress
//! return an error; temporary wire B-reps are released even on error.
//! See `engine` for algorithm bodies and `access` for unavailable dependency calls.
pub(crate) use ::solidcore_brep4::sweep::topology_sweep::*;
pub(crate) use ::solidcore_brep5::sweep::topology_sweep::*;

pub mod access;
pub mod engine;
pub mod regularize;
pub mod store;

use std::collections::BTreeMap;

use crate::error::sweep::{SweepFailure, SweepRecord};
use crate::error::{Result, SolidError};
use crate::topology::{BrepId, EdgeId, FaceId, RegionId, VertexId};

use crate::geom::tol::ZONE_TOL_3D;

/// Sweep options and the four relationships between original and swept topology.
#[derive(Debug, Clone)]
pub struct TopologySweep {
    /// Stitch resulting topology (`bDoStitching`, default true).
    pub do_stitching: bool,
    /// Merge into the destination (`bDoMerge`, default false).
    pub do_merge: bool,
    /// Tag new faces and edges (`bDoTagging`, default false).
    pub do_tagging: bool,
    /// Primary tag id.
    pub tag_id: i64,
    /// Number of incremental sweeps. Zero is logged upstream but still assigned.
    pub repetitions: u64,
    /// Upstream stores this flag although self-intersection checks are unsupported.
    pub do_self_intersection: SelfIntersectionCheck,
    /// Original to copied topology.
    pub to_same: SweepMap,
    /// Original to topology of one higher dimension.
    pub to_higher: SweepMap,
    /// Copied topology to its original.
    pub from_same: SweepMap,
    /// Higher-dimensional topology to its original.
    pub from_lower: SweepMap,
}
impl Default for TopologySweep {
    fn default() -> Self {
        Self::new(TopologySweepOptions::default())
    }
}
impl TopologySweep {
    /// `SmTopologySweep`: construct empty maps with the requested options.
    #[must_use]
    pub fn new(options: TopologySweepOptions) -> Self {
        Self {
            do_stitching: options.stitching,
            do_merge: options.merge,
            do_tagging: options.tagging,
            tag_id: options.tag_id,
            do_self_intersection: options.self_intersection,
            repetitions: 1,
            to_same: BTreeMap::new(),
            to_higher: BTreeMap::new(),
            from_same: BTreeMap::new(),
            from_lower: BTreeMap::new(),
        }
    }

    /// `SetSame`: preserve an existing image; do not erase stale reverse entries.
    pub fn set_same(&mut self, from: Option<SweepEntity>, to: Option<SweepEntity>) {
        let typed_from = match to {
            Some(SweepEntity::Vertex(..)) => from.filter(|v| matches!(v, SweepEntity::Vertex(..))),
            Some(SweepEntity::Edge(..)) => from.filter(|v| matches!(v, SweepEntity::Edge(..))),
            _ => from.filter(|v| matches!(v, SweepEntity::Face(..))),
        };
        if self.get_to_same(typed_from).is_none() {
            self.to_same.insert(from, to);
            self.from_same.insert(to, from);
        }
    }

    /// `SetHigher`: only vertices preserve an existing image; edges overwrite it.
    pub fn set_higher(&mut self, from: Option<SweepEntity>, to: Option<SweepEntity>) {
        if !matches!(from, Some(SweepEntity::Vertex(..))) || self.get_to_higher(from).is_none() {
            self.to_higher.insert(from, to);
            self.from_lower.insert(to, from);
        }
    }

    /// `GetToSamePriv` (also the three typed `GetToSame` overloads).
    #[must_use]
    pub fn get_to_same(&self, from: Option<SweepEntity>) -> Option<SweepEntity> {
        self.to_same.get(&from).copied().flatten()
    }

    /// `GetFromSamePriv` / `GetFromSame`.
    #[must_use]
    pub fn get_from_same(&self, to: Option<SweepEntity>) -> Option<SweepEntity> {
        self.from_same.get(&to).copied().flatten()
    }

    /// `GetToHigherPriv` / `GetToHigher`.
    #[must_use]
    pub fn get_to_higher(&self, from: Option<SweepEntity>) -> Option<SweepEntity> {
        self.to_higher.get(&from).copied().flatten()
    }

    /// `GetFromLowerPriv` / `GetFromLower`.
    #[must_use]
    pub fn get_from_lower(&self, to: Option<SweepEntity>) -> Option<SweepEntity> {
        self.from_lower.get(&to).copied().flatten()
    }

    /// `RemoveFromToSamePriv`: erase only the forward entry.
    pub fn remove_from_to_same(&mut self, from: Option<SweepEntity>) {
        self.to_same.remove(&from);
    }

    /// `RemoveFromFromSamePriv`: erase only the reverse entry.
    pub fn remove_from_from_same(&mut self, to: Option<SweepEntity>) {
        self.from_same.remove(&to);
    }

    /// `SmSweepStitchCallback::SelectTopologyToKeep`.
    ///
    /// `maximum_distance` and `keep_first` are initialised before any error, as
    /// upstream's output references are. Distance tolerance is unused upstream.
    pub fn select_topology_to_keep(
        &mut self,
        first: Option<SweepEntity>,
        second: Option<SweepEntity>,
        _distance_tolerance: f64,
        maximum_distance: &mut f64,
        keep_first: &mut bool,
    ) -> Result<()> {
        *maximum_distance = 0.0;
        *keep_first = true;
        let to1 = self.get_to_same(first);
        let to2 = self.get_to_same(second);
        let from1 = self.get_from_same(first);
        let from2 = self.get_from_same(second);
        if to1.is_some() && to2.is_some() {
            return Err(merge_of_two_swept(SweepRecord::SweptImage));
        }
        if to2.is_some() && to1.is_none() {
            if to2 == first {
                self.remove_from_to_same(second);
                self.remove_from_from_same(first);
                self.set_same(second, second);
            }
            *keep_first = false;
        }
        if to1.is_some() && to2.is_none() {
            if to1 == second {
                self.remove_from_to_same(first);
                self.remove_from_from_same(second);
                self.set_same(first, first);
            }
            *keep_first = true;
        }
        if to1.is_some() || to2.is_some() {
            return Ok(());
        }
        if from1.is_some() && from2.is_some() {
            return Err(merge_of_two_swept(SweepRecord::ImageOfSwept));
        }
        if from1.is_none() && from2.is_some() {
            *keep_first = false;
        }
        if from1.is_some() && from2.is_none() {
            *keep_first = true;
        }
        if from1.is_some() || from2.is_some() {
            return Ok(());
        }
        let lower1 = self.get_from_lower(first);
        let lower2 = self.get_from_lower(second);
        if lower1.is_some() && lower2.is_some() {
            return Err(merge_of_two_swept(SweepRecord::FromLowerSweep));
        }
        if lower1.is_some() {
            *keep_first = true;
        } else if lower2.is_some() {
            *keep_first = false;
        } else {
            let higher1 = self.get_to_higher(first);
            let higher2 = self.get_to_higher(second);
            if higher1.is_some() && higher2.is_some() {
                return Err(merge_of_two_swept(SweepRecord::HigherSweptImage));
            }
            if higher1.is_some() {
                *keep_first = true;
            } else if higher2.is_some() {
                *keep_first = false;
            }
        }
        Ok(())
    }
}
