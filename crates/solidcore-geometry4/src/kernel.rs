// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `kernel` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::kernel::*;

use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::{Arc, Mutex};

use crate::error::SolidError;
use crate::geom::context::Context;

/// Test-only seam of `boolean::topology_intersector::curved_strip`
/// (tangency-labs/solidcraft#18166): where an operation's topology intersector drops the
/// curves over curved coincident strips, each run in `runs` is made first on a copy of the
/// operation's real intersection list, and the number of intervals it drops appended to
/// `dropped`. `active` is the run being made; its perturbations are read by the drop's
/// checks.
#[cfg(feature = "test-support")]
#[derive(Debug, Default)]
pub struct StripProbe {
    /// The runs still to make (taken by the first drop reached).
    pub runs: Vec<StripProbeRun>,
    /// The intervals each run dropped, in order.
    pub dropped: Vec<usize>,
    /// The run being made.
    pub active: Option<StripProbeRun>,
}

/// One run of [`StripProbe`]: the drop at tolerance `tol`, with `extra` added to the
/// strip's enclosure, the dropped curve's gap and N's piece's gap (in that order), and,
/// with `event_on_n`, a synthetic interval end on N at the middle of its piece.
#[cfg(feature = "test-support")]
#[derive(Clone, Copy, Debug, Default)]
pub struct StripProbeRun {
    /// The tolerance the drop is called with.
    pub tol: f64,
    /// Added to the strip's bound, the curve's gap and N's piece's gap.
    pub extra: [f64; 3],
    /// A synthetic interval end on N inside its piece.
    pub event_on_n: bool,
}
