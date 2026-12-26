// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `session` has in this crate, besides all that the crates below have under this name.
#![cfg_attr(
    feature = "profile",
    doc = "- **Profiles** (feature `profile`): [`profiled`] returns the kernel's profile of each \
           ops call made inside it, one per call, each taken from the call's own kernel so that \
           calls on other threads never mix into it. Without the feature none of this exists."
)]

pub use ::solidcore_ops1::session::*;
pub use ::solidcore_ops2::session::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::cell::Cell;
use std::num::NonZeroUsize;
use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
use std::sync::{Arc, Mutex, OnceLock, PoisonError, Weak};

use solidcore::blend::fillet_section::definition::StationMemo;
use solidcore::kernel::{
    CancelToken, ContactReading, ContactReadings, Kernel, KernelOptions, UpstreamFixes,
};
use solidcore::topology::brep::p3::{brep_copy, brep_copy_mapped};
use solidcore::topology::proto_topology::p1::CopyBrepMap;
use solidcore::topology::BrepEdit;
use solidcore::EntityRef;
use solidcore::{Brep, SolidError};

use crate::body::Body;
use crate::error::{is_no_answer, status};
use crate::{Error, ErrorClass, FailureCode, Result};

/// The memos the application's kernels share ([`SharedMemos`]: the blends recertified, the
/// loop area signs certified, the neighbourhoods a check found clean), so that what one
/// pool's kernel worked out serves every other kernel too (a hit returns what working it out
/// again returns, so sharing them changes no answer, only the work). A check runs on
/// whichever of the session's kernels is free, after the operation that made its body ran
/// on another, so without them a check meets only what its own kernel happened to see.
/// `None` until the application names them ([`set_shared_memos`]): the session's own
/// kernels then each keep their own, as before.
/// Their type, at the seam: the application's wrapper names it through this crate, not
/// through solidcore's internals (`cargo xtask layers`).
pub use solidcore::kernel::SharedMemos;

/// `f`'s value, and how much the kernels' work counter `counter` grew in the ops calls this
/// thread makes inside it (tests: what the kernel did, whichever kernels the calls ran on).
#[cfg(test)]
pub(crate) fn counted<T>(counter: Counter, f: impl FnOnce() -> T) -> (T, u64) {
    let outer = COUNTED.with(|c| c.replace(Some((counter, 0))));
    let value = f();
    let grew = COUNTED.with(|c| c.replace(outer)).map_or(0, |(_, n)| n);
    (value, grew)
}

#[cfg(test)]
pub mod tests;
