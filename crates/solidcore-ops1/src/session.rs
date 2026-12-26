// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `session` has in this crate, besides all that the crates below have under this name.
#![cfg_attr(
    feature = "profile",
    doc = "- **Profiles** (feature `profile`): [`profiled`] returns the kernel's profile of each \
           ops call made inside it, one per call, each taken from the call's own kernel so that \
           calls on other threads never mix into it. Without the feature none of this exists."
)]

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
pub(crate) use solidcore::kernel::SharedMemos;

/// A call's fuel as [`with_body`] found it: `(spent, limit)` when the tank was empty.
#[derive(Clone, Copy)]
pub struct Empty(pub Option<(u64, u64)>);

thread_local! {
    /// This thread's mark in [`THREAD_MEMOS`], held twice for as long as the thread runs.
    pub static THREAD_RUNS: std::cell::RefCell<Option<Arc<()>>> =
        const { std::cell::RefCell::new(None) };
    /// This thread's own fixes, when it named some ([`set_thread_fixes`]).
    pub static THREAD_FIXES: Cell<Option<UpstreamFixes>> = const { Cell::new(None) };
    /// This thread's "Certify geometry" ([`certifying`]).
    pub static CERTIFY: Cell<bool> = const { Cell::new(true) };
    /// How this thread's calls read contacts ([`settling_contacts`]).
    pub static CONTACTS: std::cell::RefCell<ContactReadings> =
        std::cell::RefCell::new(ContactReadings::default());
    /// How many kernel calls this thread is inside: a panic now is caught ([`run_on`]).
    pub static IN_CALL: Cell<u32> = const { Cell::new(0) };
    /// Whether this thread is running the failure callback.
    pub static IN_HOOK: Cell<bool> = const { Cell::new(false) };
    /// Whether the call running on this thread was cancelled, as [`with_body`] decided it when it
    /// kept or put back its body: [`run_with`] then answers the same, so a cancel landing between
    /// the two never leaves an edit in place under a `Cancelled` answer.
    pub static STOPPED: Cell<Option<bool>> = const { Cell::new(None) };
    /// The fuel tank of the call running on this thread ([`crate::fuel`]), for [`with_body`]
    /// to read whether it ran out when it keeps or puts back its body. Weak, unlike upstream's:
    /// the call keeps it, so a thread that ends drops none.
    pub static TANK: std::cell::RefCell<Option<Weak<CancelToken>>> =
        const { std::cell::RefCell::new(None) };
    /// Whether the call running on this thread ran out of fuel, and how far, as [`with_body`]
    /// decided it when it kept or put back its body: [`run_with`] then answers the same.
    pub static EMPTY: Cell<Option<Empty>> = const { Cell::new(None) };
    /// The kernel's own statement of the last error a call on this thread failed with
    /// ([`take_failure_detail`]).
    pub static DETAIL: std::cell::RefCell<Option<String>> = const { std::cell::RefCell::new(None) };
    /// The call running on this thread ([`current_call`]).
    pub static CURRENT: Cell<Option<&'static str>> = const { Cell::new(None) };
    /// The code of the last failed call on this thread ([`take_failure_code`]).
    pub static CODE: Cell<Option<FailureCode>> = const { Cell::new(None) };
    /// The last kernel error the call running on this thread typed into an [`Error`] ([`noted`]):
    /// its kind's code, its operation, its class, and the name of the variant it became.
    pub static NOTED: Cell<Option<(u16, &'static str, ErrorClass, &'static str)>> = const { Cell::new(None) };
    /// The kernel's own statement of a kernel error the call running on this thread typed into
    /// a bare status ([`keep_words`]), with that error's kind's code and operation.
    pub static WORDS: std::cell::RefCell<Option<(u16, &'static str, String)>> = const { std::cell::RefCell::new(None) };
}

/// [`noted`] for a kernel error already taken apart: its kind's code, its operation and its
/// class.
pub fn noted_as(kind: u16, operation: &'static str, class: ErrorClass, r: Error) -> Error {
    if in_call() {
        // (a thread being torn down notes nothing)
        let _ = NOTED.try_with(|n| n.set(Some((kind, operation, class, r.name()))));
    }
    r
}

/// Is this thread inside a kernel call, whose panic the session catches? (Crash reports mark
/// such a panic recovered.)
#[must_use]
pub fn in_call() -> bool {
    IN_CALL.with(Cell::get) > 0
}
