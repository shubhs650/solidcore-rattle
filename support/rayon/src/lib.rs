// SPDX-License-Identifier: Apache-2.0
//! The part of the crate rayon's interface that solidcore uses, without `unsafe`.
//!
//! A pool keeps its threads and hands them closures that borrow from the caller. In Rust that takes unsafe code. Rattle's own
//! library has it, proved: a scope makes such a closure into a [`Deferred`] that any thread may run, and waits
//! for it. `kept` is a pool made of these.
//!
//! Rust's library has nothing like it, so under `rustc` the same interface is on scoped threads, which start for each call
//! (`started`). The answers are the same, since solidcore takes them in the order of the items.
//!
//! [`Deferred`]: https://github.com/anthropics/rattle/blob/main/rattle/library/std/src/thread/scoped/deferred.rt

#[cfg(not(panic = "unwind"))]
mod kept;
#[cfg(not(panic = "unwind"))]
pub use kept::{
    Scope, ThreadPool, ThreadPoolBuildError, ThreadPoolBuilder, current_num_threads, current_thread_index, prelude,
};

#[cfg(panic = "unwind")]
mod started;
#[cfg(panic = "unwind")]
pub use started::{
    Scope, ThreadPool, ThreadPoolBuildError, ThreadPoolBuilder, current_num_threads, current_thread_index, prelude,
};
