// SPDX-License-Identifier: Apache-2.0
//! `catch_unwind` for tests, where a panic ends the process, and `Command`, which Rattle lacks.
//!
//! In Rattle, `std::panic::catch_unwind` never returns an error: the process is gone. So `tools/rk` runs
//! such a test again, in a new process, and tells it which of its calls panicked and with what text. Those
//! return that error without running their closure. The test goes on to its next call, and so on, until
//! it passes, or panics where nothing catches it.
//!
//! What a closure changes before it panics is lost. A test that looks at that can't use this.
//!
//! Under `rustc`, and in any process that `tools/rk` didn't start, it is `std`'s function.

mod process;

pub use process::{Command, ExitStatus, Output};
use std::any::Any;
use std::panic::AssertUnwindSafe;
use std::sync::atomic::{AtomicUsize, Ordering};

static CALLS: AtomicUsize = AtomicUsize::new(0);

/// Runs `f`, and gives its value, or the panic's text as a `String` if it panics.
pub fn catch_unwind<R>(f: impl FnOnce() -> R) -> Result<R, Box<dyn Any + Send>> {
    if std::env::var_os("RK_CATCH").is_none() {
        return std::panic::catch_unwind(AssertUnwindSafe(f));
    }
    let call = CALLS.fetch_add(1, Ordering::SeqCst);
    if let Ok(text) = std::env::var(format!("RK_CAUGHT_{call}")) {
        return Err(Box::new(text));
    }
    // `tools/rk` reads which call was running when the process ended.
    eprintln!("\u{1}catch {call}");
    let result = std::panic::catch_unwind(AssertUnwindSafe(f));
    eprintln!("\u{1}caught {call}");
    result
}
