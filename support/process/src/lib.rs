// SPDX-License-Identifier: Apache-2.0
//! `std::process`'s `Command` and what goes with it, which Rattle lacks: its programs can't start others.
//!
//! [`Command::spawn`] always fails, with an error that says it isn't ported. [`Command::output`] and
//! [`Command::status`] work in a test that `tools/rk` runs, and start the test's own program again: the test
//! asks `tools/rk` to run it with other arguments and variables, and reads the answer from its standard input.
//! The new process's two outputs come back as one, as its standard output.
//!
//! Under `rustc` all of these are `std`'s.

#[cfg(panic = "unwind")]
pub use std::os::unix::process::ExitStatusExt;
#[cfg(panic = "unwind")]
pub use std::process::{Child, ChildStderr, ChildStdin, ChildStdout, Command, ExitStatus, Output, Stdio};

#[cfg(not(panic = "unwind"))]
mod asked;
#[cfg(not(panic = "unwind"))]
pub use asked::{Child, ChildStderr, ChildStdin, ChildStdout, Command, ExitStatus, ExitStatusExt, Output, Stdio};
