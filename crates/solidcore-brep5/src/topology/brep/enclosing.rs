// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::enclosing` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::query::face::p1::calculate_shell_bounding_box;
use crate::topology::brep::p1::regions;
use crate::topology::shell::SM_TRUE;
use crate::topology::{Brep, ShellId};

pub const OP: &str = "topology::brep::enclosing::put_enclosing_shells_first";

/// The most `SmShell::IsInnerShellOf` calls one body takes; a body that would need more is
/// refused instead of ray casting without end.
pub const MAX_CONTAINMENT_TESTS: usize = 1 << 16;

std::thread_local! {
    pub static CONTAINMENT_TESTS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Number of `SmShell::IsInnerShellOf` containment tests run by [`put_enclosing_shells_first`] on
/// the current thread.
#[must_use]
pub fn containment_tests() -> usize {
    CONTAINMENT_TESTS.with(std::cell::Cell::get)
}
