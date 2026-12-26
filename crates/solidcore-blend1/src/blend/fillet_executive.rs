// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The fillet executive (`SmFilletExecutive`): drives the fillet solvers over a B-rep,
//! and the fillet laws (`SmFilletLaw`) that give the radius along a filleted edge.
//! Split by plan unit.
//!
//! Upstream: `source/SMLib/inc/SmFilletExecutive.h`, `source/SMLib/src/SmFilletExecutive.cpp`.

pub mod p1;
pub mod p3;
pub mod session;
pub use solidcore_kernel::blend::fillet_executive::supported;

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::{FilletLaw, FilletLawKind};
pub(crate) use p3::{FitKind, FitSize, NoRoomReason};
