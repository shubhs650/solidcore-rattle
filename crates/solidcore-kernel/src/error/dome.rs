// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A dome's shape and its refusals (`topology::brep::dome`'s, named by ops' error).

/// The shape of a dome, and why a dome is refused: neutral (`cad-refusals`), so an application
/// names them without a kernel.
pub use cad_refusals::{DomeRefusal, DomeShape};
