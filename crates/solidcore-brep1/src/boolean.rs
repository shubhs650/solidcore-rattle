// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Boolean operations (union, intersection, difference) on solids, plus the
//! classification and merge steps they are built from.
//!
//! Upstream: `SmTopologySolver`, `SmMerge`, `SmRegion`, `SmBrepCutting` and related
//! files in `source/SMLib`, and the boolean entry points of `SM_API/SmApiBrep`.

pub mod screw_edge_run;
