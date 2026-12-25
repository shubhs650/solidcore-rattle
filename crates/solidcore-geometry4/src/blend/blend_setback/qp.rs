// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_setback::qp` has in this crate, besides all that the crates below have under this name.


use super::{el, el_mut, past_table, smax, smin};
use crate::error::Result;
use crate::geom::vector3d::sqrt;
use crate::math::det;
use core::cell::Cell;

/// Deterministic work done by a constraint-source solve.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub struct QpStats {
    /// Exact row materialization attempts, including slots found to have no row.
    pub rows_built: usize,
    /// Maximum number of selected rows held by the working set.
    pub peak_rows_held: usize,
    /// Dual active-set iterations, including the final feasibility scan.
    pub steps: usize,
}
