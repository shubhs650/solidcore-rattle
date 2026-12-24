// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::certified_line` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

 // NaN-refusing tests

use crate::math::det;
use std::collections::BTreeMap;
use std::sync::Arc;

use crate::blend::fillet_section::interval::{cmax, cmin, round_down, round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::error::Result;
use crate::kernel::CancelToken;
use crate::kernel::WorkCounters;
use crate::math::{Point3, Vec3};

/// How a leaf's pass ended.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Stop {
    /// Not run: nothing can be proved of the line or the domain (no tolerance, a line of no
    /// length, a domain off the net's knots, an empty interval). The guesses alone answer.
    #[default]
    NotRun,
    /// Every box was decided, excluded or left.
    Finished,
    /// Stopped at [`MAX_SCRATCH_BOXES`] with boxes still to visit ([`FloorKind::Unvisited`]).
    AtLimit,
}

/// What a solve's drop did (module docs, "The drop").
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Drops {
    /// The side enclosures it made: at most its budget.
    pub enclosures: usize,
    /// Whether it stopped at its budget (a set it had not shown farther is kept) or did not
    /// run past its bounds on boxes or on the pairs it tests.
    pub out_of_budget: bool,
    /// Plain boxes with no root it dropped.
    pub no_root: usize,
    /// Edge boxes it dropped.
    pub edge: usize,
    /// Of the boxes it dropped, those in sets that read another leaf's records: a set over
    /// more than one leaf, or with a member's side on its leaf's border read across it.
    pub across: usize,
}
