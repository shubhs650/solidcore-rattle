// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::arc_length_enclosure` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::ArcLengthParameter;
use crate::error::curve::CurveFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::surface::side::Bracket;

pub const OP: &str = "curve::arc_length_enclosure";

/// The share of the accuracy that one bracket's width, or one bisection's gap, may use. The
/// parameter's enclosure spans at most four of them (the construction above), and its halves'
/// brackets one more; a share of an eighth leaves a margin for the rounding of the evaluation.
pub const SHARES: f64 = 8.0;
