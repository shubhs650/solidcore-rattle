// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::bspline_coincide` has in this crate, besides all that the crates below have under this name.


pub mod exact_rat;

use cad_geom::interval::{next_down, next_up, norm3_upper, Ivl};

use crate::nurbs::math::NOW;
use crate::nurbs::srf_basic::Surface as NurbSurface;

pub use exact_rat::cubic_at_least;
use exact_rat::ExactRat;

/// Fallible preallocation for exact and enclosure builders. An invalid or unallocatable
/// capacity declines this proof instead of panicking; callers can use their normal fallback.
pub fn try_vec<T>(capacity: usize) -> Option<Vec<T>> {
    let mut out = Vec::new();
    out.try_reserve_exact(capacity).ok()?;
    Some(out)
}
