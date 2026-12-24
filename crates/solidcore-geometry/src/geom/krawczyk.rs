// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::krawczyk` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::krawczyk::*;

use crate::blend::fillet_section::certificate::inverse4;
use crate::blend::fillet_section::interval::{cmax, round_up, Ivl};
use crate::blend::fillet_section::tay::Ring;
use crate::blend::fillet_section::taylor_model::TmN;
use crate::error::Result;
use crate::geom::vector3d::Vec3;

impl<const M: usize> KNumber for TmN<M> {
    fn scaled(self, y: f64) -> Self {
        self.scale(Ivl::from(y))
    }
    fn hull(self) -> Ivl {
        self.range()
    }
}

/// The inverse (rows) of a 4 × 4 matrix given by columns.
pub fn inverse_of_columns4(j: &[[f64; 4]; 4]) -> Option<[[f64; 4]; 4]> {
    let mut rows = [[0.0_f64; 4]; 4];
    for (jj, col) in j.iter().enumerate() {
        for (row, &x) in rows.iter_mut().zip(col) {
            if let Some(r) = row.get_mut(jj) {
                *r = x;
            }
        }
    }
    let inv = inverse4(&rows).ok()?;
    inv.iter().flatten().all(|x| x.is_finite()).then_some(inv)
}
