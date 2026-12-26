// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::krawczyk` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::krawczyk::*;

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
