// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::form_fill::linkage` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::form_fill::linkage::*;
pub(crate) use ::solidcore_geom::geom::form_fill::linkage::*;

use crate::eval::SurfaceEval;
use solidcore_nurbs::plan::partials::MAX_PARTIAL_ORDER;

use crate::Vec3;

pub(crate) use solidcore_nurbs::form_fill::linkage::{Jet, Target, MAX_CONTINUITY};

/// The surface `s` near `uv` as a height along its unit normal `n` (either sign) over its tangent
/// plane, to order `order` (2 ..= [`MAX_CONTINUITY`]), on the frame `t = n × w`, `w` (`w` a unit
/// tangent vector): see [`Jet`]. `None` where the surface has no tangent plane (a pole) or cannot
/// be evaluated.
pub fn surface_jet(s: &SurfaceEval, uv: [f64; 2], n: Vec3, w: Vec3, order: usize) -> Option<Jet> {
    if !(2..=MAX_CONTINUITY).contains(&order) {
        return None;
    }
    from_partials(&s.partials(uv[0], uv[1])?, n, w, order)
}
