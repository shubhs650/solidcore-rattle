// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::a_object` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::a_object::*;

use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::math::Vec3;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::topology;

// ---- NLI_Math.h -------------------------------------------------------------------

/// `NI_CPtToPtEuclid_specialized`: the Euclidean point of `pw`, with the rational and
/// planar cases chosen by the flags instead of by `pw`'s `w` / `z` (`now`: not
/// rational, use `x, y, z` as they are; `noz`: planar, `z = 0`).
#[must_use]
pub fn cpt_to_pt_euclid_specialized(noz: bool, now: bool, pw: CPoint) -> Vec3 {
    if now {
        let z = if noz { 0.0 } else { pw.z };
        Vec3::new(pw.x, pw.y, z)
    } else {
        let reciprocal_w = 1.0 / pw.w;
        let x = pw.x * reciprocal_w;
        let y = pw.y * reciprocal_w;
        let z = if noz { 0.0 } else { pw.z * reciprocal_w };
        Vec3::new(x, y, z)
    }
}

/// `NI_VectorBlendCPt_specialized`: `bw + alpha * aw`, with `z` / `w` set to
/// [`NOZ`] / [`NOW`] when the flags say the point has none.
#[must_use]
pub fn vector_blend_cpt_specialized(
    noz: bool,
    now: bool,
    alpha: f64,
    aw: CPoint,
    bw: CPoint,
) -> CPoint {
    let x = bw.x + alpha * aw.x;
    let y = bw.y + alpha * aw.y;
    let z = if noz { NOZ } else { bw.z + alpha * aw.z };
    let w = if now { NOW } else { bw.w + alpha * aw.w };
    CPoint::new(x, y, z, w)
}
