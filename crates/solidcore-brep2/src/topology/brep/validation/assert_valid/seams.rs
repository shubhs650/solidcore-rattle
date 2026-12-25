// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid::seams` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::error::Result;
use crate::geom::assert_array::{AssertArray, ObjectKey};
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::query::brep::BrepFaceServices;
use crate::topology::brep_cache::CacheObject;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopuseId, ShellId, VertexId};

// ---- level-0 helpers (WP2, wired: #1472) ------------------------------------------------------------

/// `SmEdgeuse::HasDogLegNearPole()` of `eu`: `true` when the UV trim's control polygon
/// turns to follow a singular surface boundary (Edgeuse test 20 fails on `true`).
pub(super) fn has_dog_leg_near_pole(k: &mut Kernel, b: &mut Brep, eu: EdgeuseId) -> Result<bool> {
    crate::topology::edgeuse::p2::has_dog_leg_near_pole(k, b, eu).map(|d| d.has_dog_leg)
}

/// `m_pUVTrimCurve->AssertNoPeriodicJump(bClosedU, bClosedV, sUVDomain)`: `true` when
/// the UV trim `curve` of an edge use does not jump across a periodic boundary of the
/// surface domain `domain` (closed in U / V as given). Edgeuse test 7.
pub(super) fn assert_no_periodic_jump(
    _k: &Kernel,
    curve: &Curve,
    closed_u: bool,
    closed_v: bool,
    domain: &Extent2d,
) -> Result<bool> {
    crate::nurbs::b_spline_curve::p3::assert_no_periodic_jump_of(curve, closed_u, closed_v, domain)
}
