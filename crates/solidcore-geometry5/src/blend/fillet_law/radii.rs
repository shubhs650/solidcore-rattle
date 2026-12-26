// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_law::radii` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::blend::fillet_law::radii::*;

use super::{FilletLaw, FilletLawKind};
use crate::geom::extent1d::Extent1d;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::crv_nurb::greville_abscissa;
use crate::topology::edge as topo_edge;
use crate::topology::vertex as topo_vertex;
use crate::topology::EdgeId;
use crate::topology::VertexId;
use crate::{Result, SolidError, Vec3};
pub const OP_CHAIN: &str = "blend::fillet_executive::FilletLaw::chain_of_radii";

/// Normalization and mirroring must both preserve a positive parameter width.
pub fn chain_law_map(from: f64, to: f64, reversed: bool) -> Result<Extent1d> {
    let (lo, hi) = if reversed {
        (1.0 - to, 1.0 - from)
    } else {
        (from, to)
    };
    if !(lo.is_finite() && hi.is_finite() && hi > lo) {
        return Err(SolidError::invalid_input(
            OP_CHAIN,
            "tangent chain has an unrepresentable radius-law parameter interval",
        ));
    }
    Ok(Extent1d::from_min_max(lo, hi))
}
