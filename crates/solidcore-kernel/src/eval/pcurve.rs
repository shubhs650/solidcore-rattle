// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::pcurve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::eval::pcurve::*;
pub use ::solidcore_geom::eval::pcurve::*;
pub use ::solidcore_geometry3::eval::pcurve::*;
pub use ::solidcore_geometry7::eval::pcurve::*;
use super::boundary_reparam::reparametrised;
use super::spline::{EvalSurface, Nurbs};
use super::uv::{self, Domain};
use super::vec::{v3, VecExt};
use super::{Axes, Curve, Curve2, CurveEval, EvalError, Surface, SurfaceEval};
use crate::math::det;
use crate::math::Vec3;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::crv_deviation::{certified_distance, norm_up};
use crate::nurbs::math::{gamma, CPoint, NOW, UNIT};
use crate::nurbs::srf_basic::{Direction, Surface as NlSurface};
use crate::nurbs::srf_tool::p1::extract_iso_crv;
use crate::SolidError;
use std::collections::HashMap;

/// Most knots a cut takes (the neutral `solidcore-nurbs`' bound, which its cut checks).
use solidcore_nurbs::knot_cut::MAX_KNOTS;

/// The knot span of a parameter (moved to the neutral `solidcore-nurbs`, re-exported here).
pub(crate) use solidcore_nurbs::find_span;

/// Boehm insertion and the exact cut (moved to the neutral `solidcore-nurbs`, re-exported here).
pub(crate) use solidcore_nurbs::knot_cut::insert_guide_knot;
#[cfg(test)]
use solidcore_nurbs::knot_cut::insert_knot;
pub use solidcore_nurbs::knot_cut::{drop_unsupported_knots, segment};
use solidcore_nurbs::knot_cut::{segment_data, SegmentError};

#[cfg(test)]
#[path = "pcurve_tests.rs"]
pub mod tests;
