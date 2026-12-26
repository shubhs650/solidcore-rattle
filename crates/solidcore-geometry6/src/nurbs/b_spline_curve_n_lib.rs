// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve_n_lib` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::nurbs::b_spline_curve_n_lib::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve_n_lib::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve_n_lib::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::error::nurbs::BSplineFailure;
use crate::error::{nurbs::NurbsFailure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::{
    are_same_to_tol, map_to_1d, zone_tol_3d, ScaledZero, SmallTopoType, ZONE_TOL_3D,
};
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{min2, EFF_ZERO};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::crv_adv::p1::{Continuity, CurveEnd, BARE_FLAG_REASON};
use crate::nurbs::crv_adv::p2::{Closure, ConstrainedEnds, UnboundedEval};
use crate::nurbs::crv_approx::{
    approx_circ_arc_with_crv_data, approx_nurbs_with_non_rat_crv, calc_num_cpts_to_approx_arc,
    CircArcData,
};
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::crv_fit::p2::interp;
use crate::nurbs::crv_fit::p3::{
    approx_closed_conditions, interp_first_derivs, interp_high_derivs, interp_high_derivs_params,
    interp_knots_and_tangents, EndTangents, ParamSource, VectorKind,
};
use crate::nurbs::crv_fit::p4::approx_end_derivs;
use crate::nurbs::crv_geom::ToleranceKind;
use crate::nurbs::crv_tool::p2::{make_compatible_adj_knots, make_compatible_knot_tol};
use crate::nurbs::geom::{normalize, PI};
use crate::nurbs::knots::{Side, MAX_DEGREE};
use crate::nurbs::math::{translate_sum2_pts, CPoint, MODEL_TOL, NOW, NOZ};
use crate::nurbs::nurbs_crv::{copy_nurb_curve, crv_trim, is_ncrv_degenerate, to_euclid};
use crate::nurbs::spiral::{approx_spiral, Hand, SpiralSpec};
use crate::surface::surface::p2::drop_vectors;

// ---- SmBSplineCurve methods -----------------------------------------------------------

/// Methods of [`BSplineCurve`] that need more than its own crate has.
pub trait BSplineCurveInGeometry6Part4: Sized {
    fn trim(&mut self, k: &Kernel, trim_interval: &mut Extent1d, mode: TrimMode) -> Result<()>;
}

impl BSplineCurveInGeometry6Part4 for BSplineCurve {
    /// Trims the curve to `trim_interval` (`Trim`). Ends within `100` scaled zeros
    /// of the natural interval or of a knot snap to it, and `trim_interval` is
    /// updated to the snapped values; an interval containing the natural interval
    /// changes nothing. Degenerate end segments created by the trim (shorter than the
    /// zone tolerance mapped to parameter space) are removed from dimension-3 model
    /// curves only (WR-441), preserving UV spans exactly, except a short UV end span
    /// that collapses to a pole, which alone is removed (#2129, #21524). A
    /// rational curve keeps its short end spans, and a model curve's end within a pole
    /// of an interior knot of the knot span holding it snaps to that knot, unless the
    /// curve is degenerate at the zone tolerance (WR-575, #2424). With
    /// [`TrimMode::IntervalOnly`] only the interval is computed.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for an end clearly outside the natural interval, without a NURB, or
    /// when the trim fails; `InvalidInput` for ends closer than `SM_EFF_ZERO`.
    fn trim(&mut self, k: &Kernel, trim_interval: &mut Extent1d, mode: TrimMode) -> Result<()> {
        self.trim_with_zone_tol(
            trim_interval,
            mode,
            zone_tol_3d(k, SmallTopoType::NormalSize),
        )
    }
}
