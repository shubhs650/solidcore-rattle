// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p1::*;

use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::error::nurbs::BSplineFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::line_plane_intersect;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::polynomial::solve_quadratic;
use crate::geom::tol::{are_same, is_zero};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{min2, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::basis_basic::reparam;
use crate::nurbs::crv_basic::{ConicType, Curve};
use crate::nurbs::crv_common::{circ_arc_tol, quadratic_arc_min_arcs, Arc, DEFAULT_ANGLE_TOL};
use crate::nurbs::crv_nurb::{line_from_pt_and_vector, Projection};
use crate::nurbs::geom::Interval;
use crate::nurbs::iges::{iges_126_curve, Entity126};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, MatrixType, RealMatrix, NOW, NOZ};
use crate::nurbs::nurbs_crv::{
    allocate_nurb_curve, copy_nurb_curve, crv_derivs, crv_derivs_into, crv_eval, crv_remove_knots,
    extract_frame, fixup_curve_knots, fixup_knot_vector, get_knots, to_euclid, MAX_DERIV,
};

/// Methods of [`BSplineCurve`] that need more than its own crate has.
pub trait BSplineCurveInGeometry6: Sized {
    fn charge_query_point(
        &self,
        k: &crate::kernel::Kernel,
        operation: &'static str,
    ) -> Result<()>;
    fn charge_query_native(
        &self,
        k: &crate::kernel::Kernel,
        order: usize,
        nonzero: bool,
        operation: &'static str,
    ) -> Result<()>;
}

impl BSplineCurveInGeometry6 for BSplineCurve {
    /// Prepays the header classification before reserving a native Point call.
    /// General Evaluate/Into calls retain their conservative derivative credit.
    fn charge_query_point(
        &self,
        k: &crate::kernel::Kernel,
        operation: &'static str,
    ) -> Result<()> {
        if let Some(work) = k.context.proof_work() {
            if !work.charge(self.proof_native_point_work(work)) {
                return Err(work.stopped(operation));
            }
        }
        Ok(())
    }

    /// Debits native work only for a private query-owned Kernel view.
    fn charge_query_native(
        &self,
        k: &crate::kernel::Kernel,
        order: usize,
        nonzero: bool,
        operation: &'static str,
    ) -> Result<()> {
        if let Some(work) = k.context.proof_work() {
            if !work.charge(self.proof_native_work(order, nonzero)) {
                return Err(work.stopped(operation));
            }
        }
        Ok(())
    }
}
