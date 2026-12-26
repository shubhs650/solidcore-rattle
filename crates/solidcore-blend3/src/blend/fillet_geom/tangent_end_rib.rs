// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::tangent_end_rib` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_geom::tangent_end_rib::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSurfaceGeneratorType};
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, RibPoint};
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::krawczyk::{inverse_of_columns3, newton, Linearised};
use crate::geom::tol::within_contact_tol;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p2::ControlPointForm;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::query::curve_surface_gap::trim_same_parameter_gap_bound_within;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;

/// `sm_SectionContactOrder`: the order of contact `k` of a fillet's cross-section with
/// the faces it meets: 1 for a chamfer's straight section, 2 for a round's circular
/// one; a G^n section's is [`gn_section_contact_order`]'s. The section stands off its face as
/// `c s^k` at distance `s` from the contact line; where the face runs tangent into an
/// end face whose normal curvature across the seam differs by `dk`, the end rib leaves
/// the tangent end as `a ~ s^(k/2)` along the rail.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` without surface generator; `SM_ERR` for an unknown one.
pub fn section_contact_order(solver: &FilletSolver) -> Result<u32> {
    let fsg = solver
        .fillet_surface_generator()
        .ok_or_else(|| broken_link(OP_ORDER, NO_SURFACE_GENERATOR))?;
    match fsg.fillet_surface_generator_type() {
        FilletSurfaceGeneratorType::Linear => Ok(1),
        FilletSurfaceGeneratorType::Circular | FilletSurfaceGeneratorType::Conic => Ok(2),
        // ((SmBlendCurveCrossSectionFSG*)pFSG)->GetContinuity() + 1: that generator is
        // retired (WR-685); a G^n section's order is [`gn_section_contact_order`]'s
        FilletSurfaceGeneratorType::BlendCurve | FilletSurfaceGeneratorType::Unknown => {
            Err(defect(OP_ORDER, GENERATOR_WITHOUT_ORDER))
        }
    }
}
