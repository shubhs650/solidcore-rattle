// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::srf_in_volume` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::determinate_4x4;
use crate::geom::object::NotifyOperation;
use crate::geom::tol::is_zero;
use crate::geom::transform::Transform;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{LocationType, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::is_kind_of as surface_is_kind_of;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::surface::surface::p2::SRF_IN_VOLUME_TYPE;
use crate::surface::volume::p1::{
    lift_first_derivative_srf, lift_second_derivative_srf, lift_third_derivative_srf,
};
use crate::surface::volume::EvalOptions;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

pub const OP: &str = "surface::srf_in_volume::SrfInVolume";
pub const OP_EVAL: &str = "surface::srf_in_volume::SrfInVolume::evaluate";
pub const OP_NORMAL: &str = "surface::srf_in_volume::SrfInVolume::evaluate_normal";
pub const OP_STEP: &str = "surface::srf_in_volume::SrfInVolume::step_inversion";
pub const OP_EXACT: &str = "surface::srf_in_volume::SrfInVolume::make_exact_b_spline_if_possible_with";
pub const OP_READ: &str = "surface::srf_in_volume::SrfInVolume::read_from_db";

/// `MAX_DERIVS` of `Evaluate`: the volume lifts go up to third derivatives.
pub const MAX_DERIVS: usize = 3;

/// `SmTransform::LoadAxis2Placement`: the placement of a right-handed, unit,
/// orthonormal transform (`IsUnitOrthonormal`), else `None` (`SM_ERR`).
pub fn transform_axis2_placement(t: &Transform) -> Option<Axis2Placement> {
    // init output
    let mut placement = Axis2Placement::default();
    placement.init();

    // check for right-handed coordinate system (IsUnitOrthonormal)
    // Determinate must be 1
    let det = determinate_4x4(t.matrix());
    if !is_zero(det - 1.0) {
        return None;
    }
    // Each axis length must be one - need only to check two
    let x = t.to_x_axis();
    if !is_zero(x.dot(x) - 1.0) {
        return None;
    }
    let y = t.to_y_axis();
    if !is_zero(y.dot(y) - 1.0) {
        return None;
    }

    // set output (SetCanonical's status is ignored)
    let _ = placement.set_canonical(t.to_disp(), x, y);
    Some(placement)
}

// ---- helpers ------------------------------------------------------------------------

/// Entry `i` of an evaluation array, or `UNDEF` (an unwritten `SmVector3d`).
pub fn at(v: &[Vec3], i: usize) -> Vec3 {
    v.get(i).copied().unwrap_or(Vec3::UNDEF)
}

/// Writes entry `i` of an evaluation array.
pub fn put(v: &mut [Vec3], i: usize, x: Vec3) -> Result<()> {
    let slot = v
        .get_mut(i)
        .ok_or_else(|| SolidError::invalid_input(OP_EVAL, "evaluation array too short"))?;
    *slot = x;
    Ok(())
}
