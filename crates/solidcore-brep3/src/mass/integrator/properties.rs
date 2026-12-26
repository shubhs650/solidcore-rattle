// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::integrator::properties` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::mass::integrator::properties::*;
use super::{OdeIntegrator, OdeOptions};
use crate::curve::curve::Curve;
use crate::error::mass::MassFailure;
use crate::error::{Failure, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{ids, AttributeStore, AttributeValue, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::matrix::Matrix;
use crate::geom::tol::are_same;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions, LazyBrep};
use crate::surface::surface::Surface;
use crate::topology::face::p2::{
    surface_knots_inside, trim_curve_breaks, OdeIsoCurveLength, PrecisePropertyLayout, PPF_ALL,
    PPF_AREA, PPF_AREA_FIRST_MOMENTS,
};
use crate::topology::loopuse::QueryTopology;
use crate::topology::{
    edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, VertexId,
};
use crate::{EntityRef, Result, SolidError};

/// Whether region `r` is material, refusing where the kernel is unsure: `IsVoid` FALSE is
/// material, TRUE is void, and `UNSURE` (or any other value) is
/// [`SolidError::UnsureRegion`] naming `r`, never read as either. Not upstream: the rule
/// of every measure and point class that must not decide on a region it cannot classify
/// ([`brep_mass_properties_estimated`]).
///
/// # Errors
///
/// [`SolidError::UnsureRegion`]; [`SolidError::NotFound`] for a dangling id.
pub fn region_material(b: &Brep, r: RegionId) -> Result<bool> {
    match b.region(r)?.is_void() {
        0 => Ok(true),
        1 => Ok(false),
        _ => Err(SolidError::UnsureRegion {
            operation: OP_REGION,
            region: r,
        }),
    }
}

pub const OP_REGION: &str = "mass::integrator::properties::region_material";
