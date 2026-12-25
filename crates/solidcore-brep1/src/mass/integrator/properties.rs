// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::integrator::properties` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;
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
use crate::query::brep as qbrep;
use crate::query::brep::LazyBrep;
use crate::surface::surface::Surface;
use crate::topology::loopuse::QueryTopology;
use crate::topology::{
    edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, VertexId,
};
use crate::{EntityRef, Result, SolidError};

pub const OP: &str = "mass::integrator::properties";
/// `SmApiEdgeComputeLength` (the curve's virtual Length). The edge's curve is owned by
/// the edge, so its zone tolerance (`SmTol::GetZoneTol3d(pCurve)`) is the edge's.
pub fn edge_length(k: &Kernel, b: &Brep, e: EdgeId, accuracy: f64) -> Result<f64> {
    let c = edge::curve(b, e)?.ok_or_else(|| {
        Failure::new(OP, MassFailure::EdgeWithoutCurve)
            .with_status(SM_ERR)
            .into_error()
    })?;
    let owner_zone_tol_3d = if c.owner().is_some() {
        Some(edge::tolerance(b, e)?)
    } else {
        None
    };
    c.length_with_zone_tol(k, &edge::interval(b, e)?, accuracy, owner_zone_tol_3d)
}
