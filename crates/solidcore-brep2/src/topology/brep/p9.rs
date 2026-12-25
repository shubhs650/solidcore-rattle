// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p9` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::object::NotifyOperation;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::Surface;
use crate::topology::edge;
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{
    Brep, EdgeId, FaceId, Loop, LoopId, Loopuse, LoopuseStart, RegionId, ShellId, Vertex, VertexId,
    Vertexuse, VertexuseId, VertexuseOwner,
};
use crate::EntityRef;

/// Identity transport at the actual curve construction event. Legacy callbacks
/// keep their existing domain; Actual receives the original object and live stores.
#[derive(Clone, Copy)]
pub enum CurveIdentity<'a> {
    /// Existing infallible edge/type resolver.
    Legacy(&'a dyn Fn(EdgeId, i64) -> crate::geom::object::ObjectRef),
    /// Existing checked edge/type resolver.
    Checked(&'a dyn Fn(EdgeId, i64) -> Result<crate::geom::object::ObjectRef>),
    /// Checked issuer with the real curve, including a not-yet-installed copy.
    Actual(
        &'a dyn Fn(
            EdgeId,
            &mut Curve,
            &mut edge::NotifyEnv<'_>,
        ) -> Result<crate::geom::object::ObjectRef>,
    ),
}
impl CurveIdentity<'_> {
    pub fn resolve(
        self,
        edge: EdgeId,
        curve: &mut Curve,
        env: &mut edge::NotifyEnv<'_>,
    ) -> Result<crate::geom::object::ObjectRef> {
        match self {
            Self::Legacy(resolve) => Ok(resolve(edge, curve.type_code())),
            Self::Checked(resolve) => resolve(edge, curve.type_code()),
            Self::Actual(issue) => issue(edge, curve, env),
        }
    }
}
