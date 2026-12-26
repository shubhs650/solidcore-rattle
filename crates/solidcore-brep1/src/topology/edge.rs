// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edge` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::edge::*;
pub(crate) use ::solidcore_geometry3::topology::edge::*;
pub(crate) use ::solidcore_geometry4::topology::edge::*;
pub(crate) use ::solidcore_geometry6::topology::edge::*;
use crate::methods::*;

pub mod edge_form;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{are_same_to_tol, scaled_zero2};
use crate::heal::gap::{EdgeEdgeGap, EdgeFaceGap, VertexEdgeGap};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::surface::surface::Surface;
use crate::topology::brep::p2 as brep_p2;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::proto_topology::p1::owning_topology;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, Edge, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopuseId, RegionId, ShellId, VertexId,
    VertexuseId,
};

pub(crate) use crate::topology::edgeuse::p1::edge_brep as brep;
pub use crate::topology::edgeuse::p1::edge_is_lamina as is_lamina;
pub(crate) use crate::topology::edgeuse::p1::primary_edgeuse;
pub(crate) use crate::topology::vertexuse::edge_is_wire as is_wire;

/// A B-spline copy of the edge's curve (the B-spline base of a line, conic or B-spline
/// curve, with its NURB built if it was still lazy) trimmed to the edge interval; `None`
/// when the edge has no B-spline base or the trim fails.
pub fn create_trimmed_nurbs_curve(k: &Kernel, b: &Brep, e: EdgeId) -> Result<Option<Curve>> {
    let Some(c) = b.edge(e)?.curve.as_ref() else {
        return Ok(None);
    };
    create_trimmed_nurbs_curve_in_interval(k, c, b.edge(e)?.interval)
}

/// Trims a B-spline form of `c` to `ivl` without modifying any edge in a B-rep.
pub fn create_trimmed_nurbs_curve_in_interval(
    k: &Kernel,
    c: &Curve,
    mut ivl: Extent1d,
) -> Result<Option<Curve>> {
    let base = match crate::curve::from_parameters::b_spline_part(k, c) {
        Ok(Some(base)) => base.into_owned(),
        Ok(None) => return Ok(None),
        Err(err) => {
            failed(err)?;
            return Ok(None);
        }
    };
    let mut copy = Curve::from(base);
    let status = copy.trim(k, &mut ivl, TrimMode::Notify);
    trimmed_nurbs_result(status, copy)
}

/// A failed trim has no curve; control errors leave before the copy is selected.
pub fn trimmed_nurbs_result(status: Result<()>, copy: Curve) -> Result<Option<Curve>> {
    match status {
        Ok(()) => Ok(Some(copy)),
        Err(err) => {
            failed(err)?;
            Ok(None)
        }
    }
}

/// An error a caller treats as a failed status: unported dependencies and
/// cooperative cancellation propagate.
pub fn failed(e: SolidError) -> Result<()> {
    if e.is_unported_or_cancelled() {
        Err(e)
    } else {
        Ok(())
    }
}

// ---- predicates ---------------------------------------------------------------------------

/// `IsManifold`: four edge uses, the first a loop edge use (two faces, both sides).
pub fn is_manifold(b: &Brep, e: EdgeId) -> Result<bool> {
    let list = &b.edge(e)?.edgeuses;
    // manifold edges connect to two sides of two faces through 4 edgeuses
    let [first, _, _, _] = list.as_slice() else {
        return Ok(false);
    };
    // Edgeuse types must be LoopEdgeuses
    eu1::is_loop_edgeuse(b, *first)
}

/// Runs `body` with `env` bound to the object's context (`GetContext()`): the
/// environment's context, else `k`'s, as a destructor's `Notify` reaches it.
pub fn with_object_context<T>(
    k: &mut Kernel,
    env: &mut NotifyEnv<'_>,
    body: impl FnOnce(&mut NotifyEnv<'_>) -> T,
) -> T {
    let key_of = env.key_of;
    let context: &mut Context = match env.context.as_deref_mut() {
        Some(context) => context,
        None => &mut k.context,
    };
    let mut n = NotifyEnv {
        records: &mut *env.records,
        attributes: &mut *env.attributes,
        context: Some(context),
        key_of,
    };
    body(&mut n)
}
