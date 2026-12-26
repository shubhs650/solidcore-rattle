// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::brep::p1::*;
pub(crate) use ::solidcore_geometry6::topology::brep::p1::*;
pub(crate) use ::solidcore_brep1::topology::brep::p1::*;
pub(crate) use ::solidcore_brep2::topology::brep::p1::*;
pub(crate) use ::solidcore_brep3::topology::brep::p1::*;
pub(crate) use ::solidcore_brep5::topology::brep::p1::*;
pub(crate) use ::solidcore_brep6::topology::brep::p1::*;
use crate::methods::*;

use std::collections::BTreeMap;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::{SideOpen, TopologyFailure};
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::sag_is_kind_of;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::{with_mark_lock, MarkType, ALL_MARKS};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::heal::face_props::{HealerOpType, LoopObject};
use crate::heal::heal_data::p1::HealBrepTargets;
use crate::heal::heal_data::p2::HealData;
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::nurbs::knots::Side;
use crate::query::brep::BrepFaceServices;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::p2::{BlendEndType, CurvatureType, DerivSurfDefinition};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, AttributeFilter};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse;
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{
    Brep, BrepEdit, EdgeId, EdgeuseId, FaceId, LoopId, RegionId, ShellId, VertexId, VertexuseId,
};

// `SmBoolean` `TRUE` / `FALSE`.
use crate::error::SM_FALSE as FALSE;
use crate::error::SM_TRUE as TRUE;

/// `HealBrep`: runs the healer sequence (`SmHealData::HealBrep`, on a fresh
/// [`HealData`]) up to and including `healer_op` on the given vertices, edges and
/// faces (default: all), optionally making the UV trim curves. Upstream returns
/// `SM_SUCCESS` whatever the healer reports: only [`SolidError::Unported`] (from the
/// healer's own stubs, `heal.heal_data_p3` and later) propagates.
///
/// # Errors
///
/// [`SolidError::Unported`] from the healer.
pub fn heal_brep(
    k: &mut Kernel,
    b: &mut Brep,
    healer_op: HealerOpType,
    opt_vertices: Option<&[VertexId]>,
    opt_edges: Option<&[EdgeId]>,
    opt_faces: Option<&[FaceId]>,
    make_uv_trim_curves: bool,
) -> Result<()> {
    let mut heal_data = HealData::<HealLoopHandle>::default();
    // pass the call along (status ignored upstream)
    heal_data.heal_brep(
        k,
        Some(b),
        healer_op,
        HealBrepTargets {
            vertices: opt_vertices,
            edges: opt_edges,
            faces: opt_faces,
        },
        make_uv_trim_curves,
    )?;
    Ok(())
}
