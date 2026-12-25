// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p1` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeMap;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::error::topology::{SideOpen, TopologyFailure};
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::sag_is_kind_of;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::MarkType;
use crate::geom::context::ALL_MARKS;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::math::{max2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep as qbrep;
use crate::surface::surface::p2::BlendEndType;
use crate::surface::surface::p2::CurvatureType;
use crate::surface::surface::p4::NoObject;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, AttributeFilter};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse;
use crate::topology::topology::Topology;
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::LoopId;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

// `SmBoolean` `TRUE` / `FALSE`.
use crate::error::SM_FALSE as FALSE;
use crate::error::SM_TRUE as TRUE;

pub const OP: &str = "topology::brep::p1";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Whether `order` is a permutation of the live arena ids `live` (records removed by
/// `topology.brep_p4`'s deletions leave gaps in the id range).
pub fn check_order<I: crate::topology::ArenaId>(
    order: &[I],
    live: impl Iterator<Item = I>,
) -> Result<()> {
    let mut seen: BTreeMap<u32, bool> = live.map(|id| (id.index(), false)).collect();
    for id in order {
        match seen.get_mut(&id.index()) {
            Some(s) if !*s => *s = true,
            _ => return Err(null("list order is not a permutation of the records")),
        }
    }
    if order.len() != seen.len() {
        return Err(null("list order is not a permutation of the records"));
    }
    Ok(())
}
