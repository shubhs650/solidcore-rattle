// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::edgeuse::p2::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{Result, SolidError};
use crate::geom::attribute::AttributeStore;
use crate::geom::context::Context;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::SolutionEnd;
use crate::geom::tol::{contact_tol_3d, zone_reach_3d};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::DropCurveFail;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1::brep_handle;
use crate::topology::edgeuse::p1::drop_curve_fail;
use crate::topology::edgeuse::p1::edge;
use crate::topology::edgeuse::p1::edge_brep;
use crate::topology::edgeuse::p1::face;
use crate::topology::edgeuse::p1::faceuse;
use crate::topology::edgeuse::p1::mate;
use crate::topology::edgeuse::p1::orientation;
use crate::topology::edgeuse::p1::radial;
use crate::topology::edgeuse::p1::set_uv_trim_curve;
use crate::topology::edgeuse::p1::uv_trim_curve;
use crate::topology::edgeuse::p1::UvTrimCurveArg;
use crate::topology::edgeuse::p3::BinormalOptions;
use crate::topology::topology as topo;
use crate::topology::{Brep, EdgeuseId, ObjectHandle};

/// `pE->SetTolerance(tolerance)` of the edge use's edge (`SmEdge::SetTolerance` with
/// its default arguments).
pub fn edge_set_tolerance(b: &mut Brep, eu: EdgeuseId, tolerance: f64) -> Result<()> {
    let e = edge(b, eu)?.ok_or_else(|| null("SetTolerance: edge use without edge"))?;
    crate::topology::edge::set_tolerance(b, e, tolerance, true, true)
}
