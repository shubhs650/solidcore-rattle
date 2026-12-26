// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::proto_topology::p2::*;

use cad_geom::interval::{box3, Ivl};

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::BooleanFailure;
use crate::error::topology::TopologyFailure;
use crate::error::EntityRef;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{xsect_tol3d, zone_tol3d, ScaledZero};
use crate::intersect::curve_class::p3::curve_runs_along;
use crate::intersect::curve_class::p6::MergeContext;
use crate::intersect::curve_class::{CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassObject, ClassObjectKind, MergeOutputs, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, max3, max4, min2, Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::surface::surface::exact_pieces::{common_trim_interval, trim_unsnapped};
use crate::surface::surface::p2::SurfaceKind;
use crate::topology::brep::p5::EdgeInFace;
use crate::topology::VertexId;

pub mod imprint_ends;

use super::p1::proto::{
    are_connected, can_imprint, find_position_from_pcs, seam_curve, topo_dimension, ED_TOL_FACTOR,
};
use super::p1::EdgeDefId;
use super::p1::ProtoEdgeId;
use super::p1::ProtoTopology;
use super::p1::ProtoVertex;
use super::p1::ProtoVertexId;
use super::p1::SeamStraddle;
use super::p1::VertexDefId;
use super::p1::VertexDefinition;

/// Whether a face of `e1` and a face of `e2` are flush: planar, facing the same way, and no
/// farther apart than `reach`.
///
/// # Errors
///
/// Those of the `topology` queries.
pub fn flush_faces<O: Copy>(
    k: &Kernel,
    topology: &impl ProtoTopology<O>,
    e1: O,
    e2: O,
    reach: f64,
) -> Result<bool> {
    for f1 in topology.edge_faces(e1)? {
        let Some((p1, n1)) = topology.face_outward_plane(k, f1)? else {
            continue;
        };
        for f2 in topology.edge_faces(e2)? {
            let Some((p2, n2)) = topology.face_outward_plane(k, f2)? else {
                continue;
            };
            if n1.dot(n2) > 0.0
                && n1.cross(n2).length() <= EFF_ZERO
                && (p2 - p1).dot(n1).abs() <= reach
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}
