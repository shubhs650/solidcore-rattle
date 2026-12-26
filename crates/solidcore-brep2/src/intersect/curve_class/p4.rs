// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::intersect::curve_class::p4::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p4::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p4::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p4::*;
use crate::methods::*;

use super::p1::{missing_defect, EVAL_1ST};
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::global_solver::SolverOperation;
use crate::geom::periodic_extent1d::PeriodicExtent1d;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{
    are_same, eff_zero, is_degenerate_vec3, scaled_zero2, scaled_zero_of_curve,
    xsect_tol_3d_from_zones, zone_tol_3d, SmallTopoType, ANG_TOL_DEG,
};
use crate::heal::face_props::LoopObject;
use crate::intersect::curve_class::p1::{
    get_connected_touches, remove_non_crossings, CrvDirOnFaceType, CurveClassification, TouchData,
};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::curve_class::p3::curve_is_degenerate;
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p1::{map_to_2d, map_to_2d_dir};
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::Surface;
use crate::topology::edge as topo_edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as topo_eu3;
use crate::topology::face::p2 as face_p2;
use crate::topology::loopuse;
use crate::topology::vertex as topo_vertex;
use crate::topology::vertexuse as topo_vertexuse;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexuseId};
use crate::error::intersect::IntersectFailure;
const OP_SQUEEZE: &str = "intersect::curve_class::p4::squeeze_out_smallest_interval";

// ---- sm_SqueezeOutSmallestInterval ----------------------------------------------------------

/// Removes the shortest interval of `cc` by squeezing it to zero length
/// (`sm_SqueezeOutSmallestInterval`): the first shortest interval loses the end
/// [`CurveClassification::find_best_squeeze_end`] picks (`ConnectIntervals(.., FALSE)`).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a classification without intervals (upstream reads
/// `m_pData[0]`); those of [`CurveClassification::connect_intervals`].
pub fn squeeze_out_smallest_interval<O: ClassObject + 'static>(
    cc: &mut CurveClassification<O>,
) -> Result<()> {
    // find the shortest classification interval
    let mut smallest = 0;
    for j in 1..cc.size() {
        let len1 = cc.at(smallest)?.interval.length();
        let len2 = cc.at(j)?.interval.length();
        if len2 < len1 {
            smallest = j;
        }
    }

    // pick end of interval to remove from classification
    if cc.size() == 0 {
        return Err(SolidError::invalid_input(
            OP_SQUEEZE,
            "classification without intervals",
        ));
    }
    let squeeze_pos = cc.find_best_squeeze_end(smallest)?;

    // remove smallest interval target endBoundary (SER)
    cc.connect_intervals(smallest, squeeze_pos, false)?;

    // all done
    Ok(())
}
