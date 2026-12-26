// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::intersect::curve_class::p4::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p4::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p4::*;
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
use crate::intersect::curve_class::p1::CrvDirOnFaceType;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p1::TouchData;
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

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInGeometry8Part4<O: ClassObject + 'static>: Sized {
    fn directional_pn<G: ClassGeometry<O>>(
        k: &Kernel,
        c: &TouchContext<'_, O, G>,
        uv: Point2,
        dir: Vec2,
    ) -> Result<[Vec3; 2]>;
}

impl<O: ClassObject + 'static> CurveClassificationInGeometry8Part4<O> for CurveClassification<O> {
    /// `pSurface->EvaluateDirectionalDerivs(uv, dir, 1, pn)` with the status ignored.
    fn directional_pn<G: ClassGeometry<O>>(
        k: &Kernel,
        c: &TouchContext<'_, O, G>,
        uv: Point2,
        dir: Vec2,
    ) -> Result<[Vec3; 2]> {
        let mut pn = [Vec3::UNDEF; 2];
        if let Some(d) = ignored(
            c.surface
                .evaluate_directional_derivs(k, uv, dir, 1, true, true),
        )? {
            for (o, v) in pn.iter_mut().zip(d) {
                *o = v;
            }
        }
        Ok(pn)
    }
}
