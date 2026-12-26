// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::intersect::curve_class::p4::*;

use super::p1::{missing_defect, EVAL_1ST};
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::global_solver::SolverOperation;
use crate::geom::periodic_extent1d::PeriodicExtent1d;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::are_same;
use crate::geom::tol::eff_zero;
use crate::geom::tol::is_degenerate_vec3;
use crate::geom::tol::scaled_zero2;
use crate::geom::tol::xsect_tol_3d_from_zones;
use crate::geom::tol::zone_tol_3d;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ANG_TOL_DEG;
use crate::intersect::curve_class::p1::CrvDirOnFaceType;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p1::TouchData;
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p5::DropPointOptions;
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

// ---- part 2 callees -------------------------------------------------------------------

/// `SmCurveClassification::ReSet(...)` with the constructor's arguments (`lOptDataSize`
/// and `pOptBorrowedData` are not modelled, see part 1).
fn reset<O: ClassObject + 'static>(
    k: &Kernel,
    cc: &mut CurveClassification<O>,
    init: &ClassificationInit<O>,
) -> Result<()> {
    let options = ResetOptions {
        curve: init.curve,
        interval: Some(init.interval),
        uv_curve: init.uv_curve,
        zone_tol_3d: init.src_zone_tol_3d,
        is_curve_owned: init.is_curve_owned,
        is_curve_current: init.is_curve_current,
        surface1: init.surface1,
        surface2: init.surface2,
        uv_curve2: init.uv_curve2,
        ti: init.ti,
    };
    cc.reset(k, &options)
}

impl<O: ClassObject + 'static> CurveClassification<O> {
    // ---- constructor ------------------------------------------------------------------

    /// A classification of `init.curve` over `init.interval` (the full
    /// `SmCurveClassification` constructor): the members as [`CurveClassification::new`],
    /// then `ReSet` with the arguments (its status is not checked, as upstream).
    ///
    /// # Errors
    ///
    /// None in practice: `ReSet`'s status is ignored and only [`SolidError::Unported`]
    /// would propagate.
    pub fn with_curve(k: &Kernel, init: &ClassificationInit<O>) -> Result<Self> {
        let mut cc = Self::new(k);

        // pass the call along
        ignore_status(reset(k, &mut cc, init))?;
        Ok(cc)
    }

    // ---- GetLoopCrossings -------------------------------------------------------------

    /// The point classification `m_pPtClassify` of `touch` refers to.
    pub fn touch_point_class(&self, touch: &TouchData<O>) -> Result<&PointClassification<O>> {
        match usize::try_from(touch.pt_classify_index).ok() {
            Some(0) => Ok(&self.at(0)?.start),
            Some(i) => Ok(&self.at(i - 1)?.end),
            None => Err(SolidError::invalid_input(
                OP_CROSS,
                "touch index past the intervals",
            )),
        }
    }
}
