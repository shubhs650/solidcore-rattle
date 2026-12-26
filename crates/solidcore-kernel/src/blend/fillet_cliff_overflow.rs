// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_cliff_overflow` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep4::blend::fillet_cliff_overflow::*;
pub use ::solidcore_brep5::blend::fillet_cliff_overflow::*;
pub use ::solidcore_brep6::blend::fillet_cliff_overflow::*;
pub use ::solidcore_brep7::blend::fillet_cliff_overflow::*;

use std::collections::BTreeSet;

use crate::blend::fillet_overflow::{PLANAR_NORMAL, PLANE_AXIS};
use crate::blend::ids::FilletErrorType;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::NoRoomReason;
use crate::error::blend::{BlendFailure, OverflowDrop, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::BrepFaceServices;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::{SurfaceKind, TsectCurveType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p3::{delete_face, with_kernel_callbacks, DeleteFaceOptions};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep::planar_section::face_planar_section_curves;
use crate::topology::brep_cache::CacheObject;
use crate::topology::topology_traverser::Marks;
use crate::topology::{edge, face, vertex, Brep, EdgeId, FaceId, VertexId};

#[cfg(test)]
pub mod tests {

    use super::*;

    const BRANCHES: Refusal = Refusal::no_room(
        NoRoomReason::CliffBoundaryBranches,
        "Fillet Error: a cliff overflow's fillet boundary branches on a face",
    );

    #[test]
    fn a_refusal_is_noted_and_a_typed_failure() {
        let mut note = None;
        let error = refuse::<()>(
            &mut note,
            NoRoomReason::CliffBoundaryBranches,
            BRANCHES.comment,
        )
        .unwrap_err();
        assert_eq!(note, Some(BRANCHES));
        assert_eq!(
            error,
            SolidError::blend(
                OP,
                BlendFailure::NoRoom(NoRoomReason::CliffBoundaryBranches)
            )
        );
        assert!(error.is_refusal(), "{error:?}");
        assert_eq!(error.upstream_status(), Some(crate::error::SM_ERR));
    }
}
