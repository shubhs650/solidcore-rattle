// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::ease` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub use ::solidcore_blend2::blend::fillet_executive::session::ease::*;
pub use ::solidcore_blend6::blend::fillet_executive::session::ease::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
 // the fork's NaN-safe tests

use super::{live_solver_ops, SessionObjects};
use crate::blend::blend_setback::{ease_surface_of, interval_in, uv_at, EaseRamp};
use crate::blend::fillet_geom::p1::{FilletGeomId, FilletVertexType, SurfaceHandle};
use crate::blend::fillet_section::section::{GnFaces, GnSectionFsg};
use crate::blend::fillet_solver::p1::{FilletSolverOps, FilletSurfaceGeneratorType};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, EaseGeometry, EaseInput, EaseStop};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::{approx_tol3d, zone_tol3d};
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, EdgeId, VertexId};

use super::FilletObject;

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::error::{SM_ERR, SM_ERR_NULL_POINTER};

    /// Each ease failure names what was missing or where the ease stopped, and keeps its
    /// status (#19825: typed causes, not phrases).
    #[test]
    fn ease_failures_name_what_failed_and_keep_their_status() {
        let missing = missing(EaseInput::CornerVertex);
        assert_eq!(
            missing.to_string(),
            "blend::fillet_executive::session::ease: invalid_input: an eased corner has no filleted vertex"
        );
        assert_eq!(missing.sm_status(), Some(SM_ERR_NULL_POINTER));
        let failed = stop(EaseStop::EasePastEdgeEnd);
        assert_eq!(
            failed.to_string(),
            "blend::fillet_executive::session::ease: outside_domain: the setback plus the ease \
             runs past the end of the filleted edge"
        );
        assert_eq!(failed.sm_status(), Some(SM_ERR));
        assert_eq!(failed.kind(), crate::error::ErrorKind::OutsideDomain);
        let cast = not_bspline(EaseGeometry::RailCurve);
        assert_eq!(cast.sm_status(), Some(SM_ERR_NULL_POINTER));
        assert_eq!(cast.kind(), crate::error::ErrorKind::Unsupported);
        let defect = null_defect(SOLVER_EDGES);
        assert!(defect.is_defect(), "{defect:?}");
        assert_eq!(defect.sm_status(), Some(SM_ERR_NULL_POINTER));
    }
}
