// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::topology_solver::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::{
    GlobalSolve, OperationCategory, SolutionRequested, SolverOperation,
};
use crate::geom::object::{Shape, ShapeMember};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::solution_array::{Solution, SolutionArray, SolutionType, SortKey};
use crate::geom::tol::{are_same, zone_tol3d};
use crate::geom::tree::{AuxDataType, Tree, TreeOwner};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec2};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::query::face::p2 as qf2;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::surface::trim_srf_cache::POINT_CLASS_UNKNOWN;

#[cfg(feature = "test-support")]
pub mod tests {

    use super::*;
    use crate::math::BIG_DOUBLE;

    // ---- #26758: a straight query's segment cull -----------------------------------------

    thread_local! {
        /// Test only: switches the segment cull off, so a test compares the solves with
        /// it against the solves without it (the box cull alone, as before #26758).
        pub static SEGMENT_CULL_OFF: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    }

    thread_local! {
        /// Test only: how many object tolerances the segment cull looked up
        /// ([`TopologySolver::object_tolerance`]), so a test can show a B-rep cache's
        /// objects need none.
        pub static TOLERANCE_LOOKUPS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    }
}
