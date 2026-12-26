// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::api_queries` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::api_queries::*;
pub(crate) use ::solidcore_geometry8::query::api_queries::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, segment_point_distance, CircleCircle,
};
use crate::geom::geom_utility::p2::segment_segment_intersect;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{BrepStore, FaceKey, ObjectRef, Shape, ShapeMember};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{brep_zone_tol_3d, context_xsect_tol_3d, SmallTopoType};
use crate::heal::gap::GapFunction;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::MODEL_TOL;
use crate::query::brep as qbrep;
use crate::query::brep::LazyBrep;
use crate::query::normal::{certify as certify_normal, Sense, UnitVector};
use crate::surface::surface::p1::zone_tol_3d;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p3::{evaluate_binormal, evaluate_binormal_in, BinormalOptions};
use crate::topology::{
    edge, edgeuse::p1 as eu, face::p2 as face, Brep, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId,
    VertexId,
};

/// A forced failure of one step of [`faces_closest_distances_within`], for its own tests: the
/// status paths are not reachable from any geometry the tests can build, so a test asks for the
/// step to fail and checks what the pass answers. Compiled only for tests, so the pass itself
/// carries nothing of it in a release build.
#[cfg(feature = "test-support")]
pub mod forced {

    use super::{Result, SolidError};
    use std::cell::RefCell;

    thread_local! {
        /// Fail the shape of the face at this index in the pass's `faces`.
        pub static SHAPE: RefCell<Option<(usize, SolidError)>> = const { RefCell::new(None) };
        /// Fail the solve of this (face index, point index) pair.
        pub static SOLVE: RefCell<Option<(usize, usize, SolidError)>> = const { RefCell::new(None) };
    }

    /// `r`, or the forced failure of face `face`'s shape.
    pub fn on_shape<T>(face: usize, r: Result<T>) -> Result<T> {
        match SHAPE.with(|c| {
            c.borrow()
                .as_ref()
                .filter(|(f, _)| *f == face)
                .map(|(_, e)| e.clone())
        }) {
            Some(e) => Err(e),
            None => r,
        }
    }

    /// `r`, or the forced failure of pair (`face`, `point`)'s solve.
    pub fn on_solve<T>(face: usize, point: usize, r: Result<T>) -> Result<T> {
        match SOLVE.with(|c| {
            c.borrow()
                .as_ref()
                .filter(|(f, p, _)| *f == face && *p == point)
                .map(|(_, _, e)| e.clone())
        }) {
            Some(e) => Err(e),
            None => r,
        }
    }
}
