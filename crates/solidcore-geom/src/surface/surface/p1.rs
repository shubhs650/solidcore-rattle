// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p1` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::a_object::{CacheId, ObjectCacheType};
use crate::geom::assert_array::labels::FACE_TYPE;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{directional_derivs, vec_lin_comb_two_vectors};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{Branch, GlobalSolver, SolverOperation};
use crate::geom::local_solve1d::{EvalFunction, FunctionValue};
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::scaled_zero2;
use crate::geom::tol::tol3d;
use crate::geom::tol::ScaledZero;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ANG_TOL_RAD;
use crate::geom::tree::{AuxDataType, NodeClass, NodeData, Tree, TreeNode, TreeOwner};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use std::borrow::Cow;

#[cfg(feature = "test-support")]
use crate::math::EFF_ZERO_DEG;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};
const OP_CACHE: &str = "surface::surface::p1::validate_surface_cache";

/// `SmSurface::CacheMakeOrValidate` without building: `SM_ERR` for a cache type other
/// than [`ObjectCacheType::TrimSrf`] or [`ObjectCacheType::Surface`]; else the
/// existing cache `old`, except a trimmed surface cache whose face was modified while
/// its B-rep no longer allows editing (`old_face_was_modified &&
/// brep_editing_disabled`): that one must be deleted and rebuilt. `None` when a new
/// cache must be built ([`make_trim_srf_cache`] / [`make_surface_cache`]).
///
/// # Errors
///
/// `SM_ERR` ([`SolidError::Upstream`]) for another cache type.
pub fn validate_surface_cache(
    cache_type: ObjectCacheType,
    old: Option<CacheId>,
    old_face_was_modified: bool,
    brep_editing_disabled: bool,
) -> Result<Option<CacheId>> {
    match cache_type {
        ObjectCacheType::TrimSrf => {
            // low work - use OldCache when its given and current
            Ok(old.filter(|_| !(old_face_was_modified && brep_editing_disabled)))
        }
        // low work - use OldCache when its given
        ObjectCacheType::Surface => Ok(old),
        _ => Err(SolidError::surface(
            OP_CACHE,
            SurfaceFailure::UnsupportedCacheKind,
        )),
    }
}
