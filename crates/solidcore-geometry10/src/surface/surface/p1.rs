// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry9::surface::surface::p1::*;
use crate::methods::*;

use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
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
use crate::geom::tol::{
    is_zero_to_tol, scaled_zero2, tol3d, zone_tol_3d as kernel_zone_tol_3d, ScaledZero,
    SmallTopoType, ANG_TOL_RAD,
};
use crate::geom::tree::{AuxDataType, NodeClass, NodeData, Tree, TreeNode, TreeOwner};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_silhouette::SurfaceSilhouette;
use crate::intersect::surface_tracer::SurfaceTrace;
use crate::kernel::Kernel;
use std::borrow::Cow;

#[cfg(feature = "test-support")]
use crate::math::EFF_ZERO_DEG;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::certificate::{axis_foot, meridian_collapse, on_circle, Collapse, OnCircle};
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::plane::Plane;
use crate::surface::surface_cache::face_context::FaceQueries;
use crate::surface::surface_cache::p1::{
    SolveModes, SurfaceCache, SurfaceCacheOptions, SurfaceCacheState,
};
use crate::surface::trim_srf_cache::{CacheFace, TrimSrfCache};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};
use crate::topology::geometry_write::write_surface_at;

use super::p2::{
    check_geometry_nesting, cs_are_perpen_disjoint, evaluate_geometric, intersect_curve_and_split,
    original_surface, DropCurveFail, IsoCurveLengthIntegrand, LsiGlobalSolver, NestedGeometry,
    SurfaceEval, SurfaceEvaluate, STEP_SURFACE_TYPE, SURF_OF_EXTRUSION_TYPE,
    SURF_OF_REVOLUTION_TYPE,
};
use super::p7::{SpGlobalSolver, SsGlobalSolver};
use super::{Surface, SurfaceContinuities, SurfaceKind};

// ---- the SmSurface members of this unit ---------------------------------------------------

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry10Part5: Sized {
    fn offset_collapses(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
        tol: f64,
    ) -> Result<bool>;
}

impl SurfaceInGeometry10Part5 for Surface {
    /// Not upstream (`SmSurface::OffsetCollapses`, WR-464): whether the offset by
    /// `signed_offset_distance` shrinks a cone, cylinder, sphere or torus onto its spine
    /// (radius below `tol`), or a surface of revolution of one circular arc onto the arc's
    /// centre or past it (`revolution_offset_collapses`, WR-567), or a round of the ball's
    /// circle or of an exact class whose radius it moves to zero or past it (whatever its
    /// kind): the cases where [`Self::create_offset_surface`] gives no surface. `false` for
    /// every other surface.
    ///
    /// # Errors
    ///
    /// Those of the NURB conversion of the kind; for a round, those of reading which side
    /// its ball is on.
    fn offset_collapses(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
        tol: f64,
    ) -> Result<bool> {
        // a round of the ball's circle (#2487): its radius moved to zero or past it
        if let Some(crate::surface::procedural_blend::BlendRef::Procedural(p)) =
            self.procedural_blend()
        {
            if let Some(offset) = crate::surface::procedural_blend::offset::procedural_collapses(
                k,
                self,
                p,
                signed_offset_distance,
                tol,
            )? {
                return Ok(offset);
            }
        }
        // an exact round (#19077), as `create_offset_surface` builds it: its radius moved to
        // zero or past it, else its kind's offset (a chord offsets as its kind alone)
        if let Some(crate::surface::procedural_blend::BlendRef::Exact { round, .. }) =
            self.procedural_blend()
        {
            if round.class() != crate::surface::procedural_blend::exact::ExactClass::Chord
                && crate::surface::procedural_blend::offset::exact_collapses(
                    k,
                    self,
                    round,
                    signed_offset_distance,
                    tol,
                )?
            {
                return Ok(true);
            }
        }
        Ok(match self.kind_with_nurb(k)? {
            SurfaceKind::Cone(s) => s.offset_collapses(k, signed_offset_distance, tol),
            SurfaceKind::Sphere(s) => s.offset_collapses(signed_offset_distance, tol),
            SurfaceKind::Torus(s) => s.offset_collapses(signed_offset_distance, tol),
            // the fork's SmBallPatch::OffsetCollapses (f8e6709)
            SurfaceKind::BallPatch(s) => s.offset_collapses(k, signed_offset_distance, tol),
            SurfaceKind::SurfOfRevolution(s) => {
                self.revolution_offset_collapses(k, s, signed_offset_distance, tol)?
            }
            _ => false,
        })
    }
}
