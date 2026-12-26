// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry9::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry10::surface::surface::p1::*;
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
pub trait SurfaceInBrep7: Sized {
    fn create_offset_surface(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
        approx_tol_3d: f64,
    ) -> Result<Option<Self>>;
}

impl SurfaceInBrep7 for Surface {
    /// The offset of this surface by `signed_offset_distance` (`CreateOffsetSurface`,
    /// virtual): a plane moves a copy along its normal, a surface of revolution offsets
    /// its generator within `approx_tol_3d`, a cone offsets its radii within
    /// `approx_tol_3d`, an offset surface offsets its base by the compound distance;
    /// the other kinds run the base body (also what `SmBSplineSurface`'s override
    /// calls), an `SmOffsetSurface` that owns a copy of this surface (default
    /// singularities). A fully collapsed cone offset succeeds with no surface
    /// (`Ok(None)`, upstream's `SM_OK` with a `NULL` output).
    ///
    /// # Errors
    ///
    /// Those of the overrides, of [`Surface::copy`] and of [`OffsetSurface::new`].
    fn create_offset_surface(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
        approx_tol_3d: f64,
    ) -> Result<Option<Self>> {
        // a blend by its definition (#2487): the round of the moved radius on the offset
        // supports, built from its definition S, never an offset of its net
        if let Some(blend) = self.procedural_blend() {
            use crate::surface::procedural_blend::offset::{
                exact_offset, procedural_offset, BlendOffset,
            };
            use crate::surface::procedural_blend::BlendRef;
            let made = match blend {
                BlendRef::Procedural(p) => {
                    procedural_offset(k, self, p, signed_offset_distance, approx_tol_3d)?
                }
                // a chamfer, the chord (between planes, #2486; round a circle, #17875): its
                // offset is the chamfer of other sizes on the offset faces, which no
                // definition is built for yet, so the plane, cone or annulus offsets as its
                // net does, exactly, and keeps no definition
                BlendRef::Exact { round, .. }
                    if round.class()
                        == crate::surface::procedural_blend::exact::ExactClass::Chord =>
                {
                    None
                }
                BlendRef::Exact { round, .. } => {
                    let mut kind_only = self.clone();
                    kind_only.set_exact_round(None);
                    let offset = kind_only.create_offset_surface(
                        k,
                        signed_offset_distance,
                        approx_tol_3d,
                    )?;
                    Some(exact_offset(
                        k,
                        self,
                        round,
                        offset,
                        signed_offset_distance,
                        approx_tol_3d,
                    )?)
                }
                // a blend corner's face (#2488): no offset is built from a corner's
                // definition, so the face offsets as its net does, keeping none; a drafted
                // face's net is its plane or cone, which offsets exactly as itself; a section
                // blend (#3140) and a foot blend (a weld bead's, #15129) offset as their nets do
                BlendRef::Corner { .. }
                | BlendRef::Draft { .. }
                | BlendRef::SectionBlend { .. }
                | BlendRef::FootBlend { .. } => None,
            };
            match made {
                Some(BlendOffset::Round(s)) => return Ok(Some(*s)),
                Some(BlendOffset::Collapsed) => return Ok(None),
                None => {}
            }
        }
        match self.kind_with_nurb(k)? {
            SurfaceKind::Plane(p) => Ok(Some(Self::from(
                p.create_offset_surface(k, signed_offset_distance)?,
            ))),
            // (WR-567): an offset that shrinks the generatrix arc onto its centre or past
            // it is no surface
            SurfaceKind::SurfOfRevolution(s)
                if self.revolution_offset_collapses(
                    k,
                    s,
                    signed_offset_distance,
                    approx_tol_3d,
                )? =>
            {
                Ok(None)
            }
            SurfaceKind::SurfOfRevolution(s) => Ok(Some(Self::from(s.create_offset_surface(
                k,
                signed_offset_distance,
                approx_tol_3d,
            )?))),
            SurfaceKind::Cone(s) => Ok(s
                .create_offset_surface(k, signed_offset_distance, approx_tol_3d)?
                .map(Self::from)),
            SurfaceKind::Sphere(s) => Ok(s
                .create_offset_surface(k, signed_offset_distance, approx_tol_3d)?
                .map(Self::from)),
            SurfaceKind::OffsetSurface(s) => {
                s.create_offset_surface(k, signed_offset_distance).map(Some)
            }
            SurfaceKind::Torus(s) => Ok(s
                .create_offset_surface(k, signed_offset_distance, approx_tol_3d)?
                .map(Self::from)),
            // the fork's SmBallPatch::CreateOffsetSurface (f8e6709): exact, the net scaled
            // about the sphere's centre
            SurfaceKind::BallPatch(s) => Ok(Some(Self::from(
                s.create_offset_surface(k, signed_offset_distance)?,
            ))),
            // (SmSurfOfExtrusion's override is commented out upstream)
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::SrfInVolume(_) => {
                base_create_offset_surface(k, self, signed_offset_distance).map(Some)
            }
        }
    }
}
