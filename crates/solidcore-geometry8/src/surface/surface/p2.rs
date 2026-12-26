// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry3::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p2::*;
use crate::methods::*;

use std::borrow::Cow;
use std::sync::{Arc, Mutex, PoisonError};

use super::p1::ignored_surface_result;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurvePropertyType};
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::topology::DropStop;
use crate::error::{ignore_status, native_failure, EntityRef, Failure, Result, SolidError, SM_ERR};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::assert_array::labels::DERIV_SURF_DEFINITION_TYPE;
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::attribute::AttributeStore;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, IdentitySlot};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, plane_drop_point, vec_lin_comb_two_vectors,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    Branch, GlobalSolve, GlobalSolver, PreferredSolution, SolutionPairType, SolutionRequested,
    SolverOperation,
};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::polynomial::solve_quadratic;
use crate::geom::solution_array::{OperandObject, Solution, SolutionArray, SolutionObject};
use crate::geom::tol::{are_same, eff_zero_param, scaled_zero2, tol3d};
use crate::geom::tree::{AuxDataType, Tree, TreeNode, TreeOwner};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::intersect::curve_class::{CurveClassification, ResetOptions};
use crate::intersect::point_class::{ClassGeometry, ClassObject, PointClassType};
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, LocationType, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{
    EvaluateFlags, OrientType, SkinnedSurfaceOptions, TrimOptions,
};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::surface::ball_patch::{BallPatch, BALL_PATCH_TYPE};
use crate::surface::cone::Cone;
use crate::surface::curve_bounded_surface::CurveBoundedSurface;
use crate::surface::offset_definition::OffsetDefinition;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::p2::PlaneIntersectWarning;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::procedural_blend::exact::ExactRound;
use crate::surface::procedural_blend::{
    BlendRef, KeptDefinition, ProceduralBlend, PROCEDURAL_BLEND_TYPE,
};
use crate::surface::procedural_sweep::{DefinitionRef, ProceduralSweep, SweepRef};
use crate::surface::sphere::Sphere;
use crate::surface::srf_in_volume::SrfInVolume;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::{StepSurface, SurfaceIntersectContext, SurfaceSolveContext};
use crate::surface::surface::p3::SingularitiesMemo;
use crate::surface::surface::p6::ContinuityMemo;
use crate::surface::surface::p8::BoundaryMemo;
use crate::surface::surface::p8::FaceSolveCache;
use crate::surface::surface_cache::p1::{BaseTreeMemo, PolarMemo, SolveModes, SurfaceCache};
use crate::surface::torus::Torus;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::database_io::DatabaseReader;
use crate::topology::FaceId;

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry8Part5: Sized {
    fn kind_with_nurb(&self, k: &Kernel) -> Result<&SurfaceKind>;
    fn extrusion_base_with_nurb(&self, k: &Kernel) -> Result<Cow<'_, BSplineSurface>>;
    fn copy(&self, k: &Kernel) -> Result<Self>;
    fn copy_of_kind(&self, k: &Kernel) -> Result<Self>;
    fn make_revolution_nurb_for_copy(&self, k: &Kernel) -> Result<()>;
    fn evaluate_itself(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_ignoring_status(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Option<Vec<Vec<Vec3>>>>;
    fn plane_first_partials(&self, k: &Kernel, uv: Point2) -> Result<Option<[Vec3; 3]>>;
    fn evaluate_upper_into_itself(
        &self,
        k: &Kernel,
        uv: Point2,
        order: usize,
        flags: EvaluateFlags,
        out: &mut [[Vec3; 4]; 4],
    ) -> Result<bool>;
    fn first_partials_fast(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Option<[Vec3; 3]>>;
    fn second_partials_fast_into(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
        non_zero_tangents: bool,
        out: &mut [[Vec3; 3]; 3],
    ) -> Result<bool>;
    fn evaluate_point_itself(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    fn degree_with_nurb(&self, k: &Kernel, param: SurfParamType) -> Result<usize>;
    fn revolution_base_with_nurb(&self, k: &Kernel) -> Result<Option<&BSplineSurface>>;
    fn revolution_natural_uv_domain_without_keeping(
        &self,
        k: &Kernel,
    ) -> Result<Option<Extent2d>>;
    #[must_use]
    fn number_control_points(&self, k: &Kernel, param: SurfParamType) -> usize;
    fn knots(
        &self,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)>;
    fn knots_with_nurb_itself(
        &self,
        k: &Kernel,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)>;
    fn drop_point_fast<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        operation: SolverOperation,
        test_point: Point3,
        in_pointing_vector: Option<Vec3>,
        distance_tolerance: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<SolutionArray<O>>;
    fn kept_map_domain(&self, k: &Kernel) -> Result<Option<Extent2d>>;
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()>;
    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
    fn transform_kind_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
    fn split_at(
        &self,
        k: &Kernel,
        param: f64,
        surf_param: SurfParamType,
    ) -> Result<(Self, Self)>;
    fn split_kind_at(
        &self,
        k: &Kernel,
        param: f64,
        surf_param: SurfParamType,
    ) -> Result<(Self, Self)>;
}

impl SurfaceInGeometry8Part5 for Surface {
    /// The concrete kind with its NURB (`GetOrCreateGwNurbPointer` from a `const`
    /// method): this surface's kind when it is not analytic or has its NURB, else the
    /// kind with the NURB its virtual `MakeNurb` makes (status ignored, as upstream: a
    /// NURB that cannot be made stays missing), made once on an exact copy and kept on
    /// this surface (`MadeKindSlot`; a plane's and an extrusion's NURB in their own
    /// NURB slot), so that [`Surface::kind`] answers it from then on, as upstream keeps
    /// it on the object.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from `MakeNurb`.
    fn kind_with_nurb(&self, k: &Kernel) -> Result<&SurfaceKind> {
        if let Some(made) = self.made_kind.get() {
            return Ok(made);
        }
        let missing = match &self.kind {
            SurfaceKind::Cone(s) => s.rev().base().gw_nurb().is_none(),
            SurfaceKind::Sphere(s) => s.base().base().gw_nurb().is_none(),
            SurfaceKind::Torus(s) => s.base().base().gw_nurb().is_none(),
            SurfaceKind::SurfOfRevolution(s) => s.base().gw_nurb().is_none(),
            SurfaceKind::SurfOfExtrusion(s) => {
                // made once and kept in the extrusion's own NURB slot
                // (`SurfOfExtrusion::base_with_nurb`; status ignored, as upstream)
                if s.base().gw_nurb().is_none() {
                    match s.base_with_nurb(k) {
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        _ => {}
                    }
                }
                false
            }
            _ => false,
        };
        if !missing {
            return Ok(&self.kind);
        }
        let mut kind = clone_kind_exact(&self.kind);
        match &mut kind {
            SurfaceKind::Cone(s) => ignore_status(s.make_nurb(k))?,
            SurfaceKind::Sphere(s) => ignore_status(s.make_nurb(k))?,
            SurfaceKind::Torus(s) => ignore_status(s.make_nurb(k))?,
            SurfaceKind::SurfOfRevolution(s) => ignore_status(s.make_nurb(k))?,
            _ => {}
        }
        Ok(self.made_kind.fill(kind))
    }

    /// [`SurfOfExtrusion::base_with_nurb`] of this surface (a surface of extrusion),
    /// which makes a missing NURB once and keeps it on the extrusion.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when this surface is not a surface of extrusion; those of
    /// [`SurfOfExtrusion::base_with_nurb`].
    fn extrusion_base_with_nurb(&self, k: &Kernel) -> Result<Cow<'_, BSplineSurface>> {
        let SurfaceKind::SurfOfExtrusion(s) = &self.kind else {
            return Err(SolidError::surface(
                OP_KIND_WITH_NURB,
                SurfaceFailure::Defect {
                    why: "the surface is not a surface of extrusion, though every caller calls \
                          this in its surface-of-extrusion arm",
                },
            ));
        };
        s.base_with_nurb(k)
    }

    /// An exact copy (`Copy`); the owner is not copied. The kernel is the context an
    /// offset surface's copy is constructed in.
    ///
    /// # Errors
    ///
    /// Those of [`OffsetSurface::copy`]; an owned geometry chain deeper than
    /// [`MAX_GEOMETRY_NESTING`]; none
    /// for the other ported kinds (the base default is `SM_ERR`).
    fn copy(&self, k: &Kernel) -> Result<Self> {
        self.copy_of_kind(k).map(|c| self.carry_definition(c))
    }

    /// [`Surface::copy`] of the kind alone.
    fn copy_of_kind(&self, k: &Kernel) -> Result<Self> {
        self.check_evaluation_copy_depth(0)?;
        self.make_revolution_nurb_for_copy(k)?;
        match self.kind() {
            SurfaceKind::BSpline(s) => Ok(Self::from(s.copy())),
            SurfaceKind::ProceduralBlend(s) => Ok(Self::from(s.copy(k))),
            SurfaceKind::BallPatch(s) => Ok(Self::from(s.copy())),
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) => base_copy(),
            SurfaceKind::SrfInVolume(s) => Ok(Self::from(s.copy(k)?)),
            SurfaceKind::Plane(s) => Ok(Self::from(s.copy())),
            SurfaceKind::Cone(s) => Ok(Self::from(s.as_ref().clone())),
            SurfaceKind::Sphere(s) => Ok(Self::from(s.copy())),
            SurfaceKind::Torus(s) => Ok(Self::from(s.copy())),
            SurfaceKind::SurfOfRevolution(s) => Ok(Self::from(s.copy())),
            SurfaceKind::SurfOfExtrusion(s) => Ok(Self::from(s.copy()?)),
            SurfaceKind::OffsetSurface(s) => Ok(Self::from(s.copy(k)?)),
        }
    }

    /// The start of a cone's, sphere's, torus's or surface of revolution's copy
    /// constructor: `SmBSplineSurface(const SmBSplineSurface&)` reads the source's NURB
    /// through `GetOrCreateGwNurbPointer`, which makes a missing one on the source
    /// (status ignored) and keeps it there ([`Surface::kind_with_nurb`]). A plane and an
    /// extrusion do this in their own `copy`.
    fn make_revolution_nurb_for_copy(&self, k: &Kernel) -> Result<()> {
        if matches!(
            self.kind(),
            SurfaceKind::Cone(_)
                | SurfaceKind::Sphere(_)
                | SurfaceKind::Torus(_)
                | SurfaceKind::SurfOfRevolution(_)
        ) {
            self.kind_with_nurb(k)?;
        }
        Ok(())
    }

    /// The point and partial derivatives at `uv` (`Evaluate`): `D[i][j]` is the
    /// derivative `i` times in `u` and `j` times in `v`.
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`).
    fn evaluate_itself(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.check_evaluation_copy_depth(0)?;
        match self.kind_with_nurb(k)? {
            SurfaceKind::BSpline(s) => s.evaluate(uv, highest_u_deriv, highest_v_deriv, flags),
            SurfaceKind::BallPatch(s) => {
                s.net()
                    .evaluate(uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::ProceduralBlend(s) => {
                s.evaluate(k, uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::CurveBounded(s) => {
                s.evaluate(k, uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::Step(s) => s.evaluate(k, uv, highest_u_deriv, highest_v_deriv, flags),
            SurfaceKind::SrfInVolume(s) => {
                s.evaluate(k, uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::Plane(s) => {
                s.evaluate(uv, highest_u_deriv, highest_v_deriv, flags.only_upper_half)
            }
            // Preserve the cone's analytic position correction and inherited NURB derivatives.
            SurfaceKind::Cone(s) => s.evaluate_rows(k, uv, highest_u_deriv, highest_v_deriv, flags),
            SurfaceKind::SurfOfRevolution(s) => {
                s.base()
                    .evaluate(uv, highest_u_deriv, highest_v_deriv, flags)
            }
            // (not overridden: the SmBSplineSurface evaluation)
            SurfaceKind::SurfOfExtrusion(_) => self.extrusion_base_with_nurb(k)?.evaluate(
                uv,
                highest_u_deriv,
                highest_v_deriv,
                flags,
            ),
            // (not overridden: the SmBSplineSurface evaluation)
            SurfaceKind::Sphere(s) => {
                s.base()
                    .base()
                    .evaluate(uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::Torus(s) => {
                s.base()
                    .base()
                    .evaluate(uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::OffsetSurface(s) => {
                s.evaluate(k, uv, highest_u_deriv, highest_v_deriv, flags)
            }
        }
    }

    /// [`Surface::evaluate`] for a caller that ignores its status: the derivative array
    /// the evaluation leaves, `None` when it fails before writing it (the caller's
    /// array is unchanged).
    ///
    /// - The `SmBSplineSurface` evaluation (B-splines and surfaces of revolution) keeps
    ///   what it wrote when its zero-tangent repair fails.
    /// - A curve bounded surface passes the caller's array on to its basis surface's
    ///   `Evaluate`, and a STEP surface to its base's `EvaluateSTEP`
    ///   ([`Surface::evaluate_step_ignoring_status`]).
    /// - A surface in a volume fails before writing: `None`.
    /// - A plane never fails upstream; the port's errors are its guards where upstream
    ///   writes outside the array, and are returned.
    /// - An offset surface's failure is `None`. Upstream fails before writing except
    ///   for a zero distance (the base's partial array) and a pole's extrapolated
    ///   tangent (the entries before it); there the port keeps the previous values.
    ///   [`Surface::is_periodic`] reaches an offset only through a wrapper, since an
    ///   offset's flags are copied from an offset base.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::evaluate_ignoring_status`]; `InvalidInput` for a STEP
    /// surface without base surface; a plane's guards; [`SolidError::Unported`].
    fn evaluate_ignoring_status(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Option<Vec<Vec<Vec3>>>> {
        match self.kind_with_nurb(k)? {
            SurfaceKind::BSpline(s) => {
                s.evaluate_ignoring_status(uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::BallPatch(s) => {
                s.net()
                    .evaluate_ignoring_status(uv, highest_u_deriv, highest_v_deriv, flags)
            }
            // SmProceduralBlend::Evaluate writes its array only once it succeeds
            SurfaceKind::ProceduralBlend(s) => {
                // (the net where it answers the scope, as `ProceduralBlend::evaluate` takes it:
                // a scope asking for a tolerance below the net's bound is answered by S)
                if s.net_answers(k) {
                    s.net()
                        .evaluate_ignoring_status(uv, highest_u_deriv, highest_v_deriv, flags)
                } else if flags.only_upper_half && highest_u_deriv != highest_v_deriv {
                    Ok(None)
                } else {
                    s.evaluate(k, uv, highest_u_deriv, highest_v_deriv, flags)
                        .map(Some)
                }
            }
            // (not overridden: the SmBSplineSurface evaluation, on the m_pNurb upstream's
            // analytic surfaces always hold)
            SurfaceKind::SurfOfRevolution(_) | SurfaceKind::Sphere(_) | SurfaceKind::Torus(_) => {
                self.analytic_base_with_nurb(k)?.evaluate_ignoring_status(
                    uv,
                    highest_u_deriv,
                    highest_v_deriv,
                    flags,
                )
            }
            SurfaceKind::SurfOfExtrusion(_) => self
                .extrusion_base_with_nurb(k)?
                .evaluate_ignoring_status(uv, highest_u_deriv, highest_v_deriv, flags),
            // pass the call along
            SurfaceKind::CurveBounded(s) => {
                s.basis()
                    .evaluate_ignoring_status(k, uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::Step(s) => {
                s.evaluate_ignoring_status(k, uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::SrfInVolume(s) => {
                crate::error::ignored(s.evaluate(k, uv, highest_u_deriv, highest_v_deriv, flags))
            }
            SurfaceKind::Plane(_) => self
                .evaluate(k, uv, highest_u_deriv, highest_v_deriv, flags)
                .map(Some),
            SurfaceKind::OffsetSurface(s) => {
                crate::error::ignored(s.evaluate(k, uv, highest_u_deriv, highest_v_deriv, flags))
            }
            // SmCone::Evaluate: its only failure is the inherited NURB evaluation, which
            // leaves what that evaluation wrote (no STEP position correction follows)
            SurfaceKind::Cone(c) => {
                match ignored_surface_result(self.evaluate(
                    k,
                    uv,
                    highest_u_deriv,
                    highest_v_deriv,
                    flags,
                ))? {
                    Some(d) => Ok(Some(d)),
                    None => c.rev().base().evaluate_ignoring_status(
                        uv,
                        highest_u_deriv,
                        highest_v_deriv,
                        flags,
                    ),
                }
            }
        }
    }

    /// Not upstream: the point, `S_u` and `S_v` [`Surface::evaluate`] gives at `uv` with
    /// derivatives to `(1, 1)`, without its arrays, for a plane; `None` for every other kind
    /// (the caller evaluates). A plane's derivatives read neither the sides nor the
    /// zero-tangent flag.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::evaluate`] on a plane.
    fn plane_first_partials(&self, k: &Kernel, uv: Point2) -> Result<Option<[Vec3; 3]>> {
        if !matches!(self.kind(), SurfaceKind::Plane(_)) {
            return Ok(None);
        }
        self.check_evaluation_copy_depth(0)?;
        Ok(match self.kind_with_nurb(k)? {
            SurfaceKind::Plane(s) => Some(s.first_partials(uv)),
            _ => None,
        })
    }

    /// Zero-allocation upper-triangular evaluation (`D[i][j]` for `i + j <= order`,
    /// `order <= 3`, `flags.only_upper_half == true`), returning `Ok(true)` when filled
    /// directly on the stack and `Ok(false)` when the caller should fall back to
    /// [`Surface::evaluate`].
    fn evaluate_upper_into_itself(
        &self,
        k: &Kernel,
        uv: Point2,
        order: usize,
        flags: EvaluateFlags,
        out: &mut [[Vec3; 4]; 4],
    ) -> Result<bool> {
        if !flags.only_upper_half || order > 3 {
            return Ok(false);
        }
        self.check_evaluation_copy_depth(0)?;
        match self.kind_with_nurb(k)? {
            SurfaceKind::Plane(s) => {
                *out = [[Vec3::ZERO; 4]; 4];
                let [p, du, dv] = s.first_partials(uv);
                out[0][0] = p;
                if order >= 1 {
                    out[1][0] = du;
                    out[0][1] = dv;
                }
                Ok(true)
            }
            SurfaceKind::Cone(s) => {
                s.evaluate_upper_into(k, uv, order, flags, out)?;
                Ok(true)
            }
            SurfaceKind::BSpline(s) => {
                s.evaluate_upper_into(uv, order, flags, out)?;
                Ok(true)
            }
            SurfaceKind::BallPatch(s) => {
                s.net().evaluate_upper_into(uv, order, flags, out)?;
                Ok(true)
            }
            SurfaceKind::SurfOfRevolution(s) => {
                s.base().evaluate_upper_into(uv, order, flags, out)?;
                Ok(true)
            }
            SurfaceKind::SurfOfExtrusion(_) => {
                self.extrusion_base_with_nurb(k)?
                    .evaluate_upper_into(uv, order, flags, out)?;
                Ok(true)
            }
            SurfaceKind::Sphere(s) => {
                s.base().base().evaluate_upper_into(uv, order, flags, out)?;
                Ok(true)
            }
            SurfaceKind::Torus(s) => {
                s.base().base().evaluate_upper_into(uv, order, flags, out)?;
                Ok(true)
            }
            SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::SrfInVolume(_)
            | SurfaceKind::OffsetSurface(_) => Ok(false),
        }
    }

    /// Stack-allocated fast path for [`Surface::evaluate`] at order `(1, 1)`
    /// (`only_upper_half = true`, `non_zero_tangents = true`): returns `[P, S_u, S_v]`
    /// without heap allocation for planes, B-splines, analytic forms backed by NURBs,
    /// curve-bounded wrappers, and procedural blends answered by their net.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::evaluate`].
    fn first_partials_fast(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Option<[Vec3; 3]>> {
        self.check_evaluation_copy_depth(0)?;
        let mut out = [Vec3::ZERO; 3];
        match self.kind_with_nurb(k)? {
            SurfaceKind::Plane(s) => Ok(Some(s.first_partials(uv))),
            SurfaceKind::BSpline(s) => {
                s.evaluate_1st_into(uv, u_side, v_side, true, &mut out)?;
                Ok(Some(out))
            }
            SurfaceKind::BallPatch(s) => {
                s.net()
                    .evaluate_1st_into(uv, u_side, v_side, true, &mut out)?;
                Ok(Some(out))
            }
            SurfaceKind::ProceduralBlend(s) => {
                let Some(net) = s.net_if_answers(k) else {
                    return Ok(None);
                };
                net.evaluate_1st_into(uv, u_side, v_side, true, &mut out)?;
                Ok(Some(out))
            }
            SurfaceKind::SurfOfRevolution(s) => {
                s.base()
                    .evaluate_1st_into(uv, u_side, v_side, true, &mut out)?;
                Ok(Some(out))
            }
            SurfaceKind::SurfOfExtrusion(_) => {
                self.extrusion_base_with_nurb(k)?
                    .evaluate_1st_into(uv, u_side, v_side, true, &mut out)?;
                Ok(Some(out))
            }
            SurfaceKind::Sphere(s) => {
                s.base()
                    .base()
                    .evaluate_1st_into(uv, u_side, v_side, true, &mut out)?;
                Ok(Some(out))
            }
            SurfaceKind::Torus(s) => {
                s.base()
                    .base()
                    .evaluate_1st_into(uv, u_side, v_side, true, &mut out)?;
                Ok(Some(out))
            }
            SurfaceKind::CurveBounded(s) => s.basis().first_partials_fast(k, uv, u_side, v_side),
            SurfaceKind::Cone(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::SrfInVolume(_)
            | SurfaceKind::OffsetSurface(_) => Ok(None),
        }
    }

    /// Stack-allocated fast path for [`Surface::evaluate`] at order `(2, 2)`
    /// (`only_upper_half = true`): writes the upper half into `out` and returns
    /// `Ok(true)` without heap allocation for planes, B-splines, analytic forms backed
    /// by NURBs, curve-bounded wrappers, and procedural blends answered by their net.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::evaluate`].
    fn second_partials_fast_into(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
        non_zero_tangents: bool,
        out: &mut [[Vec3; 3]; 3],
    ) -> Result<bool> {
        self.check_evaluation_copy_depth(0)?;
        match self.kind_with_nurb(k)? {
            SurfaceKind::Plane(s) => {
                let [p, du, dv] = s.first_partials(uv);
                *out = [
                    [p, dv, Vec3::ZERO],
                    [du, Vec3::ZERO, Vec3::ZERO],
                    [Vec3::ZERO; 3],
                ];
                Ok(true)
            }
            SurfaceKind::BSpline(s) => {
                s.evaluate_2nd_into(uv, u_side, v_side, non_zero_tangents, out)?;
                Ok(true)
            }
            SurfaceKind::BallPatch(s) => {
                s.net()
                    .evaluate_2nd_into(uv, u_side, v_side, non_zero_tangents, out)?;
                Ok(true)
            }
            SurfaceKind::ProceduralBlend(s) => {
                let Some(net) = s.net_if_answers(k) else {
                    return Ok(false);
                };
                net.evaluate_2nd_into(uv, u_side, v_side, non_zero_tangents, out)?;
                Ok(true)
            }
            SurfaceKind::SurfOfRevolution(s) => {
                s.base()
                    .evaluate_2nd_into(uv, u_side, v_side, non_zero_tangents, out)?;
                Ok(true)
            }
            SurfaceKind::SurfOfExtrusion(_) => {
                self.extrusion_base_with_nurb(k)?.evaluate_2nd_into(
                    uv,
                    u_side,
                    v_side,
                    non_zero_tangents,
                    out,
                )?;
                Ok(true)
            }
            SurfaceKind::Sphere(s) => {
                s.base()
                    .base()
                    .evaluate_2nd_into(uv, u_side, v_side, non_zero_tangents, out)?;
                Ok(true)
            }
            SurfaceKind::Torus(s) => {
                s.base()
                    .base()
                    .evaluate_2nd_into(uv, u_side, v_side, non_zero_tangents, out)?;
                Ok(true)
            }
            SurfaceKind::CurveBounded(s) => {
                s.basis()
                    .second_partials_fast_into(k, uv, u_side, v_side, non_zero_tangents, out)
            }
            SurfaceKind::Cone(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::SrfInVolume(_)
            | SurfaceKind::OffsetSurface(_) => Ok(false),
        }
    }

    /// The point at `uv` (`EvaluatePoint`).
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`).
    fn evaluate_point_itself(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        self.check_evaluation_copy_depth(0)?;
        match self.kind_with_nurb(k)? {
            SurfaceKind::BSpline(s) => s.evaluate_point(uv),
            SurfaceKind::ProceduralBlend(s) => s.evaluate_point(k, uv),
            SurfaceKind::BallPatch(s) => s.net().evaluate_point(uv),
            SurfaceKind::CurveBounded(s) => s.evaluate_point(k, uv),
            SurfaceKind::Step(s) => s.evaluate_point(k, uv),
            SurfaceKind::SrfInVolume(s) => s.evaluate_point(k, uv),
            SurfaceKind::Plane(s) => Ok(s.evaluate_point(uv)),
            SurfaceKind::Cone(s) => s.evaluate_point(k, uv),
            // (the inherited SmBSplineSurface evaluation, on the m_pNurb upstream's analytic
            // surfaces always hold)
            SurfaceKind::SurfOfRevolution(_) | SurfaceKind::Sphere(_) | SurfaceKind::Torus(_) => {
                self.analytic_base_with_nurb(k)?.evaluate_point(uv)
            }
            SurfaceKind::SurfOfExtrusion(_) => self.extrusion_base_with_nurb(k)?.evaluate_point(uv),
            SurfaceKind::OffsetSurface(s) => s.evaluate_point(k, uv),
        }
    }

    /// [`Surface::degree`] as upstream's `GetDegree`, which makes a missing NURB
    /// (`GetOrCreateGwNurbPointer`): a surface of extrusion (the recogniser's lazy
    /// generator), cone, sphere, torus or surface of revolution without one makes it and
    /// keeps it ([`Surface::kind_with_nurb`]), where [`Surface::degree`] would answer
    /// `0`. A failed make leaves no NURB, so `0`, as upstream.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the make.
    fn degree_with_nurb(&self, k: &Kernel, param: SurfParamType) -> Result<usize> {
        match self.kind() {
            SurfaceKind::SurfOfExtrusion(s) if s.base().gw_nurb().is_none() => {
                Ok(ignored_surface_result(s.base_with_nurb(k))?
                    .map_or(0, |base| base.degree(param)))
            }
            _ => {
                if self.revolution_nurb_missing() {
                    self.kind_with_nurb(k)?;
                }
                Ok(self.degree(param))
            }
        }
    }

    /// The B-spline part of a cone, sphere, torus or surface of revolution with its NURB
    /// (`GetOrCreateGwNurbPointer`): a missing one is made and kept on this surface
    /// ([`Surface::kind_with_nurb`]; status ignored, so a failed make leaves the part
    /// without NURB). `None` for the other kinds.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from `MakeNurb`.
    fn revolution_base_with_nurb(&self, k: &Kernel) -> Result<Option<&BSplineSurface>> {
        if self.revolution_nurb_missing() {
            self.kind_with_nurb(k)?;
        }
        Ok(match self.kind() {
            SurfaceKind::Cone(s) => Some(s.rev().base()),
            SurfaceKind::Sphere(s) => Some(s.base().base()),
            SurfaceKind::Torus(s) => Some(s.base().base()),
            SurfaceKind::SurfOfRevolution(s) => Some(s.base()),
            _ => None,
        })
    }

    /// The natural domain of a cone, sphere, torus or surface of revolution without NURB,
    /// read from the NURB `MakeNurb` gives an exact copy (status ignored: a failed make
    /// reads the NURB-less part), which this surface does not keep; `None` for a surface
    /// that has its NURB or is of another kind. For the port's own bookkeeping, where
    /// upstream makes no NURB ([`Surface::stand_in_key_domain`]).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from `MakeNurb`.
    fn revolution_natural_uv_domain_without_keeping(
        &self,
        k: &Kernel,
    ) -> Result<Option<Extent2d>> {
        if !self.revolution_nurb_missing() {
            return Ok(None);
        }
        let mut kind = clone_kind_exact(self.kind());
        Ok(match &mut kind {
            SurfaceKind::Cone(s) => {
                ignore_status(s.make_nurb(k))?;
                Some(s.rev().base().natural_uv_domain())
            }
            SurfaceKind::Sphere(s) => {
                ignore_status(s.make_nurb(k))?;
                Some(s.base().base().natural_uv_domain())
            }
            SurfaceKind::Torus(s) => {
                ignore_status(s.make_nurb(k))?;
                Some(s.base().base().natural_uv_domain())
            }
            SurfaceKind::SurfOfRevolution(s) => {
                ignore_status(s.make_nurb(k))?;
                Some(s.base().natural_uv_domain())
            }
            _ => None,
        })
    }

    /// The number of control points in `param`'s direction
    /// (`GetNumberControlPoints`).
    #[must_use]
    fn number_control_points(&self, k: &Kernel, param: SurfParamType) -> usize {
        match self.kind() {
            SurfaceKind::BSpline(s) => s.number_control_points(param),
            SurfaceKind::ProceduralBlend(pb) => {
                let s = pb.net();
                s.number_control_points(param)
            }
            SurfaceKind::BallPatch(bp) => {
                let s = bp.net();
                s.number_control_points(param)
            }
            SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => base_number_control_points(),
            SurfaceKind::Plane(s) => s.base_for_query().number_control_points(param),
            SurfaceKind::Cone(s) => s.rev().base().number_control_points(param),
            SurfaceKind::SurfOfRevolution(s) => s.base().number_control_points(param),
            // (GetOrCreateGwNurbPointer; a failed make leaves no NURB, so 0)
            SurfaceKind::SurfOfExtrusion(s) => s
                .base_with_nurb_or_base(k)
                .map_or(0, |b| b.number_control_points(param)),
            SurfaceKind::Sphere(s) => s.base().base().number_control_points(param),
            SurfaceKind::Torus(s) => s.base().base().number_control_points(param),
        }
    }

    /// The unique knots in `param`'s direction and their multiplicities, optionally
    /// limited to `ivl` (`GetKnots`).
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`).
    fn knots(
        &self,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)> {
        match self.kind() {
            SurfaceKind::BSpline(s) => s.knots(param, ivl),
            SurfaceKind::ProceduralBlend(pb) => {
                let s = pb.net();
                s.knots(param, ivl)
            }
            SurfaceKind::BallPatch(bp) => {
                let s = bp.net();
                s.knots(param, ivl)
            }
            SurfaceKind::CurveBounded(_) => base_knots(),
            SurfaceKind::Step(s) => s.knots(param, ivl),
            SurfaceKind::SrfInVolume(s) => s.knots(param, ivl),
            SurfaceKind::Plane(s) => s.base_for_query().knots(param, ivl),
            SurfaceKind::Cone(s) => s.rev().base().knots(param, ivl),
            SurfaceKind::SurfOfRevolution(s) => s.base().knots(param, ivl),
            SurfaceKind::SurfOfExtrusion(s) => s.base().knots(param, ivl),
            SurfaceKind::Sphere(s) => s.base().base().knots(param, ivl),
            SurfaceKind::Torus(s) => s.base().base().knots(param, ivl),
            SurfaceKind::OffsetSurface(s) => s.knots(param, ivl),
        }
    }

    /// [`Surface::knots`] as upstream's `GetKnots`, which reaches the NURB through
    /// `GetOrCreateGwNurbPointer` (a STEP surface: its base's `GetDegree`): a surface of
    /// extrusion, cone, sphere, torus or surface of revolution without its NURB makes
    /// it and keeps it ([`Surface::kind_with_nurb`]) and answers from it, where
    /// [`Surface::knots`] reads the NURB-less base. A failed make answers as
    /// [`Surface::knots`].
    ///
    /// # Errors
    ///
    /// Those of [`Surface::knots`]; [`SolidError::Unported`] from the make.
    fn knots_with_nurb_itself(
        &self,
        k: &Kernel,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)> {
        // (a cone, sphere, torus or surface of revolution makes its NURB and keeps it,
        // `kind_with_nurb`; a failed make leaves none, status ignored)
        if self.revolution_nurb_missing() {
            self.kind_with_nurb(k)?;
        }
        match self.kind() {
            SurfaceKind::Step(s) => s.knots_with_nurb(k, param, ivl),
            SurfaceKind::SurfOfExtrusion(s) if s.base().gw_nurb().is_none() => {
                match ignored_surface_result(s.base_with_nurb(k))? {
                    Some(b) => b.knots(param, ivl),
                    None => self.knots(param, ivl),
                }
            }
            _ => self.knots(param, ivl),
        }
    }

    /// `DropPointFast`: the plane and surface of revolution overrides (their
    /// solutions name no object; the surface of revolution's are merged as
    /// upstream's, which name the surface; the cone, sphere and torus inherit the
    /// revolution's with their own `EvaluateSTEPPoint`, `EvaluatePoint` and
    /// `LocalPointSolve`); the other ported kinds run the base default, which fails.
    ///
    /// # Errors
    ///
    /// Those of [`Plane::drop_point_fast`] and [`SurfOfRevolution::drop_point_fast`];
    /// `SM_ERR` (the base default).
    fn drop_point_fast<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        operation: SolverOperation,
        test_point: Point3,
        in_pointing_vector: Option<Vec3>,
        distance_tolerance: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<SolutionArray<O>> {
        // (the analytic kinds' DropPointFast reads the NURB through
        // GetNaturalUVDomain / GetOrCreateGwNurbPointer, which makes it when missing)
        match self.kind_with_nurb(k)? {
            SurfaceKind::Plane(s) => s.drop_point_fast(
                uv_domain,
                operation,
                test_point,
                distance_tolerance,
                target_distance,
                None,
            ),
            // the inherited SmSurfOfRevolution::DropPointFast, its virtual
            // EvaluateSTEPPoint, EvaluatePoint and LocalPointSolve those of the
            // cone/sphere/torus; solutions name a stand-in for this surface, as for
            // the revolution below
            SurfaceKind::Cone(s) => Ok(s
                .rev()
                .drop_point_fast_using(
                    k,
                    uv_domain,
                    operation,
                    test_point,
                    in_pointing_vector,
                    distance_tolerance,
                    target_distance,
                    requested,
                    Some(OperandObject::Surface(0, self.stand_in_key_domain(k)?)),
                    &|_, uv| s.evaluate_step_point(uv),
                    &|k, uv| self.evaluate_point(k, uv),
                    &|k, domain, operation, point, guess| {
                        let r = self.local_point_solve::<OperandObject>(
                            k, domain, operation, point, guess,
                        )?;
                        Ok((r.found, r.solution))
                    },
                )?
                .without_objects()),
            SurfaceKind::Sphere(s) => Ok(s
                .base()
                .drop_point_fast_using(
                    k,
                    uv_domain,
                    operation,
                    test_point,
                    in_pointing_vector,
                    distance_tolerance,
                    target_distance,
                    requested,
                    Some(OperandObject::Surface(0, self.stand_in_key_domain(k)?)),
                    &|_, uv| s.evaluate_step_point(uv),
                    &|k, uv| self.evaluate_point(k, uv),
                    &|k, domain, operation, point, guess| {
                        let r = self.local_point_solve::<OperandObject>(
                            k, domain, operation, point, guess,
                        )?;
                        Ok((r.found, r.solution))
                    },
                )?
                .without_objects()),
            SurfaceKind::Torus(s) => Ok(s
                .base()
                .drop_point_fast_using(
                    k,
                    uv_domain,
                    operation,
                    test_point,
                    in_pointing_vector,
                    distance_tolerance,
                    target_distance,
                    requested,
                    Some(OperandObject::Surface(0, self.stand_in_key_domain(k)?)),
                    &|_, uv| s.evaluate_step_point(uv),
                    &|k, uv| self.evaluate_point(k, uv),
                    &|k, domain, operation, point, guess| {
                        let r = self.local_point_solve::<OperandObject>(
                            k, domain, operation, point, guess,
                        )?;
                        Ok((r.found, r.solution))
                    },
                )?
                .without_objects()),
            // upstream's solutions name this surface, whose natural UV domain
            // IdenticalSolutions reads: solve naming a stand-in for it, return the
            // solutions without objects
            SurfaceKind::SurfOfRevolution(s) => Ok(s
                .drop_point_fast(
                    k,
                    uv_domain,
                    operation,
                    test_point,
                    in_pointing_vector,
                    distance_tolerance,
                    target_distance,
                    requested,
                    Some(OperandObject::Surface(0, self.stand_in_key_domain(k)?)),
                )?
                .without_objects()),
            // SmSurfOfExtrusion::DropPointFast: its solutions name this surface, as the
            // revolution's above
            SurfaceKind::SurfOfExtrusion(s) => Ok(s
                .drop_point_fast(
                    k,
                    uv_domain,
                    operation,
                    test_point,
                    in_pointing_vector,
                    distance_tolerance,
                    target_distance,
                    requested,
                    Some(OperandObject::Surface(0, self.stand_in_key_domain(k)?)),
                )?
                .without_objects()),
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => base_drop_point_fast(),
        }
    }

    /// The natural domain a kept definition's map is read against, before an edit of the
    /// parametrisation (`None` for a surface that keeps none, [`Surface::kept_map_mut`]).
    fn kept_map_domain(&self, k: &Kernel) -> Result<Option<Extent2d>> {
        if !self
            .definition
            .as_deref()
            .is_some_and(KeptDefinition::has_parameter_map)
        {
            return Ok(None);
        }
        self.natural_uv_domain_with_nurb(k).map(Some)
    }

    /// Scales about the origin (optional) then rotates and moves (`Transform`).
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`), including
    /// `InvalidInput` if a volume append would nest deeper than
    /// [`MAX_GEOMETRY_NESTING`].
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_at_depth(k, rotate_n_move, scale, 0)
    }

    /// Carry geometry depth through only the branches the native transform visits.
    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        self.take_made_kind_for_edit();
        self.boundary_memo = BoundaryMemo::new();
        self.singularities_memo = SingularitiesMemo::new();
        self.continuity_memo = ContinuityMemo::new();
        // (#2485, #2488) a definition moves with its net; one that cannot move so (a scale
        // that is not uniform) refuses before the net moves. A sweep's (#2572) that cannot
        // follow the motion is left behind: the net moves as it did without it.
        // A sweep kept as its label only is left behind by a motion it cannot follow: the net
        // moves exactly as a plain one does.
        let label =
            matches!(self.definition.as_deref(), Some(KeptDefinition::Sweep(s)) if s.is_label());
        let moved = match self.definition.as_deref() {
            Some(kept) if !kept.follows(scale) => Some(None),
            Some(kept) => {
                let mut moved = kept.clone();
                match moved.transform(k, rotate_n_move, scale, depth) {
                    Ok(()) => Some(Some(Box::new(moved))),
                    Err(_) if label => Some(None),
                    Err(e) => return Err(e),
                }
            }
            None => None,
        };
        self.transform_kind_at_depth(k, rotate_n_move, scale, depth)?;
        if let Some(moved) = moved {
            self.definition = moved;
        }
        // a sweep's bound takes in the rounding of moving its net, as a blend's does
        let mut drop_label = false;
        if let (Some(KeptDefinition::Sweep(sweep)), SurfaceKind::BSpline(net)) =
            (self.definition.as_deref_mut(), &self.kind)
        {
            match sweep.add_motion_rounding(net) {
                Ok(()) => {}
                Err(_) if label => drop_label = true,
                Err(e) => return Err(e),
            }
        }
        if drop_label {
            self.definition = None;
        }
        // and an offset sheet's, as a sweep's
        if let (Some(KeptDefinition::Offset(offset)), SurfaceKind::BSpline(net)) =
            (self.definition.as_deref_mut(), &self.kind)
        {
            offset.add_motion_rounding(net)?;
        }
        Ok(())
    }

    /// [`Surface::transform_at_depth`] of the kind alone. The kind's own
    /// `SM_NO_PRE_EDIT` (`SmBSplineSurface::Transform`'s, or `SmSrfInVolume::Transform`'s)
    /// goes through `SmSurface::Notify`, which deletes this surface's stored trimmed
    /// surface cache; a surface of revolution without NURB sends none, and an offset
    /// surface's base and extended surfaces notify for themselves.
    fn transform_kind_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        let Self {
            kind, cache_slot, ..
        } = self;
        let mut own = |op| {
            if op == NotifyOperation::PreEdit {
                delete_stored_trim_cache(cache_slot);
            }
            Ok(())
        };
        match kind {
            SurfaceKind::Cone(s) => s.transform_notifying(k, rotate_n_move, scale, &mut own),
            SurfaceKind::Sphere(s) => s.transform_notifying(k, rotate_n_move, scale, &mut own),
            SurfaceKind::Torus(s) => s.transform_notifying(k, rotate_n_move, scale, &mut own),
            SurfaceKind::SurfOfRevolution(s) => {
                s.transform_at_depth(k, rotate_n_move, scale, depth, &mut own)
            }
            SurfaceKind::SurfOfExtrusion(s) => {
                s.transform_at_depth(k, rotate_n_move, scale, depth, &mut own)
            }
            SurfaceKind::BSpline(s) => s.transform_notifying(rotate_n_move, scale, &mut own),
            SurfaceKind::ProceduralBlend(s) => {
                s.transform_notifying_at_depth(k, rotate_n_move, scale, depth, &mut own)
            }
            // the fork's SmBallPatch::Transform (f8e6709): rigid or uniform scale only
            SurfaceKind::BallPatch(s) => s.transform_notifying(rotate_n_move, scale, &mut own),
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) => base_edit(),
            SurfaceKind::OffsetSurface(s) => s.transform_at_depth(k, rotate_n_move, scale, depth),
            SurfaceKind::SrfInVolume(s) => {
                s.transform_at_depth(rotate_n_move, scale, depth, &mut own)
            }
            SurfaceKind::Plane(s) => s.transform_notifying(k, rotate_n_move, scale, &mut own),
        }
    }

    /// The two halves of the surface split at `param` in `surf_param`'s direction
    /// (`SplitAt`; the kernel is the context the halves are constructed in). An analytic
    /// kind without its NURB yet makes it first and keeps it on the surface
    /// ([`Surface::kind_with_nurb`], upstream's `GetOrCreateGwNurbPointer`).
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`).
    fn split_at(
        &self,
        k: &Kernel,
        param: f64,
        surf_param: SurfParamType,
    ) -> Result<(Self, Self)> {
        // (#2485) each piece of an exact round is on its definition's S
        let (l, r) = self.split_kind_at(k, param, surf_param)?;
        Ok((self.carry_definition(l), self.carry_definition(r)))
    }

    /// [`Surface::split_at`] of the kind alone.
    fn split_kind_at(
        &self,
        k: &Kernel,
        param: f64,
        surf_param: SurfParamType,
    ) -> Result<(Self, Self)> {
        match self.kind() {
            SurfaceKind::BSpline(s) => {
                let (l, r) = s.split_at(param, surf_param)?;
                Ok((Self::from(l), Self::from(r)))
            }
            SurfaceKind::ProceduralBlend(s) => {
                let (l, r) = s.split_at(k, param, surf_param)?;
                Ok((Self::from(l), Self::from(r)))
            }
            // (the fork's SmBallPatch inherits SmBSplineSurface::SplitAt: two plain
            // B-spline halves of the net)
            SurfaceKind::BallPatch(s) => {
                let (l, r) = s.net().split_at(param, surf_param)?;
                Ok((Self::from(l), Self::from(r)))
            }
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) => base_split_at(),
            SurfaceKind::SrfInVolume(s) => {
                let (l, r) = s.split_at(k, param, surf_param)?;
                Ok((Self::from(l), Self::from(r)))
            }
            SurfaceKind::Plane(s) => {
                let (l, r) = s.base_for_query().split_at(param, surf_param)?;
                Ok((Self::from(l), Self::from(r)))
            }
            SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_) => {
                // SmBSplineSurface::SplitAt: GetOrCreateGwNurbPointer (the analytic's
                // MakeNurb when missing, status ignored; the NURB stays on the surface)
                let (l, r) = match self.kind_with_nurb(k)? {
                    SurfaceKind::Cone(s) => s.rev().base().split_at(param, surf_param)?,
                    SurfaceKind::Sphere(s) => s.base().base().split_at(param, surf_param)?,
                    SurfaceKind::Torus(s) => s.base().base().split_at(param, surf_param)?,
                    SurfaceKind::SurfOfRevolution(s) => s.base().split_at(param, surf_param)?,
                    SurfaceKind::SurfOfExtrusion(s) => s.base().split_at(param, surf_param)?,
                    _ => return base_split_at(),
                };
                Ok((Self::from(l), Self::from(r)))
            }
            SurfaceKind::OffsetSurface(s) => s.split_at(k, param, surf_param),
        }
    }
}

// ---- generic evaluation interface --------------------------------------------------------

/// The `SmSurface` virtuals that code generic over a surface type calls (implemented
/// by [`Surface`] and by the ported kinds, so a [`BSplineSurface`] can be used
/// without wrapping it).
pub trait SurfaceEvaluate {
    /// `LocalPointSolve(domain, SM_SO_MINIMIZE, point, guess, found, sol)`: whether an
    /// answer was found, the solution value and the parameters of its start (`0` when
    /// none).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] (upstream ignores the status; a failed solve leaves the
    /// default solution).
    fn local_point_solve_minimize(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        point: Point3,
        guess: Point2,
    ) -> Result<(bool, f64, Point2)>;

    /// `DropPoint(point, domain, guess, ..)` with the default operation: the parameters
    /// and distance of the drop, `None` when it failed.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] (upstream ignores the status; a failed drop is `None`).
    fn drop_point_minimize(
        &self,
        k: &Kernel,
        point: Point3,
        domain: &Extent2d,
        guess: Option<Point2>,
    ) -> Result<Option<(Point2, f64)>>;

    /// `GetNaturalUVDomain` without a kernel (a lazy analytic [`Surface`] answers its
    /// NURB-less base's empty domain, see [`Surface::natural_uv_domain_if_built`]).
    fn natural_uv_domain_if_built(&self) -> Extent2d;

    /// `GetNaturalUVDomain`, virtual: a lazy analytic [`Surface`] makes its NURB first
    /// and reads that NURB's domain ([`Surface::natural_uv_domain_with_nurb`]). Code
    /// generic over a surface type reads the domain through this.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the make.
    fn natural_uv_domain_with_nurb(&self, k: &Kernel) -> Result<Extent2d>;

    /// `Evaluate` (see [`Surface::evaluate`]).
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;

    /// Not upstream: the point, `S_u` and `S_v` of [`SurfaceEvaluate::evaluate`] to `(1, 1)`
    /// (`only_upper_half = true`, `non_zero_tangents = true`) when the surface gives them
    /// without its arrays; `None` makes the caller evaluate.
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn first_partials(
        &self,
        _k: &Kernel,
        _uv: Point2,
        _u_side: Side,
        _v_side: Side,
    ) -> Result<Option<[Vec3; 3]>> {
        Ok(None)
    }

    /// Zero-allocation upper-triangular evaluation (`D[i][j]` for `i + j <= order`,
    /// `order <= 3`, `flags.only_upper_half == true`), returning `Ok(true)` when filled
    /// directly into `out`.
    fn evaluate_upper_into(
        &self,
        _k: &Kernel,
        _uv: Point2,
        _order: usize,
        _flags: EvaluateFlags,
        _out: &mut [[Vec3; 4]; 4],
    ) -> Result<bool> {
        Ok(false)
    }

    /// Not upstream: the upper half of [`SurfaceEvaluate::evaluate`] to `(2, 2)`
    /// (`only_upper_half = true`) written into `out` without heap allocation when
    /// supported; returns `Ok(false)` to make the caller evaluate.
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn second_partials_into(
        &self,
        _k: &Kernel,
        _uv: Point2,
        _u_side: Side,
        _v_side: Side,
        _non_zero_tangents: bool,
        _out: &mut [[Vec3; 3]; 3],
    ) -> Result<bool> {
        Ok(false)
    }

    /// `EvaluatePoint`.
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3>;

    /// The position an evaluation at `uv` writes even when its status fails (a cone's
    /// NURB position at the apex, where the STEP parameters cannot be found): `None`
    /// when none is written. Unported and cancelled evaluations still propagate.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] and [`SolidError::Cancelled`] of the evaluation.
    fn evaluate_point_written(&self, k: &Kernel, uv: Point2) -> Result<Option<Point3>> {
        crate::error::ignored(self.evaluate_point(k, uv))
    }

    /// The virtual `operator==` (unit `surface.surface_p1`).
    ///
    /// # Errors
    ///
    /// Those of the comparison.
    fn surface_approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool>;

    /// `GetKnots`, virtual: a lazy surface makes its NURB first
    /// ([`Surface::knots_with_nurb`]).
    ///
    /// # Errors
    ///
    /// Those of the knot query.
    /// (the port's name, and not `knots`: another method of a surface has that)
    fn knots_with_nurb(
        &self,
        k: &Kernel,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)>;

    /// `IsKindOf`.
    ///
    /// # Errors
    ///
    /// Those of the type query.
    fn is_kind_of(&self, t: i64) -> Result<bool>;

    /// `EvaluateNormal` (virtual): by default the `SmSurface` body
    /// ([`base_evaluate_normal`](super::p7::base_evaluate_normal), unit
    /// `surface.surface_p7`), which `SmBSplineSurface` does not override.
    ///
    /// # Errors
    ///
    /// Only [`SolidError::Unported`].
    fn evaluate_normal(&self, k: &Kernel, uv: Point2, u_side: Side, v_side: Side) -> Result<Vec3> {
        super::p7::base_evaluate_normal(k, self, uv, u_side, v_side)
    }

    /// `LocalCurveSolve(.., SM_SO_MAXIMIZE, SM_EFF_ZERO_SQRT, ..)`: the curve parameter
    /// and surface parameters of the gap maximum near the guesses, if any.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::local_curve_solve`].
    fn local_curve_maximize(
        &self,
        k: &Kernel,
        curve: &Curve,
        domain: &Extent2d,
        interval: &Extent1d,
        guess_uv: Point2,
        guess_t: f64,
    ) -> Result<Option<(f64, Point2)>>;
}

impl SurfaceEvaluate for Surface {
    fn local_point_solve_minimize(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        point: Point3,
        guess: Point2,
    ) -> Result<(bool, f64, Point2)> {
        // (status ignored upstream: a failed solve leaves the default solution)
        let Some(r) = crate::error::ignored(self.local_point_solve::<super::p4::NoObject>(
            k,
            domain,
            SolverOperation::Minimize,
            point,
            guess,
        ))?
        else {
            return Ok((false, 0.0, Point2::new(0.0, 0.0)));
        };
        Ok((
            r.found,
            r.solution.start.solution_value,
            Point2::new(r.solution.start.param(0)?, r.solution.start.param(1)?),
        ))
    }

    fn drop_point_minimize(
        &self,
        k: &Kernel,
        point: Point3,
        domain: &Extent2d,
        guess: Option<Point2>,
    ) -> Result<Option<(Point2, f64)>> {
        let opts = super::p5::DropPointOptions {
            guess_uv: guess,
            ..Default::default()
        };
        // (status ignored upstream: a failed drop leaves bSuccess FALSE)
        let r =
            crate::error::ignored(self.drop_point::<super::p4::NoObject>(k, point, domain, &opts))?;
        Ok(r.and_then(|r| r.success.then_some((r.result_uv, r.gap))))
    }

    fn surface_approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        self.approx_eq(k, other)
    }

    fn natural_uv_domain_if_built(&self) -> Extent2d {
        // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
        Surface::natural_uv_domain_if_built(self)
    }

    fn natural_uv_domain_with_nurb(&self, k: &Kernel) -> Result<Extent2d> {
        Surface::natural_uv_domain_with_nurb_itself(self, k)
    }

    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        Self::evaluate_itself(self, k, uv, highest_u_deriv, highest_v_deriv, flags)
    }

    fn first_partials(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Option<[Vec3; 3]>> {
        self.first_partials_fast(k, uv, u_side, v_side)
    }

    fn second_partials_into(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
        non_zero_tangents: bool,
        out: &mut [[Vec3; 3]; 3],
    ) -> Result<bool> {
        self.second_partials_fast_into(k, uv, u_side, v_side, non_zero_tangents, out)
    }

    fn evaluate_upper_into(
        &self,
        k: &Kernel,
        uv: Point2,
        order: usize,
        flags: EvaluateFlags,
        out: &mut [[Vec3; 4]; 4],
    ) -> Result<bool> {
        Self::evaluate_upper_into_itself(self, k, uv, order, flags, out)
    }

    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        Self::evaluate_point_itself(self, k, uv)
    }

    fn evaluate_point_written(&self, k: &Kernel, uv: Point2) -> Result<Option<Point3>> {
        if let Some(p) = crate::error::ignored(Surface::evaluate_point(self, k, uv))? {
            return Ok(Some(p));
        }
        let flags = EvaluateFlags::default();
        Ok(
            crate::error::ignored(self.evaluate_ignoring_status(k, uv, 0, 0, flags))?
                .flatten()
                .and_then(|m| m.first().and_then(|row| row.first()).copied())
                .filter(|p| !p.is_undef()),
        )
    }

    fn knots_with_nurb(
        &self,
        k: &Kernel,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)> {
        Self::knots_with_nurb_itself(self, k, param, ivl)
    }

    fn is_kind_of(&self, t: i64) -> Result<bool> {
        Self::is_kind_of(self, t)
    }

    fn evaluate_normal(&self, k: &Kernel, uv: Point2, u_side: Side, v_side: Side) -> Result<Vec3> {
        Self::evaluate_normal_itself(self, k, uv, u_side, v_side)
    }

    fn local_curve_maximize(
        &self,
        k: &Kernel,
        curve: &Curve,
        domain: &Extent2d,
        interval: &Extent1d,
        guess_uv: Point2,
        guess_t: f64,
    ) -> Result<Option<(f64, Point2)>> {
        Ok(self
            .local_curve_solve(
                k,
                domain,
                curve,
                interval,
                SolverOperation::Maximize,
                EFF_ZERO_SQRT,
                &[],
                guess_uv,
                guess_t,
            )?
            .map(|s| (s.t, s.uv)))
    }
}

impl SurfaceEvaluate for BSplineSurface {
    fn local_point_solve_minimize(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        point: Point3,
        guess: Point2,
    ) -> Result<(bool, f64, Point2)> {
        // the SmSurface body, on a Surface holding a copy
        Surface::from(self.clone_exact()).local_point_solve_minimize(k, domain, point, guess)
    }

    fn drop_point_minimize(
        &self,
        k: &Kernel,
        point: Point3,
        domain: &Extent2d,
        guess: Option<Point2>,
    ) -> Result<Option<(Point2, f64)>> {
        Surface::from(self.clone_exact()).drop_point_minimize(k, point, domain, guess)
    }

    fn local_curve_maximize(
        &self,
        k: &Kernel,
        curve: &Curve,
        domain: &Extent2d,
        interval: &Extent1d,
        guess_uv: Point2,
        guess_t: f64,
    ) -> Result<Option<(f64, Point2)>> {
        // SmBSplineSurface does not override SmSurface::LocalCurveSolve: run it on a
        // `Surface` holding this B-spline surface.
        SurfaceEvaluate::local_curve_maximize(
            &Surface::from(self.clone()),
            k,
            curve,
            domain,
            interval,
            guess_uv,
            guess_t,
        )
    }

    fn surface_approx_eq(&self, _k: &Kernel, other: &Self) -> Result<bool> {
        // SmBSplineSurface::operator== (two B-splines: SmSurface::operator== holds)
        Ok(self.approx_eq(other))
    }

    fn natural_uv_domain_if_built(&self) -> Extent2d {
        BSplineSurface::natural_uv_domain(self)
    }

    fn natural_uv_domain_with_nurb(&self, _k: &Kernel) -> Result<Extent2d> {
        // (a B-spline surface is its own NURB)
        Ok(BSplineSurface::natural_uv_domain(self))
    }

    fn evaluate(
        &self,
        _k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        Self::evaluate(self, uv, highest_u_deriv, highest_v_deriv, flags)
    }

    fn evaluate_upper_into(
        &self,
        _k: &Kernel,
        uv: Point2,
        order: usize,
        flags: EvaluateFlags,
        out: &mut [[Vec3; 4]; 4],
    ) -> Result<bool> {
        if !flags.only_upper_half || order > 3 {
            return Ok(false);
        }
        Self::evaluate_upper_into(self, uv, order, flags, out)?;
        Ok(true)
    }

    fn first_partials(
        &self,
        _k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Option<[Vec3; 3]>> {
        let mut out = [Vec3::ZERO; 3];
        self.evaluate_1st_into(uv, u_side, v_side, true, &mut out)?;
        Ok(Some(out))
    }

    fn second_partials_into(
        &self,
        _k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
        non_zero_tangents: bool,
        out: &mut [[Vec3; 3]; 3],
    ) -> Result<bool> {
        self.evaluate_2nd_into(uv, u_side, v_side, non_zero_tangents, out)?;
        Ok(true)
    }

    fn evaluate_point(&self, _k: &Kernel, uv: Point2) -> Result<Point3> {
        Self::evaluate_point(self, uv)
    }

    fn knots_with_nurb(
        &self,
        _k: &Kernel,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)> {
        Self::knots(self, param, ivl)
    }

    fn is_kind_of(&self, t: i64) -> Result<bool> {
        Self::is_kind_of(self, t)
    }
}

/// `smsurf_GetSurfaceCache`: the surface's trimmed-surface cache, else its surface
/// cache, built fresh ([`crate::surface::surface::p1::get_surface_cache`]).
///
/// # Errors
///
/// Those of the cache builds.
pub fn surface_cache<O: Copy + PartialEq>(
    k: &Kernel,
    surface: &Surface,
    handle: Option<O>,
) -> Result<SurfaceCache<O>> {
    crate::surface::surface::p1::get_surface_cache(k, surface, handle)
}

// ---- SmSurfaceEval ----------------------------------------------------------------------

/// A lazily evaluated surface point (`SmSurfaceEval`): position and derivatives up
/// to second order at a UV point, computed on first use.
///
/// `values()[i][j]` is the derivative `i` times in `u` and `j` times in `v` for
/// `i + j <= 2` (`[2][2]` holds the normal once `EvalNormal`, unit
/// `surface.surface_p3`, has run).
#[derive(Debug, Clone)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean members
pub struct SurfaceEval<'s> {
    /// Caller context retained by evaluation callbacks.
    pub kernel: &'s Kernel,

    /// `m_bNonZeroTangents`.
    pub non_zero_tangents: bool,
    /// `m_sUV`.
    pub uv: Point2,
    /// `m_bUFromLeft`.
    pub u_from_left: bool,
    /// `m_bVFromLeft`.
    pub v_from_left: bool,
    /// `m_sSectDir`.
    pub sect_dir: Vec3,
    /// `m_sPVV`.
    pub pvv: [[Vec3; 3]; 3],
    /// `m_sSectTangent`.
    pub sect_tangent: Vec3,
    /// `m_dSectCurvature`.
    pub sect_curvature: f64,
    /// `m_pSrf` (not owned).
    pub surface: Option<&'s Surface>,
    /// `m_bUVSet`.
    pub uv_set: bool,
    /// `m_bNormalSet`.
    pub normal_set: bool,
    /// `m_bSectDirSet`.
    pub sect_dir_set: bool,
    /// `m_bFailsEval`, holding the failed evaluation's error (chained as the cause of
    /// every later read at the point).
    pub fails_eval: Option<SolidError>,
}

impl<'s> SurfaceEval<'s> {
    /// An evaluator of `surface` with nothing set (`SmSurfaceEval(pSurf)`).
    #[must_use]
    pub const fn new(k: &'s Kernel, surface: Option<&'s Surface>) -> Self {
        Self {
            kernel: k,
            non_zero_tangents: true,
            uv: Point2::UNDEF,
            u_from_left: true,
            v_from_left: true,
            sect_dir: Vec3::UNDEF,
            pvv: [[Vec3::UNDEF; 3]; 3],
            sect_tangent: Vec3::UNDEF,
            sect_curvature: UNDEF_DOUBLE,
            surface,
            uv_set: false,
            normal_set: false,
            sect_dir_set: false,
            fails_eval: None,
        }
    }

    /// An evaluator of `surface` at `(u, v)` (`SmSurfaceEval(pSurf, dU, dV)`).
    #[must_use]
    pub fn with_uv(k: &'s Kernel, surface: Option<&'s Surface>, u: f64, v: f64) -> Self {
        let mut s = Self::new(k, surface);
        s.set_uv_coords(u, v);
        s
    }

    /// An evaluator of `surface` at `(u, v)` with cross-section direction
    /// `sect_dir` (`SmSurfaceEval(pSurf, dU, dV, rSectDir)`).
    #[must_use]
    pub fn with_uv_and_sect_dir(
        k: &'s Kernel,
        surface: Option<&'s Surface>,
        u: f64,
        v: f64,
        sect_dir: Vec3,
    ) -> Self {
        let mut s = Self::with_uv(k, surface, u, v);
        s.set_sect_dir(sect_dir);
        s
    }

    /// Moves to `uv`; a different point drops every evaluated value (`SetUV`).
    pub fn set_uv(&mut self, uv: Point2) {
        if self.uv.x != uv.x || self.uv.y != uv.y {
            self.uv = uv;
            self.uv_set = false;
            self.normal_set = false;
            self.sect_dir_set = false;
            self.fails_eval = None;
        }
    }

    /// Moves to `(u, v)`; a different point drops every evaluated value
    /// (`SetUV(dU, dV)`).
    pub fn set_uv_coords(&mut self, u: f64, v: f64) {
        if self.uv.x != u || self.uv.y != v {
            self.uv = Point2::new(u, v);
            self.uv_set = false;
            self.normal_set = false;
            self.sect_dir_set = false;
            self.fails_eval = None;
        }
    }

    /// Sets the cross-section direction; drops the cross-section values
    /// (`SetSectDir`).
    pub fn set_sect_dir(&mut self, sect_dir: Vec3) {
        self.sect_dir = sect_dir;
        self.sect_dir_set = false;
    }

    /// The UV point (`GetUV`).
    #[must_use]
    pub const fn uv(&self) -> Point2 {
        self.uv
    }

    /// The surface (`GetSurface`).
    #[must_use]
    pub const fn surface(&self) -> Option<&'s Surface> {
        self.surface
    }

    /// The cross-section direction (`m_sSectDir`).
    #[must_use]
    pub const fn sect_dir(&self) -> Vec3 {
        self.sect_dir
    }

    /// The side flags `(m_bUFromLeft, m_bVFromLeft)`.
    #[must_use]
    pub(super) const fn sides(&self) -> (bool, bool) {
        (self.u_from_left, self.v_from_left)
    }

    /// Mutable access to the members the lazy evaluations of unit
    /// `surface.surface_p4` (`EvalNormal`, `EvalNormalSection`) write.
    pub(super) const fn state_mut(&mut self) -> EvalStateMut<'_> {
        EvalStateMut {
            pvv: &mut self.pvv,
            sect_tangent: &mut self.sect_tangent,
            sect_curvature: &mut self.sect_curvature,
            normal_set: &mut self.normal_set,
            sect_dir_set: &mut self.sect_dir_set,
        }
    }

    /// The evaluation matrix as stored (`m_sPVV`; entries not evaluated yet keep
    /// their previous values).
    #[must_use]
    pub const fn values(&self) -> &[[Vec3; 3]; 3] {
        &self.pvv
    }

    /// The stored cross-section values `(m_sSectTangent, m_dSectCurvature)` (set by
    /// `EvalNormalSection`, unit `surface.surface_p4`).
    #[must_use]
    pub const fn stored_section(&self) -> (Vec3, f64) {
        (self.sect_tangent, self.sect_curvature)
    }

    /// The state flags `[m_bUVSet, m_bNormalSet, m_bSectDirSet, m_bFailsEval]`.
    #[must_use]
    pub const fn flags(&self) -> [bool; 4] {
        [
            self.uv_set,
            self.normal_set,
            self.sect_dir_set,
            self.fails_eval.is_some(),
        ]
    }

    /// Evaluates position and derivatives up to second order unless done already
    /// (`Eval`): the upper half of the `2 x 2` matrix of `SmSurface::Evaluate`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the evaluation failed (now or before, until the point moves);
    /// `SM_ERR_NULL_POINTER` without surface (upstream dereferences `NULL`);
    /// [`SolidError::Unported`] from the evaluation.
    pub fn eval(&mut self) -> Result<()> {
        let k = self.kernel;
        if self.uv_set {
            return Ok(());
        }
        if let Some(first) = &self.fails_eval {
            return Err(
                Failure::new(OP_EVAL, SurfaceFailure::EvaluationFailedBefore)
                    .caused_by(first.clone())
                    .into_error(),
            );
        }

        let surface = self
            .surface
            .ok_or_else(|| SolidError::surface(OP_EVAL, SurfaceFailure::NoSurfaceGiven))?;
        let flags = EvaluateFlags {
            u_side: if self.u_from_left {
                Side::Left
            } else {
                Side::Right
            },
            v_side: if self.v_from_left {
                Side::Left
            } else {
                Side::Right
            },
            only_upper_half: true,
            non_zero_tangents: self.non_zero_tangents,
        };
        let mut fast = [[Vec3::ZERO; 3]; 3];
        if matches!(
            surface.second_partials_fast_into(
                k,
                self.uv,
                flags.u_side,
                flags.v_side,
                flags.non_zero_tangents,
                &mut fast,
            ),
            Ok(true)
        ) {
            for (i, (row, fast_row)) in self.pvv.iter_mut().zip(&fast).enumerate() {
                for (j, (slot, value)) in row.iter_mut().zip(fast_row).enumerate() {
                    if i + j <= 2 {
                        *slot = *value;
                    }
                }
            }
            self.uv_set = true;
            return Ok(());
        }
        let (status, derivs) = eval_second_derivatives_with_output(k, surface, self.uv, flags);
        // Upstream Evaluate writes this array even when zero-tangent correction
        // ultimately fails. Its accessors still read the partially written values.
        let failed = status.err();
        if let Some(e) = &failed {
            // unported, cancelled and preparation errors pass as they are
            ignored_surface_result::<()>(Err(e.clone()))?;
        }
        if let Some(e) = failed {
            for (i, row) in self.pvv.iter_mut().enumerate() {
                for (j, slot) in row.iter_mut().enumerate() {
                    if i + j <= 2 {
                        if let Some(value) = derivs.get(i).and_then(|r| r.get(j)) {
                            *slot = *value;
                        }
                    }
                }
            }
            self.fails_eval = Some(e.clone());
            return Err(Failure::new(OP_EVAL, SurfaceFailure::EvaluationFailed)
                .caused_by(e)
                .into_error());
        }
        for (i, row) in self.pvv.iter_mut().enumerate() {
            for (j, slot) in row.iter_mut().enumerate() {
                if i + j <= 2 {
                    *slot = derivs
                        .get(i)
                        .and_then(|r| r.get(j))
                        .copied()
                        .ok_or(SolidError::invalid_input(OP_EVAL, "short evaluation"))?;
                }
            }
        }

        self.uv_set = true;
        Ok(())
    }
}

/// Preserve partial B-spline output through virtual surface wrappers. The walk is
/// bounded to 64 levels (a loop; construction already caps nesting at
/// [`MAX_GEOMETRY_NESTING`]).
fn eval_second_derivatives_with_output(
    k: &Kernel,
    mut surface: &Surface,
    uv: Point2,
    flags: EvaluateFlags,
) -> (Result<()>, Vec<Vec<Vec3>>) {
    let mut step = false;
    for _ in 0..64 {
        // (the analytic kinds evaluate on the m_pNurb upstream's always hold)
        let kind = match surface.kind_with_nurb(k) {
            Ok(kind) => kind,
            Err(error) => return (Err(error), Vec::new()),
        };
        match kind {
            SurfaceKind::BSpline(s) => {
                let flags = if step {
                    EvaluateFlags {
                        non_zero_tangents: true,
                        ..flags
                    }
                } else {
                    flags
                };
                return s.evaluate_with_partial_output(uv, flags);
            }
            SurfaceKind::Cone(cone) => {
                let result = if step {
                    surface.evaluate_step(k, uv, 2, 2, flags)
                } else {
                    surface.evaluate(k, uv, 2, 2, flags)
                };
                return match result {
                    Ok(values) => (Ok(()), values),
                    Err(error) => {
                        // SmCone::Evaluate leaves the inherited NURB derivatives in
                        // the caller's buffer when zero-tangent correction fails.
                        let values = if !step
                            && matches!(
                                error.surface_failure(),
                                Some(SurfaceFailure::NurbEvaluationFailed)
                            ) {
                            cone.rev().base().evaluate_with_partial_output(uv, flags).1
                        } else {
                            Vec::new()
                        };
                        (Err(error), values)
                    }
                };
            }
            SurfaceKind::SurfOfRevolution(s) if !step => {
                return s.base().evaluate_with_partial_output(uv, flags);
            }
            SurfaceKind::SurfOfExtrusion(_) if !step => {
                return match surface.extrusion_base_with_nurb(k) {
                    Ok(base) => base.evaluate_with_partial_output(uv, flags),
                    Err(error) => (Err(error), Vec::new()),
                };
            }
            SurfaceKind::CurveBounded(s) => surface = s.basis(),
            SurfaceKind::Step(s) => {
                let Some(base) = s.surface() else {
                    return (
                        Err(SolidError::surface(
                            OP_EVAL,
                            SurfaceFailure::StepWithoutBase,
                        )),
                        Vec::new(),
                    );
                };
                surface = base;
                step = true;
            }
            _ => {
                let result = if step {
                    surface.evaluate_step(k, uv, 2, 2, flags)
                } else {
                    surface.evaluate(k, uv, 2, 2, flags)
                };
                return match result {
                    Ok(values) => (Ok(()), values),
                    Err(error) => (Err(error), Vec::new()),
                };
            }
        }
    }
    (
        Err(SolidError::invalid_input(
            OP_EVAL,
            "surface evaluation nesting exceeds 64",
        )),
        Vec::new(),
    )
}

// ---- SmDropCurveFail ----------------------------------------------------------------------

/// `UNSURE` (`SmTypes.h`): the third value of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE as UNSURE;

/// `SM_ERR_UNKNOWN` (`SmMessages.h`): the status of an unused failure record.
pub(crate) use crate::error::SM_ERR_UNKNOWN;

/// [`cs_are_perpen_disjoint`] for a surface node `surface_id` whose Bezier patch is
/// held by `cache` (the polar box is computed without being stored,
/// [`SurfaceCache::polar_box_unstored`]; the span's ends are those stored when the
/// curve tree was built). Added for the leaf solve of unit `surface.surface_p11`.
///
/// # Errors
///
/// Those of the patch and polar box lookups; [`SolidError::Unported`] propagates.
pub fn cs_are_perpen_disjoint_in<O: Copy + PartialEq>(
    k: &Kernel,
    curve_tree: &Tree<O>,
    curve_node: &TreeNode<O>,
    surface_node: &TreeNode<O>,
    cache: &SurfaceCache<O>,
    surface_id: crate::geom::tree::NodeId,
) -> Result<bool> {
    // Surface node has a polar box
    if surface_node.aux_type == AuxDataType::BezierSurface
        || surface_node.aux_type == AuxDataType::BezierSurfaceHead
    {
        // (SER inside a SmBoolean function: a failed cone bound returns its non-zero
        // status, TRUE)
        let Some((cone_vec, cone_angle_rad)) =
            crate::error::ignored(surface_node.bbox.cone_bound_to(&curve_node.bbox))?
        else {
            return Ok(true);
        };
        if cone_angle_rad > PI / 2.0 {
            return Ok(false);
        }

        if cache
            .polar_box_unstored(k, surface_id)?
            .is_disjoint_with_cone(cone_vec, cone_angle_rad)
        {
            return Ok(true);
        }

        if curve_node.aux_type != AuxDataType::BezierCurve
            && curve_node.aux_type != AuxDataType::CurveData
        {
            return Ok(false);
        }

        let span = curve_tree.curve_aux(curve_node)?;
        let [start, end] = span.ends;
        let line_vec = end - start;
        if line_vec.length_squared() > EFF_ZERO_SQ {
            let curve_angle_rad = span.max_turning_angle_deg * PI / 180.0 + 3.0 * PI / 180.0;
            if crate::geom::geom_utility::p1::cones_are_disjoint_perpen(
                line_vec,
                curve_angle_rad,
                cone_vec,
                cone_angle_rad,
            ) {
                return Ok(true);
            }
        }
    }

    // node does not have a polar box to check
    Ok(false)
}

// ---- SmLSIGlobalSolver ------------------------------------------------------------------------

/// The line/surface intersection global solver (`SmLSIGlobalSolver`): one tree (the
/// surface cache tree), solutions `[line t, surface u, surface v]`.
pub struct LsiGlobalSolver<'t, 's, O> {
    /// Caller context for virtual evaluations.
    pub kernel: &'s Kernel,

    /// The `SmGlobalSolver` state.
    pub base: GlobalSolver<'t, O>,
    /// `m_pSurf`: the surface being solved for.
    pub surface: Option<&'s Surface>,
    /// `m_crUVDomain`: the intersection domain.
    pub uv_domain: Extent2d,
    /// `m_vLinePoint`.
    pub line_point: Point3,
    /// `m_vLineVector`.
    pub line_vector: Vec3,
    /// `m_cpLineInterval`: the line interval, if any.
    pub line_interval: Option<Extent1d>,
    /// `m_bRayFire`: skip intersections at negative line parameters.
    pub ray_fire: bool,
    /// `m_dDistanceTolerance`: smallest distance between distinct points.
    pub distance_tolerance: f64,
    /// The cache holding the patches of the surface tree's nodes, read by the leaf
    /// solve (part 10; upstream reaches it through the node's tree owner).
    pub surface_cache: Option<&'s SurfaceCache<O>>,
    /// The modes the caller chose for this solve; `None` runs in the surface cache's
    /// built modes ([`SolveModes::of`]).
    pub modes: Option<SolveModes>,
    /// Prepared face classification shared with other caches in this operation.
    pub face_queries: Option<&'s dyn crate::surface::surface_cache::face_context::FaceQueries<O>>,
    /// The point test of the face's trimmed cache when the cache is one
    /// (`SmTrimSrfCache::PointTest`, the virtual `PointTest` `sm_IsPointValid`
    /// calls); `None` tests against the cache's domain (`SmSurfaceCache::PointTest`).
    pub face_cache: Option<&'s mut (dyn FaceSolveCache<O> + 's)>,
}

impl<O: std::fmt::Debug> std::fmt::Debug for LsiGlobalSolver<'_, '_, O> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LsiGlobalSolver")
            .field("base", &self.base)
            .field("surface", &self.surface)
            .field("uv_domain", &self.uv_domain)
            .field("line_point", &self.line_point)
            .field("line_vector", &self.line_vector)
            .field("line_interval", &self.line_interval)
            .field("ray_fire", &self.ray_fire)
            .field("distance_tolerance", &self.distance_tolerance)
            .field("surface_cache", &self.surface_cache)
            .field("modes", &self.modes)
            .field("face_cache", &self.face_cache.is_some())
            .field("face_queries", &self.face_queries.is_some())
            .finish_non_exhaustive()
    }
}

impl<O: SolutionObject> LsiGlobalSolver<'_, '_, O> {
    /// `BranchMayContainAnswers`: false when the line provably misses the bounding
    /// sphere (or, with an interval or ray, its part of the line) or the box of the
    /// surface node `branch[0]`, grown by the distance tolerance.
    ///
    /// # Errors
    ///
    /// Those of the branch lookup and of `SmExtent3d::IntersectLine` (a zero line
    /// vector or an undefined box; upstream then reads an uninitialised count).
    pub fn may_contain_answers(&self, branch: &Branch) -> Result<bool> {
        let surface_node = self.base.branch_node(branch, 0)?;

        // compute SphereBound Radius for SurfaceNode with tolerance
        let surf_box = &surface_node.bbox;
        let sphere = surf_box.sphere_bound();
        let sph_center = sphere.center;
        let sph_radius = sphere.radius;
        let min_radius = sphere.min_radius;
        let tol = self.distance_tolerance;
        let rad_dist_sq = (sph_radius + tol) * (sph_radius + tol);

        // get Line/SphereCenter minimum distance
        let line_param = line_closest_point(self.line_point, self.line_vector, sph_center);
        let point_on_line = self.line_point + line_param * self.line_vector;
        let dist_to_line_sq = point_on_line.distance_squared(sph_center);

        // when the Line is outside the SphereBound - No Answers possible
        if dist_to_line_sq > rad_dist_sq {
            return Ok(false);
        }

        // For RayFiring - and sphere is behind rayStartPoint
        if self.ray_fire && line_param < 0.0 {
            // and rayStart is outside of the sphereBound
            let dist_to_start_sq = self.line_point.distance_squared(sph_center);
            if dist_to_start_sq > rad_dist_sq {
                return Ok(false);
            }
        }

        // when given a line interval
        if let Some(ivl) = &self.line_interval {
            // If sphere is below line interval
            if line_param < ivl.min() {
                let start_pt = self.line_point + ivl.min() * self.line_vector;
                if start_pt.distance_squared(sph_center) > rad_dist_sq {
                    return Ok(false);
                }
            }

            // if sphere is above line interval
            if line_param > ivl.max() {
                let end_pt = self.line_point + ivl.max() * self.line_vector;
                if end_pt.distance_squared(sph_center) > rad_dist_sq {
                    return Ok(false);
                }
            }
        }

        // check linePoint bounding box intersections
        if dist_to_line_sq <= (min_radius + tol) * (min_radius + tol)
            || surf_box.contains_point(point_on_line, tol)
        {
            Ok(true)
        } else {
            // check lineVector for bounding box intersections
            // (a box that cannot be intersected rules nothing out, as the fork, WR-663,
            // tangency-labs/smlib 21dcf69)
            let hit = match surf_box.intersect_line(point_on_line, self.line_vector) {
                Ok(h) => h,
                Err(e) if !e.is_unported_or_cancelled() => return Ok(true),
                Err(e) => return Err(e),
            };
            Ok(hit.count() > 0)
        }
    }
}

impl<'t, O: SolutionObject + 't> GlobalSolve<'t, O> for LsiGlobalSolver<'t, '_, O> {
    fn solver(&self) -> &GlobalSolver<'t, O> {
        &self.base
    }

    fn solver_mut(&mut self) -> &mut GlobalSolver<'t, O> {
        &mut self.base
    }

    fn branch_may_contain_answers(&mut self, branch: &Branch) -> Result<bool> {
        self.may_contain_answers(branch)
    }

    fn local_solve(&mut self, branch: &Branch) -> Result<bool> {
        let k = self.kernel;
        self.local_solve_branch(k, branch)
    }

    fn identical_solutions(
        &self,
        sol1: &Solution<O>,
        sol2: &Solution<O>,
    ) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
        let k = self.kernel;
        self.surface_identical_solutions(k, sol1, sol2)
    }
}
