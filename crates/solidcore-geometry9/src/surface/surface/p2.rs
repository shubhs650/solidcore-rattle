// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry3::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p2::*;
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
use crate::surface::surf_of_revolution::p3::intersect_revolved_into;
use crate::surface::surf_of_revolution::{Revolved, SurfOfRevolution};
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
pub trait SurfaceInGeometry9Part9: Sized {
    fn prove_offset_in_place(
        &mut self,
        k: &Kernel,
    ) -> Result<Option<crate::surface::procedural_blend::Proof>>;
    fn carry_reframed_definition(&self, k: &Kernel, piece: Self) -> Result<Self>;
    fn copy_and_add_analytics_of_kind(&self, k: &Kernel, tol: f64) -> Result<Self>;
    fn create_mirror_surface(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self>;
    fn evaluation_domain(&self, k: &Kernel) -> Result<Option<Extent2d>>;
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d>;
    #[must_use]
    fn is_bilinear(&self, k: &Kernel) -> bool;
    fn is_parallel_to_vector(&self, k: &Kernel, vector: Vec3) -> Result<bool>;
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2>;
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2>;
    fn convert_uv_from_nurbs_to_step_exact(
        &self,
        k: &Kernel,
        nurbs_uv: Point2,
    ) -> Result<(Point2, bool)>;
    fn step_inversion_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
        context: (&mut dyn SurfaceSolveContext<O>, Option<O>),
    ) -> Result<(Point2, LocationType)>;
    fn step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)>;
    fn step_inversion_unbounded(
        &self,
        k: &Kernel,
        point_on_surf: Point3,
        tol_3d: f64,
    ) -> Result<(Point2, LocationType)>;
    fn adjust_step_uv_domain(
        &mut self,
        k: &Kernel,
        new_step_uv_domain: &Extent2d,
    ) -> Result<()>;
    fn reparameterize(&mut self, k: &Kernel, new_domain: &Extent2d) -> Result<()>;
    fn reparameterize_kind(&mut self, k: &Kernel, new_domain: &Extent2d) -> Result<()>;
    fn swap_uv(&mut self, k: &Kernel) -> Result<()>;
    fn swap_uv_notifying(
        &mut self,
        k: &Kernel,
        notify: &mut SurfaceEditNotify<'_>,
    ) -> Result<()>;
    fn swap_uv_kind_notifying(
        &mut self,
        k: &Kernel,
        notify: &mut SurfaceEditNotify<'_>,
    ) -> Result<()>;
    fn trim_with_domain(&mut self, k: &Kernel, trim_domain: &mut Extent2d) -> Result<()>;
    fn trim_with_domain_with(
        &mut self,
        k: &Kernel,
        trim_domain: &mut Extent2d,
        options: TrimOptions,
    ) -> Result<()>;
    fn trim_keeps_parameterization(&self, k: &Kernel, trim_domain: &Extent2d) -> Result<bool>;
    fn read_from_db(
        k: &Kernel,
        surface_type: i64,
        db: &mut DatabaseReader,
        version: u64,
    ) -> Result<Self>;
    fn read_from_db_body(
        k: &Kernel,
        surface_type: i64,
        db: &mut DatabaseReader,
        version: u64,
    ) -> Result<Self>;
    fn curve_on_classify<O: ClassObject + 'static>(
        &self,
        k: &Kernel,
        this: O,
        geometry: &impl ClassGeometry<O>,
        classification: &mut CurveClassification<O>,
    ) -> Result<()>;
}

impl SurfaceInGeometry9Part9 for Surface {
    /// Proves the offset sheet's net built with "Certify geometry" off against its definition
    /// ([`OffsetDefinition::prove_in_place`]); `None` for a surface that is no such sheet (none
    /// kept, or one proved already).
    ///
    /// # Errors
    ///
    /// Those of [`OffsetDefinition::prove_in_place`].
    fn prove_offset_in_place(
        &mut self,
        k: &Kernel,
    ) -> Result<Option<crate::surface::procedural_blend::Proof>> {
        if !self
            .offset_definition()
            .is_some_and(OffsetDefinition::is_uncertified)
        {
            return Ok(None);
        }
        let SurfaceKind::BSpline(net) = self.kind() else {
            return Ok(None);
        };
        let net = net.clone();
        match self.definition.as_deref_mut() {
            Some(KeptDefinition::Offset(offset)) => offset.prove_in_place(k, &net).map(Some),
            _ => Ok(None),
        }
    }

    /// [`Self::carry_definition`] after moving a surface's periodic seam: drops any exact
    /// round definition that no longer re-certifies on the reframed net (such as a canal round
    /// whose leader map moved with the seam).
    fn carry_reframed_definition(&self, k: &Kernel, piece: Self) -> Result<Self> {
        let mut out = self.carry_definition(piece);
        let recertify = match out.definition.as_deref() {
            Some(KeptDefinition::Round(round)) => Some(round.recertify(k, &out)),
            _ => None,
        };
        if let Some(res) = recertify {
            match res {
                Ok(_) => {}
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => {
                    out.definition = None;
                    out.fitted_net = self.net_is_fitted();
                }
            }
        }
        Ok(out)
    }

    /// [`Surface::copy_and_add_analytics_within`] of the kind alone.
    fn copy_and_add_analytics_of_kind(&self, k: &Kernel, tol: f64) -> Result<Self> {
        self.check_evaluation_copy_depth(0)?;
        self.make_revolution_nurb_for_copy(k)?;
        match self.kind() {
            SurfaceKind::BSpline(s) => s.copy_and_add_analytics_within(k, tol),
            // SmBSplineSurface::CopyAndAddAnalytics: not SmBSplineSurface_TYPE, so Copy
            SurfaceKind::ProceduralBlend(s) => Ok(Self::from(s.copy(k))),
            SurfaceKind::BallPatch(s) => Ok(Self::from(s.copy())),
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) | SurfaceKind::SrfInVolume(_) => {
                base_copy_and_add_analytics()
            }
            // SmBSplineSurface::CopyAndAddAnalytics: not SmBSplineSurface_TYPE, so Copy
            SurfaceKind::Plane(s) => Ok(Self::from(s.copy())),
            SurfaceKind::Cone(s) => Ok(Self::from(s.as_ref().clone())),
            SurfaceKind::Sphere(s) => Ok(Self::from(s.copy())),
            SurfaceKind::Torus(s) => Ok(Self::from(s.copy())),
            SurfaceKind::SurfOfRevolution(s) => Ok(Self::from(s.copy())),
            SurfaceKind::SurfOfExtrusion(s) => Ok(Self::from(s.copy()?)),
            // the base body: the virtual Copy
            SurfaceKind::OffsetSurface(s) => Ok(Self::from(s.copy(k)?)),
        }
    }

    /// A copy mirrored about the XY plane of `mirror_plane` (`CreateMirrorSurface`).
    ///
    /// Every `SmBSplineSurface`-derived kind (plane, cone, sphere, torus, surface of
    /// revolution or extrusion) inherits the B-spline override: the result is a plain
    /// B-spline surface over the NURB the kind makes first. The offset surface and the
    /// surface in a volume mirror what they wrap; the base default is `SM_ERR`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for the curve bounded and the STEP surface; those of the kind's NURB
    /// construction and of the override.
    fn create_mirror_surface(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self> {
        self.check_evaluation_copy_depth(0)?;
        // the copy constructor's `GetOrCreateGwNurbPointer` makes the NURB of the
        // source first; a kind without one makes it on a copy
        let base = match &self.kind {
            SurfaceKind::BSpline(s) => s.create_mirror_surface(mirror_plane)?,
            SurfaceKind::ProceduralBlend(pb) => {
                let s = pb.net();
                s.create_mirror_surface(mirror_plane)?
            }
            SurfaceKind::BallPatch(bp) => {
                let s = bp.net();
                s.create_mirror_surface(mirror_plane)?
            }
            SurfaceKind::Plane(s) => {
                if s.base().gw_nurb().is_some() {
                    s.base().create_mirror_surface(mirror_plane)?
                } else {
                    let mut c = s.copy();
                    c.make_nurb()?;
                    c.base().create_mirror_surface(mirror_plane)?
                }
            }
            SurfaceKind::SurfOfRevolution(s) => {
                if s.base().gw_nurb().is_some() {
                    s.base().create_mirror_surface(mirror_plane)?
                } else {
                    let mut c = s.copy();
                    c.make_nurb(k)?;
                    c.base().create_mirror_surface(mirror_plane)?
                }
            }
            SurfaceKind::Cone(s) => {
                if s.rev().base().gw_nurb().is_some() {
                    s.rev().base().create_mirror_surface(mirror_plane)?
                } else {
                    let mut c = s.as_ref().clone();
                    c.make_nurb(k)?;
                    c.rev().base().create_mirror_surface(mirror_plane)?
                }
            }
            SurfaceKind::Sphere(s) => {
                if s.base().base().gw_nurb().is_some() {
                    s.base().base().create_mirror_surface(mirror_plane)?
                } else {
                    let mut c = s.copy();
                    c.make_nurb(k)?;
                    c.base().base().create_mirror_surface(mirror_plane)?
                }
            }
            SurfaceKind::Torus(s) => {
                if s.base().base().gw_nurb().is_some() {
                    s.base().base().create_mirror_surface(mirror_plane)?
                } else {
                    let mut c = s.copy();
                    c.make_nurb(k)?;
                    c.base().base().create_mirror_surface(mirror_plane)?
                }
            }
            SurfaceKind::SurfOfExtrusion(s) => {
                if s.base().gw_nurb().is_some() {
                    s.base().create_mirror_surface(mirror_plane)?
                } else {
                    let mut c = s.copy()?;
                    c.make_nurb(k)?;
                    c.base().create_mirror_surface(mirror_plane)?
                }
            }
            SurfaceKind::OffsetSurface(s) => {
                return s.create_mirror_surface(k, mirror_plane).map(Self::from);
            }
            SurfaceKind::SrfInVolume(s) => {
                return s.create_mirror_surface(k, mirror_plane).map(Self::from);
            }
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) => {
                // SmSurface::CreateMirrorSurface: SE(SM_ERR)
                return Err(SolidError::surface(
                    OP_MIRROR,
                    SurfaceFailure::UnsupportedSurfaceKind,
                ));
            }
        };
        Ok(Self::from(base))
    }

    /// Not upstream (#29960): the domain [`Surface::evaluate`] clamps `uv` into, kind by kind
    /// as it dispatches: past it the point and partials are those on its boundary. `None`
    /// where the evaluation takes `uv` as given (out-of-bounds evaluation enabled, a
    /// power-basis B-spline) or where the kind does not say (an offset surface, a STEP
    /// surface, a surface in a volume).
    ///
    /// # Errors
    ///
    /// Those of making a lazy kind's NURB.
    fn evaluation_domain(&self, k: &Kernel) -> Result<Option<Extent2d>> {
        Ok(match self.kind_with_nurb(k)? {
            SurfaceKind::BSpline(s) => s.evaluation_domain(),
            SurfaceKind::BallPatch(s) => s.net().evaluation_domain(),
            SurfaceKind::ProceduralBlend(s) => s.evaluation_domain(k),
            SurfaceKind::CurveBounded(s) => s.basis().evaluation_domain(k)?,
            SurfaceKind::Plane(s) => s.evaluation_domain(),
            SurfaceKind::Cone(s) => s.rev().base().evaluation_domain(),
            SurfaceKind::SurfOfRevolution(s) => s.base().evaluation_domain(),
            SurfaceKind::SurfOfExtrusion(_) => {
                self.extrusion_base_with_nurb(k)?.evaluation_domain()
            }
            SurfaceKind::Sphere(s) => s.base().base().evaluation_domain(),
            SurfaceKind::Torus(s) => s.base().base().evaluation_domain(),
            SurfaceKind::Step(_) | SurfaceKind::SrfInVolume(_) | SurfaceKind::OffsetSurface(_) => {
                None
            }
        })
    }

    /// The largest domain the analytic form allows (`GetMaxAnalyticDomain`).
    ///
    /// # Errors
    ///
    /// Those of the kind's override.
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d> {
        match self.kind() {
            SurfaceKind::BSpline(s) => s.max_analytic_domain(k),
            // SmBSplineSurface::GetMaxAnalyticDomain run for the blend: its IsPlanar takes
            // the blend's own box, its IsClosed the definition's points
            SurfaceKind::ProceduralBlend(pb) => {
                let net = pb.net();
                let mut dom = net.natural_uv_domain();
                if self.is_planar(k, EFF_ZERO)?.is_planar {
                    dom.expand_relative(100.0);
                    return Ok(dom);
                }
                let closed = |dir| -> Result<bool> {
                    Ok(crate::surface::surface::p7::base_is_closed(
                        k, self, &dom, dir, None, false,
                    )?
                    .0)
                };
                let mut u_dom = dom.u_interval();
                if !closed(SurfParamType::U)? {
                    crate::nurbs::b_spline_surface::p2::expand_by_degree(
                        &mut u_dom,
                        net.degree(SurfParamType::U),
                    );
                }
                let mut v_dom = dom.v_interval();
                if !closed(SurfParamType::V)? {
                    crate::nurbs::b_spline_surface::p2::expand_by_degree(
                        &mut v_dom,
                        net.degree(SurfParamType::V),
                    );
                }
                Ok(Extent2d::from_bounds(
                    u_dom.min(),
                    v_dom.min(),
                    u_dom.max(),
                    v_dom.max(),
                ))
            }
            SurfaceKind::BallPatch(s) => s.net().max_analytic_domain(k),
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) => Ok(base_max_analytic_domain()),
            SurfaceKind::SrfInVolume(s) => s.max_analytic_domain(k),
            SurfaceKind::Plane(s) => Ok(s.max_analytic_domain()),
            SurfaceKind::Cone(s) => s.max_analytic_domain(k),
            SurfaceKind::Sphere(s) => Ok(s.max_analytic_domain()),
            SurfaceKind::Torus(s) => Ok(s.max_analytic_domain()),
            SurfaceKind::SurfOfRevolution(s) => s.max_analytic_domain(k),
            SurfaceKind::SurfOfExtrusion(s) => s.max_analytic_domain(k),
            SurfaceKind::OffsetSurface(s) => s.max_analytic_domain(k),
        }
    }

    /// Whether the surface is bilinear (`IsBilinear`).
    #[must_use]
    fn is_bilinear(&self, k: &Kernel) -> bool {
        match self.kind() {
            SurfaceKind::BSpline(s) => s.is_bilinear(),
            SurfaceKind::ProceduralBlend(pb) => {
                let s = pb.net();
                s.is_bilinear()
            }
            SurfaceKind::BallPatch(bp) => {
                let s = bp.net();
                s.is_bilinear()
            }
            SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => base_is_bilinear(),
            SurfaceKind::Plane(s) => s.base_for_query().is_bilinear(),
            SurfaceKind::Cone(s) => s.rev().base().is_bilinear(),
            SurfaceKind::SurfOfRevolution(s) => s.base().is_bilinear(),
            // (GetNumberControlPoints makes a missing NURB)
            SurfaceKind::SurfOfExtrusion(s) => {
                s.base_with_nurb_or_base(k).is_ok_and(|b| b.is_bilinear())
            }
            SurfaceKind::Sphere(s) => s.base().base().is_bilinear(),
            SurfaceKind::Torus(s) => s.base().base().is_bilinear(),
        }
    }

    /// Whether the surface is a sweep parallel to `vector` (`IsParallelToVector`).
    ///
    /// # Errors
    ///
    /// Those of the kind's override.
    fn is_parallel_to_vector(&self, k: &Kernel, vector: Vec3) -> Result<bool> {
        let bspline = match self.kind() {
            SurfaceKind::BSpline(s) => s,
            SurfaceKind::ProceduralBlend(pb) => {
                let s = pb.net();
                s
            }
            SurfaceKind::BallPatch(bp) => {
                let s = bp.net();
                s
            }
            SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => return Ok(base_is_parallel_to_vector()),
            SurfaceKind::Plane(s) => return Ok(s.is_parallel_to_vector(vector)),
            // (not a plane: the SmBSplineSurface net test)
            SurfaceKind::Cone(s) => s.rev().base(),
            SurfaceKind::SurfOfRevolution(s) => s.base(),
            SurfaceKind::SurfOfExtrusion(s) => {
                let b = s.base_with_nurb_or_base(k)?;
                return b.is_parallel_to_vector(vector);
            }
            SurfaceKind::Sphere(s) => s.base().base(),
            SurfaceKind::Torus(s) => s.base().base(),
        };
        bspline.is_parallel_to_vector(vector)
    }

    /// `uv` of the STEP parameterisation in the NURBS parameterisation
    /// (`ConvertUVFromSTEPToNURBS`: the cone's, sphere's, torus's or surface of revolution's
    /// override, the surface in volume's (its base surface's), else the base default,
    /// the identity).
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::convert_uv_from_step_to_nurbs`].
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2> {
        match self.kind_with_nurb(k)? {
            SurfaceKind::Cone(s) => s.convert_uv_from_step_to_nurbs(k, step_uv),
            SurfaceKind::Sphere(s) => s.convert_uv_from_step_to_nurbs(k, step_uv),
            SurfaceKind::Torus(s) => s.convert_uv_from_step_to_nurbs(k, step_uv),
            // SmSrfInVolume forwards to its base surface
            SurfaceKind::SrfInVolume(s) => s.convert_uv_from_step_to_nurbs(k, step_uv),
            SurfaceKind::SurfOfRevolution(s) => s.convert_uv_from_step_to_nurbs(k, step_uv),
            // (GetNaturalUVDomain makes a missing NURB)
            SurfaceKind::SurfOfExtrusion(s) => s.convert_uv_from_step_to_nurbs(k, step_uv),
            _ => Ok(base_convert_uv(step_uv)),
        }
    }

    /// `uv` of the NURBS parameterisation in the STEP parameterisation
    /// (`ConvertUVFromNURBSToSTEP`: the cone's, sphere's, torus's or surface of revolution's
    /// override, the surface in volume's (its base surface's), else the base default,
    /// the identity).
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::convert_uv_from_nurbs_to_step`].
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2> {
        match self.kind_with_nurb(k)? {
            SurfaceKind::Cone(s) => s.convert_uv_from_nurbs_to_step(k, nurbs_uv),
            SurfaceKind::Sphere(s) => s.convert_uv_from_nurbs_to_step(k, nurbs_uv),
            SurfaceKind::Torus(s) => s.convert_uv_from_nurbs_to_step(k, nurbs_uv),
            // SmSrfInVolume forwards to its base surface
            SurfaceKind::SrfInVolume(s) => s.convert_uv_from_nurbs_to_step(k, nurbs_uv),
            SurfaceKind::SurfOfRevolution(s) => s.convert_uv_from_nurbs_to_step(k, nurbs_uv),
            // (GetNaturalUVDomain makes a missing NURB)
            SurfaceKind::SurfOfExtrusion(s) => s.convert_uv_from_nurbs_to_step(k, nurbs_uv),
            _ => Ok(base_convert_uv(nurbs_uv)),
        }
    }

    /// [`Self::convert_uv_from_nurbs_to_step`] with whether the analytic conversion is
    /// exact: `false` where a polar converter could only solve numerically, so its angle
    /// is not a closed form's. The other kinds are their exact base maps.
    ///
    /// # Errors
    ///
    /// Those of [`Self::convert_uv_from_nurbs_to_step`].
    fn convert_uv_from_nurbs_to_step_exact(
        &self,
        k: &Kernel,
        nurbs_uv: Point2,
    ) -> Result<(Point2, bool)> {
        match self.kind_with_nurb(k)? {
            SurfaceKind::Cone(s) => s.convert_uv_from_nurbs_to_step_exact(k, nurbs_uv),
            SurfaceKind::Sphere(s) => s.convert_uv_from_nurbs_to_step_exact(k, nurbs_uv),
            SurfaceKind::Torus(s) => s.convert_uv_from_nurbs_to_step_exact(k, nurbs_uv),
            _ => Ok((self.convert_uv_from_nurbs_to_step(k, nurbs_uv)?, true)),
        }
    }

    /// [`Surface::step_inversion`] whose `GlobalPointSolve` runs under the caller's
    /// face context (`context`: the solve context and this surface's handle in it), so
    /// a face-owned surface's solutions are classified against the face's trims
    /// (upstream reaches the face through `GetFace()`). The B-spline and plane kinds
    /// (`SmBSplineSurface::STEPInversion`) take the context; the other kinds' overrides
    /// run as [`Surface::step_inversion`].
    ///
    /// # Errors
    ///
    /// As [`Surface::step_inversion`], with those of the context.
    fn step_inversion_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
        context: (&mut dyn SurfaceSolveContext<O>, Option<O>),
    ) -> Result<(Point2, LocationType)> {
        match self.kind() {
            SurfaceKind::BSpline(s) => s.step_inversion_on_with_context(
                k,
                self,
                anal_domain,
                point_on_surf,
                tol_3d,
                uv_guess,
                context,
            ),
            SurfaceKind::Plane(s) => s.base().step_inversion_on_with_context(
                k,
                self,
                anal_domain,
                point_on_surf,
                tol_3d,
                uv_guess,
                context,
            ),
            // (the fork's SmProceduralBlend inherits SmBSplineSurface::STEPInversion: the
            // net's, solving through the blend's virtual point solvers in the face's
            // context)
            SurfaceKind::ProceduralBlend(pb) => pb.net().step_inversion_on_with_context(
                k,
                self,
                anal_domain,
                point_on_surf,
                tol_3d,
                uv_guess,
                context,
            ),
            // (the fork's SmBallPatch inherits it too: the net's)
            SurfaceKind::BallPatch(bp) => bp.net().step_inversion_on_with_context(
                k,
                self,
                anal_domain,
                point_on_surf,
                tol_3d,
                uv_guess,
                context,
            ),
            _ => self.step_inversion(k, anal_domain, point_on_surf, tol_3d, uv_guess),
        }
    }

    /// The parameter of `point_on_surf` in `anal_domain` and its location
    /// (`STEPInversion`).
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`).
    fn step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)> {
        match self.kind_with_nurb(k)? {
            SurfaceKind::BSpline(s) => {
                s.step_inversion_on(k, self, anal_domain, point_on_surf, tol_3d, uv_guess)
            }
            SurfaceKind::ProceduralBlend(pb) => {
                let s = pb.net();
                {
                    s.step_inversion_on(k, self, anal_domain, point_on_surf, tol_3d, uv_guess)
                }
            }
            SurfaceKind::BallPatch(bp) => {
                let s = bp.net();
                {
                    s.step_inversion_on(k, self, anal_domain, point_on_surf, tol_3d, uv_guess)
                }
            }
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) => base_step_inversion(),
            SurfaceKind::OffsetSurface(s) => {
                s.step_inversion(k, anal_domain, point_on_surf, tol_3d, uv_guess)
            }
            SurfaceKind::SrfInVolume(s) => s.step_inversion(k, anal_domain, point_on_surf, tol_3d),
            // SmBSplineSurface::STEPInversion solves on the plane through the virtual
            // point solvers
            SurfaceKind::Plane(s) => {
                s.base()
                    .step_inversion_on(k, self, anal_domain, point_on_surf, tol_3d, uv_guess)
            }
            // SmCone::STEPInversion ignores crAnalDomain: it inverts over its own
            // m_vAnalUVDomain (only the non-planar generator branch reads the domain)
            SurfaceKind::Cone(s) => s
                .step_inversion(k, point_on_surf, tol_3d, uv_guess)
                .map_err(|e| {
                    // the fork (dfc7cb6): off the generator is an answer, the miss its
                    // cause (as the surface of revolution's own inversion)
                    if crate::surface::surf_of_revolution::p2::is_off_generator(&e) {
                        Failure::new(
                            "surface::surface::Surface::step_inversion",
                            SurfaceFailure::PointOffSurface,
                        )
                        .caused_by(e)
                        .into_error()
                    } else {
                        e
                    }
                })
                .and_then(|r| {
                    if r.inside {
                        Ok((r.uv, r.location))
                    } else {
                        // the fork (dfc7cb6): outside the sweep is an answer
                        Err(SolidError::surface(
                            "surface::surface::Surface::step_inversion",
                            SurfaceFailure::PointOutsideSweep,
                        ))
                    }
                }),
            SurfaceKind::SurfOfRevolution(s) => {
                s.step_inversion(k, anal_domain, point_on_surf, tol_3d, uv_guess)
            }
            SurfaceKind::SurfOfExtrusion(s) => {
                s.step_inversion(k, anal_domain, point_on_surf, tol_3d, uv_guess)
            }
            // SmSphere::STEPInversion: SM_ERR for a point off the sphere
            SurfaceKind::Sphere(s) => {
                let r = s.step_inversion(anal_domain, point_on_surf, tol_3d, uv_guess);
                if r.on_surface {
                    Ok((r.uv, r.location))
                } else if r.answered {
                    // the fork (dfc7cb6): a point off the sphere is an answer
                    Err(SolidError::surface(
                        "surface::surface::Surface::step_inversion",
                        SurfaceFailure::PointOffSurface,
                    ))
                } else {
                    Err(SolidError::surface(
                        "surface::surface::Surface::step_inversion",
                        SurfaceFailure::InversionNotAnswered,
                    ))
                }
            }
            // the inherited SmSurfOfRevolution::STEPInversion: with a planar generator
            // it makes no virtual call
            SurfaceKind::Torus(s) if s.base().planar_generator => {
                s.base()
                    .step_inversion(k, anal_domain, point_on_surf, tol_3d, uv_guess)
            }
            // a torus record read with a non-planar generator flag: the inherited
            // general-solver branch converts through the torus's virtual
            // ConvertUVFromSTEPToNURBS / ConvertUVFromNURBSToSTEP
            SurfaceKind::Torus(s) => {
                let r = s.base().step_inversion_non_planar(
                    k,
                    anal_domain,
                    point_on_surf,
                    tol_3d,
                    uv_guess,
                    Some(self),
                    |uv| s.convert_uv_from_step_to_nurbs(k, uv),
                    |uv| s.convert_uv_from_nurbs_to_step(k, uv),
                )?;
                Ok((r.uv, r.location))
            }
        }
    }

    /// Not upstream (#2578): the STEP parameters of `point_on_surf` and its location,
    /// like [`Self::step_inversion`] but without the surface's domain, for a caller that
    /// is about to set it (a face's STEP window,
    /// [`crate::surface::step_window::face_window`], whose result
    /// [`Self::adjust_step_uv_domain`] takes). The analytic kinds invert in closed form
    /// wherever the point is: a plane's projection
    /// ([`Plane::project_point_to_uv_domain`]), a sphere's angles
    /// ([`Sphere::step_inversion`] classified over its maximum analytic domain), and
    /// the cone's, the torus's and the surface of revolution's sweep angle and
    /// generator inversion ([`SurfOfRevolution::step_inversion_unbounded`]). The other
    /// kinds, and those analytic kinds whose generator is not planar, search their
    /// maximum analytic domain ([`Self::step_inversion`] over
    /// [`Self::max_analytic_domain`]).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NOT_WITHIN_TOLERANCE` for a point farther than `tol_3d` from a plane,
    /// sphere, cone, torus or surface of revolution; those of the kinds' inversions and
    /// of [`Self::max_analytic_domain`].
    fn step_inversion_unbounded(
        &self,
        k: &Kernel,
        point_on_surf: Point3,
        tol_3d: f64,
    ) -> Result<(Point2, LocationType)> {
        const OP: &str = "surface::surface::Surface::step_inversion_unbounded";
        match self.kind() {
            SurfaceKind::Plane(s) => {
                let normal = s.position().z_axis();
                if (point_on_surf - s.position().origin()).dot(normal).abs() > tol_3d {
                    return Err(crate::surface::surf_of_revolution::p2::not_within_tolerance(OP));
                }
                Ok((
                    s.project_point_to_uv_domain(point_on_surf),
                    LocationType::Interior,
                ))
            }
            SurfaceKind::Sphere(s) => {
                let r = s.step_inversion(&s.max_analytic_domain(), point_on_surf, tol_3d, None);
                if r.on_surface {
                    Ok((r.uv, r.location))
                } else {
                    Err(crate::surface::surf_of_revolution::p2::not_within_tolerance(OP))
                }
            }
            SurfaceKind::Cone(s) => s.step_inversion_unbounded(k, point_on_surf, tol_3d),
            // (a torus read with a non-planar generator inverts through its own
            // conversions: the general branch below)
            SurfaceKind::Torus(s) if s.base().planar_generator => {
                s.base().step_inversion_unbounded(k, point_on_surf, tol_3d)
            }
            SurfaceKind::SurfOfRevolution(s) => {
                s.step_inversion_unbounded(k, point_on_surf, tol_3d)
            }
            _ => {
                let domain = self.max_analytic_domain(k)?;
                self.step_inversion(k, &domain, point_on_surf, tol_3d, None)
            }
        }
    }

    /// Sets the domain from a STEP domain and rebuilds the NURB
    /// (`AdjustSTEPUVDomain`).
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`).
    fn adjust_step_uv_domain(
        &mut self,
        k: &Kernel,
        new_step_uv_domain: &Extent2d,
    ) -> Result<()> {
        self.take_made_kind_for_edit();
        self.boundary_memo = BoundaryMemo::new();
        self.singularities_memo = SingularitiesMemo::new();
        self.continuity_memo = ContinuityMemo::new();
        match &mut self.kind {
            SurfaceKind::BSpline(s) => s.adjust_step_uv_domain(new_step_uv_domain),
            SurfaceKind::ProceduralBlend(pb) => {
                let s = pb.net_mut();
                s.adjust_step_uv_domain(new_step_uv_domain)
            }
            SurfaceKind::BallPatch(bp) => bp.net_mut().adjust_step_uv_domain(new_step_uv_domain),
            SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => base_adjust_step_uv_domain(),
            SurfaceKind::Plane(s) => s.adjust_step_uv_domain(new_step_uv_domain),
            SurfaceKind::Cone(s) => s.adjust_step_uv_domain(k, new_step_uv_domain),
            SurfaceKind::Sphere(s) => s.adjust_step_uv_domain(k, new_step_uv_domain),
            SurfaceKind::Torus(s) => s.adjust_step_uv_domain(k, new_step_uv_domain),
            SurfaceKind::SurfOfRevolution(s) => s.adjust_step_uv_domain(k, new_step_uv_domain),
            SurfaceKind::SurfOfExtrusion(s) => s.adjust_step_uv_domain(k, new_step_uv_domain),
        }
    }

    /// Maps the domain onto `new_domain` (`Reparameterize`).
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`).
    fn reparameterize(&mut self, k: &Kernel, new_domain: &Extent2d) -> Result<()> {
        // (#2485, #2572) a kept map follows the net's affine reparametrisation
        let before = self.kept_map_domain(k)?;
        self.reparameterize_kind(k, new_domain)?;
        if let (Some(round), Some(d)) = (self.kept_map_mut(), before) {
            for (u, old, new) in [
                (true, d.u_interval(), new_domain.u_interval()),
                (false, d.v_interval(), new_domain.v_interval()),
            ] {
                let beta = (old.max() - old.min()) / (new.max() - new.min());
                round.reparametrize_map(u, old.min() - new.min() * beta, beta);
            }
        }
        Ok(())
    }

    /// [`Surface::reparameterize`] of the kind alone.
    fn reparameterize_kind(&mut self, k: &Kernel, new_domain: &Extent2d) -> Result<()> {
        self.take_made_kind_for_edit();
        self.boundary_memo = BoundaryMemo::new();
        self.singularities_memo = SingularitiesMemo::new();
        self.continuity_memo = ContinuityMemo::new();
        match &mut self.kind {
            SurfaceKind::BSpline(s) => s.reparameterize(new_domain),
            SurfaceKind::ProceduralBlend(s) => s.reparameterize(new_domain),
            SurfaceKind::BallPatch(s) => s.net_mut().reparameterize(new_domain),
            SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => base_edit(),
            SurfaceKind::Plane(s) => s.reparameterize(new_domain),
            // the inherited SmSurfOfRevolution::Reparameterize with the cone's iso curves
            SurfaceKind::Cone(s) => s.reparameterize(k, new_domain),
            SurfaceKind::Sphere(s) => s.reparameterize(k, new_domain),
            SurfaceKind::Torus(s) => s.reparameterize(k, new_domain),
            SurfaceKind::SurfOfRevolution(s) => s.reparameterize(k, new_domain),
            SurfaceKind::SurfOfExtrusion(s) => s.reparameterize(k, new_domain),
        }
    }

    /// Swaps the `u` and `v` directions (`SwapUV`; a cone, sphere, torus or surface of
    /// revolution keeps its definition with its swap flag flipped and its polar converter
    /// made again on the transposed net, WR-701; a net the converter refuses fails the swap
    /// with the surface unchanged).
    ///
    /// Notifies nobody: `Surface::swap_uv_notifying` sends the edit notifications.
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`).
    fn swap_uv(&mut self, k: &Kernel) -> Result<()> {
        self.swap_uv_notifying(k, &mut |_, _, _| Ok(()))
    }

    /// [`Surface::swap_uv`] with upstream's edit notifications: each B-spline swap's
    /// `SetCanonical` (every kind built on `SmBSplineSurface`) and `SmSrfInVolume::SwapUV`
    /// send `Notify(SM_NO_PRE_EDIT` / `SM_NO_POST_EDIT, this, SM_NO_GET_OWNER(this),
    /// NULL)` on the edited surface; an offset surface notifies through its extended
    /// and base surfaces. Each goes first through `SmSurface::Notify`, whose
    /// `SM_NO_PRE_EDIT` deletes that surface's trimmed surface cache (one in use stays
    /// with its caller), then to `notify` with the edited surface's identity slot and
    /// type code (`SmAObject::Notify`, the caller's).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::swap_uv`] and of `notify`.
    fn swap_uv_notifying(
        &mut self,
        k: &Kernel,
        notify: &mut SurfaceEditNotify<'_>,
    ) -> Result<()> {
        self.swap_uv_kind_notifying(k, notify)?;
        // (#2485, #2572) a kept map follows the swap
        if let Some(kept) = self.kept_map_mut() {
            kept.swap_map();
        }
        Ok(())
    }

    /// [`Surface::swap_uv_notifying`] of the kind alone.
    fn swap_uv_kind_notifying(
        &mut self,
        k: &Kernel,
        notify: &mut SurfaceEditNotify<'_>,
    ) -> Result<()> {
        self.take_made_kind_for_edit();
        self.boundary_memo = BoundaryMemo::new();
        self.singularities_memo = SingularitiesMemo::new();
        self.continuity_memo = ContinuityMemo::new();
        let type_code = self.type_code();
        let Self {
            kind,
            notify_identity: slot,
            cache_slot,
            ..
        } = self;
        // SetCanonical's (or SmSrfInVolume's) Notify of this surface
        // (the arms that notify more than this surface's SetCanonical do not use it)
        let mut own = |op| edit_notify(cache_slot, slot, type_code, notify, op);
        match kind {
            SurfaceKind::BSpline(s) => s.swap_uv_notifying(&mut own),
            // SmBSplineSurface::SwapUV toggles SmProceduralBlend::ToggleSwapUVBit, and
            // back when SetCanonical fails
            SurfaceKind::ProceduralBlend(s) => {
                s.toggle_swap_uv_bit();
                let status = s.net_mut().swap_uv_notifying(&mut own);
                if status.is_err() {
                    s.toggle_swap_uv_bit();
                }
                status
            }
            // (the fork's SmBallPatch inherits SmBSplineSurface::SwapUV: the sphere stays)
            SurfaceKind::BallPatch(s) => s.net_mut().swap_uv_notifying(&mut own),
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) => base_edit(),
            SurfaceKind::SrfInVolume(s) => {
                // check input - Can not swap UV on an unowned surface
                let base = s.owned_surface_mut()?;
                edit_notify(
                    cache_slot,
                    slot,
                    type_code,
                    notify,
                    NotifyOperation::PreEdit,
                )?;
                // base surface Swap
                base.swap_uv_notifying(k, notify)?;
                edit_notify(
                    cache_slot,
                    slot,
                    type_code,
                    notify,
                    NotifyOperation::PostEdit,
                )
            }
            SurfaceKind::Plane(s) => s.swap_uv_notifying(&mut own),
            // A cone, sphere, torus or surface of revolution keeps its definition (WR-701, the
            // fork's 0c00de7 `SwapUVDefinition`): the swap bit and the transposed net, and the
            // polar converter made again on that net. The swap is made on a copy first, so a
            // net the converter refuses leaves the surface as it was, with nothing notified;
            // then the surface itself is swapped with its notifications and takes the copy.
            // The copy is exact, as `clone_kind_exact`'s: the B-spline objects as they are
            // (`Clone` fixes their knots up).
            SurfaceKind::Cone(s) => {
                let mut swapped = s.clone();
                swapped.rev = s.rev().clone_exact();
                swapped.rev.toggle_swap_uv_bit();
                swapped.base_mut().swap_uv()?;
                swapped.rebuild_cone_polar_converter(k)?;
                s.base_mut().swap_uv_notifying(&mut own)?;
                *s = swapped;
                Ok(())
            }
            SurfaceKind::Sphere(s) => {
                let mut swapped = s.clone();
                swapped.base = s.base().clone_exact();
                swapped.base.toggle_swap_uv_bit();
                swapped.base.base_mut().swap_uv()?;
                swapped.rebuild_polar_converter(k)?;
                s.base.base_mut().swap_uv_notifying(&mut own)?;
                *s = swapped;
                Ok(())
            }
            SurfaceKind::Torus(s) => {
                let mut swapped = s.clone();
                swapped.base = s.base().clone_exact();
                swapped.inside_out = s.inside_out;
                swapped.base.toggle_swap_uv_bit();
                swapped.base.base_mut().swap_uv()?;
                swapped.rebuild_polar_converter(k)?;
                s.base.base_mut().swap_uv_notifying(&mut own)?;
                *s = swapped;
                Ok(())
            }
            SurfaceKind::SurfOfRevolution(s) => {
                // the stored NURB stands for GetOrCreateGwNurbPointer, as in `reverse`
                let mut swapped = Box::new(s.clone_exact());
                swapped.toggle_swap_uv_bit();
                swapped.base_mut().swap_uv()?;
                swapped.rebuild_polar_converter(k, &SurfOfRevolution::own_sweep_iso)?;
                s.base_mut().swap_uv_notifying(&mut own)?;
                *s = swapped;
                Ok(())
            }
            SurfaceKind::SurfOfExtrusion(s) => {
                // SmBSplineSurface::SwapUV: GetCanonical's GetOrCreateGwNurbPointer (the
                // extrusion's MakeNurb when missing, status ignored), the extrusion's
                // ToggleSwapUVBit before SetCanonical's notifications (restored on
                // failure) and the NURB swap (its RebuildSTEPFromNURBParameters is the
                // base's: no work)
                if s.base().gw_nurb().is_none() {
                    ignore_status(s.make_nurb(k))?;
                }
                s.toggle_swap_uv_bit();
                let status = s.base_mut().swap_uv_notifying(&mut own);
                if status.is_err() {
                    s.toggle_swap_uv_bit();
                }
                status
            }
            SurfaceKind::OffsetSurface(s) => s.swap_uv_notifying(k, notify),
        }
    }

    /// Trims to `trim_domain`, which may be snapped to knots (`TrimWithDomain`).
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`).
    fn trim_with_domain(&mut self, k: &Kernel, trim_domain: &mut Extent2d) -> Result<()> {
        self.trim_with_domain_with(k, trim_domain, TrimOptions::default())
    }

    /// [`Surface::trim_with_domain`] with [`TrimOptions`] (not upstream,
    /// tangency-labs/solidcore#472). Only a plain B-spline surface reads them
    /// ([`BSplineSurface::trim_with_domain_with`]); the other kinds trim as
    /// [`Surface::trim_with_domain`]. The default options are upstream's.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::trim_with_domain`].
    fn trim_with_domain_with(
        &mut self,
        k: &Kernel,
        trim_domain: &mut Extent2d,
        options: TrimOptions,
    ) -> Result<()> {
        self.take_made_kind_for_edit();
        self.boundary_memo = BoundaryMemo::new();
        self.singularities_memo = SingularitiesMemo::new();
        self.continuity_memo = ContinuityMemo::new();
        match &mut self.kind {
            SurfaceKind::BSpline(s) => s.trim_with_domain_with(trim_domain, options),
            SurfaceKind::ProceduralBlend(pb) => {
                let s = pb.net_mut();
                s.trim_with_domain_with(trim_domain, options)
            }
            SurfaceKind::BallPatch(bp) => bp.net_mut().trim_with_domain_with(trim_domain, options),
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) => base_edit(),
            SurfaceKind::OffsetSurface(s) => s.trim_with_domain(k, trim_domain),
            SurfaceKind::SrfInVolume(s) => s.trim_with_domain(k, trim_domain),
            SurfaceKind::Plane(s) => s.trim_with_domain(trim_domain),
            SurfaceKind::Cone(s) => s.trim_with_domain(k, trim_domain),
            SurfaceKind::Sphere(s) => s.trim_with_domain(k, trim_domain),
            SurfaceKind::Torus(s) => s.trim_with_domain(k, trim_domain),
            SurfaceKind::SurfOfRevolution(s) => s.trim_with_domain(k, trim_domain),
            SurfaceKind::SurfOfExtrusion(s) => s.trim_with_domain(k, trim_domain),
        }
    }

    /// Not upstream (WR-700, the fork's tangency-labs/smlib@6f811b8,
    /// `SmSurface::TrimKeepsParameterization`): whether [`Surface::trim_with_domain`] to
    /// `trim_domain` keeps this surface's parameterization by its kind's construction:
    /// every `(u, v)` of the trimmed domain evaluates to the point it did, so a face's
    /// trim curves still lie on it. A B-spline surface's trim extracts the patch by knot
    /// insertion (true); a cone, sphere, torus or surface of revolution answers
    /// [`SurfOfRevolution::trim_keeps_parameterization`] on its `GetNaturalUVDomain`; a
    /// plane, a surface of extrusion and every other kind answer false.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::natural_uv_domain_with_nurb`].
    fn trim_keeps_parameterization(&self, k: &Kernel, trim_domain: &Extent2d) -> Result<bool> {
        let rev = match self.kind() {
            // (the fork's SmProceduralBlend inherits SmBSplineSurface's TRUE: a trim
            // extracts the net's patch and leaves the map, so every point stays)
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_) => return Ok(true),
            SurfaceKind::Cone(s) => s.rev(),
            SurfaceKind::Sphere(s) => s.base(),
            SurfaceKind::Torus(s) => s.base(),
            SurfaceKind::SurfOfRevolution(s) => s,
            SurfaceKind::Plane(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => return Ok(false),
        };
        let natural = self.natural_uv_domain_with_nurb(k)?;
        Ok(rev.trim_keeps_parameterization(&natural, trim_domain))
    }

    /// Reads a surface of type `surface_type` (`ReadFromDB`, a virtual static
    /// dispatching on the type).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a type that is not a surface; [`SolidError::Unported`] for the
    /// surface types not ported yet; those of the type's reader.
    fn read_from_db(
        k: &Kernel,
        surface_type: i64,
        db: &mut DatabaseReader,
        version: u64,
    ) -> Result<Self> {
        db.enter_nested(OP_READ)?;
        let result = Self::read_from_db_body(k, surface_type, db, version);
        db.leave_nested();
        result
    }

    fn read_from_db_body(
        k: &Kernel,
        surface_type: i64,
        db: &mut DatabaseReader,
        version: u64,
    ) -> Result<Self> {
        // pass the call along to the appropriate derived type
        match surface_type {
            B_SPLINE_SURFACE_TYPE => Ok(Self::from(BSplineSurface::read_from_db(db, version)?)),
            PLANE_TYPE => Ok(Self::from(Plane::read_from_db(db, version)?)),
            SURF_OF_EXTRUSION_TYPE => {
                Ok(Self::from(SurfOfExtrusion::read_from_db(k, db, version)?))
            }
            SURF_OF_REVOLUTION_TYPE => {
                Ok(Self::from(SurfOfRevolution::read_from_db(k, db, version)?))
            }
            CONE_TYPE | CYLINDER_TYPE => Ok(Self::from(Cone::read_from_db(
                k,
                db,
                version,
                surface_type == CYLINDER_TYPE,
            )?)),
            SPHERE_TYPE => Ok(Self::from(Sphere::read_from_db(k, db, version)?)),
            TORUS_TYPE => Ok(Self::from(Torus::read_from_db(k, db, version)?)),
            CURVE_BOUNDED_SURFACE_TYPE => Ok(Self::from(CurveBoundedSurface::read_from_db(
                k, db, version,
            )?)),
            OFFSET_SURFACE_TYPE => Ok(Self::from(OffsetSurface::read_from_db(k, db, version)?)),
            SRF_IN_VOLUME_TYPE => Ok(Self::from(SrfInVolume::read_from_db(k, db, version)?)),
            STEP_SURFACE_TYPE => Ok(Self::from(StepSurface::read_from_db(k, db, version)?)),
            // the fork's SmProceduralBlend (014f66f), which the pinned reader refuses
            PROCEDURAL_BLEND_TYPE => Ok(Self::from(ProceduralBlend::read_from_db(k, db, version)?)),
            // the fork's SmBallPatch (f8e6709), which the pinned reader refuses
            BALL_PATCH_TYPE => Ok(Self::from(BallPatch::read_from_db(db, version)?)),
            code => Err(SolidError::surface(
                OP_READ,
                SurfaceFailure::UnknownSurfaceType { code },
            )),
        }
    }

    /// Splits the curve of `classification` at this surface's natural boundaries and
    /// classifies the pieces (`CurveOnClassify`): the classification is reset to one
    /// interval, its face cleared and its surfaces set to `this` (the handle naming
    /// this surface) and none, then intersected with the natural bounds; an unknown
    /// first start or last end takes its interval's mid classification.
    ///
    /// # Errors
    ///
    /// Those of the reset and of
    /// [`CurveClassification::intersect_natural_bounds`] (`geometry` resolves the
    /// classification's handles); `SM_ERR` for a classification left without
    /// intervals (upstream indexes interval 0 unchecked).
    fn curve_on_classify<O: ClassObject + 'static>(
        &self,
        k: &Kernel,
        this: O,
        geometry: &impl ClassGeometry<O>,
        classification: &mut CurveClassification<O>,
    ) -> Result<()> {
        // init output
        classification.reset(k, &ResetOptions::default())?;
        classification.set_face(None);
        classification.set_surface1(Some(this));
        classification.set_surface2(None);

        // 1. split the ClassificationCurve into classified intervals at natural boundary
        // curve intersections
        classification.intersect_natural_bounds(k, geometry, self, this)?;

        // classify the first Start and the last End from their Mids
        let num_ivls = classification.size();
        if num_ivls == 0 {
            return Err(SolidError::surface(
                OP_CURVE_ON_CLASSIFY,
                SurfaceFailure::ClassificationWithoutIntervals,
            ));
        }
        let start_ivl = classification.at_mut(0)?;
        if start_ivl.start.point_class() == PointClassType::Unknown {
            let (pc, obj) = (start_ivl.mid.point_class(), start_ivl.mid.object());
            start_ivl.start.set_class_object(pc, obj);
        }
        let end_ivl = classification.at_mut(num_ivls - 1)?;
        if end_ivl.end.point_class() == PointClassType::Unknown {
            let (pc, obj) = (end_ivl.mid.point_class(), end_ivl.mid.object());
            end_ivl.end.set_class_object(pc, obj);
        }
        Ok(())
    }
}

/// Not upstream (WR-405, tangency-labs/solidcore#892; the SolidCraft fork's
/// `SmTrimmingTools::JoinTouchingLoops`): joins each loop that touches another loop
/// of its outer loop's set at a vertex into that loop, so the face's boundary passes
/// the vertex twice in one loop. `ordered`, `loop_counts`, `orients` and
/// `outer_loop_counts` are `find_outer_loops`' output (indices into `curves`).
/// Within each set, while a curve of one loop starts (as its loop runs it) where a
/// curve of a later loop starts, the later loop is spliced into the earlier one there:
/// the earlier loop's curves up to that vertex, the later loop's from that vertex
/// round to it again, then the rest of the earlier loop. Each loop keeps its
/// direction; the outer loop stays first. The outputs change only when a loop joins.
///
/// # Errors
///
/// `SM_ERR` when the counts do not match the curves; those of the curve evaluations.
pub fn join_touching_loops(
    k: &Kernel,
    curves: &[Curve],
    ordered: &mut Vec<usize>,
    loop_counts: &mut Vec<usize>,
    orients: &mut Vec<OrientType>,
    outer_loop_counts: &mut Vec<usize>,
    tol_3d: f64,
) -> Result<()> {
    const OP: &str = "surface::surface::join_touching_loops";
    let bad = || {
        SolidError::surface(
            OP,
            SurfaceFailure::Defect {
                why: "the loop counts, orders and orientations do not agree, though the curve \
                      ordering and the outer-loop search built them together",
            },
        )
    };
    // each outer loop's set of loops, each loop its (curve, orientation)s
    let mut sets: Vec<Vec<Vec<(usize, OrientType)>>> = Vec::new();
    let (mut curve, mut lp) = (0usize, 0usize);
    for &loops in outer_loop_counts.iter() {
        let mut set = Vec::new();
        for _ in 0..loops {
            let count = *loop_counts.get(lp).ok_or_else(bad)?;
            lp += 1;
            let mut members = Vec::new();
            for _ in 0..count {
                let index = *ordered.get(curve).ok_or_else(bad)?;
                let orient = *orients.get(curve).ok_or_else(bad)?;
                if curves.get(index).is_none() {
                    return Err(bad());
                }
                members.push((index, orient));
                curve += 1;
            }
            set.push(members);
        }
        sets.push(set);
    }
    if lp != loop_counts.len() || curve != ordered.len() || curve != orients.len() {
        return Err(bad());
    }

    // where a curve starts as its loop runs it: evaluated once, on its first use by the
    // search below (not upstream, which evaluates it again for every pair of loops)
    let mut starts = JoinStarts::new(curves.len());
    // (not upstream) loops whose starts lie farther apart than the tolerance cannot touch:
    // their pairs are passed over without comparing their starts (see `JoinStarts`)
    let skip_tol = join_skip_tolerance(tol_3d);

    let mut joined = false;
    // every join removes a loop, so a set joins at most its loop count less one times
    for set in &mut sets {
        let mut found = true;
        while found {
            found = false;
            let mut join = None;
            // each loop's box of starts, once all of them are known (reset after a join)
            let mut boxes: Vec<Option<LoopStartBox>> = vec![None; set.len()];
            'search: for (aa, loop_a) in set.iter().enumerate() {
                for (bb, loop_b) in set.iter().enumerate().skip(aa + 1) {
                    if let Some(tol) = skip_tol {
                        let box_a = starts.loop_box(&mut boxes, aa, loop_a);
                        let box_b = starts.loop_box(&mut boxes, bb, loop_b);
                        if let (Some(box_a), Some(box_b)) = (box_a, box_b) {
                            if box_a.apart_from(&box_b, tol) {
                                continue;
                            }
                        }
                    }
                    for (ia, &curve_a) in loop_a.iter().enumerate() {
                        let a = starts.start(k, curves, curve_a, bad)?;
                        for (ib, &curve_b) in loop_b.iter().enumerate() {
                            if a.distance(starts.start(k, curves, curve_b, bad)?) >= tol_3d {
                                continue;
                            }
                            join = Some((aa, bb, ia, ib));
                            break 'search;
                        }
                    }
                }
            }
            if let Some((aa, bb, ia, ib)) = join {
                let loop_b = set.remove(bb);
                let loop_a = set.get_mut(aa).ok_or_else(bad)?;
                // loop aa up to the vertex, loop bb round from it, then the rest of aa
                let rest = loop_a.split_off(ia);
                loop_a.extend(loop_b.iter().skip(ib).copied());
                loop_a.extend(loop_b.iter().take(ib).copied());
                loop_a.extend(rest);
                found = true;
                joined = true;
            }
        }
    }
    if !joined {
        return Ok(());
    }

    // set output
    ordered.clear();
    orients.clear();
    loop_counts.clear();
    outer_loop_counts.clear();
    for set in &sets {
        outer_loop_counts.push(set.len());
        for members in set {
            loop_counts.push(members.len());
            for &(index, orient) in members {
                ordered.push(index);
                orients.push(orient);
            }
        }
    }
    Ok(())
}

/// Methods of [`JoinStarts`] that need more than its own crate has.
pub trait JoinStartsInGeometry9: Sized {
    fn start(
        &mut self,
        k: &Kernel,
        curves: &[Curve],
        member: (usize, OrientType),
        bad: impl Fn() -> SolidError,
    ) -> Result<Point3>;
}

impl JoinStartsInGeometry9 for JoinStarts {
    /// Where curve `member.0` starts as its loop runs it (its natural start, or its end
    /// when run backwards), evaluated on first use.
    fn start(
        &mut self,
        k: &Kernel,
        curves: &[Curve],
        member: (usize, OrientType),
        bad: impl Fn() -> SolidError,
    ) -> Result<Point3> {
        if let Some(point) = self.known(member) {
            return Ok(point);
        }
        let (index, orient) = member;
        let c = curves.get(index).ok_or_else(&bad)?;
        let ivl = c.natural_interval();
        let t = if orient == OrientType::Same {
            ivl.min()
        } else {
            ivl.max()
        };
        let point = c.evaluate_point(k, t)?;
        let (index, side) = Self::slot(member);
        if let Some(slot) = self.known.get_mut(index).and_then(|s| s.get_mut(side)) {
            *slot = Some(point);
        }
        Ok(point)
    }
}

/// Methods of [`DerivSurfDefinition`] that need more than its own crate has.
pub trait DerivSurfDefinitionInGeometry9: Sized {
    fn skin_deriv_surface(
        &self,
        k: &Kernel,
        cross_sections: &[BSplineCurve],
        params: &[f64],
        start_rail: &mut BSplineCurve,
        end_rail: Option<&mut BSplineCurve>,
        tolerance: f64,
    ) -> Result<BSplineSurface>;
}

impl DerivSurfDefinitionInGeometry9 for DerivSurfDefinition<'_> {
    /// The derivative surface skinned through `cross_sections` along the rails
    /// (`SkinDerivSurface`): synchronised `u` cross sections at rail parameters
    /// `params`, degree in the sweep direction that of the rails (the larger of the
    /// two), interpolating when `tolerance` is `0`.
    ///
    /// # Errors
    ///
    /// Those of the rail degrees and of [`BSplineSurface::create_skinned_surface`].
    fn skin_deriv_surface(
        &self,
        k: &Kernel,
        cross_sections: &[BSplineCurve],
        params: &[f64],
        start_rail: &mut BSplineCurve,
        end_rail: Option<&mut BSplineCurve>,
        tolerance: f64,
    ) -> Result<BSplineSurface> {
        // CreateSkinnedSurface locals
        let degree = match end_rail.as_deref() {
            Some(e) => {
                let a = start_rail.degree()?;
                let b = e.degree()?;
                if a > b {
                    a
                } else {
                    b
                }
            }
            None => start_rail.degree()?,
        };

        // sweep the set of sample curves to make the derivative surface
        BSplineSurface::create_skinned_surface(
            k,
            cross_sections,
            SkinnedSurfaceOptions {
                synchronized: true,
                cross_section_surf_param: SurfParamType::U,
                approx_tol: tolerance,
                rail1: Some(start_rail),
                rail2: end_rail,
                rail1_used_as_spine_curve: false,
                intersections_with_rails: Some(params),
                deriv_surfs: Some([None, None]),
                degree,
                section_params: None,
                homogeneous_spacing: false,
            },
        )
    }
}

// ---- SmDropCurveFail ----------------------------------------------------------------------

/// `UNSURE` (`SmTypes.h`): the third value of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE as UNSURE;

/// `SM_ERR_UNKNOWN` (`SmMessages.h`): the status of an unused failure record.
pub(crate) use crate::error::SM_ERR_UNKNOWN;

/// `sm_IntersectAndSplit`: adds the parameters where `uv_curve` over `interval`
/// crosses the plane through `plane_pnt` with normal `plane_norm` to the sorted
/// `split_params` (skipping values within `SM_EFF_ZERO_SQRT` of one there).
///
/// `handle` is `uv_curve`'s handle in the solver's object space (upstream the
/// solutions name the curve itself): `IdenticalSolutions` merges two solutions
/// within 1/10000th of its natural interval, so it must report the curve's natural
/// interval (`None` would merge only within `100 * SM_EFF_ZERO`).
///
/// # Errors
///
/// Those of `SmCurve::GlobalPropertyAnalysis`.
pub fn intersect_and_split<O: SolutionObject>(
    k: &Kernel,
    uv_curve: &Curve,
    interval: &Extent1d,
    plane_pnt: Point3,
    plane_norm: Vec3,
    handle: Option<O>,
    split_params: &mut Vec<f64>,
) -> Result<()> {
    let plane_d = -plane_norm.dot(plane_pnt);
    let vectors = [plane_norm];
    let analysis = uv_curve.global_property_analysis::<O>(
        k,
        interval,
        CurvePropertyType::PlaneIntersection,
        EFF_ZERO_SQRT,
        &PropertyAnalysisOptions {
            property_value: Some(plane_d),
            opt_vectors: &vectors,
            want_comb: false,
            handle,
        },
    )?;

    for sol in analysis.solutions.as_slice() {
        insert_split(split_params, sol.start.parameters[0], EFF_ZERO_SQRT);
    } // end for all solutions
    Ok(())
}

/// `sm_IntersectCurveAndSplit`: adds the parameters where `uv_curve` over `interval`
/// crosses `line` over `line_interval` (2D intersections at distance `scaled_zero`)
/// to the sorted `split_params` (skipping values within `SM_EFF_ZERO_PARAM` of one
/// there).
///
/// # Errors
///
/// Those of `SmCurve::GlobalCurveIntersect`.
pub fn intersect_curve_and_split<O: SolutionObject>(
    k: &Kernel,
    uv_curve: &Curve,
    interval: &Extent1d,
    line: &Line,
    line_interval: &Extent1d,
    scaled_zero: f64,
    split_params: &mut Vec<f64>,
) -> Result<()> {
    let line = Curve::from(line.clone());
    // Find UVCurve/Line 2d XSects
    let sols = uv_curve.global_curve_intersect::<O>(
        k,
        interval,
        &line,
        line_interval,
        scaled_zero,
        &CurveIntersectOptions::default(),
    )?;

    // for every solution - sort new solutions into rSplitParameters
    for sol in sols.as_slice() {
        insert_split(split_params, sol.start.parameters[0], eff_zero_param());
    } // end for all solutions
    Ok(())
}

/// `sm_CCLocalSolve`: the extrema of the distance between `curve1` over `interval1`
/// and `curve2` over `interval2` (`op` is [`SolverOperation::Minimize`] or
/// `Maximize`): the end points with position discontinuities (`conts[0] <= C0` at
/// the start, `<= DISCONTINUOUS` at the end) solved against the other curve, then a
/// curve/curve solve from the interval midpoints. Each solution has two variables
/// (the parameters on `curve1` and `curve2`).
///
/// # Errors
///
/// Those of the evaluations and local solves.
pub fn cc_local_solve<O: SolutionObject>(
    k: &Kernel,
    curve1: &Curve,
    interval1: &Extent1d,
    conts1: [ContinuityType; 2],
    curve2: &Curve,
    interval2: &Extent1d,
    conts2: [ContinuityType; 2],
    op: SolverOperation,
    tol_3d: f64,
) -> Result<SolutionArray<O>> {
    let mut solutions = SolutionArray::new();
    let no_opts = PointSolveOptions::default();
    let c0 = ContinuityType::C0 as i32;
    let discontinuous = ContinuityType::Discontinuous as i32;
    let set_param = |s: &mut Solution<O>, i: usize, v: f64| -> Result<()> {
        *s.start.param_mut(i)? = v;
        Ok(())
    };

    // If we have a total discontinuity (i.e. end of curve) then we always test.  If we
    // have a derivative discontinuity then we just test the ones on the left side.
    if (conts1[0] as i32) <= c0 {
        let pnt = curve1.evaluate_point(k, interval1.min())?;
        let (found, mut sol) = curve2.local_point_solve::<O>(
            k,
            interval2,
            op,
            pnt,
            &no_opts,
            interval2.evaluate(0.5),
        )?;
        if found {
            sol.num_variables = 2;
            let p0 = sol.start.param(0)?;
            set_param(&mut sol, 1, p0)?;
            set_param(&mut sol, 0, interval1.min())?;
            solutions.add(&sol);
        }
    }
    if (conts1[1] as i32) <= discontinuous {
        let pnt = curve1.evaluate_point(k, interval1.max())?;
        let (found, mut sol) = curve2.local_point_solve::<O>(
            k,
            interval2,
            op,
            pnt,
            &no_opts,
            interval2.evaluate(0.5),
        )?;
        if found {
            sol.num_variables = 2;
            let p0 = sol.start.param(0)?;
            set_param(&mut sol, 1, p0)?;
            set_param(&mut sol, 0, interval1.max())?;
            solutions.add(&sol);
        }
    }
    if (conts2[0] as i32) <= c0 {
        let pnt = curve2.evaluate_point(k, interval2.min())?;
        let (found, mut sol) = curve1.local_point_solve::<O>(
            k,
            interval1,
            op,
            pnt,
            &no_opts,
            interval1.evaluate(0.5),
        )?;
        if found {
            sol.num_variables = 2;
            set_param(&mut sol, 1, interval2.min())?;
            solutions.add(&sol);
        }
    }
    if (conts2[1] as i32) <= discontinuous {
        let pnt = curve2.evaluate_point(k, interval2.max())?;
        let (found, mut sol) = curve1.local_point_solve::<O>(
            k,
            interval1,
            op,
            pnt,
            &no_opts,
            interval1.evaluate(0.5),
        )?;
        if found {
            sol.num_variables = 2;
            set_param(&mut sol, 1, interval2.max())?;
            solutions.add(&sol);
        }
    }

    // Take midpoint of interval for guess.
    let guess1 = interval1.evaluate(0.5);
    let guess2 = interval2.evaluate(0.5);
    let (found, mut sol) = curve1.local_curve_solve::<O>(
        k,
        interval1,
        curve2,
        interval2,
        op,
        tol_3d,
        None,
        None,
        [guess1, guess2],
        [None, None],
    )?;
    if found {
        sol.num_variables = 2;
        solutions.add(&sol);
    }
    Ok(solutions)
}

// ---- SmIsoCurveLengthIFEO -----------------------------------------------------------------------

/// The integrand of the length of a `u` iso-parameter curve (`SmIsoCurveLengthIFEO`,
/// used for surface areas). Its `Evaluate` belongs to unit `surface.surface_p1`.
#[derive(Debug, Clone, Copy)]
pub struct IsoCurveLengthIntegrand<'s> {
    /// `m_crSurface`.
    pub surface: &'s Surface,
    /// `m_dUIsoValue`.
    pub u_iso_value: f64,
}

impl<'s> IsoCurveLengthIntegrand<'s> {
    /// `SmIsoCurveLengthIFEO(crSurface, dUIsoValue)`.
    #[must_use]
    pub const fn new(surface: &'s Surface, u_iso_value: f64) -> Self {
        Self {
            surface,
            u_iso_value,
        }
    }
}
