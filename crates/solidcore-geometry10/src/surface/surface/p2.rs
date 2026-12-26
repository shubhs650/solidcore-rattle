// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry3::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry9::surface::surface::p2::*;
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
pub trait SurfaceInGeometry10Part6: Sized {
    fn intersect_with_plane(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        plane: &Plane,
        other_uv_domain: &Extent2d,
        _use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        _ang_tol_rad: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection, Option<PlaneIntersectWarning>)>;
    fn reverse(&mut self, k: &Kernel, param: SurfParamType) -> Result<()>;
    fn reverse_kind(&mut self, k: &Kernel, param: SurfParamType) -> Result<()>;
}

impl SurfaceInGeometry10Part6 for Surface {
    /// `IntersectWithPlane`: the special-case intersection with `plane`, whether
    /// the general intersector is still needed, and the plane override's warning
    /// ([`PlaneIntersectWarning`], never set by the other kinds). The `SmPlane` override
    /// ([`Plane::intersect_with_plane`]; `plane` is taken as without owner) and the
    /// surface of revolution's (whose special cases use only the plane, the other
    /// domain and the tolerance); the other ported kinds run the base default, which
    /// fails.
    ///
    /// # Errors
    ///
    /// Those of [`Plane::intersect_with_plane`] (with this surface's owner for the
    /// zone tolerance) and [`SurfOfRevolution::intersect_with_plane`]; `SM_ERR` (the
    /// base default).
    fn intersect_with_plane(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        plane: &Plane,
        other_uv_domain: &Extent2d,
        _use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        _ang_tol_rad: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection, Option<PlaneIntersectWarning>)> {
        let no_warning = |(more, x): (bool, SurfaceIntersection)| (more, x, None);
        match self.kind_with_nurb(k)? {
            SurfaceKind::Plane(s) => s.intersect_with_plane_owned(
                k,
                uv_domain,
                plane,
                other_uv_domain,
                approx_tol_3d,
                [
                    crate::surface::plane::p2::PlaneOwner::of(self)?,
                    crate::surface::plane::p2::PlaneOwner::NoFace,
                ],
            ),
            // the plane is taken as without owner; this cone's face tolerance is for WR-510
            SurfaceKind::Cone(s) => s
                .intersect_with_plane_owned(
                    k,
                    uv_domain,
                    plane,
                    crate::surface::plane::p2::PlaneOwner::NoFace,
                    other_uv_domain,
                    approx_tol_3d,
                    [self.owner_zone_tol_3d(), None],
                )
                .map(no_warning),
            SurfaceKind::Sphere(s) => s
                .intersect_with_plane(k, uv_domain, plane, other_uv_domain, approx_tol_3d)
                .map(no_warning),
            SurfaceKind::Torus(s) => s
                .intersect_with_plane(k, plane, other_uv_domain, approx_tol_3d)
                .map(no_warning),
            SurfaceKind::SurfOfRevolution(s) => s
                .intersect_with_plane(k, plane, other_uv_domain, approx_tol_3d)
                .map(no_warning),
            // SmSurfOfExtrusion::IntersectWithPlane (same signature: an override); the
            // plane is taken as without owner, as for the plane above
            SurfaceKind::SurfOfExtrusion(s) => s
                .intersect_with_plane_on(
                    k,
                    self,
                    uv_domain,
                    plane,
                    crate::surface::plane::p2::PlaneOwner::NoFace,
                    other_uv_domain,
                    approx_tol_3d,
                )
                .map(|x| {
                    (
                        x.needs_more_intersections,
                        SurfaceIntersection::from(x),
                        None,
                    )
                }),
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => base_intersect_with_plane().map(no_warning),
        }
    }

    /// Reverses the parameterisation in `param`'s direction (`Reverse`). A cone,
    /// sphere, torus or surface of revolution rebuilds its analytic data from the
    /// reversed NURB. A refused reversal or rebuild keeps its original NURB and
    /// analytic data together and returns the error.
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is `SM_ERR`); for a cone,
    /// sphere, torus or surface of revolution, those of the reversal and rebuild.
    fn reverse(&mut self, k: &Kernel, param: SurfParamType) -> Result<()> {
        // (#2485, #2572) an exact round's leader map and a sweep's map follow the net's
        // reversal, w = lo + hi - w'
        let before = self.kept_map_domain(k)?;
        self.reverse_kind(k, param)?;
        if let (Some(round), Some(d)) = (self.kept_map_mut(), before) {
            for (u, ivl) in [(true, d.u_interval()), (false, d.v_interval())] {
                if (param == SurfParamType::U) == u || param == SurfParamType::Both {
                    round.reparametrize_map(u, ivl.min() + ivl.max(), -1.0);
                }
            }
        }
        Ok(())
    }

    /// [`Surface::reverse`] of the kind alone.
    fn reverse_kind(&mut self, k: &Kernel, param: SurfParamType) -> Result<()> {
        self.take_made_kind_for_edit();
        self.boundary_memo = BoundaryMemo::new();
        self.singularities_memo = SingularitiesMemo::new();
        self.continuity_memo = ContinuityMemo::new();
        match &mut self.kind {
            SurfaceKind::BSpline(s) => s.reverse(param),
            SurfaceKind::ProceduralBlend(s) => s.reverse(param),
            SurfaceKind::BallPatch(s) => s.net_mut().reverse(param),
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) => base_edit(),
            SurfaceKind::SrfInVolume(s) => s.reverse(k, param),
            SurfaceKind::Plane(s) => s.reverse(param),
            SurfaceKind::Cone(s) => {
                // SmBSplineSurface::Reverse: GetOrCreateGwNurbPointer (the cone's
                // MakeNurb when missing, status ignored), the NURB reversal, then the
                // cone's RebuildSTEPFromNURBParameters, whose status upstream ignores.
                // Not upstream (#16982 review): a refused rebuild (a net that is not the
                // analytic surface, e.g. the net certificate or the top-normal check)
                // left the reversed NURB under the old analytic data and returned
                // success; the reversal now restores the cone and returns the refusal
                reverse_or_restore(s, |s| {
                    if s.rev().base().gw_nurb().is_none() {
                        ignore_status(s.make_nurb(k))?;
                    }
                    s.base_mut().reverse(param)?;
                    s.rebuild_step_from_nurb_parameters(k)
                })
            }
            SurfaceKind::Sphere(s) => {
                // Stage the exact base so a refused rebuild preserves its definition and NURB.
                let mut reversed = s.clone();
                reversed.base = s.base().clone_exact();
                if reversed.base().base().gw_nurb().is_none() {
                    ignore_status(reversed.make_nurb(k))?;
                }
                reversed.base.base_mut().reverse(param)?;
                reversed.rebuild_step_from_nurb_parameters(k)?;
                *s = reversed;
                Ok(())
            }
            SurfaceKind::Torus(s) => {
                let mut reversed = s.clone();
                reversed.base = s.base().clone_exact();
                reversed.inside_out = s.inside_out;
                if reversed.base().base().gw_nurb().is_none() {
                    ignore_status(reversed.make_nurb(k))?;
                }
                reversed.base.base_mut().reverse(param)?;
                reversed.rebuild_step_from_nurb_parameters(k)?;
                *s = reversed;
                Ok(())
            }
            SurfaceKind::SurfOfRevolution(s) => {
                // The stored NURB supplies the surface's current parametrisation.
                let mut reversed = Box::new(s.clone_exact());
                reversed.base_mut().reverse(param)?;
                reversed.rebuild_step_from_nurb_parameters(k)?;
                *s = reversed;
                Ok(())
            }
            SurfaceKind::SurfOfExtrusion(s) => {
                // SmBSplineSurface::Reverse: GetOrCreateGwNurbPointer (the extrusion's
                // MakeNurb when missing, status ignored), the NURB reversal; the
                // extrusion keeps the base RebuildSTEPFromNURBParameters (no work)
                if s.base().gw_nurb().is_none() {
                    ignore_status(s.make_nurb(k))?;
                }
                s.base_mut().reverse(param)
            }
            SurfaceKind::OffsetSurface(s) => s.reverse(k, param),
        }
    }
}

/// The special cases of the torus `t` (held by `this`, over `uv_domain`) against `other`,
/// into `out`, and whether the general intersection is still needed: the inherited
/// `SmSurfOfRevolution::GlobalSurfaceIntersect`. The plane case runs the inherited
/// `IntersectWithPlane` with the torus's iso circles; the sphere, cone, cylinder and
/// surface of revolution cases the inherited intersections with the torus's domain
/// conversion; any other surface needs the general intersection. Each case resets `out`
/// on entry; on an error `out` keeps what it appended before it, as upstream leaves its
/// output arrays.
///
/// Not upstream: a cylinder takes the cone's case (an `SmCylinder` is not `SmCone_TYPE`
/// there and goes to the general intersection), so a torus and a cylinder about one axis
/// meet in their exact circles.
#[allow(clippy::too_many_arguments)]
pub fn torus_special_cases_into(
    t: &Torus,
    k: &Kernel,
    this: &Surface,
    uv_domain: &Extent2d,
    other: &Surface,
    other_uv_domain: &Extent2d,
    approx_tol_3d: Option<f64>,
    out: &mut SurfaceIntersection,
) -> Result<bool> {
    // (each special case resets the outputs on entry)
    *out = SurfaceIntersection::default();
    // (not upstream, #15049) the generators' contact where both are faces'
    let contact =
        crate::surface::surf_of_revolution::p3::revolved_contact_tol(k, [Some(this), Some(other)]);
    // IntersectWithSphere / IntersectWithCone: a planar generator, else the general
    // intersection
    let revolved = |other: &dyn Revolved, out: &mut SurfaceIntersection| {
        if !t.base().planar_generator {
            return Ok(true);
        }
        intersect_revolved_into(
            t,
            k,
            uv_domain,
            other,
            other_uv_domain,
            approx_tol_3d,
            contact,
            out,
        )
    };
    Ok(match other.kind_with_nurb(k)? {
        // the plane's boxes take its face's tolerance
        SurfaceKind::Plane(p) => t.intersect_with_plane_owned_into(
            k,
            p,
            crate::surface::plane::p2::PlaneOwner::of(other)?,
            other_uv_domain,
            approx_tol_3d,
            out,
        )?,
        SurfaceKind::Sphere(o) => revolved(o.as_ref(), out)?,
        SurfaceKind::Cone(o) => revolved(o.as_ref(), out)?,
        // (IntersectWithSurfOfRevolution checks the generator itself)
        SurfaceKind::SurfOfRevolution(o) => intersect_revolved_into(
            t,
            k,
            uv_domain,
            o.as_ref(),
            other_uv_domain,
            approx_tol_3d,
            contact,
            out,
        )?,
        _ => true,
    })
}

// ---- SmDropCurveFail ----------------------------------------------------------------------

/// `UNSURE` (`SmTypes.h`): the third value of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE as UNSURE;

/// `SM_ERR_UNKNOWN` (`SmMessages.h`): the status of an unused failure record.
pub(crate) use crate::error::SM_ERR_UNKNOWN;
