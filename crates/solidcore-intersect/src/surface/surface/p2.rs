// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry3::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry9::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry10::surface::surface::p2::*;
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
use crate::intersect::adv_surface_intersector::{AdvSurfaceIntersector, NoSurfaceHandle};
use crate::intersect::curve_class::{CurveClassification, ResetOptions};
use crate::intersect::point_class::{ClassGeometry, ClassObject, PointClassType};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectId, TsectPnt};
use crate::intersect::surface_intersector::p4::PointIntersectionOptions;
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
pub trait SurfaceInIntersectPart2: Sized {
    fn global_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<SurfaceIntersection>;
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_with_context<O: SolutionObject + Copy + PartialEq>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        context: &mut dyn SurfaceSolveContext<O>,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<SurfaceIntersection>;
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_in<O: SolutionObject + Copy + PartialEq>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        context: Option<SurfaceIntersectContext<'_, O>>,
    ) -> Result<SurfaceIntersection>;
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_with_partial(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> (SurfaceIntersection, Result<()>);
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_with_partial_context<O: SolutionObject + Copy + PartialEq>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        context: &mut dyn SurfaceSolveContext<O>,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> (SurfaceIntersection, Result<()>);
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_into<O: SolutionObject + Copy + PartialEq>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        context: Option<SurfaceIntersectContext<'_, O>>,
        out: &mut SurfaceIntersection,
    ) -> Result<()>;
    fn point_based_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        surface1_points: &[Point2],
        surface2_points: &[Point2],
        extend: [bool; 2],
        directions: [Option<Vec3>; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<PointIntersection>;
}

impl SurfaceInIntersectPart2 for Surface {
    /// The intersection curves of this surface over `uv_domain` with `other` over
    /// `other_uv_domain` (`GlobalSurfaceIntersect`): the `SmPlane` override (the
    /// plane/plane special case first) or the `SmSurfOfRevolution` override, else
    /// [`base_global_surface_intersect`].
    ///
    /// # Errors
    ///
    /// Those of the overrides and of [`base_global_surface_intersect`].
    fn global_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<SurfaceIntersection> {
        self.global_surface_intersect_in::<crate::surface::surface::p4::NoObject>(
            k,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
            None,
        )
    }

    /// [`Surface::global_surface_intersect`] through the caller's face-aware cache
    /// context. `handles` name the two intersected surfaces (this surface and
    /// `other`) in their caches, so the context can bind a surface owned by a face to
    /// that face (upstream reaches it through the surface pointer).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::global_surface_intersect`] and of the context's cache
    /// preparation.
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_with_context<O: SolutionObject + Copy + PartialEq>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        context: &mut dyn SurfaceSolveContext<O>,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<SurfaceIntersection> {
        self.global_surface_intersect_in(
            k,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
            Some(SurfaceIntersectContext {
                solver: context,
                handles,
            }),
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_in<O: SolutionObject + Copy + PartialEq>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        context: Option<SurfaceIntersectContext<'_, O>>,
    ) -> Result<SurfaceIntersection> {
        let mut out = SurfaceIntersection::default();
        self.global_surface_intersect_into(
            k,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
            context,
            &mut out,
        )?;
        Ok(out)
    }

    /// [`Surface::global_surface_intersect`] with the outputs upstream leaves in the
    /// caller's arrays also on a failure (`SmApiIntersectSurfaces` hands its array to
    /// `GlobalSurfaceIntersect` and keeps what is in it): on an error, the curves the
    /// failing special-case intersection appended before it (the general intersection
    /// resets the arrays first).
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_with_partial(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> (SurfaceIntersection, Result<()>) {
        let mut out = SurfaceIntersection::default();
        let status = self.global_surface_intersect_into(
            k,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
            None::<SurfaceIntersectContext<'_, crate::surface::surface::p4::NoObject>>,
            &mut out,
        );
        (out, status)
    }

    /// [`Surface::global_surface_intersect_with_partial`] through the caller's
    /// face-aware cache context, as [`Surface::global_surface_intersect_with_context`]
    /// runs it (`handles` name this surface and `other` in their caches).
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_with_partial_context<O: SolutionObject + Copy + PartialEq>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        context: &mut dyn SurfaceSolveContext<O>,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> (SurfaceIntersection, Result<()>) {
        let mut out = SurfaceIntersection::default();
        let status = self.global_surface_intersect_into(
            k,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
            Some(SurfaceIntersectContext {
                solver: context,
                handles,
            }),
            &mut out,
        );
        (out, status)
    }

    /// [`Surface::global_surface_intersect_in`] into `out` (upstream's output arrays):
    /// the kind's override fills it; on an error `out` keeps what the failing
    /// special-case intersection appended before it.
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_into<O: SolutionObject + Copy + PartialEq>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        context: Option<SurfaceIntersectContext<'_, O>>,
        out: &mut SurfaceIntersection,
    ) -> Result<()> {
        // A two-row spline loft can have a plane section at a single parameter.
        // Test the control net in either order. If constructing the section fails,
        // the general intersector still needs to classify the surface pair.
        use crate::surface::plane::spline_section::intersect;
        let tolerance = approx_tol_3d.map_or(k.tolerances.zone_tol_3d, |t| {
            crate::geom::tol::approx_tol3d(k, t)
        });
        let section = match (self.kind(), other.kind()) {
            (SurfaceKind::BSpline(s), SurfaceKind::Plane(p)) => {
                intersect(k, s, uv_domain, p, other_uv_domain, tolerance)
            }
            (SurfaceKind::Plane(p), SurfaceKind::BSpline(s)) => {
                intersect(k, s, other_uv_domain, p, uv_domain, tolerance).map(|opt| {
                    opt.map(|mut section| {
                        std::mem::swap(
                            &mut section.surface1_uv_curves,
                            &mut section.surface2_uv_curves,
                        );
                        section
                    })
                })
            }
            _ => Ok(None),
        };
        if let Some(section) = native_failure(section)?.flatten() {
            *out = section;
            return Ok(());
        }
        // (not upstream) A screw-swept wall cut by a cylinder on its axis: the net's iso curves at
        // the profile's crossings of the radius, exactly (`procedural_sweep::cylinder_section`).
        {
            use crate::surface::procedural_sweep::cylinder_section::{
                intersect as screw_section, SectionOptions,
            };
            let swept = match (
                screw_wall(self),
                other.kind(),
                screw_wall(other),
                self.kind(),
            ) {
                (Some(wall), SurfaceKind::Cone(c), _, _) => screw_section(
                    k,
                    wall,
                    uv_domain,
                    (c, other),
                    other_uv_domain,
                    tolerance,
                    SectionOptions {
                        wall_first: true,
                        cubic_rail_bound: None,
                    },
                )
                .map(|r| r.map(|r| (r, false))),
                (_, _, Some(wall), SurfaceKind::Cone(c)) => screw_section(
                    k,
                    wall,
                    other_uv_domain,
                    (c, self),
                    uv_domain,
                    tolerance,
                    SectionOptions {
                        wall_first: false,
                        cubic_rail_bound: None,
                    },
                )
                .map(|r| r.map(|r| (r, true))),
                _ => Ok(None),
            };
            if let Some((mut section, reversed)) = native_failure(swept)?.flatten() {
                if reversed {
                    std::mem::swap(
                        &mut section.surface1_uv_curves,
                        &mut section.surface2_uv_curves,
                    );
                }
                *out = section;
                return Ok(());
            }
        }
        // (not upstream) a torus second takes the torus's special cases against a sphere,
        // a cone or cylinder and a surface of revolution, which go to the general
        // intersection with the torus second there, so both orders take the same closed
        // form; the torus is the first surface of its cases, so the UV curves are swapped,
        // also in a partial output. (The kinds are those of the surfaces as given: making
        // a NURB keeps the kind.)
        if matches!(other.kind(), SurfaceKind::Torus(_))
            && matches!(
                self.kind(),
                SurfaceKind::Sphere(_) | SurfaceKind::Cone(_) | SurfaceKind::SurfOfRevolution(_)
            )
        {
            if let SurfaceKind::Torus(t) = other.kind_with_nurb(k)? {
                let more = torus_special_cases_into(
                    t,
                    k,
                    other,
                    other_uv_domain,
                    self,
                    uv_domain,
                    approx_tol_3d,
                    out,
                );
                core::mem::swap(&mut out.surface1_uv_curves, &mut out.surface2_uv_curves);
                if more? {
                    base_global_surface_intersect_into(
                        k,
                        self,
                        uv_domain,
                        other,
                        other_uv_domain,
                        use_surface_edges,
                        approx_tol_3d,
                        ang_tol_rad,
                        context,
                        out,
                    )?;
                }
                return Ok(());
            }
        }
        match self.kind_with_nurb(k)? {
            SurfaceKind::Plane(p) => crate::surface::plane::p2::global_surface_intersect_into(
                k,
                self,
                p,
                uv_domain,
                other,
                other_uv_domain,
                use_surface_edges,
                approx_tol_3d,
                ang_tol_rad,
                context,
                out,
            ),
            // SmCone::GlobalSurfaceIntersect: its special cases, else the base
            // SmSurface::GlobalSurfaceIntersect of this surface
            SurfaceKind::Cone(c) => c.global_surface_intersect_on_into(
                Some(self),
                k,
                uv_domain,
                crate::surface::cone::p3::IntersectTarget::Surface(other),
                other_uv_domain,
                use_surface_edges,
                approx_tol_3d,
                ang_tol_rad,
                |req, out| {
                    base_global_surface_intersect_into(
                        req.kernel,
                        self,
                        req.domain,
                        other,
                        req.other_domain,
                        req.use_surface_edges,
                        req.approx_tol_3d,
                        req.ang_tol_rad,
                        context,
                        out,
                    )
                },
                out,
            ),
            // SmSphere::GlobalSurfaceIntersect: its special cases, else the base
            // SmSurface::GlobalSurfaceIntersect of this surface
            SurfaceKind::Sphere(s) => s.global_surface_intersect_with_into(
                Some(self),
                k,
                uv_domain,
                other,
                other_uv_domain,
                use_surface_edges,
                approx_tol_3d,
                ang_tol_rad,
                |k, out| {
                    base_global_surface_intersect_into(
                        k,
                        self,
                        uv_domain,
                        other,
                        other_uv_domain,
                        use_surface_edges,
                        approx_tol_3d,
                        ang_tol_rad,
                        context,
                        out,
                    )
                },
                out,
            ),
            // the inherited SmSurfOfRevolution::GlobalSurfaceIntersect
            // (`torus_special_cases_into`); each case then takes the general intersection
            // when it needs more (which resets the output arrays first:
            // SmSurfaceIntersector::DoIntersection)
            SurfaceKind::Torus(t) => {
                let more = torus_special_cases_into(
                    t,
                    k,
                    self,
                    uv_domain,
                    other,
                    other_uv_domain,
                    approx_tol_3d,
                    out,
                )?;
                if more {
                    base_global_surface_intersect_into(
                        k,
                        self,
                        uv_domain,
                        other,
                        other_uv_domain,
                        use_surface_edges,
                        approx_tol_3d,
                        ang_tol_rad,
                        context,
                        out,
                    )?;
                }
                Ok(())
            }
            SurfaceKind::SurfOfRevolution(s) => s.global_surface_intersect_into(
                self,
                k,
                uv_domain,
                other,
                other_uv_domain,
                use_surface_edges,
                approx_tol_3d,
                ang_tol_rad,
                context,
                out,
            ),
            // (its special cases append nothing before an error: the result replaces
            // the outputs, which stay empty on an error)
            SurfaceKind::SurfOfExtrusion(s) => {
                *out = SurfaceIntersection::default();
                *out = s.global_surface_intersect_on_in(
                    k,
                    self,
                    uv_domain,
                    other,
                    other_uv_domain,
                    use_surface_edges,
                    approx_tol_3d,
                    ang_tol_rad,
                    context,
                )?;
                Ok(())
            }
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => base_global_surface_intersect_into(
                k,
                self,
                uv_domain,
                other,
                other_uv_domain,
                use_surface_edges,
                approx_tol_3d,
                ang_tol_rad,
                context,
                out,
            ),
        }
    }

    /// The intersection curve of this surface with `other` through the given pairs
    /// of UV points (`PointBasedSurfaceIntersect`, UV point version): the points are
    /// handed to `SmAdvSurfaceIntersector::DoPointIntersection` (the base driver,
    /// [`crate::intersect::surface_intersector::SurfaceIntersector::do_point_intersection`],
    /// which reaches the advanced intersector's `ComputeSingularityPoint` override).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for point lists of different lengths or of 20
    /// points or more (upstream writes past its arrays); those of the intersector's
    /// construction and of `DoPointIntersection`.
    fn point_based_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        surface1_points: &[Point2],
        surface2_points: &[Point2],
        extend: [bool; 2],
        directions: [Option<Vec3>; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<PointIntersection> {
        if surface1_points.len() >= 20 || surface1_points.len() != surface2_points.len() {
            return Err(SolidError::invalid_input(
                "surface::surface::p2::Surface::point_based_surface_intersect",
                "need fewer than 20 point pairs",
            ));
        }

        // allocate the surf/surf intersector
        let mut ssi: AdvSurfaceIntersector<'_, '_, NoSurfaceHandle> =
            AdvSurfaceIntersector::new(k, self, uv_domain, other, other_uv_domain, false)?;

        // store every given surface point in a SmTsectPnt object (upstream's are on
        // its stack, here in the intersector's arena)
        let tsect_points: Vec<TsectId> = surface1_points
            .iter()
            .zip(surface2_points)
            .map(|(&uv1, &uv2)| {
                let mut tsp = TsectPnt::new();
                *tsp.uv_pos_mut(SrfIndex::First) = uv1;
                *tsp.uv_pos_mut(SrfIndex::Second) = uv2;
                ssi.base.alloc_point(tsp)
            })
            .collect();

        // pass the call along
        let [extend_before_start, extend_after_end] = extend;
        let [start_direction, end_direction] = directions;
        let curve = ssi.base.do_point_intersection(
            k,
            &tsect_points,
            &PointIntersectionOptions {
                extend_before_start,
                extend_after_end,
                start_direction,
                end_direction,
                approx_tol_3d,
                ang_tol_rad,
            },
        )?;
        let [surface1_uv_curve, surface2_uv_curve] = curve.uv_curves;
        Ok(PointIntersection {
            curve_3d: curve.curve_3d,
            surface1_uv_curve,
            surface2_uv_curve,
            curve_type: curve.curve_type,
            deviation: curve.deviation,
        })
    }
}

/// Those of [`crate::intersect::surface_intersector::p5::do_intersection`].
#[allow(clippy::too_many_arguments)] // upstream's argument list
pub fn base_global_surface_intersect(
    k: &Kernel,
    this: &Surface,
    uv_domain: &Extent2d,
    other: &Surface,
    other_uv_domain: &Extent2d,
    use_surface_edges: [bool; 2],
    approx_tol_3d: Option<f64>,
    ang_tol_rad: Option<f64>,
) -> Result<SurfaceIntersection> {
    crate::intersect::surface_intersector::p5::do_intersection(
        k,
        this,
        uv_domain,
        other,
        other_uv_domain,
        use_surface_edges,
        approx_tol_3d,
        ang_tol_rad,
    )
}

/// [`base_global_surface_intersect`] through the caller's face-aware cache context.
/// `handles` name the two surfaces in their caches.
#[allow(clippy::too_many_arguments)]
pub fn base_global_surface_intersect_in<O: SolutionObject + Copy + PartialEq>(
    k: &Kernel,
    this: &Surface,
    uv_domain: &Extent2d,
    other: &Surface,
    other_uv_domain: &Extent2d,
    use_surface_edges: [bool; 2],
    approx_tol_3d: Option<f64>,
    ang_tol_rad: Option<f64>,
    context: Option<SurfaceIntersectContext<'_, O>>,
) -> Result<SurfaceIntersection> {
    match context {
        Some(context) => crate::intersect::surface_intersector::p5::do_intersection_with_context(
            k,
            this,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
            context.solver,
            context.handles,
        ),
        None => crate::intersect::surface_intersector::p5::do_intersection(
            k,
            this,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
        ),
    }
}

/// [`base_global_surface_intersect_in`] into `out`: `SmSurfaceIntersector::DoIntersection`
/// resets the output arrays first, then sets them. Its only append before a later error
/// (`GrazingBoxProcess`'s touching point, whose UV degenerate curves cannot fail for a
/// corner inside the domains) is not reached, so on an error `out` is empty.
#[allow(clippy::too_many_arguments)]
pub fn base_global_surface_intersect_into<O: SolutionObject + Copy + PartialEq>(
    k: &Kernel,
    this: &Surface,
    uv_domain: &Extent2d,
    other: &Surface,
    other_uv_domain: &Extent2d,
    use_surface_edges: [bool; 2],
    approx_tol_3d: Option<f64>,
    ang_tol_rad: Option<f64>,
    context: Option<SurfaceIntersectContext<'_, O>>,
    out: &mut SurfaceIntersection,
) -> Result<()> {
    *out = SurfaceIntersection::default();
    *out = base_global_surface_intersect_in(
        k,
        this,
        uv_domain,
        other,
        other_uv_domain,
        use_surface_edges,
        approx_tol_3d,
        ang_tol_rad,
        context,
    )?;
    Ok(())
}

// ---- SmDropCurveFail ----------------------------------------------------------------------

/// `UNSURE` (`SmTypes.h`): the third value of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE as UNSURE;

/// `SM_ERR_UNKNOWN` (`SmMessages.h`): the status of an unused failure record.
pub(crate) use crate::error::SM_ERR_UNKNOWN;
