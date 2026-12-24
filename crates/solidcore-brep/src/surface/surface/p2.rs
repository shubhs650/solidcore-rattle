// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p2` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_intersect::surface::surface::p2::*;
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
use crate::topology::trimming_tools;
use crate::topology::FaceId;

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInBrep4: Sized {
    fn copy_and_add_analytics(&self, k: &Kernel) -> Result<Self>;
    fn copy_and_add_analytics_within(&self, k: &Kernel, tol: f64) -> Result<Self>;
    fn create_plane_with_3d_curves(
        k: &Kernel,
        curves: &[Curve],
        tol_3d: f64,
    ) -> Result<PlaneWith3dCurves>;
}

impl SurfaceInBrep4 for Surface {
    /// A copy with analytic information where possible (`CopyAndAddAnalytics`).
    ///
    /// A foot blend's net (a weld bead's section face, #15129) keeps its definition on the
    /// copy, so its copy is an analytic only where the definition is proved to be that
    /// analytic. A plane, where the definition's net is proved to lie in it
    /// ([`crate::blend::foot_blend::FootBlendDefinition::lies_in_plane`], the test its
    /// re-check runs on a plane; the recogniser that offers the plane only samples). Any
    /// other analytic, or a plane not proved, is not taken: the copy is the exact B-spline.
    ///
    /// # Errors
    ///
    /// Those of the kind's override (the base default is [`Surface::copy`]); for a foot
    /// blend's net offered as a plane, those of the definition's rebuild.
    fn copy_and_add_analytics(&self, k: &Kernel) -> Result<Self> {
        self.copy_and_add_analytics_within(k, f64::INFINITY)
    }

    /// [`Surface::copy_and_add_analytics`], a B-spline made analytic only where the analytic
    /// gives its points within `tol` too, a hard bound (`f64::INFINITY`: none)
    /// ([`crate::nurbs::b_spline_surface::BSplineSurface::copy_and_add_analytics_within`],
    /// not upstream, #22584). A foot blend's net is copied as its doc there says, at every
    /// `tol`.
    ///
    /// # Errors
    ///
    /// As [`Surface::copy_and_add_analytics`].
    fn copy_and_add_analytics_within(&self, k: &Kernel, tol: f64) -> Result<Self> {
        let copy = self.copy_and_add_analytics_of_kind(k, tol)?;
        if let (Some(KeptDefinition::FootBlend(blend)), SurfaceKind::BSpline(net)) =
            (self.definition.as_deref(), self.kind())
        {
            let proved = match copy.kind() {
                SurfaceKind::BSpline(_) => true,
                SurfaceKind::Plane(plane) => blend.lies_in_plane(k, plane)?,
                _ => false,
            };
            if !proved {
                return Ok(self.carry_definition(Self::from(net.copy())));
            }
        }
        Ok(self.carry_definition(copy))
    }

    /// A plane containing a set of coplanar 3D curves, with the curves ordered into
    /// loops (`CreatePlaneWith3DCurves`): the plane is a bilinear surface over the
    /// curves' bounding sphere grown by 10%, centred on the projection of the sphere
    /// centre, copied with analytics.
    ///
    /// # Errors
    ///
    /// Those of the loop ordering ([`trimming_tools::order_curves_into_loops`], whose
    /// status is `SM_ERR` for open loops or curves off the plane, and
    /// [`trimming_tools::find_outer_loops`]), of the plane frame and of the bilinear
    /// surface.
    fn create_plane_with_3d_curves(
        k: &Kernel,
        curves: &[Curve],
        tol_3d: f64,
    ) -> Result<PlaneWith3dCurves> {
        // order curves into loops - clean up curves, build plane, check planarity
        let r = trimming_tools::order_curves_into_loops(k, curves, tol_3d)?;
        r.status()?;
        let trimming_tools::OrderedLoops {
            mut ordered,
            mut loop_counts,
            mut orients,
            plane_point: plane_base_pt,
            mut plane_normal,
            curves_box: face_extent,
            ..
        } = r;

        let mut outer_loop_counts = trimming_tools::find_outer_loops(
            k,
            curves,
            &mut ordered,
            &mut loop_counts,
            &mut orients,
            &mut plane_normal,
            tol_3d,
        )?;

        // not upstream (WR-405, #892): an inner loop touching another loop of its face at
        // a vertex is part of that loop
        join_touching_loops(
            k,
            curves,
            &mut ordered,
            &mut loop_counts,
            &mut orients,
            &mut outer_loop_counts,
            tol_3d,
        )?;

        // make ortho-normal vector set from PlaneNormal vector
        let [_, plane_x_vect, mut plane_y_vect] = plane_normal.make_unit_ortho_vectors(None)?;

        // make planeNormal lie in +z direction
        if plane_normal.dot(plane_x_vect.cross(plane_y_vect)) < 0.0 {
            plane_y_vect = -plane_y_vect;
        }

        // Make plane X and Y vectors longer than the plane's bounding box
        let sphere = face_extent.sphere_bound();
        let face_center = sphere.center;
        let face_radius = sphere.radius;

        let box_expansion = 1.1;
        let plane_x_vect = box_expansion * face_radius * plane_x_vect;
        let plane_y_vect = box_expansion * face_radius * plane_y_vect;

        // get the center point of the limited plane.
        let v = face_center - plane_base_pt;
        let center_pt = face_center - (v.dot(plane_normal)) * plane_normal;

        // get points at the plane's four corners
        let pt00 = center_pt - plane_x_vect - plane_y_vect;
        let pt10 = center_pt + plane_x_vect - plane_y_vect;
        let pt11 = center_pt + plane_x_vect + plane_y_vect;
        let pt01 = center_pt - plane_x_vect + plane_y_vect;

        // make a bilinear BSpline planar surface from the 4 plane corner points
        let bs = BSplineSurface::create_bilinear_surface(pt00, pt10, pt01, pt11)?;

        // Copy pBS, when possible as an analytic surface (the SmBSplineSurface override)
        let plane = bs.copy_and_add_analytics(k)?;

        Ok(PlaneWith3dCurves {
            plane,
            loop_counts,
            ordered_curves: ordered,
            orients,
            outer_loop_counts,
        })
    }
}

// ---- SmDropCurveFail ----------------------------------------------------------------------

/// `UNSURE` (`SmTypes.h`): the third value of an `SmBoolean`.
pub use crate::error::SM_UNSURE as UNSURE;

/// `SM_ERR_UNKNOWN` (`SmMessages.h`): the status of an unused failure record.
pub use crate::error::SM_ERR_UNKNOWN;
