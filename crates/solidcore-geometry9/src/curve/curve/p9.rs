// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p9` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p9::*;
pub(crate) use ::solidcore_geometry6::curve::curve::p9::*;
pub(crate) use ::solidcore_geometry8::curve::curve::p9::*;
use crate::methods::*;

use crate::curve::curve::p2::{
    proj_signed_angle, CcGlobalSolver, CciGlobalSolver, Curve, CurveKind, CurvePropertyType,
    BSPLINE_CURVE_TYPE, LINE_TYPE,
};
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p3::{curve_solve_newton, local_curve_intersect};
use crate::curve::curve::p4::proj_dist;
use crate::curve::curve::p5::{local_property_analysis, make_curve_cache};
use crate::curve::curve::p6::is_measurable_box;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::{operand_handles, CurveIntersectOptions};
use crate::curve::curve_cache::CurveCache;
use crate::curve::projected_curve::{OwnsCurve, ProjectedCurve};
use crate::error::curve::CurveFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_line_closest_point, point_project_to_plane, segment_point_angle_deg_to_perp,
};
use crate::geom::geom_utility::p2::{
    line_line_at_distance, segment_segment_closest_point, segment_segment_perspective_intersect,
    segment_segment_projected_intersect, ContinuityType, PerspectivePlane,
};
use crate::geom::global_solver::{
    Branch, GlobalSolve, SolutionRequested, SolveRequest, SolverOperation,
};
use crate::geom::pseudo_box::{Projection, PseudoBox};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::tree::{NodeData, Tree};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, OnPlane, ProjectionType};

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part10: Sized {
    fn global_curve_self_intersect<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        dist_tol: f64,
        handle: Option<O>,
        analytic_handle: Option<O>,
    ) -> Result<SolutionArray<O>>;
    fn calculate_tight_pseudo_box_into(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        basis: [Vec3; 3],
        pseudo_box: &mut PseudoBox,
    ) -> Result<()>;
    fn calculate_tight_pseudo_box(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        basis: [Vec3; 3],
    ) -> Result<PseudoBox>;
    fn is_on_plane(
        &self,
        k: &Kernel,
        plane_point: Point3,
        plane_normal: Vec3,
        tol: f64,
        interval: Option<&Extent1d>,
    ) -> Result<OnPlane>;
    fn is_on_positive_side_of_planes(
        &self,
        k: &Kernel,
        plane_points: &[Point3],
        plane_normals: &[Vec3],
    ) -> Result<bool>;
}

impl CurveInGeometry9Part10 for Curve {
    /// `GlobalCurveSelfIntersect`: [`Curve::global_curve_intersect`] of this curve
    /// over `interval` with itself (points where it meets itself at different
    /// parameters; a closed curve always has one). `handle` names the curve in the
    /// solutions, `analytic_handle` the analytic replacement its cache may make.
    ///
    /// # Errors
    ///
    /// Those of [`Curve::global_curve_intersect`].
    fn global_curve_self_intersect<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        dist_tol: f64,
        handle: Option<O>,
        analytic_handle: Option<O>,
    ) -> Result<SolutionArray<O>> {
        let opts = CurveIntersectOptions {
            skip_global_coincidence_check: false,
            handles: [handle, handle],
            analytic_handles: [analytic_handle, analytic_handle],
        };
        self.global_curve_intersect(k, interval, self, interval, dist_tol, &opts)
    }

    /// `CalculateTightPseudoBox` into `pseudo_box`: its intervals reset, its basis set
    /// to the three unit vectors, then the curve's end points over `interval` and the
    /// points where its tangent is perpendicular to each basis vector added. On error
    /// the box keeps what was added so far.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for linearly dependent basis vectors (the box is then only
    /// reset); those of the property analyses.
    fn calculate_tight_pseudo_box_into(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        basis: [Vec3; 3],
        pseudo_box: &mut PseudoBox,
    ) -> Result<()> {
        // init output and check input
        pseudo_box.init(); // init intervals - leave basis vectors alone
        let [b0, b1, b2] = basis;
        pseudo_box.set_basis(b0, b1, b2)?;

        // First put in the end points.
        let mut pt = Vec3::UNDEF;
        eval_keep(k, self, interval.min(), &mut pt)?;
        pseudo_box.add_point(pt);
        eval_keep(k, self, interval.max(), &mut pt)?;
        pseudo_box.add_point(pt);

        // Now solve along curve.
        for dir in basis {
            self.add_perpendicular_points(k, interval, dir, &mut pt, &mut |p| {
                pseudo_box.add_point(p);
            })?;
        }

        // all done
        Ok(())
    }

    /// `CalculateTightPseudoBox`: the pseudo box with the unit `basis` of the curve
    /// over `interval` (see [`Curve::calculate_tight_pseudo_box_into`]).
    ///
    /// # Errors
    ///
    /// Those of [`Curve::calculate_tight_pseudo_box_into`].
    fn calculate_tight_pseudo_box(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        basis: [Vec3; 3],
    ) -> Result<PseudoBox> {
        let mut pseudo_box = PseudoBox::new();
        self.calculate_tight_pseudo_box_into(k, interval, basis, &mut pseudo_box)?;
        Ok(pseudo_box)
    }

    /// `IsOnPlane`: whether the curve over `interval` (the natural interval for
    /// `None`) is within `tol` of the plane through `plane_point` with normal
    /// `plane_normal`, and the largest distance. The B-spline kinds run the
    /// `SmBSplineCurve` override (end, middle and control points; see the module
    /// deviations), the others [`is_on_plane_base`].
    ///
    /// # Errors
    ///
    /// Those of the override; [`SolidError::Unported`] from the base.
    fn is_on_plane(
        &self,
        k: &Kernel,
        plane_point: Point3,
        plane_normal: Vec3,
        tol: f64,
        interval: Option<&Extent1d>,
    ) -> Result<OnPlane> {
        match self.kind() {
            CurveKind::BSpline(c) => c.is_on_plane(plane_point, plane_normal, tol, interval),
            CurveKind::Hyperbola(c) => {
                bspline_is_on_plane(k, self, c.base(), plane_point, plane_normal, tol, interval)
            }
            CurveKind::Ellipse(c) => {
                bspline_is_on_plane(k, self, c.base(), plane_point, plane_normal, tol, interval)
            }
            CurveKind::Parabola(c) => {
                bspline_is_on_plane(k, self, c.base(), plane_point, plane_normal, tol, interval)
            }
            CurveKind::Line(c) => {
                let base = c.base_with_nurb()?;
                bspline_is_on_plane(k, self, &base, plane_point, plane_normal, tol, interval)
            }
            _ => is_on_plane_base(self, k, plane_point, plane_normal, tol, interval),
        }
    }

    /// `IsOnPositiveSideOfPlanes`: whether the curve over its natural interval lies
    /// on the positive side of every plane (`plane_points[i]`, `plane_normals[i]`)
    /// within `SM_EFF_ZERO` (`GlobalPropertyAnalysis(SM_CP_PLANE_CLASSIFY)` finds a
    /// single range covering the curve). Touching or lying in a plane counts as
    /// positive.
    ///
    /// # Errors
    ///
    /// `InvalidInput` when there are fewer normals than points;
    /// [`SolidError::Unported`] from the analyses (whose other failures count as no
    /// solutions, statuses ignored upstream).
    fn is_on_positive_side_of_planes(
        &self,
        k: &Kernel,
        plane_points: &[Point3],
        plane_normals: &[Vec3],
    ) -> Result<bool> {
        // locals
        let ivl = self.natural_interval();

        // for every plane
        for (ii, &plane_point) in plane_points.iter().enumerate() {
            let normal = plane_normals
                .get(ii)
                .copied()
                .ok_or(SolidError::invalid_input(
                    OP_POS,
                    "fewer normals than points",
                ))?;

            // locals: d = -dot(PlaneNormal, PointOnPlane),
            let d = -normal.dot(plane_point);

            // find all Curve Intervals on positive side of the plane
            let normals = [normal];
            let opts = PropertyAnalysisOptions {
                property_value: Some(d),
                opt_vectors: &normals,
                want_comb: false,
                handle: Some(CurveHandle(ivl)),
            };
            // (status ignored upstream; as the fork a curve that cannot be classified is
            // not shown on the positive side, tangency-labs/smlib 8311f8e)
            let Some(sols) = ignored(self.global_property_analysis(
                k,
                &ivl,
                CurvePropertyType::PlaneClassify,
                EFF_ZERO,
                &opts,
            ))?
            else {
                return Ok(false);
            };
            let sols = sols.solutions;

            // when curve is NOT (totally on the positive side of this plane)
            let whole = sols.len() == 1
                && sols.get(0).is_some_and(|s| {
                    s.solution_type == SolutionType::RangeOfValues
                        && ivl.are_equal_bounds(
                            s.start.parameters[0],
                            s.end.parameters[0],
                            EFF_ZERO,
                        )
                });
            if !whole {
                return Ok(false);
            }
        }

        // arrive here when curve is on the inside of all discontinuity planes
        Ok(true)
    }
}

/// The `SmBSplineCurve::IsOnPlane` override for a curve derived from `SmBSplineCurve`
/// (`base` its B-spline part): the start, end and middle points (the curve's own
/// evaluation) within `tol` of the plane, then (unless the curve is a line) the
/// control points of the spans covering the interval.
fn bspline_is_on_plane(
    k: &Kernel,
    curve: &Curve,
    base: &BSplineCurve,
    plane_point: Point3,
    plane_normal: Vec3,
    tol: f64,
    interval: Option<&Extent1d>,
) -> Result<OnPlane> {
    let iv = match interval {
        Some(i) => *i,
        None => curve.natural_interval(),
    };

    // get Curve start, mid, end points
    let start_pt = curve.evaluate_point(k, iv.min())?;
    let end_pt = curve.evaluate_point(k, iv.max())?;
    let mid_pt = curve.evaluate_point(k, iv.evaluate(0.5))?;

    // project points to plane
    let proj_start_pt = point_project_to_plane(start_pt, plane_point, plane_normal);
    let proj_end_pt = point_project_to_plane(end_pt, plane_point, plane_normal);
    let proj_mid_pt = point_project_to_plane(mid_pt, plane_point, plane_normal);

    // get start, mid, end point distances to plane
    let st_discr = (start_pt - proj_start_pt).length();
    let end_discr = (end_pt - proj_end_pt).length();
    let mid_discr = (mid_pt - proj_mid_pt).length();

    // low work - points not on plane
    if st_discr > tol || end_discr > tol || mid_discr > tol {
        return Ok(OnPlane {
            on_plane: false,
            max_dist: None,
        });
    }

    // get max of 3 sample point distances - good enough for lines
    let mut max_dist = crate::math::max3(st_discr, mid_discr, end_discr);

    // for nonLine curves - get max distance to controlPoint
    if !curve.is_kind_of(LINE_TYPE) {
        for pnt in base.polygon(&iv)? {
            let dist = crate::geom::geom_utility::p1::plane_point_distance(
                plane_point,
                plane_normal,
                pnt,
            )?;
            if dist > max_dist {
                max_dist = dist;
            }
        }
    }

    Ok(OnPlane {
        on_plane: max_dist < tol,
        max_dist: Some(max_dist),
    })
}

/// The base-class `SmCurve::IsOnPlane`: the tight pseudo box of the curve over
/// `interval` (the natural interval for `None`) aligned with the plane contains
/// `plane_point` within `tol` and is point sized, linear or planar within `tol`; the
/// largest distance is half the box's extent along the normal (set whenever the box
/// contains the point).
///
/// # Errors
///
/// Those of the basis construction and the tight pseudo box, which upstream ignores
/// and the fork passes on (tangency-labs/smlib 8311f8e).
pub fn is_on_plane_base(
    curve: &Curve,
    k: &Kernel,
    plane_point: Point3,
    plane_normal: Vec3,
    tol: f64,
    interval: Option<&Extent1d>,
) -> Result<OnPlane> {
    // build an unitorthonormal basis from crPlaneNormal (status ignored upstream: a
    // failed Unitize of the normal leaves (0, 0, 1) in the x axis, the others
    // unwritten; as the fork this status and the box's are passed on,
    // tangency-labs/smlib 8311f8e)
    let [x, y, z] = plane_normal.make_unit_ortho_vectors(None)?;
    let basis = [y, z, x];

    // calculate tight pseudo box
    let iv = match interval {
        Some(i) => *i,
        None => curve.natural_interval(),
    };
    let mut pseudo_box = PseudoBox::new();
    curve.calculate_tight_pseudo_box_into(k, &iv, basis, &mut pseudo_box)?;

    // classify the PlanePoint
    let mut on_plane = pseudo_box.contains_point(plane_point, tol);
    let mut max_dist = None;

    // set output
    if on_plane {
        on_plane = pseudo_box.is_point_sized(tol).is_point_sized
            || pseudo_box.is_linear(tol).is_linear
            || pseudo_box.is_planar(tol).is_planar;
        max_dist = pseudo_box.interval(2).map(|i| i.length() / 2.0);
    }

    Ok(OnPlane { on_plane, max_dist })
}
