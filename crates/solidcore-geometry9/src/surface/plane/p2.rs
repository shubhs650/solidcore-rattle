// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmPlane`, part 2: the offset plane, transformation, trimming to a domain, reading
//! from a database stream, recognising a plane in a B-spline surface, the plane/plane
//! intersection (and its `GlobalSurfaceIntersect` dispatch), and trimming curves,
//! lines and ellipses to a plane domain.
//!
//! Upstream: `source/SMLib/src/SmPlane.cpp`, `source/SMLib/inc/SmPlane.h`.
//!
//! | Rust                                       | Upstream                                          |
//! |--------------------------------------------|---------------------------------------------------|
//! | [`Plane::create_offset_surface`]           | `CreateOffsetSurface`                             |
//! | `global_surface_intersect_into` (via [`Surface::global_surface_intersect`]) | `GlobalSurfaceIntersect` |
//! | [`Plane::intersect_with_plane`], [`PlaneIntersectWarning`] | `IntersectWithPlane`              |
//! | [`stop_on_warning`]                        | `SER(IntersectWithPlane(...))` in `GlobalSurfaceIntersect` |
//! | [`Plane::trim_curve_to_plane_domain`]      | `TrimCurveToPlaneDomain`                          |
//! | [`Plane::is_nurb_surface_plane`]           | `IsNurbSurfacePlane` (static)                     |
//! | [`Plane::transform`]                       | `Transform`                                       |
//! | [`Plane::trim_with_domain`]                | `TrimWithDomain`                                  |
//! | [`Plane::read_from_db`]                    | `ReadFromDB` (static)                             |
//! | [`Plane::write_to_db`]                     | `WriteToDB`                                       |
//! | [`Plane::make_new_plane_line`]             | `MakeNewPlaneLine`                                |
//! | [`Plane::make_new_plane_ellipse`]          | `MakeNewPlaneEllipse`                             |
//!
//! Deviations:
//! - **Analytic contacts.** A clipped line or ellipse whose whole extent is below
//!   the geometric tolerance is returned as a point curve at the interval midpoint,
//!   including a trailing interval at the source curve's end. The extent bound
//!   includes arithmetic rounding.
//! - **Domain sides in contact (not upstream).** `MakeNewPlaneEllipse` collapses an
//!   ellipse's two crossings of a domain side to one touching point also where it overlaps
//!   the side by up to a contact tolerance its caller gives, read as every contact site
//!   reads it (`within_contact_tol`; [`Plane::make_new_plane_ellipse_in_contact`]; zero,
//!   upstream's, by [`Plane::make_new_plane_ellipse`]).
//! - **A meridian tangent to a side (not upstream, #15049).** A surface of revolution's
//!   meridian is trimmed to the plane's domain by `Plane::trim_curve_to_plane_domain_joined`
//!   where both surfaces are faces': a point at which the curve lies inside the domain on
//!   both sides is no crossing, so a meridian a hair outside a side it is tangent to stays
//!   one curve (upstream split it at the lens's one crossing inside the curve).
//! - **Ellipse trim ends at their feet (not upstream).** `MakeNewPlaneEllipse` reads a crossing
//!   point's angle on the section ellipse as its nearest point's ([`foot_angle`]), where upstream
//!   reads the affine `atan2(rx / ry * y, x)`: on the very eccentric section of a plane nearly
//!   parallel to a cylinder's axis that affine angle lies millimetres along the curve from a
//!   crossing a rounding off it, and the trimmed arc stops short of its neighbours (#24194).
//! - **Plane first with a torus (not upstream).** `GlobalSurfaceIntersect` takes a torus's
//!   own plane section (`Torus::intersect_with_plane_owned_into`, its orders and UV curves
//!   swapped as for a surface of revolution; WR-721, #2405); upstream has no torus case and
//!   marches it.
//! - **Arguments.** Out-params become return values; `SmContext` arguments are
//!   dropped. `GlobalSurfaceIntersect`'s and `IntersectWithPlane`'s optional output
//!   arrays are always filled ([`SurfaceIntersection`]; a plane/plane intersection has
//!   no UV curves, so those entries are `None`, upstream's `NULL`). The arguments upstream
//!   marks `NotUsed` (`CreateOffsetSurface`'s tolerance, `IntersectWithPlane`'s edge
//!   flags and angle tolerance, `ReadFromDB`'s type) are dropped.
//! - **Zone tolerance.** The plane boxes of `IntersectWithPlane` are expanded by the
//!   tolerance of the plane's face ([`Surface::face`], `SmSurface::GetFace`), else
//!   `SM_ZONE_TOL_3D`. A bare [`Plane`] has no owner (the owner lives on [`Surface`]), so
//!   it uses `SM_ZONE_TOL_3D`; through [`Surface::global_surface_intersect`] a plane with
//!   a face uses the face tolerance its B-rep cached on the surface
//!   ([`Surface::owner_zone_tol_3d`]), and returns [`SolidError::Unported`] there
//!   without it (`SmFace::GetTolerance`, unit `topology.face_p2`).
//! - **NURB.** `IntersectWithPlane`'s parallel case tests whether both planes hold a
//!   NURB (`m_pNurb`), as upstream. The port's read-only queries (e.g.
//!   `natural_uv_domain`, the boxes) make a missing NURB and keep it on the plane as
//!   upstream does through a `const_cast` (see the `surface::plane::p1` deviations),
//!   so a plane reaches this test with a NURB exactly when upstream's would.
//! - **Statuses.** Where upstream ignores a status and would go on with stale or
//!   uninitialised values (curve evaluations and copies in `TrimCurveToPlaneDomain`,
//!   the test-point evaluation of `IsNurbSurfacePlane`), the port propagates the error.
//!   A `GlobalCurveIntersect` failure in `TrimCurveToPlaneDomain` (status ignored)
//!   contributes no solutions. `IsNurbSurfacePlane` returns a status through its
//!   `SmBoolean` (`SER`): upstream's "`TRUE` without plane" is an `Err` here.
//!   `SmMatrix::SolveLinearSystem`'s near-singular warning, which upstream returns
//!   through `SER` as `SM_ERR_WARNING`, is returned with the (empty) result as
//!   [`PlaneIntersectWarning::NearlySingular`], not as an error. `GlobalSurfaceIntersect`
//!   stops on it as upstream's `SER` does ([`stop_on_warning`]: a surface failure whose
//!   comparison status is `SM_ERR_WARNING`).
//! - **Upstream fix WR-652.** A recognised plane's origin is placed using its final
//!   orthogonal axes; SMLib places it along the Y axis before that axis is made
//!   perpendicular.
//! - **Recognisers** after the plane in `GlobalSurfaceIntersect`: the surface of
//!   revolution's and the cone's (`SmCone::IntersectWithPlane`, also for a cylinder)
//!   special cases run; the sphere and extrusion need surface kinds not in
//!   [`SurfaceKind`] yet. Against a surface of revolution, a plane
//!   with a face returns [`SolidError::Unported`] (`SmFace::GetTolerance`) even where
//!   the special case would not reach the plane's box. The general
//!   `SmSurface::GlobalSurfaceIntersect` runs `SmSurfaceIntersector::DoIntersection`
//!   (`intersect.surface_intersector_p5`), which returns its unported callees'
//!   [`SolidError::Unported`].
pub(crate) use ::solidcore_geometry4::surface::plane::p2::*;
pub(crate) use ::solidcore_geometry5::surface::plane::p2::*;
pub(crate) use ::solidcore_geometry6::surface::plane::p2::*;
pub(crate) use ::solidcore_geometry8::surface::plane::p2::*;
use crate::methods::*;

use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::p2::foot_angle;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{self, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::{line_coplanar_ellipse_intersect, CoplanarEllipse};
use crate::geom::global_solver::{GlobalSolve, GlobalSolver, SolverOperation};
use crate::geom::matrix::Matrix;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{
    ObjectKind, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::{are_same, is_zero, is_zero_to_tol, within_contact_tol, ZONE_TOL_3D};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{BSplineSurface, BoundingBoxRequest};
use crate::nurbs::knots::Side;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::{evaluate_1st_derivatives, SurfaceIntersectContext};
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p7::base_evaluate_normal;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

use super::p1::{is_grazing_intersection, Plane};

/// Methods of [`Plane`] that need more than its own crate has.
pub trait PlaneInGeometry9Part2: Sized {
    fn create_offset_surface(&self, k: &Kernel, signed_offset_distance: f64) -> Result<Self>;
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()>;
    fn bounding_boxes(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        owner: PlaneOwner,
    ) -> Result<(Extent3d, PseudoBox)>;
    fn intersect_with_plane(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection, Option<PlaneIntersectWarning>)>;
    #[allow(clippy::too_many_lines)]
    fn intersect_with_plane_owned(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        owners: [PlaneOwner; 2],
    ) -> Result<(bool, SurfaceIntersection, Option<PlaneIntersectWarning>)>;
    fn trim_curve_to_plane_domain(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        tol_3d: f64,
    ) -> Result<Vec<Curve>>;
    fn trim_curve_to_plane_domain_joined(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        tol_3d: f64,
    ) -> Result<Vec<Curve>>;
    #[allow(clippy::too_many_lines)]
    fn clip_curve(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        tol_3d: f64,
        purpose: ClipPurpose,
    ) -> Result<PlaneClip>;
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn make_new_plane_ellipse(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        center: Point3,
        radius_x: f64,
        radius_y: f64,
        x_axis: Vec3,
        y_axis: Vec3,
        anal_ivl: &Extent1d,
        tol: f64,
    ) -> Result<Vec<Curve>>;
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn make_new_plane_ellipse_in_contact(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        center: Point3,
        radius_x: f64,
        radius_y: f64,
        x_axis: Vec3,
        y_axis: Vec3,
        anal_ivl: &Extent1d,
        tol: f64,
        contact_tol: f64,
    ) -> Result<Vec<Curve>>;
}

impl PlaneInGeometry9Part2 for Plane {
    /// A copy of the plane moved by `signed_offset_distance` along its normal
    /// (`CreateOffsetSurface`; a negative distance moves against the normal).
    ///
    /// # Errors
    ///
    /// Those of [`Plane::transform`].
    fn create_offset_surface(&self, k: &Kernel, signed_offset_distance: f64) -> Result<Self> {
        // construct plane copy
        let mut off_plane = self.copy();

        // translate the plane copy
        let mut trans = Axis2Placement::IDENTITY;
        let mv = self.position.z_axis() * signed_offset_distance;
        trans.translate(mv);
        off_plane.transform(k, &trans, None)?;

        // set output
        Ok(off_plane)
    }

    /// Scales about the origin (optional, isotropic only) then rotates and moves the
    /// plane (`Transform`): the NURB is transformed, then the analytic data is rebuilt
    /// from it with [`Plane::is_nurb_surface_plane`] (tolerance scales 1, 10, 100,
    /// 1000). The identity frame with no or unit scale changes nothing.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::transform`]; `SM_ERR` for a non-isotropic scale (the
    /// NURB is already transformed, as upstream) or when the transformed NURB is not
    /// recognised as a plane; those of [`Plane::is_nurb_surface_plane`].
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_notifying(k, rotate_n_move, scale, &mut |_| Ok(()))
    }

    /// The axis aligned and pseudo boxes of the plane (`CalculateBoundingBox(domain,
    /// &box, &pbox)`, the inherited `SmBSplineSurface` override with its default
    /// zone-tolerance expansion).
    fn bounding_boxes(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        owner: PlaneOwner,
    ) -> Result<(Extent3d, PseudoBox)> {
        let req = BoundingBoxRequest {
            normal: true,
            pseudo: true,
            expand_by_zone_tol: false,
            ..BoundingBoxRequest::default()
        };
        let b = self
            .base_with_nurb()?
            .calculate_bounding_box(k, uv_domain, &req)?;
        let (Some(mut bbox), Some(mut pbox)) = (b.normal, b.pseudo) else {
            return Err(Failure::new(
                OP_PP,
                SurfaceFailure::Defect {
                    why: "the B-spline bounding box routine, asked for the normal and pseudo \
                          boxes, returned without one, though it returns every box it is asked \
                          for",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error());
        };
        // When asked, expand the normal and pseudo boxes by the zone tolerance
        bbox.expand_absolute(zone_tolerance(owner)?);
        pbox.expand_absolute(zone_tolerance(owner)?);
        Ok((bbox, pbox))
    }

    /// The intersection line of this plane over `uv_domain` with `other` over
    /// `other_uv_domain` (`IntersectWithPlane`), and whether the general intersector
    /// is still needed. Not parallel planes: one infinite line when neither plane is
    /// bounded, else the segment inside both domains (a degenerate curve,
    /// [`TsectCurveType::Touching`], when shorter than the tolerance), crossing, with
    /// no UV curves and deviation `0`. Parallel planes give nothing; coincident ones
    /// (both with NURB, boxes overlapping, within the tolerance) need the general
    /// intersector. The tolerance is `approx_tol_3d`, else `SM_EFF_ZERO_SQRT * (1 +`
    /// the domain mid-point sizes `)`. Both planes are taken as without owner (see the
    /// module docs).
    ///
    /// The third value is a warning, not a failure: [`PlaneIntersectWarning::NearlySingular`]
    /// when the linear solve for the line's start point is nearly singular, with no curve
    /// and no further intersection needed (upstream returns `SM_ERR_WARNING` there). A
    /// caller that stops on it, as upstream's `SER` callers do, passes the result through
    /// [`stop_on_warning`].
    ///
    /// # Errors
    ///
    /// Those of the boxes and of the linear solve; those of
    /// [`BSplineCurve::create_degenerate_curve`].
    fn intersect_with_plane(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection, Option<PlaneIntersectWarning>)> {
        self.intersect_with_plane_owned(
            k,
            uv_domain,
            other,
            other_uv_domain,
            approx_tol_3d,
            [PlaneOwner::NoFace, PlaneOwner::NoFace],
        )
    }

    /// [`Plane::intersect_with_plane`] with the planes' owners (for the zone
    /// tolerance).
    #[allow(clippy::too_many_lines)] // one upstream function
    fn intersect_with_plane_owned(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        owners: [PlaneOwner; 2],
    ) -> Result<(bool, SurfaceIntersection, Option<PlaneIntersectWarning>)> {
        // init output
        let mut out = SurfaceIntersection::default();

        // no work - looking for self-intersections; planes have no self-intersections
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok((false, out, None));
        }

        // locals
        let this_bounded = self.is_bounded();
        let other_bounded = other.is_bounded();

        // get thisPlane midPoint and normal
        let origin_this = self.evaluate_point_fast(uv_domain.evaluate(0.5, 0.5));
        let normal_this = self.position.z_axis();

        // get otherPlane midPoint and normal
        let origin_other = other.evaluate_point_fast(other_uv_domain.evaluate(0.5, 0.5));
        let normal_other = other.position.z_axis();

        // set tol proportional to midPoint size or as given
        let tol = approx_tol_3d.unwrap_or_else(|| {
            EFF_ZERO_SQRT * (1.0 + origin_this.max_dimension() + origin_other.max_dimension())
        });

        // intersection line direction = CrossProduct(PlaneNormal1, PlaneNormal2)
        let line_dir = normal_this.cross(normal_other);

        // when planes are parallel or coincident
        let ang_tol_sq = 1.0e-16; // Cross product length is sine, which is same as angle for small angles.
        let len_sq = line_dir.length_squared();
        if len_sq < ang_tol_sq {
            // Planes are parallel.
            if self.base.gw_nurb().is_none() || other.base.gw_nurb().is_none() {
                return Ok((false, out, None));
            }

            // get plane1 and plane2 bounding and pseudo boxes
            let (bbox1, pbox1) = self.bounding_boxes(k, uv_domain, owners[0])?;
            let (bbox2, pbox2) = other.bounding_boxes(k, other_uv_domain, owners[1])?;

            // no work - when bounding or pseudo boxes are disjoint
            if bbox1.are_disjoint(&bbox2, 0.0) || pbox1.are_disjoint(&pbox2, None) {
                return Ok((false, out, None));
            }

            // let sPnt2 = plane2 midPoint projected to plane1
            let uv_found = self.project_point_to_uv_domain(origin_other);
            let pnt2 = self.evaluate_point_fast(uv_found);

            // no work - planes are parallel not coincident
            let dist = origin_other.distance(pnt2);
            if dist > tol {
                return Ok((false, out, None));
            }

            // more work needed - planes are coincident
            return Ok((true, out, None));
        }

        // Arrive here when planes are not parallel.

        // unitize lineDir and set OriginCross = avg(midPoint1, midPoint2)
        // (its squared length is at least 1e-16 past the parallel test above, so the unit
        // vector exists)
        let line_dir = line_dir.unitize_or_z();
        let origin_cross = if this_bounded && !other_bounded {
            origin_this
        } else if !this_bounded && other_bounded {
            origin_other
        } else {
            (origin_this + origin_other) / 2.0
        };

        // build A of Ax=b matrix problem
        let mut mat = Matrix::new(3, 3);
        for i in 0..3 {
            mat.set_at(0, i, normal_this.component(i))?;
            mat.set_at(1, i, normal_other.component(i))?;
            mat.set_at(2, i, line_dir.component(i))?;
        }

        // build b of Ax=b matrix problem
        let rhs = [
            normal_this.dot(origin_this),
            normal_other.dot(origin_other),
            line_dir.dot(origin_cross),
        ];

        // let sStartPt = solution x in Ax=b
        let sol = mat.solve_linear_system(&rhs)?;
        if sol.near_singular {
            // (SER: upstream returns the solve's SM_ERR_WARNING at once, with no curve)
            return Ok((false, out, Some(PlaneIntersectWarning::NearlySingular)));
        }
        let [x0, x1, x2] = <[f64; 3]>::try_from(sol.x.as_slice())
            .map_err(|_| SolidError::invalid_input(OP_PP, "linear solution size"))?;
        let start_pt = Point3::new(x0, x1, x2);

        // when both planes aren't bounded - output infinite line
        if !this_bounded && !other_bounded {
            // Create an 'infinite' line
            let line = Line::infinite(start_pt, line_dir, 3, false);
            out.curves_3d.push(Curve::from(line));
            out.surface1_uv_curves.push(None);
            out.surface2_uv_curves.push(None);
            out.curve_types.push(TsectCurveType::Crossing);
            out.deviations.push(0.0);
            return Ok((false, out, None));
        }

        // Create a bounded line

        // get bounding and pseudo boxes for both planes
        let mut dist = 0.0;
        let mut bbox1 = Extent3d::new();
        let mut bbox2 = Extent3d::new();
        let mut pbox1 = PseudoBox::new();
        let mut pbox2 = PseudoBox::new();

        // get size of bounded ThisPlane
        if this_bounded {
            (bbox1, pbox1) = self.bounding_boxes(k, uv_domain, owners[0])?;
            let radius1 = bbox1.sphere_bound().radius;
            bbox1.expand_absolute(tol / 2.0);
            pbox1.expand_absolute(tol / 2.0);
            dist += 2.0 * radius1;
        }

        // get size of bounded OtherPlane
        if other_bounded {
            (bbox2, pbox2) = other.bounding_boxes(k, other_uv_domain, owners[1])?;
            let radius2 = bbox2.sphere_bound().radius;
            bbox2.expand_absolute(tol / 2.0);
            pbox2.expand_absolute(tol / 2.0);
            dist += 2.0 * radius2;
        }

        // no work - bounding boxes are disjoint
        if (this_bounded && other_bounded)
            && (bbox1.are_disjoint(&bbox2, 0.0) || pbox1.are_disjoint(&pbox2, None))
        {
            return Ok((false, out, None));
        }

        // Init the line length to be longer than both bounding boxes
        let mut seg_start = start_pt - dist * line_dir;
        let mut seg_end = start_pt + dist * line_dir;

        // Trim line to Plane boundaries (no trimming infinite planes)
        let mut this_found = true;
        let mut other_found = true;
        if this_bounded {
            match self.trim_plane_line_to_plane_domain(uv_domain, seg_start, seg_end, tol) {
                Some((s, e)) => (seg_start, seg_end) = (s, e),
                None => this_found = false,
            }
        }
        if other_bounded {
            match other.trim_plane_line_to_plane_domain(other_uv_domain, seg_start, seg_end, tol) {
                Some((s, e)) => (seg_start, seg_end) = (s, e),
                None => other_found = false,
            }
        }

        // when line segment doesn't intersect both plane domains
        if !this_found || !other_found {
            return Ok((false, out, None));
        }

        // when segment is short - return degenerate curve xsect
        let length_of_line = seg_start.distance(seg_end);
        if length_of_line < tol {
            let bsc = BSplineCurve::create_degenerate_curve(3, seg_start)?;
            out.curves_3d.push(Curve::from(bsc));
            out.surface1_uv_curves.push(None);
            out.surface2_uv_curves.push(None);
            out.curve_types.push(TsectCurveType::Touching);
            out.deviations.push(0.0);
            return Ok((false, out, None));
        }

        // create output line and set outputs
        let line = Line::bounded(
            seg_start,
            line_dir,
            &Extent1d::from_min_max(0.0, 1.0),
            &BoundedLineOptions {
                scale: length_of_line,
                ..BoundedLineOptions::default()
            },
        );
        out.curves_3d.push(Curve::from(line));
        out.surface1_uv_curves.push(None);
        out.surface2_uv_curves.push(None);
        out.curve_types.push(TsectCurveType::Crossing);
        out.deviations.push(0.0);
        Ok((false, out, None))
    }

    /// The parts of `curve` inside the plane's `uv_domain` (`TrimCurveToPlaneDomain`):
    /// the curve is intersected with the four domain boundary lines within `tol_3d`
    /// (grazing points skipped), the intervals between the intersections are
    /// classified by dropping a point of each onto the domain, and each inside
    /// interval becomes a trimmed copy of the curve (coincident ranges are kept); two
    /// consecutive outside intervals give a degenerate curve at their common end.
    ///
    /// Not upstream (#32270): a `uv_domain` running past the plane's own is clamped into
    /// it for the classification too (upstream clamps only the boundary corners, keeping a
    /// stretch between the two), and overlapping coincident ranges (a plane narrower than
    /// `tol_3d`) give one piece. A `tol_3d` of zero or less is the scaled zero of the
    /// domain (#32305).
    ///
    /// # Errors
    ///
    /// Those of the curve evaluations, copies and degenerate curves (statuses upstream
    /// ignores); [`SolidError::Unported`] from the intersection.
    fn trim_curve_to_plane_domain(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        tol_3d: f64,
    ) -> Result<Vec<Curve>> {
        Ok(self
            .clip_curve(k, uv_domain, curve, tol_3d, ClipPurpose::Trim)?
            .curves)
    }

    /// Not upstream (#15049): [`Plane::trim_curve_to_plane_domain`] where a point at which
    /// the curve lies inside the domain on both sides is no crossing. A curve tangent to a
    /// side of the domain a hair outside it crosses that side twice, `2√(2rδ)` apart for its
    /// radius of curvature `r` and overlap δ, while it stays within δ of the side between
    /// the two (the lens of `docs/booleans.md` §6), and where the curve ends inside the lens
    /// only one crossing is left, wherever the rounding puts it: the meridian of a cut whose
    /// arc runs tangentially into its line, on a floor that line sweeps onto, was split
    /// 2.5e-4 from the cusp. The pieces on both sides of such a point classify inside the
    /// domain within `tol_3d`, as a graze does (which the trim already skips by its
    /// tangents), and are one piece.
    ///
    /// # Errors
    ///
    /// As [`Plane::trim_curve_to_plane_domain`].
    fn trim_curve_to_plane_domain_joined(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        tol_3d: f64,
    ) -> Result<Vec<Curve>> {
        Ok(self
            .clip_curve(k, uv_domain, curve, tol_3d, ClipPurpose::TrimJoined)?
            .curves)
    }

    #[allow(clippy::too_many_lines)] // one upstream function
    fn clip_curve(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        tol_3d: f64,
        purpose: ClipPurpose,
    ) -> Result<PlaneClip> {
        let section = purpose == ClipPurpose::Section;
        let mut proper_crossings = true;
        // init output
        let mut curves_3d = Vec::new();
        // Not upstream (#33610): the curve parameters of the skipped grazing solutions
        let mut grazes: Vec<f64> = Vec::new();

        // locals
        let ivl = curve.natural_interval();
        let mut solutions: SolutionArray<CurveHandle> = SolutionArray::new();

        // Not upstream (#32270): the region the boundary lines bound. `evaluate_point` clamps
        // the corners into the plane's own domain, so a `uv_domain` running past it is
        // trimmed to the requested domain clamped into the plane's own; the intervals are
        // classified against that same region below, or a stretch between the two is kept.
        let region = self.evaluation_domain().map_or(*uv_domain, |own| {
            Extent2d::from_points(
                own.clamp_point(uv_domain.min()),
                own.clamp_point(uv_domain.max()),
            )
        });
        let uv_domain = &region;

        // get Plane domain corners
        let min_x = uv_domain.min().x;
        let min_y = uv_domain.min().y;
        let max_x = uv_domain.max().x;
        let max_y = uv_domain.max().y;
        let p00 = self.evaluate_point(Point2::new(min_x, min_y));
        let p01 = self.evaluate_point(Point2::new(min_x, max_y));
        let p10 = self.evaluate_point(Point2::new(max_x, min_y));
        let p11 = self.evaluate_point(Point2::new(max_x, max_y));

        // Not upstream (#32305): no tolerance (zero or less) is the scaled zero of the
        // domain. Points the solvers compute are never exactly on both curves, so at zero
        // the boundary intersections find no crossing and the one interval left, classified
        // by its midpoint, kept a whole curve running outside the domain.
        let tol_3d = if tol_3d > 0.0 {
            tol_3d
        } else {
            let size = [p00, p01, p10, p11]
                .iter()
                .fold(0.0, |m: f64, p| max2(m, p.max_dimension()));
            EFF_ZERO * (1.0 + size)
        };

        // Sides that coincide within the model tolerance cannot distinguish a
        // crossing from a point contact. Let the surface intersector classify them.
        if section && (p00.distance(p10) <= tol_3d || p00.distance(p01) <= tol_3d) {
            return Ok(PlaneClip {
                curves: curves_3d,
                proper_crossings: false,
            });
        }

        // boundary line segments - a PlaneSurface domain boundary is a line
        let line_ivl = Extent1d::from_min_max(0.0, 1.0);
        let boundary = |p: Point3, q: Point3| {
            Line::bounded(
                p,
                q - p,
                &line_ivl,
                &BoundedLineOptions {
                    scale: (q - p).length(),
                    ..BoundedLineOptions::default()
                },
            )
        };
        let lines = [
            boundary(p00, p10),
            boundary(p10, p11),
            boundary(p11, p01),
            boundary(p01, p00),
        ];

        // for every boundary line
        for (line_id, line) in (1u8..).zip(&lines) {
            // A section needs every boundary solve. Ordinary trimming keeps the upstream status policy.
            let line_curve = Curve::from(line.clone());
            let boundary_hits = curve.global_curve_intersect(
                k,
                &ivl,
                &line_curve,
                &line.natural_interval(),
                tol_3d,
                &CurveIntersectOptions {
                    skip_global_coincidence_check: false,
                    handles: [
                        Some(CurveHandle(0, ivl)),
                        Some(CurveHandle(line_id, line.natural_interval())),
                    ],
                    analytic_handles: [
                        Some(CurveHandle(10, ivl)),
                        Some(CurveHandle(10 + line_id, line.natural_interval())),
                    ],
                },
            );
            let Some(t_solutions) = purpose.handle_status(boundary_hits)? else {
                continue;
            };

            // accumulate the solutions - sorted by crCurve parameter
            let mut gs: GlobalSolver<'_, CurveHandle> = GlobalSolver::new();
            gs.set_solutions(core::mem::take(&mut solutions));
            gs.set_num_variables(1);
            for solution in t_solutions.as_slice() {
                let line_parameter = solution.start.param(1)?;
                proper_crossings &= solution.solution_type == SolutionType::SingleValue
                    && !is_zero(line_parameter - line_ivl.min())
                    && !is_zero(line_parameter - line_ivl.max());
                // Skip grazing solutions.  [Boolean Restructure]
                if solution.solution_type == SolutionType::SingleValue
                    && is_grazing_intersection(
                        k,
                        curve,
                        solution.start.param(0)?,
                        line,
                        solution.start.param(1)?,
                    )?
                {
                    proper_crossings = false;
                    grazes.push(solution.start.param(0)?);
                    continue;
                }

                let _ = purpose.handle_status(gs.add_sorted_solution(
                    solution,
                    SortKey::ByFirstParameter,
                    true,
                ))?;
            }
            solutions = gs.set_solutions(SolutionArray::new());
        }

        // get all intervals to be turned into curves
        let mut starts: Vec<f64> = Vec::new();
        let mut ends: Vec<f64> = Vec::new();
        let mut keeps: Vec<u8> = Vec::new(); // 0 = no, 1=yes, 2=unknown

        // for every solution
        for solution in solutions.as_slice() {
            // get curve interval from last boundary to start of this solution
            let s_param = ends.last().copied().unwrap_or_else(|| ivl.min());
            let e_param = solution.start.param(0)?;

            // Not upstream (#32270): a solution starting inside the coincident range before
            // it (two boundary lines within the tolerance of one stretch, as on a plane
            // narrower than the tolerance) extends that range; an interval back to its
            // start would report the stretch twice.
            if e_param < s_param && keeps.last() == Some(&1) {
                proper_crossings = false;
                if solution.solution_type == SolutionType::RangeOfValues {
                    let end = solution.end.param(0)?;
                    if let Some(last) = ends.last_mut() {
                        *last = max2(*last, end);
                    }
                }
                continue;
            }

            // skip zero length intervals at the curve start, curve end, and
            // PlaneCorner/curve intersections (statuses ignored)
            let start_point = curve.evaluate(k, s_param, 1, true, true)?;
            let end_point = curve.evaluate_point(k, e_param)?;
            let p0 = start_point.first().copied().unwrap_or(Vec3::UNDEF);
            let d0 = start_point.get(1).copied().unwrap_or(Vec3::UNDEF);
            let dist = p0.distance(end_point);
            let speed = d0.length();
            if is_zero_to_tol(s_param - e_param, 10.0 * tol_3d / max2(1.0, speed)) && dist < tol_3d
            {
                proper_crossings = false;
                continue;
            }

            // add an interval with an unknown classification
            starts.push(s_param);
            ends.push(e_param);
            keeps.push(2); // unclassified interval

            // when the solution is a coincident length
            if solution.solution_type == SolutionType::RangeOfValues {
                // add another interval marked for keeping
                starts.push(e_param);
                ends.push(solution.end.param(0)?);
                keeps.push(1); // classify interval for keeping
            }
        }

        // get interval from last solution end to curve end
        let s_param = ends.last().copied().unwrap_or_else(|| ivl.min());
        let e_param = ivl.max();

        // add non-zero length interval at the end of the curve
        if starts.is_empty() || !is_zero(s_param - e_param) {
            starts.push(s_param);
            ends.push(e_param);
            keeps.push(2); // unclassified interval
        }

        if !solutions.is_empty() && is_zero(s_param - e_param) {
            proper_crossings = false;
        }

        // (not upstream, #15049) the intervals that lie between two point solutions or
        // the curve's ends, classified below; a coincident range is kept as it is
        let free: Vec<bool> = keeps.iter().map(|&keep| keep == 2).collect();

        // classify every interval unclassified interval
        for ((&s_param, &e_param), keep) in starts.iter().zip(&ends).zip(keeps.iter_mut()) {
            // skip classified intervals
            if *keep != 2 {
                continue;
            }

            // drop curve interval midPoint to inside of trimmed plane (statuses ignored)
            let t = (s_param + e_param) / 2.0;
            let mid_point = curve.evaluate_point(k, t)?;
            let mut t_solutions = self.drop_point_fast(
                uv_domain,
                SolverOperation::Normalize,
                mid_point,
                tol_3d,
                None,
                None::<CurveHandle>,
            )?;
            if let Some(first) = t_solutions.get(0) {
                // If the point is on the boundary of the domain, use a different curve
                // point.  [B627]
                let pt_uv = Point2::new(first.start.param(0)?, first.start.param(1)?);
                if uv_domain.is_point_on_boundary(pt_uv, 2.0 * tol_3d).0 {
                    let frac = 0.3579; // Make it not quite the midpoint.
                    let param = s_param * frac + e_param * (1.0 - frac);
                    let mid_point = curve.evaluate_point(k, param)?;
                    t_solutions = self.drop_point_fast(
                        uv_domain,
                        SolverOperation::Normalize,
                        mid_point,
                        tol_3d,
                        None,
                        None::<CurveHandle>,
                    )?;
                }
            }

            // classify the interval
            *keep = u8::from(!t_solutions.is_empty());
        }

        // Not upstream (#15049): two classified intervals inside the domain on both sides
        // of a point solution are one; the curve does not leave the domain there.
        if purpose == ClipPurpose::TrimJoined {
            let (mut s_out, mut e_out, mut k_out) = (Vec::new(), Vec::new(), Vec::new());
            let mut last_free = false;
            for (((&s_param, &e_param), &keep), &is_free) in
                starts.iter().zip(&ends).zip(&keeps).zip(&free)
            {
                if is_free && last_free && keep == 1 && k_out.last() == Some(&1) {
                    if let Some(end) = e_out.last_mut() {
                        *end = e_param;
                    }
                    continue;
                }
                s_out.push(s_param);
                e_out.push(e_param);
                k_out.push(keep);
                last_free = is_free;
            }
            (starts, ends, keeps) = (s_out, e_out, k_out);
        }

        // build an output curve for every keeper interval
        let mut prev_keep: Option<u8> = None;
        let mut touches: Vec<Point3> = Vec::new();
        // Not upstream (#33610): the ends of the kept stretches. A graze there (a side
        // tangent at the point where the curve crosses into the domain) is on a kept
        // curve already, and a point curve must not lie on another curve.
        let mut kept_ends: Vec<Point3> = Vec::new();
        if purpose != ClipPurpose::Section && !grazes.is_empty() {
            for ((&s_param, &e_param), &keep) in starts.iter().zip(&ends).zip(&keeps) {
                if keep == 1 {
                    kept_ends.push(curve.evaluate_point(k, s_param)?);
                    kept_ends.push(curve.evaluate_point(k, e_param)?);
                }
            }
        }
        for ((&s_param, &e_param), &keep) in starts.iter().zip(&ends).zip(&keeps) {
            // degenerate curves for tangency intersections
            if keep == 0 && prev_keep == Some(0) {
                // Create a degenerate curve - at the curve point (statuses ignored)
                let point = curve.evaluate_point(k, s_param)?;
                // Not upstream (#33610): a graze kept from the stretch before may be this
                // same point; one touch is made of it.
                if !touches.iter().any(|q| q.distance(point) <= tol_3d) {
                    let bsp = BSplineCurve::create_degenerate_curve(3, point)?;
                    curves_3d.push(Curve::from(bsp));
                    touches.push(point);
                }
            }
            prev_keep = Some(keep);

            // skip intervals outside the square
            if keep == 0 {
                // Not upstream (#33610): a grazing solution skipped above, in a stretch
                // outside the domain, is where the curve touches a side from outside: the
                // stretch's only point in the domain, a touch. Upstream drops it, so a
                // circle tangent to a side of a bounded plane from outside (a sphere's section
                // through the plane, grazing the face's side) left no intersection at all.
                // A section leaves such a pair to the surface intersector (`proper_crossings`).
                if purpose != ClipPurpose::Section {
                    for &t in &grazes {
                        if t < s_param || t > e_param {
                            continue;
                        }
                        let point = curve.evaluate_point(k, t)?;
                        if graze_lies_on_output(point, &touches, &kept_ends, tol_3d) {
                            continue;
                        }
                        let bsp = BSplineCurve::create_degenerate_curve(3, point)?;
                        curves_3d.push(Curve::from(bsp));
                        touches.push(point);
                    }
                }
                continue;
            }

            // copy, trim, and add curve to output
            let mut trim_ivl = Extent1d::from_min_max(s_param, e_param);
            let mut new_curve = curve.copy(k)?;
            // Trimming may snap the interval to existing knots.
            let _ = purpose.handle_status(new_curve.trim(k, &mut trim_ivl, TrimMode::Notify))?;
            // A full circle has coincident endpoints. Bound the whole analytic
            // interval using its diameter and arc length, with signed sizes by magnitude.
            // Round each computed upper bound outward, including norm underflow.
            let extent = match new_curve.kind() {
                CurveKind::Line(line) => {
                    let length = certified::distance(Vec3::ZERO, line.line_vector());
                    let length_upper = next_up(length.value + length.bound);
                    let interval = line.step_interval();
                    let span_upper = next_up((interval.max() - interval.min()).abs());
                    let scaled_length_upper = next_up(length_upper * line.line_scale().abs());
                    Some(next_up(scaled_length_upper * span_upper))
                }
                CurveKind::Ellipse(ellipse) => {
                    let radius = max2(ellipse.x_radius().abs(), ellipse.y_radius().abs());
                    let interval = ellipse.step_interval();
                    let angle_upper = next_up((interval.max() - interval.min()).abs());
                    let radians_per_degree_upper = next_up(next_up(PI) / 180.0);
                    let radius_angle_upper = next_up(radius * angle_upper);
                    let arc_length_upper = next_up(radius_angle_upper * radians_per_degree_upper);
                    // Multiplication by two is exact when the diameter is finite.
                    Some(min2(2.0 * radius, arc_length_upper))
                }
                _ => None,
            };
            let point_contact = tol_3d.is_finite()
                && extent.is_some_and(|extent| extent.is_finite() && extent < tol_3d);
            if point_contact {
                let interval = new_curve.natural_interval();
                let point = new_curve.evaluate_point(k, interval.mid())?;
                new_curve = Curve::from(BSplineCurve::create_degenerate_curve(3, point)?);
            }
            curves_3d.push(new_curve);
        }

        Ok(PlaneClip {
            curves: curves_3d,
            proper_crossings,
        })
    }

    /// The ellipse (circle when the radii are the same) centred at `center` with
    /// radii `radius_x` / `radius_y` along `x_axis` / `y_axis` over the angular
    /// interval `anal_ivl` (degrees), known to lie in the plane, trimmed to
    /// `uv_domain` (`MakeNewPlaneEllipse`): zero to five arcs ([`Ellipse`]s) or
    /// degenerate curves. A zero radius gives a degenerate curve at the centre or the
    /// trimmed line of the other diameter; an ellipse meeting the domain boundary in
    /// fewer than two points is kept whole (or as its tangent point) when inside;
    /// otherwise each arc from an entering to the next exiting boundary point, split at
    /// `anal_ivl`'s ends, is kept (a degenerate curve when shorter than `tol`).
    ///
    /// # Errors
    ///
    /// Those of [`Ellipse::new`] and of the degenerate curves.
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one upstream function
    fn make_new_plane_ellipse(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        center: Point3,
        radius_x: f64,
        radius_y: f64,
        x_axis: Vec3,
        y_axis: Vec3,
        anal_ivl: &Extent1d,
        tol: f64,
    ) -> Result<Vec<Curve>> {
        self.make_new_plane_ellipse_in_contact(
            k, uv_domain, center, radius_x, radius_y, x_axis, y_axis, anal_ivl, tol, 0.0,
        )
    }

    /// [`Plane::make_new_plane_ellipse`] where an ellipse overlapping a side of the domain
    /// past touching by up to `contact_tol` (not proved past it, `within_contact_tol`)
    /// touches that side at one point, as it does by less than half `tol` (upstream's
    /// [B10]); zero is upstream's. The overlap is the cap's exact depth past the side (not
    /// upstream for an ellipse: upstream takes a circle's sagitta). Not upstream: a face's
    /// domain is the box of its trims, so a side of it runs along the face's own boundary
    /// where that boundary reaches the box. A circle a hair past a round edge there, by up
    /// to the contact tolerance at which the edge and the circle touch (docs/booleans.md
    /// §6, "Circles a hair less than tangent"), was cut at the side, its two ends the
    /// lens's half length off the touch, where no other site of the boolean put a vertex.
    ///
    /// # Errors
    ///
    /// As [`Plane::make_new_plane_ellipse`].
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one upstream function
    fn make_new_plane_ellipse_in_contact(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        center: Point3,
        radius_x: f64,
        radius_y: f64,
        x_axis: Vec3,
        y_axis: Vec3,
        anal_ivl: &Extent1d,
        tol: f64,
        contact_tol: f64,
    ) -> Result<Vec<Curve>> {
        // init output
        let mut crvs: Vec<Curve> = Vec::new();

        // locals
        let circle = are_same(radius_x, radius_y);
        let mut trim_points: Vec<Point3> = Vec::new(); // circ/plane boundary xsectPoints
        let mut trim_entering: Vec<bool> = Vec::new(); // TRUE = entering, FALSE = exiting
        let mut trim_side: Vec<usize> = Vec::new(); // isoCurve index (debug checks only)

        // get circle center and XAxis to plane UVPoints
        let circ_z_axis = x_axis.cross(y_axis).unitize_or_z();
        let center_uv = self.project_point_to_uv_domain(center);

        // get circle's yAxis using plane normal as the positive direction
        let plane_normal = self.evaluate_normal();
        let circ_y_axis_for_plane_normal = plane_normal.cross(x_axis);

        // note when circle axis and plane Normal are in opposite directions
        let opposite = circ_z_axis.dot(plane_normal) < 0.0;

        // the curve of an arc
        let new_arc = |ivl: Extent1d| -> Result<Curve> {
            let opts = EllipseOptions::default();
            Ok(Curve::from(if circle {
                Ellipse::new_circle(k, center, x_axis, y_axis, ivl, radius_x, &opts)?
            } else {
                Ellipse::new(k, center, x_axis, y_axis, ivl, radius_x, radius_y, &opts)?
            }))
        };

        // zero radius ellipse
        if radius_x < tol || radius_y < tol {
            // when center is on plane
            if radius_x < tol && radius_y < tol && uv_domain.contains_point(center_uv, 0.0) {
                // create a degenerate curve to mark the point
                crvs.push(Curve::from(BSplineCurve::create_degenerate_curve(
                    3, center,
                )?));
                return Ok(crvs);
            }

            // else make a degenerate line and quit
            let (line_start_pt, line_end_pt) = if radius_x < tol {
                (center - radius_y * y_axis, center + radius_y * y_axis)
            } else {
                (center - radius_x * x_axis, center + radius_x * x_axis)
            };
            let (crv, found) =
                self.make_new_plane_line(uv_domain, line_start_pt, line_end_pt, tol)?;
            if found {
                // (upstream adds the curve even when it is NULL)
                crvs.extend(crv);
            }
            return Ok(crvs);
        }

        // for all 4 plane boundary lines
        let min_x = uv_domain.min().x;
        let max_x = uv_domain.max().x;
        let min_y = uv_domain.min().y;
        let max_y = uv_domain.max().y;
        let mut tangent = false;
        let mut tangent_inside = false;
        let mut tangent_pt = Vec3::UNDEF;
        for ii in 0..4_usize {
            // get Plane isoParamLine running in counter clockwise direction
            // set IsoCurveTangentUV = [dVecX dVecY]; IsoCurveBiNormInside = [-dVecY dVecX]
            let (plane_start_uv, plane_end_uv, vec_x, vec_y) = match ii {
                0 => (
                    Point2::new(min_x, min_y),
                    Point2::new(max_x, min_y),
                    1.0,
                    0.0,
                ),
                1 => (
                    Point2::new(max_x, min_y),
                    Point2::new(max_x, max_y),
                    0.0,
                    1.0,
                ),
                2 => (
                    Point2::new(max_x, max_y),
                    Point2::new(min_x, max_y),
                    -1.0,
                    0.0,
                ),
                _ => (
                    Point2::new(min_x, max_y),
                    Point2::new(min_x, min_y),
                    0.0,
                    -1.0,
                ),
            };

            // set isoLineVec
            let plane_start_pt = self.evaluate_point_fast(plane_start_uv);
            let plane_end_pt = self.evaluate_point_fast(plane_end_uv);
            let plane_vec = plane_end_pt - plane_start_pt;
            let bi_norm_in = plane_normal.cross(plane_vec);

            // intersect the line with the ellipse (status ignored: no intersections)
            let mut params = ignored(line_coplanar_ellipse_intersect(
                plane_start_pt,
                plane_vec,
                &CoplanarEllipse {
                    center,
                    x_axis,
                    x_radius: radius_x,
                    y_axis: circ_y_axis_for_plane_normal,
                    y_radius: radius_y,
                },
                tol,
            ))?
            .unwrap_or_default();

            // when there are solutions
            if params.is_empty() {
                continue;
            }

            // Check for solutions within tol. (The intersection routine doesn't do that.)
            // If so, collapse them to the midpoint.  [B10]
            if let [a0, a1] = params[..] {
                let dist = (a1 - a0).abs() * plane_vec.length();

                // Actually, check for the entire span between the intersections
                // being within tol of the line.
                let rad = min2(radius_x, radius_y);
                if dist < rad * 0.1745 {
                    // About 10 deg: just to avoid a sqrt when not close.
                    // Max dist from ellipse to line between the two solutions: the
                    // ellipse's support distance along the side's unit normal n,
                    // sqrt(a²(n·X)² + b²(n·Y)²), less the side's offset from the centre.
                    // For a circle this is upstream's sagitta rad - sqrt(rad² - dist²/4);
                    // not upstream for an ellipse, where upstream takes that sagitta of
                    // the smaller radius, which understates a cap near the major vertex
                    // (radii 100 and 1 cut 5e-4 inside that vertex: 5e-6) and so merged
                    // two crossings of a cap deeper than `tol / 2` or the contact.
                    // A side of zero length makes its roots one point.
                    let h = bi_norm_in.unitize().map_or(0.0, |n| {
                        let support = sqrt(
                            det::powi(radius_x * n.dot(x_axis), 2)
                                + det::powi(radius_y * n.dot(circ_y_axis_for_plane_normal), 2),
                        );
                        max2(support - n.dot(plane_start_pt - center).abs(), 0.0)
                    });
                    // the contact as every contact site reads it (`within_contact_tol`)
                    let size = center.max_dimension() + max2(radius_x, radius_y);
                    if h < tol / 2.0
                        || (contact_tol > 0.0 && within_contact_tol(h, contact_tol, size))
                    {
                        params = vec![(a0 + a1) / 2.0];
                    }
                }
            }

            // order aParams
            if let [a0, a1] = params[..] {
                if a0 > a1 {
                    params = vec![a1, a0];
                }
            }

            let point_at = |a: f64| (1.0 - a) * plane_start_pt + a * plane_end_pt;
            // (0.0-SM_EFF_ZERO <= a && 1.0+SM_EFF_ZERO >= a)
            let inside_line = |a: f64| (0.0 - EFF_ZERO..=1.0 + EFF_ZERO).contains(&a);

            if let [a0] = params[..] {
                // get the first solution point
                // when inside the line extent - save 1 tangent inside/outside state (only
                // used if no other intersections)
                if inside_line(a0) && !tangent {
                    tangent = true;
                    tangent_pt = point_at(a0);
                    // curve inside when DotProduct(SurfaceBoundaryBinorm,CircleRadiusVec) > 0
                    // Binorm = [-dVecY, dVecX], CircleRadius = sCenterUV - sTangentUV.
                    let tangent_uv = self.project_point_to_uv_domain(tangent_pt);
                    tangent_inside = (-vec_y * (center_uv.x - tangent_uv.x)
                        + vec_x * (center_uv.y - tangent_uv.y))
                        > 0.0;
                }
            } else {
                // save the points inside the line extent
                for &a in &params {
                    if !inside_line(a) {
                        continue;
                    }
                    let pt = point_at(a);
                    trim_points.push(pt);
                    // entering when dot(BiNormInside,EllipseTangent) > 0.0
                    //    Tan  = -Rx/Ry * Dot(P-C,Y) * x + Ry/Rx * Dot(P-C,X) * Y
                    let tangent_vec = -radius_x / radius_y
                        * (pt - center).dot(circ_y_axis_for_plane_normal)
                        * x_axis
                        + radius_y / radius_x
                            * (pt - center).dot(x_axis)
                            * circ_y_axis_for_plane_normal;
                    trim_entering.push(bi_norm_in.dot(tangent_vec) > 0.0);
                    trim_side.push(ii);
                }
            }
        }

        // If there were no trim points, with the whole (untrimmed) ellipse, then it's
        // all either inside or outside the domain. Also do this in the
        // one-intersection case.  [B286]
        if trim_points.len() < 2 {
            // need to classify a circumference point when there are no tangent points
            if !tangent {
                let circle_pt = center + radius_x * x_axis;
                let circle_uv = self.project_point_to_uv_domain(circle_pt);
                tangent_inside = uv_domain.contains_point(circle_uv, 0.0);
            }

            // and the circle is in the plane
            if tangent_inside {
                // build 1 full circle or ellipse
                crvs.push(new_arc(*anal_ivl)?);
                return Ok(crvs);
            }

            // or the circle is outside the plane and there is a tangent point
            if tangent {
                // mark the tangency with a degenerate curve
                crvs.push(Curve::from(BSplineCurve::create_degenerate_curve(
                    3, tangent_pt,
                )?));
                return Ok(crvs);
            }

            // there is no part of the circle in the square
            return Ok(crvs);
        }

        // arrive here when there are trim points, ordered in a CCW traversal of the
        // plane ZAxis. Make a trim curve from every entering xSectPoint to every
        // exiting xSectPoint; any trim curve containing the circle's start/end point is
        // broken up into two intervals.
        let count = trim_points.len();
        for ii in 0..count {
            let entering = trim_entering.get(ii).copied().unwrap_or(false);

            // skip exiting points - when plane and circ normals are opposite, entering
            // and exiting swap
            if (!opposite && !entering) || (opposite && entering) {
                continue;
            }

            // circle arc 3d start/end points
            let next = if opposite {
                ((ii + count) - 1) % count
            } else {
                (ii + 1) % count
            };
            let point1 = trim_points.get(ii).copied().unwrap_or(Vec3::UNDEF);
            let point2 = trim_points.get(next).copied().unwrap_or(Vec3::UNDEF);
            let dist = point2.distance(point1);

            // ellipse start angle Rad
            let vec = point1 - center;
            let dx = vec.dot(x_axis);
            let dy = vec.dot(y_axis);
            let enter_ang_rad = foot_angle(
                dx,
                dy,
                radius_x,
                radius_y,
                det::atan2(radius_x / radius_y * dy, dx),
            );

            // ellipse end angle Rad
            let vec = point2 - center;
            let dx = vec.dot(x_axis);
            let dy = vec.dot(y_axis);
            let exit_ang_rad = foot_angle(
                dx,
                dy,
                radius_x,
                radius_y,
                det::atan2(radius_x / radius_y * dy, dx),
            );

            // ellipse start/stop angles deg with periodicity
            let enter_ang_deg = anal_ivl
                .contains_periodic_value(enter_ang_rad * 180.0 / PI, 360.0, -1.0)
                .periodic_value;
            let exit_ang_deg = anal_ivl
                .contains_periodic_value(exit_ang_rad * 180.0 / PI, 360.0, -1.0)
                .periodic_value;

            // when circNorm is opposite to plane Norm Start/End will be reversed
            let tol_enter_deg = if enter_ang_deg > exit_ang_deg + EFF_ZERO {
                enter_ang_deg - 360.0
            } else if enter_ang_deg > exit_ang_deg {
                exit_ang_deg
            } else {
                enter_ang_deg
            };
            let arc_ivl = Extent1d::from_min_max(tol_enter_deg, exit_ang_deg);

            // trim arc to input circle domain (status ignored)
            let trim_ivls =
                ignored(anal_ivl.intersect_periodic(&arc_ivl, 360.0, true))?.unwrap_or_default();

            // for every trimmed arc interval
            for trim_ivl in trim_ivls {
                // Check for degenerate.
                let arc_len = (trim_ivl.length() * (PI / 180.0)) * radius_x;
                if arc_len < tol {
                    // build a degenerate line at the degenerate point
                    let cos_u = det::cos(trim_ivl.min() * PI / 180.0);
                    let sin_u = det::sin(trim_ivl.min() * PI / 180.0);
                    let point = center + cos_u * radius_x * x_axis + sin_u * radius_y * y_axis;
                    let Some(crv) = ignored(BSplineCurve::create_degenerate_curve(3, point))?
                    else {
                        return Ok(crvs);
                    };
                    crvs.push(Curve::from(crv));

                    if dist < tol {
                        break;
                    }
                    continue;
                }

                // output a circle or ellipse arc
                crvs.push(new_arc(trim_ivl)?);
            }
        }
        let _ = trim_side; // (only read by upstream's debug assertion)

        Ok(crvs)
    }
}
