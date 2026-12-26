// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::ellipse::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::ellipse::p1::*;
pub(crate) use ::solidcore_geometry6::curve::ellipse::p1::*;
pub(crate) use ::solidcore_geometry8::curve::ellipse::p1::*;
use crate::methods::*;

use crate::math::det;
use core::ops::Div;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::CIRCLE_TYPE;
use crate::curve::curve::p4::is_closed_base;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::curve::{CurveFailure, JoinCheck};
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::assert_array::labels::{
    self, EDGEUSE_TYPE, EDGE_TYPE, POLAR_CONVERSION_TYPE, SURF_OF_EXTRUSION_TYPE,
    SURF_OF_REVOLUTION_TYPE,
};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::geom_utility::p1::circle_from_3_points;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::polynomial::solve_quadratic;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject};
use crate::geom::tol::{are_same, are_same_to_tol, is_zero_to_tol, tol3d};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min3, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, HALF_PI, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p2::ArcData;
use crate::nurbs::b_spline_curve::p3::DerivedOverrides;
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::crv_basic::ConicType;
use crate::nurbs::crv_common::{elliptical_arc_tol_with_work, EllipseArc, DEFAULT_ANGLE_TOL};
use crate::nurbs::index::at;
use crate::nurbs::math::gamma;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::surface::surface::Surface;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

use super::p2::{charge_query, Ellipse, EllipseOptions, PolarConversion};

// ---- the polar conversion table -------------------------------------------------------

/// Methods of [`PolarConversion`] that need more than its own crate has.
pub trait PolarConversionInGeometry9: Sized {
    fn read_from_db_with_curve(
        k: &Kernel,
        db: &mut DatabaseReader,
        version: u64,
    ) -> Result<(Self, Option<Ellipse>)>;
    fn read_from_db_with_curve_object(
        k: &Kernel,
        db: &mut DatabaseReader,
        version: u64,
    ) -> Result<(Self, Option<Curve>)>;
}

impl PolarConversionInGeometry9 for PolarConversion {
    /// Reads a table that may own a copy of its curve (`ReadFromDB` with a null
    /// `cpCurve`, as `SmSurfOfRevolution::ReadFromDB` calls it): after the tables, a
    /// stored curve (`bHasCurve`) is read with its type header; without one the
    /// table has no curve (the null back pointer). Returns the table and the curve
    /// it owns.
    ///
    /// # Errors
    ///
    /// Those of [`PolarConversion::read_from_db`]'s table reads;
    /// [`SolidError::InvalidInput`] for a stored curve that is not an ellipse
    /// (upstream casts it). The statuses of the curve's type header and reader are
    /// ignored, as upstream (a failed read leaves the table without curve), except
    /// [`SolidError::Unported`].
    fn read_from_db_with_curve(
        k: &Kernel,
        db: &mut DatabaseReader,
        version: u64,
    ) -> Result<(Self, Option<Ellipse>)> {
        let (polar, curve) = Self::read_from_db_with_curve_object(k, db, version)?;
        let ellipse = match curve.map(Curve::into_kind) {
            Some(CurveKind::Ellipse(ellipse)) => Some(ellipse),
            None => None,
            Some(_) => {
                return Err(SolidError::invalid_input(
                    OP_READ_POLAR,
                    "the stored polar curve is not an ellipse",
                ))
            }
        };
        Ok((polar, ellipse))
    }

    /// Same reader retaining the original owned curve wrapper and its identity.
    fn read_from_db_with_curve_object(
        k: &Kernel,
        db: &mut DatabaseReader,
        version: u64,
    ) -> Result<(Self, Option<Curve>)> {
        let (mut pc, has_curve) = Self::read_tables(db)?;
        if !has_curve {
            // m_cpCurve is the (null) back pointer passed in
            return Ok((Self::finish_back_pointer(db, pc, false), None));
        }

        // read m_cpCurve object from file (statuses ignored upstream)
        if db.file_type() == FileType::Ascii {
            db.go_to_next_line();
        }
        let header = ignored(db.read_type(true))?;
        let curve = match header {
            Some(h) => match (h.type_code, h.dim) {
                (Some(ty), Some(dim)) => ignored(Curve::read_from_db(k, ty, db, dim, version))?,
                // (an unread header: upstream passes uninitialised values on)
                _ => None,
            },
            None => None,
        };
        if curve
            .as_ref()
            .is_some_and(|curve| !matches!(curve.kind(), CurveKind::Ellipse(_)))
        {
            return Err(SolidError::invalid_input(
                OP_READ_POLAR,
                "the stored polar curve is not an ellipse",
            ));
        }
        pc.has_curve = curve.is_some();
        Ok((pc, curve))
    }
}

// ---- the ellipse and circle -----------------------------------------------------------

/// Methods of [`Ellipse`] that need more than its own crate has.
pub trait EllipseInGeometry9Part2: Sized {
    fn circle_from_3_points(
        k: &Kernel,
        start: Point3,
        mid: Point3,
        end: Point3,
        dim: u64,
        closed: bool,
    ) -> Result<Self>;
    fn create_canonical(
        k: &Kernel,
        origin: &Axis2Placement,
        radius1: f64,
        radius2: f64,
        interval: Option<&Extent1d>,
        inside_out: Option<bool>,
    ) -> Result<Self>;
    fn create_canonical_circle(
        k: &Kernel,
        origin: &Axis2Placement,
        radius: f64,
        interval: Option<&Extent1d>,
        inside_out: Option<bool>,
    ) -> Result<Self>;
    fn is_arc(&self, k: &Kernel, num_samples: u64, tol: f64) -> Result<Option<ArcData>>;
    fn is_nurb_curve_circle(
        k: &Kernel,
        test_curve: &Curve,
        tolerance_scale: Option<f64>,
    ) -> Result<Option<Self>>;
    fn create_simple_offset(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        offset_plane_normal: Vec3,
        offset_distance: f64,
        match_parameterization: bool,
    ) -> Result<(Curve, f64)>;
    fn assert_valid(
        &mut self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        polar_key: ObjectKey,
    ) -> Result<bool>;
    fn assert_valid_on(
        &mut self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        polar_key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool>;
    fn assert_valid_on_prepared(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        polar_key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool>;
    fn ellipse_assert_valid_prepared(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        polar_key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool>;
    fn read_from_db(
        k: &Kernel,
        db: &mut DatabaseReader,
        dim: u64,
        version: u64,
        circle: bool,
    ) -> Result<Self>;
    fn make_open_arc_nurb(
        &mut self,
        k: &Kernel,
        domain: Extent1d,
        closure_tol_deg: f64,
    ) -> Result<()>;
    fn global_point_solve_step(
        &self,
        k: &Kernel,
        operation: SolverOperation,
        test_point: Point3,
        distance_tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<Vec<Solution<ObjectRef>>>;
    fn join_with(
        &mut self,
        k: &Kernel,
        join_end_this: u64,
        other: &Curve,
        join_end_other: u64,
        gap_tol: Option<f64>,
        owner: Option<ObjectRef>,
    ) -> Result<()>;
    fn trim(&mut self, k: &Kernel, trim_interval: &mut Extent1d, mode: TrimMode) -> Result<()>;
}

impl EllipseInGeometry9Part2 for Ellipse {
    /// The circle through `start`, `mid` and `end` (`SmCircle(StartPoint, MidPoint,
    /// EndPoint, lDimension, bClosedCircle, ..)`): the arc from `start` to `end`, or
    /// the closed circle when `closed` (`smgu_CircleFrom3Points`), placement set with
    /// `SetCanonical` and the NURB made by [`Self::make_nurb`] (both statuses
    /// ignored); form `SM_CF_CIRCULAR_ARC`.
    ///
    /// # Errors
    ///
    /// The status of `smgu_CircleFrom3Points` (collinear points, a bad dimension;
    /// upstream then continues with uninitialised values); [`SolidError::Unported`]
    /// from `MakeNurb`.
    fn circle_from_3_points(
        k: &Kernel,
        start: Point3,
        mid: Point3,
        end: Point3,
        dim: u64,
        closed: bool,
    ) -> Result<Self> {
        let mut e = Self::empty(dim);
        e.circle = true;

        // compute circle parameters
        let c = circle_from_3_points(start, mid, end, dim, closed)?;

        // set Parent Object values
        let _ = e.position.set_canonical(c.center, c.x_axis, c.y_axis);
        e.anal_domain = c.domain;
        e.radius_x = c.radius;
        e.radius_y = c.radius;

        // make the associated NURB and set the Form value
        ignore_status(e.make_nurb(k))?;
        e.base.form = BSplineCurveForm::CircularArc;
        Ok(e)
    }

    /// The ellipse with placement `origin`, radii `radius1` (X) and `radius2` (Y)
    /// over `interval` (degrees; `None`: `[0, 360]`), inside out when `inside_out`
    /// (`SmEllipse::CreateCanonical`; dimension 3).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the NURB could not be made; those of [`Ellipse::new`].
    fn create_canonical(
        k: &Kernel,
        origin: &Axis2Placement,
        radius1: f64,
        radius2: f64,
        interval: Option<&Extent1d>,
        inside_out: Option<bool>,
    ) -> Result<Self> {
        let extent = Extent1d::from_min_max(0.0, 360.0);

        // make the ellipse
        let e = Self::new(
            k,
            origin.origin(),
            origin.x_axis(),
            origin.y_axis(),
            interval.copied().unwrap_or(extent),
            radius1,
            radius2,
            &EllipseOptions {
                dim: 3,
                nurb: None,
                inside_out: inside_out.unwrap_or(false),
            },
        )?;

        // all done
        if e.base.nurb.is_none() {
            return Err(SolidError::curve(
                OP_CANONICAL,
                CurveFailure::EllipseWithoutNurb,
            ));
        }
        Ok(e)
    }

    /// The circle with placement `origin` and `radius` over `interval` (degrees;
    /// `None`: `[0, 360]`), inside out when `inside_out` (`SmCircle::CreateCanonical`;
    /// dimension 3). The circle may be without NURB when NLib fails.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a radius not above `SM_EFF_ZERO` (or NaN); those of
    /// [`Ellipse::new`].
    fn create_canonical_circle(
        k: &Kernel,
        origin: &Axis2Placement,
        radius: f64,
        interval: Option<&Extent1d>,
        inside_out: Option<bool>,
    ) -> Result<Self> {
        // Reject zero/negative radius: no valid NURB
        if radius.is_nan() || radius <= EFF_ZERO {
            return Err(SolidError::curve(
                OP_CIRCLE_CANONICAL,
                CurveFailure::RadiusNotPositive { radius },
            ));
        }

        // new circle, interval = given interval or [0,360], InsideOut = given value or FALSE
        let null_interval = Extent1d::from_min_max(0.0, 360.0);
        Self::new_circle(
            k,
            origin.origin(),
            origin.x_axis(),
            origin.y_axis(),
            interval.copied().unwrap_or(null_interval),
            radius,
            &EllipseOptions {
                dim: 3,
                nurb: None,
                inside_out: inside_out.unwrap_or(false),
            },
        )
    }

    /// `IsArc(lNumberOfSamplePoints, dTol, ..)`: a circle is its own arc
    /// (placement, radius, start and end angle in degrees; `SmCircle::IsArc`, whose
    /// sample count and tolerance are unused); an ellipse runs the base class
    /// ([`crate::curve::curve::p5::is_arc_base`] on its NURB, with the ellipse's
    /// `IsDegenerate`).
    ///
    /// # Errors
    ///
    /// Those of [`crate::curve::curve::p5::is_arc_base`].
    fn is_arc(&self, k: &Kernel, num_samples: u64, tol: f64) -> Result<Option<ArcData>> {
        if self.circle {
            return Ok(Some(self.arc_data()));
        }
        crate::curve::curve::p5::is_arc_base(
            k,
            &self.base,
            |_, tol| Ok(self.is_degenerate(tol)),
            num_samples,
            tol,
        )
    }

    /// The circle a B-spline curve is, when its geometry and representation are those
    /// of a circle (`SmCircle::IsNurbCurveCircle`; `tolerance_scale` defaults to `1.0`):
    /// a copy of a circle; `None` for a curve that is not of degree 2 and rational, is
    /// degenerate (`IsDegenerate` to `scale * ANALYTIC_TOL_SCALE * SM_EFF_ZERO * (1 +
    /// |P|max)`, `P` the point at 0.4567 of the natural interval) or is not an arc
    /// (`IsArc(5, ..)` to the same tolerance); else the circle of the arc's frame,
    /// radius and angular domain, dimension 3, with a copy of the curve's NURB
    /// (`pOptNurb`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a curve that is not an `SmBSplineCurve` (a
    /// Hermite, composite, conic or procedural curve); those of the curve's
    /// evaluator, [`Curve::is_degenerate`], [`Curve::is_arc`] and
    /// [`Ellipse::new_circle`].
    fn is_nurb_curve_circle(
        k: &Kernel,
        test_curve: &Curve,
        tolerance_scale: Option<f64>,
    ) -> Result<Option<Self>> {
        let tolerance_scale = tolerance_scale.unwrap_or(1.0);
        let line_base;
        let test_base: &BSplineCurve = match test_curve.kind() {
            CurveKind::BSpline(c) => c,
            CurveKind::Ellipse(e) => {
                // low work - already a circle
                if e.is_circle_class() {
                    // copy the circle
                    return Ok(Some(e.copy(k)?));
                }
                e.base()
            }
            CurveKind::Parabola(c) => c.base(),
            CurveKind::Hyperbola(c) => c.base(),
            CurveKind::Line(l) => {
                line_base = l.base_with_nurb()?;
                &line_base
            }
            _ => {
                return Err(SolidError::invalid_input(
                    OP_IS_NURB_CURVE_CIRCLE,
                    "the curve is not an SmBSplineCurve",
                ))
            }
        };

        // no work - not a degree 2 rational curve
        let deg = test_curve.degree()?;
        if deg != 2 || !test_curve.is_rational()? {
            return Ok(None);
        }

        // scale zero value
        let mid_point =
            test_curve.evaluate_point(k, test_curve.natural_interval().evaluate(0.4567))?;
        let scaled_zero =
            tolerance_scale * ANALYTIC_TOL_SCALE * EFF_ZERO * (1.0 + mid_point.max_dimension());

        // skip degenerate curves
        if test_curve.is_degenerate(k, scaled_zero, None)? {
            return Ok(None);
        }

        // Get circle reference frame, radius and angle extent
        let Some((ref_frame, radius, start_ang_deg, end_ang_deg)) =
            test_curve.is_arc(k, 5, scaled_zero)?
        else {
            // when isoParameterCurve is not a circular Arc
            return Ok(None);
        };
        let anal_domain = Extent1d::from_min_max(start_ang_deg, end_ang_deg);

        // make new circle
        let circle = Self::new_circle(
            k,
            ref_frame.origin(),
            ref_frame.x_axis(),
            ref_frame.y_axis(),
            anal_domain,
            radius,
            &EllipseOptions {
                dim: 3,
                nurb: Some(test_base),
                inside_out: false,
            },
        )?;
        // all done
        Ok(Some(circle))
    }

    /// The offset of the curve by `offset_distance` in the plane with normal
    /// `offset_plane_normal` within `approx_tol_3d`, and its maximum gap
    /// (`CreateSimpleOffset`). For a circle (`SmCircle::CreateSimpleOffset`) whose
    /// axis is parallel or anti-parallel to the normal (`IsParallelTo` accepts both,
    /// so the first branch always wins: the radius grows by the distance) the offset
    /// is the circle with the new radius: `SM_ERR` below `-approx_tol_3d`, a
    /// degenerate curve at the center below `approx_tol_3d`, else a copy with a new
    /// NURB (gap 0). Other normals, and ellipses, use
    /// `SmBSplineCurve::CreateSimpleOffset` (with the circle's own `IsArc`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a negative offset radius; those of
    /// [`BSplineCurve::create_simple_offset`] and [`BSplineCurve::create_degenerate_curve`].
    fn create_simple_offset(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        offset_plane_normal: Vec3,
        offset_distance: f64,
        match_parameterization: bool,
    ) -> Result<(Curve, f64)> {
        if !self.circle {
            // SmBSplineCurve::CreateSimpleOffset (IsArc is SmCurve's)
            let (c, gap) = self.base.create_simple_offset(
                k,
                approx_tol_3d,
                offset_plane_normal,
                offset_distance,
                match_parameterization,
            )?;
            return Ok((Curve::from(c), gap));
        }

        let my_radius = self.radius_x;
        let my_z_axis = self.position.z_axis();
        let offset_rad = if offset_plane_normal.is_parallel_to(my_z_axis, EFF_ZERO_DEG) {
            // an antiparallel normal offsets the other way (upstream adds the distance
            // whichever way the normal points)
            if offset_plane_normal.dot(my_z_axis) >= 0.0 {
                my_radius + offset_distance
            } else {
                my_radius - offset_distance
            }
        } else if offset_plane_normal.is_parallel_to(-my_z_axis, EFF_ZERO_DEG) {
            my_radius - offset_distance
        } else {
            // Out-of-plane offset would not be a circle.
            let arc = self.arc_data();
            let (c, gap) = self.base.create_simple_offset_with(
                k,
                approx_tol_3d,
                offset_plane_normal,
                offset_distance,
                match_parameterization,
                &|_, _, _| Ok(Some(arc)),
            )?;
            return Ok((Curve::from(c), gap));
        };

        if offset_rad < -approx_tol_3d {
            return Err(SolidError::curve(
                OP_OFFSET,
                CurveFailure::OffsetRadiusNegative {
                    offset_radius: offset_rad,
                    tolerance: approx_tol_3d,
                },
            ));
        } else if offset_rad < approx_tol_3d {
            // Offset is a degenerate curve.
            let c = BSplineCurve::create_degenerate_curve(3, self.position.origin())?;
            return Ok((Curve::from(c), 0.0));
        }

        // Ok, all is good.  Create an SmCircle for output.
        let mut offset_circle = self.copy(k)?;
        offset_circle.set_radius(offset_rad);
        ignore_status(offset_circle.make_nurb(k))?;
        Ok((Curve::from(offset_circle), 0.0))
    }

    /// `AssertValid` (`SmEllipse::AssertValid`; for a circle `SmCircle::AssertValid`,
    /// which runs the ellipse's checks unless `level_given` and then checks the radii
    /// are equal, report 0 of `SmCircle`). The ellipse's checks: unless
    /// `level_given` the B-spline base checks (`SmBSplineCurve::AssertValid` with the
    /// ellipse's `MakeNurb`, `GetDegree`, `IsAnalytic` and `IsDegenerate`), the polar
    /// converter ([`PolarConversion::assert_valid`], about `polar_key`), only circles
    /// inside out (report 0 of `SmEllipse`), and at 5 STEP samples the NURB point of
    /// the converted parameter on the STEP point (report 1) and on the ellipse
    /// (report 2) within `100 SM_EFF_ZERO` scaled and, beyond upstream, the rounding the
    /// evaluation carries, `gamma_11 max(|rx|, |ry|) (1 + |t|)` (WR-741). Reports name `key`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` when a STEP sample cannot be converted (upstream: an
    /// uninitialised parameter); those of the base and polar checks;
    /// [`SolidError::Unported`] from `MakeNurb` or the conversion.
    fn assert_valid(
        &mut self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        polar_key: ObjectKey,
    ) -> Result<bool> {
        self.assert_valid_on(k, list, level_given, key, polar_key, None)
    }

    /// [`Ellipse::assert_valid`] of a UV trim on `trim_surface`, its face's surface:
    /// the `SmBSplineCurve` checks measure the trim on it (WR-560, see
    /// [`BSplineCurve::assert_valid_on`]).
    ///
    /// # Errors
    ///
    /// As [`Ellipse::assert_valid`].
    fn assert_valid_on(
        &mut self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        polar_key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool> {
        if !level_given {
            self.ensure_nurb_for_assert(k)?;
        }
        self.assert_valid_on_prepared(k, list, level_given, key, polar_key, trim_surface)
    }

    /// Read-only body of [`Self::assert_valid_on`], once [`Self::ensure_nurb_for_assert`]
    /// has run (when `!level_given`).
    fn assert_valid_on_prepared(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        polar_key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool> {
        let mut list = list;
        if !self.circle {
            return self.ellipse_assert_valid_prepared(
                k,
                list,
                level_given,
                key,
                polar_key,
                trim_surface,
            );
        }

        // init return value
        let mut rtn = true;

        // call the base class AssertValid
        rtn &= if level_given {
            true
        } else {
            self.ellipse_assert_valid_prepared(
                k,
                list.as_deref_mut(),
                level_given,
                key,
                polar_key,
                trim_surface,
            )?
        };

        // Check that analytic ellipse is a circle
        rtn &= report(
            &mut list,
            key,
            (labels::CIRCLE_TYPE, self.class_string()),
            0,
            0,
            are_same(self.radius_x, self.radius_y),
            EFF_ZERO,
            self.radius_x - self.radius_y,
        )?;
        Ok(rtn)
    }

    /// `SmEllipse::AssertValid` (see [`Self::assert_valid`]), assuming any missing NURB
    /// was already materialized when `!level_given`.
    fn ellipse_assert_valid_prepared(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        polar_key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool> {
        let mut list = list;

        // init return value
        let mut rtn = true;

        // call the base class AssertValid
        if !level_given {
            let this = self;
            let is_degenerate = |tol: f64| Ok(this.is_degenerate(tol));
            rtn &= this.base.assert_valid_with(
                k,
                list.as_deref_mut(),
                false,
                key,
                &DerivedOverrides {
                    degree: Some(2),
                    analytic: true,
                    bounded: true,
                    is_degenerate: &is_degenerate,
                    trim_surface,
                    // (WR-668's zero-speed end needs coincident end control points, which
                    // the conic segments of a nondegenerate ellipse never have)
                    edge_ends: None,
                },
            )?;
        }

        // make sure nested SmPolarConversion is up to date
        rtn &= self
            .polar
            .assert_valid(k, self, list.as_deref_mut(), polar_key)?;

        // check that the use of bInsideOut is limited to circles
        rtn &= report(
            &mut list,
            key,
            (labels::ELLIPSE_TYPE, self.class_string()),
            0,
            0,
            !self.inside_out || self.circle,
            UNDEF_DOUBLE,
            UNDEF_DOUBLE,
        )?;

        // Check that the BsplineCurve shape is the same as the analytic shape
        // Not upstream (WR-741): beyond the point term, the STEP point `o + rx cos(t) X +
        // ry sin(t) Y` carries rounding that grows with the radii, and an angle off by `d`
        // moves it by up to `max(|rx|, |ry|) d`. Counted in roundings (units of `u`):
        // - the angle, relative to `|t|` in radians: test 2's is the longer chain, 11:
        //   `atan2` (within an ulp, 2), `+ 2 pi` (2), `* (180 / pi)` (3), the periodic map
        //   into the domain (1) and `t * pi / 180` back (3); test 1's is the last 3;
        // - the evaluation, at most 10 relative to `max(|rx|, |ry|)`: `cos` or `sin` (within
        //   an ulp, 2), the products with the radius and the axis (2) and the two sums (6:
        //   they round the axis terms, at most `sqrt(2) max r`, and `o`, at most that beyond
        //   `|p|`, whose share is the point term's).
        // Test 1's NURB point is found from its STEP point (kept within `SM_EFF_ZERO (1 +
        // |p|)` of it, or inverted onto the NURB). So each test also allows
        // `gamma_11 max(|rx|, |ry|) (1 + |t|)`.
        let max_radius = self.radius_x.abs().max(self.radius_y.abs());
        let rounding =
            |step_deg: f64| gamma(11) * max_radius * (1.0 + (step_deg * PI / 180.0).abs());
        let smp_count = 5u32;
        for ii in 0..smp_count {
            // get equivalent Nurb and STEP params
            let step_t = self
                .anal_domain
                .evaluate(f64::from(ii) / f64::from(smp_count - 1));
            // (status ignored: a failed conversion leaves the polar table's guess)
            let Some(nurb_t) = self
                .polar
                .convert_to_nurbs_parameter_or_written(k, self, step_t, 0.0)?
            else {
                return Err(SolidError::invalid_input(
                    OP_ASSERT,
                    "STEP parameter not convertible (upstream: uninitialised)",
                ));
            };

            // Evaluate the points (status ignored)
            let nurb_point = ignored(self.base.evaluate_point(nurb_t))?.unwrap_or(Vec3::UNDEF);
            let step_point = self.step_point(step_t);
            let point_zero = EFF_ZERO * 100.0 * (1.0 + nurb_point.max_dimension());
            let scaled_zero = point_zero + rounding(step_t);

            // Points are equal - others vary by a small amount
            let dist = (nurb_point - step_point).length();
            rtn &= report(
                &mut list,
                key,
                (labels::ELLIPSE_TYPE, self.class_string()),
                0,
                1,
                dist < scaled_zero,
                scaled_zero,
                dist,
            )?;

            // every Nurb Point must lie on the Ellipse
            let step_param = self.step_inversion(k, nurb_point, false, 0.0).0;
            let check_point = self.step_point(step_param);
            let check_dist = (check_point - nurb_point).length();
            let check_zero = point_zero + rounding(step_param);
            rtn &= report(
                &mut list,
                key,
                (labels::ELLIPSE_TYPE, self.class_string()),
                0,
                2,
                check_dist < check_zero,
                check_zero,
                check_dist,
            )?;
        }

        // all done
        Ok(rtn)
    }

    /// Reads an ellipse (or, with `circle`, a circle: `SmCircle::ReadFromDB`, which has
    /// no data of its own) written by `WriteToDB` (`ReadFromDB`): center, X axis, Y
    /// axis (three values each), domain ends, X and Y radius, the inside-out flag (one
    /// group per line in ASCII files), the polar converter
    /// ([`PolarConversion::read_from_db`]), then the B-spline base record
    /// ([`BSplineCurve::read_from_db`]). The placement and domain are set with their
    /// statuses ignored; the NURB is the stored one (the converter is not rebuilt).
    /// A 3D record read for `dim == 2` is made 2D by [`Self::convert_to_2d`].
    /// Unreadable ASCII values keep their defaults.
    ///
    /// # Errors
    ///
    /// A failed binary read of the ellipse data; the errors of
    /// [`PolarConversion::read_from_db`]; [`SolidError::Unported`] from the base
    /// reader (its other errors are ignored, as upstream).
    fn read_from_db(
        k: &Kernel,
        db: &mut DatabaseReader,
        dim: u64,
        version: u64,
        circle: bool,
    ) -> Result<Self> {
        // init output object
        let mut e = Self::empty(3);
        e.circle = circle;

        // locals
        let mut orig = Vec3::UNDEF;
        let mut x = Vec3::UNDEF;
        let mut y = Vec3::UNDEF;
        let mut anal = [0.0f64; 2];
        let mut radius_x = 0.0f64;
        let mut radius_y = 0.0f64;
        let mut inside_out = false;

        if db.file_type() == FileType::Ascii {
            for v in [&mut orig, &mut x, &mut y] {
                if let Some(s) = db.in_stream_mut() {
                    for c in [&mut v.x, &mut v.y, &mut v.z] {
                        extract(s, c);
                    }
                }
                db.go_to_next_line();
            }
            if let Some(s) = db.in_stream_mut() {
                for c in &mut anal {
                    extract(s, c);
                }
            }
            db.go_to_next_line();
            for c in [&mut radius_x, &mut radius_y] {
                if let Some(s) = db.in_stream_mut() {
                    extract(s, c);
                }
                db.go_to_next_line();
            }
            if let Some(v) = db.in_stream_mut().and_then(InputStream::extract_int) {
                inside_out = v != 0;
            }
            db.go_to_next_line();
        } else {
            for v in [&mut orig, &mut x, &mut y] {
                v.x = db.read_double()?;
                v.y = db.read_double()?;
                v.z = db.read_double()?;
            }
            anal[0] = db.read_double()?;
            anal[1] = db.read_double()?;
            radius_x = db.read_double()?;
            radius_y = db.read_double()?;
            inside_out = db.read_boolean()? != 0;
        }

        // PolarConverter - read directly into empty analytic
        if db.file_type() == FileType::Ascii {
            db.go_to_next_line();
        }
        e.polar = PolarConversion::read_from_db(db)?;

        // load the obj
        let _ = e.position.set_canonical(orig, x, y);
        let _ = e.anal_domain.set_min_max(anal[0], anal[1]);
        e.radius_x = radius_x;
        e.radius_y = radius_y;
        e.inside_out = inside_out;

        // read the base type (status ignored upstream); its 2D fix-up of a 3D record
        // calls the ellipse's ConvertTo2D, so it is done here
        if let Some(b) = ignored(BSplineCurve::read_from_db(db, 3, version))? {
            let read_dim = b.dim;
            e.base = b;
            if dim == 2 && read_dim == 3 {
                ignore_status(e.convert_to_2d(k))?;
            }
        }

        // all done
        Ok(e)
    }

    /// Sets the STEP domain to `domain` (degrees) and makes the NURB of a free, not
    /// inside-out ellipse over it, closing it only when the domain is a full turn to
    /// within `closure_tol_deg` degrees (`N_CreateEllipticalArcTol` with that angle
    /// tolerance), and sets it (rebuilding the polar converter). Not upstream
    /// (solidcore#3442): [`Self::make_nurb`]'s fixed `0.01` degree tolerance closes an
    /// arc that falls short of a full turn by less than that, its last point moved
    /// onto its first, and its domain check turns an end within `1e-4` degrees of 360
    /// into 360; [`Ellipse::arc`] asks for its own angular tolerance instead.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an inside-out ellipse or one not of dimension 3; `SM_ERR`
    /// when NLib fails (the old NURB is kept).
    fn make_open_arc_nurb(
        &mut self,
        k: &Kernel,
        domain: Extent1d,
        closure_tol_deg: f64,
    ) -> Result<()> {
        if self.inside_out || self.base.dim != 3 {
            return Err(SolidError::invalid_input(
                OP_MAKE_NURB,
                "an open arc's NURB is made for a 3D ellipse the right way out",
            ));
        }
        self.anal_domain = domain;
        let arc = EllipseArc {
            center: self.position.origin(),
            x: self.position.x_axis(),
            y: self.position.y_axis(),
            r1: self.radius_x,
            r2: self.radius_y,
            start: self.start_angle_deg(),
            end: self.end_angle_deg(),
        };
        let made = elliptical_arc_tol_with_work(
            &arc,
            closure_tol_deg,
            ConicType::Quadratic,
            k.context.proof_work(),
        );
        charge_query(k, Some(0), OP_MAKE_NURB)?;
        let cur = made.map_err(SolidError::nurbs_routine(OP_MAKE_NURB))?;
        let result = ignore_status(self.set_from_gw_nurb(k, Some(&cur)));
        charge_query(k, Some(0), OP_MAKE_NURB)?;
        result
    }

    /// The points of the ellipse solving `operation` for `test_point`, as STEP angles
    /// (`GlobalPointSolveSTEP`): `SmCurve::GlobalPointSolve` over the natural interval
    /// ([`Curve::global_point_solve`] on a copy of the ellipse), each solution
    /// parameter then mapped to the STEP domain end (NURB ends within `SM_EFF_ZERO`,
    /// swapped when inside out) or inverted (`STEPInversion`). The solutions name no
    /// object.
    ///
    /// # Errors
    ///
    /// Those of the global solve and the evaluations.
    fn global_point_solve_step(
        &self,
        k: &Kernel,
        operation: SolverOperation,
        test_point: Point3,
        distance_tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<Vec<Solution<ObjectRef>>> {
        // ellipse locals (the Z axis is unused upstream)
        let _z_axis = self.position.z_axis();

        // Drop the point using NURBS-based solver
        let nurb_ivl = self.base.natural_interval();
        let curve = Curve::from(self.clone());
        let opts = GlobalPointSolveOptions {
            target_distance,
            handle: Some(SelfHandle(nurb_ivl)),
            ..GlobalPointSolveOptions::default()
        };
        let sols = curve.global_point_solve(
            k,
            &nurb_ivl,
            operation,
            test_point,
            distance_tol,
            requested,
            &opts,
        )?;

        // Convert NURBS solutions to STEP solutions
        let mut out = Vec::new();
        for sol in sols.as_slice() {
            let mut r: Solution<ObjectRef> = Solution::new();
            r.solution_type = sol.solution_type;
            r.num_variables = sol.num_variables;
            r.start = sol.start;
            r.end = sol.end;
            r.num_objects = sol.num_objects; // (objects: this curve, not named here)
            r.nodes = sol.nodes;

            let t = r.start.parameters[0];
            let point_on_curve = self.base.evaluate_point(t)?;

            // First take care of start and end equivalents
            if (nurb_ivl.min() - t).abs() < EFF_ZERO {
                r.start.parameters[0] = if self.inside_out {
                    self.anal_domain.max()
                } else {
                    self.anal_domain.min()
                };
            } else if (nurb_ivl.max() - t).abs() < EFF_ZERO {
                r.start.parameters[0] = if self.inside_out {
                    self.anal_domain.min()
                } else {
                    self.anal_domain.max()
                };
            } else {
                r.start.parameters[0] = self.step_inversion(k, point_on_curve, false, 0.0).0;
            }
            out.push(r);
        }

        // all done
        Ok(out)
    }

    /// Joins `other` onto this ellipse at this curve's start (`join_end_this == 0`) or
    /// end (`1`) and `other`'s start or end (NURB ends; `JoinWith`). `other` must be an
    /// ellipse of the same geometry (radii, center, normal up to sign, and for a
    /// non-circle X and Y axes up to sign, all within the gap tolerance: `gap_tol` or
    /// `max(rx, ry) * 1000 sqrt(SM_EFF_ZERO)`) whose join point is within the
    /// tolerance of this one's. The STEP domain grows to `other`'s far end (the full
    /// ellipse when that end falls inside this domain) and the NURB is rebuilt
    /// (status ignored).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `other` is not an ellipse or the geometry checks fail.
    fn join_with(
        &mut self,
        k: &Kernel,
        join_end_this: u64,
        other: &Curve,
        join_end_other: u64,
        gap_tol: Option<f64>,
        owner: Option<ObjectRef>,
    ) -> Result<()> {
        // the other curve must actually be an SmEllipse
        let CurveKind::Ellipse(other_ell) = other.kind() else {
            return Err(SolidError::curve(OP_JOIN, CurveFailure::JoinOtherKind));
        };

        // Get geometric info.
        let this_c = self.canonical();
        let that_c = other_ell.canonical();
        let (placement_this, rad1_this, rad2_this) =
            (this_c.position, this_c.radius_x, this_c.radius_y);
        let (placement_that, rad1_that, rad2_that) =
            (that_c.position, that_c.radius_x, that_c.radius_y);

        // Get a tolerance to use.
        let tol = gap_tol
            .unwrap_or_else(|| max2(self.x_radius(), self.y_radius()) * EFF_ZERO_SQRT * 1000.0);

        // Each geometry check that fails says what differs and by how much.
        let mismatch = |check, off| {
            SolidError::curve(
                OP_JOIN,
                CurveFailure::JoinMismatch {
                    check,
                    off,
                    tolerance: tol,
                },
            )
        };

        // Same curve? Geometry checks:
        if (rad1_this - rad1_that).abs() > tol {
            return Err(mismatch(JoinCheck::RadiusX, (rad1_this - rad1_that).abs()));
        }
        if (rad2_this - rad2_that).abs() > tol {
            return Err(mismatch(JoinCheck::RadiusY, (rad2_this - rad2_that).abs()));
        }

        if !placement_this
            .origin()
            .closer_than(tol, placement_that.origin())
        {
            return Err(mismatch(
                JoinCheck::Centre,
                placement_this.origin().distance(placement_that.origin()),
            ));
        }

        // We do need the same normals though, plus or minus.
        let mut cross = placement_this.z_axis().cross(placement_that.z_axis());
        if cross.length() > tol {
            return Err(mismatch(JoinCheck::Normal, cross.length()));
        }

        // If circular, then we're good to go, otherwise x and y axes must be compatible.
        if (rad2_this - rad1_this).abs() > tol {
            cross = placement_this.x_axis().cross(placement_that.x_axis());
            if cross.length() > tol {
                return Err(mismatch(JoinCheck::XAxis, cross.length()));
            }
            cross = placement_this.y_axis().cross(placement_that.y_axis());
            if cross.length() > tol {
                return Err(mismatch(JoinCheck::YAxis, cross.length()));
            }
        }

        // Make sure that the points of join ends are close enough (GetEnds, status
        // ignored).
        let ends = |c: &BSplineCurve| -> Result<(Point3, Point3)> {
            Ok(ignored(c.ends())?.map_or((Vec3::UNDEF, Vec3::UNDEF), |e| (e.start, e.end)))
        };
        let (this_start, this_stop) = ends(&self.base)?;
        let (other_start, other_stop) = ends(&other_ell.base)?;

        // Sort out which are the common point vs. the new end points.
        let this_common = if join_end_this == 1 {
            this_stop
        } else {
            this_start
        };
        let (other_common, other_end) = if join_end_other == 1 {
            (other_stop, other_start)
        } else {
            (other_start, other_stop)
        };

        // Check join-point distance.
        if this_common.distance(other_common) > tol {
            return Err(mismatch(
                JoinCheck::JoinPoint,
                this_common.distance(other_common),
            ));
        }

        // Passed all tests, good to go.  Modify ourself.
        let orig_domain = self.anal_domain;

        let inside_out_flag = u64::from(self.inside_out);
        if join_end_this == inside_out_flag {
            let v = self.anal_domain.max() - 360.0;
            self.anal_domain.add_value(v);
        } else {
            let v = self.anal_domain.min() + 360.0;
            self.anal_domain.add_value(v);
        }

        let new_ellipse_angle = self.step_inversion(k, other_end, false, 0.0).0;

        // change it only if the dropped param is outside the original domain
        if !orig_domain.contains_value(new_ellipse_angle, EFF_ZERO) {
            self.anal_domain = orig_domain;
            self.anal_domain.add_value(new_ellipse_angle);
        }

        // And update the Nurbs (statuses ignored).
        ignore_status(self.make_nurb_owned(k, owner))?;
        self.notify(k, NotifyOperation::PostEdit)?;

        Ok(())
    }

    /// Trims the ellipse to the NURB interval `trim_interval` (`Trim`): nothing when the
    /// natural interval is inside it (`SM_EFF_ZERO`); else the interval is snapped
    /// (`SmBSplineCurve::Trim`, [`TrimMode::IntervalOnly`]; with that mode nothing
    /// more), its ends are converted to STEP angles (statuses ignored), the NURB is
    /// trimmed without notification, the STEP domain set to the angles (swapped when
    /// inside out; status ignored) and the polar converter rebuilt, and with
    /// [`TrimMode::Notify`] rebuilt again by the post-edit notification.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineCurve::trim`]; `InvalidInput` when an end cannot be converted
    /// (upstream: an uninitialised angle).
    fn trim(&mut self, k: &Kernel, trim_interval: &mut Extent1d, mode: TrimMode) -> Result<()> {
        self.trim_with_zone_tol(
            k,
            trim_interval,
            mode,
            crate::geom::tol::zone_tol_3d(k, crate::geom::tol::SmallTopoType::NormalSize),
        )
    }
}
