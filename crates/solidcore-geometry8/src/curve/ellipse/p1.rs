// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmEllipse` and `SmCircle`, part 1: the circle class, construction and copying,
//! the NURB build and its edits (2D conversion, STEP domain changes, joins,
//! reversal, trimming), the NURB to STEP parameter conversion, the STEP global
//! point solve, validity checks and database reading.
//!
//! Upstream: `source/SMLib/src/SmEllipse.cpp`, `source/SMLib/src/SmCircle.cpp`,
//! `source/SMLib/inc/SmCircle.h`.
//!
//! | Rust                                               | Upstream                                          |
//! |----------------------------------------------------|---------------------------------------------------|
//! | [`Ellipse::new`] (in `p2`)                          | `SmEllipse(Center, XAxis, YAxis, AnalDomain, ..)` |
//! | [`Ellipse::copy`], `Clone`                         | `SmEllipse(const SmEllipse&)`, `SmEllipse::Copy`  |
//! | [`Ellipse::create_canonical`]                      | `SmEllipse::CreateCanonical`                      |
//! | [`Ellipse::new_circle`]                            | `SmCircle(Center, XAxis, YAxis, AnalDomain, dRadius, ..)` |
//! | [`Ellipse::circle_from_3_points`]                  | `SmCircle(StartPoint, MidPoint, EndPoint, ..)`    |
//! | [`Ellipse::empty_circle`]                          | `SmCircle()`                                      |
//! | [`Ellipse::copy`] (circle)                         | `SmCircle(const SmCircle&)`, `SmCircle::Copy`     |
//! | [`Ellipse::create_canonical_circle`]               | `SmCircle::CreateCanonical`                       |
//! | `Drop` (implicit)                                  | `~SmCircle`                                       |
//! | [`Ellipse::approx_eq`] (in `p2`)                   | `SmCircle::operator==`                            |
//! | [`Ellipse::radius`], [`Ellipse::set_radius`]       | `SmCircle::GetRadius`, `SmCircle::SetRadius`      |
//! | [`Ellipse::is_circle_class`], [`Ellipse::kind_of`] | `SmCircle_TYPE` objects, `SmCircle::IsKindOf`     |
//! | [`Ellipse::type_code`], [`Ellipse::type_string`], [`Ellipse::class_string`] (in `p2`), [`CIRCLE_CLASS_TYPE`] | `SmCircle::GetType`, `GetTypeString`, `GetClassString`, `GetClassType` |
//! | [`Ellipse::is_arc`]                                | `SmCircle::IsArc`                                 |
//! | [`Ellipse::is_nurb_curve_circle`]                  | `SmCircle::IsNurbCurveCircle`                     |
//! | [`Ellipse::create_simple_offset`]                  | `SmCircle::CreateSimpleOffset`                    |
//! | [`Ellipse::assert_valid`]                          | `SmEllipse::AssertValid`, `SmCircle::AssertValid` |
//! | [`Ellipse::read_from_db`]                          | `SmEllipse::ReadFromDB`, `SmCircle::ReadFromDB`   |
//! | [`Ellipse::write_to_db`]                           | `SmEllipse::WriteToDB`, `SmCircle::WriteToDB`     |
//! | [`Ellipse::convert_to_2d`]                         | `SmEllipse::ConvertTo2D`                          |
//! | [`Ellipse::convert_t_from_nurbs_to_step`]          | `SmEllipse::ConvertTFromNURBSToSTEP`              |
//! | [`Ellipse::adjust_step_interval`]                  | `SmEllipse::AdjustSTEPInterval`                   |
//! | [`Ellipse::global_point_solve_step`]               | `SmEllipse::GlobalPointSolveSTEP`                 |
//! | [`Ellipse::join_with`]                             | `SmEllipse::JoinWith`                             |
//! | [`Ellipse::make_nurb`], [`Ellipse::make_nurb_owned`], [`Ellipse::make_nurb_owned_with_edge_tol`] | `SmEllipse::MakeNurb` |
//! | [`Ellipse::make_open_arc_nurb`]                    | not upstream (solidcore#3442)                     |
//! | [`Ellipse::notify`]                                | `SmEllipse::Notify`                               |
//! | [`Ellipse::reverse_parameterization`]              | `SmEllipse::ReverseParameterization`              |
//! | [`Ellipse::trim`]                                  | `SmEllipse::Trim`                                 |
//! | [`Ellipse::edit_parameterization`]                 | `SmBSplineCurve::EditParameterization` on an ellipse (virtual `MakeNurb`, `Notify`) |
//! | `Clone` of [`PolarConversion`]                     | `SmPolarConversion(crContext, crSource)`          |
//! | [`PolarConversion::convert_to_polar_parameter`]    | `SmPolarConversion::ConvertToPolarParameter`      |
//! | [`PolarConversion::is_current`]                    | `SmPolarConversion::IsCurrent`                    |
//! | [`PolarConversion::assert_valid`]                  | `SmPolarConversion::AssertValid`                  |
//! | [`PolarConversion::read_from_db`], [`PolarConversion::read_from_db_with_curve`] | `SmPolarConversion::ReadFromDB` (ellipse back pointer; null back pointer, from `SmSurfOfRevolution::ReadFromDB`) |
//! | [`PolarConversion::write_to_db`]                   | `SmPolarConversion::WriteToDB`                    |
//!
//! Deviations:
//! - **Collapsed STEP edits (#428, WR-211).** `AdjustSTEPInterval` refuses inverted
//!   and non-finite STEP intervals and empty or non-finite converted NURBS intervals
//!   before mutation, where upstream installs them. Not upstream (#17062): a STEP
//!   interval or converted NURBS interval no longer than the conversion's own rounding
//!   of its two ends (`gamma_8` of the magnitudes the conversion adds and subtracts,
//!   [`Ellipse::adjust_step_interval`]) is empty too and refused the same way.
//! - **Projected 2D semi-axes (#2140, WR-31).** `ConvertTo2D` passes the extremal
//!   projected-radius quadratic to `SolveQuadraticEqn` in ascending `[C, B, A]`
//!   order, evaluates the second semi-axis at `dThetaYRad` (`theta_x_rad + HALF_PI`
//!   when linear) instead of reusing `dThetaXRad`, and aligns a full-turn STEP
//!   domain with the projected NURB seam before `SetUpPolarConversion`.
//! - **Rounding of the analytic form (WR-741).** `AssertValid`'s tests 1 and 2 also
//!   allow `gamma_11 max(|rx|, |ry|) (1 + |t|)` (`t` in radians), the rounding the angle
//!   and the evaluation of `o + rx cos(t) X + ry sin(t) Y` carry: a near-degenerate
//!   ellipse (radii 1.8e7 and 8) makes it larger than `100 SM_EFF_ZERO (1 + |p|)`.
//! - **Circle class.** `SmCircle` derives from `SmEllipse` without data of its own;
//!   it is an [`Ellipse`] whose `circle` flag is set ([`Ellipse::is_circle_class`]),
//!   which picks the circle's type, its `IsKindOf`, `IsArc`, `CreateSimpleOffset` and
//!   `AssertValid` overrides and its B-spline form (`SM_CF_CIRCULAR_ARC`). The
//!   geometric test [`Ellipse::is_circle`] (`IsCircle`) is unrelated.
//! - **Owner.** The owner (`m_pOwner`) lives in the [`crate::curve::curve::Curve`]
//!   wrapper; the methods that make the NURB take it as an argument (`None` for a
//!   free ellipse). `MakeNurb` of an ellipse owned by an edge (or by an edge use or
//!   a curve, whose owner chain may reach one: `GetEdge`) needs the edge's zone
//!   tolerance (`SmTol::GetZoneTol3d(const SmObject*)`, unit `topology.brep_p1`);
//!   one owned by a surface of extrusion or revolution needs its generator range
//!   (units `surface.surf_of_extrusion_p1`, `surface.surf_of_revolution_p1`). These
//!   return [`SolidError::Unported`], except where the caller resolved the edge's
//!   tolerance ([`Ellipse::make_nurb_owned_with_edge_tol`]: the curve cache of an edge
//!   curve, and a curve carrying its edge's tolerance,
//!   [`crate::curve::curve::Curve::owner_zone_tol_3d`]).
//!   Trimming accepts a caller-resolved owning edge tolerance through
//!   `trim_with_zone_tol`; public ownerless trimming uses the system tolerance.
//! - **Notifications.** `Notify(SM_NO_POST_EDIT)` rebuilds the polar converter
//!   (status ignored); the other operations only drop caches the ellipse does not
//!   own here, and `SM_NO_UNKNOWN` only logs. `SmCurve::Notify`'s cache bookkeeping
//!   belongs to the [`crate::curve::curve::Curve`] wrapper.
//! - **Polar converter.** As in `p2`, the converter's curve is always the owning
//!   ellipse (borrowed). `SmPolarConversion::ReadFromDB` of a converter that owns a
//!   copy of its curve (`bHasCurve`, never written for an ellipse's own converter)
//!   returns `InvalidInput`; [`PolarConversion::read_from_db_with_curve`] (added by
//!   `surface.surf_of_revolution_p3`) reads that copy for the surface of revolution's
//!   converter, which owns its sweep circle.
//! - **Undefined behaviour.** Where upstream would read an uninitialised value (an
//!   unreadable ASCII count or flag, a failed `ConvertTFromSTEPToNURBS` in
//!   `AssertValid`, a missing polar curve in `ConvertToPolarParameter`'s callers,
//!   `ConvertTo2D`'s quadratic without a root (with one root `dThetaYRad` reads the
//!   uninitialised second: here `theta_x_rad + HALF_PI`), the 3-point circle of
//!   collinear points) or index past a table (polar tables shorter than the knot
//!   list), the port returns [`SolidError::InvalidInput`] (or the solver's status).
//! - **Statuses ignored upstream** stay ignored, except [`SolidError::Unported`],
//!   which always propagates. `SmBoolean` values read from a database are taken as
//!   `!= 0`.
//! - **Arguments.** Out-params become return values; `SmContext` arguments, the
//!   arguments upstream marks `NotUsed` (`GlobalPointSolveSTEP`'s interval and
//!   vectors, `IsArc`'s sample count and tolerance, `ReadFromDB`'s type) and debug
//!   flags (`Trim`'s `bSkipDebugCheck`) are dropped. `AssertValid` takes the keys
//!   naming the ellipse and its polar converter in reports and `level_given` for
//!   `SM_LEVEL_GIVEN` (the other levels run every check used here).
//! - **Back-edges.** `SmCurve::IsArc` of a non-circular ellipse (inside
//!   `SmBSplineCurve::CreateSimpleOffset`) is the base class of unit `curve.curve_p5`
//!   ([`crate::curve::curve::p5::is_arc_base`]) on the ellipse's NURB.
//! - **`IsNurbCurveCircle`.** The `SmCircle*&` out-param is the returned `Option`
//!   (`None` for `FALSE`), the defaulted `dToleranceScale` an `Option` (`None`: `1.0`);
//!   the `SmBSplineCurve*` is a [`Curve`] whose kind must derive from `SmBSplineCurve`
//!   (B-spline, ellipse, circle, line, parabola, hyperbola), others are
//!   [`SolidError::InvalidInput`]. The ignored `EvaluatePoint` status propagates.
pub(crate) use ::solidcore_geometry4::curve::ellipse::p1::*;
pub(crate) use ::solidcore_geometry6::curve::ellipse::p1::*;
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
pub trait PolarConversionInGeometry8: Sized {
    fn convert_to_polar_parameter(
        &self,
        k: &Kernel,
        curve: &Ellipse,
        nurbs_param: f64,
    ) -> Result<(f64, bool)>;
}

impl PolarConversionInGeometry8 for PolarConversion {
    /// The STEP angle in degrees of the NURB parameter `nurbs_param` of `curve` (the
    /// ellipse owning this table) and whether the conversion is exact (always, when it
    /// succeeds) (`ConvertToPolarParameter`). The NURB ends (within `SM_EFF_ZERO`) map
    /// to the STEP domain ends (swapped for an inside-out ellipse); other parameters
    /// are evaluated and inverted (`STEPInversion`). On a closed curve the seam
    /// parameter returns the angle of its own end of the domain (`-/+ 360`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when the table has no curve; `InvalidInput` when the
    /// tables are shorter than the closed-curve checks read.
    fn convert_to_polar_parameter(
        &self,
        k: &Kernel,
        curve: &Ellipse,
        nurbs_param: f64,
    ) -> Result<(f64, bool)> {
        // Can't do anything if not set.
        if !self.has_curve {
            return Err(SolidError::curve(
                OP_TO_POLAR,
                CurveFailure::PolarConversionNotSetUp,
            ));
        }

        // avoid roundoff errors at boundaries
        let anal_ivl = curve.step_interval();
        let nurb_ivl = curve.base.natural_interval();
        let point_type = nurb_ivl.classify_point(nurbs_param, EFF_ZERO);

        // switch on ePointType - map boundary values and invert internal values
        let mut polar_deg = match point_type {
            ExtentPointType::Start => {
                if curve.inside_out {
                    anal_ivl.max()
                } else {
                    anal_ivl.min()
                }
            }
            ExtentPointType::End => {
                if curve.inside_out {
                    anal_ivl.min()
                } else {
                    anal_ivl.max()
                }
            }
            ExtentPointType::Both
            | ExtentPointType::Outside
            | ExtentPointType::Unknown
            | ExtentPointType::Inside => {
                // use a conversion based arcTan2 (EvaluatePoint status ignored)
                let point = ignored(curve.base.evaluate_point(nurbs_param))?.unwrap_or(Vec3::UNDEF);
                let mut angle = curve.step_inversion(k, point, false, 0.0).0;
                // Not upstream (#34632): `step_inversion` wraps an angle just below `anal_ivl.min()`
                // past `EFF_ZERO_DEG` into `[anal_ivl.min(), anal_ivl.min() + 360)`, leaving it
                // near `anal_ivl.min() + 360` above `anal_ivl.max()`. On a partial arc, a caller
                // that linearly clamps to `anal_ivl` (such as `Cone::evaluate_step_into`) then
                // jumps to `anal_ivl.max()` instead of `anal_ivl.min()`. Keep an outside angle on
                // the nearer side of `anal_ivl`.
                if angle > anal_ivl.max() {
                    let down = angle - 360.0;
                    if anal_ivl.min() - down < angle - anal_ivl.max() {
                        angle = down;
                    }
                }
                angle
            }
        };

        let exact = true;

        // make sure to return the proper end value for closed curve seam conversions.
        // The seam adjustments only apply at the ends of the knot/angle tables, so test those
        // cheap conditions first and evaluate IsClosed() (three curve evaluations) only there.
        if !self.natural_knots.is_empty() && !self.angles.is_empty() {
            let inside_out = curve.inside_out;
            let knots = &self.natural_knots;
            let angles = &self.angles;
            let last = knots.len().wrapping_sub(1);
            let last_angle = angles.len().wrapping_sub(1);
            let scaled_zero =
                (at(knots, last, OP_TO_POLAR)? - at(knots, 0, OP_TO_POLAR)?) / 360.0 * EFF_ZERO_DEG;
            let same = |a: f64, b: f64, tol: f64| are_same_to_tol(a, b, tol);

            // when values are at opposing ends - move the end angle
            let move_to_min = if inside_out {
                same(nurbs_param, at(knots, last, OP_TO_POLAR)?, scaled_zero)
                    && same(polar_deg, at(angles, 0, OP_TO_POLAR)?, EFF_ZERO_DEG)
            } else {
                same(nurbs_param, at(knots, 0, OP_TO_POLAR)?, scaled_zero)
                    && same(
                        polar_deg,
                        at(angles, last_angle, OP_TO_POLAR)?,
                        EFF_ZERO_DEG,
                    )
            };
            let move_to_max = !move_to_min
                && if inside_out {
                    same(nurbs_param, at(knots, 0, OP_TO_POLAR)?, scaled_zero)
                        && same(
                            polar_deg,
                            at(angles, last_angle, OP_TO_POLAR)?,
                            EFF_ZERO_DEG,
                        )
                } else {
                    same(nurbs_param, at(knots, last, OP_TO_POLAR)?, scaled_zero)
                        && same(polar_deg, at(angles, 0, OP_TO_POLAR)?, EFF_ZERO_DEG)
                };

            if (move_to_min || move_to_max)
                && is_closed_base(k, &curve.base, &curve.base.natural_interval(), 0.0)?
            {
                // increment, rather than PolarParam = min/maxAngle, to preserve tolerances
                if move_to_min {
                    polar_deg -= 360.0;
                } else {
                    polar_deg += 360.0;
                }
            }
        }

        // all done
        Ok((polar_deg, exact))
    }
}

// ---- the ellipse and circle -----------------------------------------------------------

/// Methods of [`Ellipse`] that need more than its own crate has.
pub trait EllipseInGeometry8: Sized {
    fn new_circle(
        k: &Kernel,
        center: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        domain: Extent1d,
        radius: f64,
        opts: &EllipseOptions<'_>,
    ) -> Result<Self>;
    fn copy(&self, k: &Kernel) -> Result<Self>;
    fn copy_with_source(
        &self,
        k: &Kernel,
    ) -> Result<(Self, crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome)>;
    fn copy_impl(
        &self,
        k: &Kernel,
        collect_source: bool,
    ) -> Result<(Self, crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome)>;
    fn ensure_nurb_for_assert(&mut self, k: &Kernel) -> Result<()>;
    fn convert_to_2d(&mut self, k: &Kernel) -> Result<()>;
    fn convert_t_from_nurbs_to_step(&self, k: &Kernel, nurbs_param: f64) -> Result<f64>;
    fn convert_t_from_nurbs_to_step_exact(
        &self,
        k: &Kernel,
        nurbs_param: f64,
    ) -> Result<(f64, bool)>;
    fn make_nurb(&mut self, k: &Kernel) -> Result<()>;
    fn make_nurb_owned(&mut self, k: &Kernel, owner: Option<ObjectRef>) -> Result<()>;
    fn make_nurb_owned_with_edge_tol(
        &mut self,
        k: &Kernel,
        owner: Option<ObjectRef>,
        edge_zone_tol_3d: Option<f64>,
    ) -> Result<()>;
    fn notify(&mut self, k: &Kernel, operation: NotifyOperation) -> Result<()>;
    fn edit_parameterization(
        &mut self,
        k: &Kernel,
        new_param: &Extent1d,
        notify: bool,
        owner: Option<ObjectRef>,
    ) -> Result<()>;
    fn adjust_step_interval(
        &mut self,
        k: &Kernel,
        new_interval: &Extent1d,
        owner: Option<ObjectRef>,
    ) -> Result<()>;
    fn step_to_nurbs_keeping_turns(&self, k: &Kernel, step_t: f64) -> Result<ConvertedEnd>;
    fn reverse_parameterization(
        &mut self,
        k: &Kernel,
        old_interval: &Extent1d,
        owner: Option<ObjectRef>,
    ) -> Result<Extent1d>;
    fn trim_with_zone_tol(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
    ) -> Result<()>;
    fn trim_with_zone_tol_observed(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
    ) -> Result<crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome>;
    fn trim_with_zone_tol_impl(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
        collect_source: bool,
    ) -> Result<crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome>;
}

impl EllipseInGeometry8 for Ellipse {
    /// The circle centred at `center` with `radius` along the axes `x_axis` and
    /// `y_axis` over the angular domain `domain` (degrees) (`SmCircle(Center, XAxis,
    /// YAxis, AnalDomain, dRadius, ..)`): the ellipse of [`Ellipse::new`] with both
    /// radii `radius`, of class `SmCircle` and form `SM_CF_CIRCULAR_ARC`.
    ///
    /// # Errors
    ///
    /// Those of [`Ellipse::new`].
    fn new_circle(
        k: &Kernel,
        center: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        domain: Extent1d,
        radius: f64,
        opts: &EllipseOptions<'_>,
    ) -> Result<Self> {
        let mut e = Self::new(k, center, x_axis, y_axis, domain, radius, radius, opts)?;
        e.circle = true;
        e.base.form = BSplineCurveForm::CircularArc;
        Ok(e)
    }

    /// A copy (`SmEllipse(const SmEllipse&)` and `Copy`; for a circle
    /// `SmCircle(const SmCircle&)` and `SmCircle::Copy`): the B-spline base and the
    /// ellipse data are copied, the polar converter is set up again, then the NURB is
    /// set again from this ellipse's (rebuilding the converter; statuses ignored).
    ///
    /// # Errors
    ///
    /// None but [`SolidError::Unported`] (never produced here).
    fn copy(&self, k: &Kernel) -> Result<Self> {
        self.copy_impl(k, false).map(|(copied, _)| copied)
    }

    /// The same copy, witnessing its final direct source-NURB installation.
    fn copy_with_source(
        &self,
        k: &Kernel,
    ) -> Result<(Self, crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome)> {
        self.copy_impl(k, true)
    }

    fn copy_impl(
        &self,
        k: &Kernel,
        collect_source: bool,
    ) -> Result<(Self, crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome)> {
        const OP_COPY: &str = "curve::ellipse::p1::Ellipse::copy";
        if k.context.proof_work().is_some() {
            charge_query(k, self.base.proof_base_copy_work(), OP_COPY)?;
        }
        let mut c = Self {
            base: self.base.copy(),
            position: self.position,
            anal_domain: self.anal_domain,
            radius_x: self.radius_x,
            radius_y: self.radius_y,
            polar: PolarConversion::new(),
            inside_out: self.inside_out,
            circle: self.circle,
        };

        // stop infinite recursion: don't copy underlying PolarConverter - reSet it
        ignore_status(c.set_up_polar_conversion(k))?;
        charge_query(k, Some(0), OP_COPY)?;

        // (Copy / the circle copy constructor)
        let installed = c.set_from_gw_nurb(k, self.base.gw_nurb());
        let source_installed = installed.is_ok();
        ignore_status(installed)?;
        charge_query(k, Some(0), OP_COPY)?;
        let outcome = if collect_source && source_installed {
            crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome::Preserved
        } else {
            crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome::Uncertified
        };
        Ok((c, outcome))
    }

    /// Materializes the cached NURB representation if missing (the only mutation
    /// [`Self::assert_valid_on`] performs).
    fn ensure_nurb_for_assert(&mut self, k: &Kernel) -> Result<()> {
        if self.base.nurb.is_none() {
            ignore_status(self.make_nurb(k))?;
        }
        Ok(())
    }

    /// Projects the ellipse onto the x-y plane (`ConvertTo2D`): the NURB is made 2D
    /// (status ignored), the placement's `z` values are dropped and the new axes are
    /// the projected radius vectors (when the projected axes are no longer
    /// perpendicular, the quadratic is solved in ascending `[C, B, A]` coefficient order,
    /// the second axis uses the orthogonal root `dThetaYRad`, and a full-turn STEP domain
    /// is aligned with the projected NURB seam, WR-31; upstream takes both at the angle of
    /// the first root of the extremal radius quadratic); the radii become their lengths, zero axes are replaced by the
    /// perpendicular of the other, the placement is set (`SetCanonical`, status
    /// ignored) and the polar converter rebuilt (status ignored).
    ///
    /// # Errors
    ///
    /// `InvalidInput` when the extremal radius quadratic has no root (upstream:
    /// uninitialised values).
    fn convert_to_2d(&mut self, k: &Kernel) -> Result<()> {
        if let Some(work) = k.context.proof_work() {
            let cost = match self.base.nurb.as_ref() {
                Some(nurb) => u64::try_from(nurb.storage().0)
                    .ok()
                    .and_then(|n| n.checked_mul(32))
                    .and_then(|n| n.checked_add(u64::try_from(nurb.cpts().len()).ok()?))
                    .and_then(|n| n.checked_add(40)),
                None => Some(1),
            };
            crate::nurbs::crv_basic::charge_conic_work(Some(work), cost, OP_TO_2D)?;
        }
        // modify the NURB
        ignore_status(self.base.convert_to_2d())?;
        charge_query(k, Some(0), OP_TO_2D)?;

        // Get current position
        let mut origin = self.position.origin();
        let mut x_axis = self.position.x_axis();
        let mut y_axis = self.position.y_axis();

        // convert position to 2d
        origin.z = 0.0;
        x_axis.z = 0.0;
        y_axis.z = 0.0;

        // Most times X and Y are not still perp to one another
        let x_dot_x = x_axis.dot(x_axis);
        let x_dot_y = x_axis.dot(y_axis);
        let y_dot_y = y_axis.dot(y_axis);
        let scaled_zero = EFF_ZERO;

        let rx = self.radius_x;
        let ry = self.radius_y;
        let (mut new_x, mut new_y) = if x_dot_y.abs() < scaled_zero {
            // use the projected vectors as the new ellipse vectors
            (rx * x_axis, ry * y_axis)
        } else {
            // compute new angles for min/max radius values:
            // 0 = - (R2*R1*Y*X)*t*t + (R2*R2*Y*Y-R1*R1*X*X)*t + (R1*R2*X*Y)
            // SolveQuadraticEqn takes ascending [C, B, A]; upstream passed [A, B, C].
            let coefs = [
                ry * rx * x_dot_y,
                ry * ry * y_dot_y - rx * rx * x_dot_x,
                -ry * rx * x_dot_y,
            ];
            charge_query(k, Some(56 + 32), OP_TO_2D)?;
            let sols = solve_quadratic(&coefs, scaled_zero);
            // Upstream only uses the first root: it also computes ThetaY from the second
            // (uninitialised when the solver finds one root, e.g. a degenerate radius
            // makes the equation linear) but copies ThetaX into both sNewX and sNewY
            // (WR-31). Without any root the first is uninitialised too.
            let Some(&first_root) = sols.first() else {
                return Err(SolidError::invalid_input(
                    OP_TO_2D,
                    "extremal radius quadratic without a root",
                ));
            };
            let theta_x_rad = det::atan(first_root);
            let theta_y_rad = if let Some(&second_root) = sols.get(1) {
                let mut ty = det::atan(second_root);
                if ty < theta_x_rad {
                    ty += PI;
                }
                ty
            } else {
                theta_x_rad + HALF_PI
            };

            // get max vectors for each angle
            let v = rx * det::cos(theta_x_rad) * x_axis + ry * det::sin(theta_x_rad) * y_axis;
            let w = rx * det::cos(theta_y_rad) * x_axis + ry * det::sin(theta_y_rad) * y_axis;
            (v, w)
        };

        // compute new radius values
        self.radius_x = new_x.length();
        self.radius_y = new_y.length();

        // (a circle no longer a circle and a degenerate projection are only logged)

        // compute new axis values (operator/, not the guarded operator/=)
        if self.radius_x > scaled_zero {
            new_x = Div::div(new_x, self.radius_x);
        }
        if self.radius_y > scaled_zero {
            new_y = Div::div(new_y, self.radius_y);
        }

        // Don't pass zero vectors to the SmAxis2Placement.
        if self.radius_x <= scaled_zero {
            new_x = Vec3::new(new_y.y, -new_y.x, 0.0); // = Y x Z, sNewY is unit.
        }
        if self.radius_y <= scaled_zero {
            new_y = Vec3::new(-new_x.y, new_x.x, 0.0); // = Z x X, sNewX is unit.
        }

        // modify the Position
        let _ = self.position.set_canonical(origin, new_x, new_y);

        // SetUpPolarConversion only re-derives m_vAnalDomain when shorter than 360 deg;
        // rotating XAxis shifts a closed NURB's seam away from the old domain ends.
        if self.anal_domain.length() >= 360.0 - EFF_ZERO
            && self.radius_x > scaled_zero
            && self.radius_y > scaled_zero
            && self.base.nurb.is_some()
        {
            let old_domain = self.anal_domain;
            let nat = self.base.natural_interval();
            let low_t = if self.inside_out {
                nat.max()
            } else {
                nat.min()
            };
            self.anal_domain = Extent1d::from_min_max(0.0, 360.0);
            self.base.charge_query_point(k, OP_TO_2D)?;
            if let Ok(seam_pt) = self.base.evaluate_point(low_t) {
                charge_query(k, Some(32), OP_TO_2D)?;
                let (seam_deg, _) = self.step_inversion(k, seam_pt, false, 0.0);
                let was_neg_turn = (old_domain.min() + 360.0).abs() < EFF_ZERO * 1000.0
                    && old_domain.max().abs() < EFF_ZERO * 1000.0;
                let candidate = if seam_deg > EFF_ZERO_DEG && seam_deg < 360.0 - EFF_ZERO_DEG {
                    Extent1d::from_min_max(seam_deg - 360.0, seam_deg)
                } else if was_neg_turn {
                    Extent1d::from_min_max(-360.0, 0.0)
                } else {
                    Extent1d::from_min_max(0.0, 360.0)
                };
                let same_min = (candidate.min() - old_domain.min()).abs() < EFF_ZERO * 1000.0;
                let same_max = (candidate.max() - old_domain.max()).abs() < EFF_ZERO * 1000.0;
                self.anal_domain = if same_min && same_max {
                    old_domain
                } else {
                    candidate
                };
            } else {
                self.anal_domain = old_domain;
            }
        }

        // recompute the polar conversion
        ignore_status(self.set_up_polar_conversion(k))?;
        charge_query(k, Some(0), OP_TO_2D)?;
        Ok(())
    }

    /// The STEP angle in degrees of the NURB parameter `nurbs_param`
    /// (`ConvertTFromNURBSToSTEP`: [`PolarConversion::convert_to_polar_parameter`]).
    ///
    /// # Errors
    ///
    /// As [`PolarConversion::convert_to_polar_parameter`].
    fn convert_t_from_nurbs_to_step(&self, k: &Kernel, nurbs_param: f64) -> Result<f64> {
        Ok(self.convert_t_from_nurbs_to_step_exact(k, nurbs_param)?.0)
    }

    /// [`Self::convert_t_from_nurbs_to_step`] with the polar converter's exactness: `false`
    /// where it could only solve numerically, so the angle is not a closed form's.
    ///
    /// # Errors
    ///
    /// As [`PolarConversion::convert_to_polar_parameter`].
    fn convert_t_from_nurbs_to_step_exact(
        &self,
        k: &Kernel,
        nurbs_param: f64,
    ) -> Result<(f64, bool)> {
        self.polar.convert_to_polar_parameter(k, self, nurbs_param)
    }

    /// Makes the NURB (`MakeNurb`) of a free ellipse ([`Self::make_nurb_owned`] without
    /// owner).
    ///
    /// # Errors
    ///
    /// As [`Self::make_nurb_owned`].
    fn make_nurb(&mut self, k: &Kernel) -> Result<()> {
        self.make_nurb_owned(k, None)
    }

    /// Makes the NURB (`MakeNurb`) of the ellipse owned by `owner`: the rational
    /// quadratic elliptical arc over the STEP domain (`N_CreateEllipticalArcTol` with
    /// angle tolerance `0.01` without edge; an inside-out ellipse is built over the
    /// mirrored angles with the Y axis negated). When a domain end is within `3e-4`
    /// degrees of `0`, `180` or `360` (NLib may snap it), the STEP domain is
    /// recomputed from the NURB's end points. The NURB is set (rebuilding the polar
    /// converter); a 2D ellipse is then made 2D ([`Self::convert_to_2d`], status
    /// ignored).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when NLib fails (the old NURB is gone); [`SolidError::Unported`] for an
    /// owner whose edge tolerance or generator range is needed (see the module
    /// deviations).
    fn make_nurb_owned(&mut self, k: &Kernel, owner: Option<ObjectRef>) -> Result<()> {
        self.make_nurb_owned_with_edge_tol(k, owner, None)
    }

    /// [`Self::make_nurb_owned`] given the tolerance of the edge the ellipse's owner
    /// chain reaches (`GetEdge()->GetTolerance()`), resolved by a caller that holds it
    /// (`Some` means that edge exists, whatever `owner` says). Then the arc's angle
    /// tolerance is a hundredth of that tolerance over the speed at the mid angle
    /// (`EvaluateSTEP`) \[B630\].
    ///
    /// # Errors
    ///
    /// As [`Self::make_nurb_owned`].
    fn make_nurb_owned_with_edge_tol(
        &mut self,
        k: &Kernel,
        owner: Option<ObjectRef>,
        edge_zone_tol_3d: Option<f64>,
    ) -> Result<()> {
        // free existing m_pNurb object
        self.base.nurb = None;

        // get circle origin and axis from Circle Position
        let c = self.position.origin();
        let x = self.position.x_axis();
        let mut start_ang_deg = self.start_angle_deg();
        let mut end_ang_deg = self.end_angle_deg();

        // Get X and Y vectors depending on bInsideOut flag
        let y = if self.inside_out {
            // reverse and swap Start/End angles
            let t = start_ang_deg;
            start_ang_deg = 360.0 - end_ang_deg;
            end_ang_deg = 360.0 - t;

            if start_ang_deg > 360.0 {
                start_ang_deg -= 360.0;
                end_ang_deg -= 360.0;
            }

            // negate the Y vector
            -self.position.y_axis()
        } else {
            self.position.y_axis()
        };

        // Convert 3d tolerance to Angle tol [B630]: GetEdge()
        let angle_tol = if let Some(z_tol_3d) = edge_zone_tol_3d {
            let approx_tol_3d = z_tol_3d / 100.;

            let mid_p = (start_ang_deg + end_ang_deg) / 2.0;
            charge_query(k, Some(72 + 16), OP_MAKE_NURB)?;
            let point_and_der = self.evaluate_step(mid_p, 1)?;
            let der = point_and_der.get(1).copied().ok_or_else(|| {
                SolidError::curve(
                    OP_MAKE_NURB,
                    CurveFailure::Defect {
                        why: "the ellipse's own evaluation, asked for one derivative, \
                                  returned no first derivative",
                    },
                )
            })?;

            approx_tol_3d / der.length()
        } else if owner.is_some_and(|o| {
            o.type_code == EDGE_TYPE
                || o.type_code == EDGEUSE_TYPE
                || crate::curve::curve::p2::is_kind_of(o.type_code)
        }) {
            // DISPATCH GAP: SmTol::GetZoneTol3d(const SmObject*) (geom.tol, green) on an opaque handle. Every
            // arm it dispatches to is ported (topology::{vertex, edge, face::p2, edgeuse::p1}::tolerance,
            // Brep::tolerance) but each takes `&Brep` and none is in scope here; wire once this code
            // receives the owning B-rep
            return Err(SolidError::Unported {
                upstream: "SmTol::GetZoneTol3d(const SmObject*)",
                unit: "geom.tol",
            });
        } else {
            DEFAULT_ANGLE_TOL // Preserves behavior (0.01)
        };

        // Build the circular arc
        let arc = EllipseArc {
            center: c,
            x,
            y,
            r1: self.radius_x,
            r2: self.radius_y,
            start: start_ang_deg,
            end: end_ang_deg,
        };
        let made = elliptical_arc_tol_with_work(
            &arc,
            angle_tol,
            ConicType::Quadratic,
            k.context.proof_work(),
        );
        charge_query(k, Some(0), OP_MAKE_NURB)?;
        let cur = made.map_err(SolidError::nurbs_routine(OP_MAKE_NURB))?;

        // when arc's domain may have been modified
        if is_zero_to_tol(start_ang_deg, 3.0e-4)
            || is_zero_to_tol(180.0 - start_ang_deg, 3.0e-4)
            || is_zero_to_tol(360.0 - start_ang_deg, 3.0e-4)
            || is_zero_to_tol(end_ang_deg, 3.0e-4)
            || is_zero_to_tol(180.0 - end_ang_deg, 3.0e-4)
            || is_zero_to_tol(360.0 - end_ang_deg, 3.0e-4)
        {
            // compute analytic domain from curve: get curve endPoints
            let cpts = cur.cpts();
            let start_pt = to_euclid(cpts.first().copied().ok_or_else(empty_nurb)?);
            let end_pt = to_euclid(cpts.last().copied().ok_or_else(empty_nurb)?);

            // convert endPoints to ellipse angles
            charge_query(k, Some(32), OP_MAKE_NURB)?;
            let (mut anal_start, _) = self.step_inversion(k, start_pt, false, 0.0);
            charge_query(k, Some(32), OP_MAKE_NURB)?;
            let (mut anal_end, _) = self.step_inversion(k, end_pt, false, 0.0);

            // Reset these to our analytic values.
            start_ang_deg = if self.inside_out {
                self.end_angle_deg()
            } else {
                self.start_angle_deg()
            };
            end_ang_deg = if self.inside_out {
                self.start_angle_deg()
            } else {
                self.end_angle_deg()
            };

            // watch out for periodicity
            if !is_zero_to_tol(anal_start - start_ang_deg, 3.0e-3) {
                if is_zero_to_tol(anal_start + 360.0 - start_ang_deg, 3.0e-3) {
                    anal_start += 360.0;
                }
                if is_zero_to_tol(anal_start - 360.0 - start_ang_deg, 3.0e-3) {
                    anal_start -= 360.0;
                }
            }
            if !is_zero_to_tol(anal_end - end_ang_deg, 3.0e-3) {
                if is_zero_to_tol(anal_end + 360.0 - end_ang_deg, 3.0e-3) {
                    anal_end += 360.0;
                }
                if is_zero_to_tol(anal_end - 360.0 - end_ang_deg, 3.0e-3) {
                    anal_end -= 360.0;
                }
            }

            // Set anal domain when its changed
            if !is_zero_to_tol(anal_start - start_ang_deg, EFF_ZERO)
                || !is_zero_to_tol(anal_end - end_ang_deg, EFF_ZERO)
            {
                // Either the start or end angle could be larger: m_bInsideOut.
                self.anal_domain.init();
                self.anal_domain.add_value(anal_start);
                self.anal_domain.add_value(anal_end);
            }
        }

        // set the m_pNurb pointer and use Notify to rebuild polarConverter
        ignore_status(self.set_from_gw_nurb(k, Some(&cur)))?;
        charge_query(k, Some(0), OP_MAKE_NURB)?;

        // Set ControlPoint Z values for 2d curves (status ignored)
        if self.base.dim == 2 {
            ignore_status(self.convert_to_2d(k))?;
            charge_query(k, Some(0), OP_MAKE_NURB)?;
        }

        // When this is a SmSurfOfExtrusion GenCurve, look for Parent Surface NURB
        // Interval constraint.
        if owner.is_some_and(|o| o.type_code == SURF_OF_EXTRUSION_TYPE) {
            // DISPATCH GAP: SmSurfOfExtrusion::GetGenDirParamExtent (surface.surf_of_extrusion_p1,
            // ported as SurfOfExtrusion::gen_dir_param_extent; no UNPORTED marker: the owner is an
            // opaque ObjectRef. An owning extrusion does this step itself (adjust_generator_interval,
            // SurfOfExtrusion::make_nurb) and never sets its generator's owner, so nothing reaches here)
            return Err(SolidError::Unported {
                upstream: "SmSurfOfExtrusion::GetGenDirParamExtent",
                unit: "surface.surf_of_extrusion_p1",
            });
        }

        if owner.is_some_and(|o| o.type_code == SURF_OF_REVOLUTION_TYPE) {
            // DISPATCH GAP: SmSurfOfRevolution::GetGenDirParamExtent (surface.surf_of_revolution_p1,
            // ported as SurfOfRevolution::gen_dir_param_extent; no UNPORTED marker: the owner is an
            // opaque ObjectRef. An owning revolution does this step itself (e.g. the cone's
            // adjust_gen_line_with_owner) and never sets its generator's owner, so nothing reaches here)
            return Err(SolidError::Unported {
                upstream: "SmSurfOfRevolution::GetGenDirParamExtent",
                unit: "surface.surf_of_revolution_p1",
            });
        }

        // all done
        Ok(())
    }

    /// `Notify(eNotifyOperation, ..)`: [`NotifyOperation::PostEdit`] rebuilds the polar
    /// converter (status ignored); the other operations change nothing here.
    ///
    /// # Errors
    ///
    /// None but [`SolidError::Unported`] (never produced here).
    fn notify(&mut self, k: &Kernel, operation: NotifyOperation) -> Result<()> {
        if operation == NotifyOperation::PostEdit {
            // recompute the polar converter
            ignore_status(self.set_up_polar_conversion(k))?;
        }
        Ok(())
    }

    /// `SmBSplineCurve::EditParameterization(new_param, notify)` of the ellipse:
    /// nothing when the natural interval ends are already the same (scaled zero);
    /// else the NURB (made by [`Self::make_nurb_owned`] when missing) is
    /// reparameterised, then with `notify` the polar converter rebuilt.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB; [`SolidError::Unported`] from `MakeNurb`.
    fn edit_parameterization(
        &mut self,
        k: &Kernel,
        new_param: &Extent1d,
        notify: bool,
        owner: Option<ObjectRef>,
    ) -> Result<()> {
        // get current interval
        let old = self.base.natural_interval();

        // low work: current interval == new interval
        if are_same(old.min(), new_param.min()) && are_same(old.max(), new_param.max()) {
            return Ok(());
        }

        // GetOrCreateGwNurbPointer: the virtual MakeNurb (status ignored)
        if self.base.nurb.is_none() {
            ignore_status(self.make_nurb_owned(k, owner))?;
        }
        self.base.edit_parameterization(new_param)?;

        if notify {
            self.notify(k, NotifyOperation::PostEdit)?;
        }
        Ok(())
    }

    /// Makes `new_interval` (degrees) the STEP domain and rebuilds the NURB over it,
    /// reparameterised to the NURB parameters the old table gives the new domain ends
    /// (`AdjustSTEPInterval`); nothing when the domains agree within `SM_EFF_ZERO`.
    /// An end outside the current arc is converted by `Self::step_to_nurbs_keeping_turns`
    /// (WR-211; upstream's table clamps it to the arc's ends).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a non-finite source interval, an inverted interval or
    /// endpoints that map to one NURBS parameter (nothing changed; WR-211), or whose
    /// difference, in degrees or as converted, is no more than the rounding the
    /// conversion makes of the two ends (nothing changed; #17062): each end's
    /// conversion adds and subtracts at most `Θ = |s| + |a0| + 360 (|n| + 1)` degrees
    /// (`s` the end, `a0` the old STEP start, `n` the whole turns it is taken back; the
    /// `+ 360` also covers the polar converter's angle table inside the arc, whose
    /// angles reach `|a0| + 360`) and `P = A + (|m| + 1) L` in NURBS parameter (`A` the
    /// old NURBS interval's largest magnitude, `L` its length, `m` the turns or the
    /// fraction of the arc it is continued by, `0` inside the arc). The few (at most
    /// five) rounded additions and subtractions of the affine steps each err by up to
    /// `u` of their magnitude, absolutely, so a difference no greater than
    /// `gamma_8 (Θ0 + Θ1)` (or `gamma_8 (P0 + P1)`) may be rounding alone: zero in
    /// exact arithmetic, or unresolved, and the next reparameterisation would divide by
    /// it. Products and quotients err relatively and only scale a difference. This is a
    /// floor, not a bound on the whole conversion: inside the arc the converter's
    /// trigonometric span map and Newton refinement add an error this does not bound.
    /// A NaN bound refuses. Those of
    /// [`PolarConversion::convert_to_nurbs_parameter`] (nothing changed) and
    /// [`Self::make_nurb_owned`] (the new domain is kept).
    fn adjust_step_interval(
        &mut self,
        k: &Kernel,
        new_interval: &Extent1d,
        owner: Option<ObjectRef>,
    ) -> Result<()> {
        if !new_interval.min().is_finite()
            || !new_interval.max().is_finite()
            || !new_interval.length().is_finite()
        {
            return Err(SolidError::invalid_input(
                OP_ADJUST,
                "STEP interval must have finite endpoints and finite length",
            ));
        }

        if new_interval.length() < 0.0 {
            return Err(SolidError::invalid_input(
                OP_ADJUST,
                "STEP interval must have nonnegative length",
            ));
        }

        // no work - new interval is same as old
        if new_interval.is_contained_by(&self.anal_domain, EFF_ZERO)
            && self.anal_domain.is_contained_by(new_interval, EFF_ZERO)
        {
            return Ok(());
        }

        // Locals to get the Nurbs parameters corresponding to the new STEP interval.
        let step_t0 = new_interval.min();
        let step_t1 = new_interval.max();

        // After these calls, the conversion may not be reciprocal.
        let (end0, end1) = (
            self.step_to_nurbs_keeping_turns(k, step_t0)?,
            self.step_to_nurbs_keeping_turns(k, step_t1)?,
        );
        let (nurbs_t0, nurbs_t1) = (end0.t, end1.t);
        // Not upstream (#17062): STEP ends closer than the conversion's rounding of
        // them are not resolved by it, and converted ends closer than that rounding are
        // one parameter (see the doc comment); both are refused before any change, as
        // a zero-length interval is below
        let step_gap = step_t1 - step_t0;
        let angle_rounding = gamma(8) * (end0.angle_scale + end1.angle_scale);
        // (a rounding bound that is not a number resolves nothing: refused too)
        if step_gap > 0.0 && (step_gap <= angle_rounding || angle_rounding.is_nan()) {
            return Err(SolidError::invalid_input(
                OP_ADJUST,
                "STEP interval is no longer than the rounding of converting its ends",
            ));
        }
        let new_nurbs_ivl = Extent1d::from_min_max(nurbs_t0, nurbs_t1);
        let param_rounding = gamma(8) * (end0.param_scale + end1.param_scale);
        if new_nurbs_ivl.length().is_finite()
            && new_nurbs_ivl.length() > 0.0
            && (new_nurbs_ivl.length() <= param_rounding || param_rounding.is_nan())
        {
            return Err(SolidError::invalid_input(
                OP_ADJUST,
                "STEP endpoints map to a NURBS interval no longer than the rounding of \
                 converting them",
            ));
        }
        // The polar converter clamps out-of-arc angles to the old endpoints.
        // Distinct STEP angles can therefore map to one NURBS parameter. Do not
        // install that zero-length interval: the next edit divides by its length and
        // creates NaN interior knots (#428 / WR-211; upstream installs it).
        if !nurbs_t0.is_finite()
            || !nurbs_t1.is_finite()
            || !new_nurbs_ivl.length().is_finite()
            || new_nurbs_ivl.length() <= 0.0
        {
            return Err(SolidError::invalid_input(
                OP_ADJUST,
                "STEP endpoints map to an empty or non-finite NURBS interval",
            ));
        }

        // save the input
        self.anal_domain = *new_interval;

        self.make_nurb_owned(k, owner)?;

        // MakeNurb() creates m_pNurb parameterized 0 -> 1 [B284] (status ignored)
        ignore_status(self.edit_parameterization(k, &new_nurbs_ivl, true, owner))?;

        self.notify(k, NotifyOperation::PostEdit)?;

        // all done
        Ok(())
    }

    /// The NURBS parameter of the STEP angle `step_t` (degrees) for
    /// [`Self::adjust_step_interval`] (the fork's `ConvertAngle`, tangency-labs/smlib@5c0b5ed): inside the current arc (or for
    /// an arc of no length) the polar converter's; outside a full-turn arc, the angle taken
    /// whole turns back into the arc, its parameter moved by the NURBS length per turn
    /// (negated when inside out); outside a partial arc, the arc's NURBS interval continued
    /// in proportion to the angle.
    ///
    /// Not upstream (#17062): with the parameter, the magnitudes `Θ` (degrees) and `P`
    /// (NURBS parameter) its rounded additions and subtractions work at, as
    /// [`Self::adjust_step_interval`] bounds them.
    ///
    /// # Errors
    ///
    /// Those of [`PolarConversion::convert_to_nurbs_parameter`].
    fn step_to_nurbs_keeping_turns(&self, k: &Kernel, step_t: f64) -> Result<ConvertedEnd> {
        let old_step = self.anal_domain;
        let old_nurbs = self.base.natural_interval();
        let span = old_step.length();
        // the magnitudes for `turns` whole turns, or a multiple `m` of the NURBS length
        let scales = |turns: f64, m: f64| {
            (
                step_t.abs() + old_step.min().abs() + 360.0 * (turns.abs() + 1.0),
                old_nurbs.max_dimension() + (m.abs() + 1.0) * old_nurbs.length(),
            )
        };
        if old_step.contains_value(step_t, EFF_ZERO_DEG)
            || span.partial_cmp(&EFF_ZERO_DEG) != Some(core::cmp::Ordering::Greater)
        {
            let (angle_scale, param_scale) = scales(0.0, 0.0);
            return Ok(ConvertedEnd {
                t: self
                    .polar
                    .convert_to_nurbs_parameter(k, self, step_t, 0.0)?
                    .0,
                angle_scale,
                param_scale,
            });
        }
        let sign = if self.inside_out { -1.0 } else { 1.0 };
        if (span - 360.0).abs() < EFF_ZERO_DEG {
            let turns = ((step_t - old_step.min()) / 360.0).floor();
            let inside = old_step.clamp_value(step_t - turns * 360.0);
            let nurbs_t = self
                .polar
                .convert_to_nurbs_parameter(k, self, inside, 0.0)?
                .0;
            let (angle_scale, param_scale) = scales(turns, turns);
            return Ok(ConvertedEnd {
                t: nurbs_t + sign * turns * old_nurbs.length(),
                angle_scale,
                param_scale,
            });
        }
        let fraction = (step_t - old_step.min()) / span;
        let (angle_scale, param_scale) = scales(0.0, fraction);
        Ok(ConvertedEnd {
            t: if self.inside_out {
                old_nurbs.max() - fraction * old_nurbs.length()
            } else {
                old_nurbs.min() + fraction * old_nurbs.length()
            },
            angle_scale,
            param_scale,
        })
    }

    /// Reverses the direction of the curve (`ReverseParameterization`): a missing NURB
    /// is made, the Y axis is negated (`SetCanonical`, status ignored), the STEP domain
    /// `[m, M]` becomes `[360 - M, 360 - m]` (status ignored) and the NURB is reversed
    /// (`SmBSplineCurve::ReverseParameterization`, rebuilding the polar converter).
    /// Returns `old_interval` in the reversed parameterisation.
    ///
    /// # Errors
    ///
    /// Those of [`Self::make_nurb_owned`] and [`BSplineCurve::reverse_parameterization`].
    fn reverse_parameterization(
        &mut self,
        k: &Kernel,
        old_interval: &Extent1d,
        owner: Option<ObjectRef>,
    ) -> Result<Extent1d> {
        if self.base.nurb.is_none() {
            self.make_nurb_owned(k, owner)?;
        }
        let (origin, x_axis, y_axis) = self.position.canonical();
        let _ = self.position.set_canonical(origin, x_axis, -y_axis);
        let (min, max) = (self.anal_domain.min(), self.anal_domain.max());
        let _ = self.anal_domain.set_min_max(360.0 - max, 360.0 - min);
        let new_interval = self.base.reverse_parameterization(old_interval)?;
        self.notify(k, NotifyOperation::PostEdit)?;
        Ok(new_interval)
    }

    /// Trims with the caller-resolved owning edge's 3D zone tolerance, forwarding
    /// it to both base-curve trim passes without changing interval-only behavior.
    ///
    /// # Errors
    ///
    /// The same errors as [`Self::trim`].
    fn trim_with_zone_tol(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
    ) -> Result<()> {
        self.trim_with_zone_tol_impl(k, trim_interval, mode, zone_tol_3d, false)
            .map(|_| ())
    }

    /// The same physical trim, forwarding only its actual base-trim outcome.
    fn trim_with_zone_tol_observed(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
    ) -> Result<crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome> {
        self.trim_with_zone_tol_impl(k, trim_interval, mode, zone_tol_3d, true)
    }

    fn trim_with_zone_tol_impl(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
        collect_source: bool,
    ) -> Result<crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome> {
        let mut outcome = crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome::Uncertified;
        // no work - current natural interval is a subSet of targetInterval
        let nat_ivl = self.base.natural_interval();
        if nat_ivl.is_contained_by(trim_interval, EFF_ZERO) {
            if mode != TrimMode::IntervalOnly && collect_source {
                outcome = crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome::Retained(nat_ivl);
            }
            return Ok(outcome);
        }

        // First ask SmBSplineCurve::Trim to compute the actual trim interval.
        self.base
            .trim_with_zone_tol(trim_interval, TrimMode::IntervalOnly, zone_tol_3d)?;

        // all done when asked to stop here
        if mode == TrimMode::IntervalOnly {
            return Ok(outcome);
        }

        // Convert Nurb Parameters into STEP parameters (statuses ignored)
        let to_step = |e: &Self, t: f64| -> Result<f64> {
            match e.convert_t_from_nurbs_to_step(k, t) {
                Ok(v) => Ok(v),
                Err(
                    err @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }),
                ) => Err(err),
                Err(_) => Err(SolidError::invalid_input(
                    "curve::ellipse::p1::Ellipse::trim",
                    "trim end not convertible (upstream: uninitialised)",
                )),
            }
        };
        let min_step = to_step(self, trim_interval.min())?;
        let max_step = to_step(self, trim_interval.max())?;

        // pass the call to Trim the BSpline - skip its Notify call
        let physical = if collect_source {
            self.base
                .trim_with_zone_tol_observed(trim_interval, TrimMode::Silent, zone_tol_3d)?
        } else {
            self.base
                .trim_with_zone_tol(trim_interval, TrimMode::Silent, zone_tol_3d)?;
            crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome::Uncertified
        };

        // store the angular interval paying attention to m_bInsideOut
        let domain_status = if self.inside_out {
            self.anal_domain.set_min_max(max_step, min_step)
        } else {
            self.anal_domain.set_min_max(min_step, max_step)
        };

        // rebuild the polar converter
        let polar_status = self.set_up_polar_conversion(k);
        let polar_ok = polar_status.is_ok();
        ignore_status(polar_status)?;

        // all done
        if mode == TrimMode::Notify {
            self.notify(k, NotifyOperation::PostEdit)?;
        }
        if collect_source && domain_status.is_ok() && polar_ok {
            if let crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome::Retained(source) =
                physical
            {
                if self.base.natural_interval() == source {
                    outcome = physical;
                }
            }
        }
        Ok(outcome)
    }
}
