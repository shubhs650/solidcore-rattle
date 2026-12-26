// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Projected curves: the image of a 3D curve under a parallel or perspective
//! projection onto a view plane, or a rotation about an axis into a plane.
//!
//! Upstream: `source/SMLib/src/SmProjectedCurve.cpp`, `source/SMLib/inc/SmProjectedCurve.h`.
//!
//! | Rust                                         | Upstream                                         |
//! |----------------------------------------------|--------------------------------------------------|
//! | [`ProjectedCurve`]                           | `SmProjectedCurve`                               |
//! | [`OwnsCurve`]                                | `m_bOwnsCurve` (`SmBoolean`: `FALSE`, `TRUE`, `UNSURE`) |
//! | [`ProjectedCurve::new`]                      | `SmProjectedCurve(const SmCurve*, ...)`          |
//! | `Clone`                                      | the copy constructor                             |
//! | [`ProjectedCurve::copy`]                     | `Copy`                                           |
//! | `Drop` (implicit)                            | `~SmProjectedCurve`                              |
//! | [`ProjectedCurve::approx_eq`]                | `operator==`                                     |
//! | [`ProjectedCurve::set_canonical`]            | `SetCanonical`                                   |
//! | [`ProjectedCurve::make_ortho_normal`]        | `MakeOrthoNormal`                                |
//! | [`ProjectedCurve::edit_parameterization`]    | `EditParameterization`                           |
//! | [`ProjectedCurve::natural_interval`]         | `GetNaturalInterval`                             |
//! | [`ProjectedCurve::knots`]                    | `GetKnots`                                       |
//! | [`ProjectedCurve::number_natural_knots`]     | `GetNumberNaturalKnots`                          |
//! | [`ProjectedCurve::calculate_continuities`]   | `CalculateContinuities`                          |
//! | [`ProjectedCurve::reverse_parameterization`] | `ReverseParameterization`                        |
//! | [`ProjectedCurve::trim`]                     | `Trim`                                           |
//! | [`ProjectedCurve::transform`]                | `Transform`                                      |
//! | [`ProjectedCurve::evaluate`]                 | `Evaluate`                                       |
//! | [`ProjectedCurve::evaluate_point`]           | `EvaluatePoint`                                  |
//! | [`ProjectedCurve::read_from_db`]             | `ReadFromDB`                                     |
//! | [`ProjectedCurve::is_analytic`], [`ProjectedCurve::is_bounded`] | `IsAnalytic`, `IsBounded`     |
//! | [`ProjectedCurve::TYPE`], [`ProjectedCurve::type_code`], [`ProjectedCurve::type_string`], [`ProjectedCurve::class_string`] | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`ProjectedCurve::is_kind_of`]               | `IsKindOf`                                       |
//!
//! Deviations:
//! - **Nesting.** `new` and `set_canonical` return `InvalidInput` when the projected curve would nest
//!   deeper than [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING)
//!   (32; upstream fixtures nest at most 3), which bounds the recursive dispatch,
//!   cloning and dropping of nested geometry (no limit upstream).
//! - **Base curve.** Upstream keeps a pointer to the projected curve that it owns
//!   or merely borrows (`m_bOwnsCurve`). Here the projected curve always holds its
//!   own [`Curve`] (callers that borrowed a curve upstream pass a clone); the
//!   ownership flag is kept as [`OwnsCurve`] because upstream's edits test it
//!   (`EditParameterization`, `ReverseParameterization` and `Trim` refuse a
//!   `FALSE` owner; `Transform` refuses only `FALSE`, where upstream refuses anything
//!   below `UNSURE`, WR-29).
//!   The copy constructor
//!   (`Clone`) copies an owned base curve (`Copy`, whose B-spline copy fixes its
//!   knots up) and a borrowed one exactly (no knot fix-up, owner kept), the values
//!   upstream has when it shares the pointer; [`ProjectedCurve::copy`] (`Copy`) does
//!   the same. When the owned base
//!   curve has no `Copy` (a Hermite curve, `SM_ERR`) upstream ignores the status
//!   and returns a projected curve with a null base curve, which crashes on first
//!   use; [`ProjectedCurve::copy`] returns that `SM_ERR` instead, and `Clone` (which
//!   cannot fail) copies such a base anyway.
//! - **Curve base.** The class derives from `SmCurve`; its base state is the
//!   dimension, always 3 (`SmCurve(3)`). `SmCurve::operator==` (same type, same
//!   dimension) is implied by the Rust type. `SetContext`, the context arguments
//!   and the `Notify` calls (`SM_NO_PRE_EDIT` / `SM_NO_POST_EDIT`) are not
//!   modelled: the curve object has no context to reach.
//! - **Arguments.** Out-params become return values. `EditParameterization`'s
//!   notify flag has no counterpart ([`Curve::edit_parameterization`] does not
//!   notify); `Trim`'s tri-state flag is [`TrimMode`]; `Trim`'s debug-check flag is
//!   dropped.
//! - **Projection type.** `SmProjectionType` is
//!   [`ProjectionType`]; a value read from a database outside `0..=2` becomes
//!   [`ProjectionType::Unknown`] (upstream casts the raw value to the enum, which is
//!   undefined beyond `0..=3`; every method treats such values as "no projection").
//! - **`ReadFromDB`** always builds a new curve (upstream's "fill the curve passed
//!   in" branch and its `IsKindOf` check have no counterpart; the unused type and
//!   dimension arguments are dropped). An ASCII value whose extraction is skipped
//!   (the stream already failed) stays `SM_UNDEF_DOUBLE`, the member initialiser;
//!   a projection type or type header that is never extracted is
//!   [`SolidError::InvalidInput`] (upstream reads an uninitialised local).
//! - `GetRootCurve`, `DrawPolygon`, `GetMemoryUsed`, `WriteToDB`, `AssertValid`
//!   and `Dump` are not part of this unit.
//! - Upstream behaviour kept:
//!   `ReadFromDB` does not call `MakeOrthoNormal`.
pub(crate) use ::solidcore_geometry4::curve::projected_curve::*;
pub(crate) use ::solidcore_geometry6::curve::projected_curve::*;
use crate::methods::*;

use crate::curve::curve::p2::{self as curve_base, Curve, PROJECTED_CURVE_TYPE};
use crate::error::curve::{CurveEdit, CurveFailure};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::ProjectionType;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`ProjectedCurve`] that need more than its own crate has.
pub trait ProjectedCurveInGeometry8: Sized {
    fn copy(&self, k: &Kernel) -> Result<Self>;
    fn knots(&self, k: &Kernel, interval: Option<&Extent1d>) -> Result<(Vec<f64>, Vec<usize>)>;
    fn number_natural_knots(&self, k: &Kernel) -> Result<usize>;
    fn calculate_continuities(
        &self,
        k: &Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)>;
    fn edit_parameterization(&mut self, k: &Kernel, new_param: &Extent1d) -> Result<()>;
    fn reverse_parameterization(
        &mut self,
        k: &Kernel,
        old_interval: &Extent1d,
    ) -> Result<Extent1d>;
    fn trim(&mut self, k: &Kernel, trim_interval: &mut Extent1d, mode: TrimMode) -> Result<()>;
    fn trim_with_zone_tol(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
    ) -> Result<()>;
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
    fn evaluate_itself(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>>;
    fn evaluate_point_itself(&self, k: &Kernel, t: f64) -> Result<Point3>;
}

impl ProjectedCurveInGeometry8 for ProjectedCurve {
    /// `Copy`: a copy of the projected curve (copy constructor).
    ///
    /// # Errors
    ///
    /// When the base curve is owned, those of its [`Curve::copy`] (`SM_ERR` for a
    /// Hermite curve; upstream ignores it, see the module notes); when it is borrowed,
    /// those of `Curve::clone_for_evaluation` (geometry nested too deeply).
    fn copy(&self, k: &Kernel) -> Result<Self> {
        let curve = if self.owns_curve == OwnsCurve::No {
            // upstream shares the borrowed base curve: an exact copy that keeps its
            // owner (`Curve::clone` would fix its knots up)
            self.curve.clone_for_evaluation()?
        } else {
            // copy the Curve
            self.curve.copy(k)?
        };
        Ok(Self {
            curve: Box::new(curve),
            proj_point: self.proj_point,
            proj_vec: self.proj_vec,
            aux_data: self.aux_data,
            proj_type: self.proj_type,
            owns_curve: self.owns_curve,
        })
    }

    /// Unique knots and multiplicities of the base curve (`GetKnots`).
    ///
    /// # Errors
    ///
    /// Those of [`Curve::knots`].
    fn knots(&self, k: &Kernel, interval: Option<&Extent1d>) -> Result<(Vec<f64>, Vec<usize>)> {
        // pass the call along
        self.curve.knots(k, interval)
    }

    /// The sum of the knot multiplicities over the natural interval
    /// (`GetNumberNaturalKnots`); `0` when the knots cannot be read (upstream
    /// ignores the status).
    ///
    /// # Errors
    ///
    /// Only [`SolidError::Unported`].
    fn number_natural_knots(&self, k: &Kernel) -> Result<usize> {
        let (_, mults) = match self.knots(k, None) {
            Ok(km) => km,
            Err(
                e @ (SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }),
            ) => return Err(e),
            Err(_) => (Vec::new(), Vec::new()),
        };

        // count the knots
        Ok(mults.iter().sum())
    }

    /// The continuities of the base curve (`CalculateContinuities`).
    ///
    /// # Errors
    ///
    /// Those of [`Curve::calculate_continuities`].
    fn calculate_continuities(
        &self,
        k: &Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        // pass the call along
        self.curve.calculate_continuities(k, angle_tol)
    }

    /// `EditParameterization` of the base curve.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the base curve is not owned; those of
    /// [`Curve::edit_parameterization`].
    fn edit_parameterization(&mut self, k: &Kernel, new_param: &Extent1d) -> Result<()> {
        // Don't own curve can not reverse parameterization
        if self.owns_curve == OwnsCurve::No {
            return Err(SolidError::curve(
                OP,
                CurveFailure::BaseCurveNotOwned {
                    edit: CurveEdit::Reparametrise,
                },
            ));
        }

        // pass the call along to m_cpCurve
        self.curve.edit_parameterization(k, new_param)
    }

    /// `ReverseParameterization` of the base curve: the new interval.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the base curve is not owned; those of
    /// [`Curve::reverse_parameterization`].
    fn reverse_parameterization(
        &mut self,
        k: &Kernel,
        old_interval: &Extent1d,
    ) -> Result<Extent1d> {
        // Don't own curve can not reverse parameterization
        if self.owns_curve == OwnsCurve::No {
            return Err(SolidError::curve(
                OP,
                CurveFailure::BaseCurveNotOwned {
                    edit: CurveEdit::Reparametrise,
                },
            ));
        }

        // pass the call along to the cpCurve
        self.curve.reverse_parameterization(k, old_interval)
    }

    /// `Trim` of the base curve; `trim_interval` may be snapped.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the base curve is not owned; those of [`Curve::trim`].
    fn trim(&mut self, k: &Kernel, trim_interval: &mut Extent1d, mode: TrimMode) -> Result<()> {
        self.trim_with_zone_tol(
            k,
            trim_interval,
            mode,
            crate::geom::tol::zone_tol_3d(k, crate::geom::tol::SmallTopoType::NormalSize),
        )
    }

    /// Trims the owned curve with the caller-resolved owning object's tolerance.
    fn trim_with_zone_tol(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
    ) -> Result<()> {
        // Don't own curve can not trim the curve
        if self.owns_curve == OwnsCurve::No {
            return Err(SolidError::curve(
                OP,
                CurveFailure::BaseCurveNotOwned {
                    edit: CurveEdit::Trim,
                },
            ));
        }

        // pass the call along to the UVCurve
        self.curve
            .trim_with_zone_tol(k, trim_interval, mode, zone_tol_3d)
    }

    /// `Transform`: nothing for an identity placement without (or with unit)
    /// scale; else transforms the base curve, then the projection data.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the ownership flag is [`OwnsCurve::No`] (WR-29; upstream accepts
    /// only [`OwnsCurve::Unsure`], testing `m_bOwnsCurve < 2`). Also returns any error from [`Curve::transform`].
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_at_depth(k, rotate_n_move, scale, 0)
    }

    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO) && scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        // Don't own surface, can not transform the curve
        if self.owns_curve == OwnsCurve::No {
            return Err(SolidError::curve(
                OP,
                CurveFailure::BaseCurveNotOwned {
                    edit: CurveEdit::Transform,
                },
            ));
        }

        // pass the call along to the curve
        self.curve
            .transform_at_depth(k, rotate_n_move, scale, depth + 1)?;

        // apply rotations and moves to points and vecs
        self.proj_point = rotate_n_move.transform_point(self.proj_point);
        self.proj_vec = rotate_n_move.transform_vector(self.proj_vec);
        if self.proj_type == ProjectionType::Perspective {
            self.aux_data = rotate_n_move.transform_point(self.aux_data);
        } else if self.proj_type == ProjectionType::Rotation {
            self.aux_data = rotate_n_move.transform_vector(self.aux_data);
        }

        // apply opt scaling to points
        if let Some(s) = scale {
            // scale the points
            self.proj_point.x *= s.x;
            self.proj_point.y *= s.y;
            self.proj_point.z *= s.z;

            if self.proj_type == ProjectionType::Perspective {
                self.aux_data.x *= s.x;
                self.aux_data.y *= s.y;
                self.aux_data.z *= s.z;
            }
        }
        Ok(())
    }

    /// Position and derivatives `0..=num_derivs` of the base curve at `t`, projected
    /// (`Evaluate`). A perspective projection's derivatives are those of the projected
    /// curve (not upstream: upstream projected each derivative as a vector at the
    /// projected position).
    ///
    /// # Errors
    ///
    /// Those of [`Curve::evaluate`].
    fn evaluate_itself(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        // pass the call along
        let mut pd = self
            .curve
            .evaluate(k, t, num_derivs, from_left, non_zero_tangents)?;

        // project the results
        match self.proj_type {
            ProjectionType::Parallel => {
                let mut it = pd.iter_mut();
                // position point
                if let Some(p) = it.next() {
                    *p = p.project_point_to_plane(self.proj_point, self.proj_vec);
                }
                // derivative vectors
                for d in it.take(num_derivs) {
                    *d = d.project_to_plane(self.proj_vec);
                }
            }
            ProjectionType::Perspective => {
                // Not upstream (SCX catalogue 126): the derivatives of the projected curve.
                // Upstream projected each derivative as a vector at the projected position,
                // which is not the derivative of the projection (for P(t) = (t, 0, 1 + t) seen
                // from the origin on z = 1 it gave 1/3 for Q'(0.5), not 4/9, and 0 for Q'').
                // With the eye E, D = P - E, g = n . D and a = n . (O - E), the projection
                // is Q = E + a f with f = D / g, and f g = D gives, by Leibniz,
                // f^(k) = (D^(k) - sum_{j=1..k} C(k, j) g^(j) f^(k-j)) / g, g^(j) = n . P^(j).
                let n = self.proj_vec;
                let eye = self.aux_data;
                let a = n.dot(self.proj_point - eye);
                let count = pd.len().min(num_derivs + 1);
                let d: Vec<Vec3> = pd
                    .iter()
                    .take(count)
                    .enumerate()
                    .map(|(i, &v)| if i == 0 { v - eye } else { v })
                    .collect();
                let g: Vec<f64> = d.iter().map(|&v| n.dot(v)).collect();
                let g0 = g.first().copied().unwrap_or(f64::NAN);
                let mut f: Vec<Vec3> = Vec::new();
                let mut order = 0.0_f64;
                for &dk in &d {
                    // f^(k) from the f^(k-j) already found (stored in order), C(k, j) built
                    // up as C(k, j-1) (k + 1 - j) / j
                    let mut num = dk;
                    let mut binom = 1.0;
                    let mut j = 1.0_f64;
                    for (&gj, &fkj) in g.iter().skip(1).zip(f.iter().rev()) {
                        binom *= (order + 1.0 - j) / j;
                        num -= fkj * (binom * gj);
                        j += 1.0;
                    }
                    f.push(num / g0);
                    order += 1.0;
                }
                for (i, (out, fi)) in pd.iter_mut().zip(f).enumerate() {
                    *out = if i == 0 { eye + fi * a } else { fi * a };
                }
            }
            ProjectionType::Rotation => {
                let mut it = pd.iter_mut();
                // position point
                if let Some(p) = it.next() {
                    *p = p.rotate_project_point_to_plane(
                        self.proj_point,
                        self.proj_vec,
                        self.aux_data,
                    );
                }
                // derivative vectors
                for d in it.take(num_derivs) {
                    *d = d.rotate_project_to_plane(self.proj_vec, self.aux_data);
                }
            }
            ProjectionType::Unknown => {}
        }
        Ok(pd)
    }

    /// The projected point of the base curve at `t` (`EvaluatePoint`).
    ///
    /// # Errors
    ///
    /// Those of [`Curve::evaluate_point`].
    fn evaluate_point_itself(&self, k: &Kernel, t: f64) -> Result<Point3> {
        // base curve evaluation
        let pnt = self.curve.evaluate_point(k, t)?;

        let mut point = pnt.project_point_to_plane(self.proj_point, self.proj_vec);

        // project the point
        match self.proj_type {
            ProjectionType::Parallel => {
                point = pnt.project_point_to_plane(self.proj_point, self.proj_vec);
            }
            ProjectionType::Perspective => {
                point = pnt.perspective_project_point_to_plane(
                    self.proj_point,
                    self.proj_vec,
                    self.aux_data,
                );
            }
            ProjectionType::Rotation => {
                point = pnt.rotate_project_point_to_plane(
                    self.proj_point,
                    self.proj_vec,
                    self.aux_data,
                );
            }
            ProjectionType::Unknown => {}
        }
        Ok(point)
    }
}
