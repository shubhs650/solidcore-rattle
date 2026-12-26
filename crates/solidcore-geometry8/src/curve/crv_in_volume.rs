// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::crv_in_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::crv_in_volume::*;
pub(crate) use ::solidcore_geometry5::curve::crv_in_volume::*;
pub(crate) use ::solidcore_geometry6::curve::crv_in_volume::*;
use crate::methods::*;

use crate::curve::curve::p2::{
    at, evaluate_continuity, is_kind_of as curve_is_kind_of, Curve, CurveEvaluate, KnotsWithStatus,
    BSPLINE_CURVE_TYPE, CRV_IN_VOLUME_TYPE,
};
use crate::error::curve::{CurveEdit, CurveFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::curve_class::p8::volume_discontinuity_intervals;
use crate::kernel::Kernel;
use crate::math::{max2, BIG_DOUBLE, BOUNDED_INFINITE_PARAM, EFF_ZERO};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::surface::srf_in_volume::transform_axis2_placement;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry, MAX_GEOMETRY_NESTING};
use crate::surface::volume::p1::{
    lift_first_derivative, lift_second_derivative, lift_third_derivative,
};
use crate::surface::volume::{EvalOptions, Volume, VolumeKind};
use crate::topology::database_io::{DatabaseReader, FileType};

/// The parameter intervals of the `SmCurveClassification` of `curve` over `interval`
/// (tolerance `tol`) against the volume's discontinuity iso-planes
/// (`Intersect3DDiscontinuities`), in order.
fn classify_against_volume(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    tol: f64,
    volume: &Volume,
    in_param_space: bool,
) -> Result<Vec<Extent1d>> {
    volume_discontinuity_intervals(k, curve, *interval, tol, volume, in_param_space)
}

/// Methods of [`CrvInVolume`] that need more than its own crate has.
pub trait CrvInVolumeInGeometry8: Sized {
    fn evaluate_itself(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>>;
    fn evaluate_point_itself(&self, k: &Kernel, t: f64) -> Result<Point3>;
    fn compute_breaks(&self, k: &Kernel) -> Result<(KnotsWithStatus, f64)>;
    fn knots_with_status(
        &mut self,
        k: &Kernel,
        interval: Option<&Extent1d>,
    ) -> Result<KnotsWithStatus>;
    fn knots_with_status_ref(
        &self,
        k: &Kernel,
        interval: Option<&Extent1d>,
    ) -> Result<KnotsWithStatus>;
    fn knots(
        &mut self,
        k: &Kernel,
        interval: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)>;
    fn knots_ref(
        &self,
        k: &Kernel,
        interval: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)>;
    fn number_natural_knots(&mut self, k: &Kernel) -> Result<usize>;
    fn number_natural_knots_ref(&self, k: &Kernel) -> Result<usize>;
    fn continuities_at(
        &self,
        k: &Kernel,
        breaks: &[f64],
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)>;
    fn calculate_continuities(
        &mut self,
        k: &Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)>;
    fn calculate_continuities_ref(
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
}

impl CrvInVolumeInGeometry8 for CrvInVolume {
    /// Position and derivatives `0..=num_derivs` at `t` (`Evaluate`): the base curve
    /// evaluated (up to third derivatives) and lifted through the volume. When the
    /// volume cannot give that many derivatives, fewer are tried; derivatives above
    /// the third are zero.
    ///
    /// # Errors
    ///
    /// Those of the base curve's evaluation; the volume's last failure;
    /// [`SolidError::Unported`] from the volume.
    fn evaluate_itself(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        // The output holds `num_derivs + 1` vectors: bound the caller's order.
        crate::curve::check_eval_derivs(num_derivs, OP)?;
        // limit the number of derivatives to 3
        let mut n_eval = num_derivs.min(MAX_DERIVS);

        // Curve eval - get param point
        let crv = self
            .curve
            .evaluate(k, t, n_eval, from_left, non_zero_tangents)?;

        // Volume Evaluate / Map - with fewer derivatives while the volume can't
        let mut vol = self.volume_derivs(&crv, n_eval, from_left, non_zero_tangents);
        while let Err(e) = &vol {
            if e.is_unported_or_cancelled() || n_eval == 0 {
                break;
            }
            n_eval -= 1;
            vol = self.volume_derivs(&crv, n_eval, from_left, non_zero_tangents);
        }
        let vol = vol?;

        // For subscripting into the volume pt/deriv array
        let ss = |u: usize, v: usize, w: usize| at(&vol, (u * (n_eval + 1) + v) * (n_eval + 1) + w);

        let mut out = vec![Vec3::UNDEF; num_derivs + 1];
        let mut put = |i: usize, v: Vec3| {
            if let Some(o) = out.get_mut(i) {
                *o = v;
            }
        };

        // Position
        put(0, at(&vol, 0));

        let v1 = || [ss(1, 0, 0), ss(0, 1, 0), ss(0, 0, 1)];
        let v2 = || {
            [
                ss(2, 0, 0),
                ss(1, 1, 0),
                ss(1, 0, 1),
                ss(0, 2, 0),
                ss(0, 1, 1),
                ss(0, 0, 2),
            ]
        };

        // 1st Derivs
        if n_eval >= 1 {
            put(1, lift_first_derivative(at(&crv, 1), v1()));
        }

        // 2nd Derivs
        if n_eval >= 2 {
            put(
                2,
                lift_second_derivative([at(&crv, 1), at(&crv, 2)], v1(), v2()),
            );
        }

        // 3rd Derivs
        if n_eval >= 3 {
            let v3 = [
                ss(3, 0, 0),
                ss(2, 1, 0),
                ss(2, 0, 1),
                ss(1, 2, 0),
                ss(1, 1, 1),
                ss(1, 0, 2),
                ss(0, 3, 0),
                ss(0, 2, 1),
                ss(0, 1, 2),
                ss(0, 0, 3),
            ];
            put(
                3,
                lift_third_derivative([at(&crv, 1), at(&crv, 2), at(&crv, 3)], v1(), v2(), v3),
            );
        }

        // If too many requested, fill with zeros.
        for ii in MAX_DERIVS + 1..=num_derivs {
            put(ii, Vec3::new(0.0, 0.0, 0.0));
        }

        Ok(out)
    }

    /// The point at `t` (`EvaluatePoint`). Upstream maps the base curve point
    /// through `MapPoint` first in either case, then evaluates or maps it.
    ///
    /// # Errors
    ///
    /// Those of the base curve's evaluation; [`SolidError::Unported`] from the volume.
    fn evaluate_point_itself(&self, k: &Kernel, t: f64) -> Result<Point3> {
        // Curve eval - Get ParamSpace point
        let p = self.curve.evaluate_point(k, t)?;

        // volume eval
        self.volume.map_point(p, true)?;

        if self.in_param_space {
            // Volume Evaluate - from Param to compounded last OutSpace
            volume_evaluate_point(&self.volume, p)
        } else {
            // Volume map - from InSpace to compounded last OutSpace
            self.volume.map_point(p, true)
        }
    }

    /// The uncached breaks: the base curve's knots with multiplicities adjusted to
    /// a cubic, plus every classification boundary not already a knot (as a C1
    /// knot, multiplicity 2). Returns the breaks, multiplicities and status, and the
    /// UVW tolerance; a failing classification ends it with the adjusted base
    /// knots written (upstream's `SER`).
    fn compute_breaks(&self, k: &Kernel) -> Result<(KnotsWithStatus, f64)> {
        // pick a UVWSpace tolerance
        let volume_param_size = self
            .volume
            .natural_param_domain()?
            .approximate_unbounded(None, BOUNDED_INFINITE_PARAM)
            .max_dimension();
        let curve_param_size = self
            .curve
            .natural_interval()
            .approximate_unbounded(0.0, BOUNDED_INFINITE_PARAM)
            .length();
        let tol_uvw = EFF_ZERO * (1.0 + max2(volume_param_size, curve_param_size));

        // get the Curve knots and multiplicities for the natural curve (status ignored)
        let (mut knots, mut mults) = ignored(self.curve.knots(k, None))?.unwrap_or_default();

        // modify the multiplicity list to act as if Curve is a degree 3 BSpline
        let crv_degree = self.curve.degree()?;
        if crv_degree != 3 {
            for m in &mut mults {
                *m = if crv_degree < *m + 3 {
                    *m + 3 - crv_degree
                } else {
                    1
                };
            }
        }

        // classify the BaseCurve against the volume knot isoParameter lines
        let classes = match classify_against_volume(
            k,
            &self.curve,
            &self.curve.natural_interval(),
            tol_uvw,
            &self.volume,
            self.in_param_space,
        ) {
            Ok(classes) => classes,
            Err(
                e @ (SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }),
            ) => return Err(e),
            Err(e) => {
                let status = Err(e);
                return Ok((
                    KnotsWithStatus {
                        knots,
                        mults,
                        status,
                    },
                    tol_uvw,
                ));
            }
        };

        // add the classification boundaries uniquely and in order to the knots and mults
        let cnt = classes.len();
        let short = || {
            SolidError::invalid_input(OP_KNOTS, "no base curve knots or classification intervals")
        };
        let mut uvw_knot = *knots.first().ok_or_else(short)?;
        let mut jj = 0usize;
        for ii in 0..=cnt {
            let class_bndry = if ii < cnt {
                classes.get(ii).ok_or_else(short)?.min()
            } else {
                classes.get(ii.wrapping_sub(1)).ok_or_else(short)?.max()
            };

            // check the next UVWKnots until we get one bigger or equal to class_bndry
            while class_bndry > uvw_knot + tol_uvw {
                jj += 1;
                uvw_knot = if jj == knots.len() {
                    BIG_DOUBLE
                } else {
                    *knots.get(jj).ok_or_else(short)?
                };
            }

            // when class_bndry value is already in knots - move onto next ClassKnot
            if class_bndry > uvw_knot - tol_uvw {
                continue;
            }

            // add class boundary as if it were a C1 knot into the curve
            if jj > knots.len() {
                return Err(short());
            }
            knots.insert(jj, class_bndry);
            mults.insert(jj.min(mults.len()), 2);

            // skip to next UVWKnot and continue
            jj += 1;
            if jj >= knots.len() {
                jj = knots.len() - 1;
            }
            uvw_knot = *knots.get(jj).ok_or_else(short)?;
        }
        Ok((KnotsWithStatus::success(knots, mults), tol_uvw))
    }

    /// The breaks ("knots") and their effective multiplicities, optionally limited
    /// to `interval` (`GetKnots`), computing and caching them when needed; on a
    /// failing classification, the adjusted base curve knots with that status
    /// (nothing cached or culled, as upstream).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the volume and the curve classification;
    /// [`SolidError::InvalidInput`] where upstream would read outside its arrays.
    fn knots_with_status(
        &mut self,
        k: &Kernel,
        interval: Option<&Extent1d>,
    ) -> Result<KnotsWithStatus> {
        // low work - Knots and Conts already cached
        if !self.need_breaks {
            let (knots, mults) = self.cached_knots(interval);
            return Ok(KnotsWithStatus::success(knots, mults));
        }
        let (mut r, tol) = self.compute_breaks(k)?;
        if r.status.is_err() {
            return Ok(r);
        }

        // cache the knots
        self.breaks.clone_from(&r.knots);
        self.need_breaks = false;
        self.conts = Self::conts_of(&r.mults);

        // when given an interval - cull unwanted output values
        Self::cull(&mut r.knots, &mut r.mults, interval, tol)?;
        Ok(r)
    }

    /// [`Self::knots_with_status`] without storing the cache (for `&self` callers):
    /// the same answer as upstream's first call.
    ///
    /// # Errors
    ///
    /// As [`Self::knots_with_status`].
    fn knots_with_status_ref(
        &self,
        k: &Kernel,
        interval: Option<&Extent1d>,
    ) -> Result<KnotsWithStatus> {
        if !self.need_breaks {
            let (knots, mults) = self.cached_knots(interval);
            return Ok(KnotsWithStatus::success(knots, mults));
        }
        let (mut r, tol) = self.compute_breaks(k)?;
        if r.status.is_ok() {
            Self::cull(&mut r.knots, &mut r.mults, interval, tol)?;
        }
        Ok(r)
    }

    /// [`Self::knots_with_status`] with a failing status as the error.
    ///
    /// # Errors
    ///
    /// As [`Self::knots_with_status`], and its failing status.
    fn knots(
        &mut self,
        k: &Kernel,
        interval: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)> {
        self.knots_with_status(k, interval)?.into_result()
    }

    /// [`Self::knots_with_status_ref`] with a failing status as the error.
    ///
    /// # Errors
    ///
    /// As [`Self::knots`].
    fn knots_ref(
        &self,
        k: &Kernel,
        interval: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)> {
        self.knots_with_status_ref(k, interval)?.into_result()
    }

    /// The sum of the break multiplicities (`GetNumberNaturalKnots`), caching the
    /// breaks. `GetKnots`' status is ignored upstream; here only an error before
    /// any break is known is reported.
    ///
    /// # Errors
    ///
    /// Those of [`Self::knots`].
    fn number_natural_knots(&mut self, k: &Kernel) -> Result<usize> {
        let mults = self.knots_with_status(k, None)?.mults;
        Ok(mults.iter().sum())
    }

    /// [`Self::number_natural_knots`] without storing the cache.
    ///
    /// # Errors
    ///
    /// Those of [`Self::knots_ref`].
    fn number_natural_knots_ref(&self, k: &Kernel) -> Result<usize> {
        let mults = self.knots_with_status_ref(k, None)?.mults;
        Ok(mults.iter().sum())
    }

    /// The continuities at `breaks`: the ends discontinuous, each interior break
    /// evaluated from both sides with `angle_tol`; and their minimum over the
    /// interior (`CInfinity` without interior breaks).
    fn continuities_at(
        &self,
        k: &Kernel,
        breaks: &[f64],
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        let n = breaks.len();
        if n == 0 {
            return Err(SolidError::invalid_input(OP_CONTS, "no breaks"));
        }
        let mut min_cont = ContinuityType::CInfinity;
        let mut conts = vec![ContinuityType::Undefined; n];
        if let Some(c) = conts.first_mut() {
            *c = ContinuityType::Discontinuous;
        }
        if let Some(c) = conts.last_mut() {
            *c = ContinuityType::Discontinuous;
        }
        for ii in 1..n - 1 {
            let t = *breaks
                .get(ii)
                .ok_or_else(|| SolidError::invalid_input(OP_CONTS, "no breaks"))?;
            // evaluate geometric continuities
            let c = evaluate_continuity(k, self, t, true, self, t, false, angle_tol)?.continuity;
            if let Some(d) = conts.get_mut(ii) {
                *d = c;
            }
            // save min continuity
            if min_cont as i32 > c as i32 {
                min_cont = c;
            }
        }
        Ok((min_cont, conts))
    }

    /// The minimum interior continuity and the continuity at every break
    /// (`CalculateContinuities`), caching the breaks.
    ///
    /// # Errors
    ///
    /// Those of [`Self::knots`] and of the evaluations;
    /// [`SolidError::InvalidInput`] without breaks.
    fn calculate_continuities(
        &mut self,
        k: &Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        let breaks = self.knots_with_status(k, None)?.knots;
        self.continuities_at(k, &breaks, angle_tol)
    }

    /// [`Self::calculate_continuities`] without storing the cache.
    ///
    /// # Errors
    ///
    /// As [`Self::calculate_continuities`].
    fn calculate_continuities_ref(
        &self,
        k: &Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        let breaks = self.knots_with_status_ref(k, None)?.knots;
        self.continuities_at(k, &breaks, angle_tol)
    }

    /// `EditParameterization`: rescales the cached breaks to `new_param` (or drops
    /// the cache when either interval has zero length), then reparameterises the
    /// base curve.
    ///
    /// # Errors
    ///
    /// Those of the base curve's edit (the breaks are rescaled already).
    fn edit_parameterization(&mut self, k: &Kernel, new_param: &Extent1d) -> Result<()> {
        // when appropriate scale breaks
        if !self.need_breaks {
            let ivl = self.curve.natural_interval();
            if ivl.length() > EFF_ZERO && new_param.length() > EFF_ZERO {
                // for every break
                for b in &mut self.breaks {
                    *b = ((*b - ivl.min()) / ivl.length()) * new_param.length() + new_param.min();
                }
            } else {
                // working with zero length intervals
                self.breaks.clear();
                self.conts.clear();
                self.need_breaks = true;
            }
        }

        // pass the call along to the curve
        self.curve.edit_parameterization(k, new_param)
    }

    /// `ReverseParameterization`: reverses the base curve; returns the new interval
    /// of `old_interval`. The break cache is kept, as upstream.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the curve is not owned; those of the base curve's reversal.
    fn reverse_parameterization(
        &mut self,
        k: &Kernel,
        old_interval: &Extent1d,
    ) -> Result<Extent1d> {
        // Don't own curve can not reverse parameterization
        if !self.owns_curve() {
            return Err(SolidError::curve(
                OP,
                CurveFailure::BaseCurveNotOwned {
                    edit: CurveEdit::Reparametrise,
                },
            ));
        }
        self.curve.reverse_parameterization(k, old_interval)
    }

    /// `Trim`: trims the base curve (`trim_interval` may be snapped) and drops the
    /// break cache.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the curve is not owned; those of the base curve's trim.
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
        if !self.owns_curve() {
            return Err(SolidError::curve(
                OP,
                CurveFailure::BaseCurveNotOwned {
                    edit: CurveEdit::Trim,
                },
            ));
        }

        // pass the call along to the Curve
        self.curve
            .trim_with_zone_tol(k, trim_interval, mode, zone_tol_3d)?;

        // clear the knots
        if !self.need_breaks {
            self.breaks.clear();
            self.conts.clear();
            self.need_breaks = true;
        }
        Ok(())
    }
}

impl CurveEvaluate for CrvInVolume {
    fn dim(&self) -> u64 {
        Self::dim(self)
    }

    fn natural_interval(&self) -> Extent1d {
        Self::natural_interval(self)
    }

    fn evaluate(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        Self::evaluate_itself(self, k, t, num_derivs, from_left, non_zero_tangents)
    }

    fn evaluate_point(&self, k: &Kernel, t: f64) -> Result<Point3> {
        Self::evaluate_point_itself(self, k, t)
    }
}
