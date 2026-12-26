// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The bend volume `SmBendVolume`: a map that wraps planes parallel to the neutral
//! plane onto cylindrical shells about the bend axis, like bending sheet metal (the
//! inverse of the unbend volume).
//!
//! Upstream: `source/SMLib/src/SmBendVolume.cpp`, `source/SMLib/inc/SmBendVolume.h`.
//!
//! The simple map takes the parameter point `(u, v, w)` to
//! `(u cos(v / d), u sin(v / d), w)` with `d` the neutral distance: `u` is the radius
//! and `v` the arc length on the neutral shell. Its natural domain is the half space
//! `u >= singularity_tol` over one period `|v| <= pi d`; it is singular on the `w`
//! axis. The orient map places the bend frame (origin, mid direction, binormal, axis)
//! in in-space.
//!
//! | Rust                                              | Upstream                                       |
//! |---------------------------------------------------|------------------------------------------------|
//! | [`BendVolume`]                                    | `SmBendVolume` (members `m_dBendNeutralDist`, `m_dSingularityTol`) |
//! | [`BendVolume::new`], `Default`                    | `SmBendVolume(const SmContext*)`               |
//! | [`BendVolume::create`]                            | `SmBendVolume(crContext, Center, Axis, MidDir, NeutralDist, SingularityTol)` |
//! | [`Volume::copy`] (bend arm)                       | `SmBendVolume(const SmBendVolume&, SmBoolean)`, `Copy` |
//! | `Drop` (implicit)                                 | `~SmBendVolume`                                |
//! | [`Volume::approx_eq`] (bend arm), [`BendVolume::members_eq`] | `operator==`                        |
//! | [`BendVolume::natural_param_domain`]              | `GetNaturalParamDomain`                        |
//! | [`BendVolume::legal_min_u`]                       | `GetLegalMinU`                                 |
//! | [`Volume::bend_origin`], [`Volume::bend_axis`], [`Volume::bend_mid_dir`], [`Volume::bend_binormal`] | `GetBendOrigin`, `GetBendAxis`, `GetBendMidDir`, `GetBendBinormal` |
//! | [`BendVolume::bend_neutral_dist`], [`BendVolume::singularity_tol`] | `GetBendNeutralDist`, `GetSingularityTol` |
//! | [`BendVolume::evaluate`]                          | `Evaluate`                                     |
//! | [`BendVolume::evaluate_simple`]                   | `EvaluateSimple`                               |
//! | [`BendVolume::evaluate_bounding_box_simple`] | `EvaluateBoundingBoxSimple` |
//! | [`BendVolume::trim_param_bounding_box_simple`] | `TrimParamBoundingBoxSimple` |
//! | [`BendVolume::inv_evaluate_guess_point_simple`]   | `InvEvaluateGuessPointSimple`                  |
//! | [`BendVolume::global_point_solve_simple`]         | `GlobalPointSolveSimple`                       |
//! | [`BendVolume::local_point_solve_simple`]          | `LocalPointSolveSimple`                        |
//! | [`BendVolume::is_bounded_simple`]                 | `IsBoundedSimple`                              |
//! | [`BendVolume::is_point_in_param_domain_simple`]   | `IsPointInParamDomainSimple`                   |
//! | [`BendVolume::is_line_in_param_domain_simple`]    | `IsLineInParamDomainSimple`                    |
//! | [`BendVolume::is_curve_in_param_domain_simple`]   | `IsCurveInParamDomainSimple`                   |
//! | [`BendVolume::read_from_db`]                      | `ReadFromDB`                                   |
//! | [`BendVolume::write_to_db`]                       | `WriteToDB` (the members, before the base data) |
//! | [`BendVolume::make_exact_b_spline_1st_out_surface`] | `MakeExactBSpline1stOutSurface` (in no unit in units.json; called by `SrfInVolume::make_exact_b_spline_if_possible_with`) |
//! | [`BendVolume::make_exact_b_spline_1st_out_curve`] | `MakeExactBSpline1stOutCurve` (in no unit in units.json; called by `CrvInVolume::make_exact_b_spline_if_possible_with`) |
//! | [`BEND_VOLUME_TYPE`], [`is_kind_of`], [`Volume::type_code`] and friends | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`), `IsKindOf` |
//!
//! Deviations:
//! - **Volume base.** The bend is the [`VolumeKind::Bend`] variant of a [`Volume`],
//!   which holds the orient and next maps; the virtual overrides are dispatched from
//!   [`Volume`] (`surface::volume::p1`). [`BendVolume::evaluate`] reads the frame
//!   and next maps from the volume it is given.
//! - **Constructor.** The component constructor is not in the unit's function list
//!   (nothing else owns it) but is ported as [`BendVolume::create`] because it is
//!   the only way upstream builds a usable bend. Its zero-vector repair compares
//!   `Unitize`'s `SM_ERR_INVALID_INPUT` with `SM_ERR`, so the first two repair
//!   branches never run; ported as it behaves (as for the twist and unbend
//!   volumes). A neutral distance below the clamped singularity tolerance becomes
//!   `1.0`. Contexts and the `SE_MSG` reports (also those of the evaluations for
//!   points with `u < GetLegalMinU()`) are dropped.
//! - **Default construction.** A default-constructed bend has neutral distance `0`
//!   (the empty constructor's initializer) and singularity tolerance
//!   `SM_UNDEF_DOUBLE` (the member initializer) ([`BendVolume::new`]).
//! - **Bounding boxes.** `EvaluateBoundingBoxSimple` is analytic, in projection
//!   space. [`BendVolume::evaluate_bounding_box_simple`] computes tight containing
//!   mid-angle pseudo-box intervals (propagating `±SM_INFINITE_PARAMETER` along
//!   unbounded `u` rays) and uses sines for the unbounded-`u` `y` maximum (`WR-59`;
//!   `WR-59`),
//!   where upstream's pseudo box uses `sin(theta_end)` and compares the half-angle
//!   against `SM_PI` instead of `SM_PI / 2`, and its unbounded-`u` branch takes the `y`
//!   maximum from cosines. As upstream, the unbounded-`u` branch tests
//!   `dThetaMin < 0 || dThetaMax <= 0` for the `y` minimum, the containment tests
//!   compare angles that are not reduced to one period, and `SetMinMax` fails (output
//!   box left as it was) when a minimum exceeds its maximum. The unused parameter
//!   pseudo box is dropped.
//! - **Trim.** [`BendVolume::trim_param_bounding_box_simple`] shifts non-seam-crossing
//!   periodic intervals into `[-pi * |d|, pi * |d|]` and expands seam-crossing or
//!   full-period/unbounded intervals to `[-pi * |d|, pi * |d|]` (a bend of neutral
//!   distance 0 trims `v` to 0, a non-finite period leaves `v` as it is) (`WR-60`;
//!   `WR-60`),
//!   where upstream's `TrimParamBoundingBoxSimple` clamps each end with
//!   `SM_CLAMP_TO_PERIOD`, ignores the status of its final `SetMinMax`, and so leaves
//!   `trim_box` unchanged when the clamped box is inverted (across `v = ±pi * d`).
//! - **Inverse guess.** `InvEvaluateGuessPointSimple` writes its guesses and returns
//!   `SM_ERR` near the axis: [`BendVolume::inv_evaluate_guess_point_simple`]
//!   returns both; the [`Volume`] dispatch turns the failure into `SM_ERR` (its
//!   callers propagate it).
//! - **Solvers.** `GlobalPointSolveSimple` and `LocalPointSolveSimple` cannot fail
//!   and ignore the parameter domain (dropped); they return upstream's
//!   `rbFoundAnswer` (always `true`). The volume itself (`m_apObjects[0] = this`) is
//!   the caller's object handle.
//! - **`IsCurveInParamDomainSimple`** asks [`Curve::is_on_positive_side_of_planes`]
//!   (`SmCurve::IsOnPositiveSideOfPlanes`) and takes the [`Kernel`] it needs.
//! - **`ReadFromDB`** reads the two members, then the base data
//!   ([`Volume::read_base_from_db`], status ignored as upstream). Filling a given object (`rpNewVolume != NULL`) is not
//!   modelled; a new volume is always made.
//! - **Unused arguments** upstream ignores (the from-left flags, zero-tangent and
//!   zero-sampling options of the evaluations) are dropped where the call is local
//!   to this module.
//! - **`MakeExactBSpline1stOutCurve`** takes the input space as a flag, as the surface
//!   variant, and returns the new curve (`None` for upstream's `NULL`). The statuses
//!   upstream ignores (the sample `EvaluatePoint`s, the end-point `MapPoint` /
//!   `EvaluatePoint`, `Evaluate`, `CCWAngleBetween`) leave the previous value
//!   ([`Vec3::UNDEF`] for points, `0` for angles; upstream's angles are then
//!   uninitialised). The unused plane-distance sums and the debug drawing are dropped.
//!   When all three frame planes are constant (a degenerate curve) the line is built
//!   and then replaced by the circle, as upstream (which leaks the line).
//! - **`MakeExactBSpline1stOutSurface`** takes the input space as a flag
//!   (`in_space`: `SM_VS_IN_SPACE`; otherwise `SM_VS_PARAM_SPACE`, so the invalid-space
//!   `SM_ERR` has no counterpart) and returns the new surface (`None` for upstream's
//!   `NULL`). The statuses upstream ignores (the sample `EvaluatePoint`s, the corner
//!   `MapPoint` / `EvaluatePoint`, `EvaluateNormal`, the `SetUMin`-style setters)
//!   leave the previous value, as upstream's out-params do (the defaults are
//!   [`Vec3::UNDEF`]); [`SolidError::Unported`] still propagates. When more than one
//!   frame plane is constant (a degenerate input), each matching branch builds its
//!   surface and the last one wins (upstream leaks the earlier ones). The unused
//!   `sCylinderOrigin` and the debug drawing are dropped.
//! - **Recursion:** none here; the next-map compounding recurses through
//!   [`Volume::map`] as in `surface::volume::p1`.
pub(crate) use ::solidcore_geom::surface::bend_volume::*;
pub(crate) use ::solidcore_geometry4::surface::bend_volume::*;

use crate::curve::ellipse::EllipseOptions;
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::is_zero;
use crate::geom::tol::scaled_zero2;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::transform::Transform;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{
    is_infinite_param, max2, max4, min2, min4, rad_to_deg, EFF_ZERO, EFF_ZERO_DEG,
    INFINITE_PARAMETER, PI, UNDEF_DOUBLE,
};
use crate::nurbs::knots::Side;
use crate::surface::plane::p1::Plane;
use crate::surface::volume::p1::{
    concat_evals, is_kind_of as volume_is_kind_of, EvalOptions, Volume, VolumeKind,
};
use crate::surface::volume::p2::ignore_read;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

pub(crate) use crate::surface::volume::p1::BEND_VOLUME_TYPE;

/// The members of `SmBendVolume`; its orient map (the bend frame) and any next maps
/// live in the [`Volume`] holding it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BendVolume {
    /// `m_dBendNeutralDist`: the distance along the mid direction from the bend axis
    /// to the neutral plane.
    pub bend_neutral_dist: f64,
    /// `m_dSingularityTol`: the smallest distance of a non-singular point from the
    /// singularity at `u = 0`.
    pub singularity_tol: f64,
}

impl Default for BendVolume {
    fn default() -> Self {
        Self::new()
    }
}

impl BendVolume {
    /// The default-constructed bend (`SmBendVolume(const SmContext*)`): neutral
    /// distance `0` and singularity tolerance `SM_UNDEF_DOUBLE` (its member
    /// initializer).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            bend_neutral_dist: 0.0,
            singularity_tol: UNDEF_DOUBLE,
        }
    }

    /// A bend with the given members as stored, unchecked (the state `ReadFromDB`
    /// builds).
    #[must_use]
    pub const fn from_members(bend_neutral_dist: f64, singularity_tol: f64) -> Self {
        Self {
            bend_neutral_dist,
            singularity_tol,
        }
    }

    /// The bend volume about the in-space line through `center` along `axis`, the
    /// parameter `u` axis along `mid_dir`, neutral plane at `bend_neutral_dist` (the
    /// component constructor; upstream's default `singularity_tol` is
    /// `SM_ZONE_TOL_3D`). Bad input is repaired, never rejected: the tolerance is
    /// raised to `SM_ZONE_TOL_3D`, a neutral distance below it becomes `1.0`, zero
    /// vectors are replaced by a frame about the axis and a mid direction not
    /// perpendicular to the axis is projected (or, when parallel, replaced).
    #[must_use]
    pub fn create(
        center: Point3,
        axis: Vec3,
        mid_dir: Vec3,
        bend_neutral_dist: f64,
        singularity_tol: f64,
    ) -> Volume {
        let mut bend = Self::from_members(bend_neutral_dist, singularity_tol);

        // check input - dSingularityTol >= SM_ZONE_TOL_3D
        if bend.singularity_tol < ZONE_TOL_3D {
            bend.singularity_tol = ZONE_TOL_3D;
        }

        // check input - Positive Definite BendNeutralDistance
        if bend_neutral_dist < bend.singularity_tol {
            // do the best we can
            bend.bend_neutral_dist = 1.0;
        }

        // unitize bend vectors
        let (mut bend_axis, ok1) = unitize(axis);
        let (mut bend_mid_dir, ok2) = unitize(mid_dir);

        // check input - nonZero input vectors
        if !ok1 || !ok2 {
            // Upstream compares the failed statuses (SM_ERR_INVALID_INPUT) with SM_ERR,
            // so only its last branch runs: a frame about the (repaired) axis.
            if let Ok([x, y, _]) = bend_axis.make_unit_ortho_vectors(None) {
                bend_axis = x;
                bend_mid_dir = y;
            }
        }

        // check input - bend vectors must be perpendicular to one another
        if !bend_axis.is_perpendicular_to(bend_mid_dir, EFF_ZERO_DEG) {
            if bend_axis.is_parallel_to(bend_mid_dir, EFF_ZERO_DEG) {
                // Axis and StartDir don't span a plane - do the best we can
                if let Ok([x, _, z]) = bend_mid_dir.make_unit_ortho_vectors(None) {
                    bend_mid_dir = x;
                    bend_axis = z;
                }
            } else {
                bend_mid_dir = bend_axis.cross(bend_mid_dir.cross(bend_axis));
                bend_mid_dir = unitize(bend_mid_dir).0;
            }
        }

        // set BendBinormal perp to both BendAxis and BendMidDir
        let bend_binormal = bend_axis.cross(bend_mid_dir);

        // build BendCoordinates into m_pOrientMap
        let orient = Transform::new(center, bend_mid_dir, bend_binormal, Some(bend_axis));
        Volume::oriented(VolumeKind::Bend(bend), Some(orient))
    }

    /// `m_dBendNeutralDist` (`GetBendNeutralDist`).
    #[must_use]
    pub const fn bend_neutral_dist(&self) -> f64 {
        self.bend_neutral_dist
    }

    /// `m_dSingularityTol` (`GetSingularityTol`).
    #[must_use]
    pub const fn singularity_tol(&self) -> f64 {
        self.singularity_tol
    }

    /// The smallest legal `u` distance from the singular plane `u = 0`:
    /// `singularity_tol - SM_EFF_ZERO` (`GetLegalMinU`).
    #[must_use]
    pub fn legal_min_u(&self) -> f64 {
        self.singularity_tol - EFF_ZERO
    }

    /// The member part of `operator==`: `SM_IS_ZERO` of the differences of the
    /// neutral distances and of the singularity tolerances.
    #[must_use]
    pub fn members_eq(&self, other: &Self) -> bool {
        let mut rtn = true;
        rtn &= is_zero(self.bend_neutral_dist - other.bend_neutral_dist);
        rtn &= is_zero(self.singularity_tol - other.singularity_tol);
        rtn
    }

    /// The parameter domain: the half space `u >= singularity_tol` over the primary
    /// period `|v| <= pi d`, unbounded in `w` (`GetNaturalParamDomain`).
    #[must_use]
    pub fn natural_param_domain(&self) -> Extent3d {
        let min_y = -PI * self.bend_neutral_dist;
        let max_y = -min_y;

        // init output to positive definite u half-space
        Extent3d::from_bounds(
            self.singularity_tol,
            min_y,
            -INFINITE_PARAMETER,
            INFINITE_PARAMETER,
            max_y,
            INFINITE_PARAMETER,
        )
    }

    /// Out-space position and partial derivatives `0..=n` (`n <= 3`) of the parameter
    /// point, `D[u][v][w]` (`Evaluate`): the bend evaluated directly in the in-space
    /// frame of `volume`'s orient map, then compounded through its next maps when
    /// `opts.with_compounding`. `volume` is the volume holding this bend.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`) for `n > 3`; the next
    /// maps' failures.
    pub fn evaluate(
        &self,
        volume: &Volume,
        param_point: Point3,
        n: usize,
        opts: &EvalOptions,
    ) -> Result<Vec<Vec3>> {
        // check input - limit the number of derivatives
        if n > MAX_DERIV {
            return Err(SolidError::invalid_input(
                OP_EVAL,
                "highest derivative above 3",
            ));
        }
        // (a point with u < GetLegalMinU() is only reported upstream)
        let n1 = n + 1;
        let sv = |u: usize, v: usize, w: usize| (u * n1 + v) * n1 + w;

        // locals
        let du = param_point.x;
        let dv = param_point.y;
        let dw = param_point.z;
        let cos = det::cos(dv / self.bend_neutral_dist);
        let sin = det::sin(dv / self.bend_neutral_dist);
        let mid = volume.bend_mid_dir();
        let bin = volume.bend_binormal();
        let axis = volume.bend_axis();

        // init output array
        let mut d = vec![Vec3::ZERO; eval_size(n)];
        let mut put = |i: usize, v: Vec3| {
            if let Some(slot) = d.get_mut(i) {
                *slot = v;
            }
        };

        // position
        put(
            0,
            volume.bend_origin() + (du * cos) * mid + (du * sin) * bin + dw * axis,
        );

        // 1st derivs
        if n >= 1 {
            let di1 = 1.0 / self.bend_neutral_dist;
            put(sv(1, 0, 0), cos * mid + sin * bin);
            put(
                sv(0, 1, 0),
                (-du * di1 * sin) * mid + (du * di1 * cos) * bin,
            );
            put(sv(0, 0, 1), axis);

            // NonZero 2nd derivs
            if n >= 2 {
                let di2 = di1 * di1;
                put(sv(1, 1, 0), (-di1 * sin) * mid + (di1 * cos) * bin);
                put(
                    sv(0, 2, 0),
                    (-du * di2 * cos) * mid + (-du * di2 * sin) * bin,
                );

                // NonZero 3rd derivs
                if n >= 3 {
                    let di3 = di2 * di1;
                    put(sv(1, 2, 0), (-di2 * cos) * mid + (-di2 * sin) * bin);
                    put(
                        sv(0, 3, 0),
                        (du * di3 * sin) * mid + (-du * di3 * cos) * bin,
                    );
                }
            }
        }

        // Map OutSpace Point through concatenated NextMaps
        match volume.next_map() {
            Some(next) if opts.with_compounding => {
                let position = d.first().copied().unwrap_or(Vec3::UNDEF);
                // Map runs with compounding (its default)
                let map_opts = EvalOptions {
                    with_compounding: true,
                    ..*opts
                };
                let next_derivs = next.map(position, n, &map_opts)?;
                // Concatenate Evaluate(ParamPoint) = Next(Mid(ParamPoint))
                concat_evals(n, &d, &next_derivs)
            }
            _ => Ok(d),
        }
    }

    /// Projection-space position and partial derivatives `0..=n` (`n <= 3`) of the
    /// parameter point, `D[u][v][w]`, without orientation or compounding
    /// (`EvaluateSimple`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`) for `n > 3`.
    pub fn evaluate_simple(&self, param_point: Point3, n: usize) -> Result<Vec<Vec3>> {
        // check input - limit the number of derivatives
        if n > MAX_DERIV {
            return Err(SolidError::invalid_input(
                OP_EVAL_SIMPLE,
                "highest derivative above 3",
            ));
        }
        let n1 = n + 1;
        let sv = |u: usize, v: usize, w: usize| (u * n1 + v) * n1 + w;

        // locals
        let du = param_point.x;
        let dv = param_point.y;
        let dw = param_point.z;
        let cos = det::cos(dv / self.bend_neutral_dist);
        let sin = det::sin(dv / self.bend_neutral_dist);

        // init output array
        let mut d = vec![Vec3::ZERO; eval_size(n)];
        let mut put = |i: usize, v: Vec3| {
            if let Some(slot) = d.get_mut(i) {
                *slot = v;
            }
        };

        // position
        put(0, Vec3::new(du * cos, du * sin, dw));

        // 1st derivs
        if n >= 1 {
            let di1 = 1.0 / self.bend_neutral_dist;
            put(sv(1, 0, 0), Vec3::new(cos, sin, 0.0));
            put(sv(0, 1, 0), Vec3::new(-du * di1 * sin, du * di1 * cos, 0.0));
            put(sv(0, 0, 1), Vec3::new(0.0, 0.0, 1.0));

            // 2nd derivs (Duu, Duw, Dvw, Dww are zero)
            if n >= 2 {
                let di2 = di1 * di1;
                put(sv(1, 1, 0), Vec3::new(-di1 * sin, di1 * cos, 0.0));
                put(
                    sv(0, 2, 0),
                    Vec3::new(-du * di2 * cos, -du * di2 * sin, 0.0),
                );

                // 3rd derivs (all but Duvv and Dvvv are zero)
                if n >= 3 {
                    let di3 = di2 * di1;
                    put(sv(1, 2, 0), Vec3::new(-di2 * cos, -di2 * sin, 0.0));
                    put(sv(0, 3, 0), Vec3::new(du * di3 * sin, -du * di3 * cos, 0.0));
                }
            }
        }
        Ok(d)
    }

    /// The projection-space boxes containing the image of `param_box`
    /// (`EvaluateBoundingBoxSimple`), written into the requested outputs: the
    /// axis-aligned box from the mapped corners and the extreme angles (with
    /// unbounded sides when `param_box` reaches `u = SM_INFINITE_PARAMETER`), and a
    /// pseudo box oriented on the mapped mid-angle direction. `proj_box` is left
    /// unchanged when its computed minimum exceeds its maximum on an axis.
    ///
    /// The pseudo box is built from the exact radial/angular cosine and sine extrema
    /// over `[u_min, u_max] × [-half_angle, half_angle]` (propagating
    /// `±SM_INFINITE_PARAMETER` along unbounded `u` rays), and `proj_box`'s `y_max` is
    /// `max(sin(theta_min), sin(theta_max)) * u_min` when `u_max ==
    /// SM_INFINITE_PARAMETER`, `theta_min < 0` and `theta_max <= 0` (`WR-59`). That
    /// bound holds for angles in `[-pi, 0]`; for `theta_min < -pi`, a box outside the
    /// bend's domain, the axis box can miss part of the image. The pseudo box
    /// is left unchanged when `param_box` is inside-out or the neutral distance is 0
    /// or not finite.
    pub fn evaluate_bounding_box_simple(
        &self,
        param_box: &Extent3d,
        proj_box: Option<&mut Extent3d>,
        proj_pseudo_box: Option<&mut PseudoBox>,
    ) {
        // no work - no output
        if proj_box.is_none() && proj_pseudo_box.is_none() {
            return;
        }
        // (a box reaching u < GetLegalMinU() is only reported upstream)

        // locals
        let v_min = param_box.v_min();
        let v_max = param_box.v_max();
        let theta_min = v_min / self.bend_neutral_dist;
        let theta_max = v_max / self.bend_neutral_dist;
        let cos_theta_min = det::cos(theta_min);
        let sin_theta_min = det::sin(theta_min);
        let cos_theta_max = det::cos(theta_max);
        let sin_theta_max = det::sin(theta_max);
        let u_min = param_box.u_min();
        let u_max = param_box.u_max();
        let half_pi = PI / 2.0;

        // when asked build ProjectSpace BBox
        if let Some(b) = proj_box {
            let (x_min, x_max, y_min, y_max);
            if u_max == INFINITE_PARAMETER {
                // dXMax - infinite when ParamBox maps above the X = 0 plane
                x_max = if is_contained(theta_max, -half_pi, half_pi)
                    || is_contained(theta_min, -half_pi, half_pi)
                    || (theta_min < -half_pi && theta_max > half_pi)
                {
                    INFINITE_PARAMETER
                } else {
                    // set Max X from Min Radius Corner Values
                    max2(cos_theta_min, cos_theta_max) * u_min
                };

                // dXMin - negative infinite when ParamBox maps below the X = 0 plane
                x_min = if is_contained(theta_min, -half_pi, -PI)
                    || is_contained(theta_min, half_pi, PI)
                    || is_contained(theta_max, -half_pi, -PI)
                    || is_contained(theta_max, half_pi, PI)
                {
                    -INFINITE_PARAMETER
                } else {
                    // set Min X from min Radius Corner Values
                    min2(cos_theta_min, cos_theta_max) * u_min
                };

                // dYMax - infinite when Param Box maps above the Y = 0 plane
                y_max = if theta_min >= 0.0 || theta_max > 0.0 {
                    INFINITE_PARAMETER
                } else {
                    // WR-59: the sines of the end angles at minimum radius (upstream
                    // uses the cosines here)
                    max2(sin_theta_min, sin_theta_max) * u_min
                };

                // dYMin - negative infinite when paramBox maps below the Y = 0 plane
                y_min = if theta_min < 0.0 || theta_max <= 0.0 {
                    -INFINITE_PARAMETER
                } else {
                    // dYMin is taken from the min radius corner points
                    min2(sin_theta_min, sin_theta_max) * u_min
                };
            } else {
                // X interval is defined by corner points and the Theta = 0 map point
                let corners_x = [
                    cos_theta_min * u_min,
                    cos_theta_min * u_max,
                    cos_theta_max * u_min,
                    cos_theta_max * u_max,
                ];
                let [a, b2, c, d] = corners_x;
                if is_contained(0.0, theta_min, theta_max) {
                    // Theta = 0.0 is within the ParamBox domain
                    x_max = u_max;
                    x_min = min4(a, b2, c, d);
                } else {
                    // X Min and Max are the min and max values of the 4 mapped corners
                    x_min = min4(a, b2, c, d);
                    x_max = max4(a, b2, c, d);
                }

                // Y interval is defined by the corner points and the Theta = Pi/2
                // and - Pi/2 points
                let [a, b2, c, d] = [
                    sin_theta_min * u_min,
                    sin_theta_min * u_max,
                    sin_theta_max * u_min,
                    sin_theta_max * u_max,
                ];
                let up = is_contained(half_pi, theta_min, theta_max);
                let down = is_contained(-half_pi, theta_min, theta_max);
                if up && down {
                    y_max = u_max;
                    y_min = -u_max;
                } else if up {
                    y_max = u_max;
                    y_min = min4(a, b2, c, d);
                } else if down {
                    y_max = max4(a, b2, c, d);
                    y_min = -u_max;
                } else {
                    // the corners define the box
                    y_max = max4(a, b2, c, d);
                    y_min = min4(a, b2, c, d);
                }
            }

            // set the output (status ignored upstream: an inverted box is not set)
            let _ = b.set_min_max_coords(
                x_min,
                y_min,
                param_box.w_min(),
                x_max,
                y_max,
                param_box.w_max(),
            );
        }

        // when asked - build a ProjPseudoBox oriented about the center of the mapped
        // ParamBox
        if let Some(pb) = proj_pseudo_box {
            if !param_box.has_negative_volume()
                && self.bend_neutral_dist != 0.0
                && self.bend_neutral_dist.is_finite()
            {
                let v_unbounded = is_infinite_param(v_min) || is_infinite_param(v_max);
                let v_mid = if v_unbounded {
                    0.0
                } else {
                    v_min + (v_max - v_min) / 2.0
                };
                let raw_theta_mid = v_mid / self.bend_neutral_dist;
                let theta_mid = if raw_theta_mid.is_finite() {
                    raw_theta_mid
                } else {
                    0.0
                };
                let cos_theta_mid = det::cos(theta_mid);
                let sin_theta_mid = det::sin(theta_mid);

                let (cos_min, sin_max) = if v_unbounded {
                    (-1.0, 1.0)
                } else {
                    let half_angle =
                        max2((theta_min - theta_mid).abs(), (theta_max - theta_mid).abs());
                    let c_min = if half_angle < PI {
                        det::cos(half_angle)
                    } else {
                        -1.0
                    };
                    let s_max = if half_angle < half_pi {
                        det::sin(half_angle)
                    } else {
                        1.0
                    };
                    (c_min, s_max)
                };

                let u_min_neg_inf = is_infinite_param(u_min) && u_min < 0.0;
                let u_max_pos_inf = is_infinite_param(u_max) && u_max > 0.0;
                let unbounded_y_max = if sin_max > 0.0 {
                    INFINITE_PARAMETER
                } else {
                    0.0
                };
                let (x_min, x_max, y_max) = match (u_min_neg_inf, u_max_pos_inf) {
                    (false, false) => (
                        min4(cos_min * u_min, cos_min * u_max, u_min, u_max),
                        max4(cos_min * u_min, cos_min * u_max, u_min, u_max),
                        sin_max * max2(u_min.abs(), u_max.abs()),
                    ),
                    (false, true) => (
                        if cos_min < 0.0 {
                            -INFINITE_PARAMETER
                        } else {
                            min2(cos_min * u_min, u_min)
                        },
                        INFINITE_PARAMETER,
                        unbounded_y_max,
                    ),
                    (true, false) => (
                        -INFINITE_PARAMETER,
                        if cos_min < 0.0 {
                            INFINITE_PARAMETER
                        } else {
                            max2(cos_min * u_max, u_max)
                        },
                        unbounded_y_max,
                    ),
                    (true, true) => (-INFINITE_PARAMETER, INFINITE_PARAMETER, unbounded_y_max),
                };
                let y_min = -y_max;

                let pseudo_x = Vec3::new(cos_theta_mid, sin_theta_mid, 0.0);
                let pseudo_y = Vec3::new(-sin_theta_mid, cos_theta_mid, 0.0);
                let pseudo_z = Vec3::new(0.0, 0.0, 1.0);

                let ivl_x = Extent1d::from_min_max(x_min, x_max);
                let ivl_y = Extent1d::from_min_max(y_min, y_max);
                let ivl_z = Extent1d::from_min_max(param_box.w_min(), param_box.w_max());

                let _ = pb.set_basis(pseudo_x, pseudo_y, pseudo_z);
                pb.set_intervals(ivl_x, ivl_y, ivl_z);
            }
        }
    }

    /// Trims `param_box` to the natural domain into `trim_box`
    /// (`TrimParamBoundingBoxSimple`): `u` to `u >= singularity_tol` and `v` to the
    /// primary period `[-pi * |d|, pi * |d|]` (`WR-60`). A `v` interval shorter than a
    /// period that does not straddle the seam `±pi * |d|` (within `SM_EFF_ZERO`) is
    /// shifted into the primary period; one that crosses the seam, or is a whole period
    /// or unbounded, becomes the whole primary period. A bend of neutral distance 0
    /// trims `v` to 0; one whose period is not finite leaves `v` as it is. On `Ok(())`
    /// `trim_box` is never inverted.
    ///
    /// # Errors
    ///
    /// `SM_ERR`, with `trim_box` initialised to the empty box, when `param_box` is
    /// inside-out, holds a NaN, has `v_min == v_max` at an infinite value or lies
    /// entirely below `u = singularity_tol`; when the bend's neutral distance or
    /// singularity tolerance is NaN; or, for a bend of neutral distance 0, when
    /// `param_box` lies off `v = 0`.
    pub fn trim_param_bounding_box_simple(
        &self,
        param_box: &Extent3d,
        trim_box: &mut Extent3d,
    ) -> Result<()> {
        let mut u_min = param_box.u_min();
        let mut v_min = param_box.v_min();
        let w_min = param_box.w_min();
        let u_max = param_box.u_max();
        let mut v_max = param_box.v_max();
        let w_max = param_box.w_max();

        let has_nan = u_min.is_nan()
            || u_max.is_nan()
            || v_min.is_nan()
            || v_max.is_nan()
            || w_min.is_nan()
            || w_max.is_nan()
            || self.bend_neutral_dist.is_nan()
            || self.singularity_tol.is_nan();
        let degenerate_inf_v = v_min == v_max && !v_min.is_finite();
        let malformed = has_nan || degenerate_inf_v || param_box.has_negative_volume();
        if malformed || u_max < self.singularity_tol {
            trim_box.init();
            return Err(SolidError::surface(
                OP_TRIM,
                if malformed {
                    SurfaceFailure::BendBoxMalformed
                } else {
                    SurfaceFailure::BoxOutsideBendHalfSpace {
                        u_max,
                        limit: self.singularity_tol,
                    }
                },
            ));
        }
        if u_min < self.singularity_tol {
            u_min = self.singularity_tol;
        }

        let half_period = (self.bend_neutral_dist * PI).abs();
        if half_period == 0.0 {
            if v_max < -EFF_ZERO || v_min > EFF_ZERO {
                trim_box.init();
                return Err(SolidError::surface(
                    OP_TRIM,
                    SurfaceFailure::BoxOutsideZeroPeriod { v_min, v_max },
                ));
            }
            v_min = 0.0;
            v_max = 0.0;
        } else {
            let period_min = -half_period;
            let period_max = half_period;
            let period = 2.0 * half_period;
            if period.is_finite() {
                if is_infinite_param(v_min)
                    || is_infinite_param(v_max)
                    || !v_min.is_finite()
                    || !v_max.is_finite()
                    || (v_max - v_min) >= period
                {
                    v_min = period_min;
                    v_max = period_max;
                } else if v_min < period_min || v_max > period_max {
                    let half_span = (v_max - v_min) / 2.0;
                    let wrapped_mid = clamp_to_period(v_min + half_span, period_min, period_max);
                    let shifted_min = wrapped_mid - half_span;
                    let shifted_max = wrapped_mid + half_span;
                    if shifted_min >= period_min - EFF_ZERO && shifted_max <= period_max + EFF_ZERO
                    {
                        v_min = max2(shifted_min, period_min);
                        v_max = min2(shifted_max, period_max);
                        if v_min > v_max {
                            v_min = v_max;
                        }
                    } else {
                        v_min = period_min;
                        v_max = period_max;
                    }
                }
            }
        }

        let _ = trim_box.set_min_max_coords(u_min, v_min, w_min, u_max, v_max, w_max);
        Ok(())
    }

    /// The exact inverse `(r, d atan2(y, x), z)` of `proj_point` (`theta = 0` within
    /// `GetLegalMinU()` of the axis) as the guesses of the Newton solvers, two
    /// (`v = +-d pi`) on the seam (`InvEvaluateGuessPointSimple`). The flag is
    /// `false` (upstream `SM_ERR`, guesses still written) within `GetLegalMinU()` of
    /// the axis.
    #[must_use]
    pub fn inv_evaluate_guess_point_simple(&self, proj_point: Point3) -> (Vec<Point3>, bool) {
        let (sols, r) = self.inverse(proj_point);
        // return value (SM_ERR within the singularity)
        let in_singularity = r < self.legal_min_u();
        (sols, !in_singularity)
    }

    /// The exact inverse of `proj_point`: one parameter point, two on the seam
    /// (`theta = +-pi`, the second with `-v`), and the radius.
    fn inverse(&self, proj_point: Point3) -> (Vec<Point3>, f64) {
        // compute the inverse mapping
        let r = (proj_point.x * proj_point.x + proj_point.y * proj_point.y).sqrt();
        // for points within the singularity set dTheta = 0.0 - otherwise
        // dTheta = ATan(y,x)
        let theta = if r < self.legal_min_u() {
            0.0
        } else {
            det::atan2(proj_point.y, proj_point.x)
        };
        let d = self.bend_neutral_dist;

        // remember 2 solutions for seams
        let on_seam = is_zero(theta - PI) || is_zero(theta + PI);

        let mut points = vec![Vec3::new(r, d * theta, proj_point.z)];
        // when on the seam - add 2nd solution
        if on_seam {
            points.push(Vec3::new(r, d * -theta, proj_point.z));
        }
        (points, r)
    }

    /// Solves for the parameter point mapping to `proj_point`
    /// (`GlobalPointSolveSimple`): `solutions` becomes the exact inverse (two
    /// solutions on the seam, the second with `-v`) with value `0` and object `this`
    /// (the volume's handle). Returns upstream's `rbFoundAnswer` (`true`).
    pub fn global_point_solve_simple<O: SolutionObject>(
        &self,
        proj_point: Point3,
        solutions: &mut SolutionArray<O>,
        this: O,
    ) -> bool {
        // inverted ParamPoint (the seam's 2nd solution negates the inverted v)
        let (points, _) = self.inverse(proj_point);

        // init output
        solutions.set_size(points.len());

        // set output
        for (ii, p) in points.into_iter().enumerate() {
            if let Some(sol) = solutions.get_mut(ii) {
                Self::fill_solution(sol, p, this);
            }
        }
        true
    }

    /// Solves for the parameter point mapping to `proj_point`
    /// (`LocalPointSolveSimple`): [`BendVolume::global_point_solve_simple`]; on the
    /// seam the solution closer to `guess` (the second on a tie). Returns upstream's
    /// `rbFoundAnswer`.
    pub fn local_point_solve_simple<O: SolutionObject>(
        &self,
        proj_point: Point3,
        guess: Point3,
        solution: &mut Solution<O>,
        this: O,
    ) -> bool {
        let mut solutions = SolutionArray::new();

        // pass the call along
        let found = self.global_point_solve_simple(proj_point, &mut solutions, this);
        let point_of = |s: &Solution<O>| {
            Vec3::new(
                s.start.parameters[0],
                s.start.parameters[1],
                s.start.parameters[2],
            )
        };
        match (solutions.get(0), solutions.get(1)) {
            (Some(s0), None) => *solution = *s0,
            (Some(s0), Some(s1)) => {
                // on a seam - return solution closest to ParamGuessPoint
                let dist_sq0 = point_of(s0).distance_squared(guess);
                let dist_sq1 = point_of(s1).distance_squared(guess);
                *solution = if dist_sq0 < dist_sq1 { *s0 } else { *s1 };
            }
            _ => {}
        }
        found
    }

    /// Sets `solution` to the single-value solution at the parameter point `p` of
    /// object `this`.
    fn fill_solution<O: SolutionObject>(solution: &mut Solution<O>, p: Point3, this: O) {
        solution.solution_type = SolutionType::SingleValue;
        solution.num_variables = 3;
        solution.start.solution_value = 0.0;
        solution.start.parameters[0] = p.x;
        solution.start.parameters[1] = p.y;
        solution.start.parameters[2] = p.z;
        solution.num_objects = 1;
        solution.objects[0] = Some(this);
    }

    /// The bend's parameter space is bounded (the half space `u > 0` and one period)
    /// (`IsBoundedSimple`).
    #[must_use]
    pub const fn is_bounded_simple(&self) -> bool {
        true
    }

    /// Whether the parameter point is in the natural domain: `v / d` in
    /// `[-pi, pi]` (within the scaled zero) and `u > GetLegalMinU()`
    /// (`IsPointInParamDomainSimple`).
    #[must_use]
    pub fn is_point_in_param_domain_simple(&self, param_point: Point3) -> bool {
        // Only ParamPoints in the positive half-space, u>0, and in the
        // PrimaryPeriod are within the SmBendVolume's Natural ParamSpace domain.
        let theta_rad = param_point.y / self.bend_neutral_dist;
        let in_primary_period = is_contained(theta_rad, -PI, PI);
        let in_half_space = param_point.x > self.legal_min_u();
        in_primary_period && in_half_space
    }

    /// Whether the parameter segment is in the domain: both end points are (the
    /// domain is convex) (`IsLineInParamDomainSimple`).
    #[must_use]
    pub fn is_line_in_param_domain_simple(&self, start: Point3, end: Point3) -> bool {
        let mut rtn = self.is_point_in_param_domain_simple(start);
        rtn &= self.is_point_in_param_domain_simple(end);
        rtn
    }

    /// Reads a bend volume from a database stream: the neutral distance and the
    /// singularity tolerance, then the volume base data
    /// ([`Volume::read_base_from_db`], status ignored as upstream) (`ReadFromDB`).
    ///
    /// # Errors
    ///
    /// A failed binary read; the base read's undefined cases
    /// ([`SolidError::Unsupported`]), its nesting bound and [`SolidError::Unported`].
    pub fn read_from_db(db: &mut DatabaseReader, version: u64) -> Result<Volume> {
        // a new SmBendVolume() (neutral distance 0, tolerance SM_UNDEF_DOUBLE)
        let mut bend = Self::new();
        if db.file_type() == FileType::Ascii {
            for slot in [&mut bend.bend_neutral_dist, &mut bend.singularity_tol] {
                if let Some(stream) = db.in_stream_mut() {
                    if let Some(v) = stream.extract_double() {
                        *slot = v;
                    }
                }
                db.go_to_next_line();
            }
        } else {
            bend.bend_neutral_dist = db.read_double()?;
            bend.singularity_tol = db.read_double()?;
        }
        let mut volume = Volume::new(VolumeKind::Bend(bend));
        // read base class data (status ignored)
        ignore_read(volume.read_base_from_db(db, version))?;
        Ok(volume)
    }

    /// The part of `WriteToDB` before the volume base data, the members
    /// [`BendVolume::read_from_db`] reads: `bend_neutral_dist` and `singularity_tol` (ASCII: each value
    /// followed directly by its label, as upstream).
    pub fn write_to_db(&self, db: &mut DatabaseWriter) {
        if db.file_type() == FileType::Ascii {
            db.out_f64(self.bend_neutral_dist);
            db.out_str("BendVolume Bend NeutralDistance \n");
            db.out_f64(self.singularity_tol);
            db.out_str("BendVolume SingularityTol: min legal distance from singularity at U = 0\n");
        } else {
            db.write_double(self.bend_neutral_dist);
            db.write_double(self.singularity_tol);
        }
    }
}

impl Volume {
    /// The in-space point on the bend axis at `w = 0`: the orient origin
    /// (`GetBendOrigin`).
    #[must_use]
    pub fn bend_origin(&self) -> Vec3 {
        self.orient_origin()
    }

    /// The in-space bend axis, the parameter `w` direction: the orient z axis
    /// (`GetBendAxis`).
    #[must_use]
    pub fn bend_axis(&self) -> Vec3 {
        self.orient_z_axis()
    }

    /// The in-space mid direction, the parameter `u` direction: the orient x axis
    /// (`GetBendMidDir`).
    #[must_use]
    pub fn bend_mid_dir(&self) -> Vec3 {
        self.orient_x_axis()
    }

    /// The in-space binormal `axis × mid_dir`, the parameter `v` direction: the
    /// orient y axis (`GetBendBinormal`).
    #[must_use]
    pub fn bend_binormal(&self) -> Vec3 {
        self.orient_y_axis()
    }
}
