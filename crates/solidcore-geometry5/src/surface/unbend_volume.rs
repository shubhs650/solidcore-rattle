// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The unbend volume `SmUnbendVolume`: a map that flattens the cylindrical shells
//! about the unbend axis onto planes, like unbending sheet metal (the inverse of the
//! bend volume).
//!
//! Upstream: `source/SMLib/src/SmUnbendVolume.cpp`, `source/SMLib/inc/SmUnbendVolume.h`.
//!
//! The simple map takes the parameter point `(u, v, w)` to `(r, d theta, w)` with
//! `r = sqrt(u^2 + v^2)`, `theta = atan2(v, u)` and `d` the neutral distance. It is
//! singular on the `w` axis and discontinuous across the half plane `v = 0, u < 0`.
//! The orient map places the unbend frame (origin, mid direction, binormal, axis) in
//! in-space.
//!
//! | Rust                                              | Upstream                                       |
//! |---------------------------------------------------|------------------------------------------------|
//! | [`UnbendVolume`]                                  | `SmUnbendVolume` (members `m_dUnbendNeutralDist`, `m_dSingularityTol`) |
//! | [`UnbendVolume::new`], `Default`                  | `SmUnbendVolume(const SmContext*)`             |
//! | [`UnbendVolume::create`]                          | `SmUnbendVolume(crContext, Center, Axis, MidDir, NeutralDist, SingularityTol)` |
//! | [`Volume::copy`] (unbend arm)                     | `SmUnbendVolume(const SmUnbendVolume&, SmBoolean)`, `Copy` |
//! | `Drop` (implicit)                                 | `~SmUnbendVolume`                              |
//! | [`Volume::approx_eq`] (unbend arm), [`UnbendVolume::members_eq`] | `operator==`                    |
//! | [`UnbendVolume::natural_param_domain`]            | `GetNaturalParamDomain`                        |
//! | [`UnbendVolume::legal_min_u`]                     | `GetLegalMinU`                                 |
//! | [`Volume::unbend_origin`], [`Volume::unbend_axis`], [`Volume::unbend_mid_dir`], [`Volume::unbend_binormal`] | `GetUnbendOrigin`, `GetUnbendAxis`, `GetUnbendMidDir`, `GetUnbendBinormal` |
//! | [`UnbendVolume::unbend_neutral_dist`], [`UnbendVolume::singularity_tol`] | `GetUnbendNeutralDist`, `m_dSingularityTol` (`GetSingularityTol`) |
//! | [`UnbendVolume::evaluate`]                        | `Evaluate`                                     |
//! | [`UnbendVolume::evaluate_simple`]                 | `EvaluateSimple`                               |
//! | [`UnbendVolume::evaluate_bounding_box_simple`]    | `EvaluateBoundingBoxSimple`                    |
//! | [`UnbendVolume::trim_param_bounding_box_simple`]  | `TrimParamBoundingBoxSimple`                   |
//! | [`UnbendVolume::inv_evaluate_guess_point_simple`] | `InvEvaluateGuessPointSimple`                  |
//! | [`UnbendVolume::global_point_solve_simple`]       | `GlobalPointSolveSimple`                       |
//! | [`UnbendVolume::local_point_solve_simple`]        | `LocalPointSolveSimple`                        |
//! | [`UnbendVolume::is_bounded_simple`]               | `IsBoundedSimple`                              |
//! | [`UnbendVolume::is_on_boundary_simple`]           | `IsOnBoundarySimple`                           |
//! | [`UnbendVolume::is_point_in_param_domain_simple`] | `IsPointInParamDomainSimple`                   |
//! | [`UnbendVolume::is_line_in_param_domain_simple`]  | `IsLineInParamDomainSimple`                    |
//! | [`UnbendVolume::is_curve_in_param_domain_simple`] | `IsCurveInParamDomainSimple`                   |
//! | [`UnbendVolume::read_from_db`]                    | `ReadFromDB`                                   |
//! | [`UnbendVolume::write_to_db`]                     | `WriteToDB` (the members, before the base data) |
//! | [`UnbendVolume::make_exact_b_spline_1st_out_surface`] | `MakeExactBSpline1stOutSurface` (in no unit in units.json; called by `SrfInVolume::make_exact_b_spline_if_possible_with`) |
//! | [`UnbendVolume::make_exact_b_spline_1st_out_curve`] | `MakeExactBSpline1stOutCurve` (in no unit in units.json; called by `CrvInVolume::make_exact_b_spline_if_possible_with`) |
//! | [`UNBEND_VOLUME_TYPE`], [`is_kind_of`], [`Volume::type_code`] and friends | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`), `IsKindOf` |
//!
//! Deviations:
//! - **Volume base.** The unbend is the [`VolumeKind::Unbend`] variant of a
//!   [`Volume`], which holds the orient and next maps; the virtual overrides are
//!   dispatched from [`Volume`] (`surface::volume::p1`). The methods that read the
//!   frame or map through the whole volume take that volume.
//! - **Constructor.** The component constructor is not in the unit's function list
//!   (nothing else owns it) but is ported as [`UnbendVolume::create`] because it is
//!   the only way upstream builds a usable unbend. Its zero-vector repair compares
//!   `Unitize`'s `SM_ERR_INVALID_INPUT` with `SM_ERR`, so the first two repair
//!   branches never run; ported as it behaves (as for the twist volume). A neutral
//!   distance below the clamped singularity tolerance becomes `1.0`. Contexts and the
//!   `SE_MSG` reports are dropped.
//! - **Default construction.** A default-constructed unbend has neutral distance `0`
//!   and singularity tolerance `SM_UNDEF_DOUBLE` (the member initializer)
//!   ([`UnbendVolume::new`]).
//! - **`operator==`** assigns the neutral-distance comparison and then overwrites it
//!   with the singularity-tolerance comparison; only the latter decides (kept,
//!   [`UnbendVolume::members_eq`]).
//! - **Bounding boxes.** `EvaluateBoundingBoxSimple` maps the twelve edges of the
//!   parameter box through the whole volume (upstream's lines that would make it a
//!   simple map for the duration are commented out), so the boxes are out-space
//!   boxes; kept. An edge of zero length makes `SmLine::CreateLineSegment` fail and
//!   leaves upstream reading a null or already deleted line:
//!   [`SolidError::InvalidInput`]. A failed `CalculateBoundingBox` (status ignored
//!   upstream) leaves the previous edge's boxes in place. The parameter pseudo box is
//!   unused upstream and dropped; the aliasing copies of the inputs are not needed.
//! - **Solvers.** `GlobalPointSolveSimple` checks the *projection* point with
//!   [`Volume::is_point_in_param_domain`] (`SmVolume::IsPointInParamDomain`, unit
//!   `surface.volume_p2`), as upstream. The solvers return upstream's
//!   `rbFoundAnswer` (`true` whenever they succeed); the volume itself
//!   (`m_apObjects[0] = this`) is the caller's object handle. The unused parameter
//!   guess of the local solve is dropped.
//! - **`IsCurveInParamDomainSimple`** builds the half-plane `SmPlane` and asks
//!   `SmCurve::HasPlaneCrossings`, which needs `SmSurface::GlobalCurveIntersect`
//!   (the plane intersector).
//! - **`IsPointInParamDomainSimple`** passes one boolean for all three out-flags of
//!   `IsOnBoundarySimple`, whose last write `rbOnW = FALSE` then makes it return
//!   `FALSE`: every point is in the domain (ported as that constant; it also decides
//!   degenerate segments of `IsLineInParamDomainSimple` and the domain check of
//!   `GlobalPointSolveSimple`).
//! - **`IsLineInParamDomainSimple`** compares the end points' `y` with the
//!   singularity tolerance (not zero) in its discontinuity test; ported as written.
//! - **`ReadFromDB`** reads the two members, then the base data
//!   ([`Volume::read_base_from_db`], status ignored as upstream). Filling a given object (`rpNewVolume != NULL`) is not
//!   modelled; a new volume is always made.
//! - **Unused arguments** upstream ignores (the from-left flags, zero-tangent and
//!   zero-sampling options of the evaluations, the parameter domain of
//!   `IsOnBoundarySimple`) are dropped where the call is local to this module.
//! - **`MakeExactBSpline1stOutCurve`** takes the input space as a flag, as the surface
//!   variant, and returns the new curve (`None` for upstream's `NULL`). The statuses
//!   upstream ignores (the sample `EvaluatePoint`s, the end-point `MapPoint` /
//!   `EvaluatePoint`, `CCWAngleBetween`) leave the previous value
//!   ([`Vec3::UNDEF`] for points, `0` for angles; upstream's angles are then
//!   uninitialised). The unused plane-distance sums and the debug drawing are dropped.
//! - **`MakeExactBSpline1stOutSurface`** takes the input space as a flag
//!   (`in_space`: `SM_VS_IN_SPACE`; otherwise `SM_VS_PARAM_SPACE`, so the invalid-space
//!   `SM_ERR` has no counterpart) and returns the new surface (`None` for upstream's
//!   `NULL`). The statuses upstream ignores (the sample and corner evaluations,
//!   `EvaluateNormal`, `CCWAngleBetween`, `SetMinMax`) leave
//!   the previous value, as upstream's out-params do (the defaults are
//!   [`Vec3::UNDEF`]; the angle starts at `0`); [`SolidError::Unported`] still
//!   propagates. The debug drawing is dropped.
//! - **Recursion:** none here; the next-map compounding recurses through
//!   [`Volume::map`] as in `surface::volume::p1`.
pub(crate) use ::solidcore_geom::surface::unbend_volume::*;
pub(crate) use ::solidcore_geometry4::surface::unbend_volume::*;

use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::are_same;
use crate::geom::tol::is_zero;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::transform::Transform;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{
    max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_RAD, EFF_ZERO_SQ, INFINITE_PARAMETER,
    UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::knots::Side;
use crate::surface::plane::p1::Plane;
use crate::surface::volume::p1::{
    concat_evals, is_kind_of as volume_is_kind_of, EvalOptions, Volume, VolumeKind,
};
use crate::surface::volume::p2::ignore_read;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

pub(crate) use crate::surface::volume::p1::UNBEND_VOLUME_TYPE;

/// The members of `SmUnbendVolume`; its orient map (the unbend frame) and any next
/// maps live in the [`Volume`] holding it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UnbendVolume {
    /// `m_dUnbendNeutralDist`: the distance along the mid direction from the unbend
    /// axis to the neutral plane.
    pub unbend_neutral_dist: f64,
    /// `m_dSingularityTol`: the smallest distance of a non-singular point from the
    /// singularity at `u = 0`.
    pub singularity_tol: f64,
}

impl Default for UnbendVolume {
    fn default() -> Self {
        Self::new()
    }
}

impl UnbendVolume {
    /// The default-constructed unbend (`SmUnbendVolume(const SmContext*)`): neutral
    /// distance `0` and singularity tolerance `SM_UNDEF_DOUBLE` (its member
    /// initializer).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            unbend_neutral_dist: 0.0,
            singularity_tol: UNDEF_DOUBLE,
        }
    }

    /// An unbend with the given members as stored, unchecked (the state
    /// `ReadFromDB` builds).
    #[must_use]
    pub const fn from_members(unbend_neutral_dist: f64, singularity_tol: f64) -> Self {
        Self {
            unbend_neutral_dist,
            singularity_tol,
        }
    }

    /// The unbend volume about the in-space line through `center` along `axis`, the
    /// parameter `u` axis along `mid_dir`, neutral plane at `unbend_neutral_dist`
    /// (the component constructor; upstream's default `singularity_tol` is `0.01`).
    /// Bad input is repaired, never rejected: the tolerance is raised to
    /// `SM_ZONE_TOL_3D`, a neutral distance below it becomes `1.0`, zero vectors are
    /// replaced by a frame about the axis and a mid direction not perpendicular to
    /// the axis is projected (or, when parallel, replaced).
    #[must_use]
    pub fn create(
        center: Point3,
        axis: Vec3,
        mid_dir: Vec3,
        unbend_neutral_dist: f64,
        singularity_tol: f64,
    ) -> Volume {
        let mut unbend = Self::from_members(unbend_neutral_dist, singularity_tol);

        // check input - dSingularityTol >= SM_ZONE_TOL_3D
        if unbend.singularity_tol < ZONE_TOL_3D {
            unbend.singularity_tol = ZONE_TOL_3D;
        }

        // check input - Positive Definite UnbendNeutralDistance
        if unbend_neutral_dist < unbend.singularity_tol {
            // do the best we can
            unbend.unbend_neutral_dist = 1.0;
        }

        // unitize Unbend vectors
        let (mut unbend_axis, ok1) = unitize(axis);
        let (mut unbend_mid_dir, ok2) = unitize(mid_dir);

        // check input - nonZero input vectors
        if !ok1 || !ok2 {
            // Upstream compares the failed statuses (SM_ERR_INVALID_INPUT) with SM_ERR,
            // so only its last branch runs: a frame about the (repaired) axis.
            if let Ok([x, y, _]) = unbend_axis.make_unit_ortho_vectors(None) {
                unbend_axis = x;
                unbend_mid_dir = y;
            }
        }

        // check input - Unbend vectors must be perpendicular to one another
        if !unbend_axis.is_perpendicular_to(unbend_mid_dir, EFF_ZERO_DEG) {
            if unbend_axis.is_parallel_to(unbend_mid_dir, EFF_ZERO_DEG) {
                // Axis and StartDir don't span a plane - do the best we can
                if let Ok([x, _, z]) = unbend_mid_dir.make_unit_ortho_vectors(None) {
                    unbend_mid_dir = x;
                    unbend_axis = z;
                }
            } else {
                unbend_mid_dir = unbend_axis.cross(unbend_mid_dir.cross(unbend_axis));
                unbend_mid_dir = unitize(unbend_mid_dir).0;
            }
        }

        // set UnbendBinormal perp to both UnbendAxis and UnbendMidDir
        let unbend_binormal = unbend_axis.cross(unbend_mid_dir);

        // build UnbendCoordinates into m_pOrientMap
        let orient = Transform::new(center, unbend_mid_dir, unbend_binormal, Some(unbend_axis));
        Volume::oriented(VolumeKind::Unbend(unbend), Some(orient))
    }

    /// `m_dUnbendNeutralDist` (`GetUnbendNeutralDist`).
    #[must_use]
    pub const fn unbend_neutral_dist(&self) -> f64 {
        self.unbend_neutral_dist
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

    /// The member part of `operator==`: upstream overwrites the neutral-distance
    /// comparison with the tolerance comparison, so only `SM_IS_ZERO` of the
    /// singularity tolerances decides.
    #[must_use]
    pub fn members_eq(&self, other: &Self) -> bool {
        // (upstream's neutral-distance comparison is overwritten before it is read)
        is_zero(self.singularity_tol - other.singularity_tol)
    }

    /// The parameter domain, unbounded in every direction (`GetNaturalParamDomain`).
    #[must_use]
    pub const fn natural_param_domain(&self) -> Extent3d {
        Extent3d::from_bounds(
            -INFINITE_PARAMETER,
            -INFINITE_PARAMETER,
            -INFINITE_PARAMETER,
            INFINITE_PARAMETER,
            INFINITE_PARAMETER,
            INFINITE_PARAMETER,
        )
    }

    /// Out-space position and partial derivatives `0..=n` (`n <= 5`) of the parameter
    /// point, `D[u][v][w]` (`Evaluate`): the unbend evaluated directly in the in-space
    /// frame of `volume`'s orient map, then compounded through its next maps when
    /// `opts.with_compounding`. `volume` is the volume holding this unbend. On the
    /// `w` axis the derivatives divide by zero (NaN / infinite values, as upstream).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`) for `n > 5`; the next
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
                "highest derivative above GW_MAX_DERIV (5)",
            ));
        }
        // (a point within GetLegalMinU of the w axis is only reported upstream)
        let n1 = n + 1;
        let sv = |u: usize, v: usize, w: usize| (u * n1 + v) * n1 + w;

        // locals
        let dd = self.unbend_neutral_dist;
        let du = param_point.x;
        let dv = param_point.y;
        let dw = param_point.z;

        let dr2 = du * du + dv * dv; // (u**2 + v**2)
        let dr1 = dr2.sqrt(); // (u**2 + v**2)**(1/2)

        let datan = det::atan2(dv, du);

        let mid = volume.unbend_mid_dir();
        let bin = volume.unbend_binormal();
        let axis = volume.unbend_axis();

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
            volume.unbend_origin() + dr1 * mid + (dd * datan) * bin + dw * axis,
        );

        // 1st derivs
        if n >= 1 {
            put(sv(1, 0, 0), (du / dr1) * mid - (dd * dv / dr2) * bin);
            put(sv(0, 1, 0), (dv / dr1) * mid + (dd * du / dr2) * bin);
            put(sv(0, 0, 1), axis);

            // NonZero 2nd derivs
            if n >= 2 {
                let dr3 = dr2 * dr1; // (u**2 + v**2)**(3/2)
                let dr4 = dr2 * dr2; // (u**2 + v**2)**(2)
                let duu = du * du;
                let duv = du * dv;
                let dvv = dv * dv;

                put(
                    sv(2, 0, 0),
                    (1.0 / dr1 - duu / dr3) * mid + (dd * 2.0 * duv / dr4) * bin,
                );
                put(
                    sv(1, 1, 0),
                    (-duv / dr3) * mid + (dd * (-1.0 / dr2 + 2.0 * dvv / dr4)) * bin,
                );
                put(
                    sv(0, 2, 0),
                    (1.0 / dr1 - dvv / dr3) * mid + (-dd * 2.0 * duv / dr4) * bin,
                );

                // NonZero 3rd derivs
                if n >= 3 {
                    let dr5 = dr3 * dr2;
                    let dr6 = dr3 * dr3;

                    let duuu = duu * du;
                    let duvv = du * dvv;
                    let duuv = duu * dv;
                    let dvvv = dvv * dv;

                    put(
                        sv(3, 0, 0),
                        (-3.0 * du / dr3 + 3.0 * duuu / dr5) * mid
                            + (dd * (2.0 * dv / dr4 - 8.0 * duuv / dr6)) * bin,
                    );
                    put(
                        sv(2, 1, 0),
                        (-dv / dr3 + 3.0 * duuv / dr5) * mid
                            + (dd * (2.0 * du / dr4 - 8.0 * duvv / dr6)) * bin,
                    );
                    put(
                        sv(1, 2, 0),
                        (-du / dr3 + 3.0 * duvv / dr5) * mid
                            + (dd * (-2.0 * dv / dr4 + 8.0 * duuv / dr6)) * bin,
                    );
                    put(
                        sv(0, 3, 0),
                        (-3.0 * dv / dr3 + 3.0 * dvvv / dr5) * mid
                            + (dd * (-2.0 * du / dr4 + 8.0 * duvv / dr6)) * bin,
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

    /// Projection-space position and partial derivatives `0..=n` (`n <= 5`) of the
    /// parameter point, `D[u][v][w]`, without orientation or compounding
    /// (`EvaluateSimple`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`) for `n > 5`.
    pub fn evaluate_simple(&self, param_point: Point3, n: usize) -> Result<Vec<Vec3>> {
        // check input
        if n > MAX_DERIV {
            return Err(SolidError::invalid_input(
                OP_EVAL_SIMPLE,
                "highest derivative above GW_MAX_DERIV (5)",
            ));
        }
        let n1 = n + 1;
        let sv = |u: usize, v: usize, w: usize| (u * n1 + v) * n1 + w;

        // locals
        let dd = self.unbend_neutral_dist;
        let du = param_point.x;
        let dv = param_point.y;
        let dw = param_point.z;

        let dr2 = du * du + dv * dv; // (u**2 + v**2)
        let dr1 = dr2.sqrt(); // (u**2 + v**2)**(1/2)

        let datan = det::atan2(dv, du);

        // init output array
        let mut d = vec![Vec3::ZERO; eval_size(n)];
        let mut put = |i: usize, v: Vec3| {
            if let Some(slot) = d.get_mut(i) {
                *slot = v;
            }
        };

        // position
        put(0, Vec3::new(dr1, dd * datan, dw));

        // 1st Derivs
        if n >= 1 {
            put(sv(1, 0, 0), Vec3::new(du / dr1, -dd * dv / dr2, 0.0));
            put(sv(0, 1, 0), Vec3::new(dv / dr1, dd * du / dr2, 0.0));
            put(sv(0, 0, 1), Vec3::new(0.0, 0.0, 1.0));

            // NonZero 2nd Derivs (Duw, Dvw, Dww are zero)
            if n >= 2 {
                let dr3 = dr2 * dr1; // (u**2 + v**2)**(3/2)
                let dr4 = dr2 * dr2; // (u**2 + v**2)**(2)
                let duu = du * du;
                let duv = du * dv;
                let dvv = dv * dv;

                put(
                    sv(2, 0, 0),
                    Vec3::new(1.0 / dr1 - duu / dr3, dd * 2.0 * duv / dr4, 0.0),
                );
                put(
                    sv(1, 1, 0),
                    Vec3::new(-duv / dr3, dd * (-1.0 / dr2 + 2.0 * dvv / dr4), 0.0),
                );
                put(
                    sv(0, 2, 0),
                    Vec3::new(1.0 / dr1 - dvv / dr3, -dd * 2.0 * duv / dr4, 0.0),
                );

                // NonZero 3rd Derivs (the w ones are zero)
                if n >= 3 {
                    let dr5 = dr3 * dr2;
                    let dr6 = dr3 * dr3;

                    let duuu = duu * du;
                    let duvv = du * dvv;
                    let duuv = duu * dv;
                    let dvvv = dvv * dv;

                    put(
                        sv(3, 0, 0),
                        Vec3::new(
                            -3.0 * du / dr3 + 3.0 * duuu / dr5,
                            dd * (2.0 * dv / dr4 - 8.0 * duuv / dr6),
                            0.0,
                        ),
                    );
                    put(
                        sv(2, 1, 0),
                        Vec3::new(
                            -dv / dr3 + 3.0 * duuv / dr5,
                            dd * (2.0 * du / dr4 - 8.0 * duvv / dr6),
                            0.0,
                        ),
                    );
                    put(
                        sv(1, 2, 0),
                        Vec3::new(
                            -du / dr3 + 3.0 * duvv / dr5,
                            dd * (-2.0 * dv / dr4 + 8.0 * duuv / dr6),
                            0.0,
                        ),
                    );
                    put(
                        sv(0, 3, 0),
                        Vec3::new(
                            -3.0 * dv / dr3 + 3.0 * dvvv / dr5,
                            dd * (-2.0 * du / dr4 + 8.0 * duvv / dr6),
                            0.0,
                        ),
                    );
                }
            }
        }
        Ok(d)
    }

    /// The parameter box trimmed to the natural domain: unbounded, so a copy
    /// (`TrimParamBoundingBoxSimple`; upstream keeps boxes that touch the
    /// discontinuities).
    #[must_use]
    pub const fn trim_param_bounding_box_simple(&self, param_box: &Extent3d) -> Extent3d {
        *param_box
    }

    /// The parameter point mapping to `proj_point` (exact: the inverse map
    /// `(x cos(y / d), x sin(y / d), z)`), as the single guess of the Newton solvers
    /// (`InvEvaluateGuessPointSimple`).
    #[must_use]
    pub fn inv_evaluate_guess_point_simple(&self, proj_point: Point3) -> Vec<Point3> {
        vec![self.inverse(proj_point)]
    }

    /// The exact inverse of `proj_point`.
    fn inverse(&self, proj_point: Point3) -> Point3 {
        // locals
        let dr = proj_point.x;
        let dd = self.unbend_neutral_dist;
        let theta = proj_point.y / dd;

        // the inverse map from ProjSpace to ParamSpace
        let du = dr * det::cos(theta);
        let dv = dr * det::sin(theta);
        let dw = proj_point.z;
        Vec3::new(du, dv, dw)
    }

    /// Solves for the parameter point mapping to `proj_point`
    /// (`GlobalPointSolveSimple`). `solutions` is resized to one fresh solution;
    /// then, when `proj_point` (as a parameter point) is in `volume`'s compound
    /// parameter domain and in `param_domain` (within `SM_EFF_ZERO`), that solution
    /// is set to the exact inverse with value `0` and object `this` (the volume's
    /// handle). `volume` is the volume holding this unbend. Returns upstream's
    /// `rbFoundAnswer` (`true`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when either domain check fails; [`SolidError::Unported`] from the
    /// domain check.
    pub fn global_point_solve_simple<O: SolutionObject>(
        &self,
        volume: &Volume,
        proj_point: Point3,
        solutions: &mut SolutionArray<O>,
        param_domain: Option<&Extent3d>,
        this: O,
    ) -> Result<bool> {
        // init output
        solutions.set_size(1);

        // check - crProjPoint must be in a valid domain
        if !volume.is_point_in_param_domain(proj_point, true)? {
            return Err(SolidError::surface(
                OP_GLOBAL,
                SurfaceFailure::PointOutsideVolumeDomain {
                    point: [proj_point.x, proj_point.y, proj_point.z],
                },
            ));
        }

        // check - crProjPoint must be in OptParamDomain
        if param_domain.is_some_and(|d| !d.contains_point(proj_point, EFF_ZERO)) {
            return Err(SolidError::surface(
                OP_GLOBAL,
                SurfaceFailure::PointOutsideGivenDomain {
                    point: [proj_point.x, proj_point.y, proj_point.z],
                },
            ));
        }

        // inverted ParamPoint
        let p = self.inverse(proj_point);

        // set output
        if let Some(sol) = solutions.get_mut(0) {
            Self::fill_solution(sol, p, this);
        }
        Ok(true)
    }

    /// Solves for the parameter point mapping to `proj_point`; no guess is needed
    /// (`LocalPointSolveSimple`): [`UnbendVolume::global_point_solve_simple`], whose
    /// solution replaces `solution`. Returns upstream's `rbFoundAnswer`.
    ///
    /// # Errors
    ///
    /// Those of [`UnbendVolume::global_point_solve_simple`] (`solution` unchanged).
    pub fn local_point_solve_simple<O: SolutionObject>(
        &self,
        volume: &Volume,
        proj_point: Point3,
        solution: &mut Solution<O>,
        param_domain: Option<&Extent3d>,
        this: O,
    ) -> Result<bool> {
        let mut solutions = SolutionArray::new();

        // pass the call along - no need for the guess point
        let found =
            self.global_point_solve_simple(volume, proj_point, &mut solutions, param_domain, this)?;

        // set output
        if let Some(sol) = solutions.get(0) {
            *solution = *sol;
        }
        Ok(found)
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

    /// The unbend's parameter space is unbounded (`IsBoundedSimple`).
    #[must_use]
    pub const fn is_bounded_simple(&self) -> bool {
        false
    }

    /// Whether the parameter point is on the singular `w` axis or on the
    /// discontinuity half plane `v = 0, u < 0`, within `tolerance` (at least the
    /// singularity tolerance; that tolerance when `None`) (`IsOnBoundarySimple`).
    /// Returns the answer and the flags `[on_u, on_v, on_w]` (`on_w` is always
    /// `false`).
    #[must_use]
    pub fn is_on_boundary_simple(
        &self,
        param_point: Point3,
        tolerance: Option<f64>,
    ) -> (bool, [bool; 3]) {
        // locals
        let du = param_point.x;
        let dv = param_point.y;
        let tol = match tolerance {
            Some(t) => max2(t, self.singularity_tol),
            None => self.singularity_tol,
        };

        // set output
        let on_u = (du * du + dv * dv) <= (tol * tol); // on r=0 boundary also onWAxis
        let on_v = (du < tol) && is_zero_to_tol(dv, tol); // on theta=[-pi pi] boundaries
        (on_u || on_v, [on_u, on_v, false])
    }

    /// Whether the parameter point is in the domain (`IsPointInParamDomainSimple`):
    /// always. Upstream returns `!IsOnBoundarySimple(P, bB, bB, bB)` with one
    /// boolean for all three out-flags, so the final `rbOnW = FALSE` clears it and
    /// `IsOnBoundarySimple` returns `FALSE` whatever the point.
    #[must_use]
    pub const fn is_point_in_param_domain_simple(&self) -> bool {
        // !(rbOnU || rbOnV) read after the aliased rbOnW = FALSE
        true
    }

    /// Whether the parameter segment `start`-`end` stays off the discontinuity half
    /// plane and keeps more than the singularity tolerance from the `w` axis
    /// (`IsLineInParamDomainSimple`). A degenerate segment is tested as its start
    /// point.
    #[must_use]
    pub fn is_line_in_param_domain_simple(&self, start: Point3, end: Point3) -> bool {
        // return
        let mut rtn = true;

        // low work - degenerate line
        if start.distance_squared(end) <= EFF_ZERO_SQ {
            // pass the call along
            return self.is_point_in_param_domain_simple();
        }

        // locals (upstream compares y with the tolerance, not with zero)
        let tol = self.singularity_tol;
        let start_discontinuity = start.x <= tol && are_same(start.y, tol);
        let end_discontinuity = end.x <= tol && are_same(end.y, tol);

        // Does line cross the Y=0 plane
        if !start_discontinuity && !end_discontinuity && start.y * end.y < 0.0 {
            // check x value at y = 0 crossing
            let x = start.x + (end.x - start.x) * (-start.y) / (end.y - start.y);

            // line is still 'in' if the crossing happens in the x > 0 half plane
            rtn &= x >= tol - EFF_ZERO;
        }

        // lines intersecting the z axis are not in the domain
        if rtn {
            let z_pt = Vec3::new(0.0, 0.0, 0.0);
            let z_vec = Vec3::new(0.0, 0.0, 1.0);
            let line_vec = end - start;

            // find closest point between two lines - fails when lines are parallel
            // or coincident or vecs are degenerate
            match line_line_closest_point(z_pt, z_vec, start, line_vec) {
                Err(_) => {
                    // When start is close to the ZAxis the parallel or degenerate
                    // ParamLine crosses the singularity
                    if (start.x * start.x + start.y * start.y) <= tol * tol {
                        rtn = false;
                    }
                }
                Ok((z_param, line_param)) => {
                    // when the gap is smaller than the tolerance the ParamLine crosses
                    // the singularity
                    let min_gap = start + line_param * line_vec - z_param * z_vec;
                    if min_gap.length_squared() <= (tol - EFF_ZERO) * (tol - EFF_ZERO) {
                        rtn = false;
                    }
                }
            }
        }
        rtn
    }

    /// Reads an unbend volume from a database stream: the neutral distance and the
    /// singularity tolerance, then the volume base data
    /// ([`Volume::read_base_from_db`], status ignored as upstream).
    ///
    /// # Errors
    ///
    /// A failed binary read; the base read's undefined cases
    /// ([`SolidError::Unsupported`]) and [`SolidError::Unported`].
    pub fn read_from_db(db: &mut DatabaseReader, version: u64) -> Result<Volume> {
        // a new SmUnbendVolume() (neutral distance 0, tolerance SM_UNDEF_DOUBLE)
        let mut unbend = Self::new();
        if db.file_type() == FileType::Ascii {
            for slot in [&mut unbend.unbend_neutral_dist, &mut unbend.singularity_tol] {
                if let Some(stream) = db.in_stream_mut() {
                    if let Some(v) = stream.extract_double() {
                        *slot = v;
                    }
                }
                db.go_to_next_line();
            }
        } else {
            unbend.unbend_neutral_dist = db.read_double()?;
            unbend.singularity_tol = db.read_double()?;
        }
        let mut volume = Volume::new(VolumeKind::Unbend(unbend));
        // read base class data (status ignored)
        ignore_read(volume.read_base_from_db(db, version))?;
        Ok(volume)
    }

    /// The part of `WriteToDB` before the volume base data, the members
    /// [`UnbendVolume::read_from_db`] reads: `unbend_neutral_dist` and `singularity_tol` (ASCII: each value
    /// followed directly by its label, as upstream).
    pub fn write_to_db(&self, db: &mut DatabaseWriter) {
        if db.file_type() == FileType::Ascii {
            db.out_f64(self.unbend_neutral_dist);
            db.out_str("UnbendVolume Unbend NeutralDistance \n");
            db.out_f64(self.singularity_tol);
            db.out_str(
                "UnbendVolume SingularityTol: min legal distance from singularity at U = 0\n",
            );
        } else {
            db.write_double(self.unbend_neutral_dist);
            db.write_double(self.singularity_tol);
        }
    }
}

impl Volume {
    /// The in-space point on the unbend axis at `w = 0`: the orient origin
    /// (`GetUnbendOrigin`).
    #[must_use]
    pub fn unbend_origin(&self) -> Vec3 {
        self.orient_origin()
    }

    /// The in-space unbend axis, the parameter `w` direction: the orient z axis
    /// (`GetUnbendAxis`).
    #[must_use]
    pub fn unbend_axis(&self) -> Vec3 {
        self.orient_z_axis()
    }

    /// The in-space mid direction, the parameter `u` direction: the orient x axis
    /// (`GetUnbendMidDir`).
    #[must_use]
    pub fn unbend_mid_dir(&self) -> Vec3 {
        self.orient_x_axis()
    }

    /// The in-space binormal `axis × mid_dir`, the parameter `v` direction: the
    /// orient y axis (`GetUnbendBinormal`).
    #[must_use]
    pub fn unbend_binormal(&self) -> Vec3 {
        self.orient_y_axis()
    }
}
