// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry2::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry3::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry4::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry6::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry8::curve::curve::p2::*;
use crate::methods::*;

use crate::curve::composite_curve::CompositeCurve;
use crate::curve::conic::Conic;
use crate::curve::crv_in_volume::CrvInVolume;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p5::CurveMemo;
use crate::curve::ellipse::Ellipse;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::hyperbola::Hyperbola;
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
use crate::curve::offset_curve::OffsetCurve;
use crate::curve::parabola::Parabola;
use crate::curve::projected_curve::ProjectedCurve;
use crate::curve::tangent_field::TangentFieldCurve;
use crate::error::curve::{BaseCurveMethod, CurveFailure, FastDropBlock};
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, IdentitySlot};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_line_closest_point, point_project_to_plane, segment_point_angle_deg_to_perp,
};
use crate::geom::geom_utility::p2::{
    evaluate_curve_continuity, frenet_from_derivatives, ContinuityType, CurveEval,
};
use crate::geom::global_solver::{
    resolve_object_zone_tol_3d, Branch, GlobalSolve, GlobalSolver, ObjectZoneTol,
    PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ParameterDomains, Solution, SolutionObject, SolutionType};
use crate::geom::tol::{xsect_tol_3d, zone_tol_3d, SmallTopoType};
use crate::geom::tree::{AuxDataType, NodeData, Tree, TreeNode};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{acos, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{
    AnalyticCurve, BSplineCurve, BSplineCurveForm, CanonicalData, Ends, KnotType, NurbCircleParam,
    ProjectionType,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::gamma;
use crate::surface::surface::p2::{Surface, SurfaceEvaluate};
use crate::topology::database_io::DatabaseReader;

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part3: Sized {
    fn has_repeated_end_control_points(&self, k: &Kernel, tol: f64) -> Result<bool>;
    fn null_segments(&self, k: &Kernel) -> Result<Vec<f64>>;
    fn drop_point_fast(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        operation: SolverOperation,
        point: Point3,
        in_pointing: Option<Vec3>,
        tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<Vec<Solution<ObjectRef>>>;
    fn create_mirror_curve(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self>;
    fn create_by_split_curve(&mut self, k: &Kernel, split_param: f64) -> Result<Self>;
    fn surface_max_distance_between<S: SurfaceEvaluate>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        surface: &S,
        domain: &Extent2d,
        num_samples: usize,
        max_needed: Option<f64>,
    ) -> Result<SurfaceGap>;
    fn read_from_db(
        k: &Kernel,
        curve_type: i64,
        db: &mut DatabaseReader,
        dim: u64,
        version: u64,
    ) -> Result<Self>;
}

impl CurveInGeometry9Part3 for Curve {
    /// `HasRepeatedEndControlPoints` (base default `FALSE`).
    ///
    /// # Errors
    ///
    /// Those of [`BSplineCurve::has_repeated_end_control_points`].
    fn has_repeated_end_control_points(&self, k: &Kernel, tol: f64) -> Result<bool> {
        match &self.kind {
            CurveKind::BSpline(c) => c.has_repeated_end_control_points(k, tol),
            CurveKind::Hyperbola(c) => c.base().has_repeated_end_control_points(k, tol),
            CurveKind::Ellipse(c) => c.base().has_repeated_end_control_points(k, tol),
            CurveKind::Parabola(c) => c.base().has_repeated_end_control_points(k, tol),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Composite(_) => Ok(false),
            CurveKind::Line(c) => c.base_with_nurb()?.has_repeated_end_control_points(k, tol),
        }
    }

    /// The parameter pairs bounding the knot spans whose first derivative is zero at
    /// both ends (`GetNullSegments`): `[p0, p1, p2, p3]` means `[p0, p1]` and
    /// `[p2, p3]` map to a point. Empty for curves that are not an `SmBSplineCurve`
    /// (the `SmCurve` default); the B-spline kinds run `SmBSplineCurve`'s version, whose
    /// `GetKnots` and `Evaluate` calls dispatch on the kind.
    ///
    /// # Errors
    ///
    /// Those of [`Curve::knots`] and [`Curve::evaluate`].
    fn null_segments(&self, k: &Kernel) -> Result<Vec<f64>> {
        let mut segments = Vec::new();
        if !matches!(
            self.kind,
            CurveKind::BSpline(_)
                | CurveKind::Hyperbola(_)
                | CurveKind::Line(_)
                | CurveKind::Ellipse(_)
                | CurveKind::Parabola(_)
        ) {
            return Ok(segments);
        }
        let (knots, _) = self.knots(k, None)?;
        for pair in knots.windows(2) {
            let &[t0, t1] = pair else { continue };
            let pv = self.evaluate(k, t0, 1, true, true)?;
            if at(&pv, 1).length_squared() > EFF_ZERO_SQ {
                continue;
            }

            let pv = self.evaluate(k, t1, 1, false, true)?;

            // save NULL length intervals
            if at(&pv, 1).length_squared() < EFF_ZERO_SQ {
                segments.push(t0);
                segments.push(t1);
            }
        }
        Ok(segments)
    }

    /// `DropPointFast` (base: `SM_ERR`; a line drops the point onto itself; the
    /// solution's object is `NULL` here, the curve has no object reference).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for kinds without the fast drop and for unsupported operations.
    fn drop_point_fast(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        operation: SolverOperation,
        point: Point3,
        in_pointing: Option<Vec3>,
        tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<Vec<Solution<ObjectRef>>> {
        match &self.kind {
            CurveKind::Line(c) => {
                c.drop_point_fast(interval, operation, point, tol, target_distance, None)
            }
            CurveKind::Ellipse(c) => c.drop_point_fast(
                k,
                interval,
                operation,
                point,
                in_pointing,
                tol,
                target_distance,
                requested,
                None,
            ),
            _ => Err(SolidError::curve(
                OP_BASE,
                CurveFailure::FastDropUnavailable {
                    reason: FastDropBlock::CurveKind,
                },
            )),
        }
    }

    /// `CreateMirrorCurve` (base: `SM_ERR`): a copy mirrored about the XY plane of
    /// `mirror_plane`.
    ///
    /// A line gives a line ([`Line::create_mirror_curve`], not upstream, #15862), an
    /// ellipse or circle an ellipse or circle ([`Ellipse::create_mirror_curve`], not
    /// upstream, WR-21139). The other `SmBSplineCurve`-derived kinds (parabola,
    /// hyperbola) inherit the B-spline override: the result is a plain B-spline curve
    /// over the NURB the kind makes first (on a copy here). A curve on a surface and a
    /// curve in a volume mirror what they wrap.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for kinds without the override (Hermite, projected, iso, offset,
    /// conic and composite curves); those of the NURB construction and of the override.
    fn create_mirror_curve(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self> {
        match &self.kind {
            CurveKind::BSpline(c) => c.create_mirror_curve(mirror_plane),
            // (not upstream, #15862: a line stays a line, see `Line::create_mirror_curve`)
            CurveKind::Line(c) => return c.create_mirror_curve(mirror_plane).map(Self::from),
            // (not upstream, WR-21139: an ellipse stays an ellipse, see
            // `Ellipse::create_mirror_curve`)
            CurveKind::Ellipse(c) => return c.create_mirror_curve(k, mirror_plane).map(Self::from),
            CurveKind::Parabola(c) => {
                if c.base().gw_nurb().is_some() {
                    c.base().create_mirror_curve(mirror_plane)
                } else {
                    let mut n = c.copy();
                    n.make_nurb(None)?;
                    n.base().create_mirror_curve(mirror_plane)
                }
            }
            CurveKind::Hyperbola(c) => {
                if c.base().gw_nurb().is_some() {
                    c.base().create_mirror_curve(mirror_plane)
                } else {
                    let mut n = c.copy();
                    n.make_nurb(None)?;
                    n.base().create_mirror_curve(mirror_plane)
                }
            }
            CurveKind::CrvInVolume(c) => {
                return c.create_mirror_curve(mirror_plane).map(Self::from)
            }
            CurveKind::CrvOnSurf(c) => {
                return c.create_mirror_curve(k, mirror_plane).map(Self::from);
            }
            // `SmTangentField` inherits `SmCrvOnSurf::CreateMirrorCurve`, which builds a plain
            // `SmCrvOnSurf` on the mirrored surface.
            CurveKind::TangentField(c) => {
                return c
                    .base()
                    .create_mirror_curve(k, mirror_plane)
                    .map(Self::from);
            }
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::Composite(_) => return Err(base_err(BaseCurveMethod::CreateMirrorCurve)),
        }
        .map(Self::from)
    }

    /// `CreateBySplitCurve`: trims this curve to `[min, split]` and returns a copy
    /// trimmed to `[split, max]`. The trims' statuses are ignored, as upstream.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a split parameter outside the natural interval or within
    /// `100 * EFF_ZERO * (1 + |end|)` of an end, or a kind without `Copy`;
    /// [`SolidError::Unported`] from a trim.
    fn create_by_split_curve(&mut self, k: &Kernel, split_param: f64) -> Result<Self> {
        // make sure splitParam is within the parameter range
        let mut ivl = self.natural_interval();
        if !ivl.contains_value(split_param, 0.0) {
            return Err(SolidError::curve(
                OP_SPLIT,
                CurveFailure::SplitOutsideInterval {
                    split: split_param,
                    start: ivl.min(),
                    end: ivl.max(),
                },
            ));
        }

        // limit a valid splitParam so that it can't be on the end or very close to the end
        let min = ivl.min();
        let max = ivl.max();
        let tol_min = EFF_ZERO * 100.0 * (1.0 + min.abs());
        let tol_max = EFF_ZERO * 100.0 * (1.0 + max.abs());
        if split_param < min + tol_min {
            return Err(SolidError::curve(
                OP_SPLIT,
                CurveFailure::SplitAtEnd {
                    split: split_param,
                    end: min,
                },
            ));
        }
        if split_param > max - tol_max {
            return Err(SolidError::curve(
                OP_SPLIT,
                CurveFailure::SplitAtEnd {
                    split: split_param,
                    end: max,
                },
            ));
        }

        let mut copy = self.copy(k)?;

        let mut ivl2 = ivl;
        ivl2.set_min_max(split_param, ivl2.max())?;
        ivl.set_min_max(ivl.min(), split_param)?;
        // (statuses ignored upstream; passed on as the fork, tangency-labs/smlib 8311f8e)
        self.trim(k, &mut ivl, TrimMode::Notify)?;
        copy.trim(k, &mut ivl2, TrimMode::Notify)?;
        Ok(copy)
    }

    /// `SurfaceMaxDistanceBetween`: the largest gap between this curve over
    /// `interval` and `surface` over `domain`, sampled at `num_samples` parameters
    /// (`0`: a dense sample refined by a local solve), stopping early once a gap
    /// exceeds `max_needed`.
    ///
    /// # Errors
    ///
    /// Those of the surface queries; [`SolidError::Unported`] from
    /// `SmSurface::DropPoint` and `LocalCurveSolve`.
    fn surface_max_distance_between<S: SurfaceEvaluate>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        surface: &S,
        domain: &Extent2d,
        num_samples: usize,
        max_needed: Option<f64>,
    ) -> Result<SurfaceGap> {
        let mut num_samples = num_samples;

        // special case line/plane check
        let mut do_precise = false;
        let is_plane = surface_is_plane(surface)?;
        if is_plane && self.degree()? == 1 && self.number_natural_knots(k)? == 4 {
            do_precise = false;
            num_samples = 2;
        } else if num_samples == 0 {
            // Do a very large sample and adjust it upward to compensate for
            // cases where there are a large number of knots.
            do_precise = true;
            let num_knots1 = self.number_natural_knots(k)?;
            let num_knots2 = surface_knot_count(k, surface, false)?;
            let num_knots3 = surface_knot_count(k, surface, true)?;
            num_samples = 22 + num_knots1 + num_knots2 + num_knots3;
        }

        let mut max_dist = 0.0;
        let mut guess_uv: Option<Point2> = None;

        // Init Max parameters to something.
        let mut max_param = interval.mid();
        let mut max_uv = domain.mid();

        // Sample this curve uniformly in parameter space.
        for ii in 0..num_samples {
            let per = ii as f64 / (num_samples as f64 - 1.0);
            let mut param = interval.evaluate(per);

            // (status ignored upstream; passed on as the fork, tangency-labs/smlib 8311f8e)
            let crv_pt = self.evaluate_point(k, param)?;
            let mut drop = surface_drop_point(k, surface, crv_pt, domain, guess_uv)?;

            // If drop failed for first or last point, try moving a small distance from the end.
            if drop.is_none() && ii == 0 {
                param = interval.evaluate(0.001);
                let crv_pt = self.evaluate_point(k, param)?;
                drop = surface_drop_point(k, surface, crv_pt, domain, guess_uv)?;
            }
            if drop.is_none() && ii + 1 == num_samples {
                param = interval.evaluate(0.999);
                let crv_pt = self.evaluate_point(k, param)?;
                drop = surface_drop_point(k, surface, crv_pt, domain, guess_uv)?;
            }

            if let Some((uv, dist)) = drop {
                if dist > max_dist {
                    max_dist = dist;
                    max_param = param;
                    max_uv = uv;
                }

                // When given a MaxDistance limit - and the limit is exceeded
                if max_needed.is_some_and(|m| max_dist > m) {
                    return Ok(SurfaceGap {
                        max_distance: max_dist,
                        curve_param: max_param,
                        surface_param: max_uv,
                    });
                }

                // Set surface guess for next iteration.
                guess_uv = Some(uv);
            }
        }

        // Done sampling the curve. If we're doing precise calculation, call a solver
        // with our best guesses, unless the curve appears to be coincident with the surface.
        let crv_pt = self.evaluate_point(k, max_param)?;
        let scaled_zero = EFF_ZERO * (1.0 + crv_pt.max_dimension());
        if do_precise && max_dist > scaled_zero {
            // Find the gap maximum near the largest sampled gap point.
            if let Some((param, uv)) =
                surface.local_curve_maximize(k, self, domain, interval, max_uv, max_param)?
            {
                let crv_pt = self.evaluate_point(k, param)?;
                let srf_pt = surface.evaluate_point(k, uv)?;
                let dist = crv_pt.distance(srf_pt);

                // save largest gap seen
                if dist > max_dist {
                    max_dist = dist;
                    max_param = param;
                    max_uv = uv;
                }
            }
        }

        Ok(SurfaceGap {
            max_distance: max_dist,
            curve_param: max_param,
            surface_param: max_uv,
        })
    }

    /// Reads a curve of type `curve_type` (image dimension `dim`, database version
    /// `version`) from `db` (`ReadFromDB`, which dispatches on the type).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a type that is not a curve; [`SolidError::Unported`] for the curve
    /// types not ported yet; those of the kind's reader.
    fn read_from_db(
        k: &Kernel,
        curve_type: i64,
        db: &mut DatabaseReader,
        dim: u64,
        version: u64,
    ) -> Result<Self> {
        // Bound nesting (a projected/offset/... curve reads its base curve through
        // here): upstream recurses without limit on crafted input.
        db.enter_nested(OP_READ)?;
        // pass the call along to the appropriate derived type
        let result = match curve_type {
            BSPLINE_CURVE_TYPE => BSplineCurve::read_from_db(db, dim, version).map(Self::from),
            ELLIPSE_TYPE => Ellipse::read_from_db(k, db, dim, version, false).map(Self::from),
            CIRCLE_TYPE => Ellipse::read_from_db(k, db, dim, version, true).map(Self::from),
            HYPERBOLA_TYPE => Hyperbola::read_from_db(db, dim, version).map(Self::from),
            LINE_TYPE => Line::read_from_db(db, dim, version).map(Self::from),
            PARABOLA_TYPE => Parabola::read_from_db(db, dim, version).map(Self::from),
            COMPOSITE_CURVE_TYPE => {
                CompositeCurve::read_from_db(k, db, dim, version).map(Self::from)
            }
            CONIC_TYPE => Conic::read_from_db(db).map(Self::from),
            CRV_ON_SURF_TYPE => CrvOnSurf::read_from_db(k, db, version).map(Self::from),
            CRV_IN_VOLUME_TYPE => CrvInVolume::read_from_db(k, db, version).map(Self::from),
            TANGENT_FIELD_TYPE => {
                TangentFieldCurve::read_from_db(k, db, dim, version).map(Self::from)
            }
            HERMITE_CURVE_TYPE => HermiteCurve::read_from_db(db).map(Self::from),
            ISO_CURVE_TYPE => IsoCurve::read_from_db(k, db, version).map(Self::from),
            OFFSET_CURVE_TYPE => OffsetCurve::read_from_db(k, db, version).map(Self::from),
            PROJECTED_CURVE_TYPE => ProjectedCurve::read_from_db(k, db, version).map(Self::from),
            _ => Err(SolidError::curve(
                OP_READ,
                CurveFailure::UnknownCurveType { curve_type },
            )),
        };
        db.leave_nested();
        result
    }
}

/// `SM_CAST_NONNULL_PTR(SmPlane, &crSurface) != NULL`.
fn surface_is_plane<S: SurfaceEvaluate>(surface: &S) -> Result<bool> {
    surface.is_kind_of(crate::surface::surface::p2::PLANE_TYPE)
}

/// The number of unique `v` (or `u`) knots of `surface` (`SmSurface::GetKnots`).
fn surface_knot_count<S: SurfaceEvaluate>(k: &Kernel, surface: &S, v: bool) -> Result<usize> {
    let param = if v {
        SurfParamType::V
    } else {
        SurfParamType::U
    };
    Ok(surface.knots_with_nurb(k, param, None)?.0.len())
}

/// `SmSurface::DropPoint`: the surface parameters and distance of the drop, `None`
/// when it failed.
fn surface_drop_point<S: SurfaceEvaluate>(
    k: &Kernel,
    surface: &S,
    point: Point3,
    domain: &Extent2d,
    guess: Option<Point2>,
) -> Result<Option<(Point2, f64)>> {
    surface.drop_point_minimize(k, point, domain, guess)
}
