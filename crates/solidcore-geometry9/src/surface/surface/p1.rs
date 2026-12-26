// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p1::*;
use crate::methods::*;

use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::a_object::{CacheId, ObjectCacheType};
use crate::geom::assert_array::labels::FACE_TYPE;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{directional_derivs, vec_lin_comb_two_vectors};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{Branch, GlobalSolver, SolverOperation};
use crate::geom::local_solve1d::{EvalFunction, FunctionValue};
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{
    is_zero_to_tol, scaled_zero2, tol3d, zone_tol_3d as kernel_zone_tol_3d, ScaledZero,
    SmallTopoType, ANG_TOL_RAD,
};
use crate::geom::tree::{AuxDataType, NodeClass, NodeData, Tree, TreeNode, TreeOwner};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_silhouette::SurfaceSilhouette;
use crate::intersect::surface_tracer::SurfaceTrace;
use crate::kernel::Kernel;
use std::borrow::Cow;

#[cfg(feature = "test-support")]
use crate::math::EFF_ZERO_DEG;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::certificate::{axis_foot, meridian_collapse, on_circle, Collapse, OnCircle};
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::plane::Plane;
use crate::surface::surface_cache::face_context::FaceQueries;
use crate::surface::surface_cache::p1::{
    SolveModes, SurfaceCache, SurfaceCacheOptions, SurfaceCacheState,
};
use crate::surface::trim_srf_cache::{CacheFace, TrimSrfCache};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};
use crate::topology::geometry_write::write_surface_at;

use super::p2::{
    check_geometry_nesting, cs_are_perpen_disjoint, evaluate_geometric, intersect_curve_and_split,
    original_surface, DropCurveFail, IsoCurveLengthIntegrand, LsiGlobalSolver, NestedGeometry,
    SurfaceEval, SurfaceEvaluate, STEP_SURFACE_TYPE, SURF_OF_EXTRUSION_TYPE,
    SURF_OF_REVOLUTION_TYPE,
};
use super::p7::{SpGlobalSolver, SsGlobalSolver};
use super::{Surface, SurfaceContinuities, SurfaceKind};

/// Methods of [`StepSurface`] that need more than its own crate has.
pub trait StepSurfaceInGeometry9: Sized {
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
    fn read_body(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl StepSurfaceInGeometry9 for StepSurface {
    /// Reads a STEP surface written by `WriteToDB` (`ReadFromDB`): the base surface's
    /// type header and record; the new surface owns its base surface.
    ///
    /// # Errors
    ///
    /// Those of the reader and of [`Surface::read_from_db`]; `InvalidInput` for an
    /// unreadable type header (undefined upstream) or nesting too deep.
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        db.enter_nested(OP_STEP)?;
        let result = Self::read_body(k, db, version);
        db.leave_nested();
        result
    }

    /// The body of [`StepSurface::read_from_db`].
    fn read_body(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        // base surface
        if db.file_type() == FileType::Ascii {
            db.go_to_next_line();
        }
        let base_type = db
            .read_type(false)?
            .type_code
            .ok_or_else(|| SolidError::invalid_input(OP_STEP, "base surface type not read"))?;
        let base = Surface::read_from_db(k, base_type, db, version)?;

        // load object
        Self::new(base, true)
    }
}

/// `SmTol::GetScaledZero(const SmSurface&)`: scaled to the surface's midpoint and
/// its [`Surface::approximate_size`].
///
/// # Errors
///
/// [`SolidError::Unported`] from the size or the evaluation (their other failures are
/// ignored: zero size, zero point).
pub fn scaled_zero_of_surface(k: &Kernel, surface: &Surface) -> Result<f64> {
    let size = ignored_surface_result(surface.approximate_size(k, None))?.unwrap_or(Vec2::ZERO);
    let pnt = ignored_surface_result(surface.evaluate_point(
        k,
        surface.natural_uv_domain_with_nurb(k)?.evaluate(0.5, 0.5),
    ))?
    .unwrap_or(Point3::ZERO);
    Ok(scaled_zero2(&pnt, &size))
}

// ---- the SmSurface members of this unit ---------------------------------------------------

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part5: Sized {
    fn evaluate_into(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
        d: &mut [Vec3],
    ) -> Result<()>;
    fn evaluate_step_into(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
        d: &mut [Vec3],
    ) -> Result<()>;
    fn evaluate_into_at(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        flags: EvaluateFlags,
        d: &mut [Vec3],
        depth: usize,
    ) -> Result<()>;
    fn evaluate_step_into_at(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        flags: EvaluateFlags,
        d: &mut [Vec3],
        depth: usize,
    ) -> Result<()>;
    fn evaluate_simple_first_into(
        &self,
        k: &Kernel,
        uv: Point2,
        flags: EvaluateFlags,
        d: &mut [[Vec3; 2]; 2],
    ) -> Result<()>;
    fn convert_domain_from_step_to_nurbs(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
    ) -> Result<Extent2d>;
    fn convert_domain_from_nurbs_to_step(
        &self,
        k: &Kernel,
        nurb_domain: &Extent2d,
    ) -> Result<Extent2d>;
    fn certified_bounding_box(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
    ) -> Result<Option<Extent3d>>;
    fn certified_hull(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
    ) -> Result<Option<(Vec<Vec<Vec3>>, f64)>>;
    fn revolution_offset_collapses(
        &self,
        k: &Kernel,
        s: &crate::surface::surf_of_revolution::SurfOfRevolution,
        signed_offset_distance: f64,
        tol: f64,
    ) -> Result<bool>;
    fn create_silhouette_curves(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        eye_point_or_view_vector: Point3,
        perspective: bool,
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<(Vec<Curve>, Vec<Curve>)>;
    fn create_silhouette_curves_with_cache<O: SolutionObject>(
        &self,
        k: &Kernel,
        cache: &mut SurfaceCache<O>,
        uv_domain: &Extent2d,
        eye_point_or_view_vector: Point3,
        perspective: bool,
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<(Vec<Curve>, Vec<Curve>)>;
    fn is_degenerate_point(
        &self,
        k: &Kernel,
        tol_3d: f64,
        uv_domain: Option<&Extent2d>,
    ) -> Result<bool>;
    fn is_degenerate_curve(
        &self,
        k: &Kernel,
        angle_tol_deg: f64,
        uv_domain: Option<&Extent2d>,
        opt_3d_tol: f64,
    ) -> Result<bool>;
    fn is_flat_corner(&self, k: &Kernel, uv: Point2, angle_tol_deg: f64) -> Result<bool>;
}

impl SurfaceInGeometry9Part5 for Surface {
    /// [`Surface::evaluate`] into the caller's array `d` (flat, entry
    /// `i * (highest_v_deriv + 1) + j` the derivative of order `i` in u and `j` in v):
    /// the entries upstream's evaluation does not write keep the caller's values, as
    /// upstream's `aDerivatives` does. A curve bounded surface passes the call to its
    /// basis surface and a STEP surface to its base's `EvaluateSTEP`
    /// ([`Surface::evaluate_step_into`]); the other kinds write every entry, except
    /// the lower half when `flags.only_upper_half` is set.
    ///
    /// # Errors
    ///
    /// Those of the evaluation; `InvalidInput` when `d` is too short, for a STEP
    /// surface without base surface, or a chain deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING).
    fn evaluate_into(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
        d: &mut [Vec3],
    ) -> Result<()> {
        self.evaluate_into_at(k, uv, highest_u_deriv, highest_v_deriv, flags, d, 0)
    }

    /// [`Surface::evaluate_step`] into the caller's array `d`, as
    /// [`Surface::evaluate_into`].
    ///
    /// # Errors
    ///
    /// As [`Surface::evaluate_into`].
    fn evaluate_step_into(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
        d: &mut [Vec3],
    ) -> Result<()> {
        self.evaluate_step_into_at(k, uv, highest_u_deriv, highest_v_deriv, flags, d, 0)
    }

    /// [`Surface::evaluate_into`] at chain depth `depth`.
    fn evaluate_into_at(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        flags: EvaluateFlags,
        d: &mut [Vec3],
        depth: usize,
    ) -> Result<()> {
        const OP: &str = "surface::surface::p1::evaluate_into";
        match self.kind() {
            // pass the call along
            SurfaceKind::CurveBounded(s) => {
                s.basis()
                    .evaluate_into_at(k, uv, hu, hv, flags, d, nesting_depth(depth, OP)?)
            }
            SurfaceKind::Step(s) => {
                let base = s
                    .surface()
                    .ok_or_else(|| SolidError::invalid_input(OP, "STEP surface without base"))?;
                base.evaluate_step_into_at(k, uv, hu, hv, flags, d, nesting_depth(depth, OP)?)
            }
            _ => {
                let m = self.evaluate(k, uv, hu, hv, flags)?;
                copy_written(&m, hu, hv, flags.only_upper_half, d, OP)
            }
        }
    }

    /// [`Surface::evaluate_step_into`] at chain depth `depth`.
    fn evaluate_step_into_at(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        flags: EvaluateFlags,
        d: &mut [Vec3],
        depth: usize,
    ) -> Result<()> {
        const OP: &str = "surface::surface::p1::evaluate_step_into";
        self.check_evaluation_copy_depth(0)?;
        match self.kind_with_nurb(k)? {
            SurfaceKind::CurveBounded(s) => {
                s.basis()
                    .evaluate_step_into_at(k, uv, hu, hv, flags, d, nesting_depth(depth, OP)?)
            }
            // the overrides (the side and half flags are not used)
            SurfaceKind::Cone(s) => s.evaluate_step_into(uv, hu, hv, d),
            SurfaceKind::Sphere(s) => s.evaluate_step_into(uv, hu, hv, d),
            SurfaceKind::Torus(s) => s.evaluate_step_into(uv, hu, hv, d),
            SurfaceKind::SurfOfRevolution(s) => s.evaluate_step_at_into(k, uv, hu, hv, d),
            SurfaceKind::SurfOfExtrusion(s) => s.evaluate_step_into(k, uv, hu, hv, d),
            // pass the call along (the base default, `Evaluate`)
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => self.evaluate_into_at(
                k,
                uv,
                hu,
                hv,
                EvaluateFlags {
                    non_zero_tangents: true,
                    ..flags
                },
                d,
                nesting_depth(depth, OP)?,
            ),
        }
    }

    /// [`Surface::evaluate_simple`] with first derivatives (`1, 1`) into the caller's
    /// 2x2 block `d`: the entries the evaluation has are written, the others keep
    /// their values. The B-spline based kinds evaluate without a heap allocation per
    /// call
    /// ([`crate::nurbs::b_spline_surface::BSplineSurface::evaluate_simple_first_into`]).
    ///
    /// # Errors
    ///
    /// As [`Surface::evaluate_simple`].
    fn evaluate_simple_first_into(
        &self,
        k: &Kernel,
        uv: Point2,
        flags: EvaluateFlags,
        d: &mut [[Vec3; 2]; 2],
    ) -> Result<()> {
        let base = match self.kind() {
            SurfaceKind::BSpline(s) => Some(s),
            SurfaceKind::BallPatch(s) => Some(s.net()),
            // inherited from SmBSplineSurface, which reads m_pNurb: upstream's analytic
            // surfaces always hold one (the port makes it on demand, kind_with_nurb)
            SurfaceKind::Cone(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_) => Some(self.analytic_base_with_nurb(k)?),
            // (a procedural blend: its own EvaluateSimple, the definition's or, in a
            // net scope, the net's)
            SurfaceKind::Plane(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_)
            | SurfaceKind::Step(_) => None,
        };
        if let Some(b) = base {
            self.check_evaluation_copy_depth(0)?;
            return b.evaluate_simple_first_into(
                uv,
                flags.u_side == Side::Left,
                flags.v_side == Side::Left,
                flags.only_upper_half,
                d,
            );
        }
        let r = self.evaluate_simple(k, uv, 1, 1, flags)?;
        for (row, src) in d.iter_mut().zip(&r) {
            for (slot, v) in row.iter_mut().zip(src) {
                *slot = *v;
            }
        }
        Ok(())
    }

    /// The NURBS domain of the STEP domain `anal_domain`
    /// (`ConvertDomainFromSTEPToNURBS`): the converted corners, ordered in both
    /// coordinates.
    ///
    /// # Errors
    ///
    /// Those of `SetMinMax`.
    fn convert_domain_from_step_to_nurbs(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
    ) -> Result<Extent2d> {
        let min_nurb_uv = self.convert_uv_from_step_to_nurbs(k, anal_domain.min())?;
        let max_nurb_uv = self.convert_uv_from_step_to_nurbs(k, anal_domain.max())?;

        // InsideOut reverses the generator direction. With SwapUV that direction is U,
        // not V, so order the converted endpoints in both coordinates.
        let mut d = Extent2d::new();
        d.set_min_max_coords(
            min_nurb_uv.x.min(max_nurb_uv.x),
            min_nurb_uv.y.min(max_nurb_uv.y),
            min_nurb_uv.x.max(max_nurb_uv.x),
            min_nurb_uv.y.max(max_nurb_uv.y),
        )?;
        Ok(d)
    }

    /// The STEP domain of the NURBS domain `nurb_domain`
    /// (`ConvertDomainFromNURBSToSTEP`): the converted corners, ordered in `v`.
    ///
    /// # Errors
    ///
    /// Those of the conversions; `SetMinMax`'s `InvalidInput` (`SM_ERR_INVALID_INPUT`:
    /// a reversed `u` interval); upstream then also sets the output to `nurb_domain`.
    fn convert_domain_from_nurbs_to_step(
        &self,
        k: &Kernel,
        nurb_domain: &Extent2d,
    ) -> Result<Extent2d> {
        convert_domain_from_nurbs_to_step_with(nurb_domain, |uv| {
            self.convert_uv_from_nurbs_to_step(k, uv)
        })
    }

    /// A box that provably holds every point of the surface over `uv_domain`, or `None`
    /// when none is known (not upstream; for clearance proofs, which split a domain until
    /// its boxes are clear: the normal box of [`Surface::calculate_bounding_box`] is the
    /// whole control net's, whatever the domain). It is the box of the control points of
    /// the piece over `uv_domain` ([`BSplineSurface::piece_box`]) of the net the surface is
    /// evaluated on: a B-spline's own, or the NURB of a cone, sphere, torus, surface of
    /// revolution or surface of extrusion, made when missing. Every other kind has none
    /// here: a plane is bounded by the corners of a cell, and the rest are not their
    /// control net (an offset, a blend's approximation) or have only a base surface's.
    ///
    /// # Errors
    ///
    /// Those of making a missing NURB.
    fn certified_bounding_box(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
    ) -> Result<Option<Extent3d>> {
        Ok(self
            .certified_net(k)?
            .and_then(|net| net.piece_box(uv_domain))
            .filter(Extent3d::is_defined))
    }

    /// The points, row by row (one row per u index, along v), whose convex hull provably
    /// holds every point of the surface over `uv_domain`, and the error bound of each of their coordinates, or `None` when none are
    /// known: the control points of the piece of the net that
    /// [`Surface::certified_bounding_box`] boxes ([`BSplineSurface::piece_points`]). Unlike
    /// that box, the hull turns with the surface. Not upstream.
    ///
    /// # Errors
    ///
    /// Those of making a missing NURB.
    fn certified_hull(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
    ) -> Result<Option<(Vec<Vec<Vec3>>, f64)>> {
        Ok(self
            .certified_net(k)?
            .and_then(|net| net.piece_points(uv_domain)))
    }

    /// Not upstream (the fork's `SmSurfOfRevolution::OffsetCollapses`, WR-567): whether
    /// the offset by `signed_offset_distance` shrinks this surface of revolution `s`
    /// onto its spine or past it. Its generatrix is one circular arc of radius `r`
    /// (`IsArc(9, tol)` nominates the circle, `r > tol`; a fillet's round along a
    /// circular edge), proved over the whole generatrix ([`generatrix_on_circle`]), and
    /// the offset passes every point's centre of curvature: its radius of curvature less
    /// `d sign(N . k)` is below `tol` all along ([`meridian_collapse`], which decides it on
    /// the profile and also proves the profile keeps off the axis and bends to one side).
    /// `k` is the profile's curvature vector (`profile_curvature`, from the
    /// generatrix-direction iso-curve) and `N` the surface normal, both at the middle of
    /// the natural UV domain, or a quarter or three quarters along the generatrix where the
    /// middle is within `tol` of the axis: only the side is read there. A zero offset (the
    /// surface itself, checked first), a failed arc test or evaluation, a generatrix point
    /// proved off the circle, or a pole at the middle, is `false`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the arc test or the evaluations; those of the
    /// natural UV domain; `Unsupported` for a generatrix that is neither proved on the
    /// circle its samples nominate nor off it (it comes to the tolerance's edge, or has no
    /// exact NURB form to bound, its NURB not made yet, or more pieces than
    /// [`on_circle`]'s bound), whose curvature where the side is read is not within half of
    /// the circle's (NaN or zero included), or whose collapse [`meridian_collapse`] does not
    /// prove either way (a generatrix crossing the axis, an inflection or a straight
    /// profile, or a radius of curvature on both sides of the offset): the offset is
    /// refused, not dropped;
    /// [`SolidError::Cancelled`] from the certificates.
    fn revolution_offset_collapses(
        &self,
        k: &Kernel,
        s: &crate::surface::surf_of_revolution::SurfOfRevolution,
        signed_offset_distance: f64,
        tol: f64,
    ) -> Result<bool> {
        // A zero offset is the surface itself: no point moves, so none passes its centre of
        // curvature, whatever the generatrix (first, so it is never refused)
        if signed_offset_distance == 0.0 {
            return Ok(false);
        }
        // a failure upstream answers FALSE (except an unported call here)
        let Some(gen) = s.gen_curve() else {
            return Ok(false);
        };
        let Some(Some((frame, radius, _, _))) = ignored_surface_result(gen.is_arc(k, 9, tol))?
        else {
            return Ok(false);
        };
        if radius <= tol {
            return Ok(false);
        }
        // the samples only nominate the circle: the whole generatrix is proved on it, a
        // point off it is a witness that it is no arc, and neither is a refusal (no face
        // is dropped on a sampled arc, solidcraft#17790's review)
        match generatrix_on_circle(k, gen, &frame, radius, tol)? {
            OnCircle::Within => {}
            OnCircle::Outside(_) => return Ok(false),
            OnCircle::Unproved => {
                return Err(SolidError::Unsupported {
                    operation: OP_REV_COLLAPSE,
                    reason: "the generatrix is neither proved on its circle nor off it",
                })
            }
        }

        // the profile's curvature, from the generatrix direction's iso-curve at the middle
        // of the domain; where the middle is within `tol` of the axis (a horn torus's touch:
        // no side to read there), at a quarter or three quarters along the generatrix. The
        // certificate below proves the side the same everywhere, so any point off the axis
        // reads it. At the middle a failed evaluation or a pole is `false` (as before);
        // at the other two points it reads nothing, and with nothing read the side is
        // refused below.
        let domain = self.natural_uv_domain_with_nurb(k)?;
        let mid = domain.mid();
        let along_generatrix = |f: f64| {
            if s.swap_uv() {
                let i = domain.u_interval();
                Point2::new(i.min() + (i.max() - i.min()) * f, mid.y)
            } else {
                let i = domain.v_interval();
                Point2::new(mid.x, i.min() + (i.max() - i.min()) * f)
            }
        };
        let axis = s.position();
        let nan = Vec3::new(f64::NAN, f64::NAN, f64::NAN);
        let finite = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
        let (mut normal, mut curvature) = (nan, nan);
        for (i, uv) in [mid, along_generatrix(0.25), along_generatrix(0.75)]
            .into_iter()
            .enumerate()
        {
            let first = i == 0;
            let Some([point, du, dv, _, duu, dvv]) =
                ignored_surface_result(self.evaluate_2nd_derivatives(k, uv, true, true))?
            else {
                if first {
                    return Ok(false);
                }
                continue;
            };
            let (d1, d2) = if s.swap_uv() { (du, duu) } else { (dv, dvv) };
            if d1.length_squared() < EFF_ZERO_SQ {
                // at a pole: no generatrix tangent to measure
                if first {
                    return Ok(false);
                }
                continue;
            }
            let kappa = profile_curvature(axis.origin(), axis.z_axis(), point, d1, d2, tol);
            if !finite(kappa) {
                // within `tol` of the axis: no side to read here
                continue;
            }
            let Some(n) =
                ignored_surface_result(self.evaluate_normal(k, uv, side(true), side(true)))?
            else {
                if first {
                    return Ok(false);
                }
                continue;
            };
            (normal, curvature) = (n, kappa);
            break;
        }

        // N . k r is +1 where the normal points at the profile's centre of curvature, -1
        // away from it: only its sign is taken from this one point, which side of the
        // profile the offset moves to. The certificate below proves the profile bends to one
        // side all along and keeps off the axis (the normal is a fixed sign times the
        // profile's normal there, and flips where the generatrix crosses the axis), so that
        // side holds at every point. The amount is decided there, over the whole generatrix.
        let towards_centre = normal.dot(curvature) * radius;
        let sign = if towards_centre < 0.0 { -1.0 } else { 1.0 };
        // The side is taken only where the generatrix bends clearly as its circle does:
        // within half of `±1`. Any band below 1 fixes the sign; half keeps the local radius
        // within [2r/3, 2r] of the circle's, a same-side bend by a factor-of-two margin,
        // while an exact arc's rounding (far below it) passes. A NaN or zero `N . k` (a
        // degenerate normal or derivative, or a generatrix that does not bend along the
        // normal) is refused, a circle's too: no side is read from it.
        #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
        if !((towards_centre - sign).abs() <= 0.5) {
            return Err(SolidError::Unsupported {
                operation: OP_REV_COLLAPSE,
                reason: "the generatrix bends unlike its circle where its side is read",
            });
        }
        // The collapse is decided over the whole generatrix, never from the circle's radius
        // or one curvature sample (solidcraft#17907's second review): the profile must keep
        // off the axis and bend to one side all along (so the side read here holds
        // everywhere), and its radius of curvature less the offset must be below `tol` at
        // every point, or at least `tol` at every point ([`meridian_collapse`]: a tilted
        // circle's radius is not where its offset folds, its profile's is). Anything else is
        // refused.
        let Some(nurb) = gen.b_spline_base().and_then(|b| b.gw_nurb()) else {
            return Err(SolidError::Unsupported {
                operation: OP_REV_COLLAPSE,
                reason: "the generatrix has no exact NURB form to bound its curvature",
            });
        };
        match meridian_collapse(
            k,
            nurb,
            axis.origin(),
            axis.z_axis(),
            frame.origin(),
            signed_offset_distance * sign,
            tol,
        )? {
            Collapse::Everywhere => Ok(true),
            Collapse::Nowhere => Ok(false),
            Collapse::Unproved => Err(SolidError::Unsupported {
                operation: OP_REV_COLLAPSE,
                reason: "the generatrix's profile is not proved off the axis, bending to one side, with its curvature on one side of the offset all along",
            }),
        }
    }

    /// The silhouette curves of the surface over `uv_domain` for a parallel
    /// (`eye_point_or_view_vector` the view vector) or perspective projection
    /// (`CreateSilhouetteCurves`), with the walk tolerances `pOptApproxTol3d` and
    /// `cpdOptAngleTolRadians`: the 3D and UV curves the silhouette tracer
    /// ([`SurfaceSilhouette`]) finds. For a parallel projection each curve is then split
    /// at its interior points with a tangent parallel to the view vector
    /// (`GlobalPropertyAnalysis(SM_CP_PARALLEL_TO_VECTOR)` within
    /// `100 * SM_EFF_ZERO_SQRT`): the leading pieces are trimmed copies appended after
    /// the traced curves, the traced curve keeps the last piece; its UV curve is split
    /// at the same (snapped) intervals.
    ///
    /// Upstream also adds the surface's `SM_AI_COLOR` attribute to each traced curve of
    /// a parallel projection; a free [`Surface`] or [`Curve`] carries no attribute list
    /// here, so a caller holding the surface's attributes copies it.
    ///
    /// # Errors
    ///
    /// Those of the surface cache, of the trace and of the property analysis;
    /// `SM_ERR_NULL_POINTER` for a traced curve that is not a B-spline (upstream's
    /// `SM_CAST_PTR` null) or a missing UV curve. The trims' statuses are ignored, as
    /// upstream (but [`SolidError::Unported`] is propagated).
    fn create_silhouette_curves(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        eye_point_or_view_vector: Point3,
        perspective: bool,
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<(Vec<Curve>, Vec<Curve>)> {
        let mut cache = get_surface_cache::<SilhouetteObject>(k, self, None)?;
        self.create_silhouette_curves_with_cache(
            k,
            &mut cache,
            uv_domain,
            eye_point_or_view_vector,
            perspective,
            approx_tol_3d,
            ang_tol_rad,
        )
    }

    /// [`Surface::create_silhouette_curves`] using an already-resolved surface cache
    /// (`smsurf_GetSurfaceCache(this)` in callers holding the owning face's cache).
    ///
    /// # Errors
    ///
    /// As [`Surface::create_silhouette_curves`].
    fn create_silhouette_curves_with_cache<O: SolutionObject>(
        &self,
        k: &Kernel,
        cache: &mut SurfaceCache<O>,
        uv_domain: &Extent2d,
        eye_point_or_view_vector: Point3,
        perspective: bool,
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<(Vec<Curve>, Vec<Curve>)> {
        const OP: &str = "surface::surface::p1::create_silhouette_curves";

        // test to see if this surface has color: not modelled (see the doc comment)

        // Check to make sure internal surface continuities are better then C0 (the
        // check only signals upstream)
        let _ = (cache.surface_continuity(uv_domain)? as i32) <= (ContinuityType::C0 as i32);

        let mut silhouette =
            SurfaceSilhouette::new(k, self, uv_domain, perspective, eye_point_or_view_vector)?;
        // (the tracer constructor's pSC->GetTree(), whose failure it ignores)
        let _ = ignored_surface_result(cache.get_tree(k))?;
        let traced = silhouette.do_trace(k, cache, approx_tol_3d, ang_tol_rad)?;
        let mut curves_3d = traced.curves_3d;
        let mut curves_uv = traced.uv_curves;

        // Post process silhouettes and break them up where the curve is parallel to
        // the view vector.
        if !perspective {
            let mut new_curves: Vec<Curve> = Vec::new();
            let mut new_uv_curves: Vec<Curve> = Vec::new();
            let vectors = [eye_point_or_view_vector];
            for (ii, curve) in curves_3d.iter_mut().enumerate() {
                // SM_CAST_PTR(SmBSplineCurve, ..): NULL (then dereferenced) otherwise
                if !matches!(curve.kind(), CurveKind::BSpline(_)) {
                    return Err(Failure::new(
                        OP,
                        SurfaceFailure::Defect {
                            why: "a silhouette 3D curve is not a B-spline, but the tracer stores only B-splines (copied as B-splines or flushed from its B-spline fit)",
                        },
                    )
                    .with_status(SM_ERR_NULL_POINTER)
                    .into_error());
                }

                // To add color attribute for curve from color of surface: not modelled

                let mut ivl = curve.natural_interval();
                // the solutions name the curve
                let opts = PropertyAnalysisOptions {
                    property_value: None,
                    opt_vectors: &vectors,
                    want_comb: false,
                    handle: Some(SilhouetteCurve {
                        natural_interval: ivl,
                    }),
                };
                let solutions = curve
                    .global_property_analysis(
                        k,
                        &ivl,
                        CurvePropertyType::ParallelToVector,
                        EFF_ZERO_SQRT * 100.0,
                        &opts,
                    )?
                    .solutions;

                for sol in solutions.as_slice() {
                    let param = sol.start.param(0)?;
                    if param < ivl.min() + EFF_ZERO_SQRT || param > ivl.max() - EFF_ZERO_SQRT {
                        continue;
                    }

                    let mut new_bsc = curve.clone();
                    let mut trim1 = Extent1d::from_min_max(param, ivl.max());
                    let mut trim2 = Extent1d::from_min_max(ivl.min(), param);
                    // a split that cannot be trimmed fails, as the fork (WR-663,
                    // tangency-labs/smlib 21dcf69; the pieces are dropped with the error)
                    // may snap sIvl by tol to existing knots
                    new_bsc.trim(k, &mut trim2, TrimMode::Notify)?;

                    new_curves.push(new_bsc);
                    // may snap sIvl by tol to existing knots
                    curve.trim(k, &mut trim1, TrimMode::Notify)?;

                    let uv_curve = curves_uv
                        .get_mut(ii)
                        .ok_or_else(|| {
                            Failure::new(
                                OP,
                                SurfaceFailure::Defect {
                                    why: "a silhouette 3D curve has no UV curve, but the tracer stores its 3D and UV curves in pairs",
                                },
                            )
                            .with_status(SM_ERR_NULL_POINTER)
                            .into_error()
                        })?;
                    if !matches!(uv_curve.kind(), CurveKind::BSpline(_)) {
                        return Err(Failure::new(
                            OP,
                            SurfaceFailure::Defect {
                                why: "a silhouette UV curve is not a B-spline, but the tracer stores only B-splines (copied as B-splines or flushed from its B-spline fit)",
                            },
                        )
                        .with_status(SM_ERR_NULL_POINTER)
                        .into_error());
                    }
                    let mut new_uv_bsc = uv_curve.clone();
                    // may snap sIvl by tol to existing knots
                    new_uv_bsc.trim(k, &mut trim2, TrimMode::Notify)?;
                    new_uv_curves.push(new_uv_bsc);
                    // may snap sIvl by tol to existing knots
                    uv_curve.trim(k, &mut trim1, TrimMode::Notify)?;
                    ivl = trim1;
                }
            }
            curves_3d.append(&mut new_curves);
            curves_uv.append(&mut new_uv_curves);
        }

        Ok((curves_3d, curves_uv))
    }

    /// Whether the surface over `uv_domain` (default the natural domain) degenerates
    /// to a point (`IsDegeneratePoint`): the B-spline override for B-splines and
    /// planes, else [`base_is_degenerate_point`].
    ///
    /// # Errors
    ///
    /// Those of the evaluations.
    fn is_degenerate_point(
        &self,
        k: &Kernel,
        tol_3d: f64,
        uv_domain: Option<&Extent2d>,
    ) -> Result<bool> {
        let natural = self.natural_uv_domain_with_nurb(k)?;
        match self.kind_with_nurb(k)? {
            SurfaceKind::BSpline(s) => s.is_degenerate_point(k, tol_3d, uv_domain),
            SurfaceKind::BallPatch(s) => s.net().is_degenerate_point(k, tol_3d, uv_domain),
            // SmBSplineSurface's: the net's test over the natural domain, the base body
            // (its virtual evaluations reach the definition) over another
            SurfaceKind::ProceduralBlend(pb) => {
                if uv_domain.is_some_and(|d| !d.are_equal(&natural, EFF_ZERO)) {
                    base_is_degenerate_point(k, self, tol_3d, uv_domain)
                } else {
                    pb.net().is_degenerate_point(k, tol_3d, uv_domain)
                }
            }
            // inherited from SmBSplineSurface
            SurfaceKind::Cone(s) => {
                if uv_domain.is_some_and(|d| !d.are_equal(&natural, EFF_ZERO)) {
                    base_is_degenerate_point(k, self, tol_3d, uv_domain)
                } else {
                    s.rev().base().is_degenerate_point(k, tol_3d, uv_domain)
                }
            }
            SurfaceKind::SurfOfRevolution(s) => s.base().is_degenerate_point(k, tol_3d, uv_domain),
            // (`GetNaturalUVDomain` or the explicit `MakeNurb` make a recognised
            // extrusion's NURB first)
            SurfaceKind::SurfOfExtrusion(s) => s
                .base_with_nurb(k)?
                .is_degenerate_point(k, tol_3d, uv_domain),
            SurfaceKind::Sphere(s) => s.base().base().is_degenerate_point(k, tol_3d, uv_domain),
            SurfaceKind::Torus(s) => s.base().base().is_degenerate_point(k, tol_3d, uv_domain),
            SurfaceKind::Plane(p) => p.base_for_query().is_degenerate_point(k, tol_3d, uv_domain),
            SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => base_is_degenerate_point(k, self, tol_3d, uv_domain),
        }
    }

    /// Whether the surface over `uv_domain` (default the natural domain) degenerates
    /// to a curve (`IsDegenerateCurve`): the B-spline override for B-splines and
    /// planes, else [`base_is_degenerate_curve`].
    ///
    /// # Errors
    ///
    /// Those of the evaluations.
    fn is_degenerate_curve(
        &self,
        k: &Kernel,
        angle_tol_deg: f64,
        uv_domain: Option<&Extent2d>,
        opt_3d_tol: f64,
    ) -> Result<bool> {
        match self.kind_with_nurb(k)? {
            SurfaceKind::BSpline(s) => {
                s.is_degenerate_curve(k, angle_tol_deg, uv_domain, opt_3d_tol)
            }
            SurfaceKind::BallPatch(s) => {
                s.net()
                    .is_degenerate_curve(k, angle_tol_deg, uv_domain, opt_3d_tol)
            }
            // inherited from SmBSplineSurface
            SurfaceKind::SurfOfRevolution(s) => {
                s.base()
                    .is_degenerate_curve(k, angle_tol_deg, uv_domain, opt_3d_tol)
            }
            // (the base body's `GetNaturalUVDomain` and evaluations make a recognised
            // extrusion's NURB)
            SurfaceKind::SurfOfExtrusion(s) => {
                s.base_with_nurb(k)?
                    .is_degenerate_curve(k, angle_tol_deg, uv_domain, opt_3d_tol)
            }
            SurfaceKind::Sphere(s) => {
                s.base()
                    .base()
                    .is_degenerate_curve(k, angle_tol_deg, uv_domain, opt_3d_tol)
            }
            SurfaceKind::Torus(s) => {
                s.base()
                    .base()
                    .is_degenerate_curve(k, angle_tol_deg, uv_domain, opt_3d_tol)
            }
            SurfaceKind::Plane(p) => {
                p.base_for_query()
                    .is_degenerate_curve(k, angle_tol_deg, uv_domain, opt_3d_tol)
            }
            // (SmBSplineSurface::IsDegenerateCurve is the base body: a blend's virtual
            // evaluations reach its definition)
            SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => {
                base_is_degenerate_curve(k, self, angle_tol_deg, uv_domain, opt_3d_tol)
            }
        }
    }

    /// Whether `uv` is a flat corner: non-degenerate first derivatives that are
    /// parallel to `angle_tol_deg` (`IsFlatCorner`).
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn is_flat_corner(&self, k: &Kernel, uv: Point2, angle_tol_deg: f64) -> Result<bool> {
        // Surface Eval (a point that cannot be evaluated is not a flat corner, as the
        // fork, WR-663, tangency-labs/smlib 21dcf69)
        let Some(d) = ignored(self.evaluate(k, uv, 1, 1, upper_flags(false)))? else {
            return Ok(false);
        };
        let d = first_block(&d);

        // 1st Derivatives
        let du = d[1][0];
        let dv = d[0][1];

        // check - degenerate 1st derivatives
        if crate::geom::tol::is_degenerate_vec3(k, du, None)
            || crate::geom::tol::is_degenerate_vec3(k, dv, None)
        {
            return Ok(false);
        }

        // Let the point be a FlatCorner when sNorm3d is degenerate
        Ok(du.is_parallel_to(dv, angle_tol_deg))
    }
}

/// `SmSurface::CreateOffsetSurface` (base body, also what `SmBSplineSurface`'s override
/// calls): an `SmOffsetSurface` at `signed_offset_distance` that owns a copy of
/// `surface` (default singularities); the approximation tolerance is not used.
///
/// # Errors
///
/// Those of [`Surface::copy`] and of [`OffsetSurface::new`].
pub fn base_create_offset_surface(
    k: &Kernel,
    surface: &Surface,
    signed_offset_distance: f64,
) -> Result<Surface> {
    // temporary copy of the surface
    let surf_copy = surface.copy(k)?;

    // build the SmOffsetSurface surface
    Ok(Surface::from(OffsetSurface::new(
        k,
        signed_offset_distance,
        surf_copy,
        true,
        SS_UNKNOWN,
    )?))
}

/// `SmSurface::IsDegeneratePoint` (base body): the domain is a point, or its corners,
/// four interior points and the centre share one position (to `tol_3d`, at least a
/// scaled zero) with vanishing first derivatives (scaled by the domain size).
///
/// # Errors
///
/// Those of the evaluations (upstream ignores them).
pub fn base_is_degenerate_point(
    k: &Kernel,
    surface: &Surface,
    tol_3d: f64,
    uv_domain: Option<&Extent2d>,
) -> Result<bool> {
    // get target UVDomain
    let uv_domain = match uv_domain {
        Some(d) => *d,
        None => surface.natural_uv_domain_with_nurb(k)?,
    };

    // degenerate when sUVDomain is a point
    let mut uv0 = uv_domain.min();
    let mut uv1 = uv_domain.max();
    if uv0.approx_eq(uv1) {
        return Ok(true);
    }

    // evaluate interval start and end points
    let mut uv2 = Point2::new(uv0.x, uv1.y);
    let mut uv3 = Point2::new(uv1.x, uv0.y);

    // a surface that cannot be evaluated is not shown degenerate, as the fork
    // (WR-663, tangency-labs/smlib 21dcf69): `None`, and the test is `false`
    let eval = |uv: Point2| -> Result<Option<[[Vec3; 2]; 2]>> {
        Ok(ignored(surface.evaluate(k, uv, 1, 1, upper_flags(false)))?.map(|m| first_block(&m)))
    };
    let Some(pv0) = eval(uv0)? else {
        return Ok(false);
    };
    let Some(pv1) = eval(uv1)? else {
        return Ok(false);
    };
    let Some(pv2) = eval(uv2)? else {
        return Ok(false);
    };
    let Some(pv3) = eval(uv3)? else {
        return Ok(false);
    };

    // select a tolerance: the caller's, at least upstream's floor at the origin and the
    // scaled zero of sP0 and sP1 (#18634: upstream scales the thousandfold floor,
    // `1000 * SM_EFF_ZERO * (1 + |P0| + |P1|)`, which refused faces far from the origin
    // that the Level 2 check accepts)
    let uv_size2 = uv_domain.max_dimension() * uv_domain.max_dimension();
    let scaled_zero = pv0[0][0]
        .max_dimension()
        .max(pv1[0][0].max_dimension())
        .scaled_zero();
    let tol = tol_3d.max(1000.0 * EFF_ZERO).max(scaled_zero);
    let tol2 = tol * tol;
    let near = |a: Vec3, b: Vec3| a.distance_squared(b) < tol2;
    let zero_derivs = |pv: &[[Vec3; 2]; 2]| {
        pv[1][0].length_squared() * uv_size2 < tol2 && pv[0][1].length_squared() * uv_size2 < tol2
    };

    // when corner points are close and have zero 1st derivatives
    if near(pv0[0][0], pv1[0][0])
        && near(pv0[0][0], pv2[0][0])
        && near(pv0[0][0], pv3[0][0])
        && zero_derivs(&pv0)
        && zero_derivs(&pv1)
        && zero_derivs(&pv2)
        && zero_derivs(&pv3)
    {
        // save a compare point
        let pt = pv0[0][0];

        // evaluate some internal points
        uv0 = uv_domain.evaluate(0.5, 0.333);
        uv1 = uv_domain.evaluate(0.5, 0.666);
        uv2 = uv_domain.evaluate(0.333, 0.5);
        uv3 = uv_domain.evaluate(0.666, 0.5);
        let Some(pv0) = eval(uv0)? else {
            return Ok(false);
        };
        let Some(pv1) = eval(uv1)? else {
            return Ok(false);
        };
        let Some(pv2) = eval(uv2)? else {
            return Ok(false);
        };
        let Some(pv3) = eval(uv3)? else {
            return Ok(false);
        };

        // when all those points are also degenerate
        if near(pt, pv0[0][0])
            && near(pt, pv1[0][0])
            && near(pt, pv2[0][0])
            && near(pt, pv3[0][0])
            && zero_derivs(&pv0)
            && zero_derivs(&pv1)
            && zero_derivs(&pv2)
            && zero_derivs(&pv3)
        {
            // and the center point is degenerate
            let Some(pc) = eval(uv_domain.evaluate(0.5, 0.5))? else {
                return Ok(false);
            };
            if near(pt, pc[0][0]) && zero_derivs(&pc) {
                // take a guess and consider this degenerate
                return Ok(true);
            }
        }
    }

    // arrive here when any of the checked points are not close
    // enough to one another or have non-zero 1st derivatives
    Ok(false)
}

/// `SmSurface::IsDegenerateCurve` (base body): the domain is an iso-parameter line,
/// or the corners, four interior points, four diagonal points and the centre all have
/// parallel first derivatives, or all have a vanishing `Su` (or all a vanishing `Sv`):
/// within `max(opt_3d_tol, SM_EFF_ZERO)`, or within the scaled zero
/// `SM_EFF_ZERO (1 + max |P|)` only when its length times the domain side is too
/// (upstream: within `max(scaled zero, opt_3d_tol)`, #18634). A domain that is a point
/// is not a curve.
///
/// # Errors
///
/// Those of the evaluations (upstream ignores them).
pub fn base_is_degenerate_curve(
    k: &Kernel,
    surface: &Surface,
    angle_tol_deg: f64,
    uv_domain: Option<&Extent2d>,
    opt_3d_tol: f64,
) -> Result<bool> {
    // get target UVDomain
    let uv_domain = match uv_domain {
        Some(d) => *d,
        None => surface.natural_uv_domain_with_nurb(k)?,
    };

    // max and min domain corner points
    let uv00 = uv_domain.min();
    let uv01 = uv_domain.max();

    // return FALSE when target UVDomain has degenerate to a point
    if uv00.approx_eq(uv01) {
        return Ok(false);
    }

    // return true when target UVDomain has degenerated to a line
    let scaled_u = EFF_ZERO * (1.0 + uv_domain.x_length());
    let scaled_v = EFF_ZERO * (1.0 + uv_domain.y_length());
    let du = (uv00.x - uv01.x).abs();
    let dv = (uv00.y - uv01.y).abs();
    if (du < scaled_u && dv >= scaled_v) || (du >= scaled_u && dv < scaled_v) {
        return Ok(true);
    }

    // remaining domain corner points
    let corners = [
        uv00,
        uv01,
        Point2::new(uv00.x, uv01.y),
        Point2::new(uv01.x, uv00.y),
    ];
    // some sample points
    let samples = [
        uv_domain.evaluate(0.5, 0.333),
        uv_domain.evaluate(0.5, 0.666),
        uv_domain.evaluate(0.333, 0.5),
        uv_domain.evaluate(0.666, 0.5),
    ];
    // some diagonal points
    let diagonals = [
        uv_domain.evaluate(0.333, 0.333),
        uv_domain.evaluate(0.666, 0.666),
        uv_domain.evaluate(0.333, 0.666),
        uv_domain.evaluate(0.666, 0.333),
    ];
    // center point
    let center = uv_domain.evaluate(0.5, 0.5);

    // a surface that cannot be evaluated is not shown degenerate, as the fork
    // (WR-663, tangency-labs/smlib 21dcf69): `None`, and the test is `false`
    let eval = |uv: Point2| -> Result<Option<[[Vec3; 2]; 2]>> {
        Ok(ignored(surface.evaluate(k, uv, 1, 1, upper_flags(false)))?.map(|m| first_block(&m)))
    };
    let eval4 = |uvs: &[Point2; 4]| -> Result<Option<[[[Vec3; 2]; 2]; 4]>> {
        let mut out = [[[Vec3::UNDEF; 2]; 2]; 4];
        for (slot, uv) in out.iter_mut().zip(uvs) {
            let Some(d) = eval(*uv)? else {
                return Ok(None);
            };
            *slot = d;
        }
        Ok(Some(out))
    };
    // Evaluate 1st derivatives at corner points
    let Some(d0) = eval4(&corners)? else {
        return Ok(false);
    };
    let mut d1: Option<[[[Vec3; 2]; 2]; 4]> = None;
    let mut d2: Option<[[[Vec3; 2]; 2]; 4]> = None;
    let mut d3: Option<[[Vec3; 2]; 2]> = None;

    // pick a tangent tolerance: a derivative is zero within the caller's tolerance (at
    // least SM_EFF_ZERO), or within the scaled zero of the two corners when the length
    // it spans across the domain side, `|S_u| * u-side` or `|S_v| * v-side`, is too
    // (#18634: upstream takes the derivative alone against `max(tol, SM_EFF_ZERO * (1 +
    // max |P|))`, which called a unit-speed side 5e3 long at 1e12 from the origin zero;
    // every derivative zero here is zero upstream too)
    let tol = opt_3d_tol.max(EFF_ZERO);
    let tol_square = tol * tol;
    let scaled_zero =
        EFF_ZERO * (1.0 + d0[0][0][0].max_dimension().max(d0[2][0][0].max_dimension()));
    let scaled_zero_square = scaled_zero * scaled_zero;
    let u_side = uv_domain.x_length();
    let v_side = uv_domain.y_length();

    // Nearly parallel nonzero derivatives collapse a surface onto a curve only when the
    // cross-span width `min(|S_u| * du, |S_v| * dv) * |u_hat x v_hat|` fits inside the
    // caller's 3D tolerance (plus translation-invariant cross-product rounding) (#32979).
    // Zero-length derivatives are left to the consistent-direction zero loop below so a
    // surface where `S_u` vanishes at one probe and `S_v` at another is not called a curve.
    let flat = |d: &[[Vec3; 2]; 2]| {
        let su = d[1][0];
        let sv = d[0][1];
        if !su.is_parallel_to(sv, angle_tol_deg) {
            return false;
        }
        let su_len = su.length();
        let sv_len = sv.length();
        if !(su_len.is_finite()
            && sv_len.is_finite()
            && su_len > f64::MIN_POSITIVE
            && sv_len > f64::MIN_POSITIVE)
        {
            return false;
        }
        let sin_theta = (su * (1.0 / su_len)).cross(sv * (1.0 / sv_len)).length();
        if !sin_theta.is_finite() {
            return false;
        }
        if sin_theta == 0.0 {
            return true;
        }
        let short_span = (su_len * u_side).min(sv_len * v_side);
        let width_tol = tol.max(16.0 * f64::EPSILON * short_span);
        short_span * sin_theta <= width_tol
    };

    // when the corner points are all dependentTangentPoints
    if d0.iter().all(flat) {
        // Evaluate 1st derivatives at sample points
        let Some(s) = eval4(&samples)? else {
            return Ok(false);
        };
        d1 = Some(s);
        if s.iter().all(flat) {
            // Evaluate 1st derivatives at diagonal points
            let Some(g) = eval4(&diagonals)? else {
                return Ok(false);
            };
            d2 = Some(g);
            if g.iter().all(flat) {
                // Evaluate 1st derivatives at center point
                let Some(c) = eval(center)? else {
                    return Ok(false);
                };
                d3 = Some(c);
                if flat(&c) {
                    // the surface has degenerated into a curve
                    return Ok(true);
                }
            }
        }
    }

    // Surface degenerates to Curve when all Su (then all Sv) values are zero
    for (i, j) in [(1, 0), (0, 1)] {
        let side = if i == 1 {
            uv_domain.x_length()
        } else {
            uv_domain.y_length()
        };
        let zero = |d: &[[Vec3; 2]; 2]| {
            let speed_square = block_at(d, i, j).length_squared();
            is_zero_to_tol(speed_square, tol_square)
                || (is_zero_to_tol(speed_square, scaled_zero_square)
                    && is_zero_to_tol(speed_square * (side * side), scaled_zero_square))
        };
        if d0.iter().all(zero) {
            // check sample points
            if d1.is_none() {
                let Some(s) = eval4(&samples)? else {
                    return Ok(false);
                };
                d1 = Some(s);
            }
            let s = d1.unwrap_or_default();
            if s.iter().all(zero) {
                // check diagonal points
                if d2.is_none() {
                    let Some(g) = eval4(&diagonals)? else {
                        return Ok(false);
                    };
                    d2 = Some(g);
                }
                let g = d2.unwrap_or_default();
                if g.iter().all(zero) {
                    // check center point
                    if d3.is_none() {
                        let Some(c) = eval(center)? else {
                            return Ok(false);
                        };
                        d3 = Some(c);
                    }
                    let c = d3.unwrap_or_default();
                    if zero(&c) {
                        return Ok(true);
                    }
                }
            }
        }
    }

    // arrive here when any of the checked points are not Degenerate Curve points
    Ok(false)
}

// ---- standalone helpers ---------------------------------------------------------------------

/// The interval of `uv_curve` over `interval` that contains `param_inside` between
/// two crossings of the boundary of `trim_domain` (`FindUVCurveIvlInDomain`): the
/// curve is split at its intersections with the four domain sides (2D lines).
///
/// Not upstream (#36577): a curve that runs along a side, a hair outside it, passes the
/// domain's corner just past the end of the next side, and no split is found there. The
/// piece it is on then runs far out of the domain, and the edge was cut short at the last
/// split before it. Such a piece is split again by the sides run on past the corners by the
/// UV point tolerance ([`splits_past_corners`]).
///
/// # Errors
///
/// Those of the intersections; `SM_ERR` when no piece contains `param_inside`.
pub fn find_uv_curve_ivl_in_domain<O: SolutionObject>(
    k: &Kernel,
    uv_curve: &Curve,
    interval: &Extent1d,
    param_inside: f64,
    trim_domain: &Extent2d,
) -> Result<Extent1d> {
    // init list of Curve Domain/TrimDomain partitions
    let mut segments = vec![interval.min(), interval.max()];
    let other_interval = Extent1d::from_min_max(0.0, 1.0);

    // Min/Max TrimDomain corners for rectangle := [UMin,UMax]X[VMin,VMax].
    let min = trim_domain.min();
    let max = trim_domain.max();

    // Work to Numerical tolerances
    let scaled_zero = trim_domain.scaled_zero();

    // UMin, VMin, UMax, VMax Domain boundary checks
    let p = |x: f64, y: f64| Point3::new(x, y, 0.0);
    let sides = [
        (p(min.x, min.y), p(min.x, max.y)),
        (p(min.x, min.y), p(max.x, min.y)),
        (p(max.x, max.y), p(max.x, min.y)),
        (p(max.x, max.y), p(min.x, max.y)),
    ];
    for (start, end) in sides {
        let line = Line::from_points(start, end, 3);
        intersect_curve_and_split::<O>(
            k,
            uv_curve,
            interval,
            &line,
            &other_interval,
            scaled_zero,
            &mut segments,
        )?;
    }

    // For every TgtCurve Segment Bndry
    for (at, w) in segments.windows(2).enumerate() {
        // If segment contains input dParamInside value
        let &[lo, hi] = w else { continue };
        if lo <= param_inside && param_inside < hi {
            // Not upstream: a split where the curve only touches a side of the domain (an
            // arc whose apex lies on it) does not leave the domain, so it does not bound the
            // piece: a neighbouring piece that lies wholly inside the domain, as this one
            // does, belongs to it. The touch's two splits bracket a sliver around the apex,
            // and taking the sliver alone left a curve of no length (a half circle's edge
            // became a point, and the body a chord polygon). "Wholly inside" is checked at
            // both ends and three points between: a piece whose midpoint alone is within the
            // tolerance can still run outside, and is kept as it was, never joined.
            // "Inside" allows the kernel's UV point tolerance, `EFF_ZERO_SQRT * (1 + |uv|)`, the
            // one the offset's caller accepts the same curve with (its midpoint test and
            // `uv_piece_in_domain`), not the splits' `scaled_zero`: a fitted trim that runs
            // along a side strays outside by its fitting noise (1e-10) between its knots, and
            // cutting it there kept half its edge (#33275). A piece that leaves the domain by
            // more is still kept alone.
            let inside = |a: f64, b: f64| -> Result<bool> {
                for t in [0.0, 0.25, 0.5, 0.75, 1.0] {
                    let q = uv_curve.evaluate_point(k, a + t * (b - a))?;
                    let tolerance = EFF_ZERO_SQRT * (1.0 + q.max_dimension());
                    if !trim_domain
                        .contains_point_dist(Point2::new(q.x, q.y), tolerance)
                        .0
                    {
                        return Ok(false);
                    }
                }
                Ok(true)
            };
            let (mut first, mut last) = (lo, hi);
            if !inside(lo, hi)? {
                // the asked piece may itself run out past a corner: its part between the
                // crossings there, where that lies inside
                let cuts = splits_past_corners::<O>(k, uv_curve, lo, hi, trim_domain)?;
                for c in cuts.windows(2) {
                    let &[a, b] = c else { continue };
                    if a <= param_inside && param_inside < b && inside(a, b)? {
                        (first, last) = (a, b);
                    }
                }
            }
            if inside(first, last)? {
                for &before in segments.get(..at).unwrap_or_default().iter().rev() {
                    if inside(before, first)? {
                        first = before;
                        continue;
                    }
                    if !leaves_side(k, uv_curve, first, true, trim_domain)? {
                        let cuts =
                            splits_past_corners::<O>(k, uv_curve, before, first, trim_domain)?;
                        for &cut in cuts.iter().rev().skip(1) {
                            if !inside(cut, first)? {
                                break;
                            }
                            first = cut;
                        }
                    }
                    break;
                }
                for &after in segments.get(at + 2..).unwrap_or_default() {
                    if inside(last, after)? {
                        last = after;
                        continue;
                    }
                    if !leaves_side(k, uv_curve, last, false, trim_domain)? {
                        let cuts = splits_past_corners::<O>(k, uv_curve, last, after, trim_domain)?;
                        for &cut in cuts.iter().skip(1) {
                            if !inside(last, cut)? {
                                break;
                            }
                            last = cut;
                        }
                    }
                    break;
                }
            }
            let mut ivl = Extent1d::new();
            ivl.set_min_max(first, last)?;
            return Ok(ivl);
        }
    }

    // error: arrive here when no segments contain the input dParamInside value
    Err(SolidError::surface(
        OP_IVL,
        SurfaceFailure::ParameterOutsideInterval {
            param: param_inside,
        },
    ))
}

/// Whether `uv_curve` at `t`, on a side of `domain`, heads out through it, in the direction of
/// falling parameters where `back`; `false` where it runs along the side. Not upstream.
///
/// # Errors
///
/// Those of the evaluation.
fn leaves_side(
    k: &Kernel,
    uv_curve: &Curve,
    t: f64,
    back: bool,
    domain: &Extent2d,
) -> Result<bool> {
    let at = uv_curve.evaluate(k, t, 1, !back, true)?;
    let (Some(&q), Some(&d)) = (at.first(), at.get(1)) else {
        return Ok(false);
    };
    let d = if back { -d } else { d };
    let least = LEAVES_SIDE_SLOPE * d.length();
    let near = EFF_ZERO_SQRT * (1.0 + q.max_dimension());
    let (min, max) = (domain.min(), domain.max());
    Ok((q.x - min.x <= near && -d.x > least)
        || (max.x - q.x <= near && d.x > least)
        || (q.y - min.y <= near && -d.y > least)
        || (max.y - q.y <= near && d.y > least))
}

/// `a`, `b` and the parameters between them where `uv_curve` crosses the sides of `domain`,
/// each side run on past its corners by the UV point tolerance, in order. Not upstream.
///
/// # Errors
///
/// Those of the intersections.
fn splits_past_corners<O: SolutionObject>(
    k: &Kernel,
    uv_curve: &Curve,
    a: f64,
    b: f64,
    domain: &Extent2d,
) -> Result<Vec<f64>> {
    let mut splits = vec![a, b];
    let (min, max) = (domain.min(), domain.max());
    let reach = |p: f64, q: f64| EFF_ZERO_SQRT * (1.0 + p.abs().max(q.abs()));
    let (ru, rv) = (reach(min.x, max.x), reach(min.y, max.y));
    let p = |x: f64, y: f64| Point3::new(x, y, 0.0);
    let sides = [
        (p(min.x, min.y - rv), p(min.x, max.y + rv)),
        (p(min.x - ru, min.y), p(max.x + ru, min.y)),
        (p(max.x, max.y + rv), p(max.x, min.y - rv)),
        (p(max.x + ru, max.y), p(min.x - ru, max.y)),
    ];
    for (start, end) in sides {
        intersect_curve_and_split::<O>(
            k,
            uv_curve,
            &Extent1d::from_min_max(a, b),
            &Line::from_points(start, end, 3),
            &Extent1d::from_min_max(0.0, 1.0),
            domain.scaled_zero(),
            &mut splits,
        )?;
    }
    Ok(splits)
}

/// Whether a step from `prev_uv` to `curr_uv` crossed a seam or a pole
/// (`sm_CrossedSeamOrPole`): never on planes and bilinear B-splines (the B-spline kinds'
/// `GetDegree`, which makes a missing NURB: [`Surface::degree_with_nurb`]); else a step
/// longer than 0.4 of the domain side in `u` or in `v`.
///
/// # Errors
///
/// [`SolidError::Unported`] from making a missing NURB.
pub fn crossed_seam_or_pole(
    k: &Kernel,
    surface: &Surface,
    prev_uv: Point2,
    curr_uv: Point2,
    domain: &Extent2d,
) -> Result<bool> {
    // First special cases: SmPlane or bilinear.
    match surface.kind() {
        SurfaceKind::Plane(_) => return Ok(false),
        // (SM_CAST_PTR(SmBSplineSurface): the B-spline and the kinds derived from it)
        SurfaceKind::BSpline(_)
        | SurfaceKind::ProceduralBlend(_)
        | SurfaceKind::BallPatch(_)
        | SurfaceKind::Cone(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_) => {
            if surface.degree_with_nurb(k, SurfParamType::U)? == 1
                && surface.degree_with_nurb(k, SurfParamType::V)? == 1
            {
                return Ok(false);
            }
        }
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => {}
    }

    // Just look for a big jump.
    let step = curr_uv - prev_uv;

    // Check u and v separately.
    let dom_size_u = domain.u_interval().length();
    let dom_size_v = domain.v_interval().length();
    Ok(step.x.abs() > MAX_STEP_RATIO * dom_size_u || step.y.abs() > MAX_STEP_RATIO * dom_size_v)
}

// ---- integrands ---------------------------------------------------------------------

impl IsoCurveLengthIntegrand<'_> {
    /// The area integrand at `(u_iso_value, t)`: `|Su x Sv|` (`Evaluate`; upstream
    /// computes `sqrt(EG - F^2)` first, then overwrites it with the normal's length).
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    pub fn evaluate(&self, k: &Kernel, t: f64) -> Result<f64> {
        let uv = Point2::new(self.u_iso_value, t);

        // evaluate UVPoint(UIsoValue, dT)
        let pv = first_block(&self.surface.evaluate(k, uv, 1, 1, upper_flags(false))?);

        // compute integrand of Area = Integral( sqrt(E*G - F*F) ) du dv (overwritten)
        let norm = pv[1][0].cross(pv[0][1]);
        Ok(norm.length())
    }
}

/// The outer integrand of a surface area (`SmAreaIFEO`): the strip integral of the
/// iso curve lengths over the `v` interval of `uv_domain` at a `u` value.
#[derive(Debug, Clone, Copy)]
pub struct AreaIntegrand<'s> {
    /// `m_crSurface`.
    pub surface: &'s Surface,
    /// `m_crUVDomain`.
    pub uv_domain: Extent2d,
    /// `m_dIsoCurveAccuracy`.
    pub iso_curve_accuracy: f64,
}

impl AreaIntegrand<'_> {
    /// The strip integral at `u = t` (`Evaluate`: Romberg over the `v` interval).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the surface evaluator, plus numerical and
    /// surface-evaluator failures (WR-94; upstream yields zero for them).
    pub fn evaluate(&self, k: &Kernel, t: f64) -> Result<f64> {
        // set up the strip integral of [deltaX, IntervalY]
        let eval = IsoCurveLengthIntegrand::new(self.surface, t);
        crate::mass::integrator::integrate_with_kernel(
            k,
            self.uv_domain.min().y,
            self.uv_domain.max().y,
            self.iso_curve_accuracy,
            |v| eval.evaluate(k, v),
        )
    }
}

/// The curve/surface solver (`SmCSGlobalSolver`); its solves belong to unit
/// `surface.surface_p11`.
#[derive(Debug)]
pub struct CsGlobalSolver<'t, 's, O> {
    /// The `SmGlobalSolver` state.
    pub base: GlobalSolver<'t, O>,
    /// `m_pSurf`.
    pub surface: Option<&'s Surface>,
    /// `m_crInterval`.
    pub interval: Extent1d,
    /// `m_crUVDomain`.
    pub uv_domain: Extent2d,
    /// The curve of the curve tree (its owner object), for the leaf solve (part 11).
    pub curve: Option<&'s Curve>,
    /// The cache holding the patches of the surface tree's nodes, for the leaf solve
    /// (part 11; upstream reaches it through the node's tree owner).
    pub surface_cache: Option<&'s SurfaceCache<O>>,
    /// The prepared owning-face classifier for trimmed candidate acceptance.
    pub face_queries: Option<&'s dyn FaceQueries<O>>,
    /// The handles and parameter domains of the solve's curve and surface, which the
    /// solutions name (`IdenticalSolutions` reads them through upstream's objects);
    /// `None` reads them from the handles themselves.
    pub operands: Option<SolveOperands<O>>,
    /// The kernel (upstream's `SmContext`) the leaf solve's evaluations and solves run
    /// with (part 11).
    pub kernel: &'s Kernel,
}

impl<'t, 's, O: SolutionObject> CsGlobalSolver<'t, 's, O> {
    /// The constructor: two trees, three variables.
    #[must_use]
    pub fn new(
        k: &'s Kernel,
        curve_tree: &'t Tree<O>,
        surface_tree: &'t Tree<O>,
        surface: Option<&'s Surface>,
        interval: Extent1d,
        uv_domain: Extent2d,
    ) -> Self {
        Self {
            base: GlobalSolver::with_trees_and_kernel(k, curve_tree, surface_tree, 3),
            surface,
            interval,
            uv_domain,
            curve: None,
            surface_cache: None,
            face_queries: None,
            operands: None,
            kernel: k,
        }
    }

    /// `BranchMayContainAnswers`: when normalizing, false if the surface node's
    /// normals provably miss the curve node ([`cs_are_perpen_disjoint`], or
    /// [`super::p2::cs_are_perpen_disjoint_in`] when `surface_cache` holds the
    /// patches); then the base test.
    ///
    /// # Errors
    ///
    /// Those of the branch lookup and of the tests.
    pub fn branch_may_contain_answers(&self, branch: &Branch) -> Result<bool> {
        let k = self.kernel;
        // If we are normalizing and have a node with a surface do the
        // angular test using the Gauss map of the normal.
        if self.base.operation == SolverOperation::Normalize {
            let curve_node = self.base.branch_node(branch, 0)?;
            let surface_node = self.base.branch_node(branch, 1)?;
            let curve_tree = self.base.tree(0)?;
            // with the solve's surface cache (unit surface.surface_p11 hands it over)
            // the patch's polar box is reachable
            let disjoint = match (self.surface_cache, branch.get(1).copied().flatten()) {
                (Some(cache), Some(surface_id)) => super::p2::cs_are_perpen_disjoint_in(
                    k,
                    curve_tree,
                    curve_node,
                    surface_node,
                    cache,
                    surface_id,
                )?,
                _ => cs_are_perpen_disjoint(curve_tree, curve_node, surface_node)?,
            };
            if disjoint {
                return Ok(false);
            }
        }
        self.base.branch_may_contain_answers(branch)
    }
}

impl<'t, 's, O: SolutionObject> SsGlobalSolver<'t, 's, O> {
    /// The constructor (`SmSSGlobalSolver`): two trees, four variables.
    #[must_use]
    pub fn new(
        surface_tree1: &'t Tree<O>,
        surface_tree2: &'t Tree<O>,
        surfaces: [Option<&'s Surface>; 2],
        uv_domain1: Extent2d,
        uv_domain2: Extent2d,
        kernel: &'s Kernel,
    ) -> Self {
        Self {
            base: GlobalSolver::with_trees_and_kernel(kernel, surface_tree1, surface_tree2, 4),
            surface1: surfaces[0],
            surface2: surfaces[1],
            uv_domain1,
            uv_domain2,
            kernel,
            caches: [None, None],
            face_queries: None,
            operands: None,
        }
    }
}

/// Surface/surface/plane intersection equations (`SmSSPIntersectENFO`).
#[derive(Debug, Clone, Copy)]
pub struct SspIntersectEnfo<'a> {
    /// Caller context retained by evaluation callbacks.
    pub kernel: &'a Kernel,

    /// `m_crSurface`.
    pub surface: &'a Surface,
    /// `m_crOtherSurface`.
    pub other_surface: &'a Surface,
    /// `m_bSteepestDescent`: the plane follows the iteration.
    pub steepest_descent: bool,
    /// `m_cpPlane`.
    pub plane: Option<&'a Plane>,
    /// `m_dSquaredTolerance`.
    pub squared_tolerance: f64,
}

impl<'a> SspIntersectEnfo<'a> {
    /// The constructor.
    #[must_use]
    pub const fn new(
        k: &'a Kernel,
        surface: &'a Surface,
        other_surface: &'a Surface,
        steepest_descent: bool,
        plane: Option<&'a Plane>,
        squared_tolerance: f64,
    ) -> Self {
        Self {
            kernel: k,
            surface,
            other_surface,
            steepest_descent,
            plane,
            squared_tolerance,
        }
    }
}

/// Surface/surface intersection on a plane, normalizing (`SmSSINormalizeENFO`).
#[derive(Debug, Clone, Copy)]
pub struct SsiNormalizeEnfo<'a> {
    /// Caller context retained by evaluation callbacks.
    pub kernel: &'a Kernel,
    /// Per-evaluator test sink; indices are requested derivative orders.
    #[cfg(feature = "test-support")]
    pub request_sink: Option<&'a std::cell::Cell<[usize; 3]>>,
    /// Test-only baseline order, absent from production builds.
    #[cfg(feature = "test-support")]
    pub request_order: usize,

    /// `m_crSurface`.
    pub surface: &'a Surface,
    /// `m_crOtherSurface`.
    pub other_surface: &'a Surface,
    /// `m_dSquaredTolerance`.
    pub squared_tolerance: f64,
    /// `m_vPlaneNormal`: `A, B, C` of `Ax + By + Cz + D = 0`.
    pub plane_normal: Vec3,
    /// `m_dPlaneD`.
    pub plane_d: f64,
}

impl<'a> SsiNormalizeEnfo<'a> {
    /// The constructor.
    #[must_use]
    pub const fn new(
        k: &'a Kernel,
        surface: &'a Surface,
        other_surface: &'a Surface,
        squared_tolerance: f64,
        plane_normal: Vec3,
        plane_d: f64,
    ) -> Self {
        Self {
            kernel: k,
            #[cfg(feature = "test-support")]
            request_sink: None,
            #[cfg(feature = "test-support")]
            request_order: 1,
            surface,
            other_surface,
            squared_tolerance,
            plane_normal,
            plane_d,
        }
    }
}

/// Surface/surface normal equations (`SmSSNormalizeENFO`).
#[derive(Debug, Clone, Copy)]
pub struct SsNormalizeEnfo<'a> {
    /// Caller context retained by evaluation callbacks.
    pub kernel: &'a Kernel,

    /// `m_crSurface`.
    pub surface: &'a Surface,
    /// `m_crOtherSurface`.
    pub other_surface: &'a Surface,
    /// `m_eSolverOperation`.
    pub solver_operation: SolverOperation,
    /// `m_cpOptVectors`.
    pub opt_vectors: Option<&'a [Vec3]>,
    /// `m_dSquaredTolerance` (not used).
    pub squared_tolerance: f64,
}

impl<'a> SsNormalizeEnfo<'a> {
    /// The constructor.
    #[must_use]
    pub const fn new(
        k: &'a Kernel,
        surface: &'a Surface,
        other_surface: &'a Surface,
        solver_operation: SolverOperation,
        opt_vectors: Option<&'a [Vec3]>,
        squared_tolerance: f64,
    ) -> Self {
        Self {
            kernel: k,
            surface,
            other_surface,
            solver_operation,
            opt_vectors,
            squared_tolerance,
        }
    }
}

/// Three-surface intersection equations (`SmSSSIntersectENFO`); the solution points
/// and tangents are filled by its `Evaluate`.
#[derive(Debug, Clone, Copy)]
pub struct SssIntersectEnfo<'a> {
    /// Caller context retained by evaluation callbacks.
    pub kernel: &'a Kernel,

    /// `m_crSurface1`.
    pub surface1: &'a Surface,
    /// `m_crSurface2`.
    pub surface2: &'a Surface,
    /// `m_crSurface3`.
    pub surface3: &'a Surface,
    /// `m_dSquaredTolerance`.
    pub squared_tolerance: f64,
    /// `m_lCount`.
    pub count: u64,
    /// `m_sSrfPoint1..3`: the solution points (undefined until evaluated).
    pub srf_points: [Point3; 3],
    /// `m_sDU1..3`, `m_sDV1..3`: the solution tangents (undefined until evaluated).
    pub srf_tangents: [[Vec3; 2]; 3],
}

impl<'a> SssIntersectEnfo<'a> {
    /// The constructor: no calls yet; the solution members are `SmVector3d`'s
    /// undefined default.
    #[must_use]
    pub const fn new(
        k: &'a Kernel,
        surface1: &'a Surface,
        surface2: &'a Surface,
        surface3: &'a Surface,
        squared_tolerance: f64,
    ) -> Self {
        let undef = Vec3::new(
            crate::math::UNDEF_DOUBLE,
            crate::math::UNDEF_DOUBLE,
            crate::math::UNDEF_DOUBLE,
        );
        Self {
            kernel: k,
            surface1,
            surface2,
            surface3,
            squared_tolerance,
            count: 0,
            srf_points: [undef; 3],
            srf_tangents: [[undef; 2]; 3],
        }
    }
}
