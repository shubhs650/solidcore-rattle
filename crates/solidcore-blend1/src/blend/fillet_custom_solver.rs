// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_custom_solver` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_solver::p1::FilletSolverType;
use crate::blend::fillet_solver::p1::OffsetSurfaceSlot;
use crate::blend::fillet_standard_solver::p1::CONSTANT_RADIUS_ASSISTED_FS_TYPE;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p5::is_arc_base;
use crate::curve::curve::Curve;
use crate::error::blend::trace::defect;
use crate::error::blend::{SolverFailure, TraceFailure};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::segment_segment_intersect;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::matrix::Matrix;
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::NurbCircleParam;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::SkinnedSurfaceOptions;
use crate::nurbs::knots::Side;
use crate::surface::offset_surface;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surface::p1::{evaluate_1st_derivatives, evaluate_2nd_derivatives};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p7::{compute_inward_vector, drop_vectors_at};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as edgeuse;
use crate::topology::{Brep, EdgeuseId, FaceId, ObjectHandle};

pub const OP: &str = "blend::fillet_custom_solver";
pub const OP_EIFFEL_INIT: &str = "blend::fillet_custom_solver::EiffelTowerFs::load_initial_values";
pub const OP_EIFFEL_JAC: &str = "blend::fillet_custom_solver::EiffelTowerFs::load_jacobian";
pub const OP_SECANT_INIT: &str =
    "blend::fillet_custom_solver::SecantConstantRadiusFs::load_initial_values";
pub const OP_SECANT_JAC: &str = "blend::fillet_custom_solver::SecantConstantRadiusFs::load_jacobian";
const OP_CREATE: &str = "blend::fillet_custom_solver::EiffelTowerCrossSectionFsg::create_surface";
/// Why an evaluation asked for one derivative has it: it returns the point and the
/// derivative.
pub const ONE_DERIVATIVE: &str =
    "an evaluation asked for one derivative returns the point and the derivative";

/// `dAnalyticTol` of `CreateSurface`.
const ANALYTIC_TOL: f64 = 1.0e-8;

/// Sample count of `CreateSurface`'s `IsLine` / `IsArc` tests.
const ANALYTIC_SAMPLES: u64 = 11;

// ---- rail offset surfaces -------------------------------------------------------------

/// The identity of a base surface: upstream compares `SmSurface*` pointers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SurfaceId {
    /// The surface of a face (`SmFace::GetSurface()`).
    Face(FaceId),
    /// A surface not attached to a face; equal numbers are the same object.
    Free(u32),
}

/// A rail's offset surface: the `SmOffsetSurface` (unit `surface.offset_surface`) and
/// the [`SurfaceId`] of the base pointer (`m_pSurface`) upstream compares.
#[derive(Debug, Clone)]
pub struct OffsetSurface {
    /// The offset surface.
    pub surface: offset_surface::OffsetSurface,
    /// The identity of `m_pSurface`.
    pub base_id: SurfaceId,
}

impl OffsetSurface {
    /// `SmOffsetSurface(dOffsetDistance, rSurface, FALSE, lSingularities)`: extension
    /// not allowed. The fillet solvers pass the default `lSingularities`,
    /// [`SS_UNKNOWN`](offset_surface::SS_UNKNOWN).
    ///
    /// # Errors
    ///
    /// Those of [`offset_surface::OffsetSurface::new`] ([`SolidError::Unported`] for
    /// [`SS_UNKNOWN`](offset_surface::SS_UNKNOWN) until `surface.surface_p3` lands).
    pub fn new(
        k: &Kernel,
        offset_distance: f64,
        base: Surface,
        base_id: SurfaceId,
        singularities: u32,
    ) -> Result<Self> {
        Ok(Self {
            surface: offset_surface::OffsetSurface::new(
                k,
                offset_distance,
                base,
                false,
                singularities,
            )?,
            base_id,
        })
    }

    /// `GetBaseSurface`.
    #[must_use]
    pub fn base_surface(&self) -> &Surface {
        self.surface.base_surface()
    }

    /// `GetOffsetDistance`.
    #[must_use]
    pub fn offset_distance(&self) -> f64 {
        self.surface.offset_distance()
    }

    /// `SetOffsetDistance`.
    pub fn set_offset_distance(&mut self, offset_distance: f64) {
        self.surface.set_offset_distance(offset_distance);
    }

    /// `SetAllowExtension`.
    pub fn set_allow_extension(&mut self, allow: bool) {
        self.surface.set_allow_extension(allow);
    }
}

/// `SmOffsetSurface::EvaluatePoint`.
pub fn offset_evaluate_point(
    k: &Kernel,
    s: &mut OffsetSurface,
    uv: Point2,
) -> Result<Point3> {
    s.surface.evaluate_point_extending(k, uv)
}

/// `SmOffsetSurface::GetNaturalUVDomain`.
pub fn offset_natural_uv_domain(s: &OffsetSurface) -> Extent2d {
    s.surface.natural_uv_domain()
}

/// `Evaluate1stDerivatives(uv, TRUE, TRUE, ..)` of an offset surface:
/// `(P, S_u, S_v)`.
pub fn offset_evaluate_1st(
    k: &Kernel,
    s: &mut OffsetSurface,
    uv: Point2,
) -> Result<(Point3, Vec3, Vec3)> {
    s.surface
        .with_evaluator(|e| evaluate_1st_derivatives(k, e, uv, Side::Left, Side::Left))
}

/// `Evaluate2ndDerivatives(uv, TRUE, TRUE, ..)` of an offset surface:
/// `(P, S_u, S_v, S_uv, S_uu, S_vv)`.
pub fn offset_evaluate_2nd(
    k: &Kernel,
    s: &mut OffsetSurface,
    uv: Point2,
) -> Result<[Vec3; 6]> {
    let d = s
        .surface
        .with_evaluator(|e| evaluate_2nd_derivatives(k, e, uv, Side::Left, Side::Left))?;
    Ok([d.point, d.du, d.dv, d.duv, d.duu, d.dvv])
}

/// `SmSurface::ComputeInwardVector` of an offset surface (it evaluates the offset
/// surface).
pub fn offset_compute_inward_vector(
    k: &Kernel,
    s: &mut OffsetSurface,
    uv: Point2,
) -> Result<Vec3> {
    s.surface
        .with_evaluator(|e| compute_inward_vector(k, e, uv))
}

/// `LocalPointSolve(domain, SM_SO_MINIMIZE, point, guess, bFound, sSol)` of an offset
/// surface: the found UV point and its distance.
/// `None` when no answer was found. The solve runs on a copy of the offset (the solver
/// is borrowed shared); a base extension it makes is kept by the offset (pending, as
/// its `&self` evaluators keep one), as upstream's `const` evaluators store it.
pub fn offset_local_point_solve(
    k: &Kernel,
    s: &OffsetSurface,
    domain: &Extent2d,
    point: Point3,
    guess: Point2,
) -> Result<Option<(Point2, f64)>> {
    // SmSurface::LocalPointSolve on the offset: its evaluations dispatch to
    // SmOffsetSurface (a MINIMIZE solve runs LocalPointSolve_1)
    let surface = Surface::from(s.surface.clone());
    let r = surface.local_point_solve::<NoObject>(
        k,
        domain,
        SolverOperation::Minimize,
        point,
        guess,
    )?;
    // (upstream solves on the offset itself: it keeps an extension the solve made)
    if let SurfaceKind::OffsetSurface(o) = surface.kind() {
        s.surface.keep_extension_made_by(o);
    }
    if !r.found {
        return Ok(None);
    }
    let start = &r.solution.start;
    Ok(Some((
        Point2::new(start.param(0)?, start.param(1)?),
        start.solution_value,
    )))
}

/// `GlobalPointSolve(domain, SM_SO_MINIMIZE, point, SM_EFF_ZERO_SQ, NULL, SM_SR_SINGLE,
/// ..)` of a base surface: the UV points of the solutions. `owner` is the B-rep and
/// face owning the surface (a face's surface, `SurfaceId::Face`), whose trim test the
/// fast drop runs (`pFace->PointClassify`, making the face's trimmed cache when it has
/// none).
pub fn surface_global_point_solve(
    k: &Kernel,
    s: &Surface,
    owner: Option<(&mut Brep, FaceId)>,
    domain: &Extent2d,
    point: Point3,
    tol: f64,
) -> Result<Vec<Point2>> {
    let starts = match owner {
        Some((b, f)) => crate::intersect::point_class::live_owned_surface_global_point_solve(
            k,
            s,
            b,
            f,
            domain,
            SolverOperation::Minimize,
            point,
            tol,
            SolutionRequested::Single,
        )?,
        None => crate::surface::surface::p4::global_point_solve_starts(
            k,
            s,
            domain,
            SolverOperation::Minimize,
            point,
            tol,
            SolutionRequested::Single,
        )?,
    };
    starts
        .iter()
        .map(|e| Ok(Point2::new(e.param(0)?, e.param(1)?)))
        .collect()
}

/// The single 3D surface foot among `sols`, collapsing multiple UV solutions that represent the
/// same point on a periodic seam of `surface` (parameters differing only by full periods of
/// `domain` in periodic directions, evaluating to the same 3D point within [`EFF_ZERO`]).
/// Returns `Ok(None)` when `sols` is empty or contains genuinely distinct 3D feet.
///
/// # Errors
/// Those of [`Surface::evaluate_point`].
pub fn unique_surface_foot(
    k: &Kernel,
    surface: &Surface,
    periodic: [i32; 2],
    domain: &Extent2d,
    sols: &[Point2],
) -> Result<Option<Point2>> {
    let Some((&first, rest)) = sols.split_first() else {
        return Ok(None);
    };
    if rest.is_empty() {
        return Ok(Some(first));
    }
    if periodic[0] == 0 && periodic[1] == 0 {
        return Ok(None);
    }
    let du = domain.max().x - domain.min().x;
    let dv = domain.max().y - domain.min().y;
    let u_periodic = periodic[0] != 0 && du.is_finite() && du > 0.0;
    let v_periodic = periodic[1] != 0 && dv.is_finite() && dv > 0.0;
    let u_tol = crate::math::EFF_ZERO * (1.0 + du.abs());
    let v_tol = crate::math::EFF_ZERO * (1.0 + dv.abs());
    let p0 = surface.evaluate_point(k, first)?;
    for &s in rest {
        let dx = (s.x - first.x).abs();
        let dy = (s.y - first.y).abs();
        let u_same = dx <= crate::math::EFF_ZERO || (u_periodic && (dx - du).abs() <= u_tol);
        let v_same = dy <= crate::math::EFF_ZERO || (v_periodic && (dy - dv).abs() <= v_tol);
        let dist = surface.evaluate_point(k, s)?.distance(p0);
        if !u_same || !v_same || !dist.is_finite() || dist > crate::math::EFF_ZERO {
            return Ok(None);
        }
    }
    Ok(Some(first))
}

/// The B-rep and face owning a base surface: `GetOwner()` of a face's surface.
pub fn face_owner(brep: Option<&mut Brep>, base: SurfaceId) -> Option<(&mut Brep, FaceId)> {
    match (brep, base) {
        (Some(b), SurfaceId::Face(f)) => Some((b, f)),
        _ => None,
    }
}

// ---- shared argument records ----------------------------------------------------------

/// The arguments `LoadJacobian` reads besides the solver (`crX`, the identities of
/// `rpSurface1` / `rpSurface2` and their offsets into `crX`).
#[derive(Debug, Clone, Copy)]
pub struct JacobianLoad<'a> {
    /// `lRailIndex`: the rail of the first surface (0 or 1).
    pub rail_index: usize,
    /// `rpSurface1->GetBaseSurface()`: `None` for a `NULL` `rpSurface1`.
    pub surface1: Option<SurfaceId>,
    /// `rlSurf1Offset`: index of `rpSurface1`'s UV point in `crX`.
    pub surf1_offset: usize,
    /// `rpSurface2->GetBaseSurface()`: `None` for a `NULL` `rpSurface2`.
    pub surface2: Option<SurfaceId>,
    /// `rlSurf2Offset`: index of `rpSurface2`'s UV point in `crX`.
    pub surf2_offset: usize,
    /// `crX`: the current solution.
    pub x: &'a [f64],
}

/// The outputs of `LoadInitialValues` besides the arrays it updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InitialValues {
    /// `rpSurface2`: the rail whose offset surface is the second surface
    /// (`GetSurface(1 - lRailIndex)`).
    pub surface2_rail: usize,
    /// `rlSurface2Index`: index of the second surface's UV point in `rGuessT`.
    pub surface2_index: usize,
}

pub fn x_at(x: &[f64], i: usize, op: &'static str) -> Result<f64> {
    x.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(op, "crX index out of range"))
}

pub fn set_f(f: &mut [f64], i: usize, v: f64, op: &'static str) -> Result<()> {
    let slot = f
        .get_mut(i)
        .ok_or_else(|| SolidError::invalid_input(op, "rF index out of range"))?;
    *slot = v;
    Ok(())
}

pub fn get_f(f: &[f64], i: usize, op: &'static str) -> Result<f64> {
    f.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(op, "rF index out of range"))
}

pub fn set_j(j: &mut Matrix, row: usize, col: usize, v: f64, op: &'static str) -> Result<()> {
    j.set_at(row, col, v)
        .map_err(|_| SolidError::invalid_input(op, "Jacobian index out of range"))
}

pub fn checked_add(a: usize, b: usize, op: &'static str) -> Result<usize> {
    a.checked_add(b)
        .ok_or_else(|| SolidError::invalid_input(op, "index overflow"))
}

/// The `crX` offsets of the two surfaces' UV points (the index logic shared by both
/// `LoadJacobian`s): `lSurf1Off`, then `lSurf2Off`, advancing `rlNumParameters` as
/// upstream. `base` are `GetSurface(0)` and `GetSurface(1)`'s base identities.
pub fn surface_offset(
    num_parameters: &mut usize,
    load: &JacobianLoad<'_>,
    rail: usize,
    base: SurfaceId,
    op: &'static str,
) -> Result<usize> {
    let mut off = *num_parameters;
    *num_parameters = checked_add(*num_parameters, 2, op)?;
    // rail 0's surface is surface 1 for lRailIndex 0, surface 2 for lRailIndex 1;
    // rail 1's the other way round
    let (first, second) = if rail == 0 {
        (
            (0, load.surface1, load.surf1_offset),
            (1, load.surface2, load.surf2_offset),
        )
    } else {
        (
            (1, load.surface1, load.surf1_offset),
            (0, load.surface2, load.surf2_offset),
        )
    };
    for (rail_index, surface, offset) in [first, second] {
        if load.rail_index == rail_index && surface == Some(base) {
            off = offset;
            *num_parameters -= 2;
        }
    }
    Ok(off)
}

/// The shared body of both `LoadInitialValues` up to the rail-specific guess: the
/// guessed UV points, the normals of both base surfaces there, the plane of the
/// cross section and the solver domains (the second one extended).
pub struct InitialSetup {
    pub surface2_rail: usize,
    pub uv1: Point2,
    pub uv2: Point2,
    pub normal1: Vec3,
    pub normal2: Vec3,
    pub plane_orig: Point3,
    pub plane_normal: Vec3,
    pub domain1: Extent2d,
    pub domain2: Extent2d,
}

/// The shared tail of both `LoadInitialValues`: the intervals and periodicities of
/// the second surface's UV point, and the final guesses.
#[allow(clippy::too_many_arguments)]
pub fn store_initial_values(
    surface1_index: usize,
    surface2_rail: usize,
    domain2: &Extent2d,
    uv1: Point2,
    uv2: Point2,
    intervals: &mut ExtentNd,
    periodicities: &mut Vec<bool>,
    guess_t: &mut Vec<f64>,
    op: &'static str,
) -> Result<InitialValues> {
    let n = guess_t.len();
    let range = || SolidError::invalid_input(op, "rIntervals index out of range");
    *intervals.get_mut(n).ok_or_else(range)? =
        Extent1d::from_min_max(domain2.min().x, domain2.max().x);
    *intervals
        .get_mut(checked_add(n, 1, op)?)
        .ok_or_else(range)? = Extent1d::from_min_max(domain2.min().y, domain2.max().y);

    periodicities.push(false);
    periodicities.push(false);

    let surface2_index = guess_t.len();
    set_f(guess_t, surface1_index, uv1.x, op)?;
    set_f(guess_t, checked_add(surface1_index, 1, op)?, uv1.y, op)?;

    guess_t.push(uv2.x);
    guess_t.push(uv2.y);

    Ok(InitialValues {
        surface2_rail,
        surface2_index,
    })
}

/// `pBase->DropVectors(uv, TRUE, TRUE, 1, &v, &delta)`: the UV step of `v`.
pub fn drop_vector(k: &Kernel, base: &Surface, uv: Point2, v: Vec3, op: &'static str) -> Result<Vec2> {
    drop_vectors_at(k, base, uv, Side::Left, Side::Left, &[v])?
        .first()
        .copied()
        .ok_or_else(|| defect(op, "drop_vectors returns one step for each vector it drops"))
}

// ---- SmEiffelTowerCrossSectionFSG -----------------------------------------------------

/// The surface generator of fillets with an "Eiffel tower" cross section
/// (`SmEiffelTowerCrossSectionFSG`): two circular arcs per cross section.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct EiffelTowerCrossSectionFsg;

/// The cross section of `CreateSurface` at one rail parameter: `p1`, `p2` the fillet
/// point's surface positions, `s1`, `s2` the rail points.
pub fn cross_section(
    k: &Kernel,
    p1: Point3,
    p2: Point3,
    s1: Point3,
    s2: Point3,
    approx_tol_3d: f64,
) -> Result<BSplineCurve> {
    const OP: &str = OP_CREATE;
    if s1.distance(s2) < approx_tol_3d {
        // Create Point curve
        return BSplineCurve::create_point_curve(p1); /* parameterized from 0 to 1 */
    }

    let v = s2 - s1;
    let v1 = s1 - p1;
    let z_vec = v1.cross(v);
    let radius = v1.length();
    // (status ignored upstream)
    let z_vec = z_vec.unitize_or_z();

    // Project sP2 onto plane with normal sZVec
    let p2 = p2.project_point_to_plane(p1, z_vec);
    let v3 = p2 - p1;
    let angle = z_vec.ccw_angle_between(v1, v3)?;

    let v1 = v1.unitize()?;
    let y_vec = z_vec.cross(v1);
    let mut placement = Axis2Placement::default();
    placement.set_canonical(p1, v1, y_vec)?;
    let mut cross_section = BSplineCurve::create_circle_segment(
        3,
        &placement,
        radius,
        0.0,
        angle * 180.0 / PI,
        NurbCircleParam::Quadratic,
    )?;

    // Will try to make the second arc begin with
    // the end point of the first arc
    let ivl = cross_section.natural_interval();
    let p3 = cross_section.evaluate_point(ivl.max())?;
    let vec_p3s2 = s2 - p3;
    let mid_p3s2 = (s2 + p3) / 2.0;
    let bisector = z_vec.cross(vec_p3s2).unitize()?;

    let points =
        segment_segment_intersect(p3, p1, mid_p3s2, mid_p3s2 + bisector * radius, ANALYTIC_TOL)?;
    let [p2] = *points.as_slice() else {
        return Err(SolidError::blend_trace(
            OP,
            TraceFailure::BisectorMissesSegment {
                solutions: points.len(),
            },
        ));
    };
    let v2 = s2 - p2;
    let v3 = p3 - p2;
    // Compute center of the arc #2
    let radius2 = v3.length();

    let angle2 = z_vec.ccw_angle_between(v3, v2)?;
    if angle2 > EFF_ZERO_SQRT {
        let y_vec = z_vec.cross(v3).unitize()?;
        let v3 = v3.unitize()?;
        let mut placement2 = Axis2Placement::default();
        placement2.set_canonical(p2, v3, y_vec)?;
        let mut arc2 = BSplineCurve::create_circle_segment(
            3,
            &placement2,
            radius2,
            0.0,
            angle2 * 180.0 / PI,
            NurbCircleParam::Quadratic,
        )?;
        // Join pCrossSection with pArc2
        cross_section.join_with(k, true, &mut arc2, false, None)?;
    }
    Ok(cross_section)
}

impl EiffelTowerCrossSectionFsg {
    /// `SmEiffelTowerCrossSectionFSG()`.
    #[must_use]
    pub const fn new() -> Self {
        Self
    }

    /// `CreateSurface`: the fillet surface through one "Eiffel tower" cross section
    /// per unique knot of `rail1` (an arc about the first fillet point from the
    /// `rail1` point towards the second fillet point, joined with an arc ending at the
    /// `rail2` point; a point curve where the rails meet within `approx_tol_3d`): a
    /// ruled surface between the end cross sections when both rails are parallel
    /// lines, a surface of revolution of the first one when both rails are arcs,
    /// else a skin through all of them along both rails with extrusion
    /// cross-boundary derivative surfaces at its ends (the rails get a knot inserted
    /// in their first and last spans). The ruled and revolved surfaces are
    /// reparameterised to the rail's interval by `[0, 1]`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the rails' unique knot counts differ from each other or from the
    /// fillet point count, or the second arc's centre is not found; those of the
    /// curve and surface constructions; [`SolidError::Unported`] from the skinning.
    pub fn create_surface(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        rail1: &mut BSplineCurve,
        rail2: &mut BSplineCurve,
        fillet_points: &[TsectPnt],
    ) -> Result<BSplineSurface> {
        const OP: &str = OP_CREATE;
        let need_g1_continuity = true;

        let knots = rail1.knots(None)?.0;
        let knots2 = rail2.knots(None)?.0;
        let totals_cross_sections = knots.len();
        if totals_cross_sections != knots2.len() || totals_cross_sections != fillet_points.len() {
            // Curves not compatible: the caller's rails and points
            return Err(SolidError::blend_trace(
                OP,
                TraceFailure::CrossSectionsIncompatible {
                    rail1_knots: totals_cross_sections,
                    rail2_knots: knots2.len(),
                    sections: fillet_points.len(),
                },
            ));
        }

        let mut cross_sections: Vec<BSplineCurve> = Vec::new();
        let mut parameters_of_cross_sections: Vec<f64> = Vec::new();

        for (&t, tsp) in knots.iter().zip(fillet_points) {
            parameters_of_cross_sections.push(t);
            let p1 = tsp.srf_pos(SrfIndex::First);
            let p2 = tsp.srf_pos(SrfIndex::Second);
            let s1 = rail1.evaluate_point(t)?;
            let s2 = rail2.evaluate_point(t)?;
            cross_sections.push(cross_section(k, p1, p2, s1, s2, approx_tol_3d)?);
        }

        let mut sweep = false;
        if let Some((_, line_vector)) = rail1.is_line(ANALYTIC_SAMPLES, ANALYTIC_TOL)? {
            if let Some((_, line_vector2)) = rail2.is_line(ANALYTIC_SAMPLES, ANALYTIC_TOL)? {
                let angle = line_vector2.angle_between(line_vector)?;
                if angle < EFF_ZERO_SQRT {
                    sweep = true;
                }
            }
        }

        let (Some(first), Some(last)) = (cross_sections.first(), cross_sections.last()) else {
            return Err(defect(
                OP,
                "a B-spline rail has at least one knot, and one cross section is built at each",
            ));
        };

        if sweep {
            // Create linear sweep surface
            let mut fillet_surface =
                BSplineSurface::create_ruled_surface(first, last, SurfParamType::U)?;
            let ivl = rail1.natural_interval();
            let domain =
                Extent2d::from_points(Point2::new(ivl.min(), 0.0), Point2::new(ivl.max(), 1.0));
            fillet_surface.reparameterize(&domain)?;
            if crate::blend::fillet_standard_solver::p1::rails_match_surface_iso_v(
                &fillet_surface,
                rail1,
                rail2,
                approx_tol_3d,
            )? {
                return Ok(fillet_surface);
            }
        }

        // See if we can create a surface of revolution
        let is_arc = |c: &BSplineCurve| {
            is_arc_base(
                k,
                c,
                |c, tol| c.is_degenerate(k, tol, None),
                ANALYTIC_SAMPLES,
                ANALYTIC_TOL,
            )
        };
        if let Some((ref_frame, _radius, _start_ang, end_ang)) = is_arc(rail1)? {
            if is_arc(rail2)?.is_some() {
                // Create surface of revolution
                let mut fillet_surface = BSplineSurface::create_surf_of_revolution(
                    k,
                    first,
                    ref_frame.origin(),
                    ref_frame.z_axis(),
                    end_ang,
                    false,
                    None,
                )?;
                let ivl = rail1.natural_interval();
                let domain =
                    Extent2d::from_points(Point2::new(ivl.min(), 0.0), Point2::new(ivl.max(), 1.0));
                fillet_surface.reparameterize(&domain)?;
                if crate::blend::fillet_standard_solver::p1::rails_match_surface_iso_v(
                    &fillet_surface,
                    rail1,
                    rail2,
                    approx_tol_3d,
                )? {
                    return Ok(fillet_surface);
                }
            }
        }

        // Create skinned surface
        let mut deriv_surfs: [Option<SurfOfExtrusion>; 2] = [None, None];
        if need_g1_continuity {
            let ivl = rail1.natural_interval();
            for (i, slot) in deriv_surfs.iter_mut().enumerate() {
                // We need to provide cross-boundary derivative surface
                // for skinned-surface creation.
                // Create extrusion surface using end cross-section
                // curve and the tangent vector of centerline.
                // NOTE: Will work ONLY with constant-radius filleting.
                let (gen_curve, t) = if i == 1 {
                    (last, ivl.max())
                } else {
                    (first, ivl.min())
                };
                let pv = rail1.evaluate(t, 1, true, false)?;
                let tangent = pv
                    .get(1)
                    .copied()
                    .ok_or_else(|| defect(OP, ONE_DERIVATIVE))?;
                let gen_curve = gen_curve.copy();
                let crv_ivl = gen_curve.natural_interval();
                let mut surf =
                    SurfOfExtrusion::create_canonical(k, Curve::from(gen_curve), tangent)?;
                let uv_min = Point2::new(crv_ivl.min(), 0.0);
                let uv_max = Point2::new(crv_ivl.max(), 1.0);
                // (status ignored upstream)
                // fork 66b02de passes this on (SER)
                surf.adjust_step_uv_domain(k, &Extent2d::from_points(uv_min, uv_max))?;
                *slot = Some(surf);
            }
            // (statuses ignored upstream)
            // fork 66b02de passes this on (SER)
            let knots_local = rail1.knots(None)?.0;
            let knot = |i: usize| {
                knots_local
                    .get(i)
                    .copied()
                    .ok_or_else(|| SolidError::invalid_input(OP, "rail has fewer than 2 knots"))
            };
            let n = knots_local.len();
            if n < 2 {
                return Err(SolidError::invalid_input(OP, "rail has fewer than 2 knots"));
            }
            let start_knot_mid = (knot(0)? + knot(1)?) / 2.0;
            // fork 66b02de passes this on (SER)
            rail1.insert_one_knot(start_knot_mid, 1)?;
            // fork 66b02de passes this on (SER)
            rail2.insert_one_knot(start_knot_mid, 1)?;
            let end_knot_mid = (knot(n - 2)? + knot(n - 1)?) / 2.0;
            // fork 66b02de passes this on (SER)
            rail1.insert_one_knot(end_knot_mid, 1)?;
            // fork 66b02de passes this on (SER)
            rail2.insert_one_knot(end_knot_mid, 1)?;
        }
        let [d0, d1] = &deriv_surfs;
        let opts = SkinnedSurfaceOptions {
            synchronized: false,
            cross_section_surf_param: SurfParamType::U,
            approx_tol: approx_tol_3d,
            rail1: Some(rail1),
            rail2: Some(rail2),
            rail1_used_as_spine_curve: false,
            intersections_with_rails: Some(&parameters_of_cross_sections),
            deriv_surfs: Some([
                d0.as_ref().map(SurfOfExtrusion::base),
                d1.as_ref().map(SurfOfExtrusion::base),
            ]),
            degree: 3,
            section_params: None,
            homogeneous_spacing: false,
        };
        BSplineSurface::create_skinned_surface(k, &cross_sections, opts)
    }
}
