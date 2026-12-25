// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p3` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::labels;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::{Extent2d, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::{
    BoundaryHandler, EvalNFunctions, LocalSolveNd, TerminationReason,
};
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::SmallTopoType;
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::math::{
    max2, max3, min2, rad_to_deg, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ,
    EFF_ZERO_SQRT,
};
use crate::nurbs::b_spline_surface::LocationType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use std::sync::Mutex;

use super::fold_certificate::{FoldCertificate, NotProvedReason};
use super::p1::evaluate_normal_section as smsurf_evaluate_normal_section;
use super::p1::MAX_STEP_RATIO;
use super::p2::evaluate_geometric as smsurf_evaluate_geometric;
use super::p2::GeometricProperties;
use super::p4::NoObject;

pub const OP_FIND_PS_NORMAL: &str = "surface::surface::p3::FindPsNormalEnfo::evaluate";
pub const OP_SSS_INTERSECT: &str = "surface::surface::p3::SssIntersectEnfo::evaluate";
pub const OP_LOCAL_SOLVE: &str = "surface::surface::p3::Surface::local_surface_solve";
pub const OP_PVV: &str = "surface::surface::p3::evaluate_pvv";

/// `lSmpCnt` of `GetSingularities`: the samples along a natural boundary.
pub const SMP_CNT: usize = 5;
/// `lNumSamples` of `CoverCoincidentSurface`: the grid is `6 x 6` points.
pub const NUM_SAMPLES: usize = 6;
/// `lNumBdrySamples` of `CoverCoincidentSurface`: the samples along each boundary.
pub const NUM_BDRY_SAMPLES: usize = 15;
/// `lNumFoldSamples` of the fork's `CoverCoincidentSurface`: the `21 x 21` grid over the
/// extended domain whose normals must not turn back, nor vanish past the natural domain.
pub const NUM_FOLD_SAMPLES: usize = 21;
/// `lNumFoldSamples - 1.0`: the grid's step in fractions of the domain.
pub const NUM_FOLD_SAMPLES_DENOM: f64 = (NUM_FOLD_SAMPLES - 1) as f64;

/// `Side` of an upstream `bFromLeft` flag.
pub const fn side(from_left: bool) -> Side {
    if from_left {
        Side::Left
    } else {
        Side::Right
    }
}

/// The unit normal, the tangent-plane direction and the curvature of a normal section
/// ([`Surface::evaluate_normal_section`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceNormalSection {
    /// `rTangentPlaneDirection`: the unit vector in the direction projected into the
    /// tangent plane.
    pub tangent: Vec3,
    /// `rdCurvatureValue`: the curvature of the theoretical surface curve with that
    /// tangent.
    pub curvature: f64,
    /// `rSurfaceNormalVector`: the unit surface normal.
    pub normal: Vec3,
}

/// The singular sides of a surface ([`Surface::get_singularities`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Singularities {
    /// The return value: an or of `SS_UMIN`, `SS_VMIN`, `SS_UMAX`, `SS_VMAX` for the
    /// sides within `SM_EFF_ZERO` of being a pole.
    pub singular: u32,
    /// `plApproxSingularities`: the sides whose sample points are within the
    /// approximation tolerance of one another.
    pub approx_singular: u32,
    /// `pPolePoints`: `[UMin, VMin, UMax, VMax]`, undefined for a side that is not
    /// (approximately) singular; `None` when not asked for.
    pub pole_points: Option<[Point3; 4]>,
    /// `pPoleNormals`: as `pole_points`, the normals.
    pub pole_normals: Option<[Vec3; 4]>,
}

/// The result of [`Surface::cover_coincident_surface_deferring_trims`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoverCoincident {
    /// `rbSuccess`: the other surface fits inside this one.
    pub success: bool,
    /// `rdMaxDist`: the maximum distance found (`SM_BIG_DOUBLE` when not successful).
    pub max_dist: f64,
    /// `pOptCoveredSTEPDomain`: the covered subset in this surface's STEP parameters,
    /// valid when `success`.
    pub covered_step_domain: Option<Extent2d>,
    /// The face owning this surface whose `SmFace::RemoveUVTrimCurves` upstream runs at
    /// the end of a successful call: the caller holding the B-rep runs it
    /// (`topology::face::p1::remove_uv_trim_curves`) right after the call. `None` on
    /// failure and for a surface no face owns.
    pub remove_uv_trim_curves_of: Option<ObjectRef>,
    /// Why the cover failed when the continuation it would merge onto is not one sheet
    /// (WR-407); `None` on success and on every other failure.
    pub fold: Option<ContinuationFold>,
}

/// The witness that the continuation of a B-spline-based surface past its natural
/// domain folds over the domain a cover would merge onto (WR-407), found on the
/// `21 x 21` grid over that domain. The points are in the surface's STEP parameters. `uv`
/// is the later sample in grid order (u major, then v) and `neighbour` the sample it was
/// compared with: the one before it along its grid row or column, past any sample whose
/// normal has no direction (no longer than its rounding bound).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ContinuationFold {
    /// The unit normals at `uv` and `neighbour` turn back: their dot product `dot` is not
    /// positive.
    TurnsBack {
        /// The later sample.
        uv: Point2,
        /// The sample compared with it.
        neighbour: Point2,
        /// The dot product of the two unit normals.
        dot: f64,
    },
    /// At `uv`, outside the surface's natural domain, the normal vanishes: its length
    /// `length` is not above `cutoff`, `SM_EFF_ZERO_SQRT` times the length of the normal
    /// at the centre of the natural domain, or not above its own rounding bound `noise`. The
    /// continuation may run into a degenerate point (a pole or a cusp) there; the
    /// refusal is conservative and also catches a sample just past one of the surface's
    /// own degenerate edges.
    Vanishes {
        /// The sample.
        uv: Point2,
        /// The length of the normal there.
        length: f64,
        /// The fork's cut-off.
        cutoff: f64,
        /// The rounding bound of the normal there (`2 γ_4 |Du| |Dv|`).
        noise: f64,
    },
    /// The first derivatives could not be evaluated at `uv` (or at the centre of the
    /// natural domain, for the cut-off of [`ContinuationFold::Vanishes`]), or the normal
    /// at `uv` is not finite.
    NotEvaluated {
        /// The sample.
        uv: Point2,
    },
    /// No sample witnesses a fold, but the continuation could not be proved free of
    /// folds near `uv` ([`super::fold_certificate::certify_no_fold`]): `reason` says
    /// what was not proved. Sampling alone cannot accept a cover: a fold can lie between
    /// samples.
    NotCertified {
        /// The centre of the piece that failed (or of the merge domain).
        uv: Point2,
        /// What was not proved.
        reason: NotProvedReason,
    },
}

/// A two-surface local solution ([`Surface::local_surface_solve`] and
/// [`Surface::local_plane_surface_intersect`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalSurfaceSolution {
    /// `m_dSolutionValue`: the distance between the surface points (signed for a signed
    /// directed minimize).
    pub distance: f64,
    /// The parameter on this surface.
    pub uv: Point2,
    /// The parameter on the other surface.
    pub other_uv: Point2,
}

/// The solution of [`Surface::local_surface_surface_intersect`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalSssSolution {
    /// `m_dSolutionValue`: the maximum distance between the surface points.
    pub distance: f64,
    /// The parameter on the first surface.
    pub uv1: Point2,
    /// The parameter on the second surface.
    pub uv2: Point2,
    /// The parameter on the third surface.
    pub uv3: Point2,
}

/// Bounds of 2-D parameter domains as the intervals of a Newton problem.
pub fn domain_intervals(domains: &[&Extent2d], extra: Option<Extent1d>) -> ExtentNd {
    let mut intervals = ExtentNd::new(domains.len() * 2 + usize::from(extra.is_some()));
    let mut at = 0;
    for domain in domains {
        for ivl in [
            Extent1d::from_min_max(domain.min().x, domain.max().x),
            Extent1d::from_min_max(domain.min().y, domain.max().y),
        ] {
            if let Some(slot) = intervals.get_mut(at) {
                *slot = ivl;
            }
            at += 1;
        }
    }
    if let Some(ivl) = extra {
        if let Some(slot) = intervals.get_mut(at) {
            *slot = ivl;
        }
    }
    intervals
}

/// Entry `i` of a solution vector.
fn nth(v: &[f64], i: usize, op: &'static str) -> Result<f64> {
    v.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(op, "solution vector too short"))
}

/// The parameter pair at entries `i` and `i + 1` of a solution vector.
pub fn uv_at(v: &[f64], i: usize, op: &'static str) -> Result<Point2> {
    Ok(Point2::new(nth(v, i, op)?, nth(v, i + 1, op)?))
}

/// Whether two surface evaluations (matrices with two derivatives) match in position,
/// normal and the normal curvatures in the directions of the first surface's first
/// derivatives (`smsurf_CheckShapeMatch`) and, not upstream (#19957), in the direction
/// between them, so that the whole second fundamental form is compared.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` (zero-length vector) for a vanishing normal; those of the
/// normal section evaluations (passed on as the fork, WR-663).
pub fn check_shape_match(
    pvv0: &mut [[Vec3; 3]; 3],
    pvv1: &mut [[Vec3; 3]; 3],
    this_xsect_tol_3d: f64,
    ang_tol_rad: f64,
) -> Result<bool> {
    let p00 = pvv0[0][0];
    let p10 = pvv0[1][0];
    let p01 = pvv0[0][1];
    let q00 = pvv1[0][0];
    let q10 = pvv1[1][0];
    let q01 = pvv1[0][1];

    // Check positions first (order 0).
    if !p00.closer_than(this_xsect_tol_3d, q00) {
        return Ok(false);
    }

    // Next check normals (order 1).
    let norm0 = p10.cross(p01).unitize()?;
    let norm1 = q10.cross(q01).unitize()?;

    if !norm1.is_parallel_to(norm0, rad_to_deg(ang_tol_rad)) {
        return Ok(false);
    }

    // Now check 2nd-order shape: use normal curvatures in two directions.  Normal
    // curvature is signed, postitive in the direction of the surface parametric normal.
    // Those could be opposite, so:
    let flip = if norm0.dot(norm1) > 0.0 { 1.0 } else { -1.0 };

    // Use 1st derivs of first srf as directions.
    let dir1 = p01;
    let dir2 = p10;

    // upstream ignores the statuses of the section evaluations; the fork passes them on
    // (WR-663, tangency-labs/smlib 21dcf69)
    let kappa0 = smsurf_evaluate_normal_section(pvv0, dir1)?.1;
    let kappa1 = smsurf_evaluate_normal_section(pvv1, dir1)?.1;
    if (flip * kappa0 - kappa1).abs() > ang_tol_rad {
        return Ok(false);
    }

    let kappa0 = smsurf_evaluate_normal_section(pvv0, dir2)?.1;
    let kappa1 = smsurf_evaluate_normal_section(pvv1, dir2)?.1;
    if (flip * kappa0 - kappa1).abs() > ang_tol_rad {
        return Ok(false);
    }

    // Not upstream (#19957): and in a third direction, between the two. The normal
    // curvature is a quadratic form in the direction (Euler's theorem), with three
    // coefficients; two directions fix only two of them, and surfaces that differ only
    // in the third (twist) pass. Two saddles z = c x y and z = -c x y touching at the
    // origin both have zero normal curvature along x and y: in the diagonal they have
    // c and -c.
    // This test is written to accept, so that a NaN curvature does not match.
    let dir3 = dir1.unitize()? + dir2.unitize()?;
    let kappa0 = smsurf_evaluate_normal_section(pvv0, dir3)?.1;
    let kappa1 = smsurf_evaluate_normal_section(pvv1, dir3)?.1;
    Ok((flip * kappa0 - kappa1).abs() <= ang_tol_rad)
}

/// The most results a [`SingularitiesMemo`] keeps: a surface is searched with and without
/// its face's tolerance, with and without its pole data.
pub const SINGULARITIES_MEMO_ENTRIES: usize = 4;

/// A tangent with its near-zero components forced to zero (prevents matrix inversions
/// of non-invertible matrices).
pub fn snap_tangent(v: Vec3) -> Vec3 {
    let snap = |c: f64| if c.abs() < EFF_ZERO { 0.0 } else { c };
    Vec3::new(snap(v.x), snap(v.y), snap(v.z))
}

/// Not upstream: the drop at a pole of a surface in `CoverCoincidentSurface`. A pole is one
/// point for every u, so the drop fixes only its v; its u is the previous drop's
/// (`guess`), which keeps the walk along the other surface's boundary continuous through the
/// pole. Upstream refuses every drop at a pole (`sm_CheckSeamDrop`), so two faces of one
/// sphere that both reach its pole (a hemispherical cap split along a meridian) could not
/// cover each other.
pub fn pole_drop(drop: Point2, guess: Point2) -> Point2 {
    Point2::new(guess.x, drop.y)
}

/// Not upstream: adds a drop of `CoverCoincidentSurface` to the domain it covers. A drop at a
/// pole adds only its v (to `pole_v`), its u being any ([`pole_drop`]).
pub fn add_drop(domain: &mut Extent2d, pole_v: &mut Extent1d, drop: Point2, at_pole: bool) {
    if at_pole {
        pole_v.add_value(drop.y);
    } else {
        domain.add_point(drop);
    }
}

/// Not upstream: `domain` grown in v to the poles in `pole_v` ([`add_drop`]); unchanged when
/// no drop reached a pole, or when only poles were reached (no u to keep).
pub fn with_pole_v(domain: Extent2d, pole_v: &Extent1d) -> Extent2d {
    if pole_v.has_negative_length() || domain.min().x > domain.max().x {
        return domain;
    }
    Extent2d::from_bounds(
        domain.min().x,
        min2(domain.min().y, pole_v.min()),
        domain.max().x,
        max2(domain.max().y, pole_v.max()),
    )
}
