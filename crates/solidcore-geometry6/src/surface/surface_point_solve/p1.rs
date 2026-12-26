// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::p1::*;
pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p1::*;

use super::cell_index::{self, CellHit, CellIndex, Net};
use crate::curve::curve::Curve;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, vec_lin_comb_two_vectors};
use crate::geom::geom_utility::p2::{triangle_point_distance, ContinuityType};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::CPoint;
use crate::surface::surface::p7::chained;
use crate::surface::surface::{Surface, SurfaceKind};

// ---- SmSurfacePointSolver ---------------------------------------------------------------

/// The data common to a surface-point solve (`SmSurfacePointSolver`): the surface, its
/// domain, the test point, the operation and the tolerances.
///
/// The allowed operations are [`SolverOperation::Minimize`],
/// [`SolverOperation::Normalize`], [`SolverOperation::Intersect`] and (partly)
/// [`SolverOperation::Maximize`] and [`SolverOperation::Signed3dDirectedMaximize`].
#[derive(Debug, Clone)]
pub struct SurfacePointSolver<'s> {
    /// `m_pSrf` (not owned).
    pub surface: &'s Surface,
    /// `m_sDomain`.
    pub domain: Extent2d,
    /// `m_sTestPt`.
    pub test_pt: Point3,
    /// `m_sDirVec`: for the directed operation.
    pub dir_vec: Vec3,
    /// `m_eSolverOp`.
    pub solver_op: SolverOperation,
    /// `m_pBSplSrf`: the surface as a B-spline with a NURB, if it is one.
    pub b_spline: Option<&'s BSplineSurface>,
    /// `m_dTightTol`.
    pub tight_tol: f64,
    /// `m_dLooseTol`.
    pub loose_tol: f64,
    /// `cpdOptTargetDistance` (`NotUsed` upstream; bounds the answer, #20438).
    pub target_distance: Option<f64>,
}

impl<'s> SurfacePointSolver<'s> {

    /// The surface (`SurfacePtr`).
    #[must_use]
    pub const fn surface(&self) -> &'s Surface {
        self.surface
    }

    /// The test point (`TestPoint`).
    #[must_use]
    pub const fn test_point(&self) -> Point3 {
        self.test_pt
    }

    /// The UV domain (`Domain`).
    #[must_use]
    pub const fn domain(&self) -> &Extent2d {
        &self.domain
    }

    /// The operation (`SolverOp`).
    #[must_use]
    pub const fn solver_op(&self) -> SolverOperation {
        self.solver_op
    }

    /// The tight tolerance (`TightTol`).
    #[must_use]
    pub const fn tight_tol(&self) -> f64 {
        self.tight_tol
    }

    /// The loose tolerance (`LooseTol`).
    #[must_use]
    pub const fn loose_tol(&self) -> f64 {
        self.loose_tol
    }

    /// The target distance the answer is bounded by (`cpdOptTargetDistance`).
    #[must_use]
    pub const fn target_distance(&self) -> Option<f64> {
        self.target_distance
    }

    /// The direction of the directed operation, zero otherwise (`m_sDirVec`).
    #[must_use]
    pub const fn dir_vec(&self) -> Vec3 {
        self.dir_vec
    }

    /// The surface as a B-spline with a NURB, if it is one (`m_pBSplSrf`).
    #[must_use]
    pub const fn b_spline(&self) -> Option<&'s BSplineSurface> {
        self.b_spline
    }

    /// `crGap` reduced to its component along the direction for the directed
    /// operation (`dDot * m_sDirVec`), else unchanged.
    pub fn directed(&self, gap: Vec3) -> Vec3 {
        if self.solver_op == SolverOperation::Signed3dDirectedMaximize {
            let dot = gap.dot(self.dir_vec);
            dot * self.dir_vec
        } else {
            gap
        }
    }
}

/// `m_pBSplSrf`: the B-spline part with a NURB, looking through one offset as upstream.
pub fn b_spline_part(surface: &Surface) -> Option<&BSplineSurface> {
    let base = match surface.kind() {
        SurfaceKind::OffsetSurface(offset) => offset.base_surface(),
        _ => surface,
    };
    match base.kind() {
        SurfaceKind::BSpline(b) => Some(b),
        SurfaceKind::ProceduralBlend(pb) => {
            let b = pb.net();
            Some(b)
        }
        SurfaceKind::BallPatch(bp) => {
            let b = bp.net();
            Some(b)
        }
        SurfaceKind::Plane(p) => Some(p.base()),
        SurfaceKind::Cone(s) => Some(s.rev().base()),
        SurfaceKind::Sphere(s) => Some(s.base().base()),
        SurfaceKind::Torus(s) => Some(s.base().base()),
        SurfaceKind::SurfOfRevolution(s) => Some(s.base()),
        SurfaceKind::SurfOfExtrusion(s) => Some(s.base()),
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => None,
    }
    .filter(|b| b.gw_nurb().is_some())
}
