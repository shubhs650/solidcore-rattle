// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p7::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::eval::collapse::certified_partials;
use crate::eval::spline::EvalSurface;
use crate::geom::certified;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent1d::ExtentNd;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::{
    evaluate_curve_continuity, frenet_from_derivatives, ContinuityType, CurveEval,
};
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolveRequest;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::{Planar, PseudoBox};
use crate::geom::solution_array::{Solution, SolutionArray, SolutionEnd, SolutionObject};
use crate::geom::tol::scaled_zero;
use crate::geom::tree::{AuxDataType, Tree};
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::kernel::Kernel;
use crate::math::{
    max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, LocationType, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface_cache::{SolveModes, SurfaceCache};
use crate::topology::BrepId;

use super::p1::is_node_valid;
use super::p1::OperandDomain;
use super::p1::SolveOperands;
use super::p2::derivative_limit;
use super::p2::drop_vectors;
use super::p2::normal_limit;
use super::{Surface, SurfaceKind};

impl Surface {

    /// The B-rep of the face this surface belongs to (`GetBrep`): `None` for a surface
    /// no face owns.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::face`]; [`SolidError::Unported`] for a surface with a face
    /// (`SmFace::GetBrep`).
    pub fn brep(&self) -> Result<Option<BrepId>> {
        if self.face()?.is_none() {
            return Ok(None);
        }
        // UNPORTED(topology.face_p4): SmFace::GetBrep
        // Proof (unreachable): no library caller; a surface's owner is an `ObjectRef`
        // key, which cannot reach the face's arena. Code holding the face holds its
        // `Brep` (the arena is the B-rep), so it never asks the surface.
        Err(SolidError::unported("SmFace::GetBrep", "topology.face_p4"))
    }
}
