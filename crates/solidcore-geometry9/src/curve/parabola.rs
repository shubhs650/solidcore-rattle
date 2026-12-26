// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::parabola` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::curve::parabola::*;
use crate::methods::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::PARABOLA_TYPE;
use crate::curve::curve::Curve;
use crate::error::curve::CurveFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::{line_line_closest_point, point_project_to_plane};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject};
use crate::geom::tol::{are_same, is_zero};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, INFINITE_PARAMETER_SQRT};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::topology::database_io::{DatabaseReader, FileType};

/// Methods of [`Parabola`] that need more than its own crate has.
pub trait ParabolaInGeometry9: Sized {
    #[allow(clippy::too_many_arguments)]
    fn global_point_solve_step(
        &mut self,
        k: &Kernel,
        owner: Option<ObjectRef>,
        interval: &Extent1d,
        operation: SolverOperation,
        test_point: Point3,
        tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<Vec<Solution<ObjectRef>>>;
}

impl ParabolaInGeometry9 for Parabola {
    /// Extrema of the distance from `test_point` to the parabola over the STEP
    /// interval `interval` (`GlobalPointSolveSTEP`): the curve is first adjusted to
    /// `interval` ([`Parabola::adjust_step_interval`]); the solutions carry STEP
    /// parameters.
    ///
    /// # Errors
    ///
    /// Those of [`Parabola::adjust_step_interval`], of `SmCurve::GlobalPointSolve`
    /// ([`Curve::global_point_solve`]) and of the evaluations.
    #[allow(clippy::too_many_arguments)]
    fn global_point_solve_step(
        &mut self,
        k: &Kernel,
        owner: Option<ObjectRef>,
        interval: &Extent1d,
        operation: SolverOperation,
        test_point: Point3,
        tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<Vec<Solution<ObjectRef>>> {
        self.adjust_step_interval(interval, owner)?;

        let center = self.position.origin();
        let z_axis = self.position.z_axis();

        // Project the point onto the plane which Ellipse is on (unused upstream)
        let _proj_point = point_project_to_plane(test_point, center, z_axis);

        let curve = Curve::from(self.clone());
        let ivl = curve.natural_interval();
        let opts = GlobalPointSolveOptions {
            target_distance,
            handle: Some(SelfHandle(ivl)),
            ..GlobalPointSolveOptions::default()
        };
        let sols =
            curve.global_point_solve(k, &ivl, operation, test_point, tol, requested, &opts)?;

        let mut out = Vec::new();
        for sol in sols.as_slice() {
            let point_on_curve = curve.evaluate_point(k, sol.start.parameters[0])?;
            let (angle_param, _) = self.step_inversion(point_on_curve, false);
            let mut r: Solution<ObjectRef> = Solution::new();
            r.solution_type = sol.solution_type;
            r.num_variables = sol.num_variables;
            r.start = sol.start;
            r.end = sol.end;
            r.num_objects = sol.num_objects; // (objects: this curve, not named here)
            r.nodes = sol.nodes;
            r.start.parameters[0] = angle_param;
            out.push(r);
        }
        Ok(out)
    }
}
