// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::hyperbola` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::curve::hyperbola::*;
pub(crate) use ::solidcore_geometry6::curve::hyperbola::*;
use crate::methods::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::{self as curve_base, at, HYPERBOLA_TYPE};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::curve::CurveFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::assert_array::labels::{SURF_OF_EXTRUSION_TYPE, SURF_OF_REVOLUTION_TYPE};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::{line_line_closest_point, point_project_to_plane};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject};
use crate::geom::tol::{are_same, is_zero};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

/// Methods of [`Hyperbola`] that need more than its own crate has.
pub trait HyperbolaInGeometry9: Sized {
    fn global_point_solve_step(
        &mut self,
        k: &Kernel,
        interval: &Extent1d,
        operation: SolverOperation,
        test_point: Point3,
        distance_tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        owner: Option<ObjectRef>,
    ) -> Result<Vec<Solution<ObjectRef>>>;
}

impl HyperbolaInGeometry9 for Hyperbola {
    /// Extrema of the distance from `test_point` to the curve over `interval` (an
    /// analytic domain, which first becomes the curve's: `AdjustSTEPInterval`), as
    /// analytic parameters (`GlobalPointSolveSTEP`): `SmCurve::GlobalPointSolve`
    /// ([`Curve::global_point_solve`]) over the natural interval, each solution's
    /// point inverted back to the analytic parameter. `owner` is the curve's owner;
    /// the solutions name no object (the curve has no handle here).
    ///
    /// # Errors
    ///
    /// Those of [`Hyperbola::adjust_step_interval`], the global solve, the
    /// evaluations and [`Hyperbola::step_inversion`].
    fn global_point_solve_step(
        &mut self,
        k: &Kernel,
        interval: &Extent1d,
        operation: SolverOperation,
        test_point: Point3,
        distance_tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        owner: Option<ObjectRef>,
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
        let sols = curve.global_point_solve(
            k,
            &ivl,
            operation,
            test_point,
            distance_tol,
            requested,
            &opts,
        )?;

        let mut out = Vec::new();
        for sol in sols.as_slice() {
            let point_on_curve = curve.evaluate_point(k, sol.start.parameters[0])?;
            let (angle_param, _) = self.step_inversion(point_on_curve, false)?;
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
