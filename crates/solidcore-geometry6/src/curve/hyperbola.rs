// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::hyperbola` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::curve::hyperbola::*;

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

impl From<Hyperbola> for Curve {
    fn from(c: Hyperbola) -> Self {
        Self::new(CurveKind::Hyperbola(c))
    }
}
