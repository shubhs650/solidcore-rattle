// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::line` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::curve::line::*;
pub(crate) use ::solidcore_geometry6::curve::line::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::curve::curve::CurveKind;
use crate::curve::ellipse::Ellipse;
use crate::error::curve::{CurveFailure, FastDropBlock, JoinCheck};
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::assert_array::labels::{self, SURF_OF_EXTRUSION_TYPE, SURF_OF_REVOLUTION_TYPE};
use crate::geom::assert_array::{AssertArray, ObjectKey, ReportSpec};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::expansion;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, line_point_distance};
use crate::geom::geom_utility::p2::segment_segment_intersect;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::{are_same, are_same_to_tol, is_zero, tol3d};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, INFINITE_PARAMETER, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p3::DerivedOverrides;
use crate::nurbs::b_spline_curve::{
    BSplineCurve, BSplineCurveForm, BoundingBoxRequest, BoundingBoxes, Ends, Tessellation,
};
use crate::nurbs::b_spline_curve_n_lib::{InValueType, TrimMode};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::math::{gamma, NOW};
use crate::nurbs::nurbs_crv::allocate_nurb_curve;
use crate::surface::surface::Surface;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

/// Methods of [`Line`] that need more than its own crate has.
pub trait LineInGeometry8: Sized {
    fn intersect_with_ellipse<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Ellipse,
        other_interval: &Extent1d,
        tol: f64,
        contact_tol: f64,
        this_obj: Option<O>,
        other_obj: Option<O>,
    ) -> Result<LineLineIntersection<O>>;
}

impl LineInGeometry8 for Line {
    /// Intersections of this line over `interval` with the ellipse `other` over
    /// `other_interval` (`IntersectWithEllipse`: [`Ellipse::intersect_with_line`] with
    /// the objects and parameters of every solution swapped; `contact_tol` as there).
    /// Solutions name `this_obj` and `other_obj`; `start.parameters` holds `[this param,
    /// other param]`.
    ///
    /// # Errors
    ///
    /// The errors of [`Ellipse::intersect_with_line`].
    fn intersect_with_ellipse<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Ellipse,
        other_interval: &Extent1d,
        tol: f64,
        contact_tol: f64,
        this_obj: Option<O>,
        other_obj: Option<O>,
    ) -> Result<LineLineIntersection<O>> {
        // pass the call to SmEllipse::IntersectWithLine
        let r = other.intersect_with_line::<O>(
            k,
            other_interval,
            self,
            interval,
            tol,
            contact_tol,
            other_obj,
            this_obj,
        )?;
        let mut r = LineLineIntersection {
            solutions: r.solutions,
            needs_more_intersections: r.needs_more_intersections,
        };

        // set output - for every solution swap the object and parameter orders
        for sol in &mut r.solutions {
            sol.objects.swap(0, 1);
            sol.start.parameters.swap(0, 1);
            if sol.solution_type == SolutionType::RangeOfValues {
                sol.end.parameters.swap(0, 1);
            }
        }
        Ok(r)
    }
}
