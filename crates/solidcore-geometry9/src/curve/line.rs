// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::line` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::curve::line::*;
pub(crate) use ::solidcore_geometry6::curve::line::*;
pub(crate) use ::solidcore_geometry8::curve::line::*;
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
pub trait LineInGeometry9: Sized {
    fn assert_valid(
        &mut self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
    ) -> Result<bool>;
    fn assert_valid_on(
        &mut self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool>;
    fn assert_valid_on_prepared(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool>;
}

impl LineInGeometry9 for Line {
    /// Checks that the STEP and NURB end points of a bounded line with NURB agree within
    /// the scaled zero (`AssertValid`); failed checks are reported to `list` (as
    /// object `key`). Unless `level_given` the `SmBSplineCurve` checks run first, with
    /// the line's virtual methods; they make a missing NURB first (`MakeNurb` is
    /// virtual: the line's NURB), a side effect kept here.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineCurve::assert_valid`] unless `level_given`;
    /// [`SolidError::Unported`] from `MakeNurb`.
    fn assert_valid(
        &mut self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
    ) -> Result<bool> {
        self.assert_valid_on(k, list, level_given, key, None)
    }

    /// [`Line::assert_valid`] of a UV trim on `trim_surface`, its face's surface: the
    /// `SmBSplineCurve` checks measure the trim on it (WR-560, see
    /// [`BSplineCurve::assert_valid_on`]).
    ///
    /// # Errors
    ///
    /// As [`Line::assert_valid`].
    fn assert_valid_on(
        &mut self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool> {
        if !level_given {
            self.ensure_nurb_for_assert()?;
        }
        self.assert_valid_on_prepared(k, list, level_given, key, trim_surface)
    }

    /// Read-only body of [`Self::assert_valid_on`], once [`Self::ensure_nurb_for_assert`]
    /// has run (when `!level_given`).
    fn assert_valid_on_prepared(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool> {
        let mut list = list;
        let mut rtn = true;

        // call the base class AssertValid
        if !level_given {
            let this = self;
            let is_degenerate = |tol: f64| Ok(this.is_degenerate(tol, None));
            rtn &= this.base.assert_valid_with(
                k,
                list.as_deref_mut(),
                false,
                key,
                &DerivedOverrides {
                    degree: Some(this.degree()),
                    analytic: this.is_analytic(),
                    bounded: this.is_bounded(),
                    is_degenerate: &is_degenerate,
                    trim_surface,
                    // (WR-668's zero-speed end needs three control points; a line has two)
                    edge_ends: None,
                },
            )?;
        }

        // when line is bounded and there is a Nurb representation
        if self.is_bounded() && self.base.nurb.is_some() {
            let nurb_domain = self.natural_interval();

            // evaluate STEP endPoints
            let step_start = self.evaluate_step_point(self.anal_domain.min());
            let step_end = self.evaluate_step_point(self.anal_domain.max());

            // evaluate Nurb endPoints (statuses ignored upstream)
            let nurb_start = self
                .base
                .evaluate_point(nurb_domain.min())
                .unwrap_or(Vec3::UNDEF);
            let nurb_end = self
                .base
                .evaluate_point(nurb_domain.max())
                .unwrap_or(Vec3::UNDEF);

            // verify that STEP and Nurb representations are equivalent
            let scaled_zero =
                EFF_ZERO * (1.0 + max2(step_start.max_dimension(), step_end.max_dimension()));

            let checks = if self.inside_out {
                [(0, step_start, nurb_end), (1, step_end, nurb_start)]
            } else {
                [(2, step_start, nurb_start), (3, step_end, nurb_end)]
            };
            for (index, a, b) in checks {
                rtn &= value_report(
                    &mut list,
                    key,
                    index,
                    a.closer_than(scaled_zero, b),
                    scaled_zero,
                    a.distance(b),
                )?;
            }
        }
        Ok(rtn)
    }
}
