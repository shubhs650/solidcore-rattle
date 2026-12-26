// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::exact_pieces` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry5::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry6::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry7::surface::surface::exact_pieces::*;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_piece, partials_hull, NurbsCurve,
};
use crate::blend::fillet_section::interval::{cmax, cmin, Ivl};
use crate::blend::fillet_section::offset_box::{
    offset_crossed_knot_jumps, offset_partials_over_parts,
};
use crate::blend::fillet_section::series::{v_add, v_hull, v_scale, v_sub, V3, VZ};
use crate::blend::fillet_section::station::{as_b_spline, knot, span, Nurbs, Partials};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::error::blend::{BlendFailure, SectionProof};
use crate::error::nurbs::{BSplineFailure, NurbsFailure};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::ScaledZero as _;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::math::{NOW, NOZ};
use crate::surface::implicit::{curve_lies_on, AnalyticSupport, Implicit};
use crate::surface::surface::p1::SurfaceIntersectContext;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceIntersection, SurfaceKind};
use std::borrow::Cow;

/// Returns the exact rational B-spline representation of `s` when `s`'s point and
/// derivative evaluations equal that NURBS net's everywhere on its natural domain (`eps = 0`),
/// or `None` when `s` has no exact NURBS representation (`ProceduralBlend`,
/// `ProceduralSweep`, power-basis `BSplineSurfaceForm::Polynomial`, `OffsetSurface`,
/// `CurveBounded`, `Step`, `SrfInVolume`).
pub fn exact_nurbs_surface<'a>(
    k: &Kernel,
    s: &'a Surface,
) -> Result<Option<Cow<'a, BSplineSurface>>> {
    if s.procedural_sweep().is_some() || matches!(s.kind(), SurfaceKind::ProceduralBlend(_)) {
        return Ok(None);
    }
    Ok(as_b_spline(k, s)?.filter(|b| b.form() != BSplineSurfaceForm::Polynomial))
}
