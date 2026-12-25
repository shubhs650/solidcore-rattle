// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::rotational_sweep_geometry` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::sweep::SweepFailure;
use crate::error::{Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::distance;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::{line_closest_point, line_point_distance};
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{size_estimate_to_zone_tol_3d, zone_tol3d, TOL_GAP_GAIN};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, NurbCircleParam};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::Surface;
use crate::topology::brep::p1 as brep_p1;
use crate::topology::{edge, face, vertex, Brep, EdgeId, FaceId, VertexId};

use super::analytic_revolution::analytic_revolution;
const OP_ROT_SRF: &str = "sweep::rotational_sweep_geometry::create_rot_srf";

/// `SM_CAST_PTR(SmBSplineCurve, curve)`: the B-spline (base) of the B-spline kinds.
pub const fn bspline_curve_of(curve: &Curve) -> Option<&BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Hyperbola(h) => Some(h.base()),
        CurveKind::Ellipse(e) => Some(e.base()),
        CurveKind::Parabola(p) => Some(p.base()),
        CurveKind::Line(l) => Some(l.base()),
        CurveKind::Hermite(_)
        | CurveKind::Conic(_)
        | CurveKind::Projected(_)
        | CurveKind::Iso(_)
        | CurveKind::Offset(_)
        | CurveKind::CrvInVolume(_)
        | CurveKind::CrvOnSurf(_)
        | CurveKind::TangentField(_)
        | CurveKind::Composite(_) => None,
    }
}

/// `sm_CreateRotSrf`: the B-spline surface of revolution of `curve` (which must be of
/// a B-spline kind) about the axis through `base_pt` along `axis` by `angle_deg`
/// degrees, its circular direction v (the start trim curve parameter is always
/// `SM_SP_U`).
pub fn create_rot_srf(
    k: &Kernel,
    curve: &Curve,
    base_pt: Point3,
    axis: Vec3,
    angle_deg: f64,
) -> Result<BSplineSurface> {
    // only support BSpline Curves for now (`SM_CAST_PTR(SmBSplineCurve, pCurveArg)`, handed
    // to CreateSurfOfRevolution, whose GetOrCreateGwNurbPointer runs a line's own MakeNurb:
    // a two-point line's part comes with its NURB, which it has none of yet)
    let line_with_nurb;
    let bsc = match curve.kind() {
        CurveKind::Line(l) => {
            line_with_nurb = l.base_with_nurb()?;
            &*line_with_nurb
        }
        _ => bspline_curve_of(curve).ok_or_else(|| {
            SolidError::sweep_with_status(
                OP_ROT_SRF,
                SweepFailure::CurveWithoutBSplineForm { entity: None },
                SM_ERR_NULL_POINTER,
            )
        })?,
    };

    // pass the call along (an SmLine generator parallel to the axis gets an arc
    // length sweep parameterisation)
    let line_vector = match curve.kind() {
        CurveKind::Line(l) => Some(l.line_vector()),
        _ => None,
    };
    BSplineSurface::create_surf_of_revolution_with_line_vector(
        k,
        bsc,
        line_vector,
        base_pt,
        axis,
        angle_deg,
        false,
        None,
    )
}
