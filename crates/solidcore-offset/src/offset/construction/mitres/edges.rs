// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction::mitres::edges` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::construction::mitres::edges::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeSet;

use solidcore_kernel::curve::curve::p1::GlobalPointSolveOptions;
use solidcore_kernel::curve::curve::{Curve, CurveKind};
use solidcore_kernel::curve::ellipse::{Ellipse, EllipseOptions};
use solidcore_kernel::curve::line::Line;
use solidcore_kernel::error::datum::DatumFailure;
use solidcore_kernel::error::offset::OffsetFailure;
use solidcore_kernel::error::{Failure, Reason, Result, SolidError, SM_ERR};
use solidcore_kernel::geom::axis2_placement::Axis2Placement;
use solidcore_kernel::geom::datum;
use solidcore_kernel::geom::extent1d::Extent1d;
use solidcore_kernel::geom::extent2d::Extent2d;
use solidcore_kernel::geom::global_solver::{SolutionRequested, SolverOperation};
use solidcore_kernel::geom::tol::model_size_estimate;
use solidcore_kernel::geom::vector2d::Vec2;
use solidcore_kernel::geom::vector3d::{Point3, Vec3};
use solidcore_kernel::kernel::Kernel;
use solidcore_kernel::math::{det, EFF_ZERO, EFF_ZERO_SQRT, PI};
use solidcore_kernel::nurbs::b_spline_curve::p1::BSplineCurve;
use solidcore_kernel::nurbs::b_spline_curve_n_lib::TrimMode;
use solidcore_kernel::nurbs::b_spline_surface::p1::{BSplineSurface, SurfParamType};
use solidcore_kernel::nurbs::b_spline_surface::IsoCurveOptions;
use solidcore_kernel::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore_kernel::nurbs::crv_fit::p1::ParamMethod;
use solidcore_kernel::nurbs::math::CPoint;
use solidcore_kernel::query::api_queries::surface_closest_point;
use solidcore_kernel::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use solidcore_kernel::surface::plane::Plane;
use solidcore_kernel::surface::surface::p2::{Surface, SurfaceKind};
use solidcore_kernel::surface::surface::p4::NoObject;
use solidcore_kernel::topology::brep::p3::with_nurb;
use solidcore_kernel::topology::edge;
use solidcore_kernel::topology::edgeuse::{p1 as eu1, p2 as eu2, p3 as eu3};
use solidcore_kernel::topology::{face, loopuse, vertexuse, Brep, EdgeuseId, VertexId};

use crate::offset::curve_on_surfaces::curve_on_surfaces;

use super::sheets::{offset_analytic_surface, sheet_plane, PreparedSheet};
use super::verify::surface_for_incidence_proof;
use super::{MitreKind, MitreOptions};

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;

    /// A closed square, 10 a side, as a degree-1 B-spline over `[0, 1]` with a span per side
    /// (40 units of curve per unit of parameter), its seam at the corner `(0, 0)`. The points
    /// at parameters `5e-7` and `1 - 5e-7` are `(2e-5, 0)` and `(0, 2e-5)`: `2.8e-5` apart,
    /// more than `tol = 1e-5`, so distinct. The arc between them across the seam is the
    /// shorter (`1e-6` of parameter against `1 - 1e-6`), two pieces each `2e-5` long and each
    /// `5e-7` of parameter, under the cutoff `1e-6 (1 + 1) = 2e-6`. So the trim is that arc:
    /// it starts at `(2e-5, 0)`, ends at `(0, 2e-5)` and its middle is the seam corner, never
    /// the whole loop (whose middle is the far corner `(10, 10)`).
    #[test]
    fn a_short_arc_across_a_closed_splines_seam_is_not_the_whole_loop() {
        let k = Kernel::default();
        let corner = |x: f64, y: f64| CPoint::new(x, y, 0.0, 1.0);
        let pw = [
            corner(0.0, 0.0),
            corner(10.0, 0.0),
            corner(10.0, 10.0),
            corner(0.0, 10.0),
            corner(0.0, 0.0),
        ];
        let knots = [0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0];
        let square = Curve::from(BSplineCurve::from_data(3, 4, 6, 1, &pw, &knots).unwrap());
        let ivl = square.natural_interval();
        let tol = 1e-5;
        let p_start = Point3::new(2e-5, 0.0, 0.0);
        let p_end = Point3::new(0.0, 2e-5, 0.0);
        let (arc, arc_ivl) =
            trim_curve_between_points(&k, &square, ivl, p_start, p_end, None, tol).unwrap();
        let start = arc.evaluate_point(&k, arc_ivl.min()).unwrap();
        let end = arc.evaluate_point(&k, arc_ivl.max()).unwrap();
        assert!(start.distance(p_start) <= tol, "start {start:?}");
        assert!(end.distance(p_end) <= tol, "end {end:?}");
        // every point of the arc lies within its two ends' `2e-5` of the seam corner
        for i in 0..=8 {
            let t = arc_ivl.min() + arc_ivl.length() * f64::from(i) / 8.0;
            let p = arc.evaluate_point(&k, t).unwrap();
            assert!(
                p.distance(Point3::new(0.0, 0.0, 0.0)) <= 2e-5 + tol,
                "at {t}: {p:?}"
            );
        }
    }
}
