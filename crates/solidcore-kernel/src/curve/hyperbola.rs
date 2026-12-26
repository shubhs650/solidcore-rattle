// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::hyperbola` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry3::curve::hyperbola::*;
pub use ::solidcore_geometry6::curve::hyperbola::*;
pub use ::solidcore_geometry9::curve::hyperbola::*;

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

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::topology::database_io::InputStream;

    fn canonical() -> Hyperbola {
        Hyperbola::new(
            Point3::new(0.0, 0.0, 0.0),
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            Extent1d::from_min_max(-1.0, 1.0),
            1.0,
            1.0,
            3,
        )
    }

    #[test]
    fn nurb_matches_analytic_curve() {
        let mut h = canonical();
        h.adjust_step_interval(&Extent1d::from_min_max(-1.0, 2.0), None)
            .unwrap();
        assert_eq!(h.base.form(), BSplineCurveForm::HyperbolicArc);
        assert_eq!(h.base.natural_interval(), Extent1d::from_min_max(-1.0, 2.0));
        for t in [-1.0, 0.5, 2.0] {
            let p = h.evaluate_step(t, 0).unwrap()[0];
            let (s, loc) = h.step_inversion(p, false).unwrap();
            assert!((s - t).abs() < 1e-12);
            assert!(loc.is_none());
        }
        // the end points of the NURB are the analytic end points
        let ends = h.base.ends().unwrap();
        assert!(ends.start.distance(h.evaluate_step(-1.0, 0).unwrap()[0]) < 1e-12);
        assert!(ends.end.distance(h.evaluate_step(2.0, 0).unwrap()[0]) < 1e-12);
        // the middle point is on the NURB
        let mid = h.base.evaluate_point(0.5).unwrap();
        let (s, _) = h.step_inversion(mid, false).unwrap();
        let on = h.evaluate_step(s, 0).unwrap()[0];
        assert!(on.distance(mid) < 1e-9);
    }

    #[test]
    fn the_middle_weight_depends_only_on_the_parameter_span() {
        let h = std::f64::consts::LN_2;
        let weight = |center, start| {
            let arc = Hyperbola::new(
                center,
                Vec3::X,
                Vec3::Y,
                Extent1d::from_min_max(start, start + 2.0 * h),
                2.0,
                1.0,
                3,
            );
            arc.base().gw_nurb().unwrap().cpts()[1].w
        };
        // cosh(ln 2) = (2 + 1/2) / 2 for either interval.
        for start in [-h, 0.0] {
            let w = weight(Vec3::ZERO, start);
            assert!((w - 1.25).abs() <= f64::EPSILON);
            assert_eq!(weight(Vec3::new(100_000.0, -25.0, 3.0), start), w);
        }
    }

    #[test]
    fn queries_and_type() {
        let h = canonical();
        assert!(h.is_analytic());
        assert!(!h.is_arc());
        assert!(h.is_bounded());
        assert_eq!(h.max_analytic_domain(), Extent1d::from_min_max(-6.0, 6.0));
        assert!(Hyperbola::is_kind_of(Hyperbola::TYPE));
        assert!(Hyperbola::is_kind_of(BSplineCurve::TYPE));
        assert!(!Hyperbola::is_kind_of(14023));
        assert_eq!(h.type_string(), "SmHyperbola_TYPE");
        assert_eq!(h.class_string(), "SmHyperbola");
        let err = h.evaluate_step(0.0, 4).unwrap_err();
        assert_eq!(
            err.curve_failure(),
            Some(&CurveFailure::TooManyDerivatives { asked: 4, most: 3 })
        );
        assert_eq!(
            crate::error::upstream_status(&err),
            Some(crate::error::SM_ERR)
        );
        let d = h.evaluate_step(0.25, 3).unwrap();
        assert_eq!(d.len(), 4);
        assert_eq!(d[1], d[3]);
    }

    #[test]
    fn equality_copy_and_reverse() {
        let h = canonical();
        let mut c = h.copy();
        assert!(h.approx_eq(&c));
        let r = c
            .reverse_parameterization(&Extent1d::from_min_max(-1.0, 1.0), None)
            .unwrap();
        assert_eq!(r, Extent1d::from_min_max(-1.0, 1.0));
        assert_eq!(c.position.y_axis(), Vec3::new(0.0, 0.0, -1.0));
        assert!(c.base.gw_nurb().is_some());
        // the reversed curve passes through the same points
        let p = h.evaluate_step(0.5, 0).unwrap()[0];
        let q = c.evaluate_step(-0.5, 0).unwrap()[0];
        assert!(p.distance(q) < 1e-12);
    }

    #[test]
    fn transform_and_failures() {
        let mut h = canonical();
        let mv = Axis2Placement::new(
            Point3::new(1.0, 2.0, 3.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(-1.0, 0.0, 0.0),
        );
        h.transform(&mv, Some(Vec3::new(2.0, 2.0, 2.0))).unwrap();
        assert_eq!(h.semi_axis(), 2.0);
        let err = h
            .transform(&mv, Some(Vec3::new(1.0, 2.0, 2.0)))
            .unwrap_err();
        assert_eq!(
            err.curve_failure(),
            Some(&CurveFailure::NonUniformScale {
                scale: Vec3::new(1.0, 2.0, 2.0)
            })
        );
        assert_eq!(
            crate::error::upstream_status(&err),
            Some(crate::error::SM_ERR)
        );
        // a degenerate domain has parallel end tangents: no NURB
        let d = Hyperbola::new(
            Point3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Extent1d::from_value(0.5),
            1.0,
            2.0,
            3,
        );
        assert!(d.base.gw_nurb().is_none());
    }

    #[test]
    fn unported_paths_and_step_solve() {
        let mut h = canonical();
        let p = h.evaluate_step(0.0, 0).unwrap()[0];
        let (t, loc) = h.step_inversion(p, true).unwrap();
        assert!(t.abs() < 1e-12);
        assert_eq!(loc, Some(CurveLocation::Interior));
        let far = Point3::new(0.0, 0.0, 100.0);
        assert_eq!(
            h.step_inversion(far, true).unwrap().1,
            Some(CurveLocation::Exterior)
        );
        let r = h.global_point_solve_step(
            &Kernel::default(),
            &Extent1d::from_min_max(-1.0, 1.0),
            SolverOperation::Intersect,
            p,
            1e-6,
            None,
            SolutionRequested::All,
            None,
        );
        // the point on the curve at analytic parameter 0
        let sols = r.unwrap();
        assert_eq!(sols.len(), 1);
        assert!(sols[0].start.parameters[0].abs() < 1e-9);
        assert!(sols[0].start.solution_value < 1e-9);
        let owner = ObjectRef {
            type_code: SURF_OF_EXTRUSION_TYPE,
            key: crate::geom::attribute::ObjectKey(0),
        };
        assert!(matches!(
            h.adjust_step_interval(&Extent1d::from_min_max(0.0, 1.0), Some(owner)),
            Err(SolidError::Unported { .. })
        ));
    }

    #[test]
    fn read_ascii() {
        let text = "0 0 0 origin\n1 0 0 x\n0 1 0 y\n-1 1 dom\n2 a\n3 b\n\
                    2\n2\n1\n3\n1\n4\n\
                    1 2 3 1\n4 5 6 0.5\n7 8 9 1\n\
                    0\n0\n0\n1\n1\n1\n";
        let mut db = DatabaseReader::with_stream(
            FileType::Ascii,
            InputStream::new(text.as_bytes().to_vec()),
        );
        let h = Hyperbola::read_from_db(&mut db, 3, 33).unwrap();
        assert_eq!(h.semi_axis(), 2.0);
        assert_eq!(h.semi_image_axis(), 3.0);
        assert_eq!(h.step_interval(), Extent1d::from_min_max(-1.0, 1.0));
        assert_eq!(h.base.form(), BSplineCurveForm::HyperbolicArc);
        assert_eq!(h.base.number_control_points().unwrap(), 3);
    }
}
