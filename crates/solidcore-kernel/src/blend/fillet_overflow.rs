// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_overflow` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::blend::fillet_overflow::*;
pub use ::solidcore_brep7::blend::fillet_overflow::*;
pub use ::solidcore_brep8::blend::fillet_overflow::*;

pub mod shallow_bore;

pub use shallow_bore::shallow_bore_creases;

use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CliffInput, OverflowDrop, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, BrepQuery, SideObject, SidedFaceServices};
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep::planar_section::face_planar_section_curves;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2::classify_free_curve_on_face;
use crate::topology::{edge, face, vertex, Brep, BrepId, EdgeId, EdgeuseId, FaceId, VertexId};

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::primitive::api_primitives::{create_box, create_cylindrical_box};

    #[test]
    fn continued_wall_classifies_planes_outer_cylinders_and_bores() -> Result<()> {
        let mut kernel = Kernel::default();
        let sector = create_cylindrical_box(&mut kernel, Point3::ZERO, 10.0, 4.0, 9.0, 0.0, 90.0)?;
        let mut planes = 0_usize;
        let mut outer_cyl: Option<ContinuedWall> = None;
        let mut inner_cyl: Option<ContinuedWall> = None;
        for f in sector.faces().ids() {
            match ContinuedWall::of(&kernel, &sector, f)? {
                Some(ContinuedWall::Plane { .. }) => planes += 1,
                Some(
                    wall @ ContinuedWall::Cone {
                        radius,
                        material_inside,
                        ..
                    },
                ) => {
                    if (radius - 9.0).abs() < 1e-6 {
                        assert!(
                            material_inside,
                            "outer cylinder should keep material inside"
                        );
                        outer_cyl = Some(wall);
                    } else if (radius - 4.0).abs() < 1e-6 {
                        assert!(!material_inside, "inner bore should keep material outside");
                        inner_cyl = Some(wall);
                    }
                }
                None => {}
            }
        }
        assert_eq!(planes, 4, "sector should have 4 planar faces");
        let outer = outer_cyl.expect("outer cylindrical wall");
        let inner = inner_cyl.expect("inner cylindrical bore");
        // Signed outward distance is positive outside the material, negative inside, zero on wall.
        assert!((outer.signed_outward_distance(Point3::new(11.0, 0.0, 5.0)) - 2.0).abs() < 1e-9);
        assert!((outer.signed_outward_distance(Point3::new(9.0, 0.0, 5.0))).abs() < 1e-9);
        assert!((outer.signed_outward_distance(Point3::new(6.0, 0.0, 5.0)) + 3.0).abs() < 1e-9);

        assert!((inner.signed_outward_distance(Point3::new(2.0, 0.0, 5.0)) - 2.0).abs() < 1e-9);
        assert!((inner.signed_outward_distance(Point3::new(4.0, 0.0, 5.0))).abs() < 1e-9);
        assert!((inner.signed_outward_distance(Point3::new(6.0, 0.0, 5.0)) + 2.0).abs() < 1e-9);
        Ok(())
    }

    #[test]
    fn a_boundary_probe_is_not_proved_outside() -> Result<()> {
        let mut kernel = Kernel::default();
        let mut target = create_box(&mut kernel, Point3::ZERO, 10.0, 10.0, 10.0)?;
        assert_eq!(
            material_location(&kernel, &mut target, Point3::new(5.0, 5.0, 5.0))?,
            MaterialLocation::Inside
        );
        assert_eq!(
            material_location(&kernel, &mut target, Point3::new(10.0, 5.0, 5.0))?,
            MaterialLocation::Boundary
        );
        assert_eq!(
            material_location(&kernel, &mut target, Point3::new(11.0, 5.0, 5.0))?,
            MaterialLocation::Outside
        );
        let region = target
            .regions()
            .ids()
            .find(|&r| Some(r) != target.infinite_region())
            .expect("finite region of the box");
        target
            .region_mut(region)?
            .set_is_void(crate::error::SM_UNSURE);
        assert_eq!(
            material_location(&kernel, &mut target, Point3::new(5.0, 5.0, 5.0))?,
            MaterialLocation::Unknown
        );
        Ok(())
    }

    #[test]
    fn cone_overflow_loop_through_apex_falls_back_instead_of_refusing() -> Result<()> {
        use crate::curve::curve::p2::CurveKind;
        use crate::primitive::api_primitives::create_cone;
        use crate::surface::surface::SurfaceKind;

        let mut kernel = Kernel::default();
        let cone = create_cone(&mut kernel, Point3::ZERO, 10.0, 0.0, 10.0)?;
        let cone_face = cone
            .faces()
            .ids()
            .find(|&f| {
                cone.face(f)
                    .ok()
                    .and_then(|rec| rec.surface.as_ref())
                    .is_some_and(|s| matches!(s.kind(), SurfaceKind::Cone(_)))
            })
            .expect("conical face");
        let surface = cone
            .face(cone_face)?
            .surface
            .as_ref()
            .expect("cone surface")
            .clone_for_evaluation()?;
        let natural = surface.natural_uv_domain_with_nurb(&kernel)?;
        let tol = cone.tolerance();

        let line = |a: Point3, b: Point3| -> Result<LoopCurve> {
            let bs = BSplineCurve::create_line_segment(3, a, b)?;
            Ok(LoopCurve {
                curve: Curve::new(CurveKind::BSpline(bs)),
                orient: OrientType::Same,
            })
        };

        // 1. A closed loop on the cone passing directly through the apex (0, 0, 10): radial
        // distance vanishes at the apex, so azimuth winding cannot be certified; must fall back
        // to `Ok(false)` (never refuse with an error) so `takes_off_on_surface` reaches
        // `curved_loop_ccw` as on main.
        let apex = Point3::new(0.0, 0.0, 10.0);
        let p0 = Point3::new(10.0, 0.0, 0.0);
        let p1 = Point3::new(0.0, 10.0, 0.0);
        let apex_loop = vec![line(p0, apex)?, line(apex, p1)?, line(p1, p0)?];
        assert!(
            !loop_wraps_periodic(&kernel, &surface, &natural, &apex_loop, tol)?,
            "uncertain cone loop through apex must fall back as non-wrapping"
        );

        // 2. A full-circumference loop staying clear of the apex is still certified as wrapping.
        let q = [
            Point3::new(10.0, 0.0, 0.0),
            Point3::new(0.0, 10.0, 0.0),
            Point3::new(-10.0, 0.0, 0.0),
            Point3::new(0.0, -10.0, 0.0),
        ];
        let wrap_loop = vec![
            line(q[0], q[1])?,
            line(q[1], q[2])?,
            line(q[2], q[3])?,
            line(q[3], q[0])?,
        ];
        assert!(
            loop_wraps_periodic(&kernel, &surface, &natural, &wrap_loop, tol)?,
            "full-period loop clear of the apex must remain certified as wrapping"
        );

        // 3. A contractible loop clear of the apex is certified as not wrapping.
        let patch_loop = vec![
            line(Point3::new(10.0, 0.0, 0.0), Point3::new(5.0, 0.0, 5.0))?,
            line(Point3::new(5.0, 0.0, 5.0), Point3::new(0.0, 5.0, 5.0))?,
            line(Point3::new(0.0, 5.0, 5.0), Point3::new(0.0, 10.0, 0.0))?,
            line(Point3::new(0.0, 10.0, 0.0), Point3::new(10.0, 0.0, 0.0))?,
        ];
        assert!(
            !loop_wraps_periodic(&kernel, &surface, &natural, &patch_loop, tol)?,
            "contractible patch loop clear of the apex must not wrap"
        );
        Ok(())
    }
}
