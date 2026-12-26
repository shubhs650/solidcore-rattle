// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p2` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend2::blend::fillet_geom::p2::*;
pub use ::solidcore_blend3::blend::fillet_geom::p2::*;
pub use ::solidcore_blend4::blend::fillet_geom::p2::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::borrow::Cow;

use super::p1::SplitHints;
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_custom_solver::ConstantRadiusAssistedFs;
use crate::blend::fillet_solver::edge_section::edge_section;
use crate::blend::fillet_solver::p1::{
    FilletSolver, FilletSolverOps, FilletSolverType, FilletSurfaceGeneratorType,
};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::{approx_tol3d, zone_tol3d, ANG_TOL_RAD};
use crate::geom::vector2d::Point2;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::nurbs::math::gamma;
use crate::query::brep::BrepFaceServices;
use crate::surface::normal_cone::{crossing_line_in_ball, CrossingLine};
use crate::surface::plane::p2::stop_on_warning;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled_in_place;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::edgeuse::p3::{
    evaluate_binormal, get_or_create_uv_trim_curve, BinormalOptions,
};
use crate::topology::face::p2 as face2;
use crate::topology::vertex;
use crate::topology::vertexuse as vertexuse_unit;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, FaceId, ObjectHandle, VertexId, VertexuseId};

use super::p1::{
    adjust_uv_on_seam, create_cubic_rail_rail_interpolant, evaluate_mate,
    interpolate_endpts_and_tangents, two_pnts_intersection, CornerLookup, FilStatus, FilletBrep,
    FilletCornerId, FilletCornerType, FilletEdgeType, FilletGeomId, FilletSolverId,
    FilletVertexType, SurfaceHandle,
};
use super::p4::{set_edge_curve, set_vertex_point};
use super::surface_plane_curve::{ends_on_both, surface_plane_curve};

#[cfg(test)]
pub mod tests {
use crate::methods::*;

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::geom::axis2_placement::Axis2Placement;
    use crate::nurbs::b_spline_curve::BSplineCurve;
    use crate::surface::cone::Cone;

    /// A Join's shared ball is taken as a rollover piece's end only where its contact lies on
    /// the side edge within the ordinary end search's tolerance (the solver's approximation
    /// tolerance and the side edge's, 4e-5 + 1e-5 here): a contact half that far off is taken,
    /// at the foot's parameter; one 1.5 times that far off is not, though the tolerance this
    /// replaced (ten times the larger of the solver's and the body's, 4e-4) took it. The side
    /// edge is the wall's upright seam of the rim tests, x = -18, y = 40, z in [0, 20].
    #[test]
    fn a_shared_ball_off_its_side_edge_past_the_ordinary_tolerance_is_not_an_end() {
        let k = Kernel::default();
        let seam = Curve::from(
            BSplineCurve::create_line_segment(
                3,
                Point3::new(-18.0, 40.0, 0.0),
                Point3::new(-18.0, 40.0, 20.0),
            )
            .unwrap(),
        );
        let ivl = seam.natural_interval();
        let (approx, side, body) = (4e-5, 1e-5, 1e-5);
        let tol = joined_end_tolerance(approx, side);
        assert_eq!(tol, approx + side);
        let z = 10.0 + 60.0_f64.sqrt(); // the rim's ball's contact on the wall
        let foot = Point3::new(-18.0, 40.0, z);
        let off = |d: f64| Point3::new(-18.0, 40.0 - d, z);
        let near = foot_within(&k, &seam, &ivl, off(0.5 * tol), tol)
            .unwrap()
            .expect("a contact within the tolerance is the end");
        assert!(seam.evaluate_point(&k, near).unwrap().distance(foot) < 1e-12);
        assert_eq!(
            foot_within(&k, &seam, &ivl, off(1.5 * tol), tol).unwrap(),
            None
        );
        // the replaced tolerance took it
        let widened = 10.0 * f64::max(approx, body);
        assert!(foot_within(&k, &seam, &ivl, off(1.5 * tol), widened)
            .unwrap()
            .is_some());
    }

    /// Two straight rails in the plane z = 0 beside a vertex at the origin. Rail 0's edge
    /// leaves along -x and its rail is the line y = d0. Rail 1's edge leaves along
    /// (cos t, sin t), turned t from running straight on, and its rail is that line moved d1
    /// to its left, the points s (cos t, sin t) + d1 (-sin t, cos t). They cross where
    /// s sin t + d1 cos t = d0, at x = s cos t - d1 sin t: ahead of rail 1 where s > 0
    /// (d0 > d1 cos t) and ahead of rail 0 where x < 0 (d0 cos t < d1).
    fn straight_rails(turn_deg: f64, d0: f64, d1: f64) -> [RailAtVertex; 2] {
        let (sin, cos) = det::sin_cos(turn_deg.to_radians());
        let origin = Point3::new(0.0, 0.0, 0.0);
        [
            RailAtVertex {
                point: origin,
                leaving: Vec3::new(-1.0, 0.0, 0.0),
                binormal: Vec3::new(0.0, 1.0, 0.0),
                curvature: 0.0,
                offset: d0,
                tolerance: 1e-5,
            },
            RailAtVertex {
                point: origin,
                leaving: Vec3::new(cos, sin, 0.0),
                binormal: Vec3::new(-sin, cos, 0.0),
                curvature: 0.0,
                offset: d1,
                tolerance: 1e-5,
            },
        ]
    }

    /// At a right angle the rails y = 1 and x = -2 cross at (-2, 1), ahead of the vertex
    /// along both: (2, 1) in rail 0's frame (its edge's direction -x, then +y).
    #[test]
    fn rails_at_a_right_angle_cross_ahead_of_the_vertex() {
        let ahead = crossings_ahead(straight_rails(90.0, 1.0, 2.0)).unwrap();
        let [Some(x), None] = ahead else {
            panic!("{ahead:?}")
        };
        // cos 90 degrees rounds to 6e-17, not 0, and the crossing is a 2 x 2 solve on it:
        // a few rounding errors on values of size 2
        assert!(
            (x.x - 2.0).abs() < 1e-12 && (x.y - 1.0).abs() < 1e-12,
            "{x:?}"
        );
    }

    /// Turned 30 degrees with rail 0 twice as far in as rail 1: d0 cos 30 = 1.73 > d1 = 1,
    /// so the crossing is at x = (2 - cos 30) cos 30 / sin 30 - sin 30 = 1.46 > 0, past the
    /// vertex along rail 0 (its round has run off its edge there). Rails of equal offsets
    /// at that turn cross ahead of both (cos 30 < 1).
    #[test]
    fn a_rail_too_far_in_crosses_the_other_only_past_the_vertex() {
        let past = crossings_ahead(straight_rails(30.0, 2.0, 1.0)).unwrap();
        assert_eq!(past, [None, None]);
        let ahead = crossings_ahead(straight_rails(30.0, 1.0, 1.0)).unwrap();
        assert!(ahead[0].is_some(), "{ahead:?}");
    }

    /// Edges that run straight on into each other with rails 2 and 1 in: the lines y = 2
    /// and y = 1 never cross.
    #[test]
    fn rails_of_edges_running_on_with_different_offsets_never_cross() {
        let none = crossings_ahead(straight_rails(0.0, 2.0, 1.0)).unwrap();
        assert_eq!(none, [None, None]);
    }

    #[test]
    fn an_edge_use_without_an_edge_records_the_lookup_that_failed() {
        let eu = EdgeuseId::from_index(3);
        let first = edge_use_without_edge("blend::fillet_geom::p2::a", eu);
        let first_line = line!() - 1;
        let second = edge_use_without_edge("blend::fillet_geom::p2::a", eu);
        let second_line = line!() - 1;
        for (e, line) in [(&first, first_line), (&second, second_line)] {
            let origin = e.failure().unwrap().origin();
            assert_eq!(origin.line(), line);
            assert!(
                std::path::Path::new(origin.file()).ends_with("fillet_geom/p2.rs"),
                "{}",
                origin.file()
            );
            assert_eq!(e.entity(), Some(EntityRef::Edgeuse(eu)));
            assert_eq!(e.sm_status(), Some(SM_ERR_NULL_POINTER));
        }
        // where a failure was built is not part of what failed
        assert_eq!(first, second);
    }

    /// The cylinder of radius 10 about z, height 40, its seam at `seam_deg` degrees about z.
    fn seamed_cylinder(k: &Kernel, seam_deg: f64) -> Surface {
        let t = seam_deg.to_radians();
        let frame = Axis2Placement::new(
            Point3::new(0.0, 0.0, 0.0),
            Vec3::new(det::cos(t), det::sin(t), 0.0),
            Vec3::new(-det::sin(t), det::cos(t), 0.0),
        );
        let mut cylinder = Cone::create_canonical_cylinder(k, &frame, 10.0).unwrap();
        let mut domain = Extent2d::default();
        domain.set_min_max_coords(0.0, 0.0, 360.0, 40.0).unwrap();
        cylinder.adjust_step_uv_domain(k, &domain).unwrap();
        Surface::from(cylinder)
    }

    #[test]
    fn stationwise_cliff_section_requires_both_physical_feet_to_match() -> Result<()> {
        use crate::blend::fillet_custom_solver::{OffsetSurface, SurfaceId};
        use crate::blend::fillet_solver::p1::OffsetSurfaceSlot;
        use crate::blend::fillet_standard_solver::p1::ConstantDistanceFs;
        use crate::geom::vector2d::Vec2;
        use crate::surface::offset_surface::SS_UNKNOWN;
        use crate::surface::procedural_blend::chamfer::{ChamferDefinition, ChamferSize};

        let k = Kernel::default();
        let sharp = Point3::new(10.0, 0.0, 0.0);
        // Both sides have a right wedge between z = 0 and the cylinder of
        // radius 10. Its section in y = 0 has the exact feet (10 - d, 0, 0)
        // and (10, 0, d), so the compatible chord is d sqrt(2).
        let solve = |chord: f64, setback: Option<f64>, reversed: bool| -> Result<[Point3; 2]> {
            let plane = Plane::new(
                sharp + f64::from(u8::from(reversed)) * Vec3::Y,
                Vec3::X,
                Vec3::Y,
                Vec2::new(1.0, 1.0),
                &Extent2d::from_bounds(-2.0, -2.0, 2.0, 2.0),
            );
            let plane_uv = plane.project_point_to_uv_domain(sharp - 0.25 * Vec3::X);
            let cylinder = seamed_cylinder(&k, -90.0);
            let domain = cylinder.natural_uv_domain_with_nurb(&k)?;
            let dropped = cylinder.drop_point::<NoObject>(
                &k,
                sharp + 0.25 * Vec3::Z,
                &domain,
                &DropPointOptions::default(),
            )?;
            assert!(dropped.success);
            let mut sides = [
                (Surface::from(plane), plane_uv, 1.0),
                (cylinder, dropped.result_uv, -1.0),
            ];
            if reversed {
                sides.reverse();
            }
            let [a, b] = &sides;
            let (uv0, uv1) = (a.1, b.1);
            let domain0 = a.0.natural_uv_domain_with_nurb(&k)?;
            let domain1 = b.0.natural_uv_domain_with_nurb(&k)?;
            let mut solver = FilletSolver::new(1e-7, 1e-6, 1e-6);
            if let Some(d) = setback {
                solver.chamfer = Some(
                    ChamferDefinition::new(ChamferSize::Distances([d, d]), PI / 2.0)?
                        .at_every_station()?,
                );
            }
            for (rail, (surface, _, sign)) in sides.into_iter().enumerate() {
                let id = rail as u32;
                let offset = OffsetSurface::new(
                    &k,
                    sign * chord * std::f64::consts::FRAC_1_SQRT_2,
                    surface,
                    SurfaceId::Free(id),
                    SS_UNKNOWN,
                )?;
                solver.orientations[rail] = sign;
                solver.set_surface(
                    rail,
                    Some(OffsetSurfaceSlot {
                        key: u64::from(id),
                        surface: offset,
                    }),
                )?;
            }
            let mut fs = ConstantDistanceFs {
                solver,
                distance: chord,
            };
            let (found, point) = point_on_plane_solve(
                &k,
                &mut fs,
                None,
                sharp,
                Vec3::Y,
                &domain0,
                &domain1,
                uv0,
                uv1,
                &TsectPnt::new(),
            )?;
            assert!(found);
            cliff_section_feet(&k, &fs.solver, &point, usize::from(reversed))
        };
        let reference = solve(0.4 * std::f64::consts::SQRT_2, Some(0.25), false)?;
        let exact = [Point3::new(9.75, 0.0, 0.0), Point3::new(10.0, 0.0, 0.25)];
        for (found, expected) in reference.into_iter().zip(exact) {
            assert!(found.distance(expected) < 1e-7, "{found:?}");
        }
        let compatible = solve(0.25 * std::f64::consts::SQRT_2, None, true)?;
        check_cliff_section(reference, compatible, 1e-7)?;

        let too_wide = solve(0.5 * std::f64::consts::SQRT_2, None, true)?;
        let refused = check_cliff_section(reference, too_wide, 1e-7).unwrap_err();
        assert_eq!(refused.kind(), crate::error::ErrorKind::JoinOffsetsDiffer);
        let [a, mut b] = compatible;
        b.x = f64::NAN;
        assert!(check_cliff_section(reference, [a, b], 1e-7).is_err());
        Ok(())
    }

    /// The ends of a curve.
    fn curve_ends(k: &Kernel, c: &Curve) -> (Point3, Point3) {
        let ivl = c.natural_interval();
        (
            c.evaluate_point(k, ivl.min()).unwrap(),
            c.evaluate_point(k, ivl.max()).unwrap(),
        )
    }

    /// Two rails at the vertex at the origin of the xy plane, the first leaving along x, the
    /// second along `leaving` (y, or y tilted off it), each `offset` from its edge to the side
    /// `binormals` gives, with the second edge's curvature `curvature` and both edges'
    /// tolerance 1e-5.
    fn corner_rails(
        binormals: [Vec3; 2],
        leaving: Vec3,
        curvature: f64,
        offset: f64,
    ) -> [RailAtVertex; 2] {
        let rail = |leaving: Vec3, binormal: Vec3, curvature: f64| RailAtVertex {
            point: Point3::new(0.0, 0.0, 0.0),
            leaving,
            binormal,
            curvature,
            offset,
            tolerance: 1e-5,
        };
        [
            rail(Vec3::X, binormals[0], 0.0),
            rail(leaving, binormals[1], curvature),
        ]
    }

    /// #25628: at the reflex corner of a face between two straight edges (a square notch's
    /// back edge and side edge on the top face), with rails 0.05 off each, the rails as lines
    /// cross at (-0.05, -0.05), behind both, so the guess is the midpoint of the rails' points
    /// at the vertex, (-0.025, -0.025). The side edge, a line on a B-spline curve, evaluated to
    /// a curvature of rounding noise, -2.337e-25 per mm, leaving the vertex 3.7e-15 off y. As a
    /// circle its rail met the back edge's rail again 8.6e24 mm on along x, and the tilt put
    /// that crossing 3e10 ahead along the side edge too, so it was taken. A gently curved edge
    /// (radius 10 m, 5e-7 mm off its tangent over the corner's 0.1 mm reach, under the
    /// tolerance) is the line too.
    #[test]
    fn a_rail_straight_within_its_tolerance_is_its_line_at_a_concave_corner() {
        let away = [-Vec3::Y, -Vec3::X];
        let mid = Point3::new(-0.025, -0.025, 0.0);
        let tilted = Vec3::new(3.700_743_415_417_048e-15, 1.0, 0.0);
        for leaving in [Vec3::Y, tilted, Vec3::new(-3.7e-15, 1.0, 0.0)] {
            for curvature in [0.0, -2.337e-25, 2.337e-25, 1.1e-13, -1e-4, 1e-4] {
                let x = rails_crossing(corner_rails(away, leaving, curvature, 0.05), None);
                assert!(x.distance(mid) < 1e-15, "{leaving:?} {curvature}: {x:?}");
            }
        }
    }

    /// A rail that bends more than its tolerance over the corner keeps its circle. The convex
    /// corner of a straight edge along x and an arc of radius 10 leaving the vertex along y,
    /// curving towards +x, both rounded 2 into the face between them: the line's rail is
    /// y = 2, the arc's rail the circle of radius 8 about (10, 0). They cross at
    /// x = 10 - sqrt(8^2 - 2^2) = 10 - sqrt(60) and at 10 + sqrt(60), both ahead along both
    /// rails. The first is nearer the rails' points at the vertex, (0, 2) and (2, 0). As lines
    /// the rails would cross at (2, 2).
    #[test]
    fn a_curved_rail_keeps_its_circle() {
        let x = rails_crossing(corner_rails([Vec3::Y, Vec3::X], Vec3::Y, 0.1, 2.0), None);
        let expected = Point3::new(10.0 - 60.0_f64.sqrt(), 2.0, 0.0);
        assert!(x.distance(expected) < 1e-12, "{x:?}");
    }

    /// A 45 degree chamfer's top edge running tangent into a cone's rim of radius 7.5 whose
    /// wall rises 2 per 1 of radius, both rounded 1 into the top face, the side edge between
    /// the chamfer and the cone leaving the vertex along the chamfer's edge: the chamfer closes
    /// to a point there. With the vertex at the origin, the chamfer's edge leaving along x and
    /// the rim along -x, curving away from the rails about (0, -7.5): the chamfer's rail is
    /// y = tan 22.5 = sqrt 2 - 1, the rim's the circle of radius 7.5 + tan(atan(2) / 2) =
    /// 7.5 + (sqrt 5 - 1) / 2 about (0, -7.5). They cross at x = +-sqrt(R^2 - (7.5 + s)^2),
    /// ahead along one rail and behind along the other, so none is ahead along both and the
    /// guess was the midpoint, (0, (s + t) / 2), as far from one crossing as the other. The
    /// cone's round runs on past the vertex under the chamfer's: their crossing is the one
    /// ahead along the chamfer's rail.
    #[test]
    fn a_rail_whose_face_closes_at_the_vertex_meets_the_other_ahead_of_it() {
        let s = 2.0_f64.sqrt() - 1.0;
        let t = (5.0_f64.sqrt() - 1.0) / 2.0;
        let rail = |leaving: Vec3, curvature: f64, offset: f64| RailAtVertex {
            point: Point3::new(0.0, 0.0, 0.0),
            leaving,
            binormal: Vec3::Y,
            curvature,
            offset,
            tolerance: 1e-5,
        };
        let rails = [rail(Vec3::X, 0.0, s), rail(-Vec3::X, -1.0 / 7.5, t)];
        let (rt, rs) = (7.5 + t, 7.5 + s);
        let along = (rt * rt - rs * rs).sqrt();
        let x = rails_crossing(rails, Some(0));
        assert!(x.distance(Point3::new(along, s, 0.0)) < 1e-12, "{x:?}");
        let x = rails_crossing([rails[1], rails[0]], Some(1));
        assert!(x.distance(Point3::new(along, s, 0.0)) < 1e-12, "{x:?}");
        let x = rails_crossing(rails, None);
        assert!(
            x.distance(Point3::new(0.0, (s + t) / 2.0, 0.0)) < 1e-15,
            "{x:?}"
        );
    }

    /// Review r2 M3 of #18352: an extrusion lying in a plane reaches the general
    /// intersector here (no end points: neither tracer runs), whose plane / extrusion
    /// dispatch answers the coincident region's boundary. The intersection keeps the
    /// general intersection's answer instead, in both orders, as before that
    /// dispatch answered the region.
    #[test]
    fn plane_and_extrusion_in_it_keep_the_general_intersection() {
        use crate::geom::vector2d::Vec2;
        use crate::nurbs::crv_basic::Curve as NurbCurve;
        use crate::nurbs::math::{CPoint, NOW};
        use crate::surface::plane::Plane;
        use crate::surface::surf_of_extrusion::SurfOfExtrusion;
        use crate::surface::surface::p1::SurfaceIntersectContext;
        use crate::surface::surface::p2::{base_global_surface_intersect_in, TsectCurveType};
        use crate::surface::surface::p4::NoObject;
        let k = Kernel::default();
        let pw = vec![
            CPoint::new(0.0, 0.0, 0.0, NOW),
            CPoint::new(1.0, 0.0, 0.0, NOW),
            CPoint::new(2.0, 0.0, 1.0, NOW),
        ];
        let nurb = NurbCurve::new(pw, 1, vec![0.0, 0.0, 1.0, 2.0, 2.0]).unwrap();
        let gen = Curve::from(BSplineCurve::from_nurb(nurb, 3, false));
        let ext = Surface::from(SurfOfExtrusion::create_canonical(&k, gen, Vec3::Y).unwrap());
        let dom = Extent2d::from_bounds(-5.0, -5.0, 5.0, 5.0);
        let mut plane = Plane::new(Point3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1.0, 1.0), &dom);
        plane.make_nurb().unwrap();
        let plane = Surface::from(plane);
        let (tol, ang) = (1e-6, 0.1);
        for (s1, s2) in [(&plane, &ext), (&ext, &plane)] {
            let d1 = s1.natural_uv_domain_with_nurb(&k).unwrap();
            let d2 = s2.natural_uv_domain_with_nurb(&k).unwrap();
            // the dispatch the general intersector reaches answers the region
            let dispatched = s1
                .global_surface_intersect(&k, &d1, s2, &d2, [true, true], Some(tol), Some(ang))
                .unwrap();
            assert!(dispatched
                .curve_types
                .contains(&TsectCurveType::RegionBoundary));
            // the general intersection, as the dispatch ran before
            let tol_in = match s1.kind() {
                SurfaceKind::Plane(_) => tol,
                _ => approx_tol3d(&k, tol),
            };
            let general = base_global_surface_intersect_in::<NoObject>(
                &k,
                s1,
                &d1,
                s2,
                &d2,
                [true, true],
                Some(tol_in),
                Some(ang),
                None::<SurfaceIntersectContext<'_, NoObject>>,
            )
            .unwrap();
            assert!(!general
                .curve_types
                .contains(&TsectCurveType::RegionBoundary));
            assert!(!general.curves_3d.is_empty());
            let got = srf_srf_intersection_with_context(
                &k,
                None,
                None,
                None,
                None,
                s1,
                s2,
                tol,
                ang,
                // nearest the origin: the region's directrix x = 0 there, which the
                // general intersection does not hold
                SrfSrfOptions {
                    ref_point: Some(Point3::ZERO),
                    ..SrfSrfOptions::default()
                },
                None,
            );
            let wanted: Vec<_> = general
                .curves_3d
                .iter()
                .map(|c| curve_ends(&k, c))
                .collect();
            match got.ok().and_then(|g| g.curve_3d) {
                Some(c) => {
                    let (a, b) = curve_ends(&k, &c);
                    assert!(
                        wanted
                            .iter()
                            .any(|&(p, q)| (a.distance(p) <= 1e-9 && b.distance(q) <= 1e-9)
                                || (a.distance(q) <= 1e-9 && b.distance(p) <= 1e-9)),
                        "{a:?}-{b:?} not among {wanted:?}"
                    );
                }
                None => panic!("no curve: {wanted:?}"),
            }
        }
    }

    /// The point at `deg` degrees on the cylinder's circle at height 5.
    fn on_circle(deg: f64) -> Point3 {
        let t = deg.to_radians();
        Point3::new(10.0 * det::cos(t), 10.0 * det::sin(t), 5.0)
    }

    /// A curve through a closed candidate's closure may go without a UV curve only on a
    /// surface closed across the closure's point: on the cylinder's seam, not beside it, not on
    /// a plane (closed in neither direction) and not without a closure. The old test took a
    /// missing UV curve on every surface the moment the curve ran through a closure.
    #[test]
    fn a_curve_through_its_closure_needs_a_seam_there_to_go_without_a_uv_curve() {
        let k = Kernel::default();
        let tol = 1e-6;
        let cylinder = seamed_cylinder(&k, 5.0);
        let domain = cylinder.natural_uv_domain_with_nurb(&k).unwrap();
        // on the seam, and within the tolerance of it
        assert!(on_closed_seam(&k, &cylinder, &domain, Some(on_circle(5.0)), tol).unwrap());
        let t = 5.0_f64.to_radians();
        let near = on_circle(5.0) + Vec3::new(det::cos(t), det::sin(t), 0.0) * (0.5 * tol);
        assert!(on_closed_seam(&k, &cylinder, &domain, Some(near), tol).unwrap());
        // beside it (10 degrees off and more, and 1e-3 along the circle) and no closure at all
        for deg in [15.0, -5.0, 180.0, 5.0 + 1e-4_f64.to_degrees()] {
            assert!(
                !on_closed_seam(&k, &cylinder, &domain, Some(on_circle(deg)), tol).unwrap(),
                "{deg} degrees"
            );
        }
        assert!(!on_closed_seam(&k, &cylinder, &domain, None, tol).unwrap());
        // a plane through the seam's point: closed in neither direction
        let frame = Axis2Placement::new(
            Point3::new(0.0, 0.0, 5.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        let mut plane = Plane::create_canonical(&frame).unwrap();
        let mut pd = Extent2d::default();
        pd.set_min_max_coords(-30.0, -30.0, 30.0, 30.0).unwrap();
        plane.adjust_step_uv_domain(&pd).unwrap();
        let plane = Surface::from(plane);
        let plane_domain = plane.natural_uv_domain_with_nurb(&k).unwrap();
        assert!(!on_closed_seam(&k, &plane, &plane_domain, Some(on_circle(5.0)), tol).unwrap());
    }

    /// solidcraft#27122: a trace of the plane z = 5 with the cylinder that stopped on the
    /// cylinder's seam stopped short of an end off the seam, however near: 0.0013 along the
    /// circle, within the trace's end allowance of 100 times the tolerance. It reached an end on
    /// the seam (0.002 up the seam's line), and a stop off the seam is no stop at it. An end
    /// 0.01 off the cylinder (more than 100 times the tolerance) is no end on it, and a stop at
    /// a sphere's pole, where every meridian meets the seam's, is no stop at the domain's side.
    #[test]
    fn a_trace_stopped_at_a_seam_is_short_of_an_end_off_it_however_near() {
        let k = Kernel::default();
        let tol = 4e-5;
        let cylinder = seamed_cylinder(&k, 5.0);
        let cylinder_domain = cylinder.natural_uv_domain_with_nurb(&k).unwrap();
        let frame = Axis2Placement::new(
            Point3::new(0.0, 0.0, 5.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        let mut plane = Plane::create_canonical(&frame).unwrap();
        let mut pd = Extent2d::default();
        pd.set_min_max_coords(-30.0, -30.0, 30.0, 30.0).unwrap();
        plane.adjust_step_uv_domain(&pd).unwrap();
        let plane = Surface::from(plane);
        let plane_domain = plane.natural_uv_domain_with_nurb(&k).unwrap();
        let surfaces = [(&plane, &plane_domain), (&cylinder, &cylinder_domain)];
        let stop = on_circle(5.0);
        // 0.0013 along the circle before the seam: within 100 tol of the stop, off the seam
        let off = on_circle(5.0 - (0.0013_f64 / 10.0).to_degrees());
        assert!(off.distance(stop) < 100.0 * tol);
        assert!(stops_short_at_seam(&k, stop, off, surfaces, tol).unwrap());
        // an end on the seam's line
        let on = stop + Vec3::new(0.0, 0.0, 0.002);
        assert!(!stops_short_at_seam(&k, stop, on, surfaces, tol).unwrap());
        // a stop off the seam
        assert!(!stops_short_at_seam(&k, on_circle(20.0), off, surfaces, tol).unwrap());
        // an end 0.01 out from the cylinder, off its seam: the cylinder does not take it
        let t = 5.0_f64.to_radians();
        let outside = off + Vec3::new(det::cos(t), det::sin(t), 0.0) * 0.01;
        assert!(!on_closed_seam(&k, &cylinder, &cylinder_domain, Some(outside), tol).unwrap());
        assert!(!stops_short_at_seam(&k, stop, outside, surfaces, tol).unwrap());
        // the sphere of radius 10 about the origin, its poles on z and its seam's meridian in
        // the half-plane y = 0, x > 0: its north pole is on the seam and is a pole; an end
        // 0.002 from it in x and 0.001 in y is off the seam's meridian by about 0.001
        let sphere_frame = Axis2Placement::new(
            Point3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        let sphere = Surface::from(
            crate::surface::sphere::Sphere::create_canonical(&k, &sphere_frame, 10.0).unwrap(),
        );
        let sphere_domain = sphere.natural_uv_domain_with_nurb(&k).unwrap();
        let pole = Point3::new(0.0, 0.0, 10.0);
        let by_pole = Point3::new(0.002, 0.001, (100.0_f64 - 0.000_005).sqrt());
        assert!(on_closed_seam(&k, &sphere, &sphere_domain, Some(pole), tol).unwrap());
        assert!(!on_closed_seam(&k, &sphere, &sphere_domain, Some(by_pole), tol).unwrap());
        assert!(at_closed_pole(&k, &sphere, &sphere_domain, pole, tol).unwrap());
        assert!(!at_closed_pole(&k, &sphere, &sphere_domain, by_pole, tol).unwrap());
        assert!(!at_closed_pole(&k, &cylinder, &cylinder_domain, stop, tol).unwrap());
        let at_pole = [(&plane, &plane_domain), (&sphere, &sphere_domain)];
        assert!(!stops_short_at_seam(&k, pole, by_pole, at_pole, tol).unwrap());
    }

    /// solidcraft#27122 review: a closed iso-line that only crosses itself is no pole. The
    /// figure eight of the cubic Bézier loops (0,0) (4,4) (4,-4) (0,0) to the right and
    /// (0,0) (-4,4) (-4,-4) (0,0) to the left, each split at its middle (de Casteljau: the
    /// tips (3,0) and (-3,0)), run from the right tip (u from 0 to 4, one piece per unit; the
    /// tangents at both ends 3 ((3,-1) - (3,0)) = (0,-3): closed), extruded from z = 0 to 1.
    /// Its u iso-line through (0,0,0.5) at u = 1 meets that point again halfway round (u = 3),
    /// where the single halfway sample took it for a pole; a quarter round on, at u = 2 or 4
    /// (0), it is (-3,0,0.5) or (3,0,0.5), 3 from it. The sphere's pole and the cylinder's seam
    /// point above keep their answers.
    #[test]
    fn a_closed_iso_line_crossing_itself_is_no_pole() {
        use crate::nurbs::b_spline_curve::KnotType;
        use crate::nurbs::b_spline_surface::{
            BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData,
        };
        let k = Kernel::default();
        let tol = 4e-5;
        let eight = [
            (3.0, 0.0),
            (3.0, -1.0),
            (2.0, -2.0),
            (0.0, 0.0),
            (-2.0, 2.0),
            (-3.0, 1.0),
            (-3.0, 0.0),
            (-3.0, -1.0),
            (-2.0, -2.0),
            (0.0, 0.0),
            (2.0, 2.0),
            (3.0, 1.0),
            (3.0, 0.0),
        ];
        let mut points = Vec::new();
        for (x, y) in eight {
            for z in [0.0, 1.0] {
                points.push(Point3::new(x, y, z));
            }
        }
        let surface = Surface::from(
            BSplineSurface::create_canonical(&CanonicalSurfaceData {
                u_degree: 3,
                v_degree: 1,
                control_points: &points,
                form: BSplineSurfaceForm::Unspecified,
                u_multiplicities: &[4, 3, 3, 3, 4],
                v_multiplicities: &[2, 2],
                u_knots: &[0.0, 1.0, 2.0, 3.0, 4.0],
                v_knots: &[0.0, 1.0],
                knot_type: KnotType::Unspecified,
                weights: None,
                uv_domain: None,
            })
            .unwrap(),
        );
        let domain = surface.natural_uv_domain_with_nurb(&k).unwrap();
        assert!(
            surface
                .is_closed(&k, &domain, SurfParamType::U, None, false)
                .unwrap()
                .0
        );
        let crossing = Point3::new(0.0, 0.0, 0.5);
        for u in [1.0, 3.0] {
            let at = surface.evaluate_point(&k, Point2::new(u, 0.5)).unwrap();
            assert!(at.distance(crossing) <= 1e-12, "u = {u}: {at:?}");
        }
        for (u, x) in [(0.0, 3.0), (2.0, -3.0), (4.0, 3.0)] {
            let at = surface.evaluate_point(&k, Point2::new(u, 0.5)).unwrap();
            assert!(
                at.distance(Point3::new(x, 0.0, 0.5)) <= 1e-12,
                "u = {u}: {at:?}"
            );
        }
        assert!(!at_closed_pole(&k, &surface, &domain, crossing, tol).unwrap());
    }

    /// The unit cylinder about y with its seam at 45 degrees from x towards z (`seamed`) and the
    /// unit cylinder about x (its seam along -z, away from the points here), as the two-point
    /// tracer takes them: their intersection's branch in the plane x = y is the ellipse
    /// `(cos s, cos s, sin s)`, which crosses `seamed`'s seam at s = 45 degrees, at the speed
    /// `sqrt(1 + sin^2 s)`, `sqrt(1.5)` there. The curve between the branch's points at `from`
    /// and `to` degrees, its start's tangent the given direction.
    fn traced_on_branch(k: &Kernel, from: f64, to: f64, tol: f64) -> SrfSrfCurves {
        let r = 0.5_f64.sqrt();
        let seamed = unit_cylinder(
            k,
            Point3::new(0.0, -5.0, 0.0),
            Vec3::new(r, 0.0, r),
            Vec3::new(r, 0.0, -r),
        );
        let about_x = unit_cylinder(
            k,
            Point3::new(-5.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, -1.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        assert!(on_closed_seam(k, &seamed.0, &seamed.1, Some(on_branch(1.0, 45.0)), tol).unwrap());
        let s = from.to_radians();
        let mut dir = Vec3::new(-det::sin(s), -det::sin(s), det::cos(s));
        srf_srf_intersection_with_context(
            k,
            Some(on_branch(1.0, from)),
            Some(on_branch(1.0, to)),
            Some(&mut dir),
            None,
            &seamed.0,
            &about_x.0,
            tol,
            0.1,
            SrfSrfOptions::default(),
            None,
        )
        .unwrap()
    }

    /// solidcraft#27122 end to end: the two-point trace of `traced_on_branch` stops at the
    /// seam. An end past the seam within the trace's end allowance (100 times the tolerance
    /// 4e-5, 0.004) used to be taken as reached, and the curve ended short of it. Now the curve
    /// runs on across the seam to the end, for every gap from just over the tolerance (5e-5)
    /// up to the allowance (0.0033, the issue's R0.14), with no UV curve on the seamed cylinder
    /// (the merge cuts it there). The same from a start just before the seam (both ends within
    /// the allowance of it: the trace from the start is a piece of its own, not the start). An
    /// end before the seam is the plain trace, with both UV curves.
    #[test]
    fn a_curve_ending_just_past_a_seam_runs_on_across_it_to_its_end() {
        let k = Kernel::default();
        let tol = 4e-5;
        // the branch's angle `gap` along it from the seam
        let along = |gap: f64| 45.0 + (gap / 1.5_f64.sqrt()).to_degrees();
        for gap in [5e-5, 1e-4, 5e-4, 1e-3, 2e-3, 3.3e-3] {
            for from in [0.0, along(-3e-3)] {
                let (start, end) = (on_branch(1.0, from), on_branch(1.0, along(gap)));
                let got = traced_on_branch(&k, from, along(gap), tol);
                let curve = got.curve_3d.expect("a curve");
                let (a, b) = curve_ends(&k, &curve);
                assert!(
                    a.distance(start) <= tol && b.distance(end) <= tol,
                    "gap {gap}, from {from}: {} {}",
                    a.distance(start),
                    b.distance(end)
                );
                assert!(got.uv_curve1.is_none(), "gap {gap}, from {from}");
                assert!(got.uv_curve2.is_some(), "gap {gap}, from {from}");
            }
        }
        // an end 0.002 before the seam: the trace reaches it
        let (start, end) = (on_branch(1.0, 0.0), on_branch(1.0, along(-2e-3)));
        let got = traced_on_branch(&k, 0.0, along(-2e-3), tol);
        let curve = got.curve_3d.expect("a curve");
        let (a, b) = curve_ends(&k, &curve);
        assert!(
            a.distance(start) <= tol && b.distance(end) <= tol,
            "{a:?} {b:?}"
        );
        assert!(got.uv_curve1.is_some() && got.uv_curve2.is_some());
    }

    #[test]
    fn a_side_edge_chain_keeps_every_default_guess_after_the_corner_section() {
        let defaults = [0.4, 0.05, 0.1, 0.23, 0.5, 0.77, 0.9, 0.95, 0.99];
        // further along a chain: the corner's guess first, then all nine defaults, the
        // radius-based one included
        let chain: Vec<f64> = rail_end_guesses(Some(0.7), false, &defaults).collect();
        assert_eq!(chain.len(), 10);
        assert_eq!(chain[0], 0.7);
        assert_eq!(chain[1..], defaults);
        // at the corner's own side edge it takes the radius-based guess's place
        let at_corner: Vec<f64> = rail_end_guesses(Some(0.7), true, &defaults).collect();
        assert_eq!(at_corner.len(), 9);
        assert_eq!(at_corner[0], 0.7);
        assert_eq!(at_corner[1..], defaults[1..]);
        // without a corner guess the defaults are tried as they are, on either edge
        for edge in [false, true] {
            let none: Vec<f64> = rail_end_guesses(None, edge, &defaults).collect();
            assert_eq!(none, defaults);
        }
    }

    #[test]
    fn live_solver_lookup_retains_virtuals_and_actual_identity() {
        struct Derived(FilletSolver);
        impl FilletSolverOps for Derived {
            fn as_solver_ops(&mut self) -> &mut dyn FilletSolverOps {
                self
            }

            fn solver(&self) -> &FilletSolver {
                &self.0
            }
            fn solver_mut(&mut self) -> &mut FilletSolver {
                &mut self.0
            }
            fn jacobian_size(&self) -> Result<usize> {
                Ok(7)
            }
        }
        let id = FilletSolverId(37);
        let mut derived = Derived(FilletSolver::new(1e-5, 1e-3, 0.01));
        let mut table = RailSolvers::Live(id, &mut derived);
        assert_eq!(
            table.solver_ops_mut(id).unwrap().jacobian_size().unwrap(),
            7
        );
        table.solver_mut(id).unwrap().set_extension_factor(4.5);
        assert_eq!(table.solver(id).unwrap().extension_factor(), 4.5);
        assert!(matches!(
            table.solver_ops_mut(FilletSolverId(0)),
            Err(SolidError::InvalidInput { .. })
        ));
        assert_eq!(derived.0.extension_factor(), 4.5);
    }

    #[test]
    fn geometry_offsets_precede_solver_resolution() {
        let k = Kernel::default();
        let mut fb = FilletBrep::new();
        let mut geom =
            super::super::p1::FilletGeom::new(&k, None, super::super::p1::FilletGeomType::Default)
                .unwrap();
        geom.solver = Some(FilletSolverId(91));
        geom.off_surfs[0] = Some(
            crate::blend::fillet_custom_solver::OffsetSurface::new(
                &k,
                2.75,
                bilinear(0.0),
                crate::blend::fillet_custom_solver::SurfaceId::Free(8),
                crate::surface::offset_surface::SS_UNKNOWN,
            )
            .unwrap(),
        );
        let g = fb.add_geom(geom);
        // An empty table: the geometry's own offset surface is read before the
        // solver is resolved, so reaching the solver at all would be an error here.
        let table = RailSolvers::Indexed(&mut []);
        assert_eq!(
            table
                .offset_surface(&fb, g, 0)
                .unwrap()
                .unwrap()
                .offset_distance(),
            2.75
        );
        assert!(matches!(
            table.offset_surface(&fb, g, 1),
            Err(SolidError::InvalidInput { .. })
        ));
    }

    fn bilinear(z: f64) -> Surface {
        // a plane at height z with its NURB
        let mut p = Plane::from_normal(Point3::new(0.0, 0.0, z), Vec3::new(0.0, 0.0, 1.0));
        p.make_nurb().unwrap();
        Surface::from(p)
    }

    #[test]
    fn srf_srf_of_parallel_planes_fails() {
        let k = Kernel::default();
        let a = bilinear(0.0);
        let b = bilinear(1.0);
        let r = srf_srf_intersection(
            &k,
            None,
            None,
            None,
            None,
            &a,
            &b,
            1e-6,
            0.5,
            SrfSrfOptions::default(),
        );
        assert!(r.is_err());
    }

    #[test]
    fn destroy_geom_clears_members() {
        let k = Kernel::default();
        let mut fb = FilletBrep::new();
        let geom =
            super::super::p1::FilletGeom::new(&k, None, super::super::p1::FilletGeomType::Default)
                .unwrap();
        let g = fb.add_geom(geom);
        fb.geom_mut(g).unwrap().center_line_curve = Some(
            BSplineCurve::create_line_segment(
                3,
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
            )
            .unwrap()
            .into(),
        );
        fb.destroy_geom(g).unwrap();
        assert!(fb.geom(g).unwrap().center_line_curve.is_none());
        assert!(fb.geom(g).unwrap().vertices.is_empty());
    }

    /// The setback is measured from the filleted vertex along the edge (WR-445), also on an
    /// edge whose primary edge use runs against its curve, where upstream measures from the
    /// far vertex whichever end is filleted.
    #[test]
    fn a_setback_is_measured_from_the_filleted_vertex() {
        let mut k = Kernel::default();
        let target =
            crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 60.0, 40.0, 20.0)
                .unwrap();
        let dist = 8.0;
        // (the edge runs against its curve, the distance of the setback point from where it
        // belongs) for each end of each edge of the box
        let errors = |k: &Kernel| {
            let mut out = Vec::new();
            for e in crate::topology::brep::p1::edges(&target, None).unwrap() {
                let (start, end) = edge::start_end_vertices(&target, e).unwrap();
                let against = edge::vertex(&target, e).unwrap() != start;
                for (cp, other) in [(start, end), (end, start)] {
                    let cp_pt = vertex::point(&target, cp.unwrap()).unwrap();
                    let other_pt = vertex::point(&target, other.unwrap()).unwrap();
                    let expected = cp_pt + (other_pt - cp_pt) * (dist / cp_pt.distance(other_pt));
                    let (orig, _) = set_back_frame(k, &target, e, cp, dist, "test").unwrap();
                    out.push((against, orig.distance(expected)));
                }
            }
            out
        };

        let found = errors(&k);
        assert!(
            found.iter().any(|&(against, _)| against),
            "no edge runs against its curve"
        );
        assert!(found.iter().all(|&(_, err)| err < 1e-9), "{found:?}");
    }

    /// The setback walks the edge's own interval, not its curve's natural interval (WR-445):
    /// each box edge's curve is replaced by a line running 10 past both its ends, the edge
    /// keeping the middle part as its interval. Upstream walks from the natural interval's
    /// start, 10 outside the edge, from either end.
    #[test]
    fn a_setback_walks_the_edges_own_interval() {
        let mut k = Kernel::default();
        let mut target =
            crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 60.0, 40.0, 20.0)
                .unwrap();
        let (dist, past) = (8.0, 10.0);
        let edges = crate::topology::brep::p1::edges(&target, None).unwrap();
        for &e in &edges {
            let (start, end) = edge::start_end_vertices(&target, e).unwrap();
            let a = vertex::point(&target, start.unwrap()).unwrap();
            let b = vertex::point(&target, end.unwrap()).unwrap();
            let len = a.distance(b);
            let dir = (b - a) * (1.0 / len);
            let line = Curve::from(crate::curve::line::Line::from_points(
                a - dir * past,
                b + dir * past,
                3,
            ));
            let total = len + 2.0 * past;
            let data = target.edge_mut(e).unwrap();
            data.curve = Some(line);
            data.interval = Extent1d::from_min_max(past / total, (past + len) / total);
        }
        let errors = |k: &Kernel| {
            let mut out = Vec::new();
            for &e in &edges {
                let natural = edge::curve(&target, e).unwrap().unwrap().natural_interval();
                let own = edge::interval(&target, e).unwrap();
                assert!(
                    own.min() > natural.min() && own.max() < natural.max(),
                    "{own:?} in {natural:?}"
                );
                let (start, end) = edge::start_end_vertices(&target, e).unwrap();
                for (cp, other) in [(start, end), (end, start)] {
                    let cp_pt = vertex::point(&target, cp.unwrap()).unwrap();
                    let other_pt = vertex::point(&target, other.unwrap()).unwrap();
                    let expected = cp_pt + (other_pt - cp_pt) * (dist / cp_pt.distance(other_pt));
                    let (orig, _) = set_back_frame(k, &target, e, cp, dist, "test").unwrap();
                    out.push(orig.distance(expected));
                }
            }
            out
        };

        let fixed = errors(&k);
        assert!(fixed.iter().all(|&err| err < 1e-9), "{fixed:?}");
    }

    #[test]
    fn vertex_calculators_need_a_corner() {
        let k = Kernel::default();
        let mut fb = FilletBrep::new();
        let v = fb
            .brep_mut()
            .add_vertex(Point3::new(0.0, 0.0, 0.0))
            .unwrap();
        fb.insert_fillet_vertex(v, super::super::p1::FilletVertex::new(&k, None));
        let mut target = Brep::new();
        let mut solvers: Vec<FilletSolver> = Vec::new();
        // #13790, #15034, #19810: the caller's input (this vertex, built with the public
        // API, has no corner), keeping the status of the bare `Upstream` it replaced
        let no_corner = |r: Result<()>, op: &'static str| {
            let e = r.unwrap_err();
            assert_eq!(
                (e.operation(), e.blend_failure()),
                (op, Some(&BlendFailure::FilletVertexWithoutCorner))
            );
            assert_eq!(e.kind(), crate::error::ErrorKind::InvalidInput);
            assert!(!e.is_defect());
            assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
        };
        let none = CornerLookup::default();
        no_corner(
            fb.calc_rail_int_rail(&k, v, none, &mut solvers, &mut target),
            OP_RAIL_RAIL,
        );
        no_corner(
            fb.calc_rail_int_edgeuse(&k, v, None, none, &mut solvers, &mut target),
            OP_RAIL_EU,
        );
        no_corner(
            fb.calc_vert_on_cross_section(&k, v, None, none, &mut solvers, &mut target),
            OP_CROSS,
        );
        no_corner(
            fb.calc_set_back_vert(&k, v, none, &mut solvers, &target),
            OP_SETBACK,
        );
        // with a corner: no rail geometries is SM_ERR; without a corner store (an
        // empty table) the corner id is not in the table
        fb.fillet_vertex_mut(v)
            .unwrap()
            .set_fillet_corner(Some(FilletCornerId(0)));
        let e = fb
            .calc_rail_int_rail(&k, v, none, &mut solvers, &mut target)
            .unwrap_err();
        assert_eq!(
            (e.operation(), e.blend_failure()),
            (
                OP_RAIL_RAIL,
                Some(&BlendFailure::FilletSetUpInvalid(FilletSetUp::VertexGeoms))
            )
        );
        assert_eq!(e.kind(), crate::error::ErrorKind::InvalidInput);
        assert_eq!(e.upstream_status(), Some(1001));
        let e = fb
            .calc_rail_int_edgeuse(&k, v, None, none, &mut solvers, &mut target)
            .unwrap_err();
        // the NULL corner (`CornerLookup::corner`, p1): a stage failure (#15034)
        assert_eq!(
            (
                e.operation(),
                e.kind() == crate::error::ErrorKind::StageFailed && e.is_defect()
            ),
            ("blend::fillet_geom::p1::CornerLookup::corner", true),
            "{e:?}"
        );
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
        // an id outside the table is the NULL corner (`CornerLookup::corner`, p1, a stage
        // failure since #15034); a corner in it gets to the geometry check
        let e = fb
            .calc_set_back_vert(&k, v, CornerLookup::table(&[]), &mut solvers, &target)
            .unwrap_err();
        assert_eq!(
            (
                e.operation(),
                e.kind() == crate::error::ErrorKind::StageFailed && e.is_defect()
            ),
            ("blend::fillet_geom::p1::CornerLookup::corner", true),
            "{e:?}"
        );
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
        let corners = [FilletCorner::new(
            crate::blend::fillet_corner::p3::FilletCornerKind::FourByThree,
            None,
            None,
            None,
            1e-6,
            1e-3,
        )];
        let table = CornerLookup::table(&corners);
        for (r, expected) in [
            (
                fb.calc_rail_int_edgeuse(&k, v, None, table, &mut solvers, &mut target),
                OP_RAIL_EU,
            ),
            (
                fb.calc_vert_on_cross_section(&k, v, None, table, &mut solvers, &mut target),
                OP_CROSS,
            ),
            (
                fb.calc_set_back_vert(&k, v, table, &mut solvers, &target),
                OP_SETBACK,
            ),
        ] {
            let e = r.unwrap_err();
            assert_eq!(
                (e.operation(), e.blend_failure()),
                (
                    expected,
                    Some(&BlendFailure::FilletSetUpInvalid(FilletSetUp::VertexGeoms))
                )
            );
            assert_eq!(e.kind(), crate::error::ErrorKind::InvalidInput);
            assert!(!e.is_defect());
            assert_eq!(e.upstream_status(), Some(1001));
        }
    }

    /// The cylinder of radius 1 about the line through `origin` along `seam x across`, 10 long
    /// from `origin`, its seam along `seam` from the axis.
    fn unit_cylinder(k: &Kernel, origin: Point3, seam: Vec3, across: Vec3) -> (Surface, Extent2d) {
        let frame = Axis2Placement::new(origin, seam, across);
        let mut cylinder = Cone::create_canonical_cylinder(k, &frame, 1.0).unwrap();
        let mut domain = Extent2d::default();
        domain.set_min_max_coords(0.0, 0.0, 360.0, 10.0).unwrap();
        cylinder.adjust_step_uv_domain(k, &domain).unwrap();
        let surface = Surface::from(cylinder);
        let domain = surface.natural_uv_domain_with_nurb(k).unwrap();
        (surface, domain)
    }

    /// The ellipse `(cos s, ±cos s, sin s)` over `from..to` degrees: a branch of the
    /// intersection of the unit cylinders about y and about x, in the plane x = ±y.
    fn branch(k: &Kernel, sign: f64, from: f64, to: f64) -> Curve {
        use crate::curve::ellipse::{Ellipse, EllipseOptions};
        let x = Vec3::new(1.0, sign, 0.0) / 2.0_f64.sqrt();
        let domain = Extent1d::from_min_max(from, to);
        let opts = EllipseOptions::default();
        let e = Ellipse::new(
            k,
            Point3::ZERO,
            x,
            Vec3::new(0.0, 0.0, 1.0),
            domain,
            2.0_f64.sqrt(),
            1.0,
            &opts,
        );
        Curve::from(e.unwrap())
    }

    fn candidate(curve_3d: Curve) -> Candidate {
        Candidate {
            curve_3d,
            uv_curve1: None,
            uv_curve2: None,
            through: None,
        }
    }

    /// The two surfaces of a pair, each with its domain, as the intersectors take them.
    fn surfaces<'a>(
        a: &'a (Surface, Extent2d),
        b: &'a (Surface, Extent2d),
    ) -> [(&'a Surface, &'a Extent2d); 2] {
        [(&a.0, &a.1), (&b.0, &b.1)]
    }

    fn on_branch(sign: f64, deg: f64) -> Point3 {
        let s = deg.to_radians();
        Point3::new(det::cos(s), sign * det::cos(s), det::sin(s))
    }

    /// #21416 review: two candidates that meet on a closed surface's seam are joined only where
    /// the meeting point is a regular point of the intersection and the two run on through it.
    /// The unit cylinders about y (`a`) and about x (`b`) meet in the ellipses in the planes
    /// x = y and x = -y, which cross at the branch points (0, 0, ±1), where both normals are z.
    /// - With `a`'s seam through (0, 0, 1), the branch x = y from (1, 1, 0) up to it and the
    ///   branch x = -y on from it to (-1, 1, 0) meet on the seam, two different branches turning
    ///   a right angle there: not joined.
    /// - With `a`'s seam at 45 degrees, through the regular point at 45 degrees of the branch
    ///   x = y (the normals 60 degrees apart), that branch cut there is joined, and runs from
    ///   the start to the end.
    /// - The same seam, the piece from 20 to 45 degrees and the piece from 45 back to 0: one
    ///   branch, but the second turns back over the first: not joined.
    /// - The piece from 0 to 45 degrees and a segment from the seam point: it runs on along the
    ///   branch's tangent, kinks 11 degrees off it (beyond the kernel's angle tolerance) or
    ///   leaves across the branch; only the first continues the piece.
    #[test]
    fn candidates_meeting_on_a_seam_are_joined_only_where_they_run_on() {
        let k = Kernel::default();
        let approx_tol = 5e-6;
        let (z, x, y) = (
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        let about_x = unit_cylinder(&k, Point3::new(-5.0, 0.0, 0.0), -z, y);
        let top = unit_cylinder(&k, Point3::new(0.0, -5.0, 0.0), z, x);
        let r = 0.5_f64.sqrt();
        let at_45 = unit_cylinder(
            &k,
            Point3::new(0.0, -5.0, 0.0),
            Vec3::new(r, 0.0, r),
            Vec3::new(r, 0.0, -r),
        );
        // two branches meeting at the branch point (0, 0, 1) on `a`'s seam
        let cands = [
            candidate(branch(&k, 1.0, 0.0, 90.0)),
            candidate(branch(&k, -1.0, 90.0, 180.0)),
        ];
        let (start, end) = (on_branch(1.0, 0.0), on_branch(-1.0, 180.0));
        assert!(on_closed_seam(&k, &top.0, &top.1, Some(z), approx_tol).unwrap());
        let got =
            candidates_across_seam(&k, &cands, start, end, surfaces(&top, &about_x), approx_tol);
        assert!(got.unwrap().is_none());

        // one branch cut at the regular point at 45 degrees, on `a`'s seam
        let seam = on_branch(1.0, 45.0);
        assert!(on_closed_seam(&k, &at_45.0, &at_45.1, Some(seam), approx_tol).unwrap());
        let cands = [
            candidate(branch(&k, 1.0, 0.0, 45.0)),
            candidate(branch(&k, 1.0, 45.0, 80.0)),
        ];
        let (start, end) = (on_branch(1.0, 0.0), on_branch(1.0, 80.0));
        let got = candidates_across_seam(
            &k,
            &cands,
            start,
            end,
            surfaces(&at_45, &about_x),
            approx_tol,
        );
        let joined = got.unwrap().and_then(|c| c.curve_3d).expect("joined");
        let (a, b) = curve_ends(&k, &joined);
        assert!(
            a.distance(start) <= 1e-9 && b.distance(end) <= 1e-9,
            "{a:?} {b:?}"
        );

        // #36541: the same branch cut at the same point with `a`'s seam elsewhere, through
        // (0, 0, 1), and `b`'s through (0, 0, -1): a cut on no seam, joined, with a UV curve on
        // both surfaces
        assert_eq!(
            seams_through(&k, seam, surfaces(&top, &about_x), approx_tol).unwrap(),
            [false, false]
        );
        let got =
            candidates_across_seam(&k, &cands, start, end, surfaces(&top, &about_x), approx_tol)
                .unwrap()
                .expect("joined off the seams");
        assert!(got.uv_curve1.is_some() && got.uv_curve2.is_some());
        let (a, b) = curve_ends(&k, &got.curve_3d.expect("a curve"));
        assert!(
            a.distance(start) <= 1e-9 && b.distance(end) <= 1e-9,
            "{a:?} {b:?}"
        );
        // two branches meeting at the branch point (0, 0, 1) on no seam: still not joined
        assert_eq!(
            seams_through(&k, z, surfaces(&at_45, &about_x), approx_tol).unwrap(),
            [false, false]
        );
        let turned = [
            candidate(branch(&k, 1.0, 0.0, 90.0)),
            candidate(branch(&k, -1.0, 90.0, 180.0)),
        ];
        let got = candidates_across_seam(
            &k,
            &turned,
            on_branch(1.0, 0.0),
            on_branch(-1.0, 180.0),
            surfaces(&at_45, &about_x),
            approx_tol,
        );
        assert!(got.unwrap().is_none());

        // the second piece turns back over the first at the seam
        let cands = [
            candidate(branch(&k, 1.0, 20.0, 45.0)),
            candidate(branch(&k, 1.0, 0.0, 45.0)),
        ];
        let (start, end) = (on_branch(1.0, 20.0), on_branch(1.0, 0.0));
        let got = candidates_across_seam(
            &k,
            &cands,
            start,
            end,
            surfaces(&at_45, &about_x),
            approx_tol,
        );
        assert!(got.unwrap().is_none());

        // a second piece that kinks at the regular point at 45 degrees: a segment leaving it
        // along the branch's tangent `t` runs on; one turned 11 degrees off it toward `n`,
        // still on the branch's side, kinks; one along `n`, across the branch, turns off it
        let first = branch(&k, 1.0, 0.0, 45.0);
        let t = Vec3::new(-1.0, -1.0, 1.0) / 3.0_f64.sqrt();
        let n = Vec3::new(1.0, -1.0, 0.0) / 2.0_f64.sqrt();
        // (at a fit a hundred times looser too: the ball the turn is read over is no wider than
        // the fit, so the kink is still one; #21959 review)
        for tol in [approx_tol, 100.0 * approx_tol] {
            for (dir, runs_on) in [(t, true), (t + n * 0.2, false), (n, false)] {
                let second = Curve::from(crate::curve::line::Line::from_points(
                    seam,
                    seam + dir * 0.1,
                    3,
                ));
                let got = continues_across(&k, [&first, &second], surfaces(&at_45, &about_x), tol);
                assert_eq!(got.unwrap(), runs_on, "{dir:?} at {tol}");
            }
        }
    }
}
