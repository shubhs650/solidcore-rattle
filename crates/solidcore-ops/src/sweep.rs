// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord, clippy::nonminimal_bool)]

pub use ::solidcore_ops1::sweep::*;
pub use ::solidcore_ops2::sweep::*;
pub use ::solidcore_ops3::sweep::*;
pub use ::solidcore_ops4::sweep::*;
pub use ::solidcore_ops6::sweep::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::BTreeMap;
use std::f64::consts::PI;

use solidcore::boolean::api_brep as kboolean;
use solidcore::curve::arc::{self, ArcDefinition};
use solidcore::curve::curve::{compute_crvs_normal, Curve as KCurve, CurveKind};
use solidcore::curve::from_parameters::record_of;
use solidcore::curve::line::Line;
use solidcore::curve::path::{self, PathDoubt, PathPiece, PathShape, PathTolerances};
use solidcore::geom::a_object::BooleanOperation;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::tol::{context_zone_tol_3d, SmallTopoType, USE_DEFAULT, ZONE_TOL_3D};
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::heal::stitch::p1::api_stitch_into_solid;
use solidcore::kernel::Kernel;
use solidcore::math::Transform;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData,
};
use solidcore::nurbs::b_spline_surface_n_lib::p2::SkinnedSurfaceOptions;
use solidcore::primitive::primitive_creation::p2::points_on_a_line;
use solidcore::primitive::primitive_creation::p3::join_collinear_path_lines;
use solidcore::primitive::primitive_creation::SweepOptions;
use solidcore::prism::profile as kp;
use solidcore::surface::surface::p4::NoObject;
use solidcore::surface::surface::Surface;
use solidcore::sweep::api_brep::{
    create_curve_sweep_with_placements, create_rotational_sweep, CheckedLinearSweepProfile,
    CornerRefusal as KRefusal, OffsetCornerType, TaperExtrude,
};
use solidcore::sweep::api_surfaces::{
    create_loft_primitive, create_skin_primitive, create_skin_primitive_with_ends,
    create_skin_primitive_with_sources, create_skin_primitive_with_sources_and_ends, SkinSources,
};
use solidcore::sweep::directed;
use solidcore::sweep::extrude::{self as kextrude, Draft, ExtrudeTolerances};
use solidcore::sweep::point_dome::dome_wall_net;
use solidcore::sweep::screw;
use solidcore::sweep::segments::{
    build_faces, line_placements, section_past_corner, segments_square_to, sweep_along_segments,
    sweep_round_closed_segments, turn_placements,
};
use solidcore::sweep::skin_ends::{SkinEnd, SkinStarts};
use solidcore::sweep::skin_round_walls::{arc_round_wall, walls_as_cylinders, RoundWall};
use solidcore::topology::brep::p1::ParallelProjectionOptions;
use solidcore::topology::brep::p3::new_brep;
use solidcore::topology::brep::p4::stitch_faces;
use solidcore::topology::brep::p5::{stitch_and_orient, StitchAndOrientOptions};
use solidcore::topology::brep::p8::{
    create_face_from_surface, create_planar_face_with_3d_curves,
    create_planar_faces_with_3d_curves, FaceBuildEnv,
};
use solidcore::topology::brep::planar_section::{PlanarSectionOptions, SectionOutputs};
use solidcore::topology::brep::validation::update_tolerances_after_boolean;
use solidcore::topology::{Brep, FaceId};
use solidcore::SolidError;
use solidcore_convert as convert;

pub use solidcore::curve::arc::{Join, OnOneCircle};
/// Which comparison of a path the kernel left undecided ([`Error::PathUndecided`]).
pub use solidcore::curve::path::PathCheck;
pub use solidcore::geom::certified::Verdict;
/// Why [`DraftCorner::Curvature`] could not close a corner ([`Error::DraftCornerRefused`]): the
/// kernel's own reasons.
pub use solidcore::sweep::api_brep::TaperCornerRefusal as CornerRefusal;
/// A station map of [`skin_with_round_walls`]: a point `p` goes to `columns[0] p.x +
/// columns[1] p.y + columns[2] p.z + translation`.
pub use solidcore::sweep::skin_round_walls::StationMap;

use crate::body::{finish_closed, finish_proved, finish_under, Body, Contract, Expect, Outward};
use crate::error::status;
use crate::order::{self, Order};
use crate::session::{read_body, run, with_body};
use crate::{Error, Result};
pub mod railed {
    pub use ::solidcore_ops1::sweep::railed::*;
    pub use ::solidcore_ops4::sweep::railed::*;
    pub use solidcore::sweep::loft_rails::Tolerance;
}
pub mod record;

/// A point of a loft section as given: its piece (a [`LoftSection::segs`] index) and the
/// fraction of that piece's own parameter in [0, 1]; and a connector the match shows, with its
/// vertex in the matched sections and its point on each section as given (the kernel's
/// `sweep::loft_sections`).
pub use solidcore::sweep::loft_sections::{
    SectionPoint as LoftSectionPoint, ShownConnector as LoftShownConnector,
};

/// An open loft section in space for [`match_open_space_loft_sections`] (its pieces, end to
/// end), and such sections as matched (the kernel's `sweep::loft_sections::open`).
pub use solidcore::sweep::loft_sections::open::{
    SpaceLoftMatch as LoftSpaceMatch, SpaceMatchedSection as LoftSpaceMatchedSection,
    SpaceSection as LoftSpaceSection,
};

/// What a loft end's arrows are drawn from, and the directions they stand in (the kernel's
/// `sweep::loft_sections::handles`).
pub use solidcore::sweep::loft_sections::handles::{
    EndArrows as LoftEndArrows, EndArrowsGiven as LoftEndArrowsGiven,
};

/// An exact curve of a loft section (degree, clamped knots, homogeneous control points), a
/// section as its pieces with which come from one drawn curve, and a run of a section as the
/// skin takes it: the kernel's `sweep::loft_sections::runs`.
pub use solidcore::sweep::loft_sections::runs::{
    RunSection as LoftRunSection, SectionCurve as LoftCurve, SectionRun as LoftRun,
};

/// How a loft leaves its first section and arrives at its last, against the loft with no
/// condition there: today's derivative across the section turned by `angle` (radians, within
/// 85 degrees either way, positive from the section plane's normal towards the section's
/// outward normal; only on a section in a plane) and scaled by `strength` (above 0, below 3).
/// The default, `(0, 1)`, is the loft as without it (the kernel's `sweep::skin_ends::Leave`).
pub use solidcore::sweep::skin_ends::Leave as LoftLeave;

#[cfg(test)]
pub mod tests {
    //! Tests for profile-segment placement and the loft it feeds.

#[allow(unused_imports)]
use ::solidcore::methods::*;


    use super::*;
    use solidcore::geom::extent2d::Extent2d;
    use solidcore::geom::tol::ANG_TOL_DEG;
    use solidcore::surface::surface::Surface as KSurface;
    use solidcore_record::profile::Seg2;

    #[test]
    fn a_spline_path_is_not_certified_in_the_controlled_sweep() {
        let path = [controlled::Piece::Spline {
            degree: 2,
            points: vec![
                [0.0, 0.0, 0.0, 1.0],
                [1.0, 1.0, 0.0, 1.0],
                [2.0, 0.0, 0.0, 1.0],
            ],
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        }];
        let result = controlled::sweep_controlled(
            &[],
            [0.0, 0.0, 1.0],
            &path,
            &controlled::ControlledSweep::default(),
        );
        assert!(matches!(result, Err(Error::Unsupported(why))
            if why == "a spline path: not certified in the controlled sweep"));
    }

    #[test]
    fn a_polynomial_centerline_keeps_its_polynomial_derivative() {
        use solidcore::sweep::stations::Piece as KernelPiece;

        let piece = controlled::Piece::Spline {
            degree: 3,
            points: vec![
                [0.0, 0.0, 0.0, 1.0],
                [1.0, 1.0, 0.0, 1.0],
                [2.0, 1.0, 0.0, 1.0],
                [3.0, 0.0, 0.0, 1.0],
            ],
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
        };
        let KernelPiece::Spline(curve) = controlled::kernel_piece(&piece).unwrap() else {
            panic!("a spline must remain a spline");
        };
        assert!(!curve.is_rational());
        let derivative = curve.rat_first_deriv().unwrap();
        // Differentiating a polynomial cubic gives a polynomial quadratic.
        assert!(!derivative.is_rational());
        assert_eq!(derivative.degree(), 2);
    }

    /// The end clearance test refuses only a crossing it finds. A disc of radius 1 leaning 60
    /// degrees, swept open along a path that comes back past its start 1.1 below it (up 10, a
    /// half turn of radius 5, down 6.1, a quarter turn of radius 5, back 15): its start rim
    /// passes through the returning tube, which the test finds with fuel enough. With too little
    /// fuel the test gives up, and that decides nothing: the sweep is kept, never refused for it
    /// (a sweep main builds must not fail because its clearance test ran out). Every fuel gives
    /// one or the other.
    #[test]
    fn an_end_clearance_test_that_runs_out_of_fuel_keeps_the_sweep() {
        use crate::fuel::{self, Fuel};
        let arc = |center: [f64; 3], reference: [f64; 3], end: f64| Curve::Arc {
            center,
            axis: [0.0, 0.0, -1.0],
            reference,
            radius: 5.0,
            start: 0.0,
            end,
        };
        let line = |start: [f64; 3], end: [f64; 3]| Curve::Line { start, end };
        let path = vec![
            line([0.0; 3], [0.0, 10.0, 0.0]),
            arc([5.0, 10.0, 0.0], [-1.0, 0.0, 0.0], PI),
            line([10.0, 10.0, 0.0], [10.0, 3.9, 0.0]),
            arc(
                [5.0, 3.9, 0.0],
                [1.0, 0.0, 0.0],
                std::f64::consts::FRAC_PI_2,
            ),
            line([5.0, -1.1, 0.0], [-10.0, -1.1, 0.0]),
        ];
        let (s, c) = (0.866_025_403_784_438_6, 0.5);
        let leaning = vec![Curve::Arc {
            center: [0.0; 3],
            axis: [s, c, 0.0],
            reference: [0.0, 0.0, 1.0],
            radius: 1.0,
            start: 0.0,
            end: std::f64::consts::TAU,
        }];
        let (open, placed) =
            curve_sweep(&leaning, &path, SweepFrame::Follow, false, Contract::Closed).unwrap();
        let found = ends_clear(&open, &leaning, &path, &placed);
        assert!(
            matches!(&found, Err(Error::Refused { reason, .. }) if *reason == RUNS_INTO_ITSELF),
            "with fuel enough the crossing is found: {found:?}"
        );
        let mut kept = 0;
        for limit in [
            0, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10_000,
        ] {
            let got = fuel::within(Fuel::Limit(limit), || {
                ends_clear(&open, &leaning, &path, &placed)
            });
            match got {
                Ok(()) => kept += 1,
                Err(Error::Refused { reason, .. }) if reason == RUNS_INTO_ITSELF => {}
                other => {
                    panic!("fuel {limit}: a test that gives up decides nothing, got {other:?}")
                }
            }
        }
        assert!(kept > 0, "some fuel runs the test out: it keeps the sweep");
        assert_eq!(
            fuel::within(Fuel::Limit(0), || ends_clear(
                &open, &leaning, &path, &placed
            )),
            Ok(())
        );
    }

    /// A 60 x 40 rounded rectangle (corner radius 8), closed, from the middle of its bottom
    /// line: Pappus' length 2 (44 + 24) + 4 (pi/2) 8.
    fn rounded_rectangle() -> (Vec<Curve>, f64) {
        let line = |a: [f64; 3], b: [f64; 3]| Curve::Line { start: a, end: b };
        let arc = |c: [f64; 3], r: [f64; 3]| Curve::Arc {
            center: c,
            axis: [0.0, 0.0, 1.0],
            reference: r,
            radius: 8.0,
            start: 0.0,
            end: std::f64::consts::FRAC_PI_2,
        };
        let path = vec![
            line([0.0, -20.0, 0.0], [22.0, -20.0, 0.0]),
            arc([22.0, -12.0, 0.0], [0.0, -1.0, 0.0]),
            line([30.0, -12.0, 0.0], [30.0, 12.0, 0.0]),
            arc([22.0, 12.0, 0.0], [1.0, 0.0, 0.0]),
            line([22.0, 20.0, 0.0], [-22.0, 20.0, 0.0]),
            arc([-22.0, 12.0, 0.0], [0.0, 1.0, 0.0]),
            line([-30.0, 12.0, 0.0], [-30.0, -12.0, 0.0]),
            arc([-22.0, -12.0, 0.0], [-1.0, 0.0, 0.0]),
            line([-22.0, -20.0, 0.0], [0.0, -20.0, 0.0]),
        ];
        (path, 2.0 * (44.0 + 24.0) + 16.0 * PI)
    }

    /// A `w` x `h` rectangle round the path's start (0, -20, 0), square to it, either way round.
    fn rectangle(w: f64, h: f64, backwards: bool) -> Vec<Curve> {
        let (y, z) = (w / 2.0, h / 2.0);
        let mut p = [
            [0.0, -20.0 - y, -z],
            [0.0, -20.0 + y, -z],
            [0.0, -20.0 + y, z],
            [0.0, -20.0 - y, z],
        ];
        if backwards {
            p.reverse();
        }
        (0..4)
            .map(|i| Curve::Line {
                start: p[i],
                end: p[(i + 1) % 4],
            })
            .collect()
    }

    /// A 4 x 3 rectangle with a 2 x 1 hole swept round a closed path of lines and arcs, which
    /// takes the exact sweep piece by piece: each loop is swept on its own and the hole's tube
    /// taken from the outer one's, so the solid is the area between them times the path's length
    /// (Pappus: both loops are centred on the path). Until each loop was swept on its own, every
    /// loop's tube bounded a solid of its own and the hole's added its volume; `curve_sweep`
    /// takes the holes the same way.
    #[test]
    fn a_profile_s_holes_are_taken_away_round_a_closed_path() {
        let (path, length) = rounded_rectangle();
        let expected = (12.0 - 2.0) * length;
        for backwards in [false, true] {
            let profile = [rectangle(4.0, 3.0, false), rectangle(2.0, 1.0, backwards)].concat();
            let (body, _, route) = sweep_placed(&profile, &path, SweepFrame::Follow, true).unwrap();
            assert_eq!(route, SweepRoute::Segments);
            let v = body.volume(1e-8).unwrap();
            assert!(
                (v - expected).abs() < 1e-4 * expected,
                "sweep_placed: {v}, not {expected}"
            );
            let (body, _) =
                curve_sweep(&profile, &path, SweepFrame::Follow, true, Contract::Closed).unwrap();
            let v = body.volume(1e-8).unwrap();
            assert!(
                (v - expected).abs() < 1e-4 * expected,
                "curve_sweep: {v}, not {expected}"
            );
        }
        // one loop is swept as before, whole
        let (body, ..) =
            sweep_placed(&rectangle(4.0, 3.0, false), &path, SweepFrame::Follow, true).unwrap();
        let v = body.volume(1e-8).unwrap();
        assert!((v - 12.0 * length).abs() < 1e-4 * 12.0 * length, "{v}");
    }

    /// A swept solid keeps the proof its result test made: `sweep_placed`'s, and `curve_sweep`'s
    /// under [`Contract::Proved`], so the next proved operation does not prove it again. Under
    /// [`Contract::Closed`] no proof is made, so none is held.
    #[test]
    fn a_proved_sweep_keeps_its_proof() {
        let (path, _) = rounded_rectangle();
        let profile = rectangle(4.0, 3.0, false);
        let (body, ..) = sweep_placed(&profile, &path, SweepFrame::Follow, true).unwrap();
        assert!(body.holds_proof(), "sweep_placed");
        // and with a hole, whose tube is taken from the outer loop's (the #30761 review)
        let holed = [rectangle(4.0, 3.0, false), rectangle(2.0, 1.0, false)].concat();
        let (body, _, route) = sweep_placed(&holed, &path, SweepFrame::Follow, true).unwrap();
        assert_eq!(route, SweepRoute::Segments);
        assert!(body.holds_proof(), "sweep_placed, holed");
        let (body, _) =
            curve_sweep(&profile, &path, SweepFrame::Follow, true, Contract::Proved).unwrap();
        assert!(body.holds_proof(), "curve_sweep, proved");
        let (body, _) =
            curve_sweep(&profile, &path, SweepFrame::Follow, true, Contract::Closed).unwrap();
        assert!(!body.holds_proof(), "curve_sweep, closed");
    }

    /// The four lines of a square profile with the given half-width, in order.
    fn square(half: f64) -> Vec<Seg2> {
        let p = [
            solidcore_record::Vec2::new(-half, -half),
            solidcore_record::Vec2::new(half, -half),
            solidcore_record::Vec2::new(half, half),
            solidcore_record::Vec2::new(-half, half),
        ];
        (0..4)
            .map(|i| Seg2::Line {
                a: p[i],
                b: p[(i + 1) % 4],
            })
            .collect()
    }

    /// A profile line and arc take the plane's origin, axes and normal.
    #[test]
    fn a_profile_line_and_arc_place_on_the_plane() {
        let line = Curve::from_seg2(
            &Seg2::Line {
                a: solidcore_record::Vec2::new(0.0, 0.0),
                b: solidcore_record::Vec2::new(2.0, 0.0),
            },
            &solidcore_record::Plane::XY,
        )
        .expect("line");
        assert!(matches!(
            line,
            Curve::Line {
                start: [0.0, 0.0, 0.0],
                end: [2.0, 0.0, 0.0]
            }
        ));

        let arc = Curve::from_seg2(
            &Seg2::Arc {
                center: solidcore_record::Vec2::new(0.0, 0.0),
                radius: 1.0,
                start: 0.0,
                sweep: std::f64::consts::FRAC_PI_2,
            },
            &solidcore_record::Plane::XY,
        )
        .expect("arc");
        let Curve::Arc {
            axis, start, end, ..
        } = arc
        else {
            panic!("arc");
        };
        assert_eq!(axis, [0.0, 0.0, 1.0]);
        assert!((end - start - std::f64::consts::FRAC_PI_2).abs() < 1.0e-12);
    }

    /// Cubic, conic and higher Bézier segments become NURBS curves.
    #[test]
    fn curved_profile_segments_become_nurbs() {
        let v = |x, y| solidcore_record::Vec2::new(x, y);
        let cubic = Curve::from_seg2(
            &Seg2::Cubic {
                p0: v(0.0, 0.0),
                p1: v(1.0, 0.0),
                p2: v(1.0, 1.0),
                p3: v(0.0, 1.0),
            },
            &solidcore_record::Plane::XY,
        )
        .expect("cubic");
        let Curve::Nurbs {
            degree,
            points,
            knots,
        } = cubic
        else {
            panic!("cubic is a NURBS");
        };
        assert_eq!(degree, 3);
        assert_eq!(points.len(), 4);
        assert_eq!(knots, [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
        assert_eq!(points[1], [1.0, 0.0, 0.0, 1.0]);

        let conic = Curve::from_seg2(
            &Seg2::Conic {
                a: v(0.0, 0.0),
                apex: v(1.0, 1.0),
                b: v(2.0, 0.0),
                w: 0.5,
            },
            &solidcore_record::Plane::XY,
        )
        .expect("conic");
        let Curve::Nurbs {
            degree,
            points,
            knots,
        } = conic
        else {
            panic!("conic is a NURBS");
        };
        assert_eq!(degree, 2);
        assert_eq!(points[1], [1.0, 1.0, 0.0, 0.5]);
        assert_eq!(knots, [0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
        // At t = 1/2 the rational quadratic's Euclidean point is
        // (a + 2 w apex + b) / (2 + 2 w), with the ends at weight 1.
        let at = |index: usize| points[index][..3].to_vec();
        let weight = points[1][3];
        let mid = [
            (at(0)[0] + 2.0 * weight * at(1)[0] + at(2)[0]) / (2.0 + 2.0 * weight),
            (at(0)[1] + 2.0 * weight * at(1)[1] + at(2)[1]) / (2.0 + 2.0 * weight),
            (at(0)[2] + 2.0 * weight * at(1)[2] + at(2)[2]) / (2.0 + 2.0 * weight),
        ];
        assert!((mid[0] - 1.0).abs() < 1.0e-12);
        assert!((mid[1] - 1.0 / 3.0).abs() < 1.0e-12);

        let mut bezier_points = [v(0.0, 0.0); solidcore_record::MAX_BEZIER_CTRL];
        for (index, point) in bezier_points.iter_mut().enumerate().take(5) {
            *point = v(index as f64, 0.0);
        }
        let bezier = Curve::from_seg2(
            &Seg2::Bezier {
                n: 4,
                p: bezier_points,
            },
            &solidcore_record::Plane::XY,
        )
        .expect("bezier");
        let Curve::Nurbs {
            degree,
            points,
            knots,
        } = bezier
        else {
            panic!("bezier is a NURBS");
        };
        assert_eq!(degree, 4);
        assert_eq!(points.len(), 5);
        assert_eq!(points[4], [4.0, 0.0, 0.0, 1.0]);
        assert_eq!(knots.len(), 10);

        assert!(Curve::from_seg2(
            &Seg2::Bezier {
                n: 0,
                p: bezier_points,
            },
            &solidcore_record::Plane::XY,
        )
        .is_none());
        assert!(Curve::from_seg2(
            &Seg2::Conic {
                a: v(0.0, 0.0),
                apex: v(1.0, 1.0),
                b: v(2.0, 0.0),
                w: 0.0,
            },
            &solidcore_record::Plane::XY,
        )
        .is_none());
    }

    /// Two square profile sections loft into the expected closed box.
    #[test]
    fn two_profile_sections_loft_to_a_closed_box() {
        let lower: Vec<Curve> = square(2.0)
            .iter()
            .map(|s| Curve::from_seg2(s, &solidcore_record::Plane::XY).expect("lower"))
            .collect();
        let upper: Vec<Curve> = square(2.0)
            .iter()
            .map(|s| {
                Curve::from_seg2(
                    s,
                    &solidcore_record::Plane {
                        origin: solidcore_record::Vec3::new(0.0, 0.0, 6.0),
                        ..solidcore_record::Plane::XY
                    },
                )
                .expect("upper")
            })
            .collect();
        let body = loft(&[lower, upper], 1, true).expect("loft");
        assert_eq!(body.counts().expect("counts"), [6, 12, 8]);
        assert!((body.volume(1.0e-3).expect("volume") - 96.0).abs() < 1.0e-6);
    }

    /// The issue's three YZ rectangles, with only their top corners rounded.
    /// The 50, 2, 2 mm top widths interpolate below zero between sections;
    /// equal radii keep a positive width and must still build.
    #[test]
    fn rounded_rectangle_loft_refuses_walls_crossing_between_sections() {
        fn section(x: f64, top: f64, r: f64) -> Vec<Curve> {
            let line = |y0, z0, y1, z1| Curve::Line {
                start: [x, y0, z0],
                end: [x, y1, z1],
            };
            let arc = |y, start, end| Curve::Arc {
                center: [x, y, top - r],
                axis: [1.0, 0.0, 0.0],
                reference: [0.0, 1.0, 0.0],
                radius: r,
                start,
                end,
            };
            let half = std::f64::consts::FRAC_PI_2;
            vec![
                line(-68.0, -60.0, 68.0, -60.0),
                line(68.0, -60.0, 68.0, top - r),
                arc(68.0 - r, 0.0, half),
                line(68.0 - r, top, -68.0 + r, top),
                arc(-68.0 + r, half, 2.0 * half),
                line(-68.0, top - r, -68.0, -60.0),
            ]
        }
        let sections = [
            section(70.0, 97.6, 43.0),
            section(120.0, 182.6, 67.0),
            section(200.0, 357.6, 67.0),
        ];
        // The crossing refusal belongs to Loft, not to the shared skin constructor
        // used by blends and corner patches. The same inputs still build a general skin.
        let mut kernel = Kernel::default();
        let all: Vec<Curve> = sections.iter().flatten().cloned().collect();
        let made = parse(&kernel, &all).expect("section curves");
        let counts: Vec<usize> = sections.iter().map(Vec::len).collect();
        create_skin_primitive_with_ends(
            &mut kernel,
            &counts,
            &made.refs(),
            2,
            true,
            [SkinEnd::Free; 2],
            SkinStarts::default(),
        )
        .expect("general skin retains its acceptance rules");
        let error = loft(&sections, 2, true).expect_err("the top wall reverses");
        let message = error.to_string();
        assert!(message.contains("walls cross"), "{message}");
        assert!(message.contains("widen"), "{message}");
        let valid = [
            section(70.0, 97.6, 43.0),
            section(120.0, 182.6, 43.0),
            section(200.0, 357.6, 43.0),
        ];
        assert!(loft(&valid, 2, true).is_ok());
    }

    /// The closed outline through `corners` at `x`.
    fn outline(x: f64, corners: &[[f64; 2]]) -> Vec<Curve> {
        let next = corners.iter().cycle().skip(1);
        corners
            .iter()
            .zip(next)
            .map(|(a, b)| Curve::Line {
                start: [x, a[0], a[1]],
                end: [x, b[0], b[1]],
            })
            .collect()
    }

    /// A step whose corner moves past the wall below it turns the step's edge round, but the walls
    /// at its ends leave it to opposite sides, so the outline is a plain step at every station and
    /// the loft builds. Its width w and step height h are the quadratics through the three
    /// sections, 60 mm apart in all, and its volume is 60 times the mean of 10 h + w (10 - h).
    #[test]
    fn a_loft_of_a_step_whose_corner_passes_the_wall_below_it_builds() {
        for (w, h, volume) in [
            ([8.0, 12.0, 8.0], [5.0, 7.0, 5.0], 6104.0),
            ([8.0, 11.0, 14.0], [5.0, 6.0, 5.0], 6260.0),
            ([12.0, 8.0, 12.0], [4.0, 5.0, 5.0], 5804.0),
        ] {
            let sections: Vec<Vec<Curve>> = [0.0, 30.0, 60.0]
                .into_iter()
                .zip(w.into_iter().zip(h))
                .map(|(x, (w, h))| {
                    let step = [
                        [0.0, 0.0],
                        [10.0, 0.0],
                        [10.0, h],
                        [w, h],
                        [w, 10.0],
                        [0.0, 10.0],
                    ];
                    outline(x, &step)
                })
                .collect();
            let body = loft(&sections, 2, true).expect("a step never crosses itself");
            let got = body.volume(1.0e-3).expect("volume");
            assert!(
                (got - volume).abs() < 0.01,
                "{w:?} {h:?}: {got} for {volume}"
            );
        }
    }

    /// The bottom of a slot turns round between the last two sections (its width 8, 0.2, and 0.2 is
    /// a quadratic that dips below zero), and the slot's walls both stand on the same side of it, so
    /// they pass through each other. One of them is flat, a plane by the time the loft is made.
    #[test]
    fn a_loft_of_a_slot_whose_walls_pass_through_each_other_is_refused() {
        let slot = |x, width: f64, h: f64| {
            let right = 6.0 + width;
            outline(
                x,
                &[
                    [0.0, 0.0],
                    [20.0, 0.0],
                    [20.0, 10.0],
                    [right, 10.0],
                    [right, h],
                    [6.0, h],
                    [6.0, 10.0],
                    [0.0, 10.0],
                ],
            )
        };
        let sections = [
            slot(0.0, 8.0, 5.0),
            slot(30.0, 0.2, 3.0),
            slot(60.0, 0.2, 5.0),
        ];
        let message = loft(&sections, 2, true)
            .expect_err("the slot's walls cross")
            .to_string();
        assert!(message.contains("walls cross"), "{message}");
    }

    /// A plate 60 wide from `up` to `up + 30` at `x`, with a V-groove down to `up + floor`:
    /// its flat floor `width` wide, its mouth 10 wider.
    fn grooved(x: f64, width: f64, floor: f64, up: f64) -> Vec<Curve> {
        let (f, top) = (width / 2.0, up + 30.0);
        outline(
            x,
            &[
                [-30.0, up],
                [30.0, up],
                [30.0, top],
                [f + 5.0, top],
                [f, up + floor],
                [-f, up + floor],
                [-f - 5.0, top],
                [-30.0, top],
            ],
        )
    }

    /// The quadratic across three sections is one parabola, through the middle section at a
    /// parameter u that is near 1/2 (the sections are 30 apart and differ by at most a few mm).
    /// Through the floor widths a, b, b it is b + (a - b)(t - u)(t - 1)/u, least at
    /// t = (1 + u)/2, where it is b - (a - b)(1 - u)^2/(4u). For 10, 0.5, 0.5 and u = 1/2 that
    /// is 0.5 - 9.5/8 = -0.69: the floor's ends pass each other, and both sides of the groove
    /// leave it upwards, so they cross. It stays negative for every u below 0.8. For 10, 5, 5 it
    /// is 5 - 5/8 = 4.4, and the groove stays open.
    #[test]
    fn a_loft_of_a_groove_whose_flat_floor_turns_round_is_refused() {
        let sections = |widths: [f64; 3], floors: [f64; 3], up: f64| -> Vec<Vec<Curve>> {
            [0.0, 30.0, 60.0]
                .into_iter()
                .zip(widths.into_iter().zip(floors))
                .map(|(x, (width, floor))| grooved(x, width, floor, up))
                .collect()
        };
        // A floor at one height is a plane; one at 12, 18 and 15 is a curved wall, whose
        // equal coordinates rounding can part, more or less with where the sections lie.
        for floors in [[15.0, 15.0, 15.0], [12.0, 18.0, 15.0]] {
            for up in [0.0, 5.0] {
                let message = loft(&sections([10.0, 0.5, 0.5], floors, up), 2, true)
                    .expect_err("the groove's sides cross")
                    .to_string();
                assert!(
                    message.contains("walls cross"),
                    "{floors:?} {up}: {message}"
                );
                let open = loft(&sections([10.0, 5.0, 5.0], floors, up), 2, true);
                assert!(open.is_ok(), "{floors:?} {up}: {:?}", open.err());
            }
        }
    }

    /// A spline beside the axis (its plane misses it), revolved a whole turn, is a valid band
    /// whatever its knots start at: with parameter 0 inside them, the revolution's frame faces
    /// the point there and not the profile's start, from which its angles are measured.
    #[test]
    fn a_profile_beside_the_axis_revolves_whatever_its_knots() {
        for start in [0.0, -1.0] {
            let profile = [Curve::Nurbs {
                degree: 3,
                points: vec![
                    [2.0, -3.0, -3.0, 1.0],
                    [2.0, -1.0, -1.0, 1.0],
                    [2.5, 1.0, 1.0, 1.0],
                    [2.0, 3.0, 3.0, 1.0],
                ],
                knots: vec![start, start, start, start, 1.0, 1.0, 1.0, 1.0],
            }];
            let band = revolve(&profile, [0.0; 3], [0.0, 0.0, 1.0], 2.0 * PI, false).unwrap();
            let report = band.check(crate::CheckLevel::All).unwrap();
            assert!(report.is_valid(), "knots from {start}: {report}");
        }
    }

    /// A whole circle touching the revolve axis must not depend on the position of its seam.
    #[test]
    fn full_tangent_circle_revolve_is_independent_of_profile_seam() {
        let radius = 10.0;
        for (centre, reference) in [
            (-10.0, [1.0, 0.0, 0.0]),
            (10.01, [1.0, 0.0, 0.0]),
            (10.0, [-1.0, 0.0, 0.0]),
            (10.0, [1.0, 0.0, 0.0]),
            (10.0, [0.0, 0.0, 1.0]),
            (10.0000000001, [1.0, 0.0, 0.0]),
        ] {
            let circle = [Curve::Arc {
                center: [centre, 0.0, 15.91],
                axis: [0.0, -1.0, 0.0],
                reference,
                radius,
                start: 0.0,
                end: 2.0 * PI,
            }];
            let body = revolve(&circle, [0.0; 3], [0.0, 0.0, -1.0], 2.0 * PI, true).unwrap_or_else(
                |error| panic!("centre {centre}, reference {reference:?}: {error}"),
            );
            body.check_solid().unwrap_or_else(|error| {
                panic!("centre {centre}, reference {reference:?}: {error}")
            });
            assert_eq!(body.solid_count().expect("solid count"), 1);
            let volume = body.volume(1.0e-3).expect("volume");
            let expected = 2.0 * PI * PI * centre.abs() * radius * radius;
            assert!((volume - expected).abs() < 1.0e-3, "{volume} vs {expected}");
        }
    }

    /// #22655: a sweep's plain call tests its solid for closure only ([`finish_closed`],
    /// `Contract::Closed`), so it decides no volume sign. Since #21968 every extrusion and
    /// revolution SolidCraft made, a cut's tools among them, was proved valid and facing out,
    /// one decided volume sign each, and nothing read the proof. Counted on the kernel, so the
    /// same on every machine. A caller that wants the proof asks for it: `check_solid` on the
    /// same body decides one.
    #[test]
    fn a_plain_sweep_decides_no_volume_sign() {
        use crate::session::counted;
        use solidcore::kernel::WorkCounters;
        const Z: [f64; 3] = [0.0, 0.0, 1.0];
        let circle = [Curve::Arc {
            center: [0.0, 0.0, 0.0],
            axis: Z,
            reference: [1.0, 0.0, 0.0],
            radius: 3.0,
            start: 0.0,
            end: 2.0 * PI,
        }];
        let (cylinder, decided) = counted(WorkCounters::volume_sign_decisions, || {
            extrude(&circle, Z, 2.0, 0.0, DraftCorner::default(), true)
        });
        let cylinder = cylinder.expect("extrude");
        assert_eq!(decided, 0, "the extrusion");
        // x 10 to 20, z 0 to 30 in the XZ plane, turned 270 degrees about Z
        let p = [[10.0, 0.0], [20.0, 0.0], [20.0, 30.0], [10.0, 30.0]];
        let rectangle: Vec<Curve> = (0..4)
            .map(|i| Curve::Line {
                start: [p[i][0], 0.0, p[i][1]],
                end: [p[(i + 1) % 4][0], 0.0, p[(i + 1) % 4][1]],
            })
            .collect();
        let (ring, decided) = counted(WorkCounters::volume_sign_decisions, || {
            revolve(&rectangle, [0.0; 3], Z, 1.5 * PI, true)
        });
        ring.expect("revolve");
        assert_eq!(decided, 0, "the revolution");
        let (checked, decided) = counted(WorkCounters::volume_sign_decisions, || {
            cylinder.check_solid()
        });
        assert_eq!(checked, Ok(()));
        assert_eq!(decided, 1, "the proof asked for");
    }

    /// The single face of a loft sheet with its surface, its domain and its surface's natural
    /// box.
    fn only_face(sheet: &Body) -> (KSurface, Extent2d, Extent2d) {
        let k = Kernel::default();
        let b = sheet.lock();
        let faces = solidcore::topology::brep::p1::faces(&b, None).unwrap();
        assert_eq!(faces.len(), 1);
        let face = b.face(faces[0]).unwrap();
        let surface = face.surface.clone().unwrap();
        let natural = surface.natural_uv_domain_with_nurb(&k).unwrap();
        (surface, face.uv_domain, natural)
    }

    /// One patch of an oloid of radius 30 (#30146): its end rulings are tangent to both arcs,
    /// so the ruled surface through the arcs has flat corners there, which the check refuses.
    /// The loft continues the surface past its two end rulings (its v sides) and no further:
    /// the face keeps its own domain, inside which its trims and spans lie, and over it the
    /// surface is still the ruled surface between the arcs (straight in u, its u sides on the
    /// arcs).
    #[test]
    fn an_oloid_patch_lofts_off_its_flat_corners() {
        let r = 30.0;
        let arc = |center: [f64; 3], axis: [f64; 3], start: f64, end: f64| Curve::Arc {
            center,
            axis,
            reference: [1.0, 0.0, 0.0],
            radius: r,
            start,
            end,
        };
        let one = arc([-r / 2.0, 0.0, 0.0], [0.0, -1.0, 0.0], PI / 3.0, PI);
        let two = arc([r / 2.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.0, 2.0 * PI / 3.0);
        let (sheet, _) = loft_sheet(&[vec![one], vec![two]], 1).expect("the patch lofts");
        let k = Kernel::default();
        let (surface, domain, natural) = only_face(&sheet);
        assert_eq!(
            surface.flat_corners(&k, ANG_TOL_DEG, false).unwrap().flags,
            0
        );
        // over the face: its u sides on the arcs (the sections), each ruling straight in u
        let at = |u: f64, v: f64| {
            surface
                .evaluate_point(&k, solidcore::math::Point2::new(u, v))
                .unwrap()
        };
        for i in 0..=8 {
            let v = domain.v_min() + (domain.v_max() - domain.v_min()) * f64::from(i) / 8.0;
            let (p, q) = (at(domain.u_min(), v), at(domain.u_max(), v));
            let (a, c) = (p.x + r / 2.0, p.z);
            assert!(p.y.abs() < 1e-9 && (a * a + c * c - r * r).abs() < 1e-9 * r);
            let (a, c) = (q.x - r / 2.0, q.y);
            assert!(q.z.abs() < 1e-9 && (a * a + c * c - r * r).abs() < 1e-9 * r);
            for j in 1..8 {
                let t = f64::from(j) / 8.0;
                let u = domain.u_min() + (domain.u_max() - domain.u_min()) * t;
                let on = p + (q - p) * t;
                let d = at(u, v) - on;
                assert!(
                    d.x.abs().max(d.y.abs()).max(d.z.abs()) < 1e-9,
                    "u {u} v {v}"
                );
            }
        }
        // the surface runs on past both end rulings (v), not past the sections (u)
        assert!(natural.v_min() < domain.v_min() && domain.v_max() < natural.v_max());
        assert_eq!(
            (natural.u_min(), natural.u_max()),
            (domain.u_min(), domain.u_max())
        );
        // the face covers what its trims bound, not the continuation
        let mut b = sheet.lock();
        let f = solidcore::topology::brep::p1::faces(&b, None).unwrap()[0];
        let fu = solidcore::topology::face::p2::upward_faceuse(&b, f)
            .unwrap()
            .unwrap();
        let mut trimmed =
            solidcore::topology::face::p4::TrimmedFace::new(&k, &mut b, f, fu).unwrap();
        let [[u0, u1], [v0, v1]] = trimmed.uv_bounds();
        assert_eq!(
            [[u0, u1], [v0, v1]],
            [
                [domain.u_min(), domain.u_max()],
                [domain.v_min(), domain.v_max()]
            ]
        );
        assert_eq!(trimmed.v_spans(0.5 * (u0 + u1)).unwrap(), vec![[v0, v1]]);
    }

    /// A loft whose rulings meet its sections at an angle has no flat corner: its surface is
    /// not continued, the face's domain is its surface's natural box.
    #[test]
    fn a_loft_without_a_flat_corner_keeps_its_surface() {
        let arc = |z: f64, radius: f64| Curve::Arc {
            center: [0.0, 0.0, z],
            axis: [0.0, 0.0, 1.0],
            reference: [1.0, 0.0, 0.0],
            radius,
            start: 0.0,
            end: PI / 2.0,
        };
        let (sheet, _) =
            loft_sheet(&[vec![arc(0.0, 20.0)], vec![arc(10.0, 10.0)]], 1).expect("the loft");
        let (_, domain, natural) = only_face(&sheet);
        assert_eq!(
            [
                domain.u_min(),
                domain.u_max(),
                domain.v_min(),
                domain.v_max()
            ],
            [
                natural.u_min(),
                natural.u_max(),
                natural.v_min(),
                natural.v_max()
            ]
        );
    }
}
