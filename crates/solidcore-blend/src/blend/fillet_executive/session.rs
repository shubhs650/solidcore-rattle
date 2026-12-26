// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_executive::session::*;
pub use ::solidcore_blend2::blend::fillet_executive::session::*;
pub use ::solidcore_blend3::blend::fillet_executive::session::*;
pub use ::solidcore_blend4::blend::fillet_executive::session::*;
pub use ::solidcore_blend5::blend::fillet_executive::session::*;
pub use ::solidcore_blend6::blend::fillet_executive::session::*;
pub use ::solidcore_blend7::blend::fillet_executive::session::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod insertion;

use std::collections::{BTreeMap, BTreeSet};

use super::p1::{CornerCreation, ExecutiveObjects, SolverLoadingAccess};
use super::p2::{EdgeMapAccess, FilletParameters, FilletParametersAccess, RunOn, SolverSpec};
use super::p3::{
    BandFit, BrepCreationAccess, CornerAdjustmentAccess, CornerEdgeAccess, CornerVertexAccess,
    CornerView, ErrorInfo, FaceConstructionAccess, FaceShrinkAccess, FaceStitchAccess,
    FilletExecutive, OpenEnd, RailClassificationAccess, RailTrimAccess, SolverGeometryAccess,
    StitchAttempt, VertexEntry,
};
use crate::blend::fillet_corner::p1::{EndRibDrop, LawIntervalSolvers};
use crate::blend::fillet_corner::p3::{
    CornerFilletBrep, CornerPatchEnv, CornerSolverStore, ExecutiveErrorObject, FilletCorner,
    FilletCornerKind, Nx2AdjustContext, MIXED_CORNER_OF_FOUR_EDGES,
};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletBrep, FilletCornerId, FilletCornerType, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p3::SplitCorners;
use crate::blend::fillet_geom::p4::rail_crossing_nearest;
use crate::blend::fillet_geom::p5::FilletEdgeContext;
use crate::blend::fillet_section::section::OperationScope;
use crate::blend::fillet_solver::curve_blend_sih::MakeCurveBlendSih;
use crate::blend::fillet_solver::p1::{
    FilletSolver, FilletSolverOps, FilletSurfaceGenerator, MakeSurfaceBlendSih,
};
use crate::blend::fillet_solver::p4::FilletGeometryContext;
use crate::blend::fillet_standard_solver::p1::{
    constant_radius_from_edgeuse, ConstantDistanceFs, ConstantRadiusFs, FilletLaw,
    FilletSolverType, FilletSurfaceGeneratorType, SurfaceSurfaceFs, VariableRadiusFs,
};
use crate::curve::curve_cache::CurveCache;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeHandle, AttributeStore, Behavior};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::heal::stitch::p1::{
    select_topology_to_keep, DefaultStitchCallback, KeepChoice, StitchCallback,
};
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::surface::surface::Surface;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub mod ball_regular;
pub mod band_cuts;
pub mod classification;
pub mod cliff_overflow {
    pub use ::solidcore_blend2::blend::fillet_executive::session::cliff_overflow::*;
    pub use ::solidcore_blend3::blend::fillet_executive::session::cliff_overflow::*;
    pub use ::solidcore_blend6::blend::fillet_executive::session::cliff_overflow::*;
    pub use ::solidcore_blend7::blend::fillet_executive::session::cliff_overflow::*;
}
pub mod corner_marks {
    pub use ::solidcore_blend5::blend::fillet_executive::session::corner_marks::*;
    pub use ::solidcore_blend7::blend::fillet_executive::session::corner_marks::*;
}
pub mod ease;
pub mod edge_refusals {
    pub use ::solidcore_blend5::blend::fillet_executive::session::edge_refusals::*;
    pub use ::solidcore_blend7::blend::fillet_executive::session::edge_refusals::*;
}
pub mod end_rib_knees {
    pub use ::solidcore_blend5::blend::fillet_executive::session::end_rib_knees::*;
    pub use ::solidcore_blend7::blend::fillet_executive::session::end_rib_knees::*;
}
pub mod finish;
pub mod fit_size;
pub mod keep_features;
pub mod law_corners {
    pub use ::solidcore_blend5::blend::fillet_executive::session::law_corners::*;
    pub use ::solidcore_blend7::blend::fillet_executive::session::law_corners::*;
}
pub mod original_merge;
pub mod original_trim;
pub mod outline_rims {
    pub use ::solidcore_blend5::blend::fillet_executive::session::outline_rims::*;
    pub use ::solidcore_blend7::blend::fillet_executive::session::outline_rims::*;
}
pub mod piecewise;
pub mod planar_bands;
pub mod support_plan;
pub mod surface {
    pub use ::solidcore_blend5::blend::fillet_executive::session::surface::*;
    pub use ::solidcore_blend6::blend::fillet_executive::session::surface::*;
    pub use ::solidcore_blend7::blend::fillet_executive::session::surface::*;
}
pub mod tangent_rollover;
pub mod touching_rails;
pub mod trace_reach;
pub mod trim_at_creases;
pub(in crate::blend) use trim_at_creases::straight_seam;
pub mod two_offsets;
pub use original_trim::{OriginalSurfaceDeletion, OriginalSurfaceSelection};

pub use crate::blend::fillet_classification::FilletBody;
use crate::error::{TargetEdge, TargetFace, TargetVertex};

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::blend::fillet_geom::p1::{FilStatus, FilletErrorType};
    use crate::curve::curve::Curve;
    use crate::curve::line::Line;
    use crate::geom::tol::USE_DEFAULT;
    use crate::math::det;
    use crate::math::Point3;
    use crate::topology::brep::p2::ArenaNotifyState;
    use crate::topology::brep::p8::{create_planar_face_with_3d_curves, FaceBuildEnv};
    use crate::topology::loopuse;
    use crate::topology::topology_traverser::Marks;

    /// #22590: the band check boxes an edge round its own part of its curve, not round the
    /// whole curve. The 426 rim edges a loft left on one spline of many spans each had the
    /// 538 mm box of the whole rim, so the check pruned none of their pairs and a round of the
    /// rim did not finish in 25 minutes. An edge on a sixteenth of a circle of radius 100 and
    /// one on a tenth of a 100 mm line: each box holds its part and is far smaller than the
    /// curve's.
    #[test]
    fn the_band_check_boxes_an_edge_round_its_own_part_of_a_long_curve() {
        use crate::primitive::api_curves::{create_circle, create_line_segment};
        let k = Kernel::new(&crate::kernel::KernelOptions::default());
        let circle = Curve::from(create_circle(Point3::new(0.0, 0.0, 0.0), 100.0).unwrap());
        let line = Curve::from(
            create_line_segment(Point3::new(0.0, 0.0, 0.0), Point3::new(100.0, 0.0, 0.0)).unwrap(),
        );
        for (curve, from, to) in [(&circle, 0.30, 0.3625), (&line, 0.45, 0.55)] {
            let all = curve.natural_interval();
            let part =
                crate::geom::extent1d::Extent1d::from_min_max(all.evaluate(from), all.evaluate(to));
            let whole = control_hull_box(curve).unwrap().size().length();
            let own = edge_hull_box(&k, curve, &part).unwrap();
            for s in 0..=32 {
                let p = curve
                    .evaluate_point(&k, part.evaluate(f64::from(s) / 32.0))
                    .unwrap();
                assert!(own.contains_point(p, 1e-9), "{p:?} outside {own:?}");
            }
            let size = own.size().length();
            assert!(
                size < 0.5 * whole,
                "the edge's box {size} against the curve's {whole}"
            );
        }
    }

    /// The reported rim size, on one shared multi-span spline. Count box candidates,
    /// rather than elapsed time: giving every edge the whole curve's hull retains all
    /// 426² ordered pairs. Local span hulls must discard at least nine tenths of them.
    #[test]
    fn a_426_span_rims_edge_boxes_prune_distant_pairs() {
        use crate::geom::extent1d::Extent1d;
        use crate::nurbs::b_spline_curve::BSplineCurve;
        use crate::nurbs::math::CPoint;

        let k = Kernel::new(&crate::kernel::KernelOptions::default());
        let spans = 426_u32;
        // A clamped cubic with 429 control points has 426 nonzero knot spans.
        // Its control polygon follows a radius-269 ring (538 mm overall).
        let points: Vec<CPoint> = (0..=spans + 2)
            .map(|i| {
                let a = 2.0 * std::f64::consts::PI * f64::from(i) / f64::from(spans + 2);
                CPoint::new(269.0 * det::cos(a), 269.0 * det::sin(a), 0.0, 1.0)
            })
            .collect();
        let mut knots = vec![0.0; 4];
        knots.extend((1..spans).map(f64::from));
        knots.extend([f64::from(spans); 4]);
        let curve = Curve::from(
            BSplineCurve::from_data(3, points.len() - 1, knots.len() - 1, 3, &points, &knots)
                .unwrap(),
        );
        let boxes: Vec<_> = (0..spans)
            .map(|i| {
                let interval = Extent1d::from_min_max(f64::from(i), f64::from(i + 1));
                let bounds = edge_hull_box(&k, &curve, &interval).unwrap();
                for j in 0..=4 {
                    let p = curve
                        .evaluate_point(&k, interval.evaluate(f64::from(j) / 4.0))
                        .unwrap();
                    assert!(bounds.contains_point(p, 1e-9));
                }
                bounds
            })
            .collect();
        let candidates = boxes
            .iter()
            .flat_map(|a| boxes.iter().map(move |b| (a, b)))
            .filter(|(a, b)| !a.are_disjoint(b, 0.0))
            .count();
        // Each cubic span lies in four neighbouring control points' hull. Even
        // including the spans at its knot endpoints, that angular footprint is
        // below 0.1 radians; distant portions of the ring have disjoint boxes.
        assert!(
            candidates < boxes.len() * boxes.len() / 10,
            "{candidates} candidates"
        );
    }

    /// The per-rail band reach bound stays close to the true band width (instead of the whole
    /// edge diagonal) while remaining a guaranteed upper bound on every point of the rail and
    /// on both endpoints of the edge.
    #[test]
    fn the_band_reach_bound_tracks_band_width_not_edge_length() {
        use crate::nurbs::b_spline_curve::BSplineCurve;
        use crate::nurbs::math::CPoint;
        use crate::primitive::api_curves::create_line_segment;
        let k = Kernel::new(&crate::kernel::KernelOptions::default());
        // A 100 mm straight edge paired with a rail offset 1.5 mm off it.
        let line_edge = Curve::from(
            create_line_segment(Point3::new(0.0, 0.0, 0.0), Point3::new(100.0, 0.0, 0.0)).unwrap(),
        );
        let line_rail = Curve::from(
            create_line_segment(Point3::new(0.0, 1.5, 0.0), Point3::new(100.0, 1.5, 0.0)).unwrap(),
        );
        let le_ivl = line_edge.natural_interval();
        let lr_ivl = line_rail.natural_interval();
        let le_ends = [
            line_edge.evaluate_point(&k, le_ivl.min()).unwrap(),
            line_edge.evaluate_point(&k, le_ivl.max()).unwrap(),
        ];
        let (line_reach, line_w_end) = band_reach_bound(
            &k, &line_rail, &lr_ivl, &lr_ivl, &line_edge, &le_ivl, le_ends,
        )
        .unwrap();
        let exact_line_reach = std::f64::consts::SQRT_2 * 1.5;
        assert!(
            line_reach > exact_line_reach && line_reach < exact_line_reach + 1.0e-7,
            "line reach {line_reach} must tightly exceed sqrt(2) * 1.5 mm ({exact_line_reach})"
        );
        for (i, &w) in line_w_end.iter().enumerate() {
            assert!(
                w > 1.5 && w < 1.5 + 1.0e-7,
                "line w_end[{i}] = {w} must tightly exceed 1.5 mm"
            );
        }

        // A 100 mm multi-span cubic B-spline rail offset 1.5 mm from a curved edge: each
        // span's convex hull is only a few mm wide, so the guaranteed upper bound tracks the
        // band width (~5-15 mm) instead of the ~100 mm diagonal of the whole edge+rail box.
        let make_spline = |r: f64| -> Curve {
            let n = 16usize;
            let pts: Vec<CPoint> = (0..=n)
                .map(|i| {
                    let t =
                        f64::from(u32::try_from(i).unwrap()) / f64::from(u32::try_from(n).unwrap());
                    let a = t * 1.5;
                    CPoint::new(r * det::cos(a), r * det::sin(a), 0.0, 1.0)
                })
                .collect();
            let mut knots = vec![0.0, 0.0, 0.0, 0.0];
            for i in 1..(n - 2) {
                knots.push(f64::from(u32::try_from(i).unwrap()));
            }
            let end = f64::from(u32::try_from(n - 2).unwrap());
            knots.extend([end, end, end, end]);
            Curve::from(
                BSplineCurve::from_data(3, pts.len() - 1, knots.len() - 1, 3, &pts, &knots)
                    .unwrap(),
            )
        };
        let outer = make_spline(100.0);
        let inner = make_spline(98.5);
        let o_ivl = outer.natural_interval();
        let i_ivl = inner.natural_interval();
        let o_ends = [
            outer.evaluate_point(&k, o_ivl.min()).unwrap(),
            outer.evaluate_point(&k, o_ivl.max()).unwrap(),
        ];
        let (reach, w_end) =
            band_reach_bound(&k, &inner, &i_ivl, &i_ivl, &outer, &o_ivl, o_ends).unwrap();
        let diag = edge_hull_box(&k, &outer, &o_ivl)
            .unwrap()
            .union(&band_hull_box(&k, &inner).unwrap())
            .size()
            .length();
        assert!(
            reach > exact_line_reach,
            "spline reach {reach} must exceed sqrt(2) * 1.5 mm ({exact_line_reach})"
        );
        assert!(
            reach < 0.25 * diag,
            "spline reach {reach} should be far tighter than diagonal {diag}"
        );
        assert!(
            w_end[0] > 1.5 && w_end[1] > 1.5,
            "spline w_end {w_end:?} must exceed 1.5 mm"
        );
    }

    /// Only the constant-radius solvers have fixed offsets an End's rail end can be solved
    /// with (#15906): a constant-distance solver solves its offset at each section and a
    /// variable-radius one takes it from its law.
    #[test]
    fn only_constant_radius_solvers_have_constant_offsets() {
        use crate::blend::fillet_standard_solver::p1::{
            CurveBasedFs, FilletLawKind, VariableRadiusFs,
        };
        let constant_distance = SolverObject::ConstantDistance(Box::new(ConstantDistanceFs {
            solver: FilletSolver::new(1e-6, 0.5, 0.03),
            distance: 2.0,
        }));
        assert_eq!(constant_distance.constant_offsets().unwrap(), None);
        let variable = SolverObject::VariableRadius(Box::new(VariableRadiusFs {
            curve_based: CurveBasedFs::new(1e-6, 0.5, 0.03),
            law: FilletLaw::new(FilletLawKind::Linear {
                start_radius: 1.0,
                end_radius: 2.0,
            }),
            law_orientation: false,
            law_interval: crate::geom::extent1d::Extent1d::from_min_max(0.0, 1.0),
        }));
        assert_eq!(variable.constant_offsets().unwrap(), None);
    }

    /// An empty edge list is the named cause `NoEdgesGiven`, a refusal of the input, with the
    /// status of the bare `SM_ERR_INVALID_INPUT` it replaced (#13790), for every prepare that
    /// checks it.
    #[test]
    fn an_empty_edge_list_is_a_typed_invalid_value() {
        let mut k = Kernel::default();
        let mut body = pentagonal_pyramid(&mut k);
        let mut session = FilletSession::new(&mut k, &mut body).unwrap();
        let errors = [
            session
                .prepare_constant_radius_edges(&mut k, &[], 0.5, 1, 1, 1.0)
                .unwrap_err(),
            session
                .prepare_per_edge_constant_radius(&mut k, &[], &[], &[], 1, 1.0)
                .unwrap_err(),
        ];
        for e in errors {
            assert_eq!(
                e.blend_failure(),
                Some(&crate::error::blend::BlendFailure::NoEdgesGiven),
                "{e:?}"
            );
            assert_eq!(e.kind(), crate::error::ErrorKind::InvalidInput);
            assert_eq!(
                e.upstream_status(),
                Some(crate::error::SM_ERR_INVALID_INPUT)
            );
            assert_eq!(e.operation(), OP);
            assert_eq!(e.entity(), None);
        }
    }

    /// A pentagonal pyramid: its apex has five edges, so filleting three of them is a
    /// corner `SmFilletCorner::Create` has no type for (three of five, not the 3x2 or
    /// 4x3 cases).
    fn pentagonal_pyramid(k: &mut Kernel) -> Brep {
        let mut brep = crate::topology::brep::p3::new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
        let region = brep.infinite_region();
        let mut state = ArenaNotifyState::new(&brep);
        let mut env = state.env(None);
        let mut marks = Marks::default();
        let this_face = |face: FaceId| loopuse::notify_ref(EntityRef::Face(face));
        let mut fenv = FaceBuildEnv {
            env: &mut env,
            marks: &mut marks,
            this_face: &this_face,
        };
        let base: Vec<Point3> = (0..5)
            .map(|ii| {
                let angle = std::f64::consts::TAU * f64::from(ii) / 5.0;
                Point3::new(10.0 * det::cos(angle), 10.0 * det::sin(angle), 0.0)
            })
            .collect();
        let apex = Point3::new(0.0, 0.0, 15.0);
        let line =
            |a: Point3, b: Point3| Curve::from(Line::create_line_segment(3, a, b, None).unwrap());

        let mut base_curves = Vec::new();
        for ii in 0..base.len() {
            base_curves.push(line(base[ii], base[(ii + 1) % base.len()]));
        }
        create_planar_face_with_3d_curves(k, &mut brep, region, &base_curves, 1.0e-5, &mut fenv)
            .unwrap();
        for ii in 0..base.len() {
            let p0 = base[ii];
            let p1 = base[(ii + 1) % base.len()];
            let side = vec![line(p0, p1), line(p1, apex), line(apex, p0)];
            create_planar_face_with_3d_curves(k, &mut brep, region, &side, 1.0e-5, &mut fenv)
                .unwrap();
        }
        crate::topology::brep::p5::stitch_and_orient(
            k,
            &mut brep,
            &crate::topology::brep::p5::StitchAndOrientOptions::default(),
        )
        .unwrap();
        brep.refresh_cached_topology();
        brep
    }

    #[test]
    fn create_corners_notes_the_unsupported_vertex() {
        let mut k = Kernel::default();
        let mut body = pentagonal_pyramid(&mut k);
        let apex = crate::topology::brep::p1::vertices(&body, None)
            .unwrap()
            .into_iter()
            .find(|vertex| crate::topology::vertex::point(&body, *vertex).unwrap().z > 1.0)
            .unwrap();
        let side_edges = crate::topology::brep::p1::edges(&body, None)
            .unwrap()
            .into_iter()
            .filter(|edge| {
                crate::topology::edge::vertices(&body, *edge, None)
                    .unwrap()
                    .iter()
                    .flatten()
                    .any(|vertex| *vertex == apex)
            })
            .collect::<Vec<_>>();
        assert_eq!(side_edges.len(), 5);
        let apex_point = crate::topology::vertex::point(&body, apex).unwrap();
        let mut session = FilletSession::new(&mut k, &mut body).unwrap();
        session
            .prepare_constant_radius_edges(&mut k, &side_edges[..3], 0.5, 1, 1, 1.0)
            .unwrap();
        session.create_corners(&k, None).unwrap();
        // The three base corners are made; the apex keeps its pending entry.
        assert_eq!(session.fillet_corners().unwrap().len(), 3);
        let error = session.error_info();
        assert_eq!(error.code, FilletErrorType::CornerUnsupported as i32);
        assert_eq!(error.status, FilStatus::Failure as i32);
        assert_eq!(error.comment, "Corner case not implemented");
        assert_eq!(
            error.vertex,
            Some(FilletObject::Topology(
                FilletBody::Target,
                EntityRef::Vertex(apex)
            ))
        );
        assert_eq!(error.location, Some(apex_point));
    }

    #[test]
    fn do_fillet_keeps_the_missing_corner_note_through_the_later_failure() {
        let mut k = Kernel::default();
        let mut body = pentagonal_pyramid(&mut k);
        let apex = crate::topology::brep::p1::vertices(&body, None)
            .unwrap()
            .into_iter()
            .find(|vertex| crate::topology::vertex::point(&body, *vertex).unwrap().z > 1.0)
            .unwrap();
        let side_edges = crate::topology::brep::p1::edges(&body, None)
            .unwrap()
            .into_iter()
            .filter(|edge| {
                crate::topology::edge::vertices(&body, *edge, None)
                    .unwrap()
                    .iter()
                    .flatten()
                    .any(|vertex| *vertex == apex)
            })
            .collect::<Vec<_>>();
        let apex_point = crate::topology::vertex::point(&body, apex).unwrap();
        let mut session = FilletSession::new(&mut k, &mut body).unwrap();
        session
            .prepare_constant_radius_edges(&mut k, &side_edges[..3], 0.5, 1, 1, 1.0)
            .unwrap();
        let result = session.do_fillet(&mut k);
        // The later stage's own failure is returned.
        assert_eq!(
            result.as_ref().err().and_then(SolidError::upstream_status),
            Some(1001),
            "{result:?}"
        );
        let error = session.error_info();
        assert_eq!(error.code, FilletErrorType::CornerUnsupported as i32);
        assert_eq!(error.status, FilStatus::Failure as i32);
        assert_eq!(error.comment, "Corner case not implemented");
        assert_eq!(
            error.vertex,
            Some(FilletObject::Topology(
                FilletBody::Target,
                EntityRef::Vertex(apex)
            ))
        );
        assert_eq!(error.location, Some(apex_point));
    }

    /// A missing-corner note left on the session before `do_fillet` is not this call's:
    /// a later failure of a fillet with no unsupported corner reports exactly the error
    /// info it reports without the stale note. The case's failure is not a no-room
    /// refusal, so the snapshot of the note (not the no-room guard) is what keeps the
    /// stale note out: a constant-distance blend, which rolls no ball, so a trace with no
    /// point to start from is not judged as a round off its faces (#18506).
    #[test]
    fn do_fillet_does_not_keep_a_stale_missing_corner_note() {
        let run = |stale: bool| {
            let mut k = Kernel::default();
            let mut body =
                crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 1.0, 1.0, 1.0)
                    .unwrap();
            let edge = crate::topology::brep::p1::edges(&body, None).unwrap()[0];
            let mut session = FilletSession::new(&mut k, &mut body).unwrap();
            session
                .prepare_per_edge_constant_distance(
                    &mut k,
                    &[edge],
                    &[STALE_CASE_RADIUS],
                    &[FilletSurfaceGeneratorType::Circular],
                    1,
                    1.0,
                )
                .unwrap();
            if stale {
                session.executive.error.code = FilletErrorType::CornerUnsupported as i32;
                session.executive.error.comment = "a stale note".into();
            }
            let result = session.do_fillet(&mut k);
            assert!(result.is_err(), "stale {stale}: {result:?}");
            let e = session.error_info();
            (e.code, e.comment.clone(), e.no_room, e.vertex)
        };
        let baseline = run(false);
        // the fillet surface computation failure (code 4): neither a no-room refusal nor
        // an unsupported corner
        assert_eq!(baseline.0, 4, "{baseline:?}");
        assert_eq!(baseline.2, None, "{baseline:?}");
        assert_eq!(run(true), baseline);
    }

    /// The distance of [`do_fillet_does_not_keep_a_stale_missing_corner_note`]'s blend on one
    /// edge of the unit cube: five times the faces, so the fillet surface fails (code 4,
    /// not a no-room refusal) and the edge has no corner to note.
    const STALE_CASE_RADIUS: f64 = 5.0;

    /// A round on an edge of a box larger than both faces beside it: the edge along x at
    /// y = z = 0 of a 4 x `w` x `h` box, between the face `w` wide and the face `h` tall. In
    /// each section square to the edge the ball of radius r touches each face at distance r
    /// from the edge, so at r 5 both contacts lie off both faces all along the edge, its trace
    /// finds no point to start from, and the round is refused as larger than its faces. A ball
    /// still touching a face at a point of its side edges touches it at most `w` (or `h`) from
    /// the edge: r = 1 on the 1 wide face, r = 2 on the 2 tall one, so no size above the lesser,
    /// less the fit margin (1000 x the edge's tolerance), may be named, whichever face is the
    /// narrow one (#18506). (Here the side edges lie in the box's end faces, so each such ball
    /// is centred at an end of the edge, which [`super::fit_size::ball_through`] does not count:
    /// the refusal may name no size.)
    #[test]
    fn a_round_off_both_its_faces_names_no_more_than_the_narrower_face_allows() {
        for (w, h) in [(1.0, 2.0), (2.0, 1.0)] {
            let mut k = Kernel::default();
            let mut body =
                crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 4.0, w, h)
                    .unwrap();
            let on_x_axis = |v: Option<VertexId>| {
                v.is_some_and(|v| {
                    let p = crate::topology::vertex::point(&body, v).unwrap();
                    p.y == 0.0 && p.z == 0.0
                })
            };
            let edge = crate::topology::brep::p1::edges(&body, None)
                .unwrap()
                .into_iter()
                .find(|e| {
                    crate::topology::edge::vertices(&body, *e, None)
                        .unwrap()
                        .iter()
                        .all(|&v| on_x_axis(v))
                })
                .unwrap();
            let margin = 1000.0 * crate::topology::edge::tolerance(&body, edge).unwrap();
            let mut session = FilletSession::new(&mut k, &mut body).unwrap();
            session
                .prepare_constant_radius_edges(&mut k, &[edge], 5.0, 1, 1, 1.0)
                .unwrap();
            let result = session.do_fillet(&mut k);
            assert!(result.is_err(), "{w} x {h}: {result:?}");
            let e = session.error_info();
            assert_eq!(e.code, FilletErrorType::NoRoom as i32, "{w} x {h}: {e:?}");
            assert_eq!(
                e.no_room,
                Some(crate::blend::fillet_executive::NoRoomReason::RailLeavesFace),
                "{w} x {h}"
            );
            let fit = session.fit_size().map(|f| f.size);
            assert!(
                fit.is_none_or(|f| f > 0.0 && f <= 1.0 - margin + 1e-9),
                "{w} x {h}: {fit:?}, margin {margin}"
            );
        }
    }

    /// What a fillet of the three edges at the unit cube's corner at the origin, rounded by
    /// 0.2, reports when `spoil` is done to its session once it is prepared: the returned
    /// error of `do_fillet`, the session's error info after it, and the corner's vertex and
    /// point.
    fn spoiled_cube_corner(
        spoil: impl FnOnce(&mut FilletSession<'_>, VertexId),
    ) -> (
        Result<()>,
        ErrorInfo<FilletObject>,
        Option<FilletObject>,
        Option<Point3>,
    ) {
        let mut k = Kernel::default();
        let mut body =
            crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 1.0, 1.0, 1.0)
                .unwrap();
        let corner = crate::topology::brep::p1::vertices(&body, None)
            .unwrap()
            .into_iter()
            .find(|v| crate::topology::vertex::point(&body, *v).unwrap() == Point3::ZERO)
            .unwrap();
        let edges = crate::topology::brep::p1::edges(&body, None)
            .unwrap()
            .into_iter()
            .filter(|e| {
                crate::topology::edge::vertices(&body, *e, None)
                    .unwrap()
                    .contains(&Some(corner))
            })
            .collect::<Vec<_>>();
        assert_eq!(edges.len(), 3);
        let at = crate::topology::vertex::point(&body, corner).ok();
        let mut session = FilletSession::new(&mut k, &mut body).unwrap();
        session
            .prepare_constant_radius_edges(&mut k, &edges, 0.2, 1, 1, 1.0)
            .unwrap();
        spoil(&mut session, corner);
        let result = session.do_fillet(&mut k);
        let vertex = FilletObject::Topology(FilletBody::Target, EntityRef::Vertex(corner));
        (result, session.error_info().clone(), Some(vertex), at)
    }

    /// [`spoiled_cube_corner`] with the surface of one face at the corner taken away, so
    /// the classification of the corner fails where it tests the convexity of the corner's
    /// edges; with `set_back`, the corner is marked set back, which is no Ball, so the
    /// Ball's classification passes it by and the Setback's is the one that fails.
    fn cube_corner_with_a_face_without_surface(
        set_back: bool,
    ) -> (
        Result<()>,
        ErrorInfo<FilletObject>,
        Option<FilletObject>,
        Option<Point3>,
    ) {
        spoiled_cube_corner(|session, corner| {
            if set_back {
                session.add_set_back_vertex(corner);
            }
            let target = &mut *session.objects.target;
            let face = crate::topology::vertex::faces(target, corner).unwrap()[0];
            target.face_mut(face).unwrap().surface = None;
        })
    }

    /// The error the classification of [`cube_corner_with_a_face_without_surface`] fails
    /// with.
    fn face_without_surface() -> SolidError {
        SolidError::InvalidInput {
            operation: "topology::edgeuse::p3",
            reason: "EvaluateBinormal: face without surface",
        }
    }

    /// The note of the corner whose classification failed, as before (#19803): unsupported,
    /// a failure, the fork's comment, at the corner's vertex and point; and the filleting's
    /// own failure returned, its operation, status and cause unchanged.
    fn assert_noted_as_before(
        (result, error, vertex, at): &(
            Result<()>,
            ErrorInfo<FilletObject>,
            Option<FilletObject>,
            Option<Point3>,
        ),
    ) {
        assert_eq!(error.code, FilletErrorType::CornerUnsupported as i32);
        assert_eq!(error.status, FilStatus::Failure as i32);
        assert_eq!(error.comment, "Corner case not implemented");
        assert_eq!(error.vertex, *vertex);
        assert_eq!(error.location, *at);
        let e = result.as_ref().unwrap_err();
        assert_eq!(e.operation(), "blend::fillet_executive::session::finish");
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR), "{e:?}");
        // the stage's error here is not a record that can keep a cause, so the
        // classification's error is not chained onto it: the chain is as it was
        assert_eq!(e.cause(), Some(&face_without_surface()), "{e:?}");
    }

    #[test]
    fn a_failed_ball_classification_is_kept_with_the_unsupported_corner() {
        let run = cube_corner_with_a_face_without_surface(false);
        assert_noted_as_before(&run);
        assert_eq!(
            run.1.unsupported_corner_cause(),
            Some(&face_without_surface())
        );
    }

    #[test]
    fn a_failed_setback_classification_is_kept_with_the_unsupported_corner() {
        let run = cube_corner_with_a_face_without_surface(true);
        assert_noted_as_before(&run);
        assert_eq!(
            run.1.unsupported_corner_cause(),
            Some(&face_without_surface())
        );
    }

    /// Without the spoil the cube's corner is the Ball and the fillet builds: the spoil, not
    /// the case, is what fails the classifications above.
    /// #20216: a corner classification that fails with a cancellation, an unported call or a
    /// certificate out of its budget passes that error on, not an unsupported corner; any other
    /// failure (the face without a surface of #19803) is the unsupported corner keeping it. No
    /// model reaches the arms with the first kind today (no cancellation is polled under the
    /// classifications, and nothing under them makes an unported or not-certified error), so the
    /// errors are given to the arms' function as the classification would return them.
    #[test]
    fn a_classification_cancelled_or_unported_is_passed_on_not_an_unsupported_corner() {
        let mut k = Kernel::default();
        let body =
            crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 1.0, 1.0, 1.0)
                .unwrap();
        let vertex = crate::topology::brep::p1::vertices(&body, None)
            .unwrap()
            .into_iter()
            .find(|v| crate::topology::vertex::point(&body, *v).unwrap() == Point3::ZERO)
            .unwrap();
        let not_certified = SolidError::blend(
            "blend::fillet_geom::tangent_end_rib",
            crate::error::blend::BlendFailure::NotCertified {
                halvings: 3,
                stations: 9,
            },
        );
        for given in [
            SolidError::cancelled("blend::blend_corner::ball"),
            SolidError::unported("evaluate_binormal", "unit"),
            not_certified,
        ] {
            match unclassified_corner::<FilletObject>(&body, vertex, given.clone()) {
                Err(e) => assert_eq!(e, given),
                Ok(made) => panic!("{given:?} became {made:?}"),
            }
        }
        match unclassified_corner::<FilletObject>(&body, vertex, face_without_surface()) {
            Ok(CornerCreation::Unsupported { location, cause }) => {
                assert_eq!(location, Some(Point3::ZERO));
                assert_eq!(cause, Some(face_without_surface()));
            }
            other => panic!("{other:?}"),
        }
    }

    /// Which of the three edges at a corner of [`box_in_torus`] are rounded: the box's upright
    /// edge `x|y` (x = y = 1) and the edges where the box's +x and +y faces meet the torus.
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum TorusCornerEdge {
        XY,
        XTorus,
        YTorus,
    }

    /// What rounding some edges of a corner of [`box_in_torus`] gives.
    #[derive(Debug)]
    enum TorusCornerFillet {
        /// Built: whether the body passes the level-2 check.
        Built(bool),
        /// Refused as too large: its reason and the size it names.
        Refused(
            Option<crate::blend::fillet_executive::NoRoomReason>,
            Option<f64>,
        ),
        /// Failed otherwise.
        Failed(SolidError),
    }

    /// The unit box intersected with the torus about Z through (0, 0, 0.5), radii 1.0 and
    /// 0.6 (#20314): its corners where the +x and +y faces meet the torus are at
    /// (1, 1, 0.0659) and (1, 1, 0.934); the torus face ends on the box's bottom and top.
    fn box_in_torus(k: &mut Kernel) -> Brep {
        let bx =
            crate::primitive::api_primitives::create_box(k, Point3::ZERO, 1.0, 1.0, 1.0).unwrap();
        let torus =
            crate::primitive::api_primitives::create_torus(k, Point3::new(0.0, 0.0, 0.5), 1.0, 0.6)
                .unwrap();
        crate::boolean::api_brep::boolean_intersection(k, bx, torus).unwrap()
    }

    /// The tolerances of the edges where the box's +x and +y faces meet the torus at the corner
    /// of [`box_in_torus`] nearest `near`: a refusal's fit margin is a thousand of the blended
    /// edge's tolerances (`FitMargin`).
    fn torus_corner_edge_tolerances(near: Point3) -> Vec<f64> {
        let mut k = Kernel::default();
        let body = box_in_torus(&mut k);
        let corner = crate::topology::brep::p1::vertices(&body, None)
            .unwrap()
            .into_iter()
            .min_by(|a, b| {
                let d = |v| (crate::topology::vertex::point(&body, v).unwrap() - near).length();
                d(*a).total_cmp(&d(*b))
            })
            .unwrap();
        let mut out = Vec::new();
        for e in crate::topology::brep::p1::edges(&body, None).unwrap() {
            let ends = crate::topology::edge::vertices(&body, e, None).unwrap();
            if !ends.contains(&Some(corner)) {
                continue;
            }
            let other = ends
                .iter()
                .flatten()
                .find(|v| **v != corner)
                .copied()
                .unwrap();
            let o = crate::topology::vertex::point(&body, other).unwrap();
            if (o.x - 1.0).abs() < 1e-9 && (o.y - 1.0).abs() < 1e-9 {
                continue; // the upright edge x|y
            }
            out.push(crate::topology::edge::tolerance(&body, e).unwrap());
        }
        out
    }

    /// Round `which` edges at the corner of [`box_in_torus`] nearest `near` by `radius`.
    fn round_torus_corner(
        near: Point3,
        which: &[TorusCornerEdge],
        radius: f64,
    ) -> TorusCornerFillet {
        let mut k = Kernel::default();
        let mut body = box_in_torus(&mut k);
        let corner = crate::topology::brep::p1::vertices(&body, None)
            .unwrap()
            .into_iter()
            .min_by(|a, b| {
                let d = |v| (crate::topology::vertex::point(&body, v).unwrap() - near).length();
                d(*a).total_cmp(&d(*b))
            })
            .unwrap();
        let at = crate::topology::vertex::point(&body, corner).unwrap();
        assert!((at - near).length() < 1e-3, "{at:?}");
        let mut edges = Vec::new();
        for e in crate::topology::brep::p1::edges(&body, None).unwrap() {
            let ends = crate::topology::edge::vertices(&body, e, None).unwrap();
            if !ends.contains(&Some(corner)) {
                continue;
            }
            let other = ends
                .iter()
                .flatten()
                .find(|v| **v != corner)
                .copied()
                .unwrap();
            let o = crate::topology::vertex::point(&body, other).unwrap();
            let kind = if (o.x - 1.0).abs() < 1e-9 && (o.y - 1.0).abs() < 1e-9 {
                TorusCornerEdge::XY
            } else if (o.x - 1.0).abs() < 1e-9 {
                TorusCornerEdge::XTorus
            } else {
                TorusCornerEdge::YTorus
            };
            if which.contains(&kind) {
                edges.push(e);
            }
        }
        assert_eq!(edges.len(), which.len(), "{which:?} at {at:?}");
        let mut session = FilletSession::new(&mut k, &mut body).unwrap();
        session
            .prepare_constant_radius_edges(&mut k, &edges, radius, 1, 1, 1.0)
            .unwrap();
        match session.do_fillet(&mut k) {
            Ok(()) => {
                drop(session);
                let check = crate::topology::brep::validation::check_brep(
                    &mut k,
                    &mut body,
                    crate::topology::brep::validation::CheckLevel::Level2,
                )
                .unwrap();
                TorusCornerFillet::Built(check.lines().is_empty())
            }
            Err(e) => match session.error_info().no_room_reason() {
                Some(reason) => {
                    TorusCornerFillet::Refused(Some(reason), session.fit_size().map(|f| f.size))
                }
                None => TorusCornerFillet::Failed(e),
            },
        }
    }

    /// #20314: two rounds whose rails leave the torus face across its rim (the box's bottom or
    /// top) meet at a corner of the box cut by a torus. From r* = 0.0958289 (closed form: the
    /// ball touching the +x and +y faces and the torus has its contact on the torus at the rim)
    /// both rails overflow; the overflow is not built where two overflowing rounds meet, so
    /// the blend is refused as leaving its face, naming r* less the fit margin. It failed in
    /// the rails' trim (a reversed interval) and at 0.0958 returned an invalid body. One
    /// overflowing round, alone or with the upright edge, still builds.
    #[test]
    fn two_overflowing_rounds_meeting_at_a_corner_are_refused_naming_where_the_corner_leaves_the_face(
    ) {
        use TorusCornerEdge::{XTorus, YTorus, XY};
        let r_star = 0.095_828_866_164_137_94;
        let low = Point3::new(1.0, 1.0, 0.0659);
        let high = Point3::new(1.0, 1.0, 0.934);
        let refused_or_built =
            |near: Point3, which: &[TorusCornerEdge], radius: f64| -> Option<f64> {
                match round_torus_corner(near, which, radius) {
                    TorusCornerFillet::Built(valid) => {
                        assert!(valid, "{which:?} at {near:?} r {radius}: built but invalid");
                        None
                    }
                    TorusCornerFillet::Refused(reason, fit) => {
                        assert_eq!(
                            reason,
                            Some(crate::blend::fillet_executive::NoRoomReason::RailLeavesFace),
                            "{which:?} at {near:?} r {radius}"
                        );
                        let fit = fit.unwrap_or_else(|| {
                            panic!("{which:?} at {near:?} r {radius}: refused naming no size")
                        });
                        // the bound is open: r* less the fit margin of the edge it is noted on,
                        // to the bisection's and the balls' solve accuracy (1e-6)
                        let margins = torus_corner_edge_tolerances(near);
                        assert!(
                            margins
                                .iter()
                                .any(|tol| (fit - (r_star - 1000.0 * tol)).abs() < 1e-6),
                            "{which:?} at {near:?} r {radius}: fit {fit}, r* {r_star}"
                        );
                        Some(fit)
                    }
                    TorusCornerFillet::Failed(e) => panic!("{which:?} at {near:?} r {radius}: {e}"),
                }
            };
        for near in [low, high] {
            // the x|torus + y|torus pair alone is another event: its rails are judged to fit
            // their faces (no overflow), and the corner where the two rounds meet leaves the
            // torus face; not this refusal's (#20359)
            let which = &[XY, XTorus, YTorus][..];
            if let Some(fit) = refused_or_built(near, which, 0.1) {
                assert!(
                    matches!(
                        round_torus_corner(near, which, fit),
                        TorusCornerFillet::Built(true)
                    ),
                    "{which:?} at {near:?} at its fit {fit}"
                );
            }
            refused_or_built(near, which, 0.0959);
            for radius in [0.09, 0.095] {
                assert!(
                    matches!(
                        round_torus_corner(near, &[XY, XTorus, YTorus], radius),
                        TorusCornerFillet::Built(true)
                    ),
                    "{near:?} r {radius}"
                );
            }
            refused_or_built(near, &[XY, XTorus, YTorus], 0.0958);
            for which in [&[XTorus][..], &[XTorus, XY][..]] {
                assert!(
                    matches!(
                        round_torus_corner(near, which, 0.1),
                        TorusCornerFillet::Built(true)
                    ),
                    "{which:?} at {near:?} r 0.1"
                );
            }
        }
    }

    /// #20359: the x|torus + y|torus pair alone at a corner of the box cut by a torus (the
    /// upright edge x|y left sharp). The rails are judged to fit their faces (their runs off
    /// the torus face lie past the edges' ends), so no overflow is chosen; but the corner where
    /// the two rounds meet, the ball touching the +x and +y faces and the torus, has its
    /// contact on the torus at z = 0.5 - d*0.6/(0.6 - r) (d = sqrt((0.6 - r)^2 - (rho - 1)^2),
    /// rho = sqrt(2)*(1 - r)), past the torus face's rim from r* = 0.0958289 up, while each
    /// round's End lies where its rail crosses that rim: at 0.1 the End (ball centre
    /// y = 0.90508) lies past the corner (y = 0.9), so the round has no length on the face. It
    /// failed in the rails' trim (a reversed interval); it is refused as leaving its face,
    /// naming r* less the fit margin (the size #20314's refusal names), and builds valid at
    /// that size and below.
    #[test]
    fn two_rounds_meeting_past_their_shared_face_s_rim_are_refused_naming_where_the_corner_leaves_it(
    ) {
        use TorusCornerEdge::{XTorus, YTorus};
        let r_star = 0.095_828_866_164_137_94;
        let which = &[XTorus, YTorus][..];
        for near in [Point3::new(1.0, 1.0, 0.0659), Point3::new(1.0, 1.0, 0.934)] {
            let margins = torus_corner_edge_tolerances(near);
            for radius in [0.1, 0.0959] {
                let TorusCornerFillet::Refused(reason, fit) =
                    round_torus_corner(near, which, radius)
                else {
                    panic!("{near:?} r {radius}: not refused");
                };
                assert_eq!(
                    reason,
                    Some(crate::blend::fillet_executive::NoRoomReason::RailLeavesFace),
                    "{near:?} r {radius}"
                );
                let fit = fit.unwrap_or_else(|| panic!("{near:?} r {radius}: no size named"));
                // open: r* less the fit margin (a thousand of the edge's tolerances), to the
                // bisection's and the balls' solve accuracy
                assert!(
                    margins
                        .iter()
                        .any(|tol| (fit - (r_star - 1000.0 * tol)).abs() < 1e-6),
                    "{near:?} r {radius}: fit {fit}, r* {r_star}"
                );
                assert!(
                    matches!(
                        round_torus_corner(near, which, fit),
                        TorusCornerFillet::Built(true)
                    ),
                    "{near:?} at its fit {fit}"
                );
            }
            for radius in [0.09, 0.095] {
                assert!(
                    matches!(
                        round_torus_corner(near, which, radius),
                        TorusCornerFillet::Built(true)
                    ),
                    "{near:?} r {radius}"
                );
            }
        }
    }

    #[test]
    fn the_unspoiled_cube_corner_builds() {
        let (result, error, _, _) = spoiled_cube_corner(|_, _| {});
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(error.unsupported_corner_cause(), None);
    }

    /// The pentagonal pyramid with three of its five apex edges rounded by 0.5:
    /// `do_fillet`'s result and the error info after it.
    fn pyramid_apex() -> (Result<()>, ErrorInfo<FilletObject>) {
        let mut k = Kernel::default();
        let mut body = pentagonal_pyramid(&mut k);
        let apex = crate::topology::brep::p1::vertices(&body, None)
            .unwrap()
            .into_iter()
            .find(|vertex| crate::topology::vertex::point(&body, *vertex).unwrap().z > 1.0)
            .unwrap();
        let side_edges = crate::topology::brep::p1::edges(&body, None)
            .unwrap()
            .into_iter()
            .filter(|edge| {
                crate::topology::edge::vertices(&body, *edge, None)
                    .unwrap()
                    .contains(&Some(apex))
            })
            .collect::<Vec<_>>();
        let mut session = FilletSession::new(&mut k, &mut body).unwrap();
        session
            .prepare_constant_radius_edges(&mut k, &side_edges[..3], 0.5, 1, 1, 1.0)
            .unwrap();
        let result = session.do_fillet(&mut k);
        (result, session.error_info().clone())
    }

    /// #19803: the failure a missing corner produces is the one `do_fillet`'s chain keeps a
    /// failed classification's error under (`finish::is_missing_corner`): the pyramid's apex,
    /// unsupported by its kind, gives it as the root of the later failure. Its corner made
    /// no classification, so nothing is kept under it and the chain is as before.
    #[test]
    fn the_missing_corner_is_the_root_a_classification_error_goes_under() {
        let (result, error) = pyramid_apex();
        let e = result.unwrap_err();
        assert!(finish::is_missing_corner(e.root_cause()), "{e:?}");
        assert_eq!(error.code, FilletErrorType::CornerUnsupported as i32);
        assert_eq!(error.unsupported_corner_cause(), None);
    }

    #[test]
    fn a_no_room_refusal_after_an_unsupported_corner_names_no_stale_site() {
        let mut k = Kernel::default();
        let mut body = pentagonal_pyramid(&mut k);
        let apex = crate::topology::brep::p1::vertices(&body, None)
            .unwrap()
            .into_iter()
            .find(|vertex| crate::topology::vertex::point(&body, *vertex).unwrap().z > 1.0)
            .unwrap();
        let side_edges = crate::topology::brep::p1::edges(&body, None)
            .unwrap()
            .into_iter()
            .filter(|edge| {
                crate::topology::edge::vertices(&body, *edge, None)
                    .unwrap()
                    .iter()
                    .flatten()
                    .any(|vertex| *vertex == apex)
            })
            .collect::<Vec<_>>();
        let apex_point = crate::topology::vertex::point(&body, apex).unwrap();
        let mut session = FilletSession::new(&mut k, &mut body).unwrap();
        session
            .prepare_constant_radius_edges(&mut k, &side_edges[..3], 0.5, 1, 1, 1.0)
            .unwrap();
        // step by step: the apex corner is noted unsupported, at the apex
        session.create_corners(&k, None).unwrap();
        let site = session.error_site();
        assert_eq!(
            (site.vertex.map(TargetVertex::id), site.at),
            (Some(apex), Some(apex_point))
        );
        // a later no-room refusal noted without a site does not name the apex
        assert!(session
            .executive
            .record_no_room(
                crate::blend::fillet_executive::NoRoomReason::RailLeavesFace,
                "no room"
            )
            .is_err());
        assert_eq!(session.error_info().code, FilletErrorType::NoRoom as i32);
        // (the record itself keeps the earlier fields, as upstream's overload does)
        assert_eq!(session.error_info().location, Some(apex_point));
        assert_eq!(session.error_site(), crate::error::Site::default());
        // a no-room refusal noted at a vertex names it again
        session.executive.error.note_vertex_error(
            Some(FilletObject::Topology(
                FilletBody::Target,
                EntityRef::Vertex(apex),
            )),
            Some(apex_point),
            FilStatus::Failure,
            FilletErrorType::NoRoom,
            Some("no room at the corner"),
        );
        let site = session.error_site();
        assert_eq!(
            (site.vertex.map(TargetVertex::id), site.at),
            (Some(apex), Some(apex_point))
        );
    }

    /// The band check's search for a point's foot on a band's run (#19243). Every way the
    /// foot on one edge can fail (a drop that fails, a drop that finds no point, an
    /// evaluation that fails), before, between or after edges whose feet are found, returns
    /// the failure for a sample on its face and drops a sample off it; no other edge's foot
    /// stands in for it. With every foot found, the nearest is kept and the sample is not
    /// classified.
    #[test]
    fn a_foot_that_cannot_be_found_on_the_run_is_not_replaced() {
        use crate::curve::curve::p6::DroppedPoint;
        use std::cell::Cell;
        /// How a test edge's foot comes out.
        #[derive(Debug, Clone, Copy, PartialEq)]
        enum Edge {
            /// Its foot is found, here.
            At(Point3),
            /// Its drop fails.
            DropFails,
            /// Its drop finds no point.
            NoPoint,
            /// Its drop finds a point whose evaluation fails.
            EvaluationFails,
        }
        fn failure() -> SolidError {
            SolidError::invalid_input("test", "injected failure")
        }
        let point = Point3::new(0.0, 0.0, 0.0);
        let near = Point3::new(1.0, 0.0, 0.0);
        let far = Point3::new(0.0, 5.0, 0.0);
        let classified = Cell::new(0);
        let search = |run: &[Edge], off_face: bool| {
            let foot = foot_on_run(
                point,
                run.iter().map(|&edge| Ok(edge)),
                |&edge, _| match edge {
                    Edge::DropFails => Err(failure()),
                    Edge::NoPoint => Ok(DroppedPoint::default()),
                    Edge::At(_) | Edge::EvaluationFails => Ok(DroppedPoint {
                        success: true,
                        parameter: 0.5,
                        distance: 0.0,
                    }),
                },
                |&edge, _| match edge {
                    Edge::At(q) => Ok(q),
                    _ => Err(failure()),
                },
                || {
                    classified.set(classified.get() + 1);
                    Ok(off_face)
                },
            );
            foot.map(|f| match f {
                FootOnRun::Found { edge, point, .. } => Some((edge, point)),
                FootOnRun::SampleOffFace => None,
            })
        };
        // every foot found: the nearest, and the sample is not classified
        let found = search(&[Edge::At(far), Edge::At(near)], false).unwrap();
        assert_eq!(found, Some((Edge::At(near), near)));
        assert_eq!(classified.get(), 0);
        // a run without edges is a defect, not a point
        assert_eq!(
            search(&[], false).unwrap_err().kind(),
            band_defect(RUN_EDGE_GATHERED).kind()
        );
        for failing in [Edge::DropFails, Edge::NoPoint, Edge::EvaluationFails] {
            for run in [
                vec![failing, Edge::At(far)],
                vec![Edge::At(far), failing, Edge::At(near)],
                vec![Edge::At(near), failing],
                vec![failing],
            ] {
                classified.set(0);
                let on_face = search(&run, false);
                let kind = if failing == Edge::NoPoint {
                    band_defect(RUN_EDGE_GATHERED).kind()
                } else {
                    failure().kind()
                };
                assert_eq!(
                    on_face.as_ref().map_err(SolidError::kind),
                    Err(kind),
                    "a sample on its face gets the failure"
                );
                assert_eq!(
                    search(&run, true).unwrap(),
                    None,
                    "a sample off its face is dropped"
                );
                assert_eq!(
                    classified.get(),
                    2,
                    "the sample is classified once per search"
                );
            }
        }
    }
}

#[cfg(test)]
pub mod attribute_seed_tests {

    use super::*;
    use crate::geom::attribute::ObjectKey;
    use crate::math::Point3;
    use crate::primitive::api_primitives::create_box;

    /// A second base whose seed fails (an attribute list naming no object) fails the
    /// session's construction and leaves both bodies' attributes where they were: the
    /// target's were not taken before every seed succeeded.
    #[test]
    fn failed_seed_leaves_both_bodies_attributes() {
        let mut k = Kernel::default();
        let mut target = create_box(&mut k, Point3::ZERO, 1.0, 1.0, 1.0).unwrap();
        let face = crate::topology::brep::p1::faces(&target, None)
            .unwrap()
            .first()
            .copied()
            .unwrap();
        target
            .add_attribute(
                EntityRef::Face(face),
                Attribute::long(10_007, 7, Behavior::Copy),
            )
            .unwrap();
        let mut second = create_box(&mut k, Point3::new(5.0, 0.0, 0.0), 1.0, 1.0, 1.0).unwrap();
        let mut store = AttributeStore::new();
        let handle = store
            .insert(Attribute::long(10_008, 8, Behavior::Copy))
            .unwrap();
        // key 0 names no object (`loopuse::entity_of_notify_key`)
        store.add_attribute(ObjectKey(0), handle).unwrap();
        second.set_attributes(store);
        let target_before = target.attribute_store().clone();
        let second_before = second.attribute_store().clone();

        assert!(FilletSession::with_second_base(&mut k, &mut target, Some(&mut second)).is_err());
        assert_eq!(target.attribute_store(), &target_before);
        assert_eq!(second.attribute_store(), &second_before);
        assert_eq!(target.entity_attributes(EntityRef::Face(face)).len(), 1);
    }

    /// A hand-back that fails (the session store lists an attribute that was deleted,
    /// so `body_attributes` errors) puts each body's store from before the session
    /// back, rather than leaving the bodies with no attributes.
    #[test]
    fn failed_hand_back_restores_both_bodies_attributes() {
        let mut k = Kernel::default();
        let mut target = create_box(&mut k, Point3::ZERO, 1.0, 1.0, 1.0).unwrap();
        let face = crate::topology::brep::p1::faces(&target, None)
            .unwrap()
            .first()
            .copied()
            .unwrap();
        target
            .add_attribute(
                EntityRef::Face(face),
                Attribute::long(10_007, 7, Behavior::Copy),
            )
            .unwrap();
        let mut second = create_box(&mut k, Point3::new(5.0, 0.0, 0.0), 1.0, 1.0, 1.0).unwrap();
        let second_face = crate::topology::brep::p1::faces(&second, None)
            .unwrap()
            .first()
            .copied()
            .unwrap();
        second
            .add_attribute(
                EntityRef::Face(second_face),
                Attribute::long(10_008, 8, Behavior::Copy),
            )
            .unwrap();
        let target_before = target.attribute_store().clone();
        let second_before = second.attribute_store().clone();

        {
            let mut session =
                FilletSession::with_second_base(&mut k, &mut target, Some(&mut second)).unwrap();
            let store = &mut session.objects.attributes;
            let planted = store
                .insert(Attribute::long(10_009, 9, Behavior::Copy))
                .unwrap();
            // key 0 names no object (`loopuse::entity_of_notify_key`), so the hand-back
            // clears its list; dropping its only user deletes the attribute but leaves
            // the list naming it, and clearing that list then fails.
            store.add_attribute(ObjectKey(0), planted).unwrap();
            assert!(store.remove_user(planted, ObjectKey(0), false).unwrap());
            assert!(
                body_attributes(store, session.objects.target, session.objects.target_serial)
                    .is_err()
            );
        }
        assert_eq!(target.attribute_store(), &target_before);
        assert_eq!(second.attribute_store(), &second_before);
        assert_eq!(target.entity_attributes(EntityRef::Face(face)).len(), 1);
        assert_eq!(
            second.entity_attributes(EntityRef::Face(second_face)).len(),
            1
        );
    }
}

#[cfg(test)]
pub mod rails_fit_seam_tests {
    //! tangency-labs/solidcraft#17646: the rails check on the #2175 chamfer, through the
    //! session's own steps.

use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
    use crate::blend::fillet_solver::p5::{PassedCrossing, RailsFit};
    use crate::boolean::api_brep::boolean_difference;
    use crate::curve::curve::Curve;
    use crate::kernel::{KernelOptions, UpstreamFixes};
    use crate::math::det;
    use crate::math::{Point3, Vec3};
    use crate::primitive::api_curves::{create_arc, create_line_segment};
    use crate::primitive::api_primitives::create_sphere;
    use crate::query::api_queries::edge_closest_point;
    use crate::sweep::api_brep::create_linear_sweep;
    use std::f64::consts::PI;

    /// SolidCraft's fixes: every `UpstreamFixes` field on.
    fn solidcraft_kernel() -> Kernel {
        let mut k = Kernel::new(&KernelOptions::default());
        let mut f = UpstreamFixes::default();
        for &name in UpstreamFixes::NAMES {
            *f.flag_mut(name).unwrap() = true;
        }
        k.fixes = f;
        k
    }

    fn line(a: (f64, f64), b: (f64, f64)) -> Curve {
        Curve::from(
            create_line_segment(Vec3::new(a.0, a.1, 0.0), Vec3::new(b.0, b.1, 0.0)).unwrap(),
        )
    }

    /// #2175's body: a block with an arc side (17.5 high) less a ball r 5 at (2.5, 22.5, 5)
    /// (`tests/issue_2175_chamfer_rail_past_tangent_rim_end.rs` builds the same).
    fn body(k: &mut Kernel) -> Brep {
        let (c, r) = ((24.0625, 11.25), 26.5625);
        let a = |p: (f64, f64)| det::atan2(p.1 - c.1, p.0 - c.0);
        let (s, mut e) = (a((0.0, 22.5)), a((0.0, 0.0)));
        while e < s {
            e += 2.0 * PI;
        }
        let curves = [
            line((0.0, 0.0), (47.5, 0.0)),
            line((47.5, 0.0), (47.5, 22.5)),
            line((47.5, 22.5), (27.5, 22.5)),
            line((27.5, 22.5), (27.5, 12.5)),
            line((27.5, 12.5), (15.0, 12.5)),
            line((15.0, 12.5), (15.0, 22.5)),
            line((15.0, 22.5), (0.0, 22.5)),
            Curve::from(
                create_arc(Vec3::new(c.0, c.1, 0.0), r, s.to_degrees(), e.to_degrees()).unwrap(),
            ),
        ];
        let refs: Vec<Option<&Curve>> = curves.iter().map(Some).collect();
        let block = create_linear_sweep(k, &refs, Vec3::new(0.0, 0.0, 1.0), 17.5, true).unwrap();
        let ball = create_sphere(k, Point3::new(2.5, 22.5, 5.0), 5.0).unwrap();
        boolean_difference(k, block, ball).unwrap()
    }

    /// The rim edge from (2.5, 22.5, 10) round to (2.5, 22.5, 0).
    fn rim(k: &Kernel, b: &Brep) -> EdgeId {
        let q = Point3::new(3.152_630_987_392_417, 22.5, 0.042_775_695_948_521_88);
        let mut best = (f64::INFINITY, None);
        for &e in b.edge_list() {
            if let Ok(c) = edge_closest_point(k, b, e, q) {
                if c.closest.distance < best.0 {
                    best = (c.closest.distance, Some(e));
                }
            }
        }
        best.1.unwrap()
    }

    /// A session for `edges` blended `radius` with `generator`, its corners bevelled when
    /// `bevel`, driven in the executive's order (`FilletExecutive::create_fillet_brep`) to
    /// the rails check. The refusal checks before the corners are left out: they judge and
    /// build nothing the check reads. `rotate` may move a rail's start first. The first
    /// solver's judgement, the crossings it passed and its 3D tolerance.
    #[allow(clippy::too_many_arguments)] // the blend asked, as the session takes it
    fn judged(
        k: &mut Kernel,
        b: &mut Brep,
        edges: &[EdgeId],
        radius: f64,
        generator: FilletSurfaceGeneratorType,
        bevel: bool,
        rotate: &mut dyn FnMut(&Kernel, &mut FilletBrep, &[EdgeId]),
    ) -> (RailsFit, Vec<PassedCrossing>, f64) {
        let mut s = FilletSession::new(k, b).unwrap();
        let radii = vec![radius; edges.len()];
        let generators = vec![generator; edges.len()];
        s.prepare_per_edge_constant_radius_with_second(
            k,
            edges,
            &radii,
            &radii,
            &generators,
            1,
            1.0,
        )
        .unwrap();
        s.create_corners(k, None).unwrap();
        if bevel {
            for id in s.fillet_corners().unwrap() {
                s.set_corner_bevel(id, true).unwrap();
            }
        }
        s.with_filleting_context(k, |s, k| {
            s.objects.creation_smooth(k, &mut s.executive)?;
            if k.fixes.fillet_trace_reaches_rails {
                for solver in s.executive.solvers.clone() {
                    s.objects.creation_extend_trace_to_its_rails(k, solver)?;
                }
            }
            s.executive.create_corner_vertices(k, &mut s.objects)?;
            s.executive.adjust_corner_topology(k, &mut s.objects)?;
            s.executive.calculate_solver_geometry(k, &mut s.objects)?;
            let Some(&FilletObject::Solver(id)) = s.executive.solvers.first() else {
                panic!("no solver");
            };
            let objects = &mut s.objects;
            let live = objects
                .solvers
                .get_mut(id.0 as usize)
                .and_then(Option::as_mut)
                .unwrap();
            let mut rails = Vec::new();
            for g in live_solver_ops(live).solver().fillet_geoms() {
                for side in 0..2 {
                    rails.push(objects.pseudo.geom(g)?.rail(side).unwrap());
                }
            }
            rotate(k, &mut objects.pseudo, &rails);
            let tolerance = live_solver_ops(live).solver().approx_tol_3d;
            let mut context = SessionRollOver {
                corners: &mut objects.corners,
                executive: &s.executive,
                extended: None,
            };
            let (fit, crossings) = FilletSolver::rails_fit_their_faces_with_crossings_with_ops(
                live_solver_ops(live),
                k,
                objects.target,
                &mut objects.pseudo,
                &mut context,
                true,
            )?;
            Ok((fit, crossings, tolerance))
        })
        .unwrap()
    }

    /// The #2175 chamfer (0.5, bevelled corners) judged, its back-face rail (the one on the
    /// plane y = 22.5) started `turn` of the way along its own parameter from where it
    /// starts.
    fn chamfer_judged(k: &mut Kernel, turn: f64) -> (RailsFit, Vec<PassedCrossing>, f64) {
        let mut b = body(k);
        let e = rim(k, &b);
        let mut rotate = |k: &Kernel, pseudo: &mut FilletBrep, rails: &[EdgeId]| {
            if turn == 0.0 {
                return;
            }
            let back = *rails
                .iter()
                .find(|&&r| {
                    let c = crate::topology::edge::curve(pseudo.brep(), r)
                        .unwrap()
                        .unwrap();
                    (c.evaluate_point(k, 0.25).unwrap().y - 22.5).abs() < 1e-9
                })
                .unwrap();
            start_rail_at(k, pseudo, back, turn);
        };
        judged(
            k,
            &mut b,
            &[e],
            0.5,
            FilletSurfaceGeneratorType::Linear,
            true,
            &mut rotate,
        )
    }

    /// Move the start of the closed circular rail `rail` to its point `turn` of the way
    /// along its parameter: the circle turned about its own axis (the same point set), and
    /// the rail edge's vertices moved with it. The rail carries no UV trim curve on its mate
    /// here, so there is none to move with it.
    fn start_rail_at(k: &Kernel, pseudo: &mut FilletBrep, rail: EdgeId, turn: f64) {
        let brep = pseudo.brep_mut();
        let primary = crate::topology::edgeuse::p1::primary_edgeuse(brep, rail)
            .unwrap()
            .unwrap();
        let mate = crate::topology::edgeuse::p1::mate(brep, primary)
            .unwrap()
            .unwrap();
        assert!(crate::topology::edgeuse::p1::uv_trim_curve(brep, mate)
            .unwrap()
            .0
            .is_none());
        let mut curve = crate::topology::edge::curve(brep, rail)
            .unwrap()
            .unwrap()
            .clone();
        let at = |c: &Curve, t: f64| c.evaluate_point(k, t).unwrap();
        let (p0, p1, p2) = (
            at(&curve, 0.0),
            at(&curve, 1.0 / 3.0),
            at(&curve, 2.0 / 3.0),
        );
        // the circle's centre and axis: the circumcentre of three of its points,
        // p0 + (|a|^2 (b x n) + |b|^2 (n x a)) / (2 |n|^2)
        let (a, b) = (p1 - p0, p2 - p0);
        let n = a.cross(b);
        let centre = p0 + (b.cross(n) * a.dot(a) + n.cross(a) * b.dot(b)) * (0.5 / n.dot(n));
        let axis = n.unitize().unwrap();
        let q = at(&curve, turn);
        let (u, v) = (p0 - centre, q - centre);
        let angle = det::atan2(axis.dot(u.cross(v)), u.dot(v));
        let mut turned = crate::geom::axis2_placement::Axis2Placement::default();
        turned.init();
        turned.rotate_about_axis_at_point(angle, centre, axis);
        curve.transform(k, &turned, None).unwrap();
        let start = at(&curve, 0.0);
        assert!(start.distance(q) < 1e-9, "{start:?} for {q:?}");
        let radius = u.length();
        for i in 0..8 {
            let p = at(&curve, f64::from(i) / 8.0);
            assert!(((p - centre).length() - radius).abs() < 1e-9);
            assert!(axis.dot(p - centre).abs() < 1e-9);
        }
        brep.edge_mut(rail).unwrap().curve = Some(curve);
        let (first, last) = crate::topology::edge::start_end_vertices(brep, rail).unwrap();
        for vertex in [first, last].into_iter().flatten() {
            brep.vertex_mut(vertex).unwrap().point = q;
        }
    }

    /// tangency-labs/solidcraft#17646: the #2175 chamfer's back-face rail started inside its
    /// run off the face round the far side (where it starts on SolidCraft's kernel) and on
    /// the face: the rails check finds the same of the rails either way. Before, that run
    /// was two pieces at the first start, each passed over as past an end, and one run at
    /// the second, judged off its face (`left_across` and `return_across` one entry longer).
    #[test]
    fn the_back_face_rail_is_judged_the_same_wherever_it_starts() {
        let mut k = solidcraft_kernel();
        let (inside_run, _, _) = chamfer_judged(&mut k, 0.0);
        let mut k = solidcraft_kernel();
        let (on_face, _, _) = chamfer_judged(&mut k, 0.68);
        assert_eq!(inside_run, on_face);
    }

    /// tangency-labs/solidcraft#17646: the one crossing the #2175 chamfer's rails check
    /// passes is the back-face rail's crossing of the bottom face's edge, at
    /// (4.736, 22.5, 0), passed to the bottom end of the rim, (2.5, 22.5, 0). The End there
    /// is at a smooth vertex: it judges the rail on to its end on the cap plane, and refuses
    /// the chamfer (`tests/issue_2175_chamfer_rail_past_tangent_rim_end.rs`), on both kernels.
    #[test]
    fn the_chamfer_s_crossing_is_passed_to_the_bottom_end() {
        for kernel in [solidcraft_kernel, Kernel::default] {
            let mut k = kernel();
            let (fit, crossings, _) = chamfer_judged(&mut k, 0.0);
            assert!(fit.fit && !fit.wraps_past_both_ends, "{fit:?}");
            let [crossing] = crossings.as_slice() else {
                panic!("{crossings:?}");
            };
            assert!(crossing.point.distance(Point3::new(4.736, 22.5, 0.0)) < 1e-3);
            let b = body(&mut k);
            let e = rim(&k, &b);
            let ivl = b.edge(e).unwrap().interval;
            let t = if crossing.end == 0 {
                ivl.min()
            } else {
                ivl.max()
            };
            let end = crate::topology::edge::curve(&b, e)
                .unwrap()
                .unwrap()
                .evaluate_point(&k, t)
                .unwrap();
            assert!(end.distance(Point3::new(2.5, 22.5, 0.0)) < 1e-9, "{end:?}");
        }
    }

    /// The fork's tangent-end peg (`tests/fork_856b54e_tangent_end.rs` builds the same): a bar
    /// 40 x 16 x 10 whose far end is a half disc R 8 about (40, 8), with a disc R 8 standing
    /// 10 on its top about the same axis.
    fn peg(k: &mut Kernel) -> Brep {
        let p = Point3::new;
        let seg = |a: Point3, b: Point3| Curve::from(create_line_segment(a, b).unwrap());
        let bar = [
            seg(p(0.0, 0.0, 0.0), p(40.0, 0.0, 0.0)),
            Curve::from(create_arc(p(40.0, 8.0, 0.0), 8.0, -90.0, 90.0).unwrap()),
            seg(p(40.0, 16.0, 0.0), p(0.0, 16.0, 0.0)),
            seg(p(0.0, 16.0, 0.0), p(0.0, 0.0, 0.0)),
        ];
        let refs: Vec<Option<&Curve>> = bar.iter().map(Some).collect();
        let bar = create_linear_sweep(k, &refs, Vec3::new(0.0, 0.0, 1.0), 10.0, true).unwrap();
        let disc = [Curve::from(
            crate::primitive::api_curves::create_circle(p(40.0, 8.0, 10.0), 8.0).unwrap(),
        )];
        let refs: Vec<Option<&Curve>> = disc.iter().map(Some).collect();
        let disc = create_linear_sweep(k, &refs, Vec3::new(0.0, 0.0, 1.0), 10.0, true).unwrap();
        crate::boolean::api_brep::boolean_union(k, bar, disc).unwrap()
    }

    /// The peg's front top edge, (0, 0, 10) to (40, 0, 10).
    fn front_top(b: &Brep) -> EdgeId {
        let found: Vec<EdgeId> = b
            .edge_list()
            .iter()
            .copied()
            .filter(|&e| {
                let (s, t) = crate::topology::edge::start_end_vertices(b, e).unwrap();
                let s = b.vertex(s.unwrap()).unwrap().point;
                let t = b.vertex(t.unwrap()).unwrap().point;
                (s.z - 10.0).abs() < 1e-9
                    && (t.z - 10.0).abs() < 1e-9
                    && s.y.abs() < 1e-9
                    && t.y.abs() < 1e-9
                    && (s.x - t.x).abs() > 30.0
            })
            .collect();
        let [e] = found.as_slice() else {
            panic!("{found:?}");
        };
        *e
    }

    /// The peg's kernel (`tests/fork_856b54e_tangent_end.rs`).
    fn peg_kernel() -> Kernel {
        let mut k = Kernel::default();
        k.fixes.fillet_trace_reaches_rails = true;
        k.fixes.fillet_chamfer_cone_on_arc = true;
        k
    }

    /// tangency-labs/solidcraft#17646: the peg's front round (2) ends at a tangent end
    /// (`generic-blend.md` §3.1): the front face runs tangent into the end cylinder across the
    /// seam T at x = 40. The rails check passes the front-face rail's crossing of T at
    /// (40, 0, 8), in span, heading out past the edge's end (40, 0, 10). The End builds its
    /// end curve outward from that event: in the round built, its rail end on T is that
    /// crossing, within the solver's 3D tolerance.
    #[test]
    fn the_front_round_s_crossing_is_its_tangent_end_s_rail_end() {
        let mut k = peg_kernel();
        let mut b = peg(&mut k);
        let e = front_top(&b);
        let (fit, crossings, tolerance) = judged(
            &mut k,
            &mut b,
            &[e],
            2.0,
            FilletSurfaceGeneratorType::Circular,
            false,
            &mut |_, _, _| {},
        );
        assert!(fit.fit, "{fit:?}");
        let at_t: Vec<&PassedCrossing> = crossings
            .iter()
            .filter(|c| c.point.distance(Point3::new(40.0, 0.0, 8.0)) < 1e-3)
            .collect();
        assert_eq!(at_t.len(), 1, "{crossings:?}");
        // the round built: the result's vertices on T (x = 40 on the front face y = 0)
        let mut k = peg_kernel();
        let mut b = peg(&mut k);
        let e = front_top(&b);
        {
            let mut s = FilletSession::new(&mut k, &mut b).unwrap();
            s.prepare_constant_radius_edges(&mut k, &[e], 2.0, 1, 1, 1.0)
                .unwrap();
            s.do_fillet(&mut k).unwrap();
        }
        let on_t: Vec<Point3> = crate::topology::brep::p1::vertices(&b, None)
            .unwrap()
            .into_iter()
            .map(|v| b.vertex(v).unwrap().point)
            .filter(|p| (p.x - 40.0).abs() < 1e-6 && p.y.abs() < 1e-6)
            .collect();
        for crossing in at_t {
            assert!(
                on_t.iter().any(|p| p.distance(crossing.point) <= tolerance),
                "{crossing:?} against {on_t:?} (tolerance {tolerance:e})"
            );
        }
    }

    /// If a corner matches [`BlendCornerEvent::TightCornerJoin`] during `create_corners` and
    /// then fails to build during `create_fillet_brep`, the executive disarms the tight-corner
    /// bridges and falls back cleanly to today's rolling-ball `NoRoom` (`BallDoesNotFit`) refusal
    /// naming the tight cylinder's radius `r`.
    #[test]
    fn tight_corner_post_match_build_failure_falls_back_to_ball_does_not_fit() {
        use crate::blend::blend_corner::BlendCornerEvent;
        use crate::blend::fillet_executive::p3::NoRoomReason;
        use crate::blend::fillet_geom::p1::FilletErrorType;
        use crate::blend::fillet_solver::p5::{edge_bounds_material, is_concave_edge};
        use crate::boolean::api_brep::boolean_difference;
        use crate::primitive::api_primitives::create_box;
        use crate::topology::brep::p1::edges as brep_edges;
        use crate::topology::edge;

        let mut k = Kernel::default();
        let outer = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 40.0, 20.0, 20.0).unwrap();
        let cut = create_box(&mut k, Point3::new(10.0, 0.0, 10.0), 20.0, 10.0, 10.0).unwrap();
        let mut b = boolean_difference(&mut k, outer, cut).unwrap();

        let pick_edge = |k: &Kernel, b: &Brep, target: [f64; 3]| -> EdgeId {
            let pt = Point3::new(target[0], target[1], target[2]);
            brep_edges(b, None)
                .unwrap()
                .into_iter()
                .min_by(|&a, &c| {
                    let dist = |e: EdgeId| {
                        let crv = edge::curve(b, e).unwrap().unwrap();
                        let ivl = edge::interval(b, e).unwrap();
                        crv.evaluate_point(k, ivl.evaluate(0.5))
                            .unwrap()
                            .distance(pt)
                    };
                    dist(a).total_cmp(&dist(c))
                })
                .unwrap()
        };

        let v_edges = [
            pick_edge(&k, &b, [10.0, 10.0, 15.0]),
            pick_edge(&k, &b, [30.0, 10.0, 15.0]),
        ];
        {
            let mut s = FilletSession::new(&mut k, &mut b).unwrap();
            s.prepare_constant_radius_edges(&mut k, &v_edges, 2.0, 1, 1, 1.0)
                .unwrap();
            s.do_fillet(&mut k).unwrap();
        }

        let mut floor_edges = Vec::new();
        for e in brep_edges(&b, None).unwrap() {
            let Some(c) = edge::curve(&b, e).unwrap() else {
                continue;
            };
            let ivl = edge::interval(&b, e).unwrap();
            let on_floor = [0.0, 0.5, 1.0]
                .iter()
                .all(|&t| (c.evaluate_point(&k, ivl.evaluate(t)).unwrap().z - 10.0).abs() < 1e-4);
            if on_floor
                && edge_bounds_material(&b, e).unwrap()
                && is_concave_edge(&k, &mut b, e).unwrap()
            {
                floor_edges.push(e);
            }
        }
        assert_eq!(floor_edges.len(), 5);

        let mut s = FilletSession::new(&mut k, &mut b).unwrap();
        let radii = vec![5.0_f64; floor_edges.len()];
        let xs = vec![FilletSurfaceGeneratorType::Circular; floor_edges.len()];
        s.prepare_per_edge_constant_radius(&mut k, &floor_edges, &radii, &xs, 1, 1.0)
            .unwrap();
        s.create_corners(&k, None).unwrap();

        let matched: Vec<usize> = s
            .objects
            .corners
            .iter()
            .enumerate()
            .filter_map(|(i, c)| {
                c.blend
                    .is_some_and(|bl| bl.event == BlendCornerEvent::TightCornerJoin)
                    .then_some(i)
            })
            .collect();
        assert_eq!(matched.len(), 4, "two tight corners have 4 Join endpoints");

        // Induce a post-match corner build failure by dropping one corner's bridge payload
        // while keeping its TightCornerJoin event.
        s.objects.corners[matched[0]].tight_corner = None;
        let err = s.create_fillet_brep(&mut k, None);
        assert!(err.is_err(), "broken tight corner must fail");

        let info = s.error_info();
        assert_eq!(
            info.code,
            FilletErrorType::NoRoom as i32,
            "unexpected error code: {}",
            info.comment
        );
        assert_eq!(
            info.no_room_reason(),
            Some(NoRoomReason::BallDoesNotFit),
            "unexpected no_room reason: {}",
            info.comment
        );
        assert!(
            info.comment
                .contains("curves tighter than the rolling ball of radius 5")
                && info.comment.contains("a radius below 2 fits"),
            "unexpected fallback message: {}",
            info.comment
        );
        assert!(
            (s.executive.fit_radius - 2.0).abs() < 1e-9,
            "unexpected fit radius: {}",
            s.executive.fit_radius
        );
    }

    #[test]
    fn band_reach_bound_includes_outward_rounding_and_tightens_straight_rail() {
        use crate::geom::extent1d::Extent1d;
        use crate::primitive::api_curves::create_line_segment;
        let k = Kernel::new(&KernelOptions::default());
        // Offset by 1e6 so any origin-frame rounding term would be 1e6x larger than own-frame.
        let shift = Vec3::new(1.0e6, -2.0e6, 5.0e5);
        let width = 2.0_f64;
        let len = 100.0_f64;
        let e0 = Point3::new(0.0, 0.0, 0.0) + shift;
        let e1 = Point3::new(len, 0.0, 0.0) + shift;
        let r0 = Point3::new(0.0, width, 0.0) + shift;
        let r1 = Point3::new(len, width, 0.0) + shift;
        let edge = Curve::from(create_line_segment(e0, e1).unwrap());
        let rail = Curve::from(create_line_segment(r0, r1).unwrap());
        let e_ivl = edge.natural_interval();
        let r_ivl = rail.natural_interval();
        let (rail_reach, w_end) =
            band_reach_bound(&k, &rail, &r_ivl, &r_ivl, &edge, &e_ivl, [e0, e1]).unwrap();
        let exact_reach = std::f64::consts::SQRT_2 * width;
        assert!(
            rail_reach > exact_reach,
            "rail_reach {rail_reach} must strictly exceed sqrt(2)*width {exact_reach} (outward rounding)"
        );
        assert!(
            rail_reach < exact_reach + 1.0e-7,
            "straight-edge reach {rail_reach} must stay near sqrt(2)*width {exact_reach}, not edge length {len}"
        );
        for (i, &w) in w_end.iter().enumerate() {
            assert!(
                w > width && w < width + 1.0e-7,
                "w_end[{i}] = {w} must tightly bound {width} from above"
            );
        }
        // Disjoint AABB distance lower bound must never exceed exact Euclidean distance.
        let mut a = Extent3d::from_point(Point3::new(0.0, 0.0, 0.0));
        a.add_point(Point3::new(1.0, 1.0, 1.0));
        let mut b = Extent3d::from_point(Point3::new(4.0, 5.0, 1.0));
        b.add_point(Point3::new(6.0, 7.0, 2.0));
        let lo = aabb_distance_lower(&a, &b);
        assert!(
            lo <= 5.0 && lo > 5.0 - 1.0e-12,
            "unexpected aabb_distance_lower: {lo}"
        );
        let mut ivl_bad = Extent1d::new();
        let _ = ivl_bad.set_min_max(f64::NAN, 1.0);
        assert!(distance_upper(e0, e1, f64::NAN, 0.0).is_none());
    }
}
