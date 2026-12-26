// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::setback` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend2::blend::blend_corner::setback::*;
pub use ::solidcore_blend3::blend::blend_corner::setback::*;
pub use ::solidcore_blend4::blend::blend_corner::setback::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::sync::Arc;

use crate::blend::blend_corner::ball::{
    bad_input, bad_setup, corner_input, defect, edge_use_without_edge, face_without_surface,
    missing_defect, solver_input, solver_of_edgeuse_or_mate, unbuildable, unbuildable_missing,
    BallSolvers,
};
use crate::blend::blend_corner::on_face::{self, Clearance};
use crate::blend::blend_corner::piece::{
    restrict, section_trace, CornerPiece, Decision, OtherEdge,
};
use crate::blend::blend_corner::swept::fmt_g;
use crate::blend::blend_corner::{BlendCorner, BlendCornerEvent};
use crate::blend::blend_refusal::{
    BlendRefusal, SetbackTooLongWhy, SetbackTooShortWhy, SetbackUncertifiedWhy,
};
use crate::blend::blend_setback::{
    bisect_thousandths, certified_scale, containment_kept, distances, fill_hole_counted,
    fill_hole_probe, fill_hole_probe_with_spring_lifts, fill_hole_with_spring_lifts,
    model_end_reversal, model_rounds, past_crossing, same_nurb_form, spring_curve, unequal_radii,
    Edge, Face, FaceKind, FacePlane, Fill, FillStats, Probe, Round, SpringCurve,
};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, test_g1_continuity};
use crate::blend::fillet_corner::p3::{CornerPatchEnv, FilletCorner, FilletCornerKind};
use crate::blend::fillet_corner::topology::new_corner_vertex;
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletErrorType,
    FilletGeomId, FilletVertexType,
};
use crate::blend::fillet_geom::p2::{set_back_frame, set_back_params};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolverType, FilletSurfaceGeneratorType};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerStep, EaseStop, FilletSetUp, SolverFailure,
};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR};

use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::vector3d::sqrt;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::procedural_blend::corner::{CornerDefinition, SetbackFill};
use crate::surface::side::Bracket;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::face::p4 as face4;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::blend::fillet_geom::p1::{FilletSolverId, FilletVertex};
    use crate::blend::fillet_solver::p1::FilletSolver;
    use crate::topology::Vertex;

    struct UnplacedSetback;

    impl BallSolvers for UnplacedSetback {
        fn solver_of_edgeuse(&self, _: EdgeuseId) -> Result<Option<FilletSolverId>> {
            Err(SolidError::null_pointer("test"))
        }

        fn solver(&self, _: FilletSolverId) -> Result<&FilletSolver> {
            Err(SolidError::null_pointer("test"))
        }

        fn solver_type(&self, _: FilletSolverId) -> Result<FilletSolverType> {
            Err(SolidError::null_pointer("test"))
        }

        fn offset_radii_can_change(&self, _: FilletSolverId) -> Result<bool> {
            Err(SolidError::null_pointer("test"))
        }
    }

    impl SetbackSolvers for UnplacedSetback {
        fn calc_set_back_vert(
            &mut self,
            _: &Kernel,
            _: &Brep,
            pseudo: &mut FilletBrep,
            _: &FilletCorner,
            vertex: VertexId,
        ) -> Result<()> {
            pseudo
                .fillet_vertex_mut(vertex)?
                .set_status(FilStatus::SolverNotConverge);
            Ok(())
        }
    }

    /// The refusal of a growth whose setback vertices are placed at no scale, held by
    /// `rail_bound`, beside a curved face or not, and its corner's vertex.
    fn unplaced_growth(rail_bound: Option<f64>, curved: bool) -> (SetbackRefusal, VertexId) {
        let k = Kernel::default();
        let mut target = Brep::new();
        let vertex = target.add_vertex_record(Vertex::default()).unwrap();
        let mut pseudo = FilletBrep::new();
        let end_vertex = pseudo
            .brep_mut()
            .add_vertex_record(Vertex::default())
            .unwrap();
        let mut placed = FilletVertex::new(&k, None);
        placed.set_status(FilStatus::Processed);
        pseudo.insert_fillet_vertex(end_vertex, placed);
        let mut corner = FilletCorner::new(
            FilletCornerKind::NByTwo,
            Some(vertex),
            None,
            None,
            1e-5,
            1e-4,
        );
        corner.vertices = vec![end_vertex; 3];
        corner.setback = Some(SetbackCorner {
            setbacks: vec![1.0],
            ..SetbackCorner::default()
        });
        let planes = CornerPlanes {
            faces: Vec::new(),
            planes: vec![Face {
                kind: FaceKind::Cylinder,
                axis: Vec3::Z,
                radius: 10.0,
                ..Face::default()
            }],
            edges: vec![
                Edge {
                    away: Vec3::X,
                    radius: 1.0,
                    faces: [0, 0],
                },
                Edge {
                    away: Vec3::Y,
                    radius: 2.0,
                    faces: [0, 0],
                },
            ],
        };
        let growth = Growth {
            k: &k,
            target: &target,
            planes: &planes,
            tol: corner.approx_tol_3d,
            ordered_planar_g1: false,
            lift_springs: true,
            model_grown: false,
            base: vec![1.0],
            most: vec![1.25],
            rail_bound,
        };

        let Err(refusal) = grow_curved(
            &growth,
            &mut pseudo,
            &mut corner,
            &mut UnplacedSetback,
            None,
            curved,
            2.0,
            None,
        )
        .unwrap() else {
            panic!("a fill cannot certify without placed ends");
        };
        (refusal, vertex)
    }

    #[test]
    fn unplaced_growth_preserves_the_typed_rail_reach_refusal() {
        let reach = 1.25;
        let (refusal, vertex) = unplaced_growth(Some(reach), true);
        assert_eq!(
            refusal.refusal,
            Some(BlendRefusal::SetbackUncertifiedWithinRails { vertex, reach }),
            "{}",
            refusal.comment
        );
    }

    /// A growth that certifies no fill, the rails' reach not holding it (here no scale places
    /// the vertices), is refused at its vertex by the certificate asked for: convex between
    /// planes, else no more concave than the faces.
    #[test]
    fn growth_that_certifies_nothing_is_refused_at_its_vertex() {
        for (curved, why) in [
            (true, SetbackUncertifiedWhy::ConcaveFill),
            (false, SetbackUncertifiedWhy::ConvexFill),
        ] {
            let (refusal, vertex) = unplaced_growth(None, curved);
            assert_eq!(refusal.fit_setback, Some(0.0));
            assert_eq!(
                refusal.refusal,
                Some(BlendRefusal::SetbackUncertified { vertex, why }),
                "{}",
                refusal.comment
            );
        }
    }

    /// A box with its first edge's curve taken away, the edge and its start vertex.
    fn box_with_curveless_edge() -> (Brep, EdgeId, VertexId) {
        let mut k = Kernel::default();
        let mut b = crate::primitive::api_primitives::create_box(&mut k, Vec3::ZERO, 1.0, 1.0, 1.0)
            .unwrap();
        let e = b.edges().ids().next().unwrap();
        let v = edge::start_vertex(&b, e).unwrap().unwrap();
        b.edge_mut(e).unwrap().curve = None;
        (b, e, v)
    }

    /// An edge without a curve has no direction away from its vertex: the body's edge
    /// without a curve, named, with the null-pointer status the bare status had.
    #[test]
    fn an_edge_without_a_curve_is_named() {
        let (b, e, v) = box_with_curveless_edge();
        let err = away_from(&Kernel::default(), &b, e, v).unwrap_err();
        assert_eq!(err.blend_failure(), Some(&BlendFailure::EdgeWithoutCurve));
        assert_eq!(err.entity(), Some(EntityRef::Edge(e)));
        assert_eq!(err.operation(), OP_CLASSIFY);
        assert_eq!(
            crate::error::upstream_status(&err),
            Some(crate::error::SM_ERR_NULL_POINTER)
        );
    }
    use crate::blend::blend_setback::FaceKind;

    /// The rail of a ball of radius `r` rolling between `face` and the plane through `q` with
    /// unit normal `m` (its centre `c` at `r` from both, `sign` as in [`rail_direction`]),
    /// stepped `h` along the centre's curve (Newton on the two offsets, in the plane of their
    /// normals): the rail's point there.
    fn rail_point(face: &Face, c: Point3, m: Vec3, q: Point3, r: f64, sign: f64, h: f64) -> Point3 {
        let (_, n) = face.distance(c);
        let mut x = c + n.cross(m).unitize().unwrap() * h;
        for _ in 0..50 {
            let (df, nf) = face.distance(x);
            let dg = (x - q).dot(m);
            let (f1, f2) = (df + sign * r, dg + sign * r);
            // x += a nf + b m with nf . (a nf + b m) = -f1, m . (a nf + b m) = -f2
            let c12 = nf.dot(m);
            let det = 1.0 - c12 * c12;
            let a = (-f1 + c12 * f2) / det;
            let b = (-f2 + c12 * f1) / det;
            x += nf * a + m * b;
        }
        let (_, n) = face.distance(x);
        x + n * (sign * r)
    }

    /// `rail_direction` against the rail's direction by central differences, where the round
    /// runs obliquely to the face's principal directions (the other face a tilted plane), so
    /// that `normal_turn` turns it: a convex cylinder, a cone, a sphere, and a concave corner
    /// beside a bore (`sign` -1, the material outside the cylinder).
    #[test]
    fn a_rails_direction_in_closed_form_is_its_derivative() {
        let r = 1.5;
        let tilt = Vec3::new(0.3, 0.6, 0.74).unitize().unwrap();
        let quadric = |kind, slope: f64, side: f64| Face {
            point: Point3::ZERO,
            normal: Vec3::X,
            kind,
            axis: Vec3::Z,
            radius: 10.0,
            slope,
            side,
        };
        for (name, face, sign) in [
            ("cylinder", quadric(FaceKind::Cylinder, 0.0, 1.0), 1.0),
            ("cone", quadric(FaceKind::Cone, -0.4, 1.0), 1.0),
            ("sphere", quadric(FaceKind::Sphere, 0.0, 1.0), 1.0),
            ("bore", quadric(FaceKind::Cylinder, 0.0, -1.0), -1.0),
        ] {
            // a point of the face off its axis, its ball's centre, and the plane the ball
            // touches with normal `tilt`
            let p0 = Point3::new(6.0, 7.0, 2.0);
            let (d, n) = face.distance(p0);
            let p = p0 - n * d;
            let (_, n) = face.distance(p);
            let c = p - n * (sign * r);
            let q = c + tilt * (sign * r);
            let ours = rail_direction(&face, p, &Face::plane(q, tilt), q, r, sign).unwrap();
            let h = 1e-5;
            let fd = rail_point(&face, c, tilt, q, r, sign, h)
                - rail_point(&face, c, tilt, q, r, sign, -h);
            let fd = fd.unitize().unwrap();
            let turned = ours.cross(fd).length();
            // the centre's own direction differs from the rail's wherever the face is curved
            // across it: the test would not see a turn left out
            let centre_off = n.cross(tilt).unitize().unwrap().cross(fd).length();
            assert!(
                turned <= 1e-8,
                "{name}: closed form off the derivative by {turned}"
            );
            if face.kind != FaceKind::Sphere {
                assert!(
                    centre_off > 1e-3,
                    "{name}: the turn is not exercised ({centre_off})"
                );
            }
        }
    }

    #[test]
    fn beside_threads_is_disabled_when_polls_are_counted() {
        use crate::kernel::CancelToken;

        let mut k = Kernel::default();
        k.set_cancel_token(CancelToken::with_fuel(u64::MAX));
        assert!(!beside_threads(&k));

        k.set_cancel_token(CancelToken::after_polls(u64::MAX));
        assert!(!beside_threads(&k));

        let joined = CancelToken::new().either(&CancelToken::with_fuel(u64::MAX));
        k.set_cancel_token(joined);
        assert!(!beside_threads(&k));

        // A plain cancel token counts no polls, so it does not suppress the worker.
        k.set_cancel_token(CancelToken::new());
        let expected = !cfg!(target_arch = "wasm32")
            && std::thread::available_parallelism().map_or(1, usize::from) >= 2;
        assert_eq!(beside_threads(&k), expected);
    }
}
