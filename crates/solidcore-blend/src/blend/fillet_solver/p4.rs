// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p4` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_solver::p4::*;
pub use ::solidcore_blend2::blend::fillet_solver::p4::*;
pub use ::solidcore_blend3::blend::fillet_solver::p4::*;
pub use ::solidcore_blend4::blend::fillet_solver::p4::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::{FilletSolver, FilletSolverOps};
use super::p2::SolverErrorObject;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletBrep, FilletErrorType, FilletGeomId, FilletGeomType, FilletSolverId,
};
use crate::blend::fillet_geom::p3::{NoCorners, SplitCorners};
use crate::blend::fillet_intersector::{FilletIntersector, StepSolve as StepSolveFlags};
use crate::blend::fillet_solver::p1::NoExtensionCorners;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::edgeuse::p3::{self as edgeuse_p3, BinormalOptions};
use crate::topology::{Brep, EdgeId, EdgeuseId, VertexuseId};

#[cfg(test)]
pub mod tests_c1 {
use crate::methods::*;

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::blend::fillet_custom_solver::SurfaceId;
    use crate::blend::fillet_geom::p1::{
        FilletGeom, FilletVertex, FilletVertexType, FilletVertexuse,
    };
    use crate::blend::fillet_solver::p1::OffsetSurfaceSlot;
    use crate::curve::line::Line;
    use crate::geom::vector2d::Vec2;
    use crate::intersect::surface_intersector::p1::SrfIndex;
    use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
    use crate::topology::{Edgeuse, Vertexuse};

    /// A solver whose `SetExtensionFlags` is a no-op (the base one needs the
    /// executive).
    struct C1Ops(FilletSolver);

    impl FilletSolverOps for C1Ops {
        fn as_solver_ops(&mut self) -> &mut dyn FilletSolverOps {
            self
        }

        fn solver(&self) -> &FilletSolver {
            &self.0
        }
        fn solver_mut(&mut self) -> &mut FilletSolver {
            &mut self.0
        }
        fn set_extension_flags(
            &mut self,
            _k: &Kernel,
            _b: &Brep,
            _corners: &dyn crate::blend::fillet_solver::p1::ExtensionCorners,
        ) -> Result<()> {
            Ok(())
        }
    }

    fn plane(z: f64) -> Surface {
        Surface::from(crate::surface::plane::Plane::new(
            Point3::new(0.0, 0.0, z),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec2::new(1.0, 1.0),
            &Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0),
        ))
    }

    fn line_curve(a: [f64; 3], b: [f64; 3], dim: u64) -> Curve {
        Curve::from(Line::from_points(
            Point3::new(a[0], a[1], a[2]),
            Point3::new(b[0], b[1], b[2]),
            dim,
        ))
    }

    /// Target B-rep: one edge (curve `curve`, interval [0,1]) with two edge uses,
    /// each with an open line as UV trim curve.
    fn target(curve: Option<Curve>) -> (Brep, [EdgeuseId; 2]) {
        let mut b = Brep::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0)).unwrap();
        let v1 = b.add_vertex(Point3::new(1.0, 0.0, 0.0)).unwrap();
        let e = b.add_edge(v0, v1).unwrap();
        b.edge_mut(e).unwrap().curve = curve;
        b.edge_mut(e).unwrap().interval = Extent1d::from_min_max(0.0, 1.0);
        let mut eus = Vec::new();
        for o in [OrientType::Same, OrientType::Opposite] {
            let eu = b
                .add_edgeuse_record(Edgeuse {
                    edge: Some(e),
                    orientation: o,
                    uv_trim_curve: Some(line_curve([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 2)),
                    ..Edgeuse::default()
                })
                .unwrap();
            eus.push(eu);
        }
        b.edge_mut(e).unwrap().edgeuses.clone_from(&eus);
        (b, [eus[0], eus[1]])
    }

    /// Pseudo B-rep with geometry 0 whose two rails each have two edge uses, the
    /// vertex types and orientations given per rail edge use, and rail-end points with
    /// noisy UVs (`base + 1e-13`).
    fn fillets(
        k: &Kernel,
        spec: [[(FilletVertexType, OrientType, f64); 2]; 2],
    ) -> (FilletBrep, FilletGeomId, Vec<VertexuseId>) {
        let mut f = FilletBrep::new();
        let mut geom = FilletGeom::new(k, None, FilletGeomType::Default).unwrap();
        let mut vus = Vec::new();
        for (rail_index, rail_spec) in spec.iter().enumerate() {
            let va = f.brep_mut().add_vertex(Point3::new(0.0, 0.0, 0.0)).unwrap();
            let vb = f.brep_mut().add_vertex(Point3::new(1.0, 0.0, 0.0)).unwrap();
            let rail = f.new_fillet_edge(va, vb, None).unwrap();
            let mut eus = Vec::new();
            for (j, (vtype, orient, base)) in rail_spec.iter().enumerate() {
                let v = if j == 0 { va } else { vb };
                let vu = f
                    .brep_mut()
                    .add_vertexuse_record(Vertexuse {
                        vertex: Some(v),
                        ..Vertexuse::default()
                    })
                    .unwrap();
                let eu = f
                    .brep_mut()
                    .add_edgeuse_record(Edgeuse {
                        edge: Some(rail),
                        orientation: *orient,
                        vertexuse: Some(vu),
                        ..Edgeuse::default()
                    })
                    .unwrap();
                eus.push(eu);
                let mut fv = FilletVertex::new(k, None);
                fv.set_fillet_vertex_type(*vtype);
                f.insert_fillet_vertex(v, fv);
                let mut fvu = FilletVertexuse::new();
                *fvu.tsect_pnt_mut().uv_pos_mut(SrfIndex::First) =
                    Point2::new(base + 1.0e-13, base + 0.25);
                *fvu.tsect_pnt_mut().uv_pos_mut(SrfIndex::Second) =
                    Point2::new(base + 0.5 - 1.0e-13, 0.123_456_789);
                f.insert_fillet_vertexuse(vu, fvu);
                vus.push(vu);
            }
            f.brep_mut().edge_mut(rail).unwrap().edgeuses = eus;
            geom.set_rail(rail_index, Some(rail));
        }
        let g = f.add_geom(geom);
        (f, g, vus)
    }

    fn solver(k: &Kernel, eus: [EdgeuseId; 2]) -> C1Ops {
        let mut s = FilletSolver::new(1.0e-5, 0.01, 0.01);
        s.edgeuses = [Some(eus[0]), Some(eus[1])];
        for (i, z) in [(0usize, 0.0), (1, 1.0)] {
            let surface =
                OffsetSurface::new(k, 0.5, plane(z), SurfaceId::Free(i as u32), 0).unwrap();
            s.set_surface(
                i,
                Some(OffsetSurfaceSlot {
                    key: i as u64,
                    surface,
                }),
            )
            .unwrap();
        }
        s.fillet_geoms.push(FilletGeomId(0));
        C1Ops(s)
    }

    const ROWS: [[(FilletVertexType, OrientType, f64); 2]; 2] = [
        [
            (FilletVertexType::Unknown, OrientType::Same, 1.0),
            (FilletVertexType::Mate, OrientType::Opposite, 2.0),
        ],
        [
            (
                FilletVertexType::RailXExtendedEdgeuse,
                OrientType::Same,
                3.0,
            ),
            (FilletVertexType::Unknown, OrientType::Opposite, 4.0),
        ],
    ];

    #[test]
    fn setup_reads_edge_surfaces_and_geometry() {
        let k = Kernel::default();
        let (mut tb, eus) = target(Some(line_curve([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], 3)));
        let (mut fb, g, _) = fillets(&k, ROWS);
        let mut ops = solver(&k, eus);
        let mut cx = Cx {
            k: &k,
            target: &mut tb,
            fillets: &mut fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let st = c1_setup(&mut ops, &mut cx).unwrap();
        assert_eq!(st.ivl.min(), 0.0);
        assert_eq!(st.ivl.max(), 1.0);
        assert_eq!(st.pv_start[0], Point3::new(0.0, 0.0, 0.0));
        assert_eq!(st.pv_end[0], Point3::new(2.0, 0.0, 0.0));
        assert_eq!(st.geom0, g);
        assert!(!st.split_original_fillet);
        assert!(st.do_sorting);
        assert!(st.tsect_pnts.is_empty());
    }

    #[test]
    fn setup_statuses() {
        let k = Kernel::default();
        let (mut fb, _g, _) = fillets(&k, ROWS);

        // no edge curve: at the edge, SM_ERR_NULL_POINTER
        let (mut tb, eus) = target(None);
        let curveless_edge = tb.edgeuse(eus[0]).unwrap().edge.unwrap();
        let mut ops = solver(&k, eus);
        let mut cx = Cx {
            k: &k,
            target: &mut tb,
            fillets: &mut fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let e = c1_setup(&mut ops, &mut cx).unwrap_err();
        assert_eq!(
            e.blend_failure(),
            Some(&BlendFailure::EdgeWithoutCurve),
            "{e:?}"
        );
        assert_eq!(
            e.entity(),
            Some(crate::error::EntityRef::Edge(curveless_edge))
        );
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR_NULL_POINTER));

        // an edge use of the caller's body without an edge: at the edge use,
        // SM_ERR_NULL_POINTER
        let (mut tb, eus) = target(Some(line_curve([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], 3)));
        tb.edgeuse_mut(eus[0]).unwrap().edge = None;
        let (mut edgeless_fb, _, _) = fillets(&k, ROWS);
        let mut edgeless_ops = solver(&k, eus);
        let mut edgeless_cx = Cx {
            k: &k,
            target: &mut tb,
            fillets: &mut edgeless_fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let e = c1_setup(&mut edgeless_ops, &mut edgeless_cx).unwrap_err();
        assert_eq!(
            e.blend_failure(),
            Some(&BlendFailure::EdgeUseWithoutEdge),
            "{e:?}"
        );
        assert_eq!(e.entity(), Some(crate::error::EntityRef::Edgeuse(eus[0])));
        assert!(!e.is_defect(), "{e:?}");
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR_NULL_POINTER));

        // an edge curve not of a B-spline class (a Hermite curve): SM_ERR_NULL_POINTER
        let (mut tb, eus) = target(Some(Curve::from(
            crate::curve::hermite_curve::HermiteCurve::new(
                Point3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Point3::new(2.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                3,
            ),
        )));
        let (mut hermite_fb, _, _) = fillets(&k, ROWS);
        let mut hermite_ops = solver(&k, eus);
        let mut hermite_cx = Cx {
            k: &k,
            target: &mut tb,
            fillets: &mut hermite_fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let e = c1_setup(&mut hermite_ops, &mut hermite_cx).unwrap_err();
        assert!(
            matches!(
                e.blend_failure(),
                Some(BlendFailure::Solver(SolverFailure::EdgeCurveNotBSpline {
                    kind,
                    ..
                })) if *kind == "SmHermiteCurve_TYPE"
            ),
            "{e:?}"
        );
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR_NULL_POINTER));

        // no edge use 0: an upstream NULL dereference
        ops.0.edgeuses = [None, None];
        let e = c1_setup(&mut ops, &mut cx).unwrap_err();
        assert!(matches!(e, SolidError::InvalidInput { .. }));

        // the base SetExtensionFlags fails first (no vertex uses, no executive)
        let mut base = solver(&k, eus).0;
        assert!(c1_setup(&mut base, &mut cx).is_err());
    }

    #[test]
    fn rail_ends_skip_mates_order_by_orientation_and_clean_noise() {
        let k = Kernel::default();
        let (mut tb, eus) = target(Some(line_curve([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], 3)));
        let (mut fb, _g, vus) = fillets(&k, ROWS);
        let mut ops = solver(&k, eus);
        let mut cx = Cx {
            k: &k,
            target: &mut tb,
            fillets: &mut fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let mut st = c1_setup(&mut ops, &mut cx).unwrap();
        let pass = c1_collect_points(&mut ops, &mut cx, &mut st, 0)
            .unwrap()
            .unwrap();
        // rail 0: VU0 (SAME, front); VU1 mate skipped; rail 1: VU2 extended skipped,
        // VU3 (OPPOSITE, back)
        let order: Vec<TsRef> = vec![TsRef::Vertexuse(vus[0]), TsRef::Vertexuse(vus[3])];
        assert_eq!(pass.all, order);
        assert!(st.store.local.is_empty());
        assert!(st.do_sorting);
        // CleanUpNoise written into the vertex uses that were collected
        let p0 = cx.fillets.fillet_vertexuse(vus[0]).unwrap().tsect_pnt();
        assert_eq!(p0.uv_pos(SrfIndex::First), Point2::new(1.0, 1.25));
        assert_eq!(p0.uv_pos(SrfIndex::Second), Point2::new(1.5, 0.123_456_789));
        let p3 = cx.fillets.fillet_vertexuse(vus[3]).unwrap().tsect_pnt();
        assert_eq!(p3.uv_pos(SrfIndex::First), Point2::new(4.0, 4.25));
        // skipped ones untouched
        let p1 = cx.fillets.fillet_vertexuse(vus[1]).unwrap().tsect_pnt();
        assert_eq!(p1.uv_pos(SrfIndex::First).x, 2.0 + 1.0e-13);
    }

    #[test]
    fn same_orientation_inserts_in_front() {
        let k = Kernel::default();
        let rows = [
            [
                (FilletVertexType::Unknown, OrientType::Opposite, 1.0),
                (FilletVertexType::Unknown, OrientType::Same, 2.0),
            ],
            [
                (FilletVertexType::Unknown, OrientType::Same, 3.0),
                (FilletVertexType::Unknown, OrientType::Unknown, 4.0),
            ],
        ];
        let (mut tb, eus) = target(Some(line_curve([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], 3)));
        let (mut fb, _g, vus) = fillets(&k, rows);
        let mut ops = solver(&k, eus);
        let mut cx = Cx {
            k: &k,
            target: &mut tb,
            fillets: &mut fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let mut st = c1_setup(&mut ops, &mut cx).unwrap();
        let pass = c1_collect_points(&mut ops, &mut cx, &mut st, 1)
            .unwrap()
            .unwrap();
        let v = |i: usize| TsRef::Vertexuse(vus[i]);
        assert_eq!(pass.all, vec![v(2), v(1), v(0), v(3)]);
    }

    #[test]
    fn rail_with_wrong_edgeuse_count_is_sm_err() {
        let k = Kernel::default();
        let (mut tb, eus) = target(Some(line_curve([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], 3)));
        let (mut fb, g, _) = fillets(&k, ROWS);
        let rail = fb.geom(g).unwrap().rail(1).unwrap();
        fb.brep_mut().edge_mut(rail).unwrap().edgeuses.pop();
        let mut ops = solver(&k, eus);
        let mut cx = Cx {
            k: &k,
            target: &mut tb,
            fillets: &mut fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let mut st = c1_setup(&mut ops, &mut cx).unwrap();
        let e = c1_collect_points(&mut ops, &mut cx, &mut st, 0).unwrap_err();
        assert_eq!(
            e,
            fail(SolverFailure::RailEdgeUseCount {
                fillet_geom: g,
                side: 1,
                count: 1
            })
        );
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR));
    }

    /// A caller-built fillet geometry reaches the rail checks through the public
    /// `calc_fillet_geom`: a rail with one edge use, or no rail, is the caller's input
    /// (`ErrorKind::InvalidInput`), not a kernel defect.
    #[test]
    fn caller_rail_faults_through_calc_fillet_geom_are_invalid_input() {
        let k = Kernel::default();

        let (mut tb, eus) = target(Some(line_curve([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], 3)));
        let (mut fb, g, _) = fillets(&k, ROWS);
        let rail = fb.geom(g).unwrap().rail(1).unwrap();
        fb.brep_mut().edge_mut(rail).unwrap().edgeuses.pop();
        let mut ops = solver(&k, eus);
        let e = FilletSolver::calc_fillet_geom(&mut ops, &k, &mut tb, &mut fb, &[]).unwrap_err();
        assert_eq!(
            e,
            fail(SolverFailure::RailEdgeUseCount {
                fillet_geom: g,
                side: 1,
                count: 1
            })
        );
        assert_eq!(e.kind(), crate::error::ErrorKind::InvalidInput);
        assert!(!e.is_defect(), "{e:?}");
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR));

        let (mut tb, eus) = target(Some(line_curve([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], 3)));
        let (mut fb, g, _) = fillets(&k, ROWS);
        fb.geom_mut(g).unwrap().set_rail(1, None);
        let mut ops = solver(&k, eus);
        let e = FilletSolver::calc_fillet_geom(&mut ops, &k, &mut tb, &mut fb, &[]).unwrap_err();
        assert_eq!(
            e,
            fail(SolverFailure::FilletGeomWithoutRail {
                fillet_geom: g,
                side: 1
            })
        );
        assert_eq!(e.kind(), crate::error::ErrorKind::InvalidInput);
        assert!(!e.is_defect(), "{e:?}");
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR_NULL_POINTER));
    }

    #[test]
    fn g1_knot_point_error_leaves_the_split_knot() {
        let k = Kernel::default();
        let (mut tb, eus) = target(Some(line_curve([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], 3)));
        let (mut fb, g, _) = fillets(&k, ROWS);
        fb.geom_mut(g).unwrap().need_split = true;
        let mut ops = solver(&k, eus);
        let mut cx = Cx {
            k: &k,
            target: &mut tb,
            fillets: &mut fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let mut st = c1_setup(&mut ops, &mut cx).unwrap();
        assert!(st.split_original_fillet);
        // split without G1 knots: sIvl.Evaluate(0.5) is pushed, then the knot loop's
        // EvaluateBinormal fails (the edge use is in no loop: SM_ERR_INVALID_INPUT) and
        // returns before RemoveLast
        let e = c1_collect_points(&mut ops, &mut cx, &mut st, 0).unwrap_err();
        assert_eq!(e.operation(), "topology::edgeuse::p3");
        assert_eq!(
            e.upstream_status(),
            Some(crate::error::SM_ERR_INVALID_INPUT)
        );
        assert_eq!(e.entity(), None);
        assert_eq!(ops.0.g1_knots, vec![0.5]);
        assert_eq!(st.split_tsect_pnt, None);
    }

    /// A closed degree-1 B-spline triangle over [0,1] in the UV plane.
    fn closed_uv_curve() -> Curve {
        use crate::nurbs::math::CPoint;
        let pw = [
            CPoint::new(0.0, 0.0, 0.0, 1.0),
            CPoint::new(1.0, 0.0, 0.0, 1.0),
            CPoint::new(1.0, 1.0, 0.0, 1.0),
            CPoint::new(0.0, 0.0, 0.0, 1.0),
        ];
        let u = [0.0, 0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0, 1.0];
        Curve::from(BSplineCurve::from_data(2, 3, 5, 1, &pw, &u).unwrap())
    }

    #[test]
    fn closed_trim_curves() {
        let k = Kernel::default();
        let (mut tb, eus) = target(Some(line_curve([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], 3)));
        for eu in eus {
            tb.edgeuse_mut(eu).unwrap().uv_trim_curve = Some(closed_uv_curve());
        }
        let (mut fb, _g, vus) = fillets(&k, ROWS);
        let mut ops = solver(&k, eus);
        let mut cx = Cx {
            k: &k,
            target: &mut tb,
            fillets: &mut fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let mut st = c1_setup(&mut ops, &mut cx).unwrap();
        // pass 0 closed: continue (nothing collected, nothing cleaned)
        assert!(c1_collect_points(&mut ops, &mut cx, &mut st, 0)
            .unwrap()
            .is_none());
        assert!(st.do_sorting);
        let p0 = cx.fillets.fillet_vertexuse(vus[0]).unwrap().tsect_pnt();
        assert_eq!(p0.uv_pos(SrfIndex::First).x, 1.0 + 1.0e-13);
        // pass 1 closed: no sorting, collection goes on
        let pass = c1_collect_points(&mut ops, &mut cx, &mut st, 1)
            .unwrap()
            .unwrap();
        assert!(!st.do_sorting);
        assert_eq!(pass.all.len(), 2);
    }

    #[test]
    fn missing_trim_curve_creation_status_is_returned() {
        let k = Kernel::default();
        let (mut tb, eus) = target(Some(line_curve([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], 3)));
        for eu in eus {
            tb.edgeuse_mut(eu).unwrap().uv_trim_curve = None;
        }
        let (mut fb, _g, _) = fillets(&k, ROWS);
        let mut ops = solver(&k, eus);
        let mut cx = Cx {
            k: &k,
            target: &mut tb,
            fillets: &mut fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let mut st = c1_setup(&mut ops, &mut cx).unwrap();
        // GetOrCreateUVTrimCurve builds the missing curve; CreateUVTrimCurve's failing
        // status (here NER) is SER'd
        let e = c1_collect_points(&mut ops, &mut cx, &mut st, 0).unwrap_err();
        assert_eq!(e.operation(), "topology::edgeuse::p3");
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR_NULL_POINTER));
        assert_eq!(e.entity(), None);
    }
}

#[cfg(test)]
pub mod tests_c2 {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::blend::fillet_custom_solver::{ConstantRadiusAssistedFs, SurfaceId};
    use crate::geom::vector2d::Vec2;
    use crate::intersect::surface_intersector::p1::SrfIndex;
    use crate::math::BIG_DOUBLE;

    /// The plane z = 0 over `[0,1]^2` (u along x, v along y).
    fn plane() -> Surface {
        Surface::from(crate::surface::plane::Plane::new(
            Point3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec2::new(1.0, 1.0),
            &Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0),
        ))
    }

    fn solver(k: &Kernel, tol: f64) -> ConstantRadiusAssistedFs {
        let off =
            |d: f64, id: u32| OffsetSurface::new(k, d, plane(), SurfaceId::Free(id), 0).unwrap();
        ConstantRadiusAssistedFs::from_parts(
            tol,
            1e-3,
            1e-6,
            [0.25, 0.25],
            [Some(off(0.25, 0)), Some(off(0.25, 1))],
            [1.0, 1.0],
            [None, None],
        )
    }

    /// Setup state over the edge interval `[0,1]` with local points at `uvs` (UV of
    /// both surfaces) in that order.
    fn state(uvs: &[(f64, f64)]) -> (CalcState, Vec<TsRef>) {
        let line = Curve::from(
            BSplineCurve::create_line_segment(
                3,
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
            )
            .unwrap(),
        );
        let mut st = CalcState::new(
            line,
            Extent1d::from_min_max(0.0, 1.0),
            [Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)],
            [Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)],
            [plane(), plane()],
            FilletGeomId(0),
            false,
        );
        let refs = uvs
            .iter()
            .map(|&(u, v)| {
                let mut p = TsectPnt::new();
                *p.uv_pos_mut(SrfIndex::First) = Point2::new(u, v);
                *p.uv_pos_mut(SrfIndex::Second) = Point2::new(u, v);
                p.curve_parameter = 0.5;
                st.store.alloc(p)
            })
            .collect();
        (st, refs)
    }

    /// The UV trim curve of the edge: u from 0 to 1 at v = 0.5 (z = 0).
    fn uv_line() -> Curve {
        Curve::from(
            BSplineCurve::create_line_segment(
                3,
                Point3::new(0.0, 0.5, 0.0),
                Point3::new(1.0, 0.5, 0.0),
            )
            .unwrap(),
        )
    }

    #[test]
    fn insert_index_dedups_and_orders() {
        let p = [0.1, 0.5, 0.9];
        assert_eq!(c2_insert_index(&[], 0.3, 1.0), Some(0));
        assert_eq!(c2_insert_index(&p, 0.0, 1.0), Some(0));
        assert_eq!(c2_insert_index(&p, 0.3, 1.0), Some(1));
        assert_eq!(c2_insert_index(&p, 0.95, 1.0), Some(3));
        assert_eq!(c2_insert_index(&p, 0.5 + 0.5e-6, 1.0), None);
        // the threshold scales with dScale
        assert_eq!(c2_insert_index(&p, 0.5 + 2.0e-6, 1.0), Some(2));
        assert_eq!(c2_insert_index(&p, 0.5 + 2.0e-6, 3.0), None);
        // the scan stops at the first greater entry: no dedup against later ones
        assert_eq!(c2_insert_index(&[0.2, 0.2], 0.1, 1.0), Some(0));
    }

    #[test]
    fn sort_orders_dedups_marks_and_extends_past_the_end() {
        let k = Kernel::default();
        let mut fs = solver(&k, 1e-6);
        let mut target = Brep::new();
        let mut fillets = FilletBrep::new();
        let mut cx = Cx {
            k: &k,
            target: &mut target,
            fillets: &mut fillets,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let (mut st, refs) = state(&[
            (0.7, 0.4),
            (-BIG_DOUBLE, 0.5), // skipped
            (0.2, 0.6),
            (0.2 + 1.0e-8, 0.5), // duplicate of the previous drop
            (1.25, 0.5),         // beyond the edge end: tangent-line drop
        ]);
        let pass = SurfPass {
            uv_curve: uv_line(),
            all: refs.clone(),
        };
        c2_sort_points(&mut fs, &mut cx, &mut st, 1, &pass).unwrap();
        assert_eq!(st.tsect_pnts, vec![refs[2], refs[0], refs[4]]);
        for (i, r) in refs.iter().enumerate() {
            let cp = st.store.get(cx.fillets, *r).unwrap().curve_parameter;
            let marked = matches!(i, 0 | 2 | 4);
            assert_eq!(cp, if marked { -BIG_DOUBLE } else { 0.5 }, "point {i}");
        }
        assert!(c2_sort_points(&mut fs, &mut cx, &mut st, 2, &pass).is_err());
    }

    #[test]
    fn clean_ends_drops_close_end_points() {
        let k = Kernel::default();
        let mut fs = solver(&k, 1e-3);
        let mut target = Brep::new();
        let mut fillets = FilletBrep::new();
        let mut cx = Cx {
            k: &k,
            target: &mut target,
            fillets: &mut fillets,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };

        // no points
        let (mut st, _) = state(&[]);
        let e = c2_clean_ends(&mut fs, &mut cx, &mut st).unwrap_err();
        assert_eq!(e, fail(SolverFailure::NoTracePoints));
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR));

        // two points are never pruned, however close
        let (mut st, refs) = state(&[(0.5, 0.5), (0.5, 0.5)]);
        st.tsect_pnts = refs.clone();
        c2_clean_ends(&mut fs, &mut cx, &mut st).unwrap();
        assert_eq!(st.tsect_pnts, refs);

        // close at both ends: the penultimate goes (the last stays), then the second
        let (mut st, refs) = state(&[
            (0.1, 0.5),
            (0.1, 0.5001),
            (0.5, 0.5),
            (0.9, 0.5001),
            (0.9, 0.5),
        ]);
        st.tsect_pnts = refs.clone();
        c2_clean_ends(&mut fs, &mut cx, &mut st).unwrap();
        assert_eq!(st.tsect_pnts, vec![refs[0], refs[2], refs[4]]);

        // three points, last two close: only the end test runs before n drops to 2
        let (mut st, refs) = state(&[(0.1, 0.5), (0.1, 0.5001), (0.1, 0.5002)]);
        st.tsect_pnts = refs.clone();
        c2_clean_ends(&mut fs, &mut cx, &mut st).unwrap();
        assert_eq!(st.tsect_pnts, vec![refs[0], refs[2]]);

        // far apart: unchanged
        let (mut st, refs) = state(&[(0.1, 0.5), (0.5, 0.5), (0.9, 0.5)]);
        st.tsect_pnts = refs.clone();
        c2_clean_ends(&mut fs, &mut cx, &mut st).unwrap();
        assert_eq!(st.tsect_pnts, refs);
    }
}

#[cfg(test)]
pub mod tests_c3 {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::blend::fillet_custom_solver::{ConstantRadiusAssistedFs, SurfaceId};
    use crate::curve::ellipse::{Ellipse, EllipseOptions};
    use crate::curve::line::Line;
    use crate::intersect::surface_intersector::p1::IntersectionPointType;
    use crate::nurbs::b_spline_surface::BSplineSurface;
    use crate::surface::offset_surface;

    fn bilinear(p: [[f64; 3]; 4]) -> Surface {
        let [a, b, c, d] = p.map(Vec3::from);
        Surface::from(BSplineSurface::create_bilinear_surface(a, b, c, d).unwrap())
    }

    /// The plane z = 0 and the plane x = 0 over the unit square.
    fn planes() -> (Surface, Surface) {
        (
            bilinear([
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 1.0, 0.0],
            ]),
            bilinear([
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, 1.0, 1.0],
            ]),
        )
    }

    /// The planes of [`planes`] as `SmPlane`s (`sm_TestAnalyticSurface` accepts a
    /// plane without the planarity test).
    fn analytic_planes() -> (Surface, Surface) {
        use crate::geom::vector2d::Vec2;
        use crate::surface::plane::Plane;
        let domain = planes().0.natural_uv_domain_if_built();
        let plane = |x: [f64; 3], y: [f64; 3]| {
            Surface::from(Plane::new(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::from(x),
                Vec3::from(y),
                Vec2::new(1.0, 1.0),
                &domain,
            ))
        };
        (
            plane([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            plane([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        )
    }

    fn offset(k: &Kernel, d: f64, base: &Surface) -> Surface {
        Surface::from(offset_surface::OffsetSurface::new(k, d, base.clone(), false, 0).unwrap())
    }

    fn solver(k: &Kernel, a: &Surface, b: &Surface) -> ConstantRadiusAssistedFs {
        ConstantRadiusAssistedFs::from_parts(
            0.001,
            0.5,
            0.03,
            [0.25, 0.25],
            [
                Some(OffsetSurface::new(k, 0.25, a.clone(), SurfaceId::Free(0), 0).unwrap()),
                Some(OffsetSurface::new(k, -0.25, b.clone(), SurfaceId::Free(1), 0).unwrap()),
            ],
            [1.0, -1.0],
            [None, None],
        )
    }

    fn state(curve: Curve, bases: [Surface; 2]) -> CalcState {
        CalcState::new(
            curve,
            Extent1d::from_min_max(0.0, 1.0),
            [Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)],
            [Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 2.0, 0.0)],
            bases,
            FilletGeomId(0),
            false,
        )
    }

    fn line() -> Curve {
        Curve::from(Line::from_points(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            3,
        ))
    }

    fn arc(k: &Kernel) -> Curve {
        Curve::from(
            Ellipse::new_circle(
                k,
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Extent1d::from_min_max(0.0, 90.0),
                2.0,
                &EllipseOptions::default(),
            )
            .unwrap(),
        )
    }

    fn with_cx<R>(k: &Kernel, f: impl FnOnce(&mut Cx<'_>) -> R) -> R {
        let mut target = Brep::new();
        let mut fillets = FilletBrep::new();
        let mut cx = Cx {
            k,
            target: &mut target,
            fillets: &mut fillets,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        f(&mut cx)
    }

    #[test]
    fn analytic_planes_reach_the_cylinder_attempt() {
        let k = Kernel::default();
        let (a, b) = planes();
        let mut fs = solver(&k, &a, &b);
        let (pa, pb) = analytic_planes();
        let mut st = state(line(), [pa, pb]);
        // CalcCylinderFilletGeom and CalcTorusFilletGeom (blend.fillet_solver_p2) run
        // and fail on this bare solver (no fillet geometry): no analytic fillet
        let r = with_cx(&k, |cx| c3_try_analytic(&mut fs, cx, &mut st));
        assert!(matches!(r, Ok(false)), "{r:?}");
    }

    #[test]
    fn analytic_needs_can_make_analytic() {
        let k = Kernel::default();
        let (a, b) = planes();
        // the base solver: OffsetRadiiCanChange TRUE, so CanMakeAnalytic FALSE
        let mut fs = solver(&k, &a, &b).solver;
        let mut st = state(line(), [a, b]);
        let r = with_cx(&k, |cx| c3_try_analytic(&mut fs, cx, &mut st));
        assert!(matches!(r, Ok(false)));
    }

    #[test]
    fn bspline_base_unwraps_one_offset_level() {
        let k = Kernel::default();
        let (a, _) = planes();
        assert!(std::ptr::eq(
            c3_bspline_base(&a, 0).unwrap(),
            std::ptr::from_ref(&a)
        ));

        let once = offset(&k, 0.5, &a);
        let inner = c3_bspline_base(&once, 0).unwrap();
        assert!(matches!(inner.kind(), SurfaceKind::BSpline(_)));

        let twice = offset(&k, 0.5, &once);
        let e = c3_bspline_base(&twice, 1).unwrap_err();
        assert_eq!(
            e,
            fail(SolverFailure::BaseSurfaceNotBSpline {
                side: 1,
                kind: once.type_string(),
            })
        );
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR_NULL_POINTER));
    }

    #[test]
    fn analytic_through_an_offset_base() {
        let k = Kernel::default();
        let (a, b) = planes();
        let mut fs = solver(&k, &a, &b);
        let (pa, pb) = analytic_planes();
        let mut st = state(line(), [offset(&k, 0.5, &pa), pb]);
        let r = with_cx(&k, |cx| c3_try_analytic(&mut fs, cx, &mut st));
        assert!(matches!(r, Ok(false)), "{r:?}");

        let (pa, pb) = analytic_planes();
        let mut st = state(line(), [pa, offset(&k, 0.5, &offset(&k, 0.5, &pb))]);
        let r = with_cx(&k, |cx| c3_try_analytic(&mut fs, cx, &mut st));
        assert_eq!(
            r.unwrap_err().upstream_status(),
            Some(crate::error::SM_ERR_NULL_POINTER)
        );
    }

    #[test]
    fn trace_setup_extends_the_natural_domains() {
        let k = Kernel::default();
        let (a, b) = planes();
        let mut fs = solver(&k, &a, &b);
        let mut st = state(line(), [a.clone(), b.clone()]);
        let surfaces = with_cx(&k, |cx| c3_trace_setup(&mut fs, cx, &mut st)).unwrap();

        let mut d1 = a.natural_uv_domain_if_built();
        let mut d2 = b.natural_uv_domain_if_built();
        fs.solver.setup_offset_extension(&k, &a, &mut d1).unwrap();
        fs.solver.setup_offset_extension(&k, &b, &mut d2).unwrap();
        assert_eq!(st.trace.domains[0].min, d1.min);
        assert_eq!(st.trace.domains[0].max, d1.max);
        assert_eq!(st.trace.domains[1].min, d2.min);
        assert_eq!(st.trace.domains[1].max, d2.max);
        // the unit square grown by half its size at both ends
        assert_eq!(d1.min, Point2::new(-0.5, -0.5));
        assert_eq!(d1.max, Point2::new(1.5, 1.5));

        for (s, d) in surfaces.iter().zip([0.25, -0.25]) {
            let SurfaceKind::OffsetSurface(o) = s.kind() else {
                panic!("not an offset surface");
            };
            assert_eq!(o.offset_distance(), d);
        }
    }

    /// Upstream's intersector evaluates the solver's own offset surfaces: the trace
    /// copies follow every offset change the solver makes through the adapter.
    #[test]
    fn trace_copies_follow_the_solver_offsets() {
        use crate::blend::fillet_intersector::FilletSolverOps as _;

        let k = Kernel::default();
        let (a, b) = planes();
        let mut fs = solver(&k, &a, &b);
        let mut st = state(line(), [a, b]);
        let dist = |s: &Surface| match s.kind() {
            SurfaceKind::OffsetSurface(o) => o.offset_distance(),
            _ => panic!("not an offset surface"),
        };
        with_cx(&k, |cx| {
            let surfaces = c3_trace_setup(&mut fs, cx, &mut st).unwrap();
            let mut solver = IntersectorSolver {
                ops: &mut fs,
                trace: [&surfaces[0], &surfaces[1]],
                brep: None,
            };
            solver.set_surfaces_to_zero_offset().unwrap();
            assert_eq!(dist(&surfaces[0]), 0.0);
            assert_eq!(dist(&surfaces[1]), 0.0);
            solver.reload_surface_offsets().unwrap();
            assert_eq!(dist(&surfaces[0]), 0.25);
            assert_eq!(dist(&surfaces[1]), -0.25);
        });
    }

    fn extension_distance(k: &Kernel, curve: Curve, before: bool, after: bool) -> f64 {
        let (a, b) = planes();
        let mut fs = solver(k, &a, &b);
        fs.solver.extend_before = before;
        fs.solver.extend_after = after;
        let mut st = state(curve, [a, b]);
        with_cx(k, |cx| {
            let surfaces = c3_trace_setup(&mut fs, cx, &mut st).unwrap();
            let fi = c3_make_intersector(&mut fs, cx.k, &st, &surfaces).unwrap();
            fi.base.base.extension_distance
        })
    }

    #[test]
    fn extension_distance_only_for_an_extended_arc() {
        let k = Kernel::default();
        let default = extension_distance(&k, line(), false, false);
        assert_eq!(extension_distance(&k, line(), true, true), default);
        assert_eq!(extension_distance(&k, arc(&k), false, false), default);
        assert_eq!(extension_distance(&k, arc(&k), true, false), 1.25);
        assert_eq!(extension_distance(&k, arc(&k), false, true), 1.25);
    }

    fn traced(last: IntersectionPointType, before: bool, after: bool) -> (CalcState, Vec<TsRef>) {
        let k = Kernel::default();
        let (a, b) = planes();
        let mut fs = solver(&k, &a, &b);
        fs.solver.extend_before = before;
        fs.solver.extend_after = after;
        let mut st = state(line(), [a, b]);
        let mut p = TsectPnt::new();
        p.point_type = IntersectionPointType::Crossing;
        let r0 = st.store.alloc(p.clone());
        let r1 = st.store.alloc(p.clone());
        p.point_type = last;
        let r2 = st.store.alloc(p);
        st.tsect_pnts = vec![r0, r1, r2];
        with_cx(&k, |cx| c3_trace_start(&mut fs, cx, &mut st)).unwrap();
        (st, vec![r0, r1, r2])
    }

    #[test]
    fn trace_start_keeps_the_order_without_a_tangent_end() {
        let (st, refs) = traced(IntersectionPointType::Crossing, true, false);
        assert_eq!(st.tsect_pnts, refs);
        assert!(!st.trace.reverse_tracing);
        assert_eq!(st.trace.dir, st.pv_start[1]);
        assert_eq!(st.trace.approx_tol_3d, 0.001);
        assert_eq!(st.trace.angle_tol, 0.5);
        assert!(st.trace.extend_before);
        assert!(!st.trace.extend_after);
    }

    #[test]
    fn trace_start_reverses_at_a_tangent_end() {
        let (st, mut refs) = traced(IntersectionPointType::TangentPoint, false, true);
        refs.reverse();
        assert_eq!(st.tsect_pnts, refs);
        assert!(st.trace.reverse_tracing);
        assert_eq!(st.trace.dir, Vec3::new(0.0, -2.0, 0.0));
        // the locals copy the solver's flags (C4 swaps them per pass)
        assert!(!st.trace.extend_before);
        assert!(st.trace.extend_after);
    }

    /// WR-603: two points, the first a tangent point, at uv `(0.2, 0.3)` and
    /// `(0.6, 0.7)` of the first surface; the trace start direction, and the chord
    /// between the points on the first offset surface.
    fn traced_from_tangent_first() -> (Vec3, Vec3) {
        use crate::intersect::surface_intersector::p1::SrfIndex;

        let k = Kernel::default();
        let (a, b) = planes();
        let mut fs = solver(&k, &a, &b);
        let mut st = state(line(), [a, b]);
        let (uv0, uv1) = (Point2::new(0.2, 0.3), Point2::new(0.6, 0.7));
        let mut p = TsectPnt::new();
        p.point_type = IntersectionPointType::TangentPoint;
        *p.uv_pos_mut(SrfIndex::First) = uv0;
        let r0 = st.store.alloc(p.clone());
        p.point_type = IntersectionPointType::Crossing;
        *p.uv_pos_mut(SrfIndex::First) = uv1;
        let r1 = st.store.alloc(p);
        st.tsect_pnts = vec![r0, r1];
        with_cx(&k, |cx| c3_trace_start(&mut fs, cx, &mut st)).unwrap();
        assert_eq!(st.tsect_pnts, vec![r0, r1]);
        assert!(!st.trace.reverse_tracing);
        let from = offset_evaluate_point(&k, &mut fs, 0, uv0).unwrap();
        let to = offset_evaluate_point(&k, &mut fs, 0, uv1).unwrap();
        (st.trace.dir, to - from)
    }

    #[test]
    fn trace_from_a_tangent_first_point_starts_toward_the_next() {
        let (dir, chord) = traced_from_tangent_first();
        assert_eq!(dir, chord);
        assert!(chord.length() > 0.1, "{chord:?}");
        // not the filleted edge's start tangent, which upstream starts along
        assert_ne!(dir, state(line(), planes().into()).pv_start[1]);
    }

    #[test]
    fn trace_start_with_no_points() {
        let k = Kernel::default();
        let (a, b) = planes();
        let mut fs = solver(&k, &a, &b);
        let mut st = state(line(), [a, b]);
        with_cx(&k, |cx| c3_trace_start(&mut fs, cx, &mut st)).unwrap();
        assert!(st.tsect_pnts.is_empty());
        assert!(!st.trace.reverse_tracing);
        assert_eq!(st.trace.dir, st.pv_start[1]);
    }
}

#[cfg(test)]
pub mod tests_c4 {
use crate::methods::*;

    use super::*;
    use crate::curve::line::Line;
    use crate::nurbs::b_spline_surface::BSplineSurface;

    fn bilinear(p: [[f64; 3]; 4]) -> Surface {
        let [a, b, c, d] = p.map(Vec3::from);
        Surface::from(BSplineSurface::create_bilinear_surface(a, b, c, d).unwrap())
    }

    fn surfaces() -> [Surface; 2] {
        [
            bilinear([
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 1.0, 0.0],
            ]),
            bilinear([
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                [1.0, 0.0, 1.0],
            ]),
        ]
    }

    fn state(params: &[f64]) -> CalcState {
        let line = Line::from_points(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 3);
        let pv = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)];
        let mut st = CalcState::new(
            Curve::from(line),
            Extent1d::from_min_max(0.0, 1.0),
            pv,
            pv,
            surfaces(),
            FilletGeomId(0),
            false,
        );
        for &t in params {
            let mut p = TsectPnt::new();
            p.curve_parameter = t;
            let r = st.store.alloc(p);
            st.tsect_pnts.push(r);
        }
        st
    }

    #[test]
    fn missed_point_skips_the_first_and_finds_the_first_negative() {
        let fillets = FilletBrep::new();
        let st = state(&[-1.0, 0.5, -BIG, 2.0, -3.0]);
        assert_eq!(
            c4_first_missed_point(&st.store, &fillets, &st.tsect_pnts).unwrap(),
            Some(2)
        );
        let st = state(&[-1.0, 0.0, 2.0]);
        assert_eq!(
            c4_first_missed_point(&st.store, &fillets, &st.tsect_pnts).unwrap(),
            None
        );
        let st = state(&[]);
        assert_eq!(
            c4_first_missed_point(&st.store, &fillets, &st.tsect_pnts).unwrap(),
            None
        );
        // a dangling handle is reported, not skipped
        assert!(
            c4_first_missed_point(&st.store, &fillets, &[TsRef::Local(0), TsRef::Local(9)])
                .is_err()
        );
    }

    const BIG: f64 = crate::math::BIG_DOUBLE;

    #[test]
    fn next_t_keeps_the_upstream_operation_order() {
        let (t, skip) = (0.3, -0.07);
        for ii in 0..20_u32 {
            let expected = t + skip * (1.0 + 0.1 * f64::from(ii));
            assert_eq!(c4_next_t(t, skip, ii).to_bits(), expected.to_bits());
        }
        assert_eq!(c4_next_t(1.0, 0.5, 0), 1.5);
    }

    #[test]
    fn trace_swaps_reversed_flags_then_defers_in_cusp_recovery() {
        use crate::blend::fillet_geom::p1::FilletGeom;

        let k = Kernel::default();
        let mut solver = FilletSolver::new(1.0e-5, 0.01, 0.01);
        solver.extend_before = true;
        solver.extend_after = false;
        let mut target = Brep::new();
        let mut fillets = FilletBrep::new();
        let g = fillets.add_geom(FilletGeom::new(&k, None, FilletGeomType::Default).unwrap());
        solver.fillet_geoms.push(g);
        let mut cx = Cx {
            k: &k,
            target: &mut target,
            fillets: &mut fillets,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let mut st = state(&[0.0, -1.0, 1.0]);
        st.trace.reverse_tracing = true;
        st.trace.extend_before = true;
        st.trace.extend_after = false;
        let s = surfaces();
        let d = Extent2d::from_bounds(-1.0, -1.0, 2.0, 2.0);
        let mut fi: TraceIntersector<'_> =
            FilletIntersector::new(&k, &s[0], &d, &s[1], &d, None).unwrap();

        // DoPointIntersection fails on these unprepared points (a tracing failure, not
        // a return), point 1 stays missed, and the cusp recovery finds no centre line
        // on the last geometry: RecordFilletError's status is ignored, then
        // SM_ERR_NULL_POINTER.
        let e = c4_trace(&mut solver, &mut cx, &mut st, &mut fi).unwrap_err();
        assert_eq!(e, fail(SolverFailure::NoCenterLineTraced));
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR_NULL_POINTER));
        // bExtendBefore = m_bExtendAfter, then TRUE for the missed point;
        // bExtendAfter = m_bExtendBefore
        assert!(st.trace.extend_before);
        assert!(st.trace.extend_after);
        assert_eq!(
            solver.status,
            super::super::p1::FilStatus::SurfTracingFailure
        );
        // RemoveAt(0, 1)
        assert_eq!(st.tsect_pnts.len(), 2);
        assert!(fi.self_intersect());
    }

    /// tangency-labs/solidcraft#16686, two passes through `c4_trace`: the first pass's
    /// flush left its geometry unmade and point 1 is missed, so the next pass would start
    /// from the cusp recovery, which reads that geometry's (stale or missing) centre line.
    /// The trace fails with the first pass's error before the recovery runs.
    #[test]
    fn an_unmade_geometry_is_refused_before_the_cusp_recovery() {
        use crate::blend::fillet_geom::p1::FilletGeom;
        use crate::blend::fillet_intersector::FlushOutcome;

        let k = Kernel::default();
        let mut solver = FilletSolver::new(1.0e-5, 0.01, 0.01);
        solver.extend_before = true;
        solver.extend_after = false;
        let mut target = Brep::new();
        let mut fillets = FilletBrep::new();
        let g = fillets.add_geom(FilletGeom::new(&k, None, FilletGeomType::Default).unwrap());
        solver.fillet_geoms.push(g);
        let mut cx = Cx {
            k: &k,
            target: &mut target,
            fillets: &mut fillets,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let mut st = state(&[0.0, -1.0, 1.0]);
        st.trace.reverse_tracing = true;
        st.trace.extend_before = true;
        st.trace.extend_after = false;
        let s = surfaces();
        let d = Extent2d::from_bounds(-1.0, -1.0, 2.0, 2.0);
        let mut fi: TraceIntersector<'_> =
            FilletIntersector::new(&k, &s[0], &d, &s[1], &d, None).unwrap();
        // as the first pass's flush would leave it
        fi.set_flush_outcome(FlushOutcome {
            unmade: true,
            made: false,
        });
        let e = c4_trace(&mut solver, &mut cx, &mut st, &mut fi).unwrap_err();
        // the pass's own error, not the recovery's missing centre line
        assert_ne!(e, fail(SolverFailure::NoCenterLineTraced));
        assert!(!e.is_unported_or_cancelled(), "{e:?}");
        // the missed point was dropped (RemoveAt(0, 1)), the recovery never ran
        assert_eq!(st.tsect_pnts.len(), 2);
        assert!(!fi.self_intersect());
    }

    /// The pass sequences of `UnmadeGeometry` (the coverage of the multi-pass cases: no
    /// `c4_trace` fixture here makes a pass that returns Ok without flushing, or a flush
    /// that succeeds). tangency-labs/solidcraft#16686: a failed flush is spent only when a later flush
    /// makes the geometry (each pass flushes into the same one), and is refused before a
    /// cusp recovery would read its stale centre line, or at the end.
    #[test]
    fn an_unmade_geometry_fails_unless_a_later_flush_makes_it() {
        let skin = || SolidError::blend_failed(OP, "skin");
        let skin2 = || SolidError::blend_failed(OP, "skin again");
        let traced = || SolidError::blend_failed(OP, "traced");
        // a failed flush, then a final pass whose flush makes the geometry: success
        let mut u = UnmadeGeometry::default();
        u.after_pass(true, false, Err(skin()));
        u.after_pass(false, true, Ok(()));
        assert!(u.finish().is_ok());
        // a failed flush, then an Ok pass that never flushed (its trace failed): kept
        let mut u = UnmadeGeometry::default();
        u.after_pass(true, false, Err(skin()));
        u.after_pass(false, false, Ok(()));
        assert_eq!(u.finish().unwrap_err(), skin());
        let mut u = UnmadeGeometry::default();
        u.after_pass(true, false, Err(skin()));
        u.after_pass(false, false, Ok(()));
        assert_eq!(u.before_cusp_recovery().unwrap_err(), skin());
        // a failed flush, then a pass that flushes and fails later (joining): spent
        let mut u = UnmadeGeometry::default();
        u.after_pass(true, false, Err(skin()));
        u.after_pass(false, true, Err(traced()));
        assert!(u.finish().is_ok());
        // a failed flush followed by a cusp recovery: refused before it
        let mut u = UnmadeGeometry::default();
        u.after_pass(true, false, Err(skin()));
        assert_eq!(u.before_cusp_recovery().unwrap_err(), skin());
        // fail, then a made geometry, then a cusp recovery: the recovery may run
        let mut u = UnmadeGeometry::default();
        u.after_pass(true, false, Err(skin()));
        u.after_pass(false, true, Ok(()));
        assert!(u.before_cusp_recovery().is_ok());
        assert!(u.finish().is_ok());
        // two failed flushes in a row: the latest, whose geometry is left
        let mut u = UnmadeGeometry::default();
        u.after_pass(true, false, Err(skin()));
        u.after_pass(true, false, Err(skin2()));
        assert_eq!(u.finish().unwrap_err(), skin2());
        // a flush made, then another failed in the same pass: the failure came last
        let mut u = UnmadeGeometry::default();
        u.after_pass(true, true, Err(skin()));
        assert_eq!(u.finish().unwrap_err(), skin());
        // the last pass's flush fails after a good pass: refused
        let mut u = UnmadeGeometry::default();
        u.after_pass(false, true, Ok(()));
        u.after_pass(true, false, Err(skin()));
        assert_eq!(u.finish().unwrap_err(), skin());
        // a later tracing failure (no flush) does not spend it
        let mut u = UnmadeGeometry::default();
        u.after_pass(true, false, Err(skin()));
        u.after_pass(false, false, Err(traced()));
        assert_eq!(u.finish().unwrap_err(), skin());
        // tracing failures alone: success, as upstream
        let mut u = UnmadeGeometry::default();
        u.after_pass(false, false, Err(traced()));
        assert!(u.before_cusp_recovery().is_ok());
        assert!(u.finish().is_ok());
    }

    /// tangency-labs/solidcraft#16686, through `c4_trace`: with every point processed, a
    /// failed `DoPointIntersection` that left no unmade geometry is success, as upstream,
    /// and a failure status left by an earlier solve does not fail the trace; the pass's
    /// flush flags do (`tests/issue_16686_fillet_surface_not_skinned.rs` runs a real
    /// skinning failure).
    #[test]
    fn a_trace_fails_only_for_its_own_unmade_geometry() {
        use super::super::p1::FilStatus;
        use crate::blend::fillet_geom::p1::FilletGeom;

        // `flags`: the intersector's flush flags as the pass's flush would leave them
        let run = |status: FilStatus, flags: (bool, bool)| {
            let k = Kernel::default();
            let mut solver = FilletSolver::new(1.0e-5, 0.01, 0.01);
            solver.status = status;
            let mut target = Brep::new();
            let mut fillets = FilletBrep::new();
            let g = fillets.add_geom(FilletGeom::new(&k, None, FilletGeomType::Default).unwrap());
            solver.fillet_geoms.push(g);
            let mut cx = Cx {
                k: &k,
                target: &mut target,
                fillets: &mut fillets,
                solvers: GeometrySolvers::Indexed(&[]),
                error_info: None,
            };
            // no point missed: the loop ends after its first pass
            let mut st = state(&[0.0, 0.5, 1.0]);
            let s = surfaces();
            let d = Extent2d::from_bounds(-1.0, -1.0, 2.0, 2.0);
            let mut fi: TraceIntersector<'_> =
                FilletIntersector::new(&k, &s[0], &d, &s[1], &d, None).unwrap();
            fi.set_flush_outcome(crate::blend::fillet_intersector::FlushOutcome {
                unmade: flags.0,
                made: flags.1,
            });
            let result = c4_trace(&mut solver, &mut cx, &mut st, &mut fi);
            (result, solver.status)
        };
        // a tracing failure that left no unmade geometry: success, as upstream
        let (result, status) = run(FilStatus::Unprocessed, (false, false));
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(status, FilStatus::SurfTracingFailure);
        // a stale failure status alone does not fail it
        let (result, status) = run(FilStatus::SurfSkinningFailure, (false, false));
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(status, FilStatus::SurfSkinningFailure);
        // the pass's flush left its geometry unmade: the trace fails with the pass's error
        let (result, _) = run(FilStatus::Unprocessed, (true, false));
        let (traced, _) = run(FilStatus::Unprocessed, (false, false));
        assert!(traced.is_ok());
        let error = result.unwrap_err();
        assert!(!error.is_unported_or_cancelled(), "{error:?}");
        // a flush that made it first, then the failing one: still fails
        assert!(run(FilStatus::Unprocessed, (true, true)).0.is_err());
        // a flush that made it: success
        assert!(run(FilStatus::Unprocessed, (false, true)).0.is_ok());
    }
}

#[cfg(test)]
pub mod tests_c5 {
use crate::methods::*;

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::blend::fillet_geom::p1::{
        FilletEdgeType, FilletEdgeuse, FilletGeom, FilletVertex, FilletVertexuse,
    };
    use crate::error::SM_ERR_NULL_POINTER;
    use crate::nurbs::b_spline_surface::BSplineSurface;
    use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
    use crate::nurbs::crv_basic::Curve as NurbCurve;
    use crate::nurbs::math::{CPoint, NOW};
    use crate::nurbs::srf_basic::Surface as NurbSurface;
    use crate::topology::{Edgeuse, Vertexuse, VertexuseOwner};

    fn line_bspline(a: Point3, b: Point3) -> BSplineCurve {
        let nurb = NurbCurve::new(
            vec![
                CPoint::new(a.x, a.y, a.z, NOW),
                CPoint::new(b.x, b.y, b.z, NOW),
            ],
            1,
            vec![0.0, 0.0, 1.0, 1.0],
        )
        .unwrap();
        BSplineCurve::from_nurb(nurb, 3, false)
    }

    fn line(a: Point3, b: Point3) -> Curve {
        Curve::from(line_bspline(a, b))
    }

    /// A cubic-by-linear strip over `[0,1] x [0,1]`, x from 0 to 3, y from 0 to 2.
    fn strip() -> Surface {
        let net = (0..4)
            .map(|i| {
                let x = f64::from(i);
                vec![CPoint::new(x, 0.0, 0.0, NOW), CPoint::new(x, 2.0, 0.0, NOW)]
            })
            .collect();
        let nurb = NurbSurface::new(
            net,
            3,
            1,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
        )
        .unwrap();
        Surface::from(BSplineSurface::from_nurb(nurb, false))
    }

    /// A rail from `(0,y,0)` to `(1,y,0)` with two edge uses (same, opposite) and
    /// their vertex uses; the mate of the primary edge use holds a UV trim curve.
    /// Returns the rail and that mate.
    fn add_rail(k: &Kernel, fb: &mut FilletBrep, y: f64) -> (EdgeId, EdgeuseId) {
        let p0 = Point3::new(0.0, y, 0.0);
        let p1 = Point3::new(1.0, y, 0.0);
        let v0 = fb.brep_mut().add_vertex(p0).unwrap();
        let v1 = fb.brep_mut().add_vertex(p1).unwrap();
        fb.insert_fillet_vertex(v0, FilletVertex::new(k, None));
        fb.insert_fillet_vertex(v1, FilletVertex::new(k, None));
        let e = fb.new_fillet_edge(v0, v1, None).unwrap();
        fb.fillet_edge_mut(e)
            .unwrap()
            .set_fillet_edge_type(FilletEdgeType::Rail);
        let mut uses = Vec::new();
        for (v, o) in [(v0, OrientType::Same), (v1, OrientType::Opposite)] {
            let b = fb.brep_mut();
            let e_u = b.add_edgeuse_record(Edgeuse::default()).unwrap();
            let vu = b.add_vertexuse_record(Vertexuse::default()).unwrap();
            b.edgeuse_mut(e_u).unwrap().edge = Some(e);
            b.edgeuse_mut(e_u).unwrap().orientation = o;
            b.edgeuse_mut(e_u).unwrap().vertexuse = Some(vu);
            b.vertexuse_mut(vu).unwrap().vertex = Some(v);
            b.vertexuse_mut(vu).unwrap().owner = VertexuseOwner::Edgeuse(Some(e_u));
            b.vertex_mut(v).unwrap().vertexuses.push(vu);
            b.edge_mut(e).unwrap().edgeuses.push(e_u);
            fb.insert_fillet_edgeuse(e_u, FilletEdgeuse::default());
            fb.insert_fillet_vertexuse(vu, FilletVertexuse::new());
            uses.push(e_u);
        }
        fb.brep_mut().edge_mut(e).unwrap().curve = Some(line(p0, p1));
        let mate_eu = eu::mate(fb.brep(), uses[0]).unwrap().unwrap();
        assert_eq!(mate_eu, uses[1]);
        fb.brep_mut().edgeuse_mut(mate_eu).unwrap().uv_trim_curve =
            Some(line(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)));
        (e, mate_eu)
    }

    struct Fixture {
        k: Kernel,
        fb: FilletBrep,
        g: FilletGeomId,
        rails: [EdgeId; 2],
        mates: [EdgeuseId; 2],
        solver: FilletSolver,
        target: Brep,
        st: CalcState,
    }

    impl Fixture {
        fn new() -> Self {
            let k = Kernel::default();
            let mut fb = FilletBrep::new();
            let (r0, m0) = add_rail(&k, &mut fb, 0.0);
            let (r1, m1) = add_rail(&k, &mut fb, 1.0);
            let mut geom = FilletGeom::new(&k, None, FilletGeomType::Default).unwrap();
            geom.rails = [Some(r0), Some(r1)];
            geom.center_line_curve =
                Some(line_bspline(Point3::new(0.0, 0.5, 0.5), Point3::new(1.0, 0.5, 0.5)).into());
            geom.set_fillet_surface(Some(strip()));
            let g = fb.add_geom(geom);

            let mut target = Brep::new();
            let tv0 = target.add_vertex(Point3::new(0.0, 0.0, 0.0)).unwrap();
            let tv1 = target.add_vertex(Point3::new(1.0, 0.0, 0.0)).unwrap();
            target.add_edge(tv0, tv1).unwrap();
            let st = CalcState::new(
                line(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)),
                Extent1d::from_raw(0.0, 1.0),
                [Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)],
                [Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)],
                [strip(), strip()],
                g,
                false,
            );
            let mut solver = FilletSolver::new(1.0e-5, 0.01, 0.01);
            solver.fillet_geoms = vec![g];
            Self {
                k,
                fb,
                g,
                rails: [r0, r1],
                mates: [m0, m1],
                solver,
                target,
                st,
            }
        }

        fn run(&mut self) -> Result<()> {
            let mut cx = Cx {
                k: &self.k,
                target: &mut self.target,
                fillets: &mut self.fb,
                solvers: GeometrySolvers::Indexed(&[]),
                error_info: None,
            };
            c5_post_process(&mut self.solver, &mut cx, &mut self.st)
        }

        fn rail_start(&self, i: usize) -> Point3 {
            let c = self
                .fb
                .brep()
                .edge(self.rails[i])
                .unwrap()
                .curve
                .as_ref()
                .unwrap();
            c.evaluate_point(&Kernel::default(), c.natural_interval().min())
                .unwrap()
        }

        fn uv_start(&self, i: usize) -> Point3 {
            let c = self
                .fb
                .brep()
                .edgeuse(self.mates[i])
                .unwrap()
                .uv_trim_curve
                .as_ref()
                .unwrap();
            c.evaluate_point(&Kernel::default(), c.natural_interval().min())
                .unwrap()
        }

        fn centre_start(&self) -> Point3 {
            let c = self.fb.geom(self.g).unwrap().center_line_curve().unwrap();
            c.evaluate_point(c.natural_interval().min()).unwrap()
        }

        fn surface_at(&self, uv: Point2) -> Point3 {
            self.fb
                .geom(self.g)
                .unwrap()
                .fillet_surface(None)
                .unwrap()
                .unwrap()
                .evaluate_point(&Kernel::default(), uv)
                .unwrap()
        }

        /// A second geometry of `geom_type` in `m_vFilletGeoms`.
        fn add_geom(&mut self, geom_type: FilletGeomType) -> FilletGeomId {
            let g = self
                .fb
                .add_geom(FilletGeom::new(&self.k, None, geom_type).unwrap());
            self.solver.fillet_geoms.push(g);
            g
        }
    }

    fn assert_close(a: Point3, b: Point3) {
        assert!((a - b).length() < 1.0e-12, "{a:?} != {b:?}");
    }

    #[test]
    fn single_geometry_without_split_or_reversal_changes_nothing() {
        let mut f = Fixture::new();
        f.run().unwrap();
        assert_close(f.rail_start(0), Point3::new(0.0, 0.0, 0.0));
        assert_close(f.rail_start(1), Point3::new(0.0, 1.0, 0.0));
        assert_close(f.uv_start(0), Point3::new(0.0, 0.0, 0.0));
        assert_close(f.centre_start(), Point3::new(0.0, 0.5, 0.5));
        assert_close(
            f.surface_at(Point2::new(0.0, 0.25)),
            Point3::new(0.0, 0.5, 0.0),
        );
        assert_eq!(f.solver.fillet_geoms.len(), 1);
    }

    #[test]
    fn reversed_trace_reverses_rails_uv_curves_centre_line_and_surface() {
        let mut f = Fixture::new();
        f.st.trace.reverse_tracing = true;
        f.run().unwrap();
        for (i, y) in [(0, 0.0), (1, 1.0)] {
            assert_close(f.rail_start(i), Point3::new(1.0, y, 0.0));
            assert_close(f.uv_start(i), Point3::new(1.0, 0.0, 0.0));
        }
        assert_close(f.centre_start(), Point3::new(1.0, 0.5, 0.5));
        assert_close(
            f.surface_at(Point2::new(0.0, 0.25)),
            Point3::new(3.0, 0.5, 0.0),
        );
    }

    #[test]
    fn reversed_trace_reverses_rails_before_the_centre_line_check() {
        let mut f = Fixture::new();
        f.st.trace.reverse_tracing = true;
        f.fb.geom_mut(f.g).unwrap().center_line_curve = None;
        let e = f.run().unwrap_err();
        assert_eq!(
            e,
            fail(SolverFailure::FilletGeomWithoutCenterLine { fillet_geom: f.g })
        );
        assert!(!e.is_defect(), "{e:?}");
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
        assert_close(f.rail_start(0), Point3::new(1.0, 0.0, 0.0));
        assert_close(
            f.surface_at(Point2::new(0.0, 0.25)),
            Point3::new(0.0, 0.5, 0.0),
        );
    }

    #[test]
    fn reversed_trace_returns_a_failed_uv_trim_curve_creation() {
        let mut f = Fixture::new();
        f.st.trace.reverse_tracing = true;
        f.fb.brep_mut()
            .edgeuse_mut(f.mates[0])
            .unwrap()
            .uv_trim_curve = None;
        // the creation's status is passed on (fork 66b02de `SER`, WR-661; upstream
        // ignores it and fails later at NER(pUVCurve)): the edge use has no face use
        let e = f.run().unwrap_err();
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER), "{e:?}");
        assert!(
            matches!(
                e.failure().map(|f| &f.reason),
                Some(crate::error::Reason::Topology(
                    crate::error::topology::TopologyFailure::EdgeUseNotOnFace
                ))
            ),
            "{e:?}"
        );
    }

    #[test]
    fn reversed_trace_rejects_a_rail_edge_without_a_curve() {
        let mut f = Fixture::new();
        f.st.trace.reverse_tracing = true;
        f.fb.brep_mut().edge_mut(f.rails[1]).unwrap().curve = None;
        let e = f.run().unwrap_err();
        assert_eq!(e, rail_without_curve());
        assert!(!e.is_defect(), "{e:?}");
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
    }

    #[test]
    fn split_flag_with_one_geometry_reaches_topology_split() {
        let mut f = Fixture::new();
        f.st.split_original_fillet = true;
        // TopologySplit (blend.fillet_geom_p3) needs the geometry's solver, which the
        // fixture's geometry does not name (a caller's set-up): SM_ERR_NULL_POINTER
        let e = f.run().unwrap_err();
        assert_eq!(
            e,
            fail(SolverFailure::FilletGeomWithoutSolver { fillet_geom: f.g })
        );
        assert!(!e.is_defect(), "{e:?}");
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER), "{e:?}");
    }

    /// A trace can succeed without a flush, so geometry 0's rails reach the split as the
    /// caller built them: a rail without a curve, or a mate without a uv trim curve, is
    /// the caller's set-up (`InvalidInput`), status `SM_ERR_NULL_POINTER`.
    #[test]
    fn split_rail_rejects_a_callers_rail_without_curve_or_uv_curve() {
        let mut f = Fixture::new();
        f.fb.brep_mut().edge_mut(f.rails[1]).unwrap().curve = None;
        let mut cx = Cx {
            k: &f.k,
            target: &mut f.target,
            fillets: &mut f.fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let e = c5_split_rail(&mut cx, &f.st, f.g, 1, 0.0).unwrap_err();
        assert_eq!(e, rail_without_curve());
        assert!(!e.is_defect(), "{e:?}");
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));

        let mut f = Fixture::new();
        f.fb.brep_mut()
            .edgeuse_mut(f.mates[0])
            .unwrap()
            .uv_trim_curve = None;
        let mut cx = Cx {
            k: &f.k,
            target: &mut f.target,
            fillets: &mut f.fb,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let e = c5_split_rail(&mut cx, &f.st, f.g, 0, 0.0).unwrap_err();
        assert_eq!(
            e,
            fail(SolverFailure::RailMateWithoutUvCurve {
                fillet_geom: f.g,
                side: 0,
            })
        );
        assert!(!e.is_defect(), "{e:?}");
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));
    }

    #[test]
    fn split_flag_with_two_geometries_is_skipped() {
        let mut f = Fixture::new();
        f.st.split_original_fillet = true;
        f.add_geom(FilletGeomType::Default);
        f.run().unwrap();
    }

    #[test]
    fn self_intersection_patches_cross_sections_then_blends() {
        // default geometries without cross-section edges: nothing to do
        let mut f = Fixture::new();
        f.add_geom(FilletGeomType::Default);
        f.run().unwrap();

        // a blends geometry: CalcBlendingGeom (the fixture's geometry has no
        // GetFilletSolver(): NER). The geometry is in the caller's fillet B-rep, so the
        // missing solver link is the caller's set-up (#19811): InvalidInput, not a
        // defect, status kept
        let mut f = Fixture::new();
        f.add_geom(FilletGeomType::Blends);
        let e = f.run().unwrap_err();
        assert_eq!(
            (
                e.operation(),
                e.kind() == crate::error::ErrorKind::InvalidInput && !e.is_defect(),
                e.upstream_status()
            ),
            (
                "blend::fillet_geom::p4::FilletBrep::calc_blending_geom",
                true,
                Some(SM_ERR_NULL_POINTER)
            )
        );

        // a cross-section edge of a default geometry comes first: CalcCrossSection
        let mut f = Fixture::new();
        f.add_geom(FilletGeomType::Blends);
        let rail = f.rails[0];
        f.fb.fillet_edge_mut(rail)
            .unwrap()
            .set_fillet_edge_type(FilletEdgeType::CrossSection);
        f.fb.geom_mut(f.g).unwrap().edges.push(rail);
        // CalcCrossSection (blend.fillet_geom_p5) runs: the edge has no original face,
        // a defect with its reason (#15034) that keeps SM_ERR_NULL_POINTER (#13790)
        let e = f.run().unwrap_err();
        assert_eq!(
            (e.operation(), e.blend_failure()),
            (
                "blend::fillet_geom::p5::FilletBrep::calc_cross_section",
                Some(&BlendFailure::Defect {
                    why: crate::blend::fillet_geom::p5::FE_NO_ORIGINAL_FACE
                })
            )
        );
        assert_eq!(e.upstream_status(), Some(SM_ERR_NULL_POINTER));

        // a cross-section edge of a blends geometry is not calculated
        let mut f = Fixture::new();
        let g2 = f.add_geom(FilletGeomType::CliffRollover);
        let rail = f.rails[0];
        f.fb.fillet_edge_mut(rail)
            .unwrap()
            .set_fillet_edge_type(FilletEdgeType::CrossSection);
        f.fb.geom_mut(g2).unwrap().edges.push(rail);
        f.run().unwrap();
    }

    #[test]
    fn drop_ladder_returns_the_rail_parameter() {
        let k = Kernel::default();
        let rail = line(Point3::new(0.0, 0.0, 0.0), Point3::new(4.0, 0.0, 0.0));
        let ivl = rail.natural_interval();
        let t =
            c5_drop_split_param(&k, &rail, &ivl, Point3::new(1.0, 0.5, 0.0), 1.0e-5, 0.0).unwrap();
        assert!((t - 0.25).abs() < 1.0e-12, "{t}");
    }

    #[test]
    fn bspline_surface_cast_keeps_bspline_kinds() {
        assert!(c5_bspline_surface_cast(strip()).is_some());
    }
}

#[cfg(test)]
pub mod tests_c6 {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::blend::fillet_custom_solver::{ConstantRadiusAssistedFs, SurfaceId};
    use crate::intersect::surface_intersector::p1::IntersectionPointType;
    use crate::math::det;
    use crate::nurbs::b_spline_surface::BSplineSurface;

    fn bilinear(p: [[f64; 3]; 4]) -> Surface {
        let [a, b, c, d] = p.map(Vec3::from);
        Surface::from(BSplineSurface::create_bilinear_surface(a, b, c, d).unwrap())
    }

    fn xy(z: f64) -> Surface {
        bilinear([[0.0, 0.0, z], [1.0, 0.0, z], [0.0, 1.0, z], [1.0, 1.0, z]])
    }

    /// The XZ plane, `u` along z and `v` along x (normal +y).
    fn xz() -> Surface {
        bilinear([
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            [1.0, 0.0, 1.0],
        ])
    }

    fn solver(k: &Kernel, a: &Surface, b: &Surface) -> ConstantRadiusAssistedFs {
        ConstantRadiusAssistedFs::from_parts(
            0.001,
            0.5,
            0.03,
            [0.25, 0.5],
            [
                Some(OffsetSurface::new(k, 0.25, a.clone(), SurfaceId::Free(0), 0).unwrap()),
                Some(OffsetSurface::new(k, 0.5, b.clone(), SurfaceId::Free(1), 0).unwrap()),
            ],
            [1.0, 1.0],
            [None, None],
        )
    }

    /// Constant radius solver with `OffsetRadiiCanChange() == TRUE` (finite differences).
    struct Variable(ConstantRadiusAssistedFs);

    impl FilletSolverOps for Variable {
        fn as_solver_ops(&mut self) -> &mut dyn FilletSolverOps {
            self
        }

        fn solver(&self) -> &FilletSolver {
            &self.0.solver
        }
        fn solver_mut(&mut self) -> &mut FilletSolver {
            &mut self.0.solver
        }
        fn setup_offset_values(
            &mut self,
            tsect: &TsectPnt,
            offset_dist: Option<&mut f64>,
        ) -> Result<()> {
            FilletSolverOps::setup_offset_values(&mut self.0, tsect, offset_dist)
        }
    }

    fn dom() -> Extent2d {
        Extent2d::from_bounds(-1.0, -1.0, 2.0, 2.0)
    }

    fn run(
        ops: &mut dyn FilletSolverOps,
        k: &Kernel,
        dir: f64,
        point: &mut TsectPnt,
        previous: Option<&TsectPnt>,
    ) -> Result<()> {
        let uv = [Point2::new(0.5, 0.25), Point2::new(0.25, 0.5)];
        FilletSolver::compute_point_values(ops, k, uv, &dom(), &dom(), dir, point, previous)
    }

    #[test]
    fn crossing_point_constant_radius() {
        let k = Kernel::default();
        let (a, b) = (xy(0.0), xz());
        let mut fs = solver(&k, &a, &b);
        for dir in [1.0, -1.0] {
            let mut p = TsectPnt::new();
            run(&mut fs, &k, dir, &mut p, None).unwrap();
            assert_eq!(p.point_type, IntersectionPointType::Crossing);
            // n0 = +z, n1 = +y: (z x y) * dir = -x * dir
            assert_eq!(p.curve_pv[1], Vec3::new(-dir, 0.0, 0.0));
            assert_eq!(p.curve_pv[0], p.surface_pv[0][0][0]);
            // uv tangent on surface 0 (du = x) is (-dir, 0)
            assert!((p.uv_curve_pv[0][1].x + dir).abs() < 1e-12);
            assert!(p.uv_curve_pv[0][1].y.abs() < 1e-12);
        }
    }

    #[test]
    fn tangent_without_previous_returns_early() {
        let k = Kernel::default();
        let (a, b) = (xy(0.0), xy(1.0));
        let mut fs = solver(&k, &a, &b);
        let mut p = TsectPnt::new();
        run(&mut fs, &k, 1.0, &mut p, None).unwrap();
        assert_eq!(p.point_type, IntersectionPointType::TangentPoint);
        assert_eq!(p.curve_pv[1], Vec3::new(0.0, 0.0, 0.0));
    }

    #[test]
    fn tangent_with_zero_previous_derivative_fails_unitize() {
        let k = Kernel::default();
        let (a, b) = (xy(0.0), xy(1.0));
        let mut fs = solver(&k, &a, &b);
        let prev = TsectPnt::new();
        let mut prev = prev;
        *prev.crv_deriv_mut() = Vec3::new(0.0, 0.0, 0.0);
        let mut p = TsectPnt::new();
        let err = run(&mut fs, &k, 1.0, &mut p, Some(&prev)).unwrap_err();
        assert!(matches!(err, SolidError::InvalidInput { .. }));
        // upstream's Unitize leaves (0, 0, 1)
        assert_eq!(p.curve_pv[1], Vec3::Z);
        assert_eq!(p.point_type, IntersectionPointType::TangentPoint);
    }

    #[test]
    fn tangent_with_previous_reaches_step_solve() {
        let k = Kernel::default();
        let (a, b) = (xy(0.0), xy(1.0));
        let mut fs = solver(&k, &a, &b);
        let mut prev = TsectPnt::new();
        *prev.crv_deriv_mut() = Vec3::new(0.0, 3.0, 0.0);
        let mut p = TsectPnt::new();
        // StepSolve (blend.fillet_solver_p3) finds no step on these planes: SM_ERR
        let err = run(&mut fs, &k, 1.0, &mut p, Some(&prev)).unwrap_err();
        assert_eq!(err.upstream_status(), Some(1001), "{err:?}");
        assert_eq!(p.curve_pv[1], Vec3::new(0.0, 1.0, 0.0));
    }

    #[test]
    fn variable_radius_crossing_reaches_step_solve() {
        let k = Kernel::default();
        let (a, b) = (xy(0.0), xz());
        let mut fs = Variable(solver(&k, &a, &b));
        let mut p = TsectPnt::new();
        // StepSolve rejects the test solver's Jacobian size
        let err = run(&mut fs, &k, 1.0, &mut p, None).unwrap_err();
        assert!(matches!(err, SolidError::InvalidInput { .. }), "{err:?}");
    }

    /// `Variable` that records the finite-difference solves' first guesses
    /// (`load_initial_values`) and makes the solve after the first guess find nothing.
    struct Probe {
        inner: Variable,
        guesses: Vec<Vec<f64>>,
    }

    impl FilletSolverOps for Probe {
        fn as_solver_ops(&mut self) -> &mut dyn FilletSolverOps {
            self
        }

        fn solver(&self) -> &FilletSolver {
            self.inner.solver()
        }
        fn solver_mut(&mut self) -> &mut FilletSolver {
            self.inner.solver_mut()
        }
        fn setup_offset_values(
            &mut self,
            tsect: &TsectPnt,
            offset_dist: Option<&mut f64>,
        ) -> Result<()> {
            self.inner.setup_offset_values(tsect, offset_dist)
        }
        fn jacobian_size(&self) -> Result<usize> {
            Ok(4)
        }
        fn load_jacobian(
            &mut self,
            k: &Kernel,
            num_equations: &mut usize,
            num_parameters: &mut usize,
            load: &mut crate::blend::fillet_custom_solver::JacobianLoad<'_>,
            f: &mut [f64],
            jacobian: Option<&mut crate::geom::matrix::Matrix>,
        ) -> Result<bool> {
            let found = FilletSolverOps::load_jacobian(
                &mut self.inner.0,
                k,
                num_equations,
                num_parameters,
                load,
                f,
                jacobian,
            )?;
            if self.guesses.len() == 1 {
                // no root: the first solve ends without a point
                for v in f.iter_mut() {
                    *v += 1.0;
                }
            }
            Ok(found)
        }
        fn load_initial_values(
            &mut self,
            _k: &Kernel,
            _brep: Option<&mut Brep>,
            _do_surf2_calcs: bool,
            _rail_index: usize,
            _surface1: &mut OffsetSurface,
            _surface1_index: usize,
            _intervals: &mut crate::geom::extent1d::ExtentNd,
            _periodicities: &mut Vec<bool>,
            guess_t: &mut Vec<f64>,
        ) -> Result<Option<crate::blend::fillet_custom_solver::InitialValues>> {
            self.guesses.push(guess_t.clone());
            Ok(None)
        }
    }

    /// WR-456 (#1181, #2338): after a failed small forward step (1e-5) the retry steps by
    /// the bigger step (1e-3), not by the small one again as upstream does.
    #[test]
    fn bigger_step_retry_uses_the_bigger_step() {
        let (a, b) = (xy(0.0), xz());
        let k = Kernel::default();
        let mut ops = Probe {
            inner: Variable(solver(&k, &a, &b)),
            guesses: Vec::new(),
        };
        let mut p = TsectPnt::new();
        let r = run(&mut ops, &k, 1.0, &mut p, None);
        assert!(ops.guesses.len() >= 2, "{r:?} {:?}", ops.guesses);
        // how far each of the first two guesses lies from the point's uv
        let from = |g: &[f64]| det::hypot(g[0] - 0.5, g[1] - 0.25);
        let (first, retry) = (from(&ops.guesses[0]), from(&ops.guesses[1]));
        assert!(first > 0.0 && first < 1.0e-4, "{first}");
        assert!((retry / first - 100.0).abs() < 1.0e-6, "{}", retry / first);
    }

    /// #1173 (ND-3): the first finite-difference guess lies one step from the point, and
    /// the step is the point's own: `1e-3` at a tangent point, `1e-5` at a crossing,
    /// whichever points the same kernel evaluated before. One kernel evaluates a crossing,
    /// a tangent point, then each again, and a second kernel the other order: every
    /// crossing steps alike and every tangent point steps alike, a hundred times further.
    #[test]
    fn the_step_is_the_points_own_whatever_the_kernel_evaluated_before() {
        let (floor, wall, lid) = (xy(0.0), xz(), xy(1.0));
        let mut prev = TsectPnt::new();
        *prev.crv_deriv_mut() = Vec3::new(0.0, 3.0, 0.0);
        // distance of the first guess from the point's uv: a tangent point (the floor
        // against the lid) or a crossing (the floor against the wall)
        let first_guess = |k: &Kernel, tangent: bool| {
            let (other, previous) = if tangent {
                (&lid, Some(&prev))
            } else {
                (&wall, None)
            };
            let mut ops = Probe {
                inner: Variable(solver(k, &floor, other)),
                guesses: Vec::new(),
            };
            let mut p = TsectPnt::new();
            let _ = run(&mut ops, k, 1.0, &mut p, previous);
            assert_eq!(p.point_type == IntersectionPointType::TangentPoint, tangent);
            let g = ops.guesses.first().expect("a finite-difference solve ran");
            det::hypot(g[0] - 0.5, g[1] - 0.25)
        };
        let k = Kernel::default();
        let crossing = first_guess(&k, false);
        let tangent = first_guess(&k, true);
        assert!(crossing > 0.0 && crossing < 1.0e-4, "{crossing}");
        assert!(
            (tangent / crossing - 100.0).abs() < 1.0e-6,
            "{tangent} {crossing}"
        );
        assert_eq!(first_guess(&k, false), crossing);
        assert_eq!(first_guess(&k, true), tangent);
        // the other order, on a kernel of its own
        let k = Kernel::default();
        assert_eq!(first_guess(&k, true), tangent);
        assert_eq!(first_guess(&k, false), crossing);
    }

    #[test]
    fn base_solver_setup_offset_values_fails() {
        // SmFilletSolver::SetupOffsetValues (base) returns SM_ERR through
        // ComputeSurfaceValues' SER
        let k = Kernel::default();
        let mut solver = FilletSolver::new(1.0e-5, 0.01, 0.01);
        let mut p = TsectPnt::new();
        let e = run(&mut solver, &k, 1.0, &mut p, None).unwrap_err();
        assert!(!e.is_unported());
        assert_eq!(
            e,
            SolidError::blend_solver(
                "blend::fillet_solver::p1",
                SolverFailure::BaseSolverMethod(
                    crate::error::blend::BaseSolverMethod::SetupOffsetValues
                )
            )
        );
    }

    #[test]
    fn unitize_matches_upstream_in_place() {
        let mut v = Vec3::new(0.0, 3.0, 4.0);
        c6_unitize(&mut v).unwrap();
        assert_eq!(v, Vec3::new(0.0, 0.6, 0.8));
        let mut z = Vec3::new(1e-13, 0.0, 0.0);
        assert!(matches!(
            c6_unitize(&mut z),
            Err(SolidError::InvalidInput { .. })
        ));
        assert_eq!(z, Vec3::Z);
    }
}

#[cfg(test)]
pub mod c7_tests {

    use super::*;
    use crate::intersect::surface_intersector::p1::IntersectionPointType;
    use crate::nurbs::b_spline_surface::BSplineSurface;

    fn bilinear(p: [[f64; 3]; 4]) -> Surface {
        let [a, b, c, d] = p.map(Vec3::from);
        Surface::from(BSplineSurface::create_bilinear_surface(a, b, c, d).unwrap())
    }

    #[test]
    fn point_intersection_runs_the_fillet_driver_and_copies_back() {
        let k = Kernel::default();
        let surfaces = [
            bilinear([
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 1.0, 0.0],
            ]),
            bilinear([
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                [1.0, 0.0, 1.0],
            ]),
        ];
        let d = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let mut fi: TraceIntersector<'_> =
            FilletIntersector::new(&k, &surfaces[0], &d, &surfaces[1], &d, None).unwrap();
        let mut solver = FilletSolver::new(1.0e-5, 0.01, 0.01);
        let mut target = Brep::new();
        let mut fillets = FilletBrep::new();
        let mut cx = Cx {
            k: &k,
            target: &mut target,
            fillets: &mut fillets,
            solvers: GeometrySolvers::Indexed(&[]),
            error_info: None,
        };
        let mut points = vec![TsectPnt::new(), TsectPnt::new()];
        points[0].curve_parameter = 5.0;
        points[0].point_type = IntersectionPointType::Crossing;
        let args = PointIntersectionArgs {
            extend_before: false,
            extend_after: false,
            start_dir: Some(Vec3::new(1.0, 0.0, 0.0)),
            approx_tol_3d: 1.0e-3,
            ang_tol_rad: 0.1,
        };
        let e =
            do_point_intersection(&mut fi, &mut solver, &mut cx, &mut points, args).unwrap_err();
        // the base solver cannot evaluate the first point (no surfaces / chunk C6),
        // which the fillet ComputePointValues reports; no dispatch gap any more
        assert!(!matches!(
            e,
            SolidError::Unported {
                unit: "intersect.surface_intersector_p4",
                ..
            }
        ));
        // DoPointIntersection's writes to the first point came back
        assert_eq!(points[0].curve_parameter, -1.0);
        assert_eq!(points[0].point_type, IntersectionPointType::Unknown);
        assert_eq!(points[1].curve_parameter, 0.0);
        assert_eq!(fi.base.base.this_approx_tol_3d, 1.0e-3);
        assert_eq!(fi.base.base.this_ang_tol_rad, 0.1);
    }
}

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn store_handles_write_back_to_their_storage() {
        let mut fillets = FilletBrep::new();
        let mut store = TsectStore::default();
        let a = store.alloc(TsectPnt::new());
        let b = store.alloc(TsectPnt::new());
        assert_eq!((a, b), (TsRef::Local(0), TsRef::Local(1)));
        let mut snap = store.snapshot(&fillets, &[b, a]).unwrap();
        snap[0].curve_parameter = 2.0;
        snap[1].curve_parameter = 1.0;
        store.write_back(&mut fillets, &[b, a], &snap).unwrap();
        assert_eq!(store.get(&fillets, a).unwrap().curve_parameter, 1.0);
        assert_eq!(store.get(&fillets, b).unwrap().curve_parameter, 2.0);
        assert!(store.get(&fillets, TsRef::Local(2)).is_err());
        assert!(store.write_back(&mut fillets, &[a], &snap).is_err());
    }
}
