// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p10` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep2::topology::brep::p10::*;
pub use ::solidcore_brep3::topology::brep::p10::*;
pub use ::solidcore_brep4::topology::brep::p10::*;
pub use ::solidcore_brep6::topology::brep::p10::*;
pub use ::solidcore_brep7::topology::brep::p10::*;

use crate::curve::curve::p2::{BSPLINE_CURVE_TYPE, LINE_TYPE};
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef, Shape};
use crate::geom::solution_array::Solution;
use crate::geom::tol::{are_same, ZONE_TOL_3D};
use crate::heal::face_props::HealerOpType;
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::curve_class::p6::{MergeContext, MergeIntervalBrep};
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::topology_solver::p1::{CurveRef, TopologySolver};
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::query::face::p2::{CurveOnClassifyBrep, CurveOnClassifyObjects, FaceBrep};
use crate::surface::surface::Surface;
use crate::topology::brep::p1;
use crate::topology::brep::p4;
use crate::topology::brep::p6;
use crate::topology::brep::p9;
use crate::topology::brep_cache::{make_brep_cache, CacheObject, CacheSource};
use crate::topology::brep_data::{BrepData, TopologyData, NO_OBJECT, UNSURE};
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p3::{IntersectObject, IntersectObjects};
use crate::topology::shell::{ShellMembers, ShellType};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::Marks;
use crate::topology::{
    edge, vertex, Brep, BrepId, Edge, EdgeId, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse,
    FaceuseId, Loop, LoopId, Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId,
    Vertex, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;

    #[test]
    fn cancellation_status_subdivision_retains_control_errors() {
        assert_eq!(required_subdivision_iso_line(Ok(7)), Ok(7));
        assert_eq!(
            required_subdivision_iso_line::<()>(Err(SolidError::sm_err("ordinary-iso-line"))),
            Err(SolidError::invalid_input(OP_SUBDIVIDE, "no iso line"))
        );
        for error in [
            SolidError::cancelled("iso-line"),
            SolidError::unported("iso-line", "unit"),
            SolidError::FaceTrimsUnavailable {
                operation: "iso-line",
                entity: EntityRef::Face(FaceId::from_index(0)),
            },
        ] {
            assert_eq!(
                required_subdivision_iso_line::<()>(Err(error.clone())),
                Err(error)
            );
        }
    }
    use crate::geom::attribute::AttributeStore;
    use crate::topology::brep_data::{
        EdgeData, EuData, FaceData, FaceuseData, Keyed, LoopData, RegionData, ShellData, VertexData,
    };

    fn key_of(e: EntityRef) -> ObjectRef {
        let (t, i) = match e {
            EntityRef::Face(f) => (16002, u64::from(f.index())),
            EntityRef::Edge(x) => (16016, u64::from(x.index())),
            EntityRef::Edgeuse(x) => (16005, u64::from(x.index())),
            EntityRef::Vertex(x) => (16021, u64::from(x.index())),
            EntityRef::Vertexuse(x) => (16006, u64::from(x.index())),
            EntityRef::Loop(x) => (16003, u64::from(x.index())),
            EntityRef::Loopuse(x) => (16004, u64::from(x.index())),
            EntityRef::Faceuse(x) => (16022, u64::from(x.index())),
            EntityRef::Shell(x) => (16013, u64::from(x.index())),
            EntityRef::Region(x) => (16012, u64::from(x.index())),
            EntityRef::Brep(_) => (16011, 0),
        };
        ObjectRef {
            type_code: t,
            key: ObjectKey(1_000_000 + t as u64 * 100_000 + i),
        }
    }

    fn line(a: Point3, b: Point3) -> Curve {
        Curve::from(BSplineCurve::create_line_segment(3, a, b).unwrap())
    }

    fn plane_surface() -> Surface {
        use crate::nurbs::b_spline_surface::BSplineSurface;
        Surface::from(
            BSplineSurface::create_bilinear_surface(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(1.0, 1.0, 0.0),
            )
            .unwrap(),
        )
    }

    /// A single square sheet face: 4 vertices, 4 edges, one loop, manifold flag `mf`.
    fn square(mf: i32) -> BrepData {
        let mut d = BrepData::new(mf, crate::topology::brep_data::DataSourceType::Unknown);
        d.healer_version = HEALER_VERSION;
        d.regions.push(RegionData {
            start_shell: 0,
            num_shells: 1,
            is_void: 1,
            ..RegionData::zeroed()
        });
        d.shells.push(ShellData {
            shell_type: 0,
            faceuse_start: 0,
            // an IGES solid lists only the solid side's face uses
            num_faceuses: if mf == 1 { 1 } else { 2 },
            ..ShellData::zeroed()
        });
        d.faceuses.push(FaceuseData {
            face: 0,
            orientation: 1,
            ..FaceuseData::zeroed()
        });
        d.faceuses.push(FaceuseData {
            face: 0,
            orientation: 0,
            ..FaceuseData::zeroed()
        });
        d.faces.push(FaceData {
            surface: 0,
            start_loop: 0,
            num_loops: 1,
            uv_domain: Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0),
            rectangular_trim: 0,
            zone_tol_3d: 1e-6,
            ..FaceData::zeroed()
        });
        d.loops.push(LoopData {
            loop_type: 0,
            start_eu: 0,
            num_eu: 4,
            ..LoopData::zeroed()
        });
        let p = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ];
        for (i, &q) in p.iter().enumerate() {
            d.vertices.push(VertexData {
                point: q,
                zone_tol_3d: 1e-7,
                ..VertexData::zeroed()
            });
            let n = (i + 1) % 4;
            d.curves_3d.push(Keyed {
                key: ObjectKey(i as u64 + 1),
                object: line(q, p[n]),
            });
            d.edges.push(EdgeData {
                curve: i as u64,
                start_vertex: i as u64,
                end_vertex: n as u64,
                prim_eu: i as i64,
                interval: Extent1d::from_raw(0.0, 1.0),
                zone_tol_3d: 1e-6,
                ..EdgeData::zeroed()
            });
            d.edgeuses.push(EuData {
                eu_type: 0,
                edge: i as u64,
                loop_: 0,
                orientation: 1,
                uv_curve: NO_UV_CURVE,
                next_eu: -(i as i64) - 1,
                mate_next_eu: i as i64,
                ..EuData::zeroed()
            });
        }
        d.surfaces.push(Keyed {
            key: ObjectKey(100),
            object: plane_surface(),
        });
        d
    }

    fn build(d: &mut BrepData, opts: MakeTopologyOptions) -> Result<Brep> {
        let mut k = Kernel::default();
        let mut b = Brep::new_with_infinite_region()?;
        let mut store = AttributeStore::new();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut env = TopologyEnv {
            all_attributes: &[],
            attributes: &mut store,
            key_of: &key_of,
            records: &mut records,
            next_key: 1,
        };
        make_topology_from_data(&mut k, &mut b, d, &mut env, opts)?;
        assert!(!k.context.doing_boolean());
        Ok(b)
    }

    #[test]
    fn square_sheet_builds_a_closed_loop() {
        {
            let mf = 0;
            let mut d = square(mf);
            let b = build(&mut d, MakeTopologyOptions::default()).unwrap();
            assert_eq!(b.regions().len(), 1);
            assert_eq!(b.faces().len(), 1);
            assert_eq!(b.edges().len(), 4);
            assert_eq!(b.edgeuses().len(), 8);
            assert_eq!(b.vertexuses().len(), 8);
            // the loop use walk closes after four edge uses
            let lu = b.loop_(LoopId::from_index(0)).unwrap().loopuse.unwrap();
            let LoopuseStart::Edgeuse(Some(start)) = b.loopuse(lu).unwrap().start else {
                panic!("no start");
            };
            let mut cur = start;
            for _ in 0..4 {
                cur = b.edgeuse(cur).unwrap().ccw.unwrap();
            }
            assert_eq!(cur, start);
            // one shell holding both face uses
            let s = b.shell(ShellId::from_index(0)).unwrap();
            assert_eq!(s.shell_type, ShellType::Faceuse);
            assert!(matches!(&s.members, ShellMembers::Faceuses(v) if v.len() == 2));
            // tolerances: clamped data tol, max with entity tols
            assert_eq!(b.tolerance(), 1e-5);
            assert_eq!(b.vertex(VertexId::from_index(0)).unwrap().tolerance, 1e-5);
            // analytic lines replace the NURBS lines
            let c = b
                .edge(EdgeId::from_index(0))
                .unwrap()
                .curve
                .as_ref()
                .unwrap();
            assert!(c.is_kind_of(LINE_TYPE));
            // data curves point at their copies
            assert!(d.curves_3d.iter().all(|c| c.object.owner().is_some()));
            assert!(d.surfaces[0].object.owner().is_some());
        }
    }

    #[test]
    fn healing_runs_and_manifold_is_computed() {
        // HealBrep (topology.brep_p1) runs; only the healer's own later stubs defer
        let mut d = square(1);
        d.healer_version = 0;
        match build(&mut d, MakeTopologyOptions::default()) {
            Ok(_) => {}
            Err(SolidError::Unported { unit, .. }) => assert_ne!(unit, "topology.brep_p1"),
            Err(e) => panic!("unexpected {e}"),
        }
        let mut d = square(1);
        d.healer_version = 0;
        let opts = MakeTopologyOptions {
            healer_enabled: false,
            ..MakeTopologyOptions::default()
        };
        assert!(build(&mut d, opts).is_ok());
        // an UNSURE manifold flag is computed (IsManifoldSolid): a sheet is not a
        // manifold solid
        let mut d = square(UNSURE);
        assert!(build(&mut d, MakeTopologyOptions::default()).is_ok());
        assert_eq!(d.manifold, 0);
        // sm_AddAttributes: an index past rAllAttributes (empty here)
        let mut d = square(1);
        d.attributes.push(0);
        assert!(matches!(
            build(&mut d, MakeTopologyOptions::default()),
            Err(SolidError::InvalidInput { .. })
        ));
    }

    #[test]
    fn malformed_indices_are_rejected() {
        let mut d = square(1);
        d.faces[0].surface = 5;
        assert!(matches!(
            build(&mut d, MakeTopologyOptions::default()),
            Err(SolidError::InvalidInput { .. })
        ));
        let mut d = square(0);
        d.shells[0].shell_type = 7;
        let e = build(&mut d, MakeTopologyOptions::default()).unwrap_err();
        assert_eq!(e.upstream_status(), Some(1001));
        assert_eq!(
            e.topology_failure(),
            Some(&TopologyFailure::UnknownShellType { shell_type: 7 })
        );
        let mut d = square(0);
        d.edgeuses[0].next_eu = 99;
        assert!(matches!(
            build(&mut d, MakeTopologyOptions::default()),
            Err(SolidError::InvalidInput { .. })
        ));
        let mut d = square(0);
        d.edgeuses[0].next_eu = i64::MIN;
        assert!(matches!(
            build(&mut d, MakeTopologyOptions::default()),
            Err(SolidError::InvalidInput { .. })
        ));
        let mut d = square(0);
        d.regions[0].num_shells = u64::MAX;
        assert!(build(&mut d, MakeTopologyOptions::default()).is_err());
        let mut d = square(1);
        d.loops[0].start_eu = u64::MAX;
        assert!(build(&mut d, MakeTopologyOptions::default()).is_err());
        // a B-rep without infinite region
        let mut d = square(1);
        let mut k = Kernel::default();
        let mut b = Brep::new();
        let mut store = AttributeStore::new();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let mut env = TopologyEnv {
            all_attributes: &[],
            attributes: &mut store,
            key_of: &key_of,
            records: &mut records,
            next_key: 1,
        };
        assert!(make_topology_from_data(
            &mut k,
            &mut b,
            &mut d,
            &mut env,
            MakeTopologyOptions::default()
        )
        .is_err());
    }

    #[test]
    fn iges_solid_gets_implied_regions() {
        let mut d = square(1);
        d.regions[0].is_void = 0;
        let b = build(&mut d, MakeTopologyOptions::default()).unwrap();
        // infinite + solid region, two shells (outer face uses swapped inside)
        assert_eq!(b.regions().len(), 2);
        assert_eq!(b.shells().len(), 2);
        assert_eq!(b.region(RegionId::from_index(0)).unwrap().is_void, 1);
        assert_eq!(b.region(RegionId::from_index(1)).unwrap().is_void, 0);
    }

    /// Triangles over shared edges (sheets: both face uses in one shell).
    fn triangles(pts: &[Point3], tris: &[[usize; 3]]) -> BrepData {
        let mut d = BrepData::new(1, crate::topology::brep_data::DataSourceType::Unknown);
        d.healer_version = HEALER_VERSION;
        d.regions.push(RegionData {
            start_shell: 0,
            num_shells: 1,
            is_void: 1,
            ..RegionData::zeroed()
        });
        d.regions.push(RegionData::zeroed());
        d.shells.push(ShellData {
            shell_type: 0,
            faceuse_start: 0,
            num_faceuses: 2 * tris.len() as u64,
            ..ShellData::zeroed()
        });
        for &q in pts {
            d.vertices.push(VertexData {
                point: q,
                ..VertexData::zeroed()
            });
        }
        let mut edges: Vec<(usize, usize)> = Vec::new();
        for (f, t) in tris.iter().enumerate() {
            for side in [1, 0] {
                d.faceuses.push(FaceuseData {
                    face: f as u64,
                    orientation: side,
                    ..FaceuseData::zeroed()
                });
            }
            d.surfaces.push(Keyed {
                key: ObjectKey(500 + f as u64),
                object: plane_surface(),
            });
            d.faces.push(FaceData {
                surface: f as u64,
                start_loop: f as u64,
                num_loops: 1,
                uv_domain: Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0),
                ..FaceData::zeroed()
            });
            d.loops.push(LoopData {
                start_eu: d.edgeuses.len() as u64,
                num_eu: 3,
                ..LoopData::zeroed()
            });
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                let key = (a.min(b), a.max(b));
                let e = edges.iter().position(|&x| x == key).unwrap_or_else(|| {
                    edges.push(key);
                    d.curves_3d.push(Keyed {
                        key: ObjectKey(900 + edges.len() as u64),
                        object: line(pts[key.0], pts[key.1]),
                    });
                    d.edges.push(EdgeData {
                        curve: edges.len() as u64 - 1,
                        start_vertex: key.0 as u64,
                        end_vertex: key.1 as u64,
                        prim_eu: d.edgeuses.len() as i64,
                        interval: Extent1d::from_raw(0.0, 1.0),
                        ..EdgeData::zeroed()
                    });
                    edges.len() - 1
                });
                d.edgeuses.push(EuData {
                    eu_type: 0,
                    edge: e as u64,
                    loop_: f as u64,
                    orientation: i32::from(a < b),
                    uv_curve: NO_UV_CURVE,
                    ..EuData::zeroed()
                });
            }
        }
        d
    }

    #[test]
    fn closure_walks_spine_edges() {
        let pts = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.5, 1.0, 0.0),
            Point3::new(0.5, 0.0, 1.0),
            Point3::new(0.5, -1.0, 0.0),
        ];
        let opts = MakeTopologyOptions {
            add_analytics: false,
            ..MakeTopologyOptions::default()
        };
        // three triangles around edge 0-1: a spine edge with six edge uses whose
        // loops do not pair up
        let mut d = triangles(&pts, &[[0, 1, 2], [0, 1, 3], [0, 1, 4]]);
        let mut b = build(&mut d, opts).unwrap();
        let mut k = Kernel::default();
        assert_eq!(b.edge(EdgeId::from_index(0)).unwrap().edgeuses.len(), 6);
        let mut state = crate::topology::brep::p2::RegionNotifyState::new(&b);
        for e in b.edges().ids().collect::<Vec<_>>() {
            let r = test_closure_split_region(&mut k, &mut b, &mut state.env(), true, e).unwrap();
            assert_eq!(r, ClosureSplit::default());
        }
        // a doubled triangle: its loops traverse the same edges, so the face use
        // version splits off the region between the two copies
        let mut d = triangles(&pts, &[[0, 1, 2], [0, 1, 2], [0, 1, 3]]);
        let mut b = build(&mut d, opts).unwrap();
        let mut state = crate::topology::brep::p2::RegionNotifyState::new(&b);
        let r = test_closure_split_region(
            &mut k,
            &mut b,
            &mut state.env(),
            false,
            EdgeId::from_index(0),
        );
        assert_eq!(
            r.unwrap(),
            ClosureSplit {
                new_shells: vec![Some(ShellId::from_index(1))],
                new_regions: vec![RegionId::from_index(2)],
            }
        );
    }

    #[test]
    fn closure_test_needs_a_spine_edge() {
        let mut d = square(1);
        let mut b = build(&mut d, MakeTopologyOptions::default()).unwrap();
        let mut k = Kernel::default();
        let mut state = crate::topology::brep::p2::RegionNotifyState::new(&b);
        let r = test_closure_split_region(
            &mut k,
            &mut b,
            &mut state.env(),
            true,
            EdgeId::from_index(0),
        )
        .unwrap();
        assert_eq!(r, ClosureSplit::default());
        assert!(remove_all_topology(&mut k, &mut b).is_err());
        b.set_editing_enabled(true);
        // topology.brep_p4 (SmBrep::DeleteEdge and friends) is ported
        assert!(remove_all_topology(&mut k, &mut b).is_ok());
    }

    /// The cutter of the `raw_vote_*` cases: three straight pieces, the middle one from
    /// (-1, 0) to (1, 1) run through in a knot span `gap` wide.
    fn raw_vote_cutter(gap: f64) -> Curve {
        use crate::nurbs::crv_basic::Curve as Net;
        use crate::nurbs::math::CPoint;
        let net = Net::new(
            vec![
                CPoint::new(-2.0, 0.0, 0.0, 1.0),
                CPoint::new(-1.0, 0.0, 0.0, 1.0),
                CPoint::new(1.0, 1.0, 0.0, 1.0),
                CPoint::new(2.0, 1.0, 0.0, 1.0),
            ],
            1,
            vec![0.0, 0.0, 1.0, 1.0 + gap, 2.0, 2.0],
        )
        .unwrap();
        Curve::from(BSplineCurve::from_nurb(net, 3, true))
    }

    fn raw_vote_key_of(e: EntityRef) -> ObjectRef {
        let (type_code, kind, index) = match e {
            EntityRef::Brep(x) => (16011, 0, x.index()),
            EntityRef::Region(x) => (16012, 1, x.index()),
            EntityRef::Shell(x) => (16013, 2, x.index()),
            EntityRef::Faceuse(x) => (16022, 3, x.index()),
            EntityRef::Face(x) => (16002, 4, x.index()),
            EntityRef::Loopuse(x) => (16004, 5, x.index()),
            EntityRef::Loop(x) => (16003, 6, x.index()),
            EntityRef::Edgeuse(x) => (16005, 7, x.index()),
            EntityRef::Edge(x) => (16016, 8, x.index()),
            EntityRef::Vertexuse(x) => (16006, 9, x.index()),
            EntityRef::Vertex(x) => (16021, 10, x.index()),
        };
        ObjectRef {
            type_code,
            key: ObjectKey((1u64 << 40) * (kind + 1) + u64::from(index)),
        }
    }

    /// Classifies the one face of a `raw_vote_*` fixture against [`raw_vote_cutter`],
    /// with the reference point below the cutter, as the face is: the trim's result and
    /// the faces left.
    fn raw_vote_trim(file: &str, gap: f64, trim_type: TrimType) -> (Result<()>, usize) {
        use crate::topology::database_io::FileType;
        use crate::topology::topology::NotifyRecords;
        let key_of = raw_vote_key_of;
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../fixtures/topology.brep_p10")
            .join(file);
        let mut k = Kernel::default();
        let mut data =
            BrepData::read_from_file(&k, std::fs::read(path).unwrap(), FileType::Ascii).unwrap();
        let mut b = Brep::new_with_infinite_region().unwrap();
        let mut store = AttributeStore::new();
        let mut records = NotifyRecords::new();
        let mut env = TopologyEnv {
            all_attributes: &[],
            attributes: &mut store,
            key_of: &key_of,
            records: &mut records,
            next_key: 1u64 << 50,
        };
        let options = MakeTopologyOptions {
            make_uv_trim_curves: false,
            add_analytics: false,
            force_same_tol: false,
            check_uv_trim_curves: false,
            always_heal: false,
            healer_enabled: false,
        };
        make_topology_from_data(&mut k, &mut b, &mut data, &mut env, options).unwrap();
        let keys = |o: CacheObject| match o {
            CacheObject::Edge(e) | CacheObject::Curve(e) => key_of(EntityRef::Edge(e)),
            CacheObject::Face(f) | CacheObject::Surface(f) => key_of(EntityRef::Face(f)),
            CacheObject::Vertex(v) => key_of(EntityRef::Vertex(v)),
            CacheObject::Other(r) => r,
            _ => key_of(EntityRef::Brep(BrepId::from_index(0))),
        };
        let owner_of = |_: ObjectRef| None;
        let project_env = ProjectEnv {
            brep_id: BrepId::from_index(0),
            keys: &keys,
            owner_of: &owner_of,
        };
        let mut notify = NotifyEnv {
            records: &mut records,
            attributes: &mut store,
            context: None,
            key_of: &key_of,
        };
        let result = project_and_trim(
            &mut k,
            &mut b,
            &project_env,
            &mut notify,
            &raw_vote_cutter(gap),
            Vec3::Z,
            Vec3::new(-1.5, -1.0, 0.0),
            trim_type,
            // no face is imprinted: the trim is the classification alone
            &ProjectAndTrimOptions {
                subset_faces: Some(&[]),
                ..Default::default()
            },
        );
        (result, p1::faces(&b, None).unwrap().len())
    }

    /// #13679: on the cutter's 1.5e-12 knot span the projection of a face's points has
    /// no solution. The lens, whose every vote failed that way, was classified opposite
    /// the reference point and the wrong face kept or deleted, with success. The trim
    /// is refused and the face left; where the projections succeed, the face on the
    /// reference point's side is kept, or deleted.
    #[test]
    fn a_face_whose_side_projection_fails_is_not_classified() {
        for file in ["raw_vote_rectangle.smb", "raw_vote_midpoint_lens.smb"] {
            for gap in [1.5e-12, 1.9e-12] {
                for trim_type in [TrimType::KeepPoint, TrimType::DeletePoint] {
                    let (result, faces) = raw_vote_trim(file, gap, trim_type);
                    assert!(
                        matches!(
                            result,
                            Err(SolidError::Unsupported { operation, .. }) if operation == OP_PROJECT
                        ),
                        "{file} gap={gap}: {result:?}"
                    );
                    assert_eq!(faces, 1, "{file} gap={gap}");
                }
            }
            for (trim_type, left) in [(TrimType::KeepPoint, 1), (TrimType::DeletePoint, 0)] {
                let (result, faces) = raw_vote_trim(file, 1e-8, trim_type);
                assert_eq!(result, Ok(()), "{file} faces left: {left}");
                assert_eq!(faces, left, "{file}");
            }
        }
    }

    /// A point on the curve stays an open vote, a failed projection does not pass for
    /// one, and `sm_FindSideOfCurve` keeps the failure it had for each.
    #[test]
    fn side_of_curve_tells_a_failed_projection_from_a_point_on_the_curve() {
        let k = Kernel::default();
        let below = Point3::new(0.0, 0.3, 0.0);
        let on_curve = Point3::new(-1.5, 0.0, 0.0);
        let narrow = raw_vote_cutter(1.5e-12);
        let wide = raw_vote_cutter(1e-8);
        let side = |curve: &Curve, p: Point3| p1::side_of_curve(&k, curve, p, Vec3::Z, 1e-6);
        assert_eq!(side(&wide, below), Ok(p1::SideOfCurve::Right(true)));
        assert_eq!(side(&narrow, below), Ok(p1::SideOfCurve::NoProjection));
        assert!(matches!(
            side(&narrow, on_curve),
            Ok(p1::SideOfCurve::Undecided(_))
        ));
        // the projection's miss is a reviewed defect, of the status it had
        let status = p1::find_side_of_curve(&k, &narrow, below, Vec3::Z, 1e-6).unwrap_err();
        assert_eq!(status.sm_status(), Some(crate::error::SM_ERR));
        assert!(matches!(
            status.topology_failure(),
            Some(TopologyFailure::Defect { .. })
        ));
        assert!(p1::find_side_of_curve(&k, &narrow, on_curve, Vec3::Z, 1e-6).is_err());
        assert_eq!(side_vote(&k, &narrow, on_curve, Vec3::Z, 1e-6), Ok(None));
        assert_eq!(side_vote(&k, &wide, below, Vec3::Z, 1e-6), Ok(Some(1)));
        assert!(side_vote(&k, &narrow, below, Vec3::Z, 1e-6).is_err());
    }

    /// #13697: a cutting line that ends inside a face does not cut the face in two, so
    /// the face holds the reference point whichever side of the line that point is on,
    /// and a trim that keeps the reference point's side keeps the face. The line runs
    /// along x = 0.5 and ends at y = 0.5, half-way up each outline. The hexagon is the
    /// square with two more corners right of the line: it has one corner left of the
    /// line and three right of it, and was deleted for a reference point on the left.
    /// The pentagon has both its voting corners right of the line, and was deleted too.
    #[test]
    fn a_face_the_curve_ends_inside_is_kept_with_the_reference_point() {
        use crate::primitive::{api_curves, api_trim_ops};
        let segment = |a: (f64, f64), b: (f64, f64), z: f64| {
            let line =
                api_curves::create_line_segment(Point3::new(a.0, a.1, z), Point3::new(b.0, b.1, z));
            Curve::from(line.unwrap())
        };
        // the number of faces left, and the x range of their vertices
        let trim = |outline: &[(f64, f64)], end: f64, reference: (f64, f64)| {
            let mut k = Kernel::default();
            let sides: Vec<Curve> = (0..outline.len())
                .map(|i| segment(outline[i], outline[(i + 1) % outline.len()], 0.0))
                .collect();
            let mut b = api_trim_ops::create_planar_faces(&mut k, &sides).unwrap();
            let cutter = segment((0.5, -1.0), (0.5, end), 1.0);
            let reference = Point3::new(reference.0, reference.1, 0.0);
            api_trim_ops::project_and_trim(&mut k, &mut b, &cutter, Vec3::Z, reference).unwrap();
            let faces = p1::faces(&b, None).unwrap();
            let mut range = (f64::MAX, f64::MIN);
            for &face in &faces {
                for vertex in face_vertices(&b, face).unwrap() {
                    let x = b.vertex(vertex).unwrap().point.x;
                    range = (range.0.min(x), range.1.max(x));
                }
            }
            (faces.len(), range)
        };
        let square = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        let hexagon = [
            (0.0, 0.0),
            (1.0, 0.0),
            (1.2, 0.1),
            (1.2, 0.3),
            (1.0, 1.0),
            (0.0, 1.0),
        ];
        // the square without its lower left corner: its two voting corners are both
        // right of the line
        let pentagon = [(0.6, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.6)];
        let (left, right) = ((0.25, 0.25), (0.75, 0.25));
        // the line ends inside the face: the whole face is kept
        for reference in [left, right] {
            assert_eq!(
                trim(&square, 0.5, reference),
                (1, (0.0, 1.0)),
                "{reference:?}"
            );
            assert_eq!(
                trim(&hexagon, 0.5, reference),
                (1, (0.0, 1.2)),
                "{reference:?}"
            );
        }
        assert_eq!(trim(&pentagon, 0.5, (0.25, 0.4)), (1, (0.0, 1.0)));
        assert_eq!(trim(&pentagon, 0.5, right), (1, (0.0, 1.0)));
        // the line crosses the face: the part on the reference point's side is kept
        assert_eq!(trim(&square, 2.0, left), (1, (0.0, 0.5)));
        assert_eq!(trim(&square, 2.0, right), (1, (0.5, 1.0)));
        assert_eq!(trim(&hexagon, 2.0, left), (1, (0.0, 0.5)));
        assert_eq!(trim(&hexagon, 2.0, right), (1, (0.5, 1.2)));
    }
}
