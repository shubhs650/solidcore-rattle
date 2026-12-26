// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::vertexuse` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::topology::vertexuse::*;
pub use ::solidcore_geometry6::topology::vertexuse::*;
pub use ::solidcore_geometry8::topology::vertexuse::*;
pub use ::solidcore_brep1::topology::vertexuse::*;

use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::AttributeStore;
#[cfg(test)]
use crate::geom::attribute::ObjectKey;
use crate::geom::context::Context;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::heal::gap::{VertexEdgeGap, VertexFaceGap};
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, Vec3, EFF_ZERO_DEG, EFF_ZERO_PARAM, PI};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
#[cfg(test)]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::vertex;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId, ShellId, VertexId,
    VertexuseId, VertexuseOwner,
};

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::error::SM_ERR_NULL_POINTER;

    /// [`uv_on_singular_side`] at a sphere's pole, where the seam's two uses meet on the pole
    /// side a period apart: the edge use's trim start while the vertex lies within the vertex's
    /// and the face's tolerances of the surface's point there (on the pole, a hair off it, just
    /// inside that reach), `None` beyond it (just outside, far outside), where the vertex's foot
    /// decides. The vertex is moved on the B-rep itself, along the sphere at the pole.
    #[test]
    fn a_pole_vertex_takes_its_trim_end_only_within_its_reach() {
        let mut k = Kernel::default();
        let mut b =
            crate::primitive::api_primitives::create_sphere(&mut k, Point3::ZERO, 5.0).unwrap();
        let vus: Vec<VertexuseId> = b.vertexuses().ids().collect();
        for &vu in &vus {
            // the trims, made where the primitive does not carry them
            let _ = compute_uv_point(&k, &mut b, vu, true);
        }
        let mut found = None;
        for &vu in &vus {
            if let Some(uv) = uv_on_singular_side(&k, &mut b, vu).unwrap() {
                found = Some((vu, uv));
                break;
            }
        }
        let (vu, trim_start) = found.expect("a pole vertex whose trims meet on the pole side");
        let v = vertex(&b, vu).unwrap().unwrap();
        let eu = edgeuse(&b, vu).unwrap().unwrap();
        let f = eu1::face(&b, eu).unwrap().unwrap();
        let surface = b.face(f).unwrap().surface.clone().unwrap();
        let pole = surface.evaluate_point(&k, trim_start).unwrap();
        let reach = b.vertex(v).unwrap().tolerance + face_tolerance(&b, f).unwrap();
        // along the sphere at the pole: square to the radius there
        let normal = pole / pole.length();
        let side = Vec3::new(1.0, 0.0, 0.0) - normal * normal.x;
        let side = side / side.length();
        for (d, kept) in [
            (0.0, true),
            (1e-11, true),
            (0.9 * reach, true),
            (1.1 * reach, false),
            (1000.0 * reach, false),
        ] {
            b.vertex_mut(v).unwrap().point = pole + side * d;
            let got = uv_on_singular_side(&k, &mut b, vu).unwrap();
            if kept {
                assert_eq!(got, Some(trim_start), "{d:e} off the pole, reach {reach:e}");
            } else {
                assert_eq!(got, None, "{d:e} off the pole, reach {reach:e}");
            }
        }
    }

    #[test]
    fn cancellation_status_ignored_preserves_control_errors() {
        for error in [
            SolidError::cancelled("cancelled-callee"),
            SolidError::unported("callee", "unit"),
            SolidError::FaceTrimsUnavailable {
                operation: "face-classification",
                entity: EntityRef::Face(FaceId::from_index(0)),
            },
        ] {
            assert_eq!(ignored::<()>(Err(error.clone())), Err(error));
        }
    }

    #[test]
    fn cancellation_status_ignored_status_preserves_control_errors() {
        for error in [
            SolidError::cancelled("cancelled-callee"),
            SolidError::unported("callee", "unit"),
            SolidError::FaceTrimsUnavailable {
                operation: "face-classification",
                entity: EntityRef::Face(FaceId::from_index(0)),
            },
        ] {
            assert_eq!(ignored_status::<()>(Err(error.clone())), Err(error));
        }
    }
    use crate::geom::extent1d::Extent1d;
    use crate::topology::{Edge, Edgeuse, Loopuse, Region, Shell, Vertex};

    /// A wire edge from v0 to v1: two shell edge uses and their vertex uses, plus a
    /// shell vertex use of a third vertex.
    fn wire() -> (Brep, [VertexuseId; 3], [EdgeuseId; 2]) {
        let mut b = Brep::new();
        let r = b
            .add_region_record(Region {
                in_brep: true,
                ..Region::default()
            })
            .unwrap();
        let s = b
            .add_shell_record(Shell {
                faces: Vec::new(),
                region: Some(r),
                ..Shell::default()
            })
            .unwrap();
        let v: Vec<VertexId> = (0..3)
            .map(|i| {
                b.add_vertex_record(Vertex {
                    point: Vec3::new(f64::from(i), 0.0, 0.0),
                    tolerance: ZONE_TOL_3D,
                    ..Vertex::default()
                })
                .unwrap()
            })
            .collect();
        let e = b
            .add_edge_record(Edge {
                vertices: [v[0], v[1]],
                edgeuses: vec![EdgeuseId::from_index(0), EdgeuseId::from_index(1)],
                interval: Extent1d::from_min_max(0.0, 1.0),
                tolerance: ZONE_TOL_3D,
                curve: None,
            })
            .unwrap();
        let eus: Vec<EdgeuseId> = (0..2)
            .map(|i| {
                b.add_edgeuse_record(Edgeuse {
                    edge: Some(e),
                    owner: EdgeuseOwner::Shell(Some(s)),
                    vertexuse: Some(VertexuseId::from_index(i)),
                    orientation: if i == 0 {
                        OrientType::Same
                    } else {
                        OrientType::Opposite
                    },
                    ..Edgeuse::default()
                })
                .unwrap()
            })
            .collect();
        let vus: Vec<VertexuseId> = (0..2)
            .map(|i| {
                b.add_vertexuse_record(crate::topology::Vertexuse {
                    vertex: Some(v[i]),
                    owner: VertexuseOwner::Edgeuse(Some(eus[i])),
                    ..crate::topology::Vertexuse::default()
                })
                .unwrap()
            })
            .collect();
        let svu = b
            .add_vertexuse_record(crate::topology::Vertexuse {
                vertex: Some(v[2]),
                owner: VertexuseOwner::Shell(Some(s)),
                ..crate::topology::Vertexuse::default()
            })
            .unwrap();
        b.region_mut(r).unwrap().shells.push(s);
        b.shell_mut(s).unwrap().shell_type = crate::topology::shell::ShellType::Wire;
        b.shell_mut(s).unwrap().members = crate::topology::shell::ShellMembers::Edgeuse(eus[0]);
        for (vertex, vertexuse) in v.iter().zip([vus[0], vus[1], svu]) {
            b.vertex_mut(*vertex).unwrap().vertexuses.push(vertexuse);
        }
        (b, [vus[0], vus[1], svu], [eus[0], eus[1]])
    }

    #[test]
    fn kinds_and_owners() {
        let (b, vu, eu) = wire();
        assert_eq!(vertexuse_type(&b, vu[0]).unwrap(), EDGEUSE_TYPE);
        assert_eq!(vertexuse_type(&b, vu[2]).unwrap(), SHELL_TYPE);
        assert!(is_edge_vertexuse(&b, vu[0]).unwrap());
        assert!(is_shell_vertexuse(&b, vu[2]).unwrap());
        assert_eq!(edgeuse(&b, vu[0]).unwrap(), Some(eu[0]));
        assert_eq!(edgeuse(&b, vu[2]).unwrap(), None);
        assert_eq!(faceuse(&b, vu[0]).unwrap(), None);
        assert_eq!(loopuse(&b, vu[0]).unwrap(), None);
        assert_eq!(shell(&b, vu[0]).unwrap(), Some(ShellId::from_index(0)));
        assert_eq!(shell(&b, vu[2]).unwrap(), Some(ShellId::from_index(0)));
        assert!(!is_strut_vertexuse(&b, vu[0]).unwrap());
        assert!(!has_vertex_edge_gap(&b, vu[0]).unwrap());
        assert!(!has_vertex_face_gap(&b, vu[0]).unwrap());
        assert!(!has_vertex_face_gap(&b, vu[2]).unwrap());
        assert!(edge_is_wire(&b, EdgeId::from_index(0)).unwrap());
        assert!(is_kind_of(TYPE) && is_kind_of(topo::TYPE) && !is_kind_of(16005));
        let d = crate::topology::Vertexuse::default();
        assert_eq!(d.uv_point, Point2::new(1.0e20, 1.0e20));
        assert!(!d.vertex_edge_gap.is_init() && !d.vertex_face_gap.is_init());
    }

    #[test]
    fn connections() {
        let (b, vu, eu) = wire();
        let t = |e| is_connected_to(&b, vu[0], Some(e)).unwrap();
        assert!(is_connected_to(&b, vu[0], None).unwrap());
        assert!(t(EntityRef::Vertexuse(vu[0])));
        assert!(!t(EntityRef::Vertexuse(vu[1])));
        assert!(t(EntityRef::Vertex(VertexId::from_index(0))));
        assert!(t(EntityRef::Edge(EdgeId::from_index(0))));
        assert!(t(EntityRef::Edgeuse(eu[0])));
        assert!(!t(EntityRef::Edgeuse(eu[1])));
        assert!(!t(EntityRef::Face(FaceId::from_index(0))));
        assert!(t(EntityRef::Shell(ShellId::from_index(0))));
        assert!(t(EntityRef::Region(crate::topology::RegionId::from_index(
            0
        ))));
        assert!(t(EntityRef::Brep(crate::topology::BrepId::from_index(0))));
    }

    #[test]
    fn gaps_and_null_paths() {
        let k = Kernel::default();
        let (mut b, vu, _) = wire();
        b.vertexuse_mut(vu[0]).unwrap().vertex_edge_gap.vertexuse = Some(vu[0]);
        // no curve: the cache is cleared and nothing is evaluated
        let g = calc_vertex_edge_gap(&Kernel::default(), &mut b, vu[0], true, true).unwrap();
        assert_eq!(g, Some(VertexEdgeGap::new()));
        assert!(!b.vertexuse(vu[0]).unwrap().vertex_edge_gap.is_init());
        assert_eq!(
            vertex_edge_gap(&Kernel::default(), &mut b, vu[0], true).unwrap(),
            None
        );
        assert_eq!(vertex_face_gap(&k, &mut b, vu[0], true).unwrap(), None);
        assert_eq!(
            calc_vertex_face_gap(&k, &mut b, vu[2], true, true).unwrap(),
            Some(VertexFaceGap::new())
        );
        // shell and wire vertex uses have no face: NER
        for x in [vu[0], vu[2]] {
            assert!(compute_uv_point(&k, &mut b, x, true)
                .is_err_and(|e| e.upstream_status() == Some(SM_ERR_NULL_POINTER)));
            assert!(!compute_uv_sector(&k, &mut b, x, true).unwrap().success);
            assert!(!is_on_pole(&k, &mut b, x).unwrap());
            assert!(!is_sector_missing_seam(&k, &mut b, x, true).unwrap().missing);
        }
        // a loop vertex use without loop use: upstream dereferences null
        let lvu = b
            .add_vertexuse_record(crate::topology::Vertexuse {
                vertex: Some(VertexId::from_index(2)),
                owner: VertexuseOwner::Loopuse(None),
                ..crate::topology::Vertexuse::default()
            })
            .unwrap();
        assert!(matches!(
            faceuse(&b, lvu),
            Err(SolidError::InvalidInput { .. })
        ));
        assert_eq!(shell(&b, lvu).unwrap(), None);
        let lu = b.add_loopuse_record(Loopuse::default()).unwrap();
        b.vertexuse_mut(lvu).unwrap().owner = VertexuseOwner::Loopuse(Some(lu));
        assert_eq!(faceuse(&b, lvu).unwrap(), None);
        assert_eq!(loopuse(&b, lvu).unwrap(), Some(lu));
        assert!(matches!(
            shell(&b, lvu),
            Err(SolidError::InvalidInput { .. })
        ));
    }

    #[test]
    fn notify_clears_gaps() {
        let (mut b, vu, _) = wire();
        let mut records = crate::topology::topology::NotifyRecords::new();
        let this = ObjectRef {
            type_code: TYPE,
            key: ObjectKey(7),
        };
        records.insert(this.key, Topology::new());
        let mut attrs = AttributeStore::default();
        for (op, cleared) in [
            (NotifyOperation::PreEdit, false),
            (NotifyOperation::Split, true),
        ] {
            let r = b.vertexuse_mut(vu[0]).unwrap();
            r.vertex_edge_gap.vertexuse = Some(vu[0]);
            r.vertex_face_gap.vertexuse = Some(vu[0]);
            notify(
                &mut b,
                vu[0],
                &mut records,
                &mut attrs,
                None,
                op,
                this,
                [None; 3],
            )
            .unwrap();
            let r = b.vertexuse(vu[0]).unwrap();
            assert_eq!(r.vertex_edge_gap.is_init(), !cleared);
            assert_eq!(r.vertex_face_gap.is_init(), !cleared);
        }
    }

    /// The seam classifications read a vertex use's sector without copying the B-rep
    /// (`compute_uv_sector_read_only`): wherever that answers, the answer is, to the bit,
    /// `compute_uv_sector`'s on a copy of the B-rep, as they computed it before. Every
    /// vertex use of a drilled plate (a boolean's result: planes, a cylinder and its seam),
    /// a sphere (poles), a torus (doubly periodic) and a cone (an apex), and it leaves the
    /// B-rep's surfaces as they were (what it makes on one stays on a copy, as it stayed on
    /// the B-rep's copy). Where the sector
    /// needs a global point solve (a vertex moved off its faces), which could change the
    /// B-rep, it gives up for the caller to compute it on a copy.
    #[test]
    fn read_only_uv_sector_is_the_sector_on_a_copy() {
        use crate::primitive::api_primitives::{
            create_box, create_cone, create_cylinder, create_sphere, create_torus,
        };
        let mut k = Kernel::default();
        let mut drilled = || {
            let plate =
                create_box(&mut k, Point3::new(-10.0, -10.0, 0.0), 20.0, 20.0, 5.0).unwrap();
            let hole = create_cylinder(&mut k, Point3::new(0.0, 0.0, -1.0), 3.0, 7.0).unwrap();
            crate::boolean::api_brep::boolean_difference(&mut k, plate, hole).unwrap()
        };
        let plate = drilled();
        let mut moved = drilled();
        for v in moved.vertices().ids().collect::<Vec<_>>() {
            moved.vertex_mut(v).unwrap().point.z += 0.25;
        }
        let bodies = [
            plate,
            moved,
            create_sphere(&mut k, Point3::ZERO, 5.0).unwrap(),
            create_torus(&mut k, Point3::ZERO, 8.0, 2.0).unwrap(),
            create_cone(&mut k, Point3::ZERO, 4.0, 0.0, 6.0).unwrap(),
        ];
        // Each face surface as `kind()` shows it: with the NURB a cone, sphere or torus
        // makes on first use from `&self`, once made.
        let surfaces = |b: &Brep| -> Vec<String> {
            b.faces()
                .iter()
                .map(|(_, f)| format!("{:?}", f.surface.as_ref().map(Surface::kind)))
                .collect()
        };
        let (mut answered, mut gave_up) = (0, 0);
        for b in &bodies {
            let before = surfaces(b);
            for vu in b.vertexuses().ids() {
                let mut copy = b.clone_sharing_surface_caches();
                let on_copy = compute_uv_sector(&k, &mut copy, vu, false);
                match compute_uv_sector_read_only(&k, b, vu) {
                    Ok(Some(read)) => {
                        answered += 1;
                        // Debug prints every f64 exactly (and UNDEF, signed zeros).
                        assert_eq!(
                            format!("{:?}", Ok::<_, SolidError>(read)),
                            format!("{on_copy:?}")
                        );
                    }
                    Ok(None) => gave_up += 1,
                    Err(e) => assert_eq!(Err(e), on_copy),
                }
            }
            // What the computations made on a surface stayed on its copy: the B-rep's
            // surfaces are as they were.
            assert_eq!(surfaces(b), before);
        }
        assert!(
            answered > 0 && gave_up > 0,
            "answered {answered}, gave up {gave_up}"
        );
    }

    /// The read-only sector reads its face's surface from a copy that stands for it as the
    /// face surfaces of `Brep::clone_sharing_surface_caches` do: the copy shares the
    /// surface's cache slot, and not the cell of what is made on it from `&self` (a cone's
    /// NURB), so nothing it makes reaches the B-rep. Another face's surface gives it up.
    #[test]
    fn read_only_uv_sector_reads_a_copy_of_its_face_surface() {
        use crate::primitive::api_primitives::create_cone;
        let mut k = Kernel::default();
        let b = create_cone(&mut k, Point3::ZERO, 4.0, 0.0, 6.0).unwrap();
        let mut checked = 0;
        for vu in b.vertexuses().ids() {
            let reading = Reading::for_vertexuse(&b, vu);
            let Some(f) = faceuse(&b, vu)
                .unwrap()
                .and_then(|fu| b.faceuse(fu).unwrap().face)
            else {
                continue;
            };
            let original = b.face(f).unwrap().surface.as_ref().unwrap();
            let copy = reading.surface(f).unwrap().unwrap();
            assert!(!std::ptr::eq(copy, original));
            assert!(copy.shares_cache_slot_with(original));
            assert!(!copy.shares_made_kind_with(original));
            for other in b.faces().ids().filter(|&g| g != f) {
                assert!(reading.surface(other).is_none());
            }
            checked += 1;
        }
        assert!(checked > 0);
    }

    /// The bodies of [`kept_uv_points_are_the_solved_ones`]: a box, a cylinder, a box less
    /// a cylinder and a vendored filleted boss, the same each call.
    fn uv_point_bodies(k: &mut Kernel) -> Vec<Brep> {
        use crate::boolean::api_brep::boolean_difference;
        use crate::geom::attribute::AttributeStore;
        use crate::primitive::api_primitives::{create_box, create_cylinder};
        use crate::topology::api_files::read_brep_from_file;
        use crate::topology::brep::p10::TopologyEnv;
        use crate::topology::topology::NotifyRecords;
        let corner = Point3::new(0.0, 0.0, 0.0);
        let mut out = vec![create_box(k, corner, 4.0, 4.0, 2.0).unwrap()];
        out.push(create_cylinder(k, corner, 1.5, 4.0).unwrap());
        let block = create_box(k, corner, 4.0, 4.0, 2.0).unwrap();
        let drill = create_cylinder(k, Point3::new(2.0, 2.0, -1.0), 1.0, 4.0).unwrap();
        out.push(boolean_difference(k, block, drill).unwrap());
        let bytes = { static FILE: ::std::sync::OnceLock<Vec<u8>> = ::std::sync::OnceLock::new(); FILE.get_or_init(|| ::std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/included/data/issue_2621_solidcraft_m10_filleted_boss.smb")).unwrap()).as_slice() };
        let fresh = Brep::new();
        let mut store = AttributeStore::new();
        let mut records = NotifyRecords::new();
        let key_of = |e| fresh.owner_identity(e);
        let mut env = TopologyEnv {
            all_attributes: &[],
            attributes: &mut store,
            key_of: &key_of,
            records: &mut records,
            next_key: 1 << 50,
        };
        let mut boss =
            read_brep_from_file(k, Some(bytes.to_vec()), false, false, &mut env).unwrap();
        boss.refresh_cached_topology();
        out.push(boss);
        out
    }

    /// [`UvPoints`] gives back, bit for bit, what [`compute_uv_point`] returns on the same
    /// body never asked before, for every face vertex use, making trims as the vertex check
    /// does; the second asking of each is a kept point, and a write drops every kept point.
    #[test]
    fn kept_uv_points_are_the_solved_ones() {
        let mut k = Kernel::default();
        let mut bodies = uv_point_bodies(&mut k);
        let fresh = uv_point_bodies(&mut k);
        for (b, mut fresh) in bodies.iter_mut().zip(fresh) {
            let mut points = UvPoints::default();
            let uses: Vec<VertexuseId> = b
                .vertexuses()
                .ids()
                .filter(|&vu| faceuse(b, vu).unwrap().is_some())
                .collect();
            assert!(!uses.is_empty());
            let mut solved = 0;
            for round in 0..2 {
                solved = 0;
                for &vu in &uses {
                    let got = points.solve(&k, &mut Changing(b), vu, true);
                    let want = compute_uv_point(&k, &mut fresh, vu, true);
                    let got = got.map(|p| p.map(|p| [p.x.to_bits(), p.y.to_bits()]));
                    let want = want.map(|p| Some([p.x.to_bits(), p.y.to_bits()]));
                    assert_eq!(format!("{got:?}"), format!("{want:?}"), "round {round}");
                    solved += usize::from(got.is_ok());
                }
            }
            // the first solves can make trims and surface caches (writes), so only the
            // second round is all kept points
            assert!(solved > 0);
            assert_eq!(points.kept.len(), solved);
            let vu = uses[0];
            b.vertexuse_mut(vu).unwrap();
            points.solve(&k, &mut Changing(b), vu, true).unwrap();
            assert!(points.kept.len() <= 1, "a write kept the old points");
        }
    }

    /// The full check of [`uv_point_bodies`] reports what it reported before the vertex
    /// check kept its UV points: no failure line on any of them.
    #[test]
    fn uv_point_bodies_check_as_before() {
        use crate::topology::brep::validation::{check_brep_full, CheckLevel, ValidityScope};
        let mut k = Kernel::default();
        for (i, mut b) in uv_point_bodies(&mut k).into_iter().enumerate() {
            let check =
                check_brep_full(&mut k, &mut b, CheckLevel::Level2, ValidityScope::Body).unwrap();
            assert_eq!(check.lines(), Vec::<String>::new(), "body {i}");
        }
    }
}
