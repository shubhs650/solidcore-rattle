// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid::edge` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep2::topology::brep::validation::assert_valid::edge::*;
pub use ::solidcore_brep3::topology::brep::validation::assert_valid::edge::*;

use crate::math::det;
use std::collections::{BTreeMap, BTreeSet};

use super::{base, class, curves, geometry_key, seams, Cx};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{EntityRef, Result};
use crate::geom::assert_array::{AssertArray, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::{is_zero, ScaledZero, ANG_TOL_DEG, ZONE_TOL_3D};
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, EFF_ZERO, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p3::{DerivedOverrides, EdgeEnds};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::validation::EDGE_CURVE_SPACE;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::{
    edge as tedge, vertexuse as tvu, Brep, EdgeId, EdgeuseId, EdgeuseOwner, LoopuseId, ShellId,
};

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::boolean::api_brep::boolean_difference;
    use crate::primitive::api_primitives::{create_box, create_cylinder};

    /// The edges whose faces are tangent at both ends ([`edge_ends`], WR-668).
    fn tangent_edges(k: &Kernel, b: &Brep) -> (usize, usize) {
        let ids: Vec<EdgeId> = b.edges().ids().collect();
        let mut tangent = 0;
        for &e in &ids {
            let ends = edge_ends(k, b, e).unwrap();
            let [s, t] = &ends.faces_tangent;
            if *s.as_ref().unwrap() && *t.as_ref().unwrap() {
                tangent += 1;
            }
        }
        (tangent, ids.len())
    }

    /// WR-668's edge context: a box's faces meet at right angles at every edge end;
    /// a box minus a cylinder resting on its face x = 20 (WR-540's shape) keeps the
    /// tangency as an edge whose faces (the plane's and the cylinder's) are tangent
    /// at both ends.
    #[test]
    fn wr_668_edge_ends_read_the_faces_tangency() {
        let mut k = Kernel::default();
        let block = create_box(&mut k, Point3::new(20.0, 5.0, 5.0), 15.0, 15.0, 27.5).unwrap();
        assert_eq!(tangent_edges(&k, &block), (0, 12));
        let block = create_box(&mut k, Point3::new(20.0, 5.0, 5.0), 15.0, 15.0, 27.5).unwrap();
        let pin = create_cylinder(&mut k, Point3::new(25.0, 12.5, 22.5), 5.0, 25.0).unwrap();
        let cut = boolean_difference(&mut k, block, pin).unwrap();
        let (tangent, _) = tangent_edges(&k, &cut);
        assert!(tangent >= 1, "{tangent}");
    }

    /// The bodies of [`kept_binormals_are_the_evaluated_ones`]: a box, a cylinder, a box
    /// less a cylinder resting on its face (WR-540's tangent edges) and a vendored filleted
    /// boss, the same each call.
    fn binormal_bodies(k: &mut Kernel) -> Vec<Brep> {
        let corner = Point3::new(20.0, 5.0, 5.0);
        let mut out = vec![create_box(k, corner, 15.0, 15.0, 27.5).unwrap()];
        out.push(create_cylinder(k, Point3::new(0.0, 0.0, 0.0), 1.5, 4.0).unwrap());
        let cut = create_box(k, corner, 15.0, 15.0, 27.5).unwrap();
        let pin = create_cylinder(k, Point3::new(25.0, 12.5, 22.5), 5.0, 25.0).unwrap();
        out.push(boolean_difference(k, cut, pin).unwrap());
        out.push(filleted_boss(k));
        out
    }

    /// The vendored `tests/data/issue_2621_solidcraft_m10_filleted_boss.smb`: a boss with
    /// a filleted rim.
    fn filleted_boss(k: &mut Kernel) -> Brep {
        use crate::geom::attribute::AttributeStore;
        use crate::topology::api_files::read_brep_from_file;
        use crate::topology::brep::p10::TopologyEnv;
        use crate::topology::topology::NotifyRecords;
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
        let mut b = read_brep_from_file(k, Some(bytes.to_vec()), false, false, &mut env).unwrap();
        b.refresh_cached_topology();
        b
    }

    /// The full check of [`binormal_bodies`] reports what it reported before the edge
    /// check kept its binormals: no failure line on any of them.
    #[test]
    fn binormal_bodies_check_as_before() {
        use crate::topology::brep::validation::{check_brep_full, CheckLevel, ValidityScope};
        let mut k = Kernel::default();
        for (i, mut b) in binormal_bodies(&mut k).into_iter().enumerate() {
            let check =
                check_brep_full(&mut k, &mut b, CheckLevel::Level2, ValidityScope::Body).unwrap();
            assert_eq!(check.lines(), Vec::<String>::new(), "body {i}");
        }
    }

    /// Where the walk's step into a face round WR-540's tangent edge can't be taken, its
    /// direction is read from the face's exact bend ([`bent_direction`]). Box
    /// (20, 5, 5)-(35, 20, 32.5) less a z cylinder about (25, 12.5) of radius r = 5: the box
    /// faces are planes, which do not bend, so they give no bent direction (bend 0 goes to the
    /// point step); the cylinder bends 1/r about every line edge on it
    /// (and not about the circles, along its rulings). Stepping s = 0.1 along a ray tangent to
    /// the circle and dropping the point radially onto it lands at angle atan(s/r) round the
    /// axis, so the chord from the edge point turns by atan(s/r)/2 = s/(2r) - (s/r)^3/6 + ...
    /// from the ray, while the second-order reading turns by s/(2r): they differ by
    /// (s/r)^3/6 = 1.3e-6 rad, and the test allows 2e-6. Every use reads one of the two, and
    /// the line edges on the cylinder (the tangency among them) read the turning one, whose
    /// cross product with the ray has length sin(s/(2r)).
    #[test]
    fn wr_540_step_reads_the_exact_bend() {
        let mut k = Kernel::default();
        let block = create_box(&mut k, Point3::new(20.0, 5.0, 5.0), 15.0, 15.0, 27.5).unwrap();
        let pin = create_cylinder(&mut k, Point3::new(25.0, 12.5, 22.5), 5.0, 25.0).unwrap();
        let mut b = boolean_difference(&mut k, block, pin).unwrap();
        let (r, s) = (5.0, 0.1);
        let axis = |p: Point3| Point3::new(25.0, 12.5, p.z);
        let options = BinormalOptions::default();
        let mut turning = 0;
        for eu in b.edgeuses().ids().collect::<Vec<_>>() {
            if !eu1::is_loop_edgeuse(&b, eu).unwrap() {
                continue;
            }
            let e = b.edgeuse(eu).unwrap().edge.unwrap();
            let t = b.edge(e).unwrap().interval.evaluate(0.456);
            let eval = evaluate_binormal(&k, &mut b, eu, t, true, &options).unwrap();
            let Some(dir) = bent_direction(&k, &b, eu, &eval, s).unwrap() else {
                continue;
            };
            let ray = eval.binormal.unitize().unwrap();
            if (dir - ray).length() <= 1e-15 {
                continue;
            }
            // the cylinder, about a line edge: the stepped point dropped onto it
            let p = eval.point;
            let out = p + s * ray - axis(p);
            let landed = axis(p) + out * (r / out.length());
            let chord = (landed - p).unitize().unwrap();
            let off = dir.cross(chord).length();
            assert!(off <= 2e-6, "use {eu:?}: {off}");
            let turn = dir.cross(ray).length();
            assert!(
                (turn - det::sin(s / (2.0 * r))).abs() <= 1e-12,
                "use {eu:?}: {turn}"
            );
            turning += 1;
        }
        assert!(turning >= 2, "{turning}");
    }

    /// [`Binormals`] gives back, bit for bit, what `evaluate_binormal` returns on the same
    /// body never asked before; the second asking of every loop edge use is a kept value,
    /// and a write to the B-rep drops every kept value.
    #[test]
    fn kept_binormals_are_the_evaluated_ones() {
        let mut k = Kernel::default();
        let mut bodies = binormal_bodies(&mut k);
        let fresh = binormal_bodies(&mut k);
        let options = BinormalOptions::default();
        for (b, mut fresh) in bodies.iter_mut().zip(fresh) {
            let mut memo = Binormals::default();
            let mut uses = Vec::new();
            for eu in b.edgeuses().ids().collect::<Vec<_>>() {
                if !eu1::is_loop_edgeuse(b, eu).unwrap() {
                    continue;
                }
                let e = b.edgeuse(eu).unwrap().edge.unwrap();
                uses.push((eu, b.edge(e).unwrap().interval.evaluate(0.456)));
            }
            assert!(!uses.is_empty());
            for round in 0..2 {
                for &(eu, t) in &uses {
                    let got = memo.eval(&k, b, eu, t);
                    let want = evaluate_binormal(&k, &mut fresh, eu, t, true, &options);
                    assert_eq!(format!("{got:?}"), format!("{want:?}"), "round {round}");
                    let bits = |v: crate::math::Vec3| [v.x, v.y, v.z].map(f64::to_bits);
                    let (got, want) = (got.unwrap(), want.unwrap());
                    assert_eq!(bits(got.binormal), bits(want.binormal));
                    assert_eq!(bits(got.tangent), bits(want.tangent));
                    assert_eq!(bits(got.face_normal), bits(want.face_normal));
                    assert_eq!(bits(got.point), bits(want.point));
                }
            }
            // the first evaluation on a face can build its surface's cache (a write), so
            // only the second round is all kept values
            assert_eq!(memo.kept.len(), uses.len());
            let (eu, t) = uses[0];
            b.edgeuse_mut(eu).unwrap();
            memo.eval(&k, b, eu, t).unwrap();
            assert_eq!(memo.kept.len(), 1, "a write kept the old values");
        }
    }
}
