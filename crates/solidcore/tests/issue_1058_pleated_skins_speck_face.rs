// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! tangency-labs/solidcore#1058 (WR-306): SolidCraft rig booleans/4623 joins two crossing
//! pleated loft skins, and SMLib's check refuses the result: edges and vertices with a
//! tolerance of 1.73 mm against 0.01. Where two pleat creases pass about 1e-5 apart, both
//! ends of a short intersection curve fall in one proto vertex; `SmProtoEdge::Resolve`
//! keeps it, a speck face is split off holding a 15 mm intersection edge, and
//! `RadialSectorClassify` drops that edge's trim 0.86 mm off the face. Before #16735 the
//! volume integrator leaked through that gap, and union + intersection lost 18.8 mm^3 of
//! the skins; it now closes tolerant edges' gaps. `resolve_proto_edge` now makes such a
//! curve the vertex when a certified hull of it lies within the vertex definition's
//! tolerance (the fork's "an intersection curve inside one vertex is that vertex, not a
//! closed edge on it", bounded by the vertex's tolerance instead of the capture distance).
//!
//! The operands are the rig's recipe, as in `issue_1480_pleated_loft_union_edge_ends.rs`:
//! each skin is a capped ruled loft minus a slightly larger one, copied into its own key
//! domain before each boolean.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
 // test helpers

use solidcore::boolean::api_brep as sm;
use solidcore::curve::curve::Curve;
use solidcore::curve::line::Line;
use solidcore::geom::a_object::BooleanOperation;
use solidcore::geom::attribute::AttributeStore;
use solidcore::geom::attribute::ObjectKey;
use solidcore::geom::object::ObjectRef;
use solidcore::kernel::{Kernel, KernelOptions};
use solidcore::mass::integrator::properties::{brep_volume, PropertyAttributes};
use solidcore::math::Point3;
use solidcore::topology::brep::validation::{check_brep, CheckLevel};
use solidcore::topology::brep::{p2, p3};
use solidcore::topology::Brep;
use solidcore::EntityRef;

// The eight closed 48-point star outlines of tangency-labs/solidcore#1480 (SolidCraft's rig recipe
// booleans/4623-join-crossing-pleated-loft-skins): (z, points).
const CONELO: (f64, [[f64; 2]; 48]) = (-1.0, [
    [115.7949, 0.0],
    [112.5082, 14.812],
    [111.8493, 29.9699],
    [104.8409, 43.4265],
    [100.2813, 57.8974],
    [90.0289, 69.0816],
    [81.8793, 81.8793],
    [69.0816, 90.0289],
    [57.8974, 100.2813],
    [43.4265, 104.8409],
    [29.9699, 111.8493],
    [14.812, 112.5082],
    [0.0, 115.7949],
    [-14.812, 112.5082],
    [-29.9699, 111.8493],
    [-43.4265, 104.8409],
    [-57.8974, 100.2813],
    [-69.0816, 90.0289],
    [-81.8793, 81.8793],
    [-90.0289, 69.0816],
    [-100.2813, 57.8974],
    [-104.8409, 43.4265],
    [-111.8493, 29.9699],
    [-112.5082, 14.812],
    [-115.7949, 0.0],
    [-112.5082, -14.812],
    [-111.8493, -29.9699],
    [-104.8409, -43.4265],
    [-100.2813, -57.8974],
    [-90.0289, -69.0816],
    [-81.8793, -81.8793],
    [-69.0816, -90.0289],
    [-57.8974, -100.2813],
    [-43.4265, -104.8409],
    [-29.9699, -111.8493],
    [-14.812, -112.5082],
    [-0.0, -115.7949],
    [14.812, -112.5082],
    [29.9699, -111.8493],
    [43.4265, -104.8409],
    [57.8974, -100.2813],
    [69.0816, -90.0289],
    [81.8793, -81.8793],
    [90.0289, -69.0816],
    [100.2813, -57.8974],
    [104.8409, -43.4265],
    [111.8493, -29.9699],
    [112.5082, -14.812],
]);
const CONEHI: (f64, [[f64; 2]; 48]) = (88.3, [
    [14.39, 0.0],
    [13.9816, 1.8407],
    [13.8997, 3.7244],
    [13.0287, 5.3967],
    [12.4621, 7.195],
    [11.188, 8.5849],
    [10.1753, 10.1753],
    [8.5849, 11.188],
    [7.195, 12.4621],
    [5.3967, 13.0287],
    [3.7244, 13.8997],
    [1.8407, 13.9816],
    [0.0, 14.39],
    [-1.8407, 13.9816],
    [-3.7244, 13.8997],
    [-5.3967, 13.0287],
    [-7.195, 12.4621],
    [-8.5849, 11.188],
    [-10.1753, 10.1753],
    [-11.188, 8.5849],
    [-12.4621, 7.195],
    [-13.0287, 5.3967],
    [-13.8997, 3.7244],
    [-13.9816, 1.8407],
    [-14.39, 0.0],
    [-13.9816, -1.8407],
    [-13.8997, -3.7244],
    [-13.0287, -5.3967],
    [-12.4621, -7.195],
    [-11.188, -8.5849],
    [-10.1753, -10.1753],
    [-8.5849, -11.188],
    [-7.195, -12.4621],
    [-5.3967, -13.0287],
    [-3.7244, -13.8997],
    [-1.8407, -13.9816],
    [-0.0, -14.39],
    [1.8407, -13.9816],
    [3.7244, -13.8997],
    [5.3967, -13.0287],
    [7.195, -12.4621],
    [8.5849, -11.188],
    [10.1753, -10.1753],
    [11.188, -8.5849],
    [12.4621, -7.195],
    [13.0287, -5.3967],
    [13.8997, -3.7244],
    [13.9816, -1.8407],
]);
const CONEINLO: (f64, [[f64; 2]; 48]) = (-2.0, [
    [115.8304, 0.0],
    [112.5209, 14.8137],
    [111.8836, 29.9791],
    [104.8528, 43.4314],
    [100.3121, 57.9152],
    [90.0391, 69.0894],
    [81.9045, 81.9045],
    [69.0894, 90.0391],
    [57.9152, 100.3121],
    [43.4314, 104.8528],
    [29.9791, 111.8836],
    [14.8137, 112.5209],
    [0.0, 115.8304],
    [-14.8137, 112.5209],
    [-29.9791, 111.8836],
    [-43.4314, 104.8528],
    [-57.9152, 100.3121],
    [-69.0894, 90.0391],
    [-81.9045, 81.9045],
    [-90.0391, 69.0894],
    [-100.3121, 57.9152],
    [-104.8528, 43.4314],
    [-111.8836, 29.9791],
    [-112.5209, 14.8137],
    [-115.8304, 0.0],
    [-112.5209, -14.8137],
    [-111.8836, -29.9791],
    [-104.8528, -43.4314],
    [-100.3121, -57.9152],
    [-90.0391, -69.0894],
    [-81.9045, -81.9045],
    [-69.0894, -90.0391],
    [-57.9152, -100.3121],
    [-43.4314, -104.8528],
    [-29.9791, -111.8836],
    [-14.8137, -112.5209],
    [-0.0, -115.8304],
    [14.8137, -112.5209],
    [29.9791, -111.8836],
    [43.4314, -104.8528],
    [57.9152, -100.3121],
    [69.0894, -90.0391],
    [81.9045, -81.9045],
    [90.0391, -69.0894],
    [100.3121, -57.9152],
    [104.8528, -43.4314],
    [111.8836, -29.9791],
    [112.5209, -14.8137],
]);
const CONEINHI: (f64, [[f64; 2]; 48]) = (89.3, [
    [12.1544, 0.0],
    [11.7876, 1.5519],
    [11.7403, 3.1458],
    [10.9843, 4.5499],
    [10.5261, 6.0772],
    [9.4325, 7.2378],
    [8.5945, 8.5945],
    [7.2378, 9.4325],
    [6.0772, 10.5261],
    [4.5499, 10.9843],
    [3.1458, 11.7403],
    [1.5519, 11.7876],
    [0.0, 12.1544],
    [-1.5519, 11.7876],
    [-3.1458, 11.7403],
    [-4.5499, 10.9843],
    [-6.0772, 10.5261],
    [-7.2378, 9.4325],
    [-8.5945, 8.5945],
    [-9.4325, 7.2378],
    [-10.5261, 6.0772],
    [-10.9843, 4.5499],
    [-11.7403, 3.1458],
    [-11.7876, 1.5519],
    [-12.1544, 0.0],
    [-11.7876, -1.5519],
    [-11.7403, -3.1458],
    [-10.9843, -4.5499],
    [-10.5261, -6.0772],
    [-9.4325, -7.2378],
    [-8.5945, -8.5945],
    [-7.2378, -9.4325],
    [-6.0772, -10.5261],
    [-4.5499, -10.9843],
    [-3.1458, -11.7403],
    [-1.5519, -11.7876],
    [-0.0, -12.1544],
    [1.5519, -11.7876],
    [3.1458, -11.7403],
    [4.5499, -10.9843],
    [6.0772, -10.5261],
    [7.2378, -9.4325],
    [8.5945, -8.5945],
    [9.4325, -7.2378],
    [10.5261, -6.0772],
    [10.9843, -4.5499],
    [11.7403, -3.1458],
    [11.7876, -1.5519],
]);
const LIPLO: (f64, [[f64; 2]; 48]) = (-1.0, [
    [114.4444, 0.0],
    [111.196, 14.6392],
    [110.5448, 29.6204],
    [103.6182, 42.9201],
    [99.1118, 57.2222],
    [88.979, 68.276],
    [80.9244, 80.9244],
    [68.276, 88.979],
    [57.2222, 99.1118],
    [42.9201, 103.6182],
    [29.6204, 110.5448],
    [14.6392, 111.196],
    [0.0, 114.4444],
    [-14.6392, 111.196],
    [-29.6204, 110.5448],
    [-42.9201, 103.6182],
    [-57.2222, 99.1118],
    [-68.276, 88.979],
    [-80.9244, 80.9244],
    [-88.979, 68.276],
    [-99.1118, 57.2222],
    [-103.6182, 42.9201],
    [-110.5448, 29.6204],
    [-111.196, 14.6392],
    [-114.4444, 0.0],
    [-111.196, -14.6392],
    [-110.5448, -29.6204],
    [-103.6182, -42.9201],
    [-99.1118, -57.2222],
    [-88.979, -68.276],
    [-80.9244, -80.9244],
    [-68.276, -88.979],
    [-57.2222, -99.1118],
    [-42.9201, -103.6182],
    [-29.6204, -110.5448],
    [-14.6392, -111.196],
    [-0.0, -114.4444],
    [14.6392, -111.196],
    [29.6204, -110.5448],
    [42.9201, -103.6182],
    [57.2222, -99.1118],
    [68.276, -88.979],
    [80.9244, -80.9244],
    [88.979, -68.276],
    [99.1118, -57.2222],
    [103.6182, -42.9201],
    [110.5448, -29.6204],
    [111.196, -14.6392],
]);
const LIPHI: (f64, [[f64; 2]; 48]) = (6.0, [
    [120.0, 0.0],
    [116.5939, 15.3499],
    [115.9111, 31.0583],
    [108.6482, 45.0036],
    [103.923, 60.0],
    [93.2984, 71.5903],
    [84.8528, 84.8528],
    [71.5903, 93.2984],
    [60.0, 103.923],
    [45.0036, 108.6482],
    [31.0583, 115.9111],
    [15.3499, 116.5939],
    [0.0, 120.0],
    [-15.3499, 116.5939],
    [-31.0583, 115.9111],
    [-45.0036, 108.6482],
    [-60.0, 103.923],
    [-71.5903, 93.2984],
    [-84.8528, 84.8528],
    [-93.2984, 71.5903],
    [-103.923, 60.0],
    [-108.6482, 45.0036],
    [-115.9111, 31.0583],
    [-116.5939, 15.3499],
    [-120.0, 0.0],
    [-116.5939, -15.3499],
    [-115.9111, -31.0583],
    [-108.6482, -45.0036],
    [-103.923, -60.0],
    [-93.2984, -71.5903],
    [-84.8528, -84.8528],
    [-71.5903, -93.2984],
    [-60.0, -103.923],
    [-45.0036, -108.6482],
    [-31.0583, -115.9111],
    [-15.3499, -116.5939],
    [-0.0, -120.0],
    [15.3499, -116.5939],
    [31.0583, -115.9111],
    [45.0036, -108.6482],
    [60.0, -103.923],
    [71.5903, -93.2984],
    [84.8528, -84.8528],
    [93.2984, -71.5903],
    [103.923, -60.0],
    [108.6482, -45.0036],
    [115.9111, -31.0583],
    [116.5939, -15.3499],
]);
const LIPINLO: (f64, [[f64; 2]; 48]) = (-2.0, [
    [112.5508, 0.0],
    [109.3343, 14.3941],
    [108.7157, 29.1303],
    [101.8834, 42.2015],
    [97.4718, 56.2754],
    [87.4892, 67.1329],
    [79.5854, 79.5854],
    [67.1329, 87.4892],
    [56.2754, 97.4718],
    [42.2015, 101.8834],
    [29.1303, 108.7157],
    [14.3941, 109.3343],
    [0.0, 112.5508],
    [-14.3941, 109.3343],
    [-29.1303, 108.7157],
    [-42.2015, 101.8834],
    [-56.2754, 97.4718],
    [-67.1329, 87.4892],
    [-79.5854, 79.5854],
    [-87.4892, 67.1329],
    [-97.4718, 56.2754],
    [-101.8834, 42.2015],
    [-108.7157, 29.1303],
    [-109.3343, 14.3941],
    [-112.5508, 0.0],
    [-109.3343, -14.3941],
    [-108.7157, -29.1303],
    [-101.8834, -42.2015],
    [-97.4718, -56.2754],
    [-87.4892, -67.1329],
    [-79.5854, -79.5854],
    [-67.1329, -87.4892],
    [-56.2754, -97.4718],
    [-42.2015, -101.8834],
    [-29.1303, -108.7157],
    [-14.3941, -109.3343],
    [-0.0, -112.5508],
    [14.3941, -109.3343],
    [29.1303, -108.7157],
    [42.2015, -101.8834],
    [56.2754, -97.4718],
    [67.1329, -87.4892],
    [79.5854, -79.5854],
    [87.4892, -67.1329],
    [97.4718, -56.2754],
    [101.8834, -42.2015],
    [108.7157, -29.1303],
    [109.3343, -14.3941],
]);
const LIPINHI: (f64, [[f64; 2]; 48]) = (7.0, [
    [119.6937, 0.0],
    [116.2745, 15.3078],
    [115.6152, 30.979],
    [108.3505, 44.8803],
    [103.6577, 59.8468],
    [93.0427, 71.3942],
    [84.6362, 84.6362],
    [71.3942, 93.0427],
    [59.8468, 103.6577],
    [44.8803, 108.3505],
    [30.979, 115.6152],
    [15.3078, 116.2745],
    [0.0, 119.6937],
    [-15.3078, 116.2745],
    [-30.979, 115.6152],
    [-44.8803, 108.3505],
    [-59.8468, 103.6577],
    [-71.3942, 93.0427],
    [-84.6362, 84.6362],
    [-93.0427, 71.3942],
    [-103.6577, 59.8468],
    [-108.3505, 44.8803],
    [-115.6152, 30.979],
    [-116.2745, 15.3078],
    [-119.6937, 0.0],
    [-116.2745, -15.3078],
    [-115.6152, -30.979],
    [-108.3505, -44.8803],
    [-103.6577, -59.8468],
    [-93.0427, -71.3942],
    [-84.6362, -84.6362],
    [-71.3942, -93.0427],
    [-59.8468, -103.6577],
    [-44.8803, -108.3505],
    [-30.979, -115.6152],
    [-15.3078, -116.2745],
    [-0.0, -119.6937],
    [15.3078, -116.2745],
    [30.979, -115.6152],
    [44.8803, -108.3505],
    [59.8468, -103.6577],
    [71.3942, -93.0427],
    [84.6362, -84.6362],
    [93.0427, -71.3942],
    [103.6577, -59.8468],
    [108.3505, -44.8803],
    [115.6152, -30.979],
    [116.2745, -15.3078],
]);


type Outline = (f64, [[f64; 2]; 48]);

fn named(entity: EntityRef, domain: u64) -> ObjectRef {
    let r = p3::topology_ref(0, entity);
    ObjectRef {
        type_code: r.type_code,
        key: ObjectKey(domain + r.type_code as u64 * 1_000_000 + (r.key.0 & 0xffff_ffff)),
    }
}

/// `api_brep_copy` into key domain `n`, as SolidCraft copies boolean operands.
fn copy_of(k: &mut Kernel, b: &Brep, n: u64) -> Brep {
    let target = move |e| named(e, n * 100_000_000);
    let mut state = p2::ArenaNotifyState::new(&Brep::new());
    let mut env = state.env(None);
    env.key_of = &target;
    p3::api_brep_copy(k, &mut env, Some(b), &|e| named(e, 0)).unwrap()
}

/// The closed outline's line segments at its height.
fn section(o: &Outline) -> Vec<Curve> {
    let (z, pts) = o;
    (0..pts.len())
        .map(|i| {
            let a = pts[i];
            let b = pts[(i + 1) % pts.len()];
            let l = Line::create_line_segment(
                3,
                Point3::new(a[0], a[1], *z),
                Point3::new(b[0], b[1], *z),
                None,
            )
            .unwrap();
            Curve::from(l)
        })
        .collect()
}

/// A capped degree-1 skin between two outlines.
fn loft(k: &mut Kernel, lo: &Outline, hi: &Outline) -> Brep {
    let mut curves = section(lo);
    curves.extend(section(hi));
    let refs: Vec<Option<&Curve>> = curves.iter().map(Some).collect();
    solidcore::sweep::api_surfaces::create_skin_primitive(k, &[48, 48], &refs, 1, true)
        .unwrap()
        .brep
}

fn boolean(k: &mut Kernel, a: &Brep, b: &Brep, op: BooleanOperation) -> Brep {
    let ca = copy_of(k, a, 1);
    let cb = copy_of(k, b, 2);
    sm::boolean(k, ca, cb, op).unwrap().result
}

fn volume(k: &Kernel, b: &mut Brep) -> f64 {
    let store = AttributeStore::default();
    let attrs = PropertyAttributes {
        store: &store,
        key_of: &|_| ObjectKey(0),
    };
    brep_volume(k, b, 1e-8, &attrs).unwrap()
}

/// The union's worst vertex and edge tolerances, and how far union + intersection falls
/// short of the two skins' volumes (relative to their sum).
fn join() -> (f64, f64, f64) {
    let mut k = Kernel::new(&KernelOptions::default());
    let k = &mut k;
    let outer = loft(k, &CONELO, &CONEHI);
    let inner = loft(k, &CONEINLO, &CONEINHI);
    let mut cone = boolean(k, &outer, &inner, BooleanOperation::Difference);
    let outer = loft(k, &LIPLO, &LIPHI);
    let inner = loft(k, &LIPINLO, &LIPINHI);
    let mut lip = boolean(k, &outer, &inner, BooleanOperation::Difference);
    let mut union = boolean(k, &cone, &lip, BooleanOperation::Union);
    let mut common = boolean(k, &cone, &lip, BooleanOperation::Intersection);
    assert!(p2::is_manifold_solid(&union).unwrap());
    let check = check_brep(k, &mut union, CheckLevel::Level2).unwrap();
    assert_eq!(check.failure_count(), 0, "{:?}", check.lines());
    let worst_vertex = union
        .vertex_list()
        .iter()
        .map(|&v| union.vertex(v).unwrap().tolerance)
        .fold(0.0, f64::max);
    let worst_edge = union
        .edge_list()
        .iter()
        .map(|&e| union.edge(e).unwrap().tolerance)
        .fold(0.0, f64::max);
    let skins = volume(k, &mut cone) + volume(k, &mut lip);
    let lost = (skins - volume(k, &mut union) - volume(k, &mut common)) / skins;
    (worst_vertex, worst_edge, lost)
}

/// The union passes the level-2 check, every tolerance stays under 1e-4 (the creases' near
/// miss is about 1.6e-5; upstream's were 1.73 mm), and union + intersection is the two
/// skins' volumes.
#[test]
fn issue_1058_join_keeps_its_tolerances_with_the_fix() {
    let (vertex, edge, lost) = join();
    assert!(vertex < 1e-4 && edge < 1e-4, "{vertex:e} {edge:e}");
    assert!(lost.abs() < 1e-6, "{lost:e}");
}
