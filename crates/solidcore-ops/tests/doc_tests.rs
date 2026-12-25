// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The examples in the crate's documentation, which Rattle doesn't run by itself.

#[test]
fn offset_line_1087() {
    use solidcore_ops::make_box;
    use solidcore_ops::offset::{local_events, EventKind, Motion};
    let b = make_box([0.0; 3], [10.0, 10.0, 15.0]).unwrap();
    let order = b.to_record().unwrap().1;
    // the top is the face whose centroid is at z = 15
    let top = (0..order.faces.len())
        .find(|&f| b.face_centroid(&order, f, 1e-8).unwrap().centroid[2] == 15.0)
        .unwrap();
    let down = Motion { translate: [0.0, 0.0, -20.0], origin: [0.0; 3], axis: [0.0, 0.0, 1.0], angle: 0.0 };
    let found = local_events(&b, &order, &[top], down).unwrap();
    // three quarters of the way down the four side edges shrink to points, and so each side
    // closes to an edge (its top edge meets its bottom edge)
    let edges = found.events.iter().filter(|e| matches!(e.kind, EventKind::EdgeVanishes { .. }));
    let sides = found.events.iter().filter(|e| matches!(e.kind, EventKind::FaceToEdge { .. }));
    assert_eq!((edges.count(), sides.count()), (4, 4));
    assert!(found.events.iter().all(|e| e.t[0] <= 0.75 && 0.75 <= e.t[1]));
}

#[test]
fn provenance_line_57() {
    use solidcore_ops::provenance::{id, Provenance, FIRST_ID};
    #[derive(Clone, PartialEq, Debug)]
    struct Mine;
    impl Provenance for Mine {
        const ID: u64 = FIRST_ID;
        fn split(&self, _: Option<&Self>) -> Option<Self> { None }
        fn merge(&self, _: Option<&Self>) -> Option<Self> { None }
        fn coincident(&self, _: Option<&Self>) -> Option<Self> { None }
    }
    assert_eq!(id::<Mine>(), FIRST_ID);
}

#[test]
#[should_panic]
fn provenance_line_70() {
    use solidcore_ops::provenance::{id, Provenance, FIRST_ID};
    #[derive(Clone, PartialEq, Debug)]
    struct Kernels;
    impl Provenance for Kernels {
        const ID: u64 = FIRST_ID - 1;
        fn split(&self, _: Option<&Self>) -> Option<Self> { None }
        fn merge(&self, _: Option<&Self>) -> Option<Self> { None }
        fn coincident(&self, _: Option<&Self>) -> Option<Self> { None }
    }
    let _ = id::<Kernels>();
}

#[test]
fn stitch_line_515() {
    use solidcore_ops::boolean::{boolean, BooleanOp};
    use solidcore_ops::stitch::{merge_faces_with, KeptEdges, MergeOptions};
    use solidcore_ops::make_box;
    let a = make_box([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]).unwrap();
    let b = make_box([1.0, 0.0, 0.0], [1.0, 1.0, 1.0]).unwrap();
    let joined = boolean(a, b, BooleanOp::Union).unwrap().unwrap();
    let merged = merge_faces_with(joined, KeptEdges::Native(&[]), MergeOptions::default())
        .unwrap()
        .unwrap();
    assert_eq!(merged.counts().unwrap(), [6, 12, 8]);
}

#[test]
fn surface_intersection_line_15() {
    fn example() -> ::std::result::Result<(), impl ::std::fmt::Debug> {
    use solidcore_ops::surface_intersection::{intersect, Method, Patch, PatchSpec};
    let (x, y, z) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    let plane = PatchSpec::Plane { origin: [0.0; 3], xaxis: x, yaxis: y, u: [-2.0, 2.0], v: [-2.0, 2.0] };
    let ball = PatchSpec::Sphere {
        center: [0.0; 3],
        xaxis: x,
        yaxis: z,
        radius: 1.0,
        lon_deg: [0.0, 360.0],
        lat_deg: [-90.0, 90.0],
    };
    let (plane, ball) = (Patch::new(&plane)?, Patch::new(&ball)?);
    assert_eq!(plane.domain(), [-2.0, 2.0, -2.0, 2.0]);
    // a plane through the centre meets the sphere in its equator
    let found = intersect(&plane, &ball, Method::Global, Some(1e-6))?;
    assert!(!found.curves.is_empty());
    Ok::<(), solidcore_ops::Error>(())
    }
    example().unwrap();
}

#[test]
fn sweep_line_1690() {
    fn example() -> ::std::result::Result<(), impl ::std::fmt::Debug> {
    use solidcore_ops::body::Contract;
    use solidcore_ops::sweep::{curve_sweep, Curve, SweepFrame};
    let line = |a: [f64; 2], b: [f64; 2]| Curve::Line { start: [a[0], a[1], 0.0], end: [b[0], b[1], 0.0] };
    let corner = |c: [f64; 2], r: [f64; 3]| Curve::Arc {
        center: [c[0], c[1], 0.0], axis: [0.0, 0.0, 1.0], reference: r, radius: 8.0,
        start: 0.0, end: std::f64::consts::FRAC_PI_2,
    };
    let path = vec![
        line([0.0, -20.0], [22.0, -20.0]), corner([22.0, -12.0], [0.0, -1.0, 0.0]),
        line([30.0, -12.0], [30.0, 12.0]), corner([22.0, 12.0], [1.0, 0.0, 0.0]),
        line([22.0, 20.0], [-22.0, 20.0]), corner([-22.0, 12.0], [0.0, 1.0, 0.0]),
        line([-30.0, 12.0], [-30.0, -12.0]), corner([-22.0, -12.0], [-1.0, 0.0, 0.0]),
        line([-22.0, -20.0], [0.0, -20.0]),
    ];
    // a rectangle square to the path where it starts, (0, -20, 0)
    let rect = |w: f64, h: f64| {
        let p = [[0.0, -20.0 - w, -h], [0.0, -20.0 + w, -h], [0.0, -20.0 + w, h], [0.0, -20.0 - w, h]];
        (0..4).map(|i| Curve::Line { start: p[i], end: p[(i + 1) % 4] }).collect::<Vec<_>>()
    };
    let sweep = |p: &[Curve]| curve_sweep(p, &path, SweepFrame::Follow, true, Contract::Closed);
    let (holed, _placed) = sweep(&[rect(2.0, 1.0), rect(1.0, 0.5)].concat())?;
    let (outer, _) = sweep(&rect(2.0, 1.0))?;
    let (hole, _) = sweep(&rect(1.0, 0.5))?;
    let (h, o, i) = (holed.volume(1e-8)?, outer.volume(1e-8)?, hole.volume(1e-8)?);
    assert!((h - (o - i)).abs() < 1e-6 * o, "{h} = {o} - {i}");
    Ok::<(), solidcore_ops::Error>(())
    }
    example().unwrap();
}

#[test]
fn sweep_line_3927() {
    fn example() -> ::std::result::Result<(), impl ::std::fmt::Debug> {
    use solidcore_ops::sweep::{screw_sweep_with, Curve, ScrewSweepOptions, ScrewWalls};
    // a square thread 1 x 1 from radius 5 to 6, two turns of pitch 2: its inner and outer
    // walls are cylinders, which come in half turns
    let corners = [[5.0, 0.0, 0.0], [6.0, 0.0, 0.0], [6.0, 0.0, 1.0], [5.0, 0.0, 1.0]];
    let profile: Vec<Curve> = (0..4)
        .map(|i| Curve::Line { start: corners[i], end: corners[(i + 1) % 4] })
        .collect();
    let thread = |walls| {
        let options = ScrewSweepOptions { law: None, tolerance: 1e-5, walls };
        screw_sweep_with(&profile, [0.0; 3], [0.0, 0.0, 1.0], 2.0, 2.0, &options)
    };
    // four half turns of four walls, and two caps
    assert_eq!(thread(ScrewWalls::Pieces)?.counts()?[0], 18);
    // the flanks run on as one face each; the cylinders keep their half turns
    assert_eq!(thread(ScrewWalls::Joined)?.counts()?[0], 12);
    Ok::<(), solidcore_ops::Error>(())
    }
    example().unwrap();
}
