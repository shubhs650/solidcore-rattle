// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The examples in the crate's documentation, which Rattle doesn't run by itself.

#[test]
fn values_line_309() {
    use cad_geom::Aabb3;
    use cad_values::Vec3;
    let b = Aabb3 { min: Vec3::ZERO, max: Vec3::new(1.0, 1.0, 1.0) };
    assert_eq!(b.distance_to(Vec3::new(0.5, 0.5, 1.0)), 0.0);
    assert_eq!(b.distance_to(Vec3::new(4.0, 5.0, 0.5)), 5.0);
    assert_eq!(Aabb3::EMPTY.distance_to(Vec3::ZERO), f64::INFINITY);
}

#[test]
fn values_line_322() {
    use cad_geom::Aabb3;
    use cad_values::Vec3;
    let a = Aabb3 { min: Vec3::ZERO, max: Vec3::new(1.0, 1.0, 1.0) };
    let b = Aabb3 { min: Vec3::new(4.0, 5.0, 0.5), max: Vec3::new(6.0, 6.0, 2.0) };
    assert_eq!(a.distance_to_box(&b), 5.0);
    assert_eq!(a.distance_to_box(&a), 0.0);
}
