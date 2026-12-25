// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! An example in the crate's documentation that must not compile.

#[test]
fn rigid_line_21() {
    use cad_geom::rigid::Rigid2;
    use cad_values::Vec2;
    let scaled = Rigid2 { cos: 2.0, sin: 0.0, shift: Vec2::ZERO };
}
