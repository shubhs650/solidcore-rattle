// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! An example in the crate's documentation that must not compile.

#[test]
fn develop_rigid_line_48() {
    use solidcore_develop::develop::rigid::Rigid2;
    use solidcore_kernel::math::Vec2;
    let scaled = Rigid2 { cos: 2.0, sin: 0.0, shift: Vec2::ZERO };
}
