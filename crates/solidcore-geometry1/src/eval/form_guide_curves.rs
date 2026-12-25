// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::form_guide_curves` has in this crate, besides all that the crates below have under this name.


use super::{form, geometry::Curve, pcurve::insert_guide_knot};
/// Maximum spline degree admitted to native Form guide extraction.
pub const MAX_DEGREE: usize = 32;
