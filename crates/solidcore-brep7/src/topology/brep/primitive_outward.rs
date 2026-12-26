// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::primitive_outward` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::topology::brep::primitive_outward::*;

use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::{as_b_spline, Nurbs};
use crate::kernel::Kernel;
use crate::mass::integrator::properties::region_material;
use crate::math::Point3;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, EdgeId, FaceId};
use crate::Result;

/// Whether the closed body `b`, built by the kernel's constructor for `t`, is a valid solid
/// facing out: the validity check and no unsure region as [`super::is_valid_and_outward`] runs
/// them, then the volume's sign by [`certify`] in place of the enclosure. `false` where any
/// test fails, the certificate's included: then nothing is proved and the full proof runs.
///
/// # Errors
///
/// Those of the manifold test, the validity check and the unsure-region test (as
/// [`super::is_outward_solid`]'s); those of reading the faces' NURBS forms and pcurves.
pub fn is_outward_primitive(k: &mut Kernel, b: &mut Brep, t: &Template) -> Result<bool> {
    if !super::p2::is_manifold_solid(b)? {
        return Ok(false);
    }
    let c = super::validation::check_brep(k, b, super::validation::CheckLevel::Level0)?;
    if !c.pointers.is_passed() || c.assert_valid != Some(true) {
        return Ok(false);
    }
    crate::mass::integrator::properties::no_unsure_region(b)?;
    certify(k, b, t)
}
