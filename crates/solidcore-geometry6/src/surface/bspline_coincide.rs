// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::bspline_coincide` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::surface::bspline_coincide::*;
pub(crate) use ::solidcore_geometry2::surface::bspline_coincide::*;
pub(crate) use ::solidcore_geometry4::surface::bspline_coincide::*;

pub mod extrusion;

use cad_geom::interval::{next_down, next_up, norm3_upper, Ivl};

use crate::nurbs::math::NOW;
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::surface::offset_definition::OffsetDefinition;
use crate::surface::procedural_blend::BlendRef;
use crate::surface::surface::Surface;

pub(crate) use exact_rat::cubic_at_least;
use exact_rat::ExactRat;
use exact_verify::{
    clamped_corner_intervals, dihedral_corner_mismatch, exact_bezier_identical_exact,
    exact_certify_with_map, exact_structural_full_coincidence, raw_dihedral_fp_mismatch,
    raw_map_has_point_mismatch, ExactAffineMap, ExactCertData, ExactNet, RawBSplineNet, RawPoles,
    MAX_RAW_WITNESS_KNOTS, MAX_RAW_WITNESS_KNOTS_BOOLEAN,
};

/// Whether `surface` is an exact B-spline control-net definition (never a fitted or uncertified
/// procedural approximation whose control net may deviate from its true surface definition).
#[must_use]
pub fn is_exact_bspline_definition(surface: &Surface) -> bool {
    !surface.net_is_fitted()
        && !surface
            .offset_definition()
            .is_some_and(OffsetDefinition::is_uncertified)
        && !matches!(
            surface.procedural_blend(),
            Some(BlendRef::Procedural(pb)) if pb.is_uncertified()
        )
        && !surface.kept_sweep().is_some_and(|sw| sw.bound() != 0.0)
}
