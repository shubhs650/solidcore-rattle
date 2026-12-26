// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::bspline_coincide` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::surface::bspline_coincide::*;
pub(crate) use ::solidcore_geometry2::surface::bspline_coincide::*;

pub mod extrusion;

use cad_geom::interval::{next_down, next_up, norm3_upper, Ivl};

use crate::nurbs::math::NOW;
use crate::nurbs::srf_basic::Surface as NurbSurface;

pub(crate) use exact_rat::cubic_at_least;
use exact_rat::ExactRat;
use exact_verify::{
    clamped_corner_intervals, dihedral_corner_mismatch, exact_bezier_identical_exact,
    exact_certify_with_map, exact_structural_full_coincidence, raw_dihedral_fp_mismatch,
    raw_map_has_point_mismatch, ExactAffineMap, ExactCertData, ExactNet, RawBSplineNet, RawPoles,
    MAX_RAW_WITNESS_KNOTS, MAX_RAW_WITNESS_KNOTS_BOOLEAN,
};
