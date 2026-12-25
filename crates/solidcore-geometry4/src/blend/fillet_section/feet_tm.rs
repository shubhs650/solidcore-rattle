// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::feet_tm` has in this crate, besides all that the crates below have under this name.


use super::certificate::{inverse4, Enclosure, GnLaw, NurbsCurve, SpanAt};
use super::form::binom;
use super::interval::{cmax, round_down, round_up, Ivl};
use super::series::{Ser, Trunc, VSer, MAX_S, V3};
use super::shared_profile::StationRule;
use super::station::{
    ders_basis_flat, gn_jacobian_ref, gn_linearize_ref, gn_top_jets, knot, span, GnIncremental,
    GnSystem, Nurbs, Partials,
};
use super::taylor_model::TmN;
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionProof};
use crate::error::{Result, SolidError};
use crate::geom::krawczyk::{contraction_in, plus_c_times, radii_in, start_minus_y};

/// The number of coefficients of the feet's Taylor models (degree one less): enough that a
/// piece's truncation, `(delta / rho)^N` of the feet's size for a radius of convergence
/// rho, is far below the bounds the certificate takes from them, and few enough that the
/// series' many products stay cheap. Measured on `issue_2406` r1 (#14405, goldens profile):
/// 3, 4 and 6 coefficients took 3.47, 3.44 and 4.24 s.
pub const FEET_TM_N: usize = 4;

/// A Taylor model of the feet's enclosure.
pub type Ft = TmN<FEET_TM_N>;

pub const IZ: Ivl = Ivl::new(0.0, 0.0);
