// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::station` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::station::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::station::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_section::station::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::station::*;
pub(crate) use ::solidcore_geometry8::blend::fillet_section::station::*;

use std::borrow::Cow;
use std::sync::Arc;

use super::interval::Ivl;
use super::series::{inv_sqrt_scalar, GnScalar, InvSqrtSeries, Ser, Trunc, VSer, MAX_K, MAX_S, V3};
use super::shared_profile::StationRule;
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::{NurbCell, SurfParamType};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
pub(crate) use crate::nurbs::curve_enclosure::{ders_basis_flat, knot, span, Mat};
pub(crate) use crate::nurbs::curve_enclosure::{ders_basis_into, MAX_STACK_DEG};
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOW;
use crate::nurbs::nurbs_crv::MAX_DERIV;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::{Surface, SurfaceKind};

/// `sm_GnSolveStation`: the station at leader parameter `s`: the feet solved by Newton
/// from the seeds (u1, v1, u2, v2), then their series in `(sigma, eps)` up to `tr`, order by
/// order with the station's Jacobian.
///
/// # Errors
///
/// `SM_ERR` when Newton does not converge in 50 steps ("the feet of a station did not
/// converge"), the system is singular, or an evaluation fails.
#[allow(clippy::too_many_arguments)]
pub fn gn_solve_station(
    k: &Kernel,
    faces: [&Surface; 2],
    leader: &BSplineCurve,
    s: f64,
    seed: [f64; 4],
    r: [f64; 2],
    side: [f64; 2],
    tr: Trunc,
    tol: f64,
) -> Result<GnStation> {
    gn_solve_station_counted(k, faces, leader, s, seed, r, side, tr, tol, None).0
}

/// [`gn_solve_station`] with the fork's `pR` (a radius law as a series in sigma, 014f66f)
/// and the Newton steps taken, which are counted even where the solve fails.
#[allow(clippy::too_many_arguments)]
pub fn gn_solve_station_counted(
    k: &Kernel,
    faces: [&Surface; 2],
    leader: &BSplineCurve,
    s: f64,
    seed: [f64; 4],
    r: [f64; 2],
    side: [f64; 2],
    tr: Trunc,
    tol: f64,
    law: Option<&Ser<f64>>,
) -> (Result<GnStation>, u32) {
    let opts = StationOptions {
        law,
        ..StationOptions::default()
    };
    let (st, steps) = gn_solve_station_with(k, faces, leader, s, seed, r, side, tr, tol, opts);
    (st.map(|(st, _)| st), steps)
}
