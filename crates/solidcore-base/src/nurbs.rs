// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! NURBS basis functions, knot vectors, and B-spline/NURBS curve and surface
//! evaluation, refinement, fitting and approximation.
//!
//! Upstream: `source/SMLib/{inc,src}/NL_*` (the "NLib" layer: `NL_BasisBasic`,
//! `NL_BasisAdv`, `NL_CrvBasic`, `NL_SrfBasic`, `NL_CrvFit`, ...) and the
//! `SmNurbs*` / `SmBSpline*` wrappers. Units are listed in the port's unit plan.

pub mod b_spline_surface;
#[cfg_attr(target_feature = "sse2", path = "nurbs/math.rustc.rs")]
pub mod math;
