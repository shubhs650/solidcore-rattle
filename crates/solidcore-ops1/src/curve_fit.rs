// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve_fit` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::curve::from_parameters::{from_parameters, record_of as kernel_record, EdgeCurve};
use solidcore::error::nurbs::NurbsFailure;
use solidcore::geom::tol::{context_zone_tol_3d, SmallTopoType};
use solidcore::kernel::Kernel;
use solidcore::nurbs::crv_deviation::{certified_distance, interpolation_bound};
use solidcore::nurbs::crv_fit::end_directions::{interp_end_directions, square_to_plane};
use solidcore::nurbs::crv_fit::p1::{approx_knots, param_values, DerivEnd, ParamMethod};
use solidcore::nurbs::crv_fit::p2::interp;
use solidcore::nurbs::crv_fit::p3::{approx_closed_conditions, interp_high_derivs};
use solidcore::nurbs::crv_fit::within::refit_within;
use solidcore::nurbs::geom::Interval;
use solidcore::nurbs::knots::{clamped_uniform, periodic_uniform, KnotVector, Side, MAX_DEGREE};
use solidcore::topology::edge::create_trimmed_nurbs_curve;
use solidcore::{SolidError, Vec3};
use solidcore_record::brep::{check_curve, Budget, Curve, Invalid, Natural, MAX_SPLINE_DEGREE};

use crate::body::Body;
use crate::curve_knots::{nurb_of, record_of};
use crate::order::{self, Order};
use crate::session::{read_body, run, Answer};
use crate::sweep::{coord_ok, CURVE_MAX_POINTS};
use crate::{Error, Result};

pub use solidcore_record::curve_query::FitSplineBounds;

impl Answer for FitSplineBounds {}
