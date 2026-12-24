// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::form` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]
#![allow(clippy::type_complexity)]


use crate::math::det;
use crate::math::Vec3;
use cad_geom::forms::{self, arcs, arcs_between, on_quarter_line, params, quarter_of, quarters};
use std::f64::consts::{FRAC_PI_2, TAU};

pub use cad_geom::forms::{angle, param};
