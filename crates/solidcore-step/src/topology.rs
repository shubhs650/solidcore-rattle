// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_step1::topology::*;
pub use ::solidcore_step2::topology::*;
pub use ::solidcore_step3::topology::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::vec::Vec3Geom as _;
use std::cell::OnceCell;
use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;

pub use crate::assembly::Solid;
use crate::assembly::{
    Assembly, Bound, EdgeB, Kind, MAX_SPLINE_DEGREE, MAX_SPLINE_POINTS, MAX_TOLERANCE, VERTEX_GAP_MARGIN, index, reverse, spline_curve,
    spline_surface, transposed, unsupported, v3,
};
use crate::kernel::{CurveEval, SurfaceEval};
use solidcore_ops::pcurve::{KernelTrims, TrimFace, Trims};
use solidcore_record::Vec3;
use solidcore_record::brep::{self, Brep, Curve as BCurve, Curve2, Frame, Natural, Surface as BSurface, Vertex};

use crate::geom::{BSplineCurve, BSplineSurface, Curve, P3, Placement, Transform, cross, dot, norm, scale, sub};
use crate::p21::{Entity, Exchange, Param};
use crate::read::{R, Reader};
use crate::units;
use solidcore::math::det;

pub mod swept;

#[cfg(test)]
#[path = "topology_tests.rs"]
pub mod tests;
