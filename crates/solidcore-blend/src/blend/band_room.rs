// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::band_room` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::band_room::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_executive::FilletLaw;
use crate::blend::round_room::{refused, RoundRefusal};
use crate::curve::curve::{Curve, CurveKind};
use crate::geom::certified::{unit, unit_error, unit_error_of, Bounded, Verdict};
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::surface::implicit::{lies_on, Implicit};
use crate::surface::surface::SurfaceKind;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::{edge, face, EdgeId, FaceId, VertexId};
use crate::{Brep, Kernel, Result, SolidError};

#[cfg(test)]
#[path = "band_room_tests.rs"]
pub mod tests;
