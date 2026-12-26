// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::trim_extend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::topology::brep::trim_extend::*;
pub(crate) use ::solidcore_brep5::topology::brep::trim_extend::*;
pub(crate) use ::solidcore_brep6::topology::brep::trim_extend::*;
pub(crate) use ::solidcore_brep7::topology::brep::trim_extend::*;

pub mod corner;
pub(crate) mod curved {
    pub(crate) use ::solidcore_brep5::topology::brep::trim_extend::curved::*;
    pub(crate) use ::solidcore_brep7::topology::brep::trim_extend::curved::*;
}

use std::collections::BTreeMap;

use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{native_failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::USE_DEFAULT;
use crate::intersect::api_intersectors::intersect_curves;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::primitive::api_curves::create_line_segment;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::brep::p3::new_brep;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep::validation::{check_brep_with_keys, CheckLevel};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::loopuse::{self, notify_ref};
use crate::topology::{Brep, EdgeId, FaceId};
use crate::EntityRef;
