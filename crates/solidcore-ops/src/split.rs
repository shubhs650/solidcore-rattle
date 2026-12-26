// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `split` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::split::*;
pub use ::solidcore_ops2::split::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::HashSet;

use solidcore::boolean::api_brep::boolean_with_options;
use solidcore::boolean::merge::MergeOptions;
use solidcore::geom::a_object::BooleanOperation;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::object::ObjectRef;
use solidcore::geom::tol::approx_tol3d;
use solidcore::kernel::Kernel;
use solidcore::query::brep::BrepFaceServices;
use solidcore::query::face::p1::calculate_bounding_box;
use solidcore::surface::from_parameters::from_parameters;
use solidcore::surface::plane::Plane;
use solidcore::surface::surface::p2::TsectCurveType;
use solidcore::surface::surface::{Surface, SurfaceKind};
use solidcore::topology::brep::p1 as brep_p1;
use solidcore::topology::brep::p10::merge_curves_on_surface_through_surface;
use solidcore::topology::brep::p2::{is_manifold_solid, is_sheet};
use solidcore::topology::brep::p3::{brep_copy, brep_copy_mapped, with_kernel_callbacks};
use solidcore::topology::brep::p9::{orient_sheet_surfaces, OrientSheetNote};
use solidcore::topology::brep::planar_section::face_plane_section_curves;
use solidcore::topology::brep::sheet::sheet_on;
use solidcore::topology::brep_cache::CacheObject;
use solidcore::topology::edge::{is_embedded, NotifyEnv};
use solidcore::topology::face::p2 as face_p2;
use solidcore::topology::proto_topology::p1::CopyBrepMap;
use solidcore::topology::{Brep, EdgeId, FaceId, NamingScheme};
use solidcore::EntityRef;
use solidcore::SolidError;
use solidcore_convert::brep::Order;
use solidcore_record::brep::Surface as RecordSurface;

use crate::body::Body;
use crate::error::status;
use crate::session::run_on;
use crate::{Error, Result};

/// Why a face tool's side can't be continued ([`Reached::Refused`]).
pub use solidcore::surface::reach::NotContinued;

#[cfg(test)]
pub mod tests;
