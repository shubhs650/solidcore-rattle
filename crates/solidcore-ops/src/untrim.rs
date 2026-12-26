// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `untrim` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops4::untrim::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::curve::curve::Curve;
use solidcore::error::native_failure;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::tol::USE_DEFAULT;
use solidcore::geom::vector3d::Point3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::surface::surface::{Surface, SurfaceKind};
use solidcore::topology::brep::p2::{copy_source_ref, CopyNotifyState};
use solidcore::topology::brep::p3::{
    brep_copy_mapped, delete_face, new_brep, with_kernel_callbacks, DeleteFaceOptions,
};
use solidcore::topology::brep::p5::{make_edge_in_face, EdgeInFace};
use solidcore::topology::brep::p7::copy_faces_from;
use solidcore::topology::brep::p9::make_vertex_loop;
use solidcore::topology::brep::sheet::{closed_whole, face_on};
use solidcore::topology::edgeuse::p1 as eu_p1;
use solidcore::topology::face::{p1 as face_p1, p2 as face_p2};
use solidcore::topology::loopuse::{loop_edges, loop_loopuses, loop_uv_span, notify_ref};
use solidcore::topology::topology_traverser::Marks;
use solidcore::topology::{edge, Brep, EdgeId, FaceId, LoopId};
use solidcore::EntityRef;
use solidcore_convert::brep::Order;

use crate::body::{copy_attributes, copy_attributes_within, upward, Body};
use crate::error::status;
use crate::session::run_on;
use crate::split::copies_of;
use crate::{Error, Result};

#[cfg(test)]
pub mod tests;
