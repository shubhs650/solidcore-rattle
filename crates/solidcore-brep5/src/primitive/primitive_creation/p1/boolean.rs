// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p1::boolean` has in this crate, besides all that the crates below have under this name.


use super::primitives::Boolean2d;
use crate::boolean::merge::p4::BooleanKernels;
use crate::boolean::merge::p4::ManifoldIntersector;
use crate::boolean::merge::p4::ManifoldNotificationKeys;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::AttributeStore;
use crate::geom::context::{Context, MarkLock, MetadataRelay};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::brep::p9::CurveIdentity;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{Brep, EdgeId, FaceId};

pub const OP: &str = "primitive::boolean_2d";
/// A coincident faceuse's face: a faceuse is made with its face, and the radial search
/// returns the faceuse of an edgeuse around the shared edge.
pub const FACEUSE_FACE: &str = "the radial search's coincident faceuse has no face, though a faceuse is made with its face and the search returns the faceuse of an edgeuse around the shared edge";
/// The covering face's surface: the covering face is the first face, whose surface
/// `boolean_2d` read before calling [`finish`], or the face this loop built on a surface.
pub const COVERING_SURFACE: &str = "the covering face has no surface, though it is the first face, whose surface boolean_2d read, or a face this loop built on a surface";
