// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::measure` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

 // NaN-refusing tests, kept as written

use crate::math::det;
use std::collections::BTreeSet;
use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};

use super::profile::{axes, cross2, height, to_local, to_world, Loop2, Region2, Seg2};
use super::read::{edge_run, planar_pieces, Run};
use crate::eval::Frame;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec2};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::NOW;
use crate::query::api_queries::{brep_is_manifold_solid, face_get_boundary_loops, get_faces};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::{face::p2 as face_p2, Brep, EdgeId, FaceId};

/// Whether face `f`'s outward side is its surface's natural normal's: its outer use
/// ([`face_p2::outer_faceuse`]) is its upward use (on the normal's side).
pub fn outward_is_natural(b: &Brep, f: FaceId) -> Option<bool> {
    let up = face_p2::upward_faceuse(b, f).ok()??;
    let outer = face_p2::outer_faceuse(b, f).ok()??;
    Some(outer == up)
}
