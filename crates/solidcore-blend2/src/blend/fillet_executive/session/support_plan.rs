// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::support_plan` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::tangent_rollover::Inputs;
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover_at;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3};
use crate::query::brep::LazyBrep;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::topology::face::p2 as face2;
use crate::topology::face::p4 as face_p4;
use crate::topology::{edge, Brep, EdgeId, FaceId, VertexId};

/// The sine of the angle below which two directions count as parallel.
pub const DIR_TOL: f64 = 1.0e-9;

/// A ball position: its centre, its feet on the solver's two sides, the direction of the
/// spine there (toward the planned end) and how far along the spine it lies from the middle
/// of the solver's edge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Section {
    pub centre: Point3,
    pub feet: [Point3; 2],
    pub normal: Vec3,
    pub station: f64,
}

/// A curve of centres: `origin + dir t`, or `origin + a cos t + b sin t`.
#[derive(Debug, Clone, Copy)]
pub enum Locus {
    Line { origin: Point3, dir: Vec3 },
    Trig { origin: Point3, a: Vec3, b: Vec3 },
}

/// The part of `v` square to the unit `axis`.
pub fn across(v: Vec3, axis: Vec3) -> Vec3 {
    v - axis * v.dot(axis)
}
