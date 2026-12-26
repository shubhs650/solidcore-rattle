// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::read` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry4::prism::read::*;
pub(crate) use ::solidcore_geometry5::prism::read::*;
pub(crate) use ::solidcore_geometry6::prism::read::*;
pub(crate) use ::solidcore_geometry10::prism::read::*;
 // NaN-refusing tests, kept as written

use crate::math::det;
use std::f64::consts::{PI, TAU};

use super::profile::{cross2, derivative, halves, point_of, product, Seg2, H2};
use super::profile::{height, to_local, MAX_BEZIER_DEGREE};
use crate::curve::curve::{Curve, CurveKind};
use crate::eval::Frame;
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec2};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{NOW, NOZ};
use crate::topology::{edge, Brep, EdgeId};

/// How far [`planar_edges`] lets a piece it reads as a line or an arc lie from the edge's curve,
/// so how far a piece's ends may lie from the edge's vertices: ten times the larger of 1e-9 and
/// 1e-7 of the body's size. `None` for a body without edges.
#[must_use]
pub fn planar_edges_tolerance(b: &Brep) -> Option<f64> {
    super::measure::body_size(b).map(|size| (size * 1e-7).max(1e-9) * 10.0)
}

/// Edges `edges` of `b`, each run forward, in `frame`'s coordinates exactly
/// ([`planar_curves`], to [`planar_edges_tolerance`]). Splines and ellipses can also project
/// between nonparallel planes. `None` for an edge that cannot be read exactly or is not there.
/// Each edge has its own work budget; the edges' big nets share the one [`NET_WORK`], spent in
/// the order of `edges`, so the result does not depend on anything but that order. An edge whose
/// net finds it spent is `None`, as an edge not read exactly is.
#[must_use]
pub fn planar_edges(
    k: &Kernel,
    b: &Brep,
    frame: &Frame,
    edges: &[EdgeId],
) -> Vec<Option<Vec<PlanarPiece>>> {
    let Some(tol) = planar_edges_tolerance(b) else {
        return vec![None; edges.len()];
    };
    let mut nets = NET_WORK;
    edges
        .iter()
        .map(|e| {
            let mut work = 262_144usize;
            edge_run(b, *e, true)
                .and_then(|run| planar_curves_within(k, &run, frame, tol, &mut work, &mut nets))
        })
        .collect()
}
