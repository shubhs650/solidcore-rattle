// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::touching_rails` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use super::invalid;
use super::FilletObject;
use crate::blend::fillet_geom::p1::{FilletEdgeType, FilletGeomId, FilletGeomType};
use crate::curve::curve::Curve;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::topology::{EdgeId, FaceId};

/// The pieces a rail running from `ends[0]` to `ends[1]` (each a parameter and its point) is
/// split into at the touches `at` (parameters in order, with their points): a touch within
/// `one_point` of the last split, of the rail's start or of its end is not split at, so no
/// piece is shorter than the stitch keeps (#35676), and one touch found twice splits once.
pub fn pieces_between(ends: [(f64, Point3); 2], at: &[(f64, Point3)], one_point: f64) -> Vec<Extent1d> {
    let [(mut from, mut last), (end, end_point)] = ends;
    let mut pieces = Vec::new();
    for &(t, p) in at {
        if p.distance(last) <= one_point
            || p.distance(end_point) <= one_point
            || t.partial_cmp(&from) != Some(core::cmp::Ordering::Greater)
            || t.partial_cmp(&end) != Some(core::cmp::Ordering::Less)
        {
            continue;
        }
        pieces.push(Extent1d::from_min_max(from, t));
        from = t;
        last = p;
    }
    pieces.push(Extent1d::from_min_max(from, end));
    pieces
}

/// The parameter of `p`'s foot on `curve`, `p` within `tol` of it (an end of another rail that
/// meets this one).
///
/// # Errors
///
/// [`crate::SolidError::InvalidInput`] where the point drops on no point of the curve within
/// `tol`: the meeting the curve intersection found there says it lies on the curve; those of
/// the drop.
pub fn foot(k: &Kernel, curve: &Curve, p: Point3, tol: f64) -> Result<f64> {
    let dropped = curve.drop_point(
        k,
        &curve.natural_interval(),
        p,
        None,
        tol,
        None,
        crate::geom::global_solver::SolverOperation::Minimize,
    )?;
    if !dropped.success || curve.evaluate_point(k, dropped.parameter)?.distance(p) > 2.0 * tol {
        return Err(invalid(
            "a rail's end at a touch does not drop onto the other rail",
        ));
    }
    Ok(dropped.parameter)
}

/// One rail of a blend on its original face, for the touch test.
pub struct TouchRail {
    pub geom: FilletGeomId,
    pub rail: EdgeId,
    pub face: FaceId,
    pub curve: Curve,
    /// A box holding the curve, where its control points give one (the convex hull).
    pub hull: Option<Extent3d>,
    /// The points that end the rail (one for a closed rail).
    pub ends: Vec<Point3>,
}
