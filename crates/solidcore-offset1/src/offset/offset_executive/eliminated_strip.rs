// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::eliminated_strip` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use super::consumed::{plane, Plane};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::query::api_queries::{brep_bounding_box, edge_bounding_box};
use crate::surface::implicit::{lies_on, off_surface_bound, AnalyticSupport, Implicit};
use crate::topology::edge;
use crate::topology::edgeuse::{p1 as eu, p2 as eu2, p3 as eu3};
use crate::topology::face::{p2 as face2, p4 as face4};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId};
use solidcore_kernel::eval::ray_tensor::{curve_value, Interval};

/// The face beyond edge use `u` of face `p`, where its edge lies on `p` and that one other
/// face only.
pub fn neighbour(b: &Brep, p: FaceId, u: EdgeuseId) -> Result<Option<(EdgeId, FaceId)>> {
    let Some(e) = eu::edge(b, u)? else {
        return Ok(None);
    };
    let faces = edge::faces(b, e, None)?;
    let [f, g] = faces.as_slice() else {
        return Ok(None);
    };
    let n = if *f == p { *g } else { *f };
    Ok((n != p && (*f == p || *g == p)).then_some((e, n)))
}
