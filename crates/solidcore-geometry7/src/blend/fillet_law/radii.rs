// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_law::radii` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::blend::fillet_law::radii::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_law::radii::*;

use super::{FilletLaw, FilletLawKind};
use crate::geom::extent1d::Extent1d;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::crv_nurb::greville_abscissa;
use crate::topology::edge as topo_edge;
use crate::topology::vertex as topo_vertex;
use crate::topology::{Brep, EdgeId, VertexId};
use crate::{Result, SolidError, Vec3};

/// The edges of `edges` (of `b`) as one open chain from its end nearest `start`: each edge's
/// index in `edges` and whether its curve runs back along the chain (from its end vertex).
/// `None` for edges that are not one open chain.
pub fn chain_path(b: &Brep, edges: &[EdgeId], start: Vec3) -> Result<Option<Vec<(usize, bool)>>> {
    let mut ends = Vec::new();
    for (n, &e) in edges.iter().enumerate() {
        if edges.get(..n).is_some_and(|before| before.contains(&e)) {
            return Ok(None);
        }
        let (Some(s), Some(t)) = topo_edge::start_end_vertices(b, e)? else {
            return Ok(None);
        };
        if s == t {
            return Ok(None);
        }
        ends.push([s, t]);
    }
    // each vertex with the number of the edges' ends on it
    let mut counts: Vec<(VertexId, usize)> = Vec::new();
    for &v in ends.iter().flatten() {
        match counts.iter_mut().find(|(w, _)| *w == v) {
            Some((_, c)) => *c += 1,
            None => counts.push((v, 1)),
        }
    }
    if counts.iter().any(|&(_, c)| c > 2) {
        return Ok(None);
    }
    let open: Vec<VertexId> = counts
        .iter()
        .filter(|&&(_, c)| c == 1)
        .map(|&(v, _)| v)
        .collect();
    let [a, z] = open[..] else {
        return Ok(None);
    };
    let near = |v: VertexId| -> Result<f64> { Ok(topo_vertex::point(b, v)?.distance(start)) };
    let mut at = if near(z)? < near(a)? { z } else { a };
    let mut used = vec![false; edges.len()];
    let mut path = Vec::new();
    while path.len() < edges.len() {
        let Some((i, &[s, t])) = ends
            .iter()
            .enumerate()
            .find(|&(i, [s, t])| !used.get(i).copied().unwrap_or(true) && (*s == at || *t == at))
        else {
            return Ok(None);
        };
        let reversed = t == at;
        at = if reversed { s } else { t };
        if let Some(u) = used.get_mut(i) {
            *u = true;
        }
        path.push((i, reversed));
    }
    Ok(Some(path))
}
