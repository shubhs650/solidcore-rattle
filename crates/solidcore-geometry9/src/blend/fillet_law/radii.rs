// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A radius law from its control radii: the B-spline law (`SmBSplineFilletLaw`) whose curve
//! has the radius as its x and its own parameter as its y, the control points at the
//! Greville abscissae, so its y runs along the edge as the parameter does.
//!
//! Not upstream: the fork's C API builds the same curve for its variable fillet
//! (`law_along`). No recursion.
pub(crate) use ::solidcore_geometry3::blend::fillet_law::radii::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_law::radii::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_law::radii::*;
use crate::methods::*;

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

/// Methods of [`FilletLaw`] that need more than its own crate has.
pub trait FilletLawInGeometry9: Sized {
    fn chain_of_radii(
        k: &Kernel,
        b: &Brep,
        edges: &[EdgeId],
        start: Vec3,
        degree: usize,
        knots: &[f64],
        radii: &[f64],
    ) -> Result<Option<Vec<Self>>>;
}

impl FilletLawInGeometry9 for FilletLaw {
    /// One radius law along a tangent chain: the law of [`FilletLaw::of_radii`] running from
    /// the chain's end nearest `start` (0) to its other end (1), each edge of `edges` (of
    /// `b`, in any order) taking the part of it that its share of the chain gives, as its edge
    /// map. An edge's share is its parameter interval as the smooth sequence joins the chain's
    /// curves (each stretched so the joined curve's speed agrees where two edges meet), so the
    /// radius is one smooth function of the joined curve's parameter. An edge whose curve runs back along the chain takes the reversed law over
    /// the mirrored part, so the radius is one function of the position along the chain and
    /// agrees where two edges meet. Within an edge the position runs with its curve's
    /// parameter, as it does for a law along one edge. The laws come in the order of `edges`.
    ///
    /// `None` when `edges` are not one open chain (each edge's two vertices distinct, the
    /// edges joined end to end, no vertex on more than two of them, two ends) or an edge is
    /// no longer than the zone tolerance or stops at an end.
    ///
    /// # Errors
    /// Those of [`FilletLaw::of_radii`], of the edges' vertices and curves, and of the
    /// curves' lengths and derivatives.
    fn chain_of_radii(
        k: &Kernel,
        b: &Brep,
        edges: &[EdgeId],
        start: Vec3,
        degree: usize,
        knots: &[f64],
        radii: &[f64],
    ) -> Result<Option<Vec<Self>>> {
        let Some(path) = chain_path(b, edges, start)? else {
            return Ok(None);
        };
        // each edge's share of the chain, in the chain's order: its parameter interval as the
        // smooth sequence joins it (`CreateSmoothEdgeSequence`), stretched so the joined
        // curve's speed agrees where two edges meet, so the law is one function of the
        // joined curve's parameter and as smooth along it as its own curve
        let mut lengths = Vec::new();
        let (mut stretch, mut exit_speed) = (1.0, None);
        for &(i, reversed) in &path {
            let Some(&e) = edges.get(i) else {
                return Ok(None);
            };
            let curve =
                b.edge(e)?.curve.as_ref().ok_or_else(|| {
                    SolidError::invalid_input(OP_CHAIN, "an edge without a curve")
                })?;
            let interval = topo_edge::interval(b, e)?;
            let length = curve.length(k, &interval, EFF_ZERO)?;
            if !(length.is_finite() && length > k.tolerances.zone_tol_3d) {
                return Ok(None);
            }
            let speed = |t: f64| -> Result<f64> {
                Ok(curve
                    .evaluate(k, t, 1, false, true)?
                    .get(1)
                    .copied()
                    .map_or(0.0, Vec3::length))
            };
            let (lo, hi) = (speed(interval.min())?, speed(interval.max())?);
            let (entry, exit) = if reversed { (hi, lo) } else { (lo, hi) };
            if !(entry.is_finite() && exit.is_finite() && entry > EFF_ZERO && exit > EFF_ZERO) {
                return Ok(None);
            }
            if let Some(before) = exit_speed {
                stretch *= entry / before;
            }
            exit_speed = Some(exit);
            let share = interval.length() * stretch;
            if !(share.is_finite() && share > 0.0) {
                return Ok(None);
            }
            lengths.push(share);
        }
        let total: f64 = lengths.iter().sum();
        if !(total.is_finite() && total > 0.0) {
            return Err(SolidError::invalid_input(
                OP_CHAIN,
                "chain parameter total is not finite and positive",
            ));
        }
        let mut laws: Vec<Option<Self>> = vec![None; edges.len()];
        let mut run = 0.0;
        for (n, (&(i, reversed), &length)) in path.iter().zip(&lengths).enumerate() {
            let from = run / total;
            run += length;
            // the chain's far end is 1 exactly
            let to = if n + 1 == path.len() {
                1.0
            } else {
                run / total
            };
            let mut law = Self::of_radii(degree, knots, radii, reversed)?;
            law.edge_map = chain_law_map(from, to, reversed)?;
            if let Some(slot) = laws.get_mut(i) {
                *slot = Some(law);
            }
        }
        Ok(laws.into_iter().collect())
    }
}
