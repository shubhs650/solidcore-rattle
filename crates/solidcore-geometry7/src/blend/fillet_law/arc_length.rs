// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_law::arc_length` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::blend::fillet_law::arc_length::*;

use super::{FilletLaw, FilletLawKind};
use crate::curve::curve::{Curve, CurveKind};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::{Result, Vec3};

/// The map from an edge's parameter to the parameter that runs in proportion to its arc
/// length (see the module).
#[derive(Debug, Clone, PartialEq)]
pub struct ArcLengthMap {
    /// The edge interval the map keeps fixed.
    pub interval: Extent1d,
    /// The table, ascending in `t` (at least two nodes).
    pub nodes: Vec<Node>,
    /// The table's first node.
    pub first: Node,
    /// The table's last node.
    pub last: Node,
    /// `s(t0)`.
    pub s0: f64,
    /// `(t1 - t0) / (s(t1) - s(t0))`.
    pub scale: f64,
}

impl ArcLengthMap {

    /// The edge interval the map keeps fixed.
    #[must_use]
    pub const fn interval(&self) -> Extent1d {
        self.interval
    }

    /// `s(t)`, `s'(t)` and `s''(t)` from the table (at a node, from its right).
    pub fn arc(&self, t: f64) -> (f64, f64, f64) {
        self.arc_side(t, false)
    }

    /// `s(t)`, `s'(t)` and `s''(t)` from the table, at a node from its left (`from_left`)
    /// or its right.
    fn arc_side(&self, t: f64, from_left: bool) -> (f64, f64, f64) {
        let (first, last) = (self.first, self.last);
        if t < first.t {
            let ds = first.right.ds;
            return (first.s + ds * (t - first.t), ds, 0.0);
        }
        if t > last.t {
            let ds = last.left.ds;
            return (last.s + ds * (t - last.t), ds, 0.0);
        }
        let i = if from_left {
            self.nodes.partition_point(|n| n.t < t)
        } else {
            self.nodes.partition_point(|n| n.t <= t)
        };
        let (n0, n1) = self.piece(i);
        hermite(n0, n1, t)
    }

    /// The table's piece ending at node `i` (clamped to the table's pieces).
    fn piece(&self, i: usize) -> (Node, Node) {
        let last = self.nodes.len().saturating_sub(1).max(1);
        let i = if i < 1 {
            1
        } else if i > last {
            last
        } else {
            i
        };
        let end = self.nodes.get(i).copied().unwrap_or(self.last);
        let start = self.nodes.get(i - 1).copied().unwrap_or(self.first);
        (start, end)
    }

    /// `u(t)`, `u'(t)` and `u''(t)`.
    #[must_use]
    pub fn values(&self, t: f64) -> [f64; 3] {
        let (s, ds, dds) = self.arc(t);
        [
            self.interval.min() + (s - self.s0) * self.scale,
            ds * self.scale,
            dds * self.scale,
        ]
    }

    /// [`Self::values`] at a node of the table from its left (`from_left`) or its right
    /// (where the curve is only C1 its `u''` has two values).
    #[must_use]
    pub fn values_side(&self, t: f64, from_left: bool) -> [f64; 3] {
        let (s, ds, dds) = self.arc_side(t, from_left);
        [
            self.interval.min() + (s - self.s0) * self.scale,
            ds * self.scale,
            dds * self.scale,
        ]
    }

    /// The parameters of the table's nodes, ascending: the curve's knots among them.
    pub fn node_parameters(&self) -> impl Iterator<Item = f64> + '_ {
        self.nodes.iter().map(|n| n.t)
    }

    /// `u(t)` alone.
    #[must_use]
    pub fn map(&self, t: f64) -> f64 {
        self.values(t)[0]
    }

    /// The `t` with `u(t) = u` (`u` is increasing).
    #[must_use]
    pub fn inverse(&self, u: f64) -> f64 {
        let s = self.s0 + (u - self.interval.min()) / self.scale;
        let (first, last) = (self.first, self.last);
        if s <= first.s {
            return first.t + (s - first.s) / first.right.ds;
        }
        if s >= last.s {
            return last.t + (s - last.s) / last.left.ds;
        }
        let (n0, n1) = self.piece(self.nodes.partition_point(|n| n.s <= s));
        // Newton from the chord, kept inside the piece by bisection
        let (mut lo, mut hi) = (n0.t, n1.t);
        let mut t = n0.t + (n1.t - n0.t) * (s - n0.s) / (n1.s - n0.s);
        for _ in 0..50 {
            let (v, d, _) = hermite(n0, n1, t);
            let f = v - s;
            if f.abs() <= 1.0e-15 * (1.0 + s.abs()) {
                break;
            }
            if f > 0.0 {
                hi = t;
            } else {
                lo = t;
            }
            let next = t - f / d;
            t = if d > 0.0 && next > lo && next < hi {
                next
            } else {
                0.5 * (lo + hi)
            };
        }
        t
    }
}
