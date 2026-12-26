// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `develop` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::develop::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::develop::chart::Chart;
use solidcore::develop::face as kf;
use solidcore::develop::flat as kflat;
use solidcore::develop::fold as kfold;
use solidcore::develop::hermite as kh;
use solidcore::develop::rigid::{Rigid2, Uncertainty};
use solidcore::develop::tangent as ktan;
pub(crate) use solidcore::develop::tangent::AxisSide;
pub(crate) use solidcore::develop::DevelopFailure;
use solidcore::eval::form;
use solidcore::math::Vec2;
use solidcore_record::brep::{
    Brep, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface,
    Vertex, VERSION,
};
use solidcore_record::{Region2, Seg2};

use crate::label::edge_curve_interval;
use crate::pcurve::{self, EdgeUse};
use crate::session::{run, Answer};
use crate::{Body, Error, Result};

/// A rigid motion of the flat: a turn about the origin, then a shift. It never reflects.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement(pub Rigid2);

impl Placement {
    /// The motion that leaves the flat where it is.
    pub const IDENTITY: Placement = Placement(Rigid2::IDENTITY);

    /// A turn of `angle` radians about the origin.
    #[must_use]
    pub fn turn(angle: f64) -> Placement {
        Placement(Rigid2::turn(angle))
    }

    /// A shift by `by`.
    #[must_use]
    pub fn shifted(by: [f64; 2]) -> Placement {
        let [x, y] = by;
        Placement(Rigid2::shifted(Vec2::new(x, y)))
    }

    /// This motion, then `next`.
    #[must_use]
    pub fn then(&self, next: &Placement) -> Placement {
        Placement(self.0.then(&next.0))
    }

    /// The motion that undoes this one.
    #[must_use]
    pub fn inverse(&self) -> Placement {
        Placement(self.0.inverse())
    }

    /// The turn's angle in radians.
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.0.angle()
    }

    /// The cosine of the turn.
    #[must_use]
    pub fn cos(&self) -> f64 {
        self.0.cos()
    }

    /// The sine of the turn.
    #[must_use]
    pub fn sin(&self) -> f64 {
        self.0.sin()
    }

    /// The shift, after the turn.
    #[must_use]
    pub fn shift(&self) -> [f64; 2] {
        let s = self.0.shift();
        [s.x, s.y]
    }

    /// The image of the flat point `p`.
    #[must_use]
    pub fn point(&self, p: [f64; 2]) -> [f64; 2] {
        let [x, y] = p;
        let q = self.0.point(Vec2::new(x, y));
        [q.x, q.y]
    }

    /// The kernel's motion this placement is.
    pub fn kernel(&self) -> &Rigid2 {
        &self.0
    }
}

/// A development: the surface, the depth along its natural normal at which it is laid flat (the
/// neutral surface), where its chart lies in the flat, and whether the flat is the chart's mirror image.
#[derive(Clone, Debug, PartialEq)]
pub struct Development {
    /// The surface laid flat.
    pub surface: Surface,
    /// The depth along the natural normal of the neutral surface.
    pub depth: f64,
    /// Where the chart lies in the flat.
    pub placement: Placement,
    /// Whether the flat is the chart's mirror image.
    pub mirrored: bool,
}

/// One span of a certified flat edge: the cubic over `t`, within `bound` of the developed edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlatSpan {
    /// The parameter range `[start, end]` of the span.
    pub t: [f64; 2],
    /// The span as a cubic Bézier in the flat.
    pub seg: Seg2,
    /// The largest distance of the span from the developed curve over `t`.
    pub bound: f64,
}

/// A developed edge: exact (a line or arc, or a pcurve's image by a linear chart, each end within its
/// `ends` bound of rounding), or certified spans each within its bound, `bound` the largest.
#[derive(Clone, Debug, PartialEq)]
pub enum FlatEdge {
    /// A line or an arc, exact to the bound of each end's rounding.
    Seg {
        /// The segment in the flat.
        seg: Seg2,
        /// The rounding bound of each end, `[start, end]`.
        ends: [f64; 2],
    },
    /// A pcurve's image by a linear chart, exact to the bound of each end's rounding.
    Curve {
        /// The image curve in the flat.
        curve: Curve2,
        /// The rounding bound of each end, `[start, end]`.
        ends: [f64; 2],
    },
    /// A certified edge as spans, each within its own bound.
    Spans {
        /// The spans in order along the edge.
        spans: Vec<FlatSpan>,
        /// The largest span bound.
        bound: f64,
    },
}

/// A face laid flat: its development, its loops' edges in the face's order and direction (seen from
/// the surface's natural normal: outer counter-clockwise), and the largest bound of any edge.
#[derive(Clone, Debug, PartialEq)]
pub struct Flat {
    /// The development the flat is of.
    pub development: Development,
    /// The loops' edges, in the face's order.
    pub loops: Vec<Vec<FlatEdge>>,
    /// The largest bound of any edge.
    pub bound: f64,
}

impl Answer for Flat {}
