// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend::sides` has in this crate, besides all that the crates below have under this name.


use super::{Continuity, ExtendRefusal, Turn};
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::Point3;
use crate::math::INFINITE_PARAMETER;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::surface::side::{Across, BoxSide};

pub const OP: &str = "surface::extend::Surface::extended_sides";

/// Smaller asks checked against all requested sides before naming a distance that works.
pub const NAMING_TRIES: usize = 60;

/// What [`Surface::extended_sides`] did at one side of the source's box.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SideExtension {
    /// Not asked.
    NotAsked,
    /// Extended: the length across it ([`Extended::across`](super::Extended::across)).
    Extended(Across),
    /// Left: the surface closes in the side's direction.
    Closed,
    /// Left: the side is not proved longer than a point.
    Collapsed,
    /// Left: a plane's side at `+-INFINITE_PARAMETER`, unbounded.
    Unbounded,
    /// Left: a revolution's side round its axis (a closed direction).
    AroundAxis,
    /// Extended less than asked, up to an apex, pole or full turn, or round an axis (or round
    /// the ellipse a B-spline's edge rows close on, Natural) a quarter of the turn left open:
    /// the length across it.
    UpToLimit(Across),
    /// Left: the distance is below the side's resolution, the shortest extension its knot
    /// can carry proved past it (`super::below_resolution`): no extension, the surface as
    /// it is there. One rule on every path (analytic, an analytic widened on its own
    /// parameters where its box ends at its form's end, ball patch, B-spline).
    Unchanged,
}

/// A run round a surface's axis that an extension is asked to hold
/// ([`Surface::extended_sides_to_hold`]): the turn from a point over the surface's box to another
/// point, the short way round.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxisRun {
    /// Where the run starts, over the surface's own box.
    pub from: Point3,
    /// Where it ends: past a side round the axis, or still over the box.
    pub to: Point3,
    /// How far past [`Self::to`] the extension is to go on, along the circle about the axis
    /// there.
    pub beyond: f64,
}
