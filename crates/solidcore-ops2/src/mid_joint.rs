// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mid_joint` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::mid_joint::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::prism::profile as kp;
use solidcore::surface::face_pair::OutwardPlane as KernelPlane;
use solidcore::surface::mid_joint::{
    along_axis_to_plane as kernel_along_axis, area_left, band_coverage as kernel_band_coverage,
    circle_joint_bands, circle_on_plane as kernel_circle_on_plane, corner_count,
    ellipse_in_frame as kernel_ellipse_in_frame, joint_lines as kernel_joint_lines,
    joint_lines_counts, move_edge_onto_line as kernel_move_edge,
    onto_cylinder as kernel_onto_cylinder, plane_meets_cylinder as kernel_plane_meets_cylinder,
    planes_angle as kernel_planes_angle, planes_meeting as kernel_planes_meeting,
    sides_along as kernel_sides_along, sides_on_line as kernel_sides_on_line, Along as KernelAlong,
    Coverage, EdgeMove as KernelEdgeMove, Ellipse3, JointCircle as KernelJointCircle, Line3,
    Meeting as KernelMeeting, PlaneCylinder as KernelPlaneCylinder, SheetOnPlane as KernelSheet,
    MOVE, SIDES,
};
use solidcore::surface::mid_sheet::Frame as KernelFrame;
use solidcore::Vec3;
use solidcore_convert as convert;
use solidcore_record::brep::{Brep, Curve};
use solidcore_record::{Region2, Vec2};
use crate::error::status;
use crate::face_pair::OutwardPlane;
use crate::session::{run, Answer};
use crate::Result;

/// An ellipse in space: its centre and two semi-axes at right angles (a circle when they are
/// equally long).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse {
    /// The centre.
    pub centre: [f64; 3],
    /// The first semi-axis, the longer one.
    pub major: [f64; 3],
    /// The second semi-axis, at right angles to the first.
    pub minor: [f64; 3],
}

/// Where a plane meets a cylinder ([`plane_meets_cylinder`]).
#[derive(Clone, Debug, PartialEq)]
pub enum PlaneCylinder {
    /// The plane runs along the axis (to working precision): the lines it cuts the cylinder in
    /// (one where it touches).
    Lines(Vec<Line>),
    /// The plane crosses the axis: the exact ellipse, whatever the tilt.
    Ellipse {
        /// The curve.
        ellipse: Ellipse,
        /// Whether a circle-only joint may be made on it: the radius times the tangent of the
        /// plane's tilt from square to the axis is within the zone tolerance, so the circle of the
        /// radius square to the axis (a round sheet's end) lies within it of the plane and of the
        /// ellipse.
        square: bool,
        /// Whether the plane is tilted from square to the axis at all, to working precision (a
        /// bore so tilted opens a wall's two faces in two ellipses side by side), however small
        /// the tilt.
        tilted: bool,
    },
}

impl Answer for PlaneCylinder {}

/// A rational quadratic arc in a plane frame: from `a` to `b`, control point `apex` weighted `w`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Conic {
    /// Its start.
    pub a: [f64; 2],
    /// Its control point.
    pub apex: [f64; 2],
    /// Its end.
    pub b: [f64; 2],
    /// The control point's weight.
    pub w: f64,
}

impl Answer for [Conic; 4] {}

/// A line: a point on it and its unit direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    /// A point on the line.
    pub point: [f64; 3],
    /// The line's unit direction.
    pub direction: [f64; 3],
}

/// What [`move_edge_onto_line`] did with a side
/// ([`solidcore::surface::mid_joint::EdgeMove`]).
#[derive(Clone, Debug, PartialEq)]
pub enum EdgeMove {
    /// The side moved onto the line: the polygon's corners after it, as many as before.
    Moved(Vec<[f64; 3]>),
    /// The side is not parallel to the line within the angular tolerance, or a side beside it
    /// is parallel to the line (so it never crosses it, and the corner has nowhere to slide to).
    NotParallel,
    /// The move would turn side `side` (its first corner's index) round past its far corner,
    /// folding the polygon: not made.
    Folds {
        /// The side that would turn round.
        side: usize,
    },
    /// Side `side`, the one moved or one beside it, has no length: not moved.
    Collapsed {
        /// The side with no length.
        side: usize,
    },
    /// Moved, the side or one beside it would cross side `side`, one not beside it (the line
    /// runs through a notch): not made.
    Crosses {
        /// The side that would be crossed.
        side: usize,
    },
}

impl Answer for EdgeMove {}

/// How the walls on a joint line meet ([`solidcore::surface::mid_joint::WallsMeet`]).
pub(crate) use solidcore::surface::mid_joint::WallsMeet;

/// Sheets that meet on one joint line ([`joint_lines`]).
#[derive(Clone, Debug, PartialEq)]
pub struct JointLine {
    /// The sheets on the line, as indices into the sheets given, in increasing order.
    pub sheets: Vec<usize>,
    /// The line's two ends: where the stretch on which the same walls meet the same way starts
    /// and ends.
    pub ends: [[f64; 3]; 2],
    /// How the walls meet on it.
    pub meet: WallsMeet,
}

impl Answer for Vec<JointLine> {}

/// The angle between two planes ([`planes_angle`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanesAngle {
    /// The angle between the planes, radians, from 0 to a right angle.
    pub angle: f64,
    /// Whether they are square to each other within the kernel's angular tolerance.
    pub square: bool,
    /// Whether they are parallel to the kernel's precision (the angle effectively zero), not a
    /// slight kink.
    pub parallel: bool,
}

impl Answer for PlanesAngle {}
