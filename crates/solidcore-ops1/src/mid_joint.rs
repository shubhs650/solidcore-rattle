// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mid_joint` has in this crate, besides all that the crates below have under this name.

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
use crate::Result;

/// How the walls on a joint line meet ([`solidcore::surface::mid_joint::WallsMeet`]).
pub(crate) use solidcore::surface::mid_joint::WallsMeet;
