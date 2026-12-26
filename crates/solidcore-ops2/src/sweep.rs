// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord, clippy::nonminimal_bool)]

pub(crate) use ::solidcore_ops1::sweep::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::BTreeMap;
use std::f64::consts::PI;

use solidcore::boolean::api_brep as kboolean;
use solidcore::curve::arc::{self, ArcDefinition};
use solidcore::curve::curve::{compute_crvs_normal, Curve as KCurve, CurveKind};
use solidcore::curve::from_parameters::record_of;
use solidcore::curve::line::Line;
use solidcore::curve::path::{self, PathDoubt, PathPiece, PathShape, PathTolerances};
use solidcore::geom::a_object::BooleanOperation;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::tol::{context_zone_tol_3d, SmallTopoType, USE_DEFAULT, ZONE_TOL_3D};
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::heal::stitch::p1::api_stitch_into_solid;
use solidcore::kernel::Kernel;
use solidcore::math::Transform;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData,
};
use solidcore::nurbs::b_spline_surface_n_lib::p2::SkinnedSurfaceOptions;
use solidcore::primitive::primitive_creation::p2::points_on_a_line;
use solidcore::primitive::primitive_creation::p3::join_collinear_path_lines;
use solidcore::primitive::primitive_creation::SweepOptions;
use solidcore::prism::profile as kp;
use solidcore::surface::surface::p4::NoObject;
use solidcore::surface::surface::Surface;
use solidcore::sweep::api_brep::{
    create_curve_sweep_with_placements, create_rotational_sweep, CheckedLinearSweepProfile,
    CornerRefusal as KRefusal, OffsetCornerType, TaperExtrude,
};
use solidcore::sweep::api_surfaces::{
    create_loft_primitive, create_skin_primitive, create_skin_primitive_with_ends,
    create_skin_primitive_with_sources, create_skin_primitive_with_sources_and_ends, SkinSources,
};
use solidcore::sweep::directed;
use solidcore::sweep::extrude::{self as kextrude, Draft, ExtrudeTolerances};
use solidcore::sweep::point_dome::dome_wall_net;
use solidcore::sweep::screw;
use solidcore::sweep::segments::{
    build_faces, line_placements, section_past_corner, segments_square_to, sweep_along_segments,
    sweep_round_closed_segments, turn_placements,
};
use solidcore::sweep::skin_ends::{SkinEnd, SkinStarts};
use solidcore::sweep::skin_round_walls::{arc_round_wall, walls_as_cylinders, RoundWall};
use solidcore::topology::brep::p1::ParallelProjectionOptions;
use solidcore::topology::brep::p3::new_brep;
use solidcore::topology::brep::p4::stitch_faces;
use solidcore::topology::brep::p5::{stitch_and_orient, StitchAndOrientOptions};
use solidcore::topology::brep::p8::{
    create_face_from_surface, create_planar_face_with_3d_curves,
    create_planar_faces_with_3d_curves, FaceBuildEnv,
};
use solidcore::topology::brep::planar_section::{PlanarSectionOptions, SectionOutputs};
use solidcore::topology::brep::validation::update_tolerances_after_boolean;
use solidcore::topology::{Brep, FaceId};
use solidcore::SolidError;
use solidcore_convert as convert;

pub(crate) use solidcore::curve::arc::{Join, OnOneCircle};
/// Which comparison of a path the kernel left undecided ([`Error::PathUndecided`]).
pub(crate) use solidcore::curve::path::PathCheck;
pub(crate) use solidcore::geom::certified::Verdict;
/// Why [`DraftCorner::Curvature`] could not close a corner ([`Error::DraftCornerRefused`]): the
/// kernel's own reasons.
pub(crate) use solidcore::sweep::api_brep::TaperCornerRefusal as CornerRefusal;
/// A station map of [`skin_with_round_walls`]: a point `p` goes to `columns[0] p.x +
/// columns[1] p.y + columns[2] p.z + translation`.
pub(crate) use solidcore::sweep::skin_round_walls::StationMap;

use crate::body::{finish_closed, finish_proved, finish_under, Body, Contract, Expect, Outward};
use crate::error::status;
use crate::order::{self, Order};
use crate::session::{read_body, run, with_body};
use crate::{Error, Result};
pub(crate) mod railed {
    pub(crate) use ::solidcore_ops1::sweep::railed::*;
    pub(crate) use solidcore::sweep::loft_rails::Tolerance;
}

/// A coordinate no larger than this (mm, 1000 km), so that the kernel's tolerances stay
/// meaningful.
pub const MAX_COORD: f64 = 1e9;

/// Every coordinate finite and within [`MAX_COORD`].
pub fn coord_ok(p: &[f64]) -> bool {
    p.iter().all(|x| x.is_finite() && x.abs() <= MAX_COORD)
}

/// The model's zone tolerance, within which consecutive profile curves meet: the tolerance
/// the arcs of a straight extrusion's profile are compared with.
///
/// # Errors
/// Those of the session.
pub fn zone_tolerance() -> Result<f64> {
    run("zone_tolerance", |k| {
        Ok(context_zone_tol_3d(k, None, SmallTopoType::NormalSize))
    })
}

/// A point of a loft section as given: its piece (a [`LoftSection::segs`] index) and the
/// fraction of that piece's own parameter in [0, 1]; and a connector the match shows, with its
/// vertex in the matched sections and its point on each section as given (the kernel's
/// `sweep::loft_sections`).
pub(crate) use solidcore::sweep::loft_sections::{
    SectionPoint as LoftSectionPoint, ShownConnector as LoftShownConnector,
};

/// An open loft section in space for [`match_open_space_loft_sections`] (its pieces, end to
/// end), and such sections as matched (the kernel's `sweep::loft_sections::open`).
pub(crate) use solidcore::sweep::loft_sections::open::{
    SpaceLoftMatch as LoftSpaceMatch, SpaceMatchedSection as LoftSpaceMatchedSection,
    SpaceSection as LoftSpaceSection,
};

/// What a loft end's arrows are drawn from, and the directions they stand in (the kernel's
/// `sweep::loft_sections::handles`).
pub(crate) use solidcore::sweep::loft_sections::handles::{
    EndArrows as LoftEndArrows, EndArrowsGiven as LoftEndArrowsGiven,
};

/// An exact curve of a loft section (degree, clamped knots, homogeneous control points), a
/// section as its pieces with which come from one drawn curve, and a run of a section as the
/// skin takes it: the kernel's `sweep::loft_sections::runs`.
pub(crate) use solidcore::sweep::loft_sections::runs::{
    RunSection as LoftRunSection, SectionCurve as LoftCurve, SectionRun as LoftRun,
};

/// How a loft leaves its first section and arrives at its last, against the loft with no
/// condition there: today's derivative across the section turned by `angle` (radians, within
/// 85 degrees either way, positive from the section plane's normal towards the section's
/// outward normal; only on a section in a plane) and scaled by `strength` (above 0, below 3).
/// The default, `(0, 1)`, is the loft as without it (the kernel's `sweep::skin_ends::Leave`).
pub(crate) use solidcore::sweep::skin_ends::Leave as LoftLeave;
