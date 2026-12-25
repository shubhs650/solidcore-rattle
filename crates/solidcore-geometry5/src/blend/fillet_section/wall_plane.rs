// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::wall_plane` has in this crate, besides all that the crates below have under this name.


use crate::error::Result;
use crate::math::{Point2, Point3, Vec3};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::p1::CanonicalSurfaceData;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::knots::Side;
use crate::nurbs::planar_offset::{
    bezier_pieces, certify_offset_piece, elevate_points, fit_planar_offset, nearest_on_pieces,
    profile_on_knots, restrict, split_profile_at, PlanarSpline, ProfilePiece,
};

/// The share of the round's tolerance the offset fit may take: the net's bound must stay
/// within a tenth of it for the net to answer for the definition (`NetScope`), and rounding
/// (far below the last hundredth) takes the rest.
pub const FIT_SHARE: f64 = 0.09;

/// The relative tolerance of the tests that the faces are such a pair (rounding of their
/// stored control points).
pub const SHAPE_REL: f64 = 1.0e-9;

/// How many spans' middles the net is checked against the definition at.
pub const DEFINITION_CHECKS: usize = 8;

pub fn unit(v: Vec3) -> Option<Vec3> {
    let l = v.length();
    (l > 0.0 && l.is_finite()).then(|| v * (1.0 / l))
}

/// A curve of `degree` on the round's s from its control points (3D, or uv with z 0).
pub fn curve_like(
    model: &BSplineCurve,
    dim: u64,
    degree: usize,
    cps: &[Point3],
    knots: &[f64],
    mults: &[usize],
) -> Result<BSplineCurve> {
    let mut c = model.clone();
    c.set_canonical(&CanonicalData {
        dim,
        degree,
        control_points: cps,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: mults,
        knots,
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })?;
    Ok(c)
}

/// How many inner points of a traced rail [`rail_on_run`] checks.
pub const RUN_SAMPLES: u32 = 9;

/// Whether `x` is above zero (false for NaN).
pub fn positive(x: f64) -> bool {
    x.partial_cmp(&0.0) == Some(core::cmp::Ordering::Greater)
}

/// How far, relative to the profile's size, the leader may be from the wall's profile at
/// the centre's height for its definition to be the closed form: rounding of the build's
/// blossoms and maps (a few units in the last place), far below the bound's floor.
pub const LEADER_REL: f64 = 1.0e3 * f64::EPSILON;

/// Additional allowance per unit of the blend's distance from the origin before moving to
/// its own frame: moving the stored wall, plane and leader to coordinates of magnitude
/// `reach` rounds each control point independently by `O(u * reach)` (at most `gamma_6` per
/// rigid motion), which convex-combination blossoming and elevation preserve without
/// amplifying; subtracting the centre does not erase those rounded bits. Matches the
/// 64-ulp coordinate-rounding allowance in `station` / `recertify` (#25627).
pub const LEADER_WORLD_REL: f64 = 64.0 * f64::EPSILON;
