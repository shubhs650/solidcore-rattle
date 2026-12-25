// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p1::primitives` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::curve::curve::Curve;
use crate::curve::ellipse::Ellipse;
use crate::curve::line::Line;
use crate::error::primitive::{AnalyticSweepRefusal, PrimitiveFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3};
use crate::math::{EFF_ZERO, EFF_ZERO_DEG};
use crate::nurbs::b_spline_curve::p1::{BSplineCurve, NurbCircleParam};
use crate::nurbs::b_spline_surface::p1::BSplineSurface;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::cone::p1::Cone;
use crate::surface::plane::p1::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::surface::torus::{Torus, TorusOptions};
use crate::topology::edge::NotifyEnv;
use crate::topology::{Brep, FaceId, FaceuseId, RegionId};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepCurve(u8, crate::geom::extent1d::Extent1d);
impl crate::geom::solution_array::SolutionObject for SweepCurve {
    fn kind(&self) -> crate::geom::solution_array::ObjectKind {
        crate::geom::solution_array::ObjectKind::Curve
    }
    fn natural_interval(&self) -> Option<crate::geom::extent1d::Extent1d> {
        Some(self.1)
    }
}
pub fn intersection_options(
    a: crate::geom::extent1d::Extent1d,
    b: crate::geom::extent1d::Extent1d,
) -> crate::curve::curve::p8::CurveIntersectOptions<SweepCurve> {
    crate::curve::curve::p8::CurveIntersectOptions {
        handles: [Some(SweepCurve(0, a)), Some(SweepCurve(1, b))],
        analytic_handles: [Some(SweepCurve(2, a)), Some(SweepCurve(3, b))],
        ..Default::default()
    }
}

/// Operations on coincident planar regions (`Sm2DBooleanOperationType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boolean2d {
    /// Union.
    Union = 0,
    /// Intersection.
    Intersection = 1,
    /// A minus B.
    Difference = 2,
    /// Exclusive or.
    ExclusiveOr = 3,
    /// Merge, preserving internal edges.
    Merge = 4,
}

pub fn new_brep(k: &mut Kernel) -> Result<Brep> {
    crate::topology::brep::p3::new_brep(
        k,
        crate::geom::tol::USE_DEFAULT,
        crate::geom::tol::USE_DEFAULT,
    )
}

/// Runs `body` with a face-construction environment over an arena-only notification
/// store (`ArenaNotifyState`): no observer holds identities for these B-reps' objects.
pub fn with_face_env<T>(
    k: &mut Kernel,
    b: &mut Brep,
    body: impl FnOnce(
        &mut Kernel,
        &mut Brep,
        &mut crate::topology::brep::p8::FaceBuildEnv<'_, '_>,
    ) -> Result<T>,
) -> Result<T> {
    // (not upstream) the kernel's reused record map, as the stitch's glues reuse it, so a
    // sweep's many faces do not each make one of every object of the B-rep
    let (tag, records) = crate::heal::stitch::p1::take_arena_records(k, b);
    let serial = k.context.issued_brep_serial(b.notify_identity());
    let mut state = crate::topology::brep::p2::ArenaNotifyState::reusing(records, b, serial);
    let mut env = state.env(None);
    let mut marks = crate::topology::topology_traverser::Marks::default();
    let this_face =
        |f: FaceId| crate::topology::loopuse::notify_ref(crate::error::EntityRef::Face(f));
    let mut fenv = crate::topology::brep::p8::FaceBuildEnv {
        env: &mut env,
        marks: &mut marks,
        this_face: &this_face,
    };
    let r = body(k, b, &mut fenv);
    k.arena_notify_records = (tag, state.into_records());
    r
}

/// Whether `b` holds nothing but the one empty region a new B-rep has: no face, edge or
/// vertex, and no shell. A B-rep whose region list cannot be read is not that one: the
/// question raises no error of its own.
pub fn is_empty(b: &Brep) -> bool {
    let Ok(regions) = crate::topology::brep::p1::regions(b, None) else {
        return false;
    };
    let [region] = regions.as_slice() else {
        return false;
    };
    b.region(*region).is_ok_and(|r| r.shells.is_empty())
        && b.face_list().is_empty()
        && b.edge_list().is_empty()
        && b.vertex_list().is_empty()
}

/// Whether the closing glue's ray, besides naming the infinite half, leaves nothing in
/// the body that the stitch's end would not: the solid made on `frame` with `lengths` (a
/// box's three sides, or a cylinder's radius, twice, and its height) is met as built and
/// is of a size the B-rep's tolerance serves. The ray solves faces against the edited
/// B-rep and makes the UV trims of the faces it reaches
/// (`get_or_create_uv_trim_curve`), whose gaps may raise tolerances, and a ray that
/// fails leaves the region list as it found it. Outside these conditions old against new
/// over the review's probes changes such trims, tolerances and region lists; inside them
/// no body and no error changes:
/// - the frame's axes are unit and square to each other, so the stated lengths are the
///   distances between the solid's edges (a stored frame keeps the axes it is given);
/// - each length is beyond [`stitch_reach`]: the closing glue is the stitch's last edit
///   (a cylinder 1e-7 high glues and squeezes again after its shell closes);
/// - the solid is of a size the B-rep's tolerance serves ([`served_size`]): past it the
///   searches' ray solves fail, each on its own rays.
pub fn one_solid_as_built(b: &Brep, frame: &Axis2Placement, lengths: &[f64]) -> bool {
    let reach = stitch_reach(b);
    unit_frame(frame) && lengths.iter().all(|l| l.abs() > reach) && served_size(b, frame, lengths)
}

/// The model sizes upstream's table of zone tolerances lists
/// ([`size_estimate_to_zone_tol_3d`](crate::geom::tol::size_estimate_to_zone_tol_3d),
/// `SmTol::SizeEstimateToZoneTol3d`: its rows run from `0.00005` to `5e6`). Outside
/// them the table is a formula with no row behind it.
const LISTED_SIZES: core::ops::RangeInclusive<f64> = 0.00005..=5e6;

/// Whether the solid, which is the whole model (the B-rep was empty), is of a size
/// upstream's table lists ([`LISTED_SIZES`]) and the B-rep's tolerance is the one the
/// table gives a model of that size, or looser: `size_estimate_to_zone_tol_3d` of the
/// largest coordinate the solid can reach (the origin's largest plus its lengths) is no
/// more than the tolerance. At the default tolerance of 1e-5 that is a solid within 500
/// of the origin. It is the kernel's policy for which tolerance a model of a size is
/// built with, not a bound on what the searches compute.
fn served_size(b: &Brep, frame: &Axis2Placement, lengths: &[f64]) -> bool {
    let o = frame.origin();
    let far = o.x.abs().max(o.y.abs()).max(o.z.abs());
    let size = lengths.iter().fold(far, |sum, l| sum + l.abs());
    LISTED_SIZES.contains(&size)
        && crate::geom::tol::size_estimate_to_zone_tol_3d(size) <= b.tolerance()
}

/// Whether `frame`'s X and Y axes are unit vectors square to each other, to
/// [`EFF_ZERO`]: the frame a primitive's stated lengths are true lengths on.
fn unit_frame(frame: &Axis2Placement) -> bool {
    let (x, y) = (frame.x_axis(), frame.y_axis());
    (x.dot(x) - 1.0).abs() <= EFF_ZERO
        && (y.dot(y) - 1.0).abs() <= EFF_ZERO
        && x.dot(y).abs() <= EFF_ZERO
}

/// Twice the largest distance over which the primitives' stitch can glue two edges or two
/// vertices of a B-rep of this tolerance: its first pass runs at twice the B-rep's
/// tolerance and its second at twenty times that (`StitchAndOrient`), and each of the two
/// features may be moved by that much. The stitch caps its own tolerance for a loose
/// B-rep, but not the tolerances its edges and vertices carry, so the reach follows the
/// B-rep's tolerance uncapped: a box side of 0.04 in a B-rep of tolerance 0.1 is inside it.
fn stitch_reach(b: &Brep) -> f64 {
    2.0 * 20.0 * 2.0 * b.tolerance()
}

/// The face use of `face` on the side away from a point of the convex solid the face
/// bounds: the outside of the solid. The face's point is the one at the fractions `at` of
/// its UV box and the solid's the one at the fractions `inside` of the UV box of
/// `inside_face`; the surface's normal at the first says which of the face's two face
/// uses it is ([`OrientType::Same`] has the surface's normal).
///
/// `None` when the faces do not say: the normal has no part along the line between the
/// two points (a solid of no thickness), a surface is missing or cannot be evaluated
/// there, or the face lacks a face use. The solid is then stitched as every stitch is.
pub fn side_away_from(
    k: &Kernel,
    b: &Brep,
    (face, at): (FaceId, [f64; 2]),
    (inside_face, inside): (FaceId, [f64; 2]),
) -> Option<FaceuseId> {
    use crate::nurbs::knots::Side;
    let record = b.face(face).ok()?;
    let surface = record.surface.as_ref()?;
    let uv = record.uv_domain.evaluate(at[0], at[1]);
    let point = surface.evaluate_point(k, uv).ok()?;
    let normal = surface
        .evaluate_normal(k, uv, Side::Right, Side::Right)
        .ok()?;
    let other = b.face(inside_face).ok()?;
    let within = other
        .surface
        .as_ref()?
        .evaluate_point(k, other.uv_domain.evaluate(inside[0], inside[1]))
        .ok()?;
    let first = record.faceuse?;
    let mate = b.faceuse(first).ok()?.mate?;
    let (same, opposite) = if b.faceuse(first).ok()?.orientation == OrientType::Same {
        (first, mate)
    } else {
        (mate, first)
    };
    let away = normal.dot(point - within);
    if away > 0.0 {
        Some(same)
    } else if away < 0.0 {
        Some(opposite)
    } else {
        None
    }
}

/// The orientation, relative to `surface`, of the face use outside the solid a whole closed
/// surface bounds, for a surface whose every point `p` has the point `centre(p)` of the
/// solid within its normal's reach: a sphere's centre, or the point of a ring torus's
/// middle circle nearest `p` (the middle of its tube there). The surface normal at a point
/// of `domain` clear of its poles and seams then points straight away from that point
/// (outward, [`OrientType::Same`]) or straight at it (inward, [`OrientType::Opposite`]).
/// `None` where the normal is not within 60 degrees of either (no such surface, or one
/// that cannot be evaluated there): the split then searches as ever.
pub fn outward_orientation(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    centre: impl Fn(Point3) -> Point3,
) -> Option<OrientType> {
    use crate::nurbs::knots::Side;
    let uv = domain.evaluate(0.37, 0.41);
    let point = surface.evaluate_point(k, uv).ok()?;
    let normal = surface
        .evaluate_normal(k, uv, Side::Right, Side::Right)
        .ok()?;
    let away = point - centre(point);
    let reach = normal.length() * away.length();
    let along = normal.dot(away);
    if !(reach.is_finite() && reach > 0.0) {
        None
    } else if along > 0.5 * reach {
        Some(OrientType::Same)
    } else if along < -0.5 * reach {
        Some(OrientType::Opposite)
    } else {
        None
    }
}

/// `SmFace::GetEdges(rEdges)` with its defaults (`topology::face::p4::edges`).
pub fn face_edges(_k: &Kernel, b: &Brep, face: FaceId) -> Result<Vec<crate::topology::EdgeId>> {
    crate::topology::face::p4::edges(b, face, None, false, None)
}

/// `pSurface->DropCurve(ctx, pSurface->GetNaturalUVDomain(), *pCurve,
/// pCurve->GetNaturalInterval(), dTolerance, dMaxDist, dDeviation, rUVCurves)` with the
/// declaration's defaults: `output` is reset first (upstream `rUVCurves.ReSet()`) and
/// holds the UV curves only when the drop succeeds.
pub fn drop_uv_curves(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    tolerance: f64,
    output: &mut Vec<Curve>,
) -> Result<()> {
    output.clear();
    let dropped = surface.drop_curve::<NoObject>(
        k,
        &surface.natural_uv_domain_with_nurb(k)?,
        curve,
        &curve.natural_interval(),
        tolerance,
        true,
        None,
        true,
    )?;
    output.extend(dropped.uv_curves);
    Ok(())
}

pub enum AnalyticSurface {
    Cone(Cone),
    Sphere(Sphere),
    Torus(Torus),
}

pub fn sphere_surface(k: &Kernel, frame: &Axis2Placement, radius: f64) -> Result<Sphere> {
    Sphere::create_canonical(k, frame, radius)
}

// CreateCircle ignores the segment-constructor status (SE) and tests pCircle.
// An unavailable port must remain visible; a failed native allocation/geometry
// instead yields the static constructor's null result and its SM_ERR status.
pub fn circle_error(error: SolidError) -> SolidError {
    if error.is_unported_or_cancelled() {
        error
    } else {
        Failure::new(
            "primitive::primitive_creation::p1::create_circle",
            PrimitiveFailure::CircleNotMade,
        )
        .caused_by(error)
        .into_error()
    }
}
pub fn circle_curve(radius: f64, frame: &Axis2Placement) -> Result<BSplineCurve> {
    BSplineCurve::create_circle_segment(3, frame, radius, 0.0, 360.0, NurbCircleParam::Quadratic)
        .map_err(circle_error)
}

pub const BOOLEAN_2D: &str = "primitive::primitive_creation::p1::boolean_2d";
/// The first face's surface after the covers: `boolean_2d` read it before them, and
/// [`cover_face_surface`] puts the face's surface back on every exit.
/// A face's surface after `boolean_2d`'s planarity check: the check read the surface of
/// every face of both operands, and only the covers of the first face run in between.
pub const READ_SURFACE: &str = "a face of an operand lost its surface after the planarity check read the surface of every face of both operands, and only the first face's covers, which put it back, run in between";
pub const FIRST_SURFACE: &str = "the first face lost its surface in the covers, though boolean_2d read it before them and the cover puts it back on every exit";
/// A band patch's edge in `create_sphere_no_pole`: the face maker made it with its curve.
pub const PATCH_EDGE_CURVE: &str = "an edge of a sphere patch face made here has no curve, though the face maker gives each edge it makes its curve";
/// A band patch's edge's use on its face in `create_sphere_no_pole`: the edge is one of
/// that face's own.
pub const PATCH_EDGE_USE: &str = "an edge of a sphere patch face made here has no use on that face, though it was taken from that face's own edges";

/// `pFace->GetSurface()->CoverCoincidentSurface(pOther, tol, ..)` of `Boolean2D` on the
/// surface of face `face` of `brep`, followed by the `SmFace::RemoveUVTrimCurves`
/// (status ignored) a successful cover of a face-owned surface ends with. Returns
/// `bSuccess`, which upstream's `Boolean2D` ignores (WR-536 refuses on it).
///
/// Upstream's `STEPInversion` solves inside run on the face's own surface, whose
/// `GlobalPointSolve` classifies drops against the face (`GetFace()->PointClassify`).
/// The surface is moved out of its face for the call (keeping its owner, so the cache
/// it builds is its own) and lent with the B-rep through a face solve context; while it
/// is out, the face holds an evaluation copy of it for the B-rep reads of that cache
/// build. The real surface, possibly expanded, replaces the copy afterwards on every
/// exit, and the face tolerance a solve raised on the copy is synced back.
pub fn cover_face_surface(
    k: &Kernel,
    brep: &mut Brep,
    face: FaceId,
    other: &Surface,
    tol: f64,
    other_domain: Option<&Extent2d>,
) -> Result<bool> {
    use crate::query::brep::BrepFaceServices;
    use crate::topology::brep_cache::CacheObject;

    let Some(slot) = brep.face_mut(face)?.surface.as_mut() else {
        return Err(SolidError::primitive_broken_link(BOOLEAN_2D, READ_SURFACE));
    };
    let stand_in = slot.clone_for_evaluation()?;
    let mut surface = core::mem::replace(slot, stand_in);
    let r = surface.cover_coincident_surface_deferring_trims_with_context(
        k,
        other,
        tol,
        other_domain,
        (
            &mut BrepFaceServices::new(&mut *brep),
            Some(CacheObject::Surface(face)),
        ),
        true,
    );
    brep.face_mut(face)?.surface = Some(surface);
    brep.sync_face_surface_tolerance(face)?;
    let r = r?;
    if r.remove_uv_trim_curves_of.is_some() {
        // (passed on: the fork's `SER` in CoverCoincidentSurface, WR-663,
        // tangency-labs/smlib 21dcf69)
        crate::topology::face::p1::remove_uv_trim_curves(brep, face)?;
    }
    Ok(r.success)
}

/// Not upstream (WR-565, #1477, `fixes.linear_sweep_arc_is_cylinder`): the cylinder of
/// the circular arc of `frame` and `radius` from `start` to `end` degrees, swept square
/// to its plane over `distance` along the unit `sweep_dir`. The frame is turned about
/// its Z axis to the arc's start or, for a sweep against the arc's normal, to its end
/// and then flipped about its X axis, so that STEP u runs over the arc from 0 to its
/// sweep angle and v along the sweep from 0 to `distance`. `None` when the cylinder
/// cannot be made.
pub fn arc_sweep_cylinder(
    k: &Kernel,
    mut frame: Axis2Placement,
    radius: f64,
    (start, end): (f64, f64),
    sweep_dir: Vec3,
    distance: f64,
) -> Result<Option<Cone>> {
    let against = sweep_dir.dot(frame.z_axis()) < 0.0;
    let turn = if against { end } else { start };
    frame.rotate_about_axis_at_point(
        turn * core::f64::consts::PI / 180.0,
        frame.origin(),
        frame.z_axis(),
    );
    if against {
        frame.rotate_about_axis_at_point(
            180.0 * core::f64::consts::PI / 180.0,
            frame.origin(),
            frame.x_axis(),
        );
    }
    let Some(mut cylinder) = ignored(Cone::create_canonical_cylinder(k, &frame, radius))? else {
        return Ok(None);
    };
    // fork c8f6a31 (WR-662): the cylinder's AdjustSTEPUVDomain is SER.
    cylinder.adjust_step_uv_domain(k, &Extent2d::from_bounds(0.0, 0.0, end - start, distance))?;
    Ok(Some(cylinder))
}

/// Not upstream (#17462): turn an arc's frame, already within the B-rep's tolerance of
/// square to the sweep, exactly square to it, so the cylinder swept from it is the
/// translation surface the sweep defines, when that squared circle is certified to stay on
/// the profile. The frame of a short arc fitted from a planar curve is ill-conditioned: a
/// few hundredths of a degree of arc leave its normal up to `5e-8` off the plane's, and a
/// cylinder on that normal leans across the sweep, its far edge `distance` times that off
/// the swept curve and its rows no translates of each other.
///
/// Z becomes `sweep_dir` (or its negation `a`, keeping the frame's sense, so the arc's
/// angles still run the same way), X the old X's component across it, normalised, and the
/// origin moves along `a` into the plane `P` square to it through the curve's start. The
/// squared circle `C'` keeps the radius `r` and the angles of the fit's circle `C`. A point
/// `p` of the profile is then off `C'` by at most its offset along `a` from `P` plus the
/// in-plane distance between `C'(u)` and the projection of `C(u)` into `P`, on top of the
/// profile's own distance from `C` that the fit already accepted. Both terms must be
/// within `zero`, the arc zero the curve was fitted to, together:
///
/// - Along `a`: the convex hull of the curve's control points
///   ([`Curve::piece_hull_points`]) holds the curve, so the largest offset of a hull point
///   from `P` bounds it. Each point and the reference point `q` carry a coordinate error
///   bound `e`, `e_q`, worth `(e + e_q) * s` along `a` with `s = |ax| + |ay| + |az|`; the
///   subtraction and the dot product round by at most `γ₄ (|p|∞ + |q|∞) s`, `γ₄ ≤ 4 ε`.
///   A profile that really leans across the sweep (up to `2 r` times the tilt over a whole
///   circle, which the caller's `distance * tilt` check does not bound) fails here.
/// - In `P`: with `xa = X·a`, `ya = Y·a` (`xa² + ya² = t²`, `t = |Z × a|`), the projections
///   of `X` and `Y` into `P` are `X_p` (length `cx = √(1 − xa²)`, along X') and `Y_p`, whose
///   components along X' and Y' are `m = −xa·ya / cx` and `n`, `n² = 1 − ya² − m²`. Then
///   `|C'(u) − proj C(u)| = r |cos u (X' − X_p) + sin u (Y' − Y_p)|
///   ≤ r (|X' − X_p| + |Y' − Y_p|) ≤ r ((1 − cx) + |m| + (1 − n))
///   ≤ r (xa² + |m| + ya² + m²) = r (t² + |m| + m²)`, using `1 − √(1 − w) ≤ w`. A short arc
///   tilted about its chord stays within `zero` of `P` along `a` while missing `C'` by about
///   `r t² / 2` across it, so this term is checked on its own.
/// - Rounding of the in-plane term. Only `t² <= 1/4` is considered (a larger tilt is
///   never a fit's rounding; it keeps the fit's frame), so `|xa|, |ya| <= 1/2`,
///   `cx >= √3/2` and `|m| <= 0.29`. The terms of `B = t² + |m| + m²` are non-negative,
///   so the few products, the quotient and the sums that form it from the computed `xa`
///   and `ya` round by a relative `(1 + 16 ε)`. That does not cover the error of `xa` and
///   `ya` themselves: they are dot products of unit vectors that cancel when the tilt is
///   small, so their error is absolute, `|δ| <= γ₃ < 4 ε`, and unbounded relative to them.
///   Under `t² <= 1/4`, `|∂B/∂xa| + |∂B/∂ya| <= (1 + 0.77 + 0.45) + (1 + 0.58 + 0.34) < 5`,
///   so that error moves `r B` by at most `20 ε r`. `a` (unitized by the caller) and
///   `X'`, `Y'` (built by `unitize` and cross products in
///   [`Vec3::make_unit_ortho_vectors`]) are unit and orthogonal to within a few `ε`,
///   which moves `C'(u)` by at most `16 ε r`. With second-order terms, `64 ε r` covers
///   these absolute errors, and it is added to the bound.
/// - Skew of the stored frame. The derivation takes `X`, `Y` as orthonormal, and a stored
///   frame is not: [`Axis2Placement::set_canonical`] keeps `|X·Y|` up to `SM_EFF_ZERO` and
///   `|X·X − 1|` up to `SM_EFF_ZERO / 100` (a circle's `is_arc` returns that frame), and a
///   frame read from data may be anything. Let `X̂ = X / |X|` and `Ŷ` the unit part of `Y`
///   square to it. With `s = |X·Y|`, `|X − X̂| <= |X·X − 1|` and
///   `|Y − Ŷ| <= |Y·X̂| + ||Y − (Y·X̂) X̂| − 1| <= 2 s + |Y·Y − 1| + 4 s²` (for
///   `|X| >= 1/2`). So `k = |X·X − 1| + |Y·Y − 1| + 2 s + 4 s²` bounds
///   `|X − X̂| + |Y − Ŷ|`; its three dot products of near-unit vectors round by `γ₃ < 4 ε`
///   each, so `k + 16 ε` is used. `X'` is the same for `X` and `X̂` (only its direction is
///   used) and `Ŷ` gives the same `Z` direction, so `C'` is the squared circle of the
///   orthonormal frame `X̂, Ŷ`. The fit's circle `C` moves from that frame's by at most
///   `r k` (projection into `P` does not lengthen), and `xa`, `ya` from `X̂·a`, `Ŷ·a` by
///   at most `k` together, which moves `r B` by at most `2.3 r k` (the largest single
///   partial derivative above). `4 r k` is added; a frame with `k > 1e-6` keeps the
///   fit's frame.
///
/// A frame that fails either bound, or whose curve's kind has no certain hull, keeps the
/// fit's frame, as upstream. A frame already exactly square is left as it is.
pub fn square_to_sweep(
    frame: &mut Axis2Placement,
    curve: &Curve,
    radius: f64,
    sweep_dir: Vec3,
    zero: f64,
) -> Result<()> {
    let z = frame.z_axis();
    let axis = if sweep_dir.dot(z) < 0.0 {
        -sweep_dir
    } else {
        sweep_dir
    };
    if z == axis {
        return Ok(());
    }
    let Some(hull) = curve.piece_hull_points(&curve.natural_interval()) else {
        return Ok(());
    };
    let Some(&(on_plane, e_q)) = hull.first() else {
        return Ok(());
    };
    let spread = axis.x.abs() + axis.y.abs() + axis.z.abs();
    let max_abs = |p: Vec3| p.x.abs().max(p.y.abs()).max(p.z.abs());
    let gamma4 = 4.0 * f64::EPSILON;
    let mut axial = 0.0_f64;
    for &(p, e) in &hull {
        let off = (p - on_plane).dot(axis).abs()
            + (e + e_q) * spread
            + gamma4 * (max_abs(p) + max_abs(on_plane)) * spread;
        // Written so that a NaN (in `off` or `zero`) keeps the fit's frame.
        let within = off <= zero;
        if !within {
            return Ok(());
        }
        axial = axial.max(off);
    }
    let (x, y) = (frame.x_axis(), frame.y_axis());
    let s = x.dot(y).abs();
    let skew = (x.dot(x) - 1.0).abs()
        + (y.dot(y) - 1.0).abs()
        + 2.0 * s
        + 4.0 * s * s
        + 16.0 * f64::EPSILON;
    // A NaN keeps the fit's frame here too.
    let near_orthonormal = skew <= 1e-6;
    if !near_orthonormal {
        return Ok(());
    }
    let (xa, ya) = (x.dot(axis), y.dot(axis));
    let t2 = xa * xa + ya * ya;
    // A tilt past 30° is never a fit's rounding; a NaN keeps the fit's frame too.
    let small = t2 <= 0.25;
    if !small {
        return Ok(());
    }
    let cx = (1.0 - xa * xa).sqrt();
    let m = (xa * ya).abs() / cx;
    let r = radius.abs();
    let across = (r * (t2 + m + m * m) + 4.0 * r * skew) * (1.0 + 16.0 * f64::EPSILON)
        + 64.0 * f64::EPSILON * r;
    // As above, a NaN keeps the fit's frame.
    let within = axial + across <= zero;
    if !within {
        return Ok(());
    }
    let origin = frame.origin();
    let origin = origin + axis * (on_plane - origin).dot(axis);
    frame.set_step_canonical(origin, axis, frame.x_axis())
}

/// Not upstream (WR-576, #1507): the zero a
/// linear sweep tests a profile curve's arc to, the one an `SmCylinder`'s own check holds
/// its generating curve to: `SM_EFF_ZERO * 1000 * (1 + the largest coordinate of the
/// curve's ends)` (the fork's `ArcZero`). The ends' status is ignored, as `GetEnds`'
/// is there: ends that cannot be evaluated count as the origin.
pub fn arc_zero(k: &Kernel, curve: &Curve) -> Result<f64> {
    let (start, end) = match ignored(curve.ends(k))? {
        Some(ends) => (ends.start, ends.end),
        None => (Vec3::ZERO, Vec3::ZERO),
    };
    Ok(EFF_ZERO * 1000.0 * (1.0 + start.max_dimension().max(end.max_dimension())))
}

/// The circular arc a linear sweep's profile curve is (its frame, radius, and start and end
/// angles in degrees, as [`Curve::is_arc`] gives them), tested to [`arc_zero`]; `None` for a
/// curve that is no arc.
///
/// Not upstream (SolidCraft #11394): a polynomial B-spline is never one
/// ([`BSplineCurve::is_polynomial`]: such a curve lies on no circle), so its wall is its own
/// surface of extrusion. The arc test cannot say so. It fits a circle through three of the
/// curve's points and holds seven more to it, and a piece that turns little lies closer to
/// that circle than to its own chord, whatever its shape: once its bulge is of the order of
/// the arc zero, any curve passes. The issue's cubic, 0.89 long and 4.3e-7 off its chord, is
/// 4.7e-8 off the circle of radius 216 985 through its points at 0, 0.45 and 0.9, under its
/// zero of 7.1e-8; drawn the other way round the same cubic fits a circle of radius 252 423.
pub fn profile_arc(k: &Kernel, curve: &Curve) -> Result<Option<(Axis2Placement, f64, f64, f64)>> {
    let polynomial = match curve.kind() {
        crate::curve::curve::CurveKind::BSpline(spline) => spline.is_polynomial()?,
        _ => false,
    };
    if polynomial {
        return Ok(None);
    }
    curve.is_arc(k, 8, arc_zero(k, curve)?)
}

/// Whether the segment from `start` to `end` lies in one plane with the axis through
/// `axis_base` along `axis`, within `tol`: the lines are parallel (the sine of their
/// angle within [`EFF_ZERO`]), or their common perpendicular is no longer than `tol` (one
/// not finite is not). Only such a line, neither parallel nor square to the axis, sweeps a
/// cone; a skew one sweeps a hyperboloid of one sheet, its radius about the axis the root
/// of a quadratic in the axial coordinate, not linear in it (WR-776).
#[must_use]
pub fn coplanar_with_axis(
    axis_base: Point3,
    axis: Vec3,
    start: Point3,
    end: Point3,
    tol: f64,
) -> bool {
    let line = end - start;
    let normal = line.cross(axis);
    let sine = normal.length();
    if sine <= EFF_ZERO * line.length() * axis.length() {
        return true;
    }
    ((start - axis_base).dot(normal) / sine).abs() <= tol
}

pub const ANALYTIC_SWEEP: &str = "primitive::primitive_creation::p1::analytic_rotational_sweep";

/// The caller's curve, which [`analytic_rotational_sweep`] cannot revolve into one analytic
/// face ([`PrimitiveFailure::AnalyticSweepRefused`]).
#[track_caller]
pub fn sweep_refused(refusal: AnalyticSweepRefusal) -> SolidError {
    SolidError::primitive(
        ANALYTIC_SWEEP,
        PrimitiveFailure::AnalyticSweepRefused(refusal),
    )
}

/// The face [`analytic_rotational_sweep`] could not make on its surface
/// ([`PrimitiveFailure::SweptFaceNotMade`]), keeping the face's error as its cause.
#[track_caller]
pub fn swept_face_not_made(e: SolidError) -> SolidError {
    Failure::new(ANALYTIC_SWEEP, PrimitiveFailure::SweptFaceNotMade)
        .caused_by(e)
        .into_error()
}
