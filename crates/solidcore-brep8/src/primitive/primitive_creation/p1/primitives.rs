// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Primitive entry points through their topology construction dependencies.
//!
//! Upstream: `source/SMLib/src/SmPrimitiveCreation.cpp`,
//! `source/SMLib/inc/SmPrimitiveCreation.h`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`create_rectangle`] | static `SmPrimitiveCreation::CreateRectangle` |
//! | [`create_circle`] | static `SmPrimitiveCreation::CreateCircle` |
//! | [`PrimitiveCreation::create_box`] | `SmPrimitiveCreation::CreateBox` |
//! | [`PrimitiveCreation::create_cylindrical_box`] | `CreateCylindricalBox` |
//! | [`PrimitiveCreation::create_cone`] | protected `CreateCone` |
//! | [`PrimitiveCreation::create_cylinder`] | `CreateCylinder` |
//! | `conic_solid` (private) | static `sm_CreateConicSolid` |
//! | [`PrimitiveCreation::create_sphere`] | protected `CreateSphere` |
//! | [`PrimitiveCreation::create_torus`] | protected `CreateTorus` |
//! | [`PrimitiveCreation::boolean_2d`] | `Boolean2D` |
//! | [`PrimitiveCreation::create_linear_sweep`] | protected curve `CreateLinearSweep` |
//! | [`PrimitiveCreation::create_sphere_no_pole`] | `CreateSphereNoPole` |
//! | [`PrimitiveCreation::create_cone_elliptic_ends`] | `CreateConeEllipticEnds` |
//! | [`analytic_rotational_sweep`] | `sm_CreateAnalyticRotationalSweep` |
//! | [`coplanar_with_axis`] | (not upstream, WR-776) |
//!
//! Deviations: missing topology edits return Unported at their first call.
//! Mutations after that call are deferred; no success is claimed for those paths.
//! Analytic cone and torus objects stay concrete until Surface dispatch supports
//! them. `SmBrep` is caller-owned; edits retain upstream edit-mode side effects.
//! Face construction uses caller notification records, attributes and identity keys.
//! No recursion.
//! Not upstream (WR-776): [`analytic_rotational_sweep`] makes its cone only for a line in
//! one plane with the axis ([`coplanar_with_axis`]); upstream makes the cone through the
//! end circles of a line skew to the axis too, which sweeps a hyperboloid of one sheet. A
//! skew line is refused here (a described failure, `SM_ERR` status) before any edit, so
//! the caller gives it its surface of revolution.
//! Not upstream (WR-18515): [`PrimitiveCreation::create_linear_sweep`] without end caps
//! stitches its walls in the first pass only ([`stitch_open`]); upstream's second pass
//! squeezed out a profile edge shorter than twenty times the first pass's tolerance.
//! Not upstream (WR-565, tangency-labs/solidcore#1477, opt-in
//! `Kernel::fixes.linear_sweep_arc_is_cylinder`; SolidCraft change, tangency-labs/smlib
//! 12918e9): [`PrimitiveCreation::create_linear_sweep`] makes a circular arc short of a
//! whole turn that is swept square to its plane a cylinder (`arc_sweep_cylinder`), where
//! upstream makes it an `SmSurfOfExtrusion`.
//! Not upstream (SolidCraft #31191): [`PrimitiveCreation::create_linear_sweep`] makes a line
//! that is neither square nor parallel to the sweep direction its exact plane, bounded by the
//! parallelogram the line sweeps (`oblique_line_wall`), where upstream makes it an
//! `SmSurfOfExtrusion`: a flat wall kept as a spline, which every intersection with it then
//! paid for.
//! Not upstream (WR-576, tangency-labs/solidcore#1507; SolidCraft change,
//! tangency-labs/smlib fd59111): [`PrimitiveCreation::create_linear_sweep`] tests a profile curve for an arc
//! to the zero an `SmCylinder`'s own check holds its generating curve to (`arc_zero`),
//! not to the B-rep's tolerance.
//! Not upstream (SolidCraft #11394): [`PrimitiveCreation::create_linear_sweep`] takes no
//! polynomial B-spline for an arc (`profile_arc`). Such a curve lies on no circle, and the
//! arc test's samples cannot tell a piece that turns little from the circle through three
//! of its points, so its wall is its own surface of extrusion.
//! Not upstream (SolidCraft #17462): a cylinder [`PrimitiveCreation::create_linear_sweep`]
//! makes from an arc within the B-rep's tolerance of square to the sweep has the sweep
//! direction as its axis and its origin in the profile's plane (`square_to_sweep`), not
//! the arc fit's normal, which a very short arc leaves off the sweep, when the squared
//! circle is certified to stay within the arc zero of the circle the arc test accepted:
//! the convex hull of the profile's control points close to that plane, and the circle's
//! in-plane change, `r (t² + |xa ya| / cx + ...)` plus its rounding, within what is
//! left. Otherwise the fit's frame stays, as upstream.
//! Not upstream (WR-596; the fork's tangency-labs/smlib 0df62c8, 35008b1, 449c81c):
//! [`PrimitiveCreation::create_box`] returns each face's and the stitch's status and skips
//! sides of zero extent, as the fork's `AddBoxFace` does; upstream drops them and returns
//! success with whatever faces were made.
pub(crate) use ::solidcore_brep5::primitive::primitive_creation::p1::primitives::*;
use crate::methods::*;

use super::PrimitiveCreation;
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

fn create_face(k: &mut Kernel, b: &mut Brep, surface: Surface, domain: Extent2d) -> Result<()> {
    create_face_id(k, b, surface, domain).map(|_| ())
}

fn create_face_strict(
    k: &mut Kernel,
    b: &mut Brep,
    surface: Surface,
    domain: Extent2d,
) -> Result<()> {
    with_face_env(k, b, |k, b, fenv| {
        crate::topology::brep::p8::create_face_in_region_from_surface_strict(
            k,
            b,
            None,
            Some(surface),
            &domain,
            fenv,
        )
        .map(|made| made.face)
    })
    .map(|_| ())
}

fn stitch(k: &mut Kernel, b: &mut Brep) -> Result<()> {
    stitch_with_keys(k, b, &crate::topology::loopuse::notify_ref)
}

fn stitch_with_keys(
    k: &mut Kernel,
    b: &mut Brep,
    key_of: &dyn Fn(crate::error::EntityRef) -> crate::geom::object::ObjectRef,
) -> Result<()> {
    stitch_faces_of(k, b, key_of, None)
}

/// Stitches the faces of a box's or a cylinder's solid. `outside` is a face use on the
/// solid's outside ([`side_away_from`]) when the B-rep was empty before the solid's faces
/// were made ([`is_empty`]), the solid is one the closing glue's ray leaves nothing in
/// ([`one_solid_as_built`]) and the faces say which side that is.
///
/// With it the glue that closes the solid's shell fires no ray to tell which half of the
/// region it splits is the infinite one
/// ([`stitch_and_orient_one_solid`](crate::topology::brep::p5::stitch_and_orient_one_solid)):
/// - the solid is alone, so the region split is the infinite one and the half outside the
///   solid is the infinite half; in a B-rep that holds anything else the solid may lie
///   inside another shell, and the closing glue's search also places the wire and vertex
///   shells already there;
/// - the solid is convex, so every point of it off a face's plane is on that face's inner
///   side, and the side of the face away from such a point is outside.
///
/// The stitch's end reads the infinite region off `outside` too, where the shell closed
/// (no ray either). Without `outside` the solid is stitched as every stitch is, and so is
/// every cone.
fn stitch_solid(k: &mut Kernel, b: &mut Brep, outside: Option<FaceuseId>) -> Result<()> {
    stitch_faces_of(k, b, &crate::topology::loopuse::notify_ref, outside)
}

fn stitch_faces_of(
    k: &mut Kernel,
    b: &mut Brep,
    key_of: &dyn Fn(crate::error::EntityRef) -> crate::geom::object::ObjectRef,
    outside: Option<FaceuseId>,
) -> Result<()> {
    use crate::query::brep::BrepIdentity;
    use crate::topology::brep::p5::{
        stitch_and_orient_one_solid, stitch_and_orient_with_identity, StitchAndOrientOptions,
    };
    let keys = |object| crate::topology::brep::p2::caller_cache_key(key_of, object);
    let identity = Some(BrepIdentity {
        keys: &keys,
        ..BrepIdentity::default()
    });
    let options = StitchAndOrientOptions::default();
    match outside {
        Some(outside) => stitch_and_orient_one_solid(k, b, &options, identity, outside),
        None => stitch_and_orient_with_identity(k, b, &options, identity),
    }
}

/// Stitches a capped linear sweep whose walls and caps share identical profile curves strictly
/// within `b.tolerance()`, without squeezing short profile edges or splitting edges at nearby
/// vertices.
fn stitch_exact_sweep(k: &mut Kernel, b: &mut Brep) -> Result<()> {
    use crate::query::brep::BrepIdentity;
    use crate::topology::brep::p5::stitch_and_orient_exact_sweep;
    let keys = |object| {
        crate::topology::brep::p2::caller_cache_key(&crate::topology::loopuse::notify_ref, object)
    };
    let identity = Some(BrepIdentity {
        keys: &keys,
        ..BrepIdentity::default()
    });
    stitch_and_orient_exact_sweep(k, b, identity)
}

/// Stitches the walls of an uncapped sweep, whose lamina edges are the profile's two
/// copies by construction, in the first pass only
/// ([`stitch_and_orient_open`](crate::topology::brep::p5::stitch_and_orient_open)): the
/// walls meet at the profile's shared curve ends, and the second pass would squeeze out
/// a profile edge shorter than its tolerance, leaving the wall's loop open. Not upstream
/// (WR-18515).
fn stitch_open(k: &mut Kernel, b: &mut Brep) -> Result<()> {
    use crate::query::brep::BrepIdentity;
    use crate::topology::brep::p5::{stitch_and_orient_open, StitchAndOrientOptions};
    let keys = |object| {
        crate::topology::brep::p2::caller_cache_key(&crate::topology::loopuse::notify_ref, object)
    };
    let identity = Some(BrepIdentity {
        keys: &keys,
        ..BrepIdentity::default()
    });
    stitch_and_orient_open(k, b, &StitchAndOrientOptions::default(), identity)
}

/// `CreatePlanarFaceWith3DCurves`; `None` when the curves bound no face.
fn planar_face(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    curves: &[Curve],
    tolerance: f64,
) -> Result<Option<FaceId>> {
    with_face_env(k, b, |k, b, fenv| {
        crate::topology::brep::p8::create_planar_face_with_3d_curves(
            k, b, region, curves, tolerance, fenv,
        )
    })
}
pub(super) fn planar_faces(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    curves: &[Curve],
    tolerance: f64,
) -> Result<Vec<FaceId>> {
    with_face_env(k, b, |k, b, fenv| {
        crate::topology::brep::p8::create_planar_faces_with_3d_curves(
            k, b, region, curves, tolerance, fenv,
        )
    })
}
fn cone_face(k: &mut Kernel, b: &mut Brep, surface: &Cone, domain: Extent2d) -> Result<FaceId> {
    create_face_id(k, b, Surface::from(surface.clone()), domain)
}
fn torus_face(k: &mut Kernel, b: &mut Brep, surface: &Torus, domain: Extent2d) -> Result<FaceId> {
    create_face_id(k, b, Surface::from(surface.clone()), domain)
}
fn extrusion_face(
    k: &mut Kernel,
    b: &mut Brep,
    surface: &crate::surface::surf_of_extrusion::p1::SurfOfExtrusion,
    domain: Extent2d,
) -> Result<()> {
    create_face(k, b, Surface::from(surface.clone()), domain)
}
fn trimmed_face(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    curves: Vec<Curve>,
    surface: Surface,
    domain: Extent2d,
    notifications: &mut NotifyEnv<'_>,
) -> Result<FaceId> {
    detailed_face(
        k,
        b,
        region,
        crate::topology::face::p2::FaceCurves {
            curve_loops: vec![4],
            curve_orients: vec![OrientType::Same; 4],
            curves_3d: Some(curves),
            ..Default::default()
        },
        surface,
        domain,
        notifications,
    )
}

/// [`create_face_id`] of a whole sphere or torus made alone in an empty B-rep
/// ([`is_empty`]), whose face closes the solid by itself: `outside` is the orientation of
/// the face use outside that solid ([`outward_orientation`]), and the face's split of the
/// infinite region takes that face use's half as the infinite one with no ray fired
/// ([`crate::topology::brep::p8::create_face_from_surface_outside`]); `None` searches.
/// With no search, the face's seams are given the trims the search leaves on them
/// ([`crate::heal::stitch::p2::seam_trims`]).
fn closed_face(
    k: &mut Kernel,
    b: &mut Brep,
    surface: Surface,
    domain: Extent2d,
    outside: Option<OrientType>,
) -> Result<FaceId> {
    let face = with_face_env(k, b, |k, b, fenv| {
        crate::topology::brep::p8::create_face_from_surface_outside(
            k, b, surface, &domain, outside, fenv,
        )
    })?;
    if outside.is_some() {
        crate::heal::stitch::p2::seam_trims(k, b)?;
    }
    Ok(face)
}

fn create_face_id(
    k: &mut Kernel,
    b: &mut Brep,
    surface: Surface,
    domain: Extent2d,
) -> Result<FaceId> {
    with_face_env(k, b, |k, b, fenv| {
        crate::topology::brep::p8::create_face_from_surface(k, b, Some(surface), &domain, fenv)
    })
}
/// Face construction under the same caller identities as its trimmed neighbours.
fn create_face_with_notifications(
    k: &mut Kernel,
    b: &mut Brep,
    surface: Surface,
    domain: Extent2d,
    notifications: &mut NotifyEnv<'_>,
) -> Result<FaceId> {
    let key_of = notifications.key_of;
    let mut marks = crate::topology::topology_traverser::Marks::default();
    let this_face = |face| key_of(crate::error::EntityRef::Face(face));
    let mut fenv = crate::topology::brep::p8::FaceBuildEnv {
        env: notifications,
        marks: &mut marks,
        this_face: &this_face,
    };
    crate::topology::brep::p8::create_face_from_surface(k, b, Some(surface), &domain, &mut fenv)
}
pub(super) fn detailed_face(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    boundary: crate::topology::face::p2::FaceCurves,
    surface: Surface,
    domain: Extent2d,
    notifications: &mut NotifyEnv<'_>,
) -> Result<FaceId> {
    detailed_face_with_owners(
        k,
        b,
        region,
        boundary,
        surface,
        domain,
        notifications,
        &mut Vec::new(),
    )
}

#[allow(clippy::too_many_arguments)]
pub(super) fn detailed_face_with_owners(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    boundary: crate::topology::face::p2::FaceCurves,
    surface: Surface,
    domain: Extent2d,
    notifications: &mut NotifyEnv<'_>,
    owners: &mut Vec<Option<crate::topology::EdgeId>>,
) -> Result<FaceId> {
    use crate::topology::brep::p7::{make_face_with_curve_owners, FaceCurvesInput};
    let loops = boundary
        .curve_loops
        .into_iter()
        .map(|count| {
            usize::try_from(count).map_err(|_| {
                SolidError::invalid_input(
                    "primitive::primitive_creation::p1::detailed_face",
                    "loop count exceeds usize",
                )
            })
        })
        .collect::<Result<Vec<_>>>()?;
    let input = FaceCurvesInput {
        loops,
        curves_3d: boundary
            .curves_3d
            .map(|curves| curves.into_iter().map(Some).collect()),
        uv_curves: boundary.uv_curves,
        orientations: boundary.curve_orients,
        loop_points: boundary.loop_points,
    };
    let key_of = notifications.key_of;
    make_face_with_curve_owners(
        k,
        b,
        region,
        input,
        surface,
        &domain,
        OrientType::Same,
        None,
        &|face| key_of(crate::error::EntityRef::Face(face)),
        owners,
        notifications,
    )?
    .face
    .ok_or_else(|| {
        SolidError::primitive_broken_link(
            "primitive::primitive_creation::p1::detailed_face",
            "the face maker succeeded without its new face, though it fails with \"MakeFace made no face\" when it made none",
        )
    })
}
fn analytic_face(k: &mut Kernel, b: &mut Brep, surface: AnalyticSurface) -> Result<FaceId> {
    match surface {
        AnalyticSurface::Cone(surface) => {
            cone_face(k, b, &surface, surface.rev.base().natural_uv_domain())
        }
        AnalyticSurface::Sphere(surface) => {
            let domain = surface.base().base().natural_uv_domain();
            sphere_face(k, b, &surface, domain)
        }
        AnalyticSurface::Torus(surface) => {
            let domain = surface.base().base().natural_uv_domain();
            torus_face(k, b, &surface, domain)
        }
    }
}

fn sphere_face(k: &mut Kernel, b: &mut Brep, surface: &Sphere, domain: Extent2d) -> Result<FaceId> {
    create_face_id(k, b, Surface::from(surface.clone()), domain)
}

/// Static rectangular-face constructor. The tolerance is only used by release
/// assertions upstream; the new B-rep inherits its context's tolerance.
pub fn create_rectangle(
    k: &mut Kernel,
    _tolerance: f64,
    width: f64,
    height: f64,
    frame: &Axis2Placement,
) -> Result<Brep> {
    let p00 = frame.origin();
    let p10 = p00 + frame.x_axis() * width;
    let p01 = p00 + frame.y_axis() * height;
    let p11 = p10 + p01 - p00;
    let base = BSplineSurface::create_bilinear_surface(p00, p10, p01, p11)?;
    let plane = Surface::from(base).copy_and_add_analytics(k)?;
    let mut brep = new_brep(k)?;
    let domain = plane.natural_uv_domain_with_nurb(k)?;
    ignore_status(create_face(k, &mut brep, plane, domain))?;
    Ok(brep)
}

/// Static circular-face constructor. `tolerance` is passed to the planarity
/// check; it does not replace the context's B-rep tolerance.
pub fn create_circle(
    k: &mut Kernel,
    tolerance: f64,
    radius: f64,
    frame: &Axis2Placement,
) -> Result<Brep> {
    let mut brep = new_brep(k)?;
    let circle = circle_curve(radius, frame)?;
    brep.set_editing_enabled(true);
    let region = brep.infinite_region();
    if let Err(error) = planar_face(k, &mut brep, region, &[Curve::from(circle)], tolerance) {
        return Err(circle_error(error));
    }
    brep.set_editing_enabled(false);
    Ok(brep)
}

/// The six faces of [`PrimitiveCreation::create_box`] (`length`, `width`, `height`) and
/// their stitch; `propagate`: WR-596's statuses.
fn box_faces(
    k: &mut Kernel,
    brep: &mut Brep,
    [length, width, height]: [f64; 3],
    frame: &Axis2Placement,
) -> Result<()> {
    let alone = is_empty(brep) && one_solid_as_built(brep, frame, &[length, width, height]);
    let mut placement = Axis2Placement::new(frame.origin(), frame.x_axis(), frame.y_axis());
    let planes = [
        (frame.x_axis(), frame.y_axis(), length, width, height),
        (frame.y_axis(), frame.z_axis(), width, height, length),
        (frame.x_axis(), frame.z_axis(), length, height, -width),
    ];
    for (index, (x, y, u, v, offset)) in planes.into_iter().enumerate() {
        if index != 0 {
            placement.set_canonical(frame.origin(), x, y)?;
        }
        let domain = Extent2d::from_bounds(0.0, 0.0, u, v);
        for side in 0..2 {
            if side == 1 {
                placement.translate(placement.z_axis().unitize_or_z() * offset);
            }
            // `AddBoxFace`: no face on a side of zero extent; a plane or face that cannot be
            // made, or a face whose making fails after it was made, returns its status (the
            // face keeps its plane)
            if domain.x_length() == 0.0 || domain.y_length() == 0.0 {
                continue;
            }
            let mut plane = Plane::create_canonical(&placement)?;
            plane.adjust_step_uv_domain(&domain)?;
            let uv = plane.step_uv_domain();
            create_face(k, brep, Surface::from(plane), uv)?;
        }
    }
    // a box is convex: the outside of its first face is the side away from the middle of
    // its second, the face across the box from it
    let outside = match (alone, brep.face_list()) {
        (true, [first, across, ..]) => {
            side_away_from(k, brep, (*first, [0.5, 0.5]), (*across, [0.5, 0.5]))
        }
        _ => None,
    };
    stitch_solid(k, brep, outside)
}

impl PrimitiveCreation {
    /// Build six planar faces, then stitch and orient them (`CreateBox`).
    pub fn create_box(
        &mut self,
        k: &mut Kernel,
        brep: &mut Brep,
        length: f64,
        width: f64,
        height: f64,
        frame: &Axis2Placement,
    ) -> Result<()> {
        brep.set_editing_enabled(true);
        // (WR-596: the fork's `AddBoxFace`, every status returned; editing is turned off
        // again on every way out)
        let result = box_faces(k, brep, [length, width, height], frame);
        brep.set_editing_enabled(false);
        result
    }

    /// Cylindrical box validation, followed by the first trimmed plane edit.
    /// The angle bounds are degrees, with exact inclusive bounds upstream.
    /// `notifications` supplies the caller's topology records, attributes and keys.
    pub fn create_cylindrical_box(
        &mut self,
        k: &mut Kernel,
        brep: &mut Brep,
        dimensions: [f64; 5],
        frame: &Axis2Placement,
        notifications: &mut NotifyEnv<'_>,
    ) -> Result<()> {
        let [length, inner, outer, start, end] = dimensions;
        if !(length > EFF_ZERO
            && inner > EFF_ZERO
            && outer > inner + EFF_ZERO
            && (-360.0..=360.0).contains(&start)
            && end > start + EFF_ZERO
            && (0.0..=360.0).contains(&(end - start)))
        {
            return Err(SolidError::invalid_input(
                "primitive::primitive_creation::p1::create_cylindrical_box",
                "invalid length, radii or angular range",
            ));
        }
        // fork c8f6a31 (WR-662): every dropped status of CreateCylindricalBox is SER.
        brep.set_editing_enabled(true);
        let radians = core::f64::consts::PI / 180.0;
        let start_vec =
            frame.x_axis() * det::cos(start * radians) + frame.y_axis() * det::sin(start * radians);
        let mid = (start + end) / 2.0;
        let mid_vec =
            frame.x_axis() * det::cos(mid * radians) + frame.y_axis() * det::sin(mid * radians);
        let end_vec =
            frame.x_axis() * det::cos(end * radians) + frame.y_axis() * det::sin(end * radians);
        let delta = frame.z_axis() * length;
        let inner_points = [
            frame.origin() + start_vec * inner,
            frame.origin() + mid_vec * inner,
            frame.origin() + end_vec * inner,
        ];
        let outer_points = [
            frame.origin() + start_vec * outer,
            frame.origin() + mid_vec * outer,
            frame.origin() + end_vec * outer,
        ];
        let [a, b, c] = inner_points;
        let [d, e, f] = outer_points;
        let mut placement = *frame;
        for top in [false, true] {
            let (a, b, c, d, e, f) = if top {
                placement.translate(delta);
                (
                    a + delta,
                    b + delta,
                    c + delta,
                    d + delta,
                    e + delta,
                    f + delta,
                )
            } else {
                (a, b, c, d, e, f)
            };
            let mut plane = Plane::create_canonical(&placement)?;
            let domain = Extent2d::from_bounds(-outer, -outer, outer, outer);
            plane.adjust_step_uv_domain(&domain)?;
            let curves = vec![
                Curve::from(Line::from_points(a, d, 3)),
                Curve::from(Ellipse::circle_from_3_points(k, d, e, f, 3, false)?),
                Curve::from(Line::from_points(f, c, 3)),
                Curve::from(Ellipse::circle_from_3_points(k, c, b, a, 3, false)?),
            ];
            trimmed_face(
                k,
                brep,
                self.region(),
                curves,
                Surface::from(plane),
                domain,
                notifications,
            )?;
        }
        for radial in [start_vec, end_vec] {
            placement.set_canonical(frame.origin(), radial, frame.z_axis())?;
            let mut plane = Plane::create_canonical(&placement)?;
            plane.adjust_step_uv_domain(&Extent2d::from_bounds(inner, 0.0, outer, length))?;
            let domain = plane.natural_uv_domain();
            create_face_with_notifications(k, brep, Surface::from(plane), domain, notifications)?;
        }
        for radius in [inner, outer] {
            let mut cylinder = Cone::create_canonical_cylinder(k, frame, radius)?;
            cylinder.adjust_step_uv_domain(k, &Extent2d::from_bounds(start, 0.0, end, length))?;
            create_face_with_notifications(
                k,
                brep,
                Surface::from(cylinder.clone()),
                cylinder.rev.base().natural_uv_domain(),
                notifications,
            )?;
        }
        stitch_with_keys(k, brep, notifications.key_of)?;
        brep.set_editing_enabled(false);
        Ok(())
    }

    /// Full analytic cone; edit mode stays enabled, including on error.
    pub fn create_cone(
        &mut self,
        k: &mut Kernel,
        brep: &mut Brep,
        height: f64,
        base: f64,
        top: f64,
        frame: &Axis2Placement,
    ) -> Result<()> {
        brep.set_editing_enabled(true);
        let cone = Cone::create_canonical(k, frame, base, top, height, false, false)?;
        self.conic_solid(k, brep, &cone, base, top, None)
    }

    /// Solid cylinder of `radius` and `height` on the frame (`CreateCylinder`): the
    /// canonical cylinder bounded to `[0, 360] x [0, height]` and its planar caps. A
    /// height below `SM_EFF_ZERO` or a failed bound is `SM_ERR`; edit mode ends
    /// disabled on success.
    ///
    /// # Errors
    ///
    /// `SM_ERR` as above; those of the cylinder construction and of the solid.
    pub fn create_cylinder(
        &mut self,
        k: &mut Kernel,
        brep: &mut Brep,
        height: f64,
        radius: f64,
        frame: &Axis2Placement,
    ) -> Result<()> {
        const OP: &str = "primitive::primitive_creation::p1::create_cylinder";
        // empty entity maps - m_vMapToSame, m_vMapToHigher, m_vMapFromSame, and m_vMapFromLower
        self.init_entity_maps();

        if height < EFF_ZERO {
            return Err(SolidError::primitive(
                OP,
                PrimitiveFailure::HeightTooSmall {
                    height,
                    minimum: EFF_ZERO,
                },
            ));
        }

        brep.set_editing_enabled(true);

        // CreateCanonical makes an infinite cylinder; bound it to v in [0, dHeight]
        let mut cylinder = Cone::create_canonical_cylinder(k, frame, radius)?;
        let domain = Extent2d::from_bounds(0.0, 0.0, 360.0, height);
        match cylinder.adjust_step_uv_domain(k, &domain) {
            Ok(()) => {}
            Err(
                e @ (SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }),
            ) => return Err(e),
            Err(e) => {
                return Err(Failure::new(OP, PrimitiveFailure::CylinderDomainNotSet)
                    .caused_by(e)
                    .into_error());
            }
        }

        self.conic_solid(k, brep, &cylinder, radius, radius, Some((height, frame)))?;

        brep.set_editing_enabled(false);
        Ok(())
    }

    /// `sm_CreateConicSolid`: the face of a bounded cone or cylinder surface and planar
    /// caps at its ends (each cap's edge curve made only for a cap that is built),
    /// stitched when a cap is made.
    fn conic_solid(
        &mut self,
        k: &mut Kernel,
        brep: &mut Brep,
        cone: &Cone,
        base: f64,
        top: f64,
        cylinder: Option<(f64, &Axis2Placement)>,
    ) -> Result<()> {
        // (asked only for a cylinder, on its frame with its height: a cone's making is as
        // it was)
        let alone = cylinder.is_some_and(|(height, frame)| {
            is_empty(brep) && one_solid_as_built(brep, frame, &[base, top, height])
        });
        let domain = cone.rev.base().natural_uv_domain();
        let side = cone_face(k, brep, cone, domain)?;
        let tolerance = brep.tolerance();

        // make base face
        let base_face = if base > tolerance {
            // only make the edge curve for a cap that is built
            let base_edge = cone
                .create_iso_parametric_curve(k, SurfParamType::V, domain.min().y, None, false)?
                .curve;
            planar_face(k, brep, self.region(), &[base_edge], tolerance)?
        } else {
            None
        };
        let top_face = if top > tolerance {
            let top_edge = cone
                .create_iso_parametric_curve(k, SurfParamType::V, domain.max().y, None, false)?
                .curve;
            planar_face(k, brep, self.region(), &[top_edge], tolerance)?
        } else {
            None
        };
        if base_face.is_some() || top_face.is_some() {
            // a cylinder is convex: the outside of its side is away from the point of the
            // side half a turn on (a quarter and three quarters of the way round, clear of
            // the seam); a cone's solid is stitched as ever
            let outside = if alone {
                side_away_from(k, brep, (side, [0.25, 0.5]), (side, [0.75, 0.5]))
            } else {
                None
            };
            if cylinder.is_some() {
                stitch_solid(k, brep, outside)?;
            } else {
                stitch(k, brep)?;
            }
        }
        Ok(())
    }

    /// Full analytic sphere. Maps clear even if surface creation fails; the
    /// temporary edit mode restores on every exit.
    pub fn create_sphere(
        &mut self,
        k: &mut Kernel,
        brep: &mut Brep,
        radius: f64,
        frame: &Axis2Placement,
    ) -> Result<()> {
        self.init_entity_maps();
        let editing = brep.editing_enabled();
        brep.set_editing_enabled(true);
        let result = (|| {
            // (not upstream) alone in the B-rep, the sphere's outside is the side its
            // normal points away from its centre
            let alone = is_empty(brep);
            let surface = sphere_surface(k, frame, radius)?;
            let domain = surface.base().base().natural_uv_domain();
            let surface = Surface::from(surface);
            let centre = frame.origin();
            let outside = alone
                .then(|| outward_orientation(k, &surface, &domain, |_| centre))
                .flatten();
            closed_face(k, brep, surface, domain, outside).map(|_| ())
        })();
        brep.set_editing_enabled(editing);
        result
    }

    /// Full analytic torus, including the valid spindle representation.
    /// Maps clear and temporary edit mode restores even on constructor failure.
    ///
    /// A horn torus (`minor == major`, the rule [`Self::create_partial_torus`] uses to
    /// start its circle at -180 degrees) has its tube's angle run from -180 to 180
    /// degrees: the tube starts at the axis, so the pole where it touches the axis lies
    /// on the tube's seam, on the face's boundary, and not on an interior knot line,
    /// which the surface check refuses as an internal pole (SolidCraft #20428).
    pub fn create_torus(
        &mut self,
        k: &mut Kernel,
        brep: &mut Brep,
        major: f64,
        minor: f64,
        frame: &Axis2Placement,
    ) -> Result<()> {
        self.init_entity_maps();
        let editing = brep.editing_enabled();
        brep.set_editing_enabled(true);
        let result = (|| {
            let alone = is_empty(brep);
            let horn = (minor == major).then(|| Extent2d::from_bounds(0.0, -180.0, 360.0, 180.0));
            let torus = Torus::create_canonical(
                k,
                frame,
                major,
                minor,
                TorusOptions::default(),
                horn.as_ref(),
            )?;
            let domain = torus.base().base().natural_uv_domain();
            // (not upstream) a ring torus alone in the B-rep: its outside is the side its
            // normal points away from the middle of its tube
            let ring = alone && minor > 0.0 && minor < major;
            let surface = Surface::from(torus);
            let (origin, axis) = (frame.origin(), frame.z_axis());
            let tube_middle = |p: Point3| {
                let off = p - origin;
                let radial = off - axis * off.dot(axis);
                match radial.unitize() {
                    Ok(radial) => origin + radial * major,
                    Err(_) => p,
                }
            };
            let outside = ring
                .then(|| outward_orientation(k, &surface, &domain, tube_middle))
                .flatten();
            closed_face(k, brep, surface, domain, outside).map(|_| ())
        })();
        brep.set_editing_enabled(editing);
        result
    }

    /// Planar boolean's ordered collection and empty-input early return. The
    /// result slot remains untouched on the empty path, including Difference.
    /// `notifications` belongs to the primary B-rep and its newly created faces.
    pub fn boolean_2d(
        &mut self,
        k: &mut Kernel,
        a: &mut Brep,
        b: &mut Brep,
        operation: Boolean2d,
        output: &mut Option<Brep>,
        marks: (
            &mut crate::topology::topology_traverser::Marks,
            &mut crate::topology::topology_traverser::Marks,
        ),
        notifications: &mut NotifyEnv<'_>,
    ) -> Result<()> {
        Self::boolean_2d_keyed(k, a, b, operation, output, marks, notifications, None)
    }

    /// [`Self::boolean_2d`] with `b`'s objects notified under `other_key_of` (disjoint
    /// from `notifications.key_of`'s identities of `a`'s) when given, else under
    /// `notifications.key_of` as well.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn boolean_2d_keyed(
        k: &mut Kernel,
        a: &mut Brep,
        b: &mut Brep,
        operation: Boolean2d,
        output: &mut Option<Brep>,
        marks: (
            &mut crate::topology::topology_traverser::Marks,
            &mut crate::topology::topology_traverser::Marks,
        ),
        notifications: &mut NotifyEnv<'_>,
        other_key_of: Option<&dyn Fn(crate::error::EntityRef) -> crate::geom::object::ObjectRef>,
    ) -> Result<()> {
        crate::profile::profile_scope!(k, "primitive::boolean_2d");
        // fork c8f6a31 (WR-662): Boolean2D's smgu_PlanePointDistance is SER.
        let previous = k.context.doing_boolean();
        let edit_a = a.editing_enabled();
        let edit_b = b.editing_enabled();
        let mut selected_result = false;
        k.context.set_doing_boolean(true);
        a.set_editing_enabled(true);
        b.set_editing_enabled(true);
        let result = (|| {
            let faces_a = crate::topology::brep::p1::faces(a, None)?;
            let faces_b = crate::topology::brep::p1::faces(b, None)?;
            let Some(&first) = faces_a.first() else {
                return Ok(());
            };
            if faces_b.is_empty() {
                return Ok(());
            }
            let op = BOOLEAN_2D;
            let tolerance = crate::math::max2(a.tolerance(), b.tolerance());
            let first_plane = a
                .face(first)?
                .surface
                .as_ref()
                .ok_or_else(|| SolidError::primitive(op, PrimitiveFailure::FaceWithoutSurface))?
                .is_planar(k, tolerance)?;
            if !first_plane.is_planar {
                return Err(SolidError::invalid_input(op, "non-planar first surface"));
            }
            for (brep, faces) in [
                (&*a, faces_a.get(1..).unwrap_or_default()),
                (&*b, faces_b.as_slice()),
            ] {
                for face in faces {
                    let other = brep
                        .face(*face)?
                        .surface
                        .as_ref()
                        .ok_or_else(|| {
                            SolidError::primitive(op, PrimitiveFailure::FaceWithoutSurface)
                        })?
                        .is_planar(k, tolerance)?;
                    if !other.is_planar {
                        return Err(SolidError::invalid_input(op, "non-planar surface"));
                    }
                    let d2 = crate::geom::geom_utility::p1::plane_point_distance(
                        first_plane.point,
                        first_plane.normal,
                        other.point,
                    )?;
                    let d1 = crate::geom::geom_utility::p1::plane_point_distance(
                        other.point,
                        other.normal,
                        first_plane.point,
                    )?;
                    if !(crate::math::max2(d2, d1) < tolerance * 2.0
                        && first_plane
                            .normal
                            .is_parallel_to(other.normal, EFF_ZERO_DEG))
                    {
                        return Err(SolidError::invalid_input(
                            op,
                            "surfaces are not coincident planes",
                        ));
                    }
                }
            }
            // extend the first surface's domain to cover all other face domains
            for (in_a, faces) in [
                (true, faces_a.get(1..).unwrap_or_default()),
                (false, faces_b.as_slice()),
            ] {
                for face in faces {
                    let brep: &Brep = if in_a { &*a } else { &*b };
                    let record = brep.face(*face)?;
                    let other_domain = record.uv_domain;
                    let other = record
                        .surface
                        .as_ref()
                        .ok_or_else(|| SolidError::primitive_broken_link(op, READ_SURFACE))?
                        .clone_for_evaluation()?;
                    let covered = cover_face_surface(
                        k,
                        a,
                        first,
                        &other,
                        tolerance * 2.0,
                        Some(&other_domain),
                    )?;
                    // Not upstream (WR-536): b's faces are rebuilt on copies of the first
                    // surface below: one it does not cover would carry edges far off its
                    // surface. Upstream ignores the failed cover.
                    if !covered {
                        return Err(SolidError::primitive(
                            op,
                            PrimitiveFailure::PlaneCannotCover,
                        ));
                    }
                }
            }
            // extend the rest of the surface domains to cover the first surface's domain
            let first_surface = a
                .face(first)?
                .surface
                .as_ref()
                .ok_or_else(|| SolidError::primitive_broken_link(op, FIRST_SURFACE))?
                .clone_for_evaluation()?;
            for (brep, faces) in [
                (&mut *a, faces_a.get(1..).unwrap_or_default()),
                (&mut *b, faces_b.as_slice()),
            ] {
                for face in faces {
                    let covered =
                        cover_face_surface(k, brep, *face, &first_surface, tolerance * 2.0, None)?;
                    // (WR-536) a plane that cannot be grown to cover the first face
                    if !covered {
                        return Err(SolidError::primitive(
                            op,
                            PrimitiveFailure::PlaneCannotCover,
                        ));
                    }
                }
            }
            super::boolean::finish(
                k,
                a,
                b,
                first,
                operation,
                output,
                marks,
                notifications,
                other_key_of,
            )?;
            selected_result = true;
            Ok(())
        })();
        k.context.set_doing_boolean(previous);
        a.set_editing_enabled(edit_a);
        b.set_editing_enabled(edit_b);
        if selected_result {
            if let Some(result) = output.as_mut() {
                result.set_editing_enabled(edit_a);
            }
        }
        result
    }
}

/// Not upstream (SolidCraft #31191): the wall of a line that is neither square nor
/// parallel to the sweep direction is its exact plane, bounded by its parallelogram
/// (upstream makes an `SmSurfOfExtrusion`). The four edges are the line itself, its copy
/// moved to the far end as the end cap's is (so the walls and the caps stitch on the same
/// curves as before), and the two lines its ends sweep; the face is made on the plane
/// through them, as the caps are (`planar_faces`), and faces along `t x d`, the line's
/// direction crossed with the sweep's, as the wall of a line square to the sweep does.
///
/// `false`, with nothing made, for a line whose parallelogram is no wider than the B-rep's
/// tolerance either way (the line's length or the sweep's distance times the sine of the
/// angle between them): a line along the sweep, or a sliver whose opposite edges the B-rep
/// cannot hold apart, which has no plane to lie on. Its wall stays the surface of
/// extrusion. The choice is made from these two widths before anything is built.
///
/// # Errors
///
/// Those of the curve copies, the lines, `planar_faces`, the normal and `swap_uv`.
fn oblique_line_wall(
    k: &mut Kernel,
    brep: &mut Brep,
    line: &Curve,
    (start, end): (Vec3, Vec3),
    sweep_dir: Vec3,
    distance: f64,
) -> Result<bool> {
    let along = end - start;
    let len = along.length();
    let across = along.cross(sweep_dir);
    // `len sin`, the gap between the lines the two ends sweep; `distance sin`, the gap
    // between the line and its far copy, is `width * distance / len`
    let width = across.length();
    let floor = brep.tolerance();
    // Written so that a NaN keeps the surface of extrusion.
    let wide = width > floor && width * distance > floor * len;
    if !wide {
        return Ok(false);
    }
    let offset = sweep_dir * distance;
    let mut translation = Axis2Placement::IDENTITY;
    translation.translate(offset);
    let mut far = line.copy(k)?;
    far.transform(k, &translation, None)?;
    let quad = [
        line.copy(k)?,
        Curve::from(Line::create_line_segment(3, end, end + offset, None)?),
        far,
        Curve::from(Line::create_line_segment(3, start + offset, start, None)?),
    ];
    // in the B-rep's infinite region, where the other walls are made
    let faces = planar_faces(k, brep, None, &quad, brep.tolerance())?;
    for face in faces {
        let Some(surface) = brep.face(face)?.surface.as_ref() else {
            continue;
        };
        let uv = surface.natural_uv_domain_with_nurb(k)?.mid();
        let normal = crate::query::brep::evaluate_surface_normal(k, Some(surface), uv)?;
        if normal.dot(across) < 0.0 {
            crate::topology::face::p1::swap_uv(k, brep, face)?;
        }
    }
    Ok(true)
}

impl PrimitiveCreation {
    /// The curve overload of `CreateLinearSweep`. It consumes the curves, chooses
    /// a rectangular plane for an orthogonal line, a cylinder for a full circle
    /// swept along its axis, and an extrusion otherwise. Topology edits defer.
    /// With `k.fixes.linear_sweep_arc_is_cylinder` (not upstream, WR-565) an arc
    /// short of a full circle swept along its axis is a cylinder too.
    /// The arc test is to the cylinder check's zero (`arc_zero`, not upstream, WR-576),
    /// not the B-rep's tolerance, and a polynomial B-spline is no arc (`profile_arc`, not
    /// upstream).
    pub fn create_linear_sweep(
        &mut self,
        k: &mut Kernel,
        brep: &mut Brep,
        curves: Vec<Curve>,
        direction: Vec3,
        distance: f64,
        cap_ends: bool,
    ) -> Result<()> {
        self.linear_sweep_with_cap(k, brep, curves, direction, distance, (cap_ends, None))
    }

    /// Sweep to an independently placed end profile, preserving side and cap order.
    /// The caller supplies the same profile translated by the sweep displacement.
    ///
    /// # Errors
    /// Those of the surfaces, planar caps and stitching.
    pub fn create_linear_sweep_to_cap(
        &mut self,
        k: &mut Kernel,
        brep: &mut Brep,
        profiles: (Vec<Curve>, Vec<Curve>),
        direction: Vec3,
        distance: f64,
    ) -> Result<()> {
        let (curves, end_curves) = profiles;
        self.linear_sweep_with_cap(
            k,
            brep,
            curves,
            direction,
            distance,
            (true, Some(end_curves)),
        )
    }

    fn linear_sweep_with_cap(
        &mut self,
        k: &mut Kernel,
        brep: &mut Brep,
        curves: Vec<Curve>,
        direction: Vec3,
        distance: f64,
        (cap_ends, end_profile): (bool, Option<Vec<Curve>>),
    ) -> Result<()> {
        use crate::geom::vector2d::Vec2;
        use crate::surface::surf_of_extrusion::p1::SurfOfExtrusion;
        // fork c8f6a31 (WR-662): CreateLinearSweep's dropped statuses are SER.
        let previous = k.context.doing_boolean();
        k.context.set_doing_boolean(true);
        let result = (|| {
            // Every surface and the end cap use this unit direction and a positive
            // length, so they meet. A negative distance sweeps against the direction.
            let mut sweep_dir = direction.unitize()?;
            let mut distance = distance;
            if distance < 0.0 {
                sweep_dir *= -1.0;
                distance = -distance;
            }
            let mut analytic_domain = Extent2d::from_bounds(0.0, 0.0, 1.0, distance);
            // A single full-circle sweep into an empty B-rep makes the same convex right cylinder
            // as `create_cylinder`, so `stitch_solid` can orient its shell without a closing ray.
            let was_empty = cap_ends && curves.len() == 1 && is_empty(brep);
            let mut single_cylinder: Option<FaceId> = None;
            for curve in &curves {
                let interval = match curve.kind() {
                    crate::curve::curve::CurveKind::Line(c) => c.step_interval(),
                    crate::curve::curve::CurveKind::Ellipse(c) => c.step_interval(),
                    crate::curve::curve::CurveKind::Hyperbola(c) => c.step_interval(),
                    crate::curve::curve::CurveKind::Parabola(c) => c.step_interval(),
                    _ => curve.natural_interval(),
                };
                analytic_domain.set_u_interval(&interval);
                let surface = if curve.is_linear(k, EFF_ZERO, false)?.linear {
                    let ends = curve.ends(k)?;
                    let tangent = (ends.end - ends.start).unitize_or_z();
                    if tangent.dot(sweep_dir).abs() < EFF_ZERO {
                        let len = (ends.end - ends.start).length();
                        let tol = brep.tolerance();
                        // Keep the underlying plane's natural UV patch wider than 2 * tol so
                        // `assert_valid` does not reject a narrow wall in `(tol, 2 * tol]` as
                        // having coincident opposite iso-boundaries; trim the face to `[0, u_max]`.
                        let (scale_x, u_max) = if tol > 0.0 && len > 0.0 && len <= 2.0 * tol {
                            let sx = 10.0 * tol;
                            (sx, len / sx)
                        } else {
                            (len, 1.0)
                        };
                        Some((
                            Surface::from(Plane::new(
                                ends.start,
                                tangent,
                                sweep_dir,
                                Vec2::new(scale_x, distance),
                                &Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0),
                            )),
                            Extent2d::from_bounds(0.0, 0.0, u_max, 1.0),
                        ))
                    } else if oblique_line_wall(
                        k,
                        brep,
                        curve,
                        (ends.start, ends.end),
                        sweep_dir,
                        distance,
                    )? {
                        continue;
                    } else {
                        None
                    }
                } else if let Some((mut frame, radius, start, end)) =
                    // Not upstream (WR-576, #1507): an arc only to the zero the
                    // cylinder's own check holds it to, and never a polynomial curve.
                    profile_arc(k, curve)?
                {
                    let angle = end - start;
                    // A right cylinder only fits if the cap, translated along the
                    // sweep direction, is within tolerance of its far edge.
                    if angle < 360.0 + brep.tolerance()
                        && angle > 360.0 - brep.tolerance()
                        && distance * frame.z_axis().cross(sweep_dir).length() <= brep.tolerance()
                    {
                        square_to_sweep(&mut frame, curve, radius, sweep_dir, arc_zero(k, curve)?)?;
                        let against = sweep_dir.dot(frame.z_axis()) < 0.0;
                        if against {
                            frame.rotate_about_axis_at_point(
                                180.0 * core::f64::consts::PI / 180.0,
                                frame.origin(),
                                frame.x_axis(),
                            );
                        }
                        if let Some(mut cylinder) =
                            ignored(Cone::create_canonical_cylinder(k, &frame, radius))?
                        {
                            cylinder.adjust_step_uv_domain(
                                k,
                                &Extent2d::from_bounds(0.0, 0.0, 360.0, distance),
                            )?;
                            let domain = cylinder.rev.base().natural_uv_domain();
                            let alone = was_empty
                                && one_solid_as_built(brep, &frame, &[radius, radius, distance]);
                            let side = cone_face(k, brep, &cylinder, domain)?;
                            if !cap_ends && against {
                                // Flipping the frame for a sweep against the arc's normal leaves
                                // the cylinder's normal pointing radially outward (-(t x d)).
                                // Reverse the face on uncapped sweeps so every wall follows
                                // t x d regardless of curve type or listing order (#31030).
                                crate::topology::face::p1::swap_uv(k, brep, side)?;
                            }
                            if alone {
                                single_cylinder = Some(side);
                            }
                            continue;
                        }
                    }
                    // Not upstream (WR-565, #1477): with the fix, an arc short of a
                    // whole turn swept square to its plane is a cylinder too.
                    if k.fixes.linear_sweep_arc_is_cylinder
                        && angle > 0.0
                        && angle <= 360.0 - brep.tolerance()
                        && distance * frame.z_axis().cross(sweep_dir).length() <= brep.tolerance()
                    {
                        square_to_sweep(&mut frame, curve, radius, sweep_dir, arc_zero(k, curve)?)?;
                        let against = sweep_dir.dot(frame.z_axis()) < 0.0;
                        if let Some(cylinder) =
                            arc_sweep_cylinder(k, frame, radius, (start, end), sweep_dir, distance)?
                        {
                            let domain = cylinder.rev.base().natural_uv_domain();
                            let side = cone_face(k, brep, &cylinder, domain)?;
                            if !cap_ends && against {
                                crate::topology::face::p1::swap_uv(k, brep, side)?;
                            }
                            continue;
                        }
                    }
                    None
                } else {
                    None
                };
                let Some((surface, domain)) = surface else {
                    let copy = curve.copy(k)?;
                    let mut extrusion = SurfOfExtrusion::create_canonical(k, copy, sweep_dir)?;
                    extrusion.adjust_step_uv_domain(k, &analytic_domain)?;
                    let domain = extrusion.base().natural_uv_domain();
                    extrusion_face(k, brep, &extrusion, domain)?;
                    continue;
                };
                create_face_strict(k, brep, surface, domain)?;
            }
            if cap_ends {
                planar_faces(k, brep, self.region(), &curves, brep.tolerance())?;
                let end_curves = if let Some(profile) = end_profile {
                    profile
                } else {
                    let mut translation = Axis2Placement::IDENTITY;
                    translation.translate(sweep_dir * distance);
                    let mut translated = Vec::new();
                    for curve in &curves {
                        let mut copy = curve.copy(k)?;
                        copy.transform(k, &translation, None)?;
                        translated.push(copy);
                    }
                    translated
                };
                planar_faces(k, brep, self.region(), &end_curves, brep.tolerance())?;
                let outside = if brep.face_list().len() == 3 {
                    single_cylinder.and_then(|side| {
                        side_away_from(k, brep, (side, [0.25, 0.5]), (side, [0.75, 0.5]))
                    })
                } else {
                    None
                };
                if outside.is_some() {
                    stitch_solid(k, brep, outside)?;
                } else {
                    stitch_exact_sweep(k, brep)?;
                }
            } else {
                // the profile's two copies stay open: the walls are a sheet
                stitch_open(k, brep)?;
            }
            brep.set_editing_enabled(false);
            Ok(())
        })();
        drop(curves);
        k.context.set_doing_boolean(previous);
        result
    }

    /// Assemble a sphere from two revolved centre patches and two trimmed caps,
    /// stitch at ten times the given tolerance, then translate to the centre.
    /// `notifications` supplies the caller's topology records, attributes and keys.
    pub fn create_sphere_no_pole(
        k: &mut Kernel,
        brep: &mut Brep,
        radius: f64,
        center: Vec3,
        tolerance: f64,
        notifications: &mut NotifyEnv<'_>,
    ) -> Result<()> {
        use crate::nurbs::crv_basic::ConicType;
        use crate::nurbs::crv_common::{circ_arc, Arc};
        use crate::nurbs::srf_common::revolved_srf;
        use crate::topology::face::p2::FaceCurves;
        let op = "primitive::primitive_creation::p1::create_sphere_no_pole";
        // fork c8f6a31 (WR-662): DropCurve, MakeFaceWithCurves and Transform are SER.
        let start = -(det::atan(0.8_f64 / 0.6) * (180.0 / core::f64::consts::PI));
        let mut arc = circ_arc(
            &Arc {
                center: Vec3::ZERO,
                x: Vec3::X,
                y: Vec3::Y,
                r: radius,
                start,
                end: -start,
            },
            ConicType::Quadratic,
        )?;
        let mut patch = revolved_srf(&mut arc, Vec3::ZERO, Vec3::Y, 180.0, ConicType::Quadratic)?;
        let first_surface = BSplineSurface::from_gw_nurb(&patch);
        let first = create_face_with_notifications(
            k,
            brep,
            Surface::from(first_surface.clone()),
            first_surface.natural_uv_domain(),
            notifications,
        )?;
        let first_edges = face_edges(k, brep, first)?;
        patch.rotate_at_pt(Vec3::ZERO, Vec3::Y, 180.0)?;
        let second_surface = BSplineSurface::from_gw_nurb(&patch);
        let second = create_face_with_notifications(
            k,
            brep,
            Surface::from(second_surface.clone()),
            second_surface.natural_uv_domain(),
            notifications,
        )?;
        let second_edges = face_edges(k, brep, second)?;
        let mut dropped = Vec::new();
        for (rotation, index) in [(-90.0, 3), (180.0, 1)] {
            patch.rotate_at_pt(Vec3::ZERO, Vec3::X, rotation)?;
            let surface = Surface::from(BSplineSurface::from_gw_nurb(&patch));
            let domain = surface.natural_uv_domain_with_nurb(k)?;
            let mut boundary = FaceCurves {
                curve_loops: vec![2],
                curves_3d: Some(Vec::new()),
                uv_curves: Some(Vec::new()),
                ..FaceCurves::default()
            };
            for (edges, face) in [(&first_edges, first), (&second_edges, second)] {
                let edge = *edges
                    .get(index)
                    .ok_or_else(|| SolidError::invalid_input(op, "sphere patch boundary order"))?;
                let original = brep
                    .edge(edge)?
                    .curve
                    .as_ref()
                    .ok_or_else(|| SolidError::primitive_broken_link(op, PATCH_EDGE_CURVE))?;
                let copy = original.copy(k)?;
                drop_uv_curves(k, &surface, &copy, tolerance, &mut dropped)?;
                let uv = dropped
                    .first()
                    .ok_or_else(|| {
                        SolidError::primitive(
                            op,
                            PrimitiveFailure::SphereEdgeNotDropped { tolerance },
                        )
                    })?
                    .copy(k)?;
                let edgeuse =
                    crate::topology::edge::upward_edgeuse_of_face(brep, edge, Some(face))?
                        .ok_or_else(|| SolidError::primitive_broken_link(op, PATCH_EDGE_USE))?;
                let orient = crate::topology::edgeuse::p1::orientation(brep, edgeuse)?;
                boundary.curve_orients.push(if orient == OrientType::Same {
                    OrientType::Opposite
                } else {
                    OrientType::Same
                });
                if let Some(curves) = boundary.curves_3d.as_mut() {
                    curves.push(copy);
                }
                if let Some(curves) = boundary.uv_curves.as_mut() {
                    curves.push(uv);
                }
            }
            detailed_face(
                k,
                brep,
                brep.infinite_region(),
                boundary,
                surface,
                domain,
                notifications,
            )?;
        }
        let keys =
            |object| crate::topology::brep::p2::caller_cache_key(notifications.key_of, object);
        let identity = crate::query::brep::BrepIdentity {
            keys: &keys,
            ..crate::query::brep::BrepIdentity::default()
        };
        let status = match crate::topology::brep::p4::stitch_faces_with_identity(
            k,
            brep,
            10.0 * tolerance,
            None,
            false,
            Some(identity),
        )
        .map(drop)
        {
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            other => other,
        };
        let mut translation = Axis2Placement::IDENTITY;
        translation.translate(center);
        crate::topology::brep::p5::transform_with_notifications(
            k,
            brep,
            &translation,
            None,
            true,
            Some(notifications),
        )?;
        status
    }

    /// Elliptic-ended cone. NLib errors map to `SM_ERR` before any B-rep edit (the error
    /// is the cause).
    pub fn create_cone_elliptic_ends(
        k: &mut Kernel,
        brep: &mut Brep,
        inputs: &crate::nurbs::srf_nurb::EllipticCone,
        cap_ends: bool,
    ) -> Result<()> {
        use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;
        let nurb = crate::nurbs::srf_nurb::cone_elliptic_ends(inputs).map_err(|e| {
            Failure::new(
                "primitive::primitive_creation::p1::create_cone_elliptic_ends",
                PrimitiveFailure::ConeSurfaceNotMade,
            )
            .caused_by(e)
            .into_error()
        })?;
        let surface = BSplineSurface::from_gw_nurb(&nurb);
        create_face(
            k,
            brep,
            Surface::from(surface.clone()),
            surface.natural_uv_domain(),
        )?;
        if !cap_ends {
            return Ok(());
        }
        let mut front = surface
            .create_iso_parametric_curve(k, SurfParamType::U, 0.0, IsoCurveOptions::default())?
            .curve;
        let rear = surface
            .create_iso_parametric_curve(k, SurfParamType::U, 1.0, IsoCurveOptions::default())?
            .curve;
        let interval = front.natural_interval();
        // fork c8f6a31 (WR-662): SER(pFrontEllipse->ReverseParameterization(..)).
        front.reverse_parameterization(&interval)?;
        planar_face(
            k,
            brep,
            brep.infinite_region(),
            &[Curve::from(front)],
            0.001,
        )?;
        planar_face(k, brep, brep.infinite_region(), &[Curve::from(rear)], 0.001)?;
        stitch(k, brep)
    }
}

/// Create an analytic rotational sweep (`sm_CreateAnalyticRotationalSweep`).
/// Lines on the axis, interior axis crossings and unsuitable circular arcs return
/// `SM_ERR`; topology construction defers at its exact owning unit. Not upstream
/// (WR-776): a line skew to the axis and neither parallel nor square to it
/// ([`coplanar_with_axis`] at the B-rep's tolerance) fails, described, before any edit,
/// where upstream makes it the cone through its end circles.
pub fn analytic_rotational_sweep(
    k: &mut Kernel,
    brep: &mut Brep,
    curve: &Curve,
    axis_base: Point3,
    axis: Vec3,
) -> Result<()> {
    use crate::curve::curve::Curve;
    use crate::curve::line::Line;
    use crate::geom::geom_utility::p1::{line_closest_point, line_point_distance};
    use crate::geom::solution_array::SolutionType;
    use crate::math::EFF_ZERO_SQRT;
    let op = ANALYTIC_SWEEP;
    // fork c8f6a31 (WR-662): AdjustSTEPUVDomain, GlobalCurveIntersect and
    // ComputeCrvsNormal are SER.
    let tol = brep.tolerance();
    let ends = curve.ends(k)?;
    let (start_distance, _) = line_point_distance(axis_base, axis, ends.start);
    let (end_distance, _) = line_point_distance(axis_base, axis, ends.end);
    let mut analytic = None;
    if curve.is_linear(k, EFF_ZERO, false)?.linear {
        let length = (ends.end - ends.start).length();
        if length < tol {
            return Err(SolidError::invalid_input(
                op,
                "line shorter than B-rep tolerance",
            ));
        }
        let line = (ends.end - ends.start) / length;
        let scale = crate::math::max4(start_distance, end_distance, length, EFF_ZERO_SQRT);
        let angle = tol / scale * (180.0 / core::f64::consts::PI);
        if line.is_parallel_to(axis, angle) {
            if start_distance <= tol {
                return Err(sweep_refused(AnalyticSweepRefusal::LineOnAxis));
            }
            let y = line.cross(ends.start - axis_base).unitize()?;
            let x = y.cross(line);
            let base = axis_base + axis * line_closest_point(axis_base, axis, ends.start);
            let frame = Axis2Placement::new(base, x, y);
            if let Some(mut cylinder) =
                ignored(Cone::create_canonical_cylinder(k, &frame, start_distance))?
            {
                cylinder
                    .adjust_step_uv_domain(k, &Extent2d::from_bounds(0.0, 0.0, 360.0, length))?;
                analytic = Some(AnalyticSurface::Cone(cylinder));
            }
        } else if line.is_perpendicular_to(axis, angle) {
            let base = axis_base + axis * line_closest_point(axis_base, axis, ends.start);
            let end_radius = line_point_distance(axis_base, axis, ends.end).0;
            let radial = if start_distance > end_radius {
                line * -1.0
            } else {
                line
            };
            let frame = Axis2Placement::new(base, radial, axis.cross(radial));
            let zero = crate::geom::tol::scaled_zero2(&ends.start, &ends.end);
            let mut circles = Vec::new();
            for radius in [start_distance, end_radius] {
                if radius > zero {
                    circles.push(Curve::from(Ellipse::create_canonical_circle(
                        k, &frame, radius, None, None,
                    )?));
                }
            }
            return match planar_face(k, brep, brep.infinite_region(), &circles, tol) {
                Ok(_) => Ok(()),
                Err(e) if e.is_unported_or_cancelled() => Err(e),
                Err(e) => Err(swept_face_not_made(e)),
            };
        } else {
            // Not upstream (WR-776): a line skew to the axis sweeps a hyperboloid, not the
            // cone through its end circles
            if !coplanar_with_axis(axis_base, axis, ends.start, ends.end, tol) {
                return Err(sweep_refused(AnalyticSweepRefusal::LineSkewToAxis));
            }
            let (bottom_radius, bottom_parameter) =
                line_point_distance(axis_base, axis, ends.start);
            let (top_radius, top_parameter) = line_point_distance(axis_base, axis, ends.end);
            let axis_line = Curve::from(Line::infinite(axis_base, axis, 3, false));
            let solutions = axis_line.global_curve_intersect(
                k,
                &axis_line.natural_interval(),
                curve,
                &curve.natural_interval(),
                tol,
                &intersection_options(axis_line.natural_interval(), curve.natural_interval()),
            )?;
            {
                if !solutions.is_empty() {
                    let first = solutions.get_at(0)?;
                    if first.solution_type == SolutionType::SingleValue {
                        let interval = curve.natural_interval();
                        let param_tol = EFF_ZERO_SQRT / 100.0 * (1.0 + interval.length());
                        let t = first.start.param(1)?;
                        if !((interval.min() - t).abs() < param_tol
                            || (interval.max() - t).abs() < param_tol)
                        {
                            return Err(sweep_refused(AnalyticSweepRefusal::CrossesAxis));
                        }
                    } else if first.solution_type == SolutionType::RangeOfValues {
                        return Err(sweep_refused(AnalyticSweepRefusal::RunsAlongAxis));
                    }
                }
            }
            let bottom = axis_line.evaluate_point(k, bottom_parameter)?;
            let top = axis_line.evaluate_point(k, top_parameter)?;
            let height = (bottom - top).length();
            let tmp = if axis.dot(line) < 0.0 {
                axis * -1.0
            } else {
                axis
            };
            let y = tmp.cross(ends.start - axis_base).unitize()?;
            let frame = Axis2Placement::new(bottom, y.cross(tmp), y);
            if let Some(cone) = ignored(Cone::create_canonical(
                k,
                &frame,
                bottom_radius,
                top_radius,
                height,
                false,
                false,
            ))? {
                analytic = Some(AnalyticSurface::Cone(cone));
            }
        }
    } else if let Some((frame, radius, start, end)) = curve.is_arc(k, 8, tol)? {
        let angle = end - start;
        if angle < 180.0 + tol && angle > 180.0 - tol {
            if start_distance > tol || end_distance > tol {
                let distance = if start_distance > tol {
                    start_distance
                } else {
                    end_distance
                };
                return Err(sweep_refused(AnalyticSweepRefusal::HalfCircleEndOffAxis {
                    distance,
                    tolerance: tol,
                }));
            }
            if let Some(sphere) = ignored(sphere_surface(k, &frame, radius))? {
                analytic = Some(AnalyticSurface::Sphere(sphere));
            }
        } else if angle < 360.0 + tol && angle > 360.0 - tol {
            let axis_line = Curve::from(Line::infinite(axis_base, axis, 3, false));
            let solutions = axis_line.global_curve_intersect(
                k,
                &axis_line.natural_interval(),
                curve,
                &curve.natural_interval(),
                tol,
                &intersection_options(axis_line.natural_interval(), curve.natural_interval()),
            )?;
            {
                if !solutions.is_empty() {
                    return Err(sweep_refused(AnalyticSweepRefusal::FullCircleMeetsAxis));
                }
            }
            let (major, param) = line_point_distance(axis_base, axis, frame.origin());
            let origin = axis_base + axis * param;
            let normal =
                crate::curve::curve::p3::compute_crvs_normal(k, core::slice::from_ref(curve))?;
            let frame = Axis2Placement::new(origin, normal, normal.cross(axis));
            if let Some(torus) = ignored(Torus::create_canonical(
                k,
                &frame,
                major,
                radius,
                TorusOptions::default(),
                None,
            ))? {
                analytic = Some(AnalyticSurface::Torus(torus));
            }
        } else {
            return Err(sweep_refused(AnalyticSweepRefusal::ArcNotHalfOrFull {
                angle,
            }));
        }
    } else {
        return Err(sweep_refused(AnalyticSweepRefusal::NotLineOrArc));
    }
    let Some(surface) = analytic else {
        return Err(SolidError::primitive(
            op,
            PrimitiveFailure::SweptSurfaceNotMade,
        ));
    };
    match analytic_face(k, brep, surface) {
        Ok(_) => Ok(()),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(e) => Err(swept_face_not_made(e)),
    }
}
