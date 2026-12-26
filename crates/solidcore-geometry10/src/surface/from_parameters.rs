// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A surface made from a record's numbers and a parameter box: the one constructor that
//! turns the plain data of a surface (a plane's origin and axes, a cone's frame, radius and
//! half angle, a spline's knots and points) and the box of its parameters it is wanted over
//! into the kernel's [`Surface`], for every layer that holds records (the conversion of a
//! body's faces, an intersection's tools).
//!
//! Not upstream: SolidCraft's composition (its SSI tool constructors and their record
//! entry), moved into the kernel so the record, conversion and modelling layers compute no
//! geometry (docs/layers.md §1). Every geometric step of it is here: angles from the record's
//! radians to the kernel's degrees, a plane's parameters scaled by its axes' lengths, a
//! cone's apex and its radii `h tan(half angle)` along the axis, the torus's tube angle from
//! its start, and a rational spline's homogeneous points divided by their weights.
//!
//! **Exact classes at bound 0** (owner rule 13564): a plane, cylinder, cone, sphere or torus
//! is made as that analytic kind, and is returned only once its NURBS form is proved to lie
//! on the implicit surface of the record's own numbers ([`lies_on`], to the rounding of
//! checking it), so the kernel's surface is the record's, not one near it. A spline is its
//! own definition.
//!
//! The parametrisation is the kernel's: a plane runs along its axes made unit with unit
//! scales (its parameters the record's times the axes' lengths, its v axis made square to its
//! u where the record's are off square within a placement's tolerance), a revolution in
//! degrees.
//!
//! Deviations: none (no upstream counterpart). No recursion.
pub(crate) use ::solidcore_geometry5::surface::from_parameters::*;
pub(crate) use ::solidcore_geometry7::surface::from_parameters::*;
use crate::methods::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::eval::{Frame, Surface as Record};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::math::gamma;
use crate::nurbs::math::{CPoint, NOW};
use crate::surface::cone::Cone;
use crate::surface::implicit::{lies_on, Implicit};
use crate::surface::plane::Plane;
use crate::surface::sphere::{Sphere, SphereOptions};
use crate::surface::surface::Surface;
use crate::surface::torus::{Torus, TorusOptions};

/// The surface the record's numbers `record` describe, over the box `domain`
/// (`[[u0, u1], [v0, v1]]` in the record's parameters: radians for angles), and that box in
/// the kernel's parameters (the face's uv domain). A spline's parameters are the kernel's:
/// the surface is its whole knot domain and the box is returned as given.
///
/// - **Plane:** the kernel's plane with unit axes along the record's, unit scales, over the
///   box scaled by the axes' lengths. The kernel's plane cannot hold a skew
///   parametrisation: axes off square by no more than its placement keeps (10⁻¹²) are read
///   with the v axis made square to the u axis, the normal and point set kept; axes further
///   off (a sheared part's) are the plane's bilinear spline over the box, at the record's own
///   parameters.
/// - **Cylinder:** about the frame's z through the origin moved by `v0` along it, over the
///   angles in degrees and the height `v1 - v0`.
/// - **Cone:** from its apex (where the radius is 0, `-radius_at_origin / tan` along z),
///   between the heights from it `v0 - apex` and `v1 - apex`, radii `h tan`, over the angles
///   in degrees. The record's cone runs through its apex into the other nappe (its radius
///   goes negative past it); the kernel's is one nappe, so a box reaching past the apex
///   (beyond the rounding of finding it) is refused, never clipped.
/// - **Sphere, torus:** over the angles in degrees, the torus's tube angle from its start.
///
/// # Errors
///
/// `InvalidInput` for numbers not finite, axes of no length or not square (a frame's; a plane's
/// may be skew, read as above, but not parallel), a box not increasing,
/// a cone of half angle not in `(0, pi/2)` or with its box past the apex, or a result whose
/// NURBS form is not proved on the record's surface; `Unsupported` for a ball patch (its label
/// has no parameters: its face's NURBS form is the surface) and a placed revolution; those of the kind's constructor and of [`lies_on`].
pub fn from_parameters(
    k: &Kernel,
    record: &Record,
    domain: [[f64; 2]; 2],
) -> Result<(Surface, Extent2d)> {
    let [u, v] = domain;
    // a plane a hair off square is read as its record squared, here and in every check below
    let squared = square_record_plane(record);
    let record = squared.as_ref().unwrap_or(record);
    let bad = |reason: &'static str| SolidError::invalid_input(OP, reason);
    let finite = |xs: &[f64]| xs.iter().all(|x| x.is_finite());
    let analytic = !matches!(
        record,
        Record::Spline { .. } | Record::RationalSpline { .. }
    );
    if analytic && !(finite(&[u[0], u[1], v[0], v[1]]) && u[0] < u[1] && v[0] < v[1]) {
        return Err(bad("the box is not finite and increasing"));
    }
    let deg = |r: [f64; 2]| [r[0].to_degrees(), r[1].to_degrees()];
    // at most a turn, to the rounding of the difference
    let turn = |r: [f64; 2], what: &'static str| {
        let rounding = gamma(2) * (r[0].abs() + r[1].abs()).max(core::f64::consts::TAU);
        if r[1] - r[0] - core::f64::consts::TAU > rounding {
            Err(bad(what))
        } else {
            Ok(())
        }
    };
    // the record's parameters to the kernel's STEP ones, by kind
    let step_of: Box<dyn Fn([f64; 2]) -> [f64; 2]>;
    let p3 = |a: [f64; 3]| Point3::new(a[0], a[1], a[2]);
    // a plane parametrised skew (a sheared part's): the kernel's plane holds no skew
    // parametrisation, so the face is its bilinear spline over the box, the same points at the
    // same parameters (SMLib's import reads such a face so too)
    if let Some((o, du, dv)) = skew_plane(record) {
        if !(finite(&[u[0], u[1], v[0], v[1]]) && u[0] < u[1] && v[0] < v[1]) {
            return Err(bad("the box is not finite and increasing"));
        }
        let at = |s: f64, t: f64| {
            let p = o + du * s + dv * t;
            [p.x, p.y, p.z, 1.0]
        };
        // the net spans the box grown by an eighth of its width on each side: a face's pcurves
        // may run a hair past its box (by its edges' tolerance), and a reader clamps a point
        // past the net to its edge, off the plane continued; the plane is exact anywhere, so
        // the larger net is the same surface, and the face's domain stays the box
        let grown = |r: [f64; 2]| {
            let pad = 0.125 * (r[1] - r[0]);
            [r[0] - pad, r[1] + pad]
        };
        let (nu, nv) = (grown(u), grown(v));
        let rows = vec![
            vec![at(nu[0], nv[0]), at(nu[0], nv[1])],
            vec![at(nu[1], nv[0]), at(nu[1], nv[1])],
        ];
        let s = spline(
            &[nu[0], nu[0], nu[1], nu[1]],
            &[nv[0], nv[0], nv[1], nv[1]],
            &rows,
            false,
        )?;
        return Ok((s, given(u, v)));
    }
    let (surface, implicit) = match record {
        Record::Plane {
            origin,
            u_axis,
            v_axis,
        } => {
            let (sf, i, [la, lb]) = plane(p3(*origin), p3(*u_axis), p3(*v_axis), u, v)?;
            step_of = Box::new(move |[a, b]| [a * la, b * lb]);
            (sf, i)
        }
        Record::PlaneThrough {
            origin,
            u_point,
            v_point,
        } => {
            let o = p3(*origin);
            let (sf, i, [la, lb]) = plane(o, p3(*u_point) - o, p3(*v_point) - o, u, v)?;
            step_of = Box::new(move |[a, b]| [a * la, b * lb]);
            (sf, i)
        }
        Record::Cylinder { frame, radius } => {
            let (fo, fx, fy, z) = axes(frame)?;
            if !(radius.is_finite() && *radius > 0.0) {
                return Err(bad("the radius is not finite and positive"));
            }
            turn(u, "the sweep is over a turn")?;
            let v0 = v[0];
            step_of = Box::new(move |[a, b]| [a.to_degrees(), b - v0]);
            let a = deg(u);
            let o = fo + z * v[0];
            let c = Cone::new_cylinder_bounded(
                o,
                fx,
                fy,
                *radius,
                a[0],
                a[1],
                v[1] - v[0],
                false,
                false,
                false,
            );
            let i = Implicit::Cone {
                origin: fo,
                axis: z,
                radius: *radius,
                tan_angle: 0.0,
            };
            (Surface::from(c), i)
        }
        Record::Cone {
            frame,
            radius_at_origin,
            half_angle,
        } => {
            let (fo, fx, fy, z) = axes(frame)?;
            if !(finite(&[*radius_at_origin, *half_angle])
                && *half_angle > 0.0
                && *half_angle < core::f64::consts::FRAC_PI_2)
            {
                return Err(bad("the half angle is not in (0, pi/2)"));
            }
            turn(u, "the sweep is over a turn")?;
            let t = det::tan(*half_angle);
            // the apex where the radius is 0, heights from it along z. The record's cone runs
            // through it (its radius goes negative past it, the other nappe); the kernel's is
            // one nappe, so a box reaching past the apex (beyond the rounding of finding it)
            // is refused, never clipped
            let at = -radius_at_origin / t;
            let rounding = gamma(4) * (at.abs() + v[0].abs());
            if v[0] - at < -rounding {
                return Err(bad("the box reaches past the cone's apex"));
            }
            let (h0, h1) = ((v[0] - at).max(0.0), v[1] - at);
            if h1 <= h0 {
                return Err(bad("the box has no height above the apex"));
            }
            let v0 = v[0];
            step_of = Box::new(move |[a, b]| [a.to_degrees(), b - v0]);
            let apex = fo + z * at;
            let pl = Axis2Placement::new(apex + z * h0, fx, fy);
            let mut c = Cone::create_canonical(k, &pl, h0 * t, h1 * t, h1 - h0, false, false)?;
            let a = deg(u);
            // the sweep as asked, a full turn included: its seam where the record's is
            c.adjust_step_uv_domain(k, &Extent2d::from_bounds(a[0], 0.0, a[1], h1 - h0))?;
            let i = Implicit::Cone {
                origin: fo,
                axis: z,
                radius: *radius_at_origin,
                tan_angle: t,
            };
            (Surface::from(c), i)
        }
        Record::Sphere { frame, radius } => {
            let (fo, fx, fy, _) = axes(frame)?;
            turn(u, "the sweep is over a turn")?;
            let pole = core::f64::consts::FRAC_PI_2;
            let rounding = gamma(2) * pole;
            if v[0] < -pole - rounding || v[1] > pole + rounding {
                return Err(bad("the latitude is past a pole"));
            }
            step_of = Box::new(|[a, b]| [a.to_degrees(), b.to_degrees()]);
            let (a, b) = (deg(u), deg(v));
            let anal = Extent2d::from_bounds(a[0], b[0], a[1], b[1]);
            let opts = SphereOptions {
                swap_uv: false,
                inside_out: false,
                circle_nurb: None,
            };
            let s = Sphere::new(k, fo, fx, fy, anal, *radius, opts)?;
            let i = Implicit::Sphere {
                centre: fo,
                radius: *radius,
            };
            (Surface::from(s), i)
        }
        Record::Torus {
            frame,
            major_radius,
            minor_radius,
            tube_start,
        } => {
            let (fo, fx, fy, z) = axes(frame)?;
            turn(u, "the sweep is over a turn")?;
            turn(v, "the tube angle is over a turn")?;
            let ts = *tube_start;
            step_of = Box::new(move |[a, b]| [a.to_degrees(), (b + ts).to_degrees()]);
            let (a, b) = (deg(u), deg([v[0] + tube_start, v[1] + tube_start]));
            let anal = Extent2d::from_bounds(a[0], b[0], a[1], b[1]);
            let t = Torus::new(
                k,
                fo,
                fx,
                fy,
                anal,
                *major_radius,
                *minor_radius,
                TorusOptions::default(),
            )?;
            let i = Implicit::Torus {
                centre: fo,
                axis: z,
                major: *major_radius,
                minor: *minor_radius,
            };
            (Surface::from(t), i)
        }
        Record::Spline {
            u_knots,
            v_knots,
            points,
        } => {
            let rows: Vec<Vec<[f64; 4]>> = points
                .iter()
                .map(|r| r.iter().map(|&[x, y, z]| [x, y, z, 1.0]).collect())
                .collect();
            let s = spline(u_knots, v_knots, &rows, false)?;
            in_knots(u, u_knots)?;
            in_knots(v, v_knots)?;
            return Ok((s, given(u, v)));
        }
        Record::RationalSpline {
            u_knots,
            v_knots,
            homogeneous,
        } => {
            let s = spline(u_knots, v_knots, homogeneous, true)?;
            in_knots(u, u_knots)?;
            in_knots(v, v_knots)?;
            return Ok((s, given(u, v)));
        }
        Record::BallPatch { .. } | Record::PlacedRevolution { .. } => {
            return Err(SolidError::Unsupported {
                operation: OP,
                reason: "a ball patch or placed revolution is made from its face's form",
            });
        }
    };
    let form = crate::blend::fillet_section::station::as_b_spline(k, &surface)?
        .ok_or_else(|| bad("the surface has no NURBS form"))?;
    if !lies_on(&form, &implicit)? {
        return Err(bad("the surface is off the record's numbers"));
    }
    // the domain: the kernel's STEP box is the record box's image
    let [a0, b0] = step_of([u[0], v[0]]);
    let [a1, b1] = step_of([u[1], v[1]]);
    let got = surface.step_uv_domain_with_nurb(k)?;
    let near = |x: f64, y: f64| (x - y).abs() <= gamma(8) * (x.abs() + y.abs());
    let (lo, hi) = (got.min(), got.max());
    if !(near(lo.x, a0.min(a1))
        && near(hi.x, a0.max(a1))
        && near(lo.y, b0.min(b1))
        && near(hi.y, b0.max(b1)))
    {
        return Err(bad("the kernel's domain is not the record's box"));
    }
    // the parametrisation: the record's points are the kernel's at the mapped parameters,
    // at the box's corners, its sides' middles and its middle
    evaluates_as_record(k, record, &surface, &form, u, v, &*step_of)?;
    let box_ = surface.natural_uv_domain_with_nurb(k)?;
    Ok((surface, box_))
}

/// The record's evaluator against the kernel's surface at the parameters `step_of` maps the
/// record's to (STEP, then the kernel's NURBS), on a 3 x 3 grid of `u x v` (its corners
/// included). The two agree within the rounding of evaluating them: the kernel's de Boor
/// evaluation of its form (`16 (p + q + 2)` operations on the net, as
/// [`crate::surface::implicit`]'s form checks) and the record's trigonometry (16 more), times
/// the larger of the net's and the points' size.
fn evaluates_as_record(
    k: &Kernel,
    record: &Record,
    surface: &Surface,
    form: &BSplineSurface,
    u: [f64; 2],
    v: [f64; 2],
    step_of: &dyn Fn([f64; 2]) -> [f64; 2],
) -> Result<()> {
    let bad = |reason: &'static str| SolidError::invalid_input(OP, reason);
    let eval =
        crate::eval::SurfaceEval::new(record).map_err(|_| bad("the record does not evaluate"))?;
    let net = form
        .gw_nurb()
        .ok_or_else(|| {
            SolidError::surface(
                OP,
                SurfaceFailure::Defect {
                    why: "the B-spline form has no NURB, though `lies_on` read the same form's NURB before this check and returned an error without it",
                },
            )
        })?;
    let (p, q) = net.degrees();
    let size = net.rows().flatten().fold(0.0_f64, |m, c| {
        let w = if c.w == NOW { 1.0 } else { c.w };
        m.max((c.x / w).abs())
            .max((c.y / w).abs())
            .max((c.z / w).abs())
    });
    let g = gamma(32 * (p + q + 3));
    for s in [0.0, 0.5, 1.0] {
        for t in [0.0, 0.5, 1.0] {
            let ru = u[0] + s * (u[1] - u[0]);
            let rv = v[0] + t * (v[1] - v[0]);
            let want = eval
                .point([ru, rv])
                .ok_or_else(|| bad("the record does not evaluate"))?;
            let [a, b] = step_of([ru, rv]);
            let uv = surface.convert_uv_from_step_to_nurbs(k, Vec2::new(a, b))?;
            let got = surface.evaluate_point(k, uv)?;
            let off = (got - Point3::new(want.x, want.y, want.z)).length();
            if off.is_nan() || off > g * size.max(want.length()) {
                return Err(bad(
                    "the kernel's surface is not the record's at its parameters",
                ));
            }
        }
    }
    Ok(())
}
