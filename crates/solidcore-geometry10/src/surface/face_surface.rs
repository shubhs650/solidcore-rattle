// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A face's surface made from a record face's numbers: its label (what the face is), the NURBS
//! form it is parameterised on when it has one, and its parameter box. The one constructor of
//! a record face's surface, for the conversion of a body's faces; beside
//! [`from_parameters`](crate::surface::from_parameters), which it calls for the labels with
//! parameters of their own.
//!
//! Not upstream: SolidCraft's flat-array import of faces (a revolution's exact NURBS, a ball
//! patch on its net, an analytic face on its NURBS form, the recognition of revolutions and
//! extruded circles as analytic surfaces), moved into the kernel (docs/layers.md §1).
//!
//! **Exact classes at bound 0** (owner rule 13564): an analytic face is made only once its
//! NURBS is proved to lie on it (`lies_on`, through
//! [`AnalyticSupport::build`](crate::surface::implicit::AnalyticSupport::build) or
//! [`from_parameters`](crate::surface::from_parameters)); a ball patch only once its net
//! and the curves of its loops are certified on its sphere ([`BallPatch::create_certified`],
//! [`sphere::curve_on_sphere`]). A revolution or a rational spline
//! is recognised as a plane, cylinder, cone, sphere or torus only when the kernel derives that
//! surface from its exact NURBS form and proves the form on it: the analytic surface then holds
//! the form as its own NURBS, so the face's parameters and pcurves stay as they are. A
//! recognition the proof refuses leaves the face its NURBS (#2540: never a class the check
//! refuses).
//!
//! Deviations: none (no upstream counterpart). No recursion.
pub(crate) use ::solidcore_geometry5::surface::face_surface::*;
pub(crate) use ::solidcore_geometry7::surface::face_surface::*;
use crate::methods::*;

use crate::error::{Result, SolidError};
use crate::eval::form;
use crate::eval::sphere;
use crate::eval::Curve as RecordCurve;
use crate::eval::Surface as Record;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::surface::ball_patch::BallPatch;
use crate::surface::from_parameters::{from_parameters, square_plane_axis};
use crate::surface::implicit::{AnalyticSupport, SupportKind};
use crate::surface::surface::{Surface, SurfaceKind};

/// The surface of a record face: `label`, parameterised on `nurbs` when given, over `domain`
/// (the face's parameter box: `nurbs`'s parameters when given, else `label`'s). `boundary` is
/// the curves of the face's loops (each edge's NURBS form, or its curve); only a ball patch's
/// label is checked against them.
///
/// - no form: an analytic label or a spline is [`from_parameters`]'s (a rational spline that is
///   an extruded circle recognised as its cylinder); a placed revolution is its exact NURBS form
///   ([`form::surface`]), recognised as an analytic surface when one is proved on it;
/// - a ball patch's form is its net, certified on its sphere, and each curve of `boundary`
///   certified on it too ([`sphere::curve_on_sphere`] at [`sphere::ON_SPHERE_REL_TOL`]; a
///   curve that is not a NURBS is not certified);
/// - a revolution's form is that NURBS, recognised as above;
/// - an analytic label's form is that NURBS, proved on the analytic surface of the label's own
///   numbers.
///
/// A label its form does not prove (a ball patch's net or a loop curve off its sphere, an
/// analytic label's numbers off its form) is dropped, and the face is its exact NURBS (owner
/// 22254: a valid body is never refused, and the form's numbers are never put under the label).
///
/// # Errors
///
/// `InvalidInput` for a form that is not a spline, a ball patch without its form, or a
/// revolution with no exact form; those of [`from_parameters`] and the constructors.
pub fn face_surface(
    k: &Kernel,
    label: &Record,
    nurbs: Option<&Record>,
    domain: [[f64; 2]; 2],
    boundary: &[RecordCurve],
) -> Result<FaceSurface> {
    let bad = |reason: &'static str| SolidError::invalid_input(OP, reason);
    let Some(n) = nurbs else {
        return match label {
            Record::BallPatch { .. } => Err(bad("a ball patch without its NURBS form")),
            Record::PlacedRevolution { .. } => {
                let (f, fdom) = form::surface(label, domain)
                    .ok_or_else(|| bad("a revolution with no exact NURBS form"))?;
                let (net, uv_domain) = spline(k, &f, fdom)?;
                Ok(FaceSurface {
                    surface: recognised(k, net, &REVOLVED)?,
                    uv_domain,
                    trims: false,
                    scale: [1.0, 1.0],
                })
            }
            Record::RationalSpline { .. } => {
                let (net, uv_domain) = spline(k, label, domain)?;
                let surface = if extruded(&net) {
                    recognised(k, net, &[SupportKind::Cylinder])?
                } else {
                    Surface::from(net)
                };
                Ok(FaceSurface {
                    surface,
                    uv_domain,
                    trims: true,
                    scale: [1.0, 1.0],
                })
            }
            Record::Spline { .. } => {
                let (surface, uv_domain) = from_parameters(k, label, domain)?;
                Ok(FaceSurface {
                    surface,
                    uv_domain,
                    trims: true,
                    scale: [1.0, 1.0],
                })
            }
            Record::Plane { u_axis, v_axis, .. } => plane(k, label, domain, *u_axis, *v_axis, None),
            Record::PlaneThrough {
                origin,
                u_point,
                v_point,
            } => plane(k, label, domain, *u_point, *v_point, Some(*origin)),
            _ => {
                let (surface, uv_domain) = from_parameters(k, label, domain)?;
                Ok(FaceSurface {
                    surface,
                    uv_domain,
                    trims: false,
                    scale: [1.0, 1.0],
                })
            }
        };
    };
    let (net, uv_domain) = spline(k, n, domain)?;
    let surface = match label {
        Record::BallPatch { center, radius } => {
            let centre = Point3::new(center[0], center[1], center[2]);
            let loop_on = boundary.iter().all(|c| {
                sphere::curve_on_sphere(c, *center, *radius, sphere::ON_SPHERE_REL_TOL).is_ok()
            });
            match loop_on.then(|| BallPatch::create_certified(&net, centre, *radius)) {
                Some(Ok(b)) => Surface::from(b),
                Some(Err(e @ (SolidError::Unported { .. } | SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. }))) => {
                    return Err(e)
                }
                // owner 22254: a label its form or its loop does not prove is dropped; the
                // face is its exact NURBS
                Some(Err(_)) | None => Surface::from(net),
            }
        }
        Record::PlacedRevolution { .. } => recognised(k, net, &REVOLVED)?,
        Record::Cylinder { .. }
        | Record::Cone { .. }
        | Record::Sphere { .. }
        | Record::Torus { .. } => labelled(k, label, net)?,
        _ => return Err(bad("a NURBS form is given for a cylinder, cone, sphere, torus, ball patch or revolution only")),
    };
    Ok(FaceSurface {
        surface,
        uv_domain,
        trims: true,
        scale: [1.0, 1.0],
    })
}

/// A plane label's surface ([`from_parameters`]), its record pcurves its trims scaled by its
/// axes' scales ([`axis_scale`](crate::surface::from_parameters::axis_scale)): the axes `du`, `dv`, or `u_point - origin`, `v_point - origin` for a plane
/// through three points.
fn plane(
    k: &Kernel,
    label: &Record,
    domain: [[f64; 2]; 2],
    du: [f64; 3],
    dv: [f64; 3],
    through: Option<[f64; 3]>,
) -> Result<FaceSurface> {
    let (surface, uv_domain) = from_parameters(k, label, domain)?;
    let o = through.unwrap_or([0.0; 3]);
    let length = |a: [f64; 3]| {
        crate::surface::from_parameters::axis_scale(
            Point3::new(a[0], a[1], a[2]) - Point3::new(o[0], o[1], o[2]),
        )
    };
    Ok(FaceSurface {
        surface,
        uv_domain,
        trims: true,
        scale: [length(du), length(dv)],
    })
}

/// A spline record as the kernel's B-spline surface ([`from_parameters`]) and its box.
pub fn spline(k: &Kernel, s: &Record, domain: [[f64; 2]; 2]) -> Result<(BSplineSurface, Extent2d)> {
    if !matches!(s, Record::Spline { .. } | Record::RationalSpline { .. }) {
        return Err(SolidError::invalid_input(
            OP,
            "a NURBS form is not a spline",
        ));
    }
    let (surface, uv_domain) = from_parameters(k, s, domain)?;
    match surface.kind() {
        SurfaceKind::BSpline(b) => Ok((b.copy(), uv_domain)),
        _ => Err(SolidError::invalid_input(
            OP,
            "a spline is not the kernel's B-spline",
        )),
    }
}

/// The analytic surface of one of `kinds` proved on the NURBS `net` and holding it, the first
/// that is; otherwise the NURBS itself.
fn recognised(k: &Kernel, net: BSplineSurface, kinds: &[SupportKind]) -> Result<Surface> {
    for &kind in kinds {
        // a derivation stopped by its caller (cancelled, or out of fuel) is no non-match: it
        // goes up, so the NURBS is never returned in place of an answer nobody waited for
        let support = match AnalyticSupport::derive(k, kind, &net) {
            Ok(support) => support,
            Err(e) if e.is_cancelled() => return Err(e),
            Err(_) => continue,
        };
        match support.build(k, net.copy()) {
            Ok(s) => return Ok(s),
            Err(
                e @ (SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }),
            ) => return Err(e),
            Err(_) => {}
        }
    }
    Ok(Surface::from(net))
}

/// The analytic surface of a cylinder, cone, sphere or torus label on its NURBS form `net`:
/// the label's own numbers (its frame, radii and half angle, the angle in the kernel's
/// degrees), proved on the form ([`AnalyticSupport::build`]: the form lies on the label's
/// implicit surface and the analytic surface on the form's parametrisation evaluates as it),
/// holding the form. A label the form does not prove is dropped (owner 22254): the face is its
/// exact NURBS, never the analytic surface of numbers recomputed from the form under the
/// label, and never a refused body.
///
/// # Errors
///
/// Only [`SolidError::Unported`] and cancellation from the proof.
fn labelled(k: &Kernel, label: &Record, net: BSplineSurface) -> Result<Surface> {
    let Some(support) = label_support(label) else {
        return Ok(Surface::from(net));
    };
    match support.build(k, net.copy()) {
        Ok(s) => Ok(s),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }),
        ) => Err(e),
        Err(_) => Ok(Surface::from(net)),
    }
}

/// The record of the kernel's face surface `s` over `uv_domain` (the face's box in the
/// kernel's parameters), the inverse of [`face_surface`]:
///
/// - **Plane:** its placement's origin and unit axes, copied (no cross product), its y axis
///   made square to its x to the record's rounding ([`square_plane_axis`]), its box
///   and pcurves its kernel parameters times its scales: the kernel's plane is
///   `origin + su u x + sv v y` in its NURBS parameters, so the record's parameters are an
///   exact image of the kernel's, and their normals agree when `su sv > 0`.
/// - **Cylinder, cone, sphere, torus:** the label of its own kind and its own numbers
///   ([`AnalyticSupport::of`], as [`face_surface`] reads the label back, so a round trip
///   keeps them), frame copied (no cross product), angles in radians, with its NURBS as its
///   form, over the kernel's box. Exact class at bound 0: proved on the form
///   ([`AnalyticSupport::build`]: `lies_on` and the form's own parametrisation); numbers the
///   form does not prove give no label, and the face goes as its NURBS. A cone of
///   half angle under 10⁻¹² and a torus whose tube reaches its axis keep their label too: the
///   record takes them on a face that carries its form.
/// - **Ball patch:** its sphere's label on its net, certified on it
///   ([`BallPatch::create_certified`]); a net the certificate refuses goes as its NURBS.
/// - **B-spline, revolution, extrusion, procedural blend:** its NURBS (a procedural blend's
///   net, until the record has its kind).
///
/// The box ends on the NURBS's natural domain where it overshoots it by the rounding of the
/// kernel's parameters (10⁻¹² of its size: a sphere's latitudes, a cone's apex).
///
/// # Errors
///
/// `InvalidInput` for a plane with a zero or non-finite scale; `Unsupported` for a surface with no NURBS form (an
/// offset, a curve-bounded or STEP surface), which the record cannot carry exactly.
pub fn record_face(k: &Kernel, s: &Surface, uv_domain: &Extent2d) -> Result<RecordFace> {
    use crate::blend::fillet_section::station::as_b_spline;
    use crate::surface::implicit::AnalyticSupport as A;
    let bad = |reason: &'static str| SolidError::invalid_input(OP_BACK, reason);
    let box_ = [
        [uv_domain.u_min(), uv_domain.u_max()],
        [uv_domain.v_min(), uv_domain.v_max()],
    ];
    if let SurfaceKind::Plane(p) = s.kind_with_nurb(k)? {
        A::check(k, s)?;
        let (o, x, y) = p.position().canonical();
        let y = square_plane_axis(x, y).ok_or_else(|| bad("a plane's axes are not square"))?;
        let sc = p.uv_scale();
        if !(sc.x.is_finite() && sc.y.is_finite() && sc.x != 0.0 && sc.y != 0.0) {
            return Err(bad("a plane's scale is zero or not finite"));
        }
        let scaled = |[a, b]: [f64; 2], by: f64| {
            let (a, b) = (a * by, b * by);
            if a <= b {
                [a, b]
            } else {
                [b, a]
            }
        };
        return Ok(RecordFace {
            surface: Record::Plane {
                origin: [o.x, o.y, o.z],
                u_axis: [x.x, x.y, x.z],
                v_axis: [y.x, y.y, y.z],
            },
            nurbs: None,
            domain: [scaled(box_[0], sc.x), scaled(box_[1], sc.y)],
            scale: [sc.x, sc.y],
            agrees: (sc.x > 0.0) == (sc.y > 0.0),
        });
    }
    let label = match s.kind_with_nurb(k)? {
        SurfaceKind::Cone(_) | SurfaceKind::Sphere(_) | SurfaceKind::Torus(_) => {
            // The surface's own numbers, proved on its form (`lies_on` and the form's own
            // parametrisation), as [`face_surface`] reads the label back; numbers the form
            // does not prove give no label (owner 22254): the face goes as its exact NURBS.
            let own = A::of(s).ok_or_else(|| bad("an analytic surface of no analytic kind"))?;
            let form = as_b_spline(k, s)?.ok_or_else(|| bad("the surface has no NURBS form"))?;
            let proved = match own.build(k, form.into_owned()) {
                Ok(_) => Some(own),
                Err(
                    e @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }),
                ) => return Err(e),
                Err(_) => None,
            };
            proved.map(support_record).transpose()?
        }
        SurfaceKind::BallPatch(bp) => {
            let c = bp.centre();
            match BallPatch::create_certified(bp.net(), c, bp.radius()) {
                Ok(_) => Some(Record::BallPatch {
                    center: [c.x, c.y, c.z],
                    radius: bp.radius(),
                }),
                Err(
                    e @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }),
                ) => return Err(e),
                Err(_) => None,
            }
        }
        SurfaceKind::BSpline(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_)
        | SurfaceKind::ProceduralBlend(_) => None,
        _ => {
            return Err(SolidError::Unsupported {
                operation: OP_BACK,
                reason: "a face surface with no NURBS form has no exact record",
            })
        }
    };
    let form = as_b_spline(k, s)?.ok_or_else(|| bad("the surface has no NURBS form"))?;
    let nurbs = spline_record(&form)?;
    let natural = form.natural_uv_domain();
    let onto = |[a, b]: [f64; 2], lo: f64, hi: f64| {
        let slack = 1e-12 * (1.0 + a.abs().max(b.abs()));
        let snap = |t: f64| {
            if t < lo && t >= lo - slack {
                lo
            } else if t > hi && t <= hi + slack {
                hi
            } else {
                t
            }
        };
        [snap(a), snap(b)]
    };
    let domain = [
        onto(box_[0], natural.u_min(), natural.u_max()),
        onto(box_[1], natural.v_min(), natural.v_max()),
    ];
    let (surface, nurbs) = match label {
        Some(l) => (l, Some(nurbs)),
        None => (nurbs, None),
    };
    Ok(RecordFace {
        surface,
        nurbs,
        domain,
        scale: [1.0, 1.0],
        agrees: true,
    })
}

/// The label of the cylinder, cone, sphere or torus a NURBS form proves, the first of those kinds
/// that is, with the kernel's own numbers ([`AnalyticSupport::derive`], then [`AnalyticSupport::build`]:
/// the form lies on the surface and the surface evaluates as the form); `None` where no kind is
/// proved. For a writer whose format has the surface the form is, where the record holds the face
/// as that form (a round of a circle class, a blend by its definition): the record is not changed.
///
/// # Errors
///
/// `InvalidInput` for a form that is not a spline; those of [`from_parameters`], and `Unported`
/// or `Cancelled` from the proof.
pub fn analytic_label(k: &Kernel, nurbs: &Record, domain: [[f64; 2]; 2]) -> Result<Option<Record>> {
    let (net, _) = spline(k, nurbs, domain)?;
    for kind in [
        SupportKind::Cylinder,
        SupportKind::Cone,
        SupportKind::Sphere,
        SupportKind::Torus,
    ] {
        let support = match AnalyticSupport::derive(k, kind, &net) {
            Ok(support) => support,
            Err(
                e @ (SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }),
            ) => return Err(e),
            Err(_) => continue,
        };
        match support.build(k, net.copy()) {
            Ok(_) => return support_record(support).map(Some),
            Err(
                e @ (SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }),
            ) => return Err(e),
            Err(_) => {}
        }
    }
    Ok(None)
}

/// The analytic surface (cylinder, cone, sphere or ring torus) or canonicalised surface of
/// revolution (`Record::PlacedRevolution`) that a rational B-spline surface proves over its
/// domain, together with whether the recognised record's natural normal is opposite the B-spline's.
///
/// Analytic surfaces are tried first (certified on the NURBS net by [`AnalyticSupport::derive`] and
/// [`AnalyticSupport::build`]); where none matches, [`AnalyticSupport::derive_revolution`] checks
/// for a general rational surface of revolution and canonicalises its axis and meridian half-plane
/// so two pieces rotated about the same axis share one frame. Multi-turn rational cylinders
/// (past 360°, certified on a single-turn prefix and checked over the full net) are also
/// recognised; other multi-turn sweeps and non-rational splines return `Ok(None)`.
///
/// # Errors
///
/// Propagates [`SolidError::Unported`], [`SolidError::Cancelled`] and [`SolidError::OutOfFuel`]
/// from the underlying kernel proofs.
#[allow(clippy::neg_cmp_op_on_partial_ord)] // NaN-refusing guards
pub fn recognise_revolved(
    k: &Kernel,
    nurbs: &Record,
    domain: [[f64; 2]; 2],
) -> Result<Option<(Record, bool)>> {
    if !matches!(nurbs, Record::RationalSpline { .. }) {
        return Ok(None);
    }
    let stopped = |e: &SolidError| {
        matches!(
            e,
            SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }
        )
    };
    let (net, _) = match spline(k, nurbs, domain) {
        Ok(pair) => pair,
        Err(e) if stopped(&e) => return Err(e),
        Err(_) => return Ok(None),
    };
    let Ok(src_eval) = crate::eval::SurfaceEval::new(nurbs) else {
        return Ok(None);
    };
    let Some((ref_pt, ref_normal)) = interior_point_and_normal(&src_eval, domain) else {
        return Ok(None);
    };
    let orientation_flips = |candidate: &Record| -> Option<bool> {
        let cand_eval = crate::eval::SurfaceEval::new(candidate).ok()?;
        let uv = cand_eval.project(ref_pt, None, f64::INFINITY)?;
        let (pt, su, sv) = cand_eval.derivs(uv[0], uv[1])?;
        let scale = 1.0 + ref_pt.length();
        if !((pt - ref_pt).length() <= 1e-4 * scale) {
            return None;
        }
        let n = su.cross(sv).unitize().ok()?;
        let dot = n.dot(ref_normal);
        if !(dot.abs() > 0.99) {
            return None;
        }
        Some(dot < 0.0)
    };

    for kind in [
        SupportKind::Cylinder,
        SupportKind::Cone,
        SupportKind::Sphere,
        SupportKind::Torus,
    ] {
        let support = match AnalyticSupport::derive(k, kind, &net) {
            Ok(support) => support,
            Err(e) if stopped(&e) => return Err(e),
            Err(_) => continue,
        };
        let implicit_ok = match crate::surface::implicit::lies_on(&net, &support.implicit()) {
            Ok(ok) => ok,
            Err(e) if stopped(&e) => return Err(e),
            Err(_) => continue,
        };
        if !implicit_ok {
            continue;
        }
        let sweep_ok = match support.build(k, net.copy()) {
            Ok(built) => {
                let sd = built.step_uv_domain();
                (sd.u_max() - sd.u_min()).abs() <= 360.0 + 1e-6
                    && (kind != SupportKind::Torus
                        || (sd.v_max() - sd.v_min()).abs() <= 360.0 + 1e-6)
            }
            Err(e) if stopped(&e) => return Err(e),
            Err(_) => non_overlapping_sweep(&net, &support),
        };
        if !sweep_ok {
            continue;
        }
        let Some(rec) = normalised_analytic_record(support, ref_pt) else {
            continue;
        };
        if let Some(flip) = orientation_flips(&rec) {
            return Ok(Some((rec, flip)));
        }
    }

    if let Some(found) = recognise_placed_revolution_from_net(k, &net, ref_pt, ref_normal, true)? {
        return Ok(Some(found));
    }
    recognise_multi_turn_cylinder(k, nurbs, &net, domain, ref_pt, &orientation_flips)
}

/// Recognise a rational B-spline surface as a canonical `Record::PlacedRevolution` (without
/// promoting it to an analytic cylinder/cone/sphere/torus), returning the revolution record and
/// whether its natural normal opposes the B-spline's.
pub fn recognise_placed_revolution(
    k: &Kernel,
    nurbs: &Record,
) -> Result<Option<(Record, bool)>> {
    let Record::RationalSpline {
        u_knots, v_knots, ..
    } = nurbs
    else {
        return Ok(None);
    };
    let (Some(&u0), Some(&u1), Some(&v0), Some(&v1)) = (
        u_knots.first(),
        u_knots.last(),
        v_knots.first(),
        v_knots.last(),
    ) else {
        return Ok(None);
    };
    let domain = [[u0, u1], [v0, v1]];
    let stopped = |e: &SolidError| {
        matches!(
            e,
            SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }
        )
    };
    let (net, _) = match spline(k, nurbs, domain) {
        Ok(pair) => pair,
        Err(e) if stopped(&e) => return Err(e),
        Err(_) => return Ok(None),
    };
    let Ok(src_eval) = crate::eval::SurfaceEval::new(nurbs) else {
        return Ok(None);
    };
    let Some((ref_pt, ref_normal)) = interior_point_and_normal(&src_eval, domain) else {
        return Ok(None);
    };
    recognise_placed_revolution_from_net(k, &net, ref_pt, ref_normal, false)
}

#[allow(clippy::neg_cmp_op_on_partial_ord)] // NaN-refusing guards
fn recognise_placed_revolution_from_net(
    k: &Kernel,
    net: &BSplineSurface,
    ref_pt: Vec3,
    ref_normal: Vec3,
    try_analytic_meridian: bool,
) -> Result<Option<(Record, bool)>> {
    let stopped = |e: &SolidError| {
        matches!(
            e,
            SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }
        )
    };
    let orientation_flips = |candidate: &Record| -> Option<bool> {
        let cand_eval = crate::eval::SurfaceEval::new(candidate).ok()?;
        let uv = cand_eval.project(ref_pt, None, f64::INFINITY)?;
        let (pt, su, sv) = cand_eval.derivs(uv[0], uv[1])?;
        let scale = 1.0 + ref_pt.length();
        if !((pt - ref_pt).length() <= 1e-4 * scale) {
            return None;
        }
        let n = su.cross(sv).unitize().ok()?;
        let dot = n.dot(ref_normal);
        if !(dot.abs() > 0.99) {
            return None;
        }
        Some(dot < 0.0)
    };

    let built = match AnalyticSupport::derive_revolution(k, net) {
        Ok(surface) => surface,
        Err(e) if stopped(&e) => return Err(e),
        Err(_) => return Ok(None),
    };
    let SurfaceKind::SurfOfRevolution(rev) = built.kind() else {
        return Ok(None);
    };
    let sd = rev.step_uv_domain();
    if !((sd.u_max() - sd.u_min()).abs() <= 360.0 + 1e-6) {
        return Ok(None);
    }
    let Some(gen_curve) = rev.gen_curve() else {
        return Ok(None);
    };
    let gen_ivl = gen_curve.natural_interval();
    let raw_profile = match crate::curve::from_parameters::record_of(k, gen_curve, &gen_ivl) {
        Ok(c) => c,
        Err(e) if stopped(&e) => return Err(e),
        Err(_) => return Ok(None),
    };
    let profile_curve = raw_profile.nurbs.as_ref().unwrap_or(&raw_profile.curve);
    let pos = rev.position();
    let Some((origin, axis, profile)) =
        canonical_revolution(pos.origin(), pos.z_axis(), profile_curve)
    else {
        return Ok(None);
    };
    if try_analytic_meridian {
        // A degree-elevated cylinder/cone or non-canonical sphere/torus can bypass `derive` above
        // yet still have an exact straight or circular meridian. Propose the analytic candidate
        // from the canonical meridian and accept it only if `lies_on` proves every Bézier patch
        // lies on it.
        if let Some(candidate) = analytic_from_meridian(origin, axis, &profile) {
            let implicit_ok = match crate::surface::implicit::lies_on(net, &candidate.implicit()) {
                Ok(ok) => ok,
                Err(e) if stopped(&e) => return Err(e),
                Err(_) => false,
            };
            if implicit_ok && non_overlapping_sweep(net, &candidate) {
                if let Some(rec) = normalised_analytic_record(candidate, ref_pt) {
                    if let Some(flip) = orientation_flips(&rec) {
                        return Ok(Some((rec, flip)));
                    }
                }
            }
        }
    }
    let identity = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    // A whole turn keeps its angle 0 on the net's own sweep start, the generator as derived
    // (#27204): the face's seam edges run along that meridian, so turned to the canonical
    // half-plane the surface's seam would cross the face, and its completion fails where that
    // half-plane is off a knot line of the net. A part of a turn (one of the halves #25659 merges)
    // keeps the canonical half-plane, so the halves' records stay the same.
    let whole_turn = (sd.u_max() - sd.u_min()).abs() >= 360.0 - 1e-6;
    let rec = Record::PlacedRevolution {
        profile: Box::new(if whole_turn {
            profile_curve.clone()
        } else {
            profile
        }),
        origin: [origin.x, origin.y, origin.z],
        axis: [axis.x, axis.y, axis.z],
        matrix: identity,
        forward: false,
    };
    Ok(orientation_flips(&rec).map(|flip| (rec, flip)))
}

#[allow(clippy::neg_cmp_op_on_partial_ord)] // NaN-refusing guards
fn recognise_multi_turn_cylinder(
    k: &Kernel,
    nurbs: &Record,
    net: &BSplineSurface,
    domain: [[f64; 2]; 2],
    ref_pt: Vec3,
    orientation_flips: &impl Fn(&Record) -> Option<bool>,
) -> Result<Option<(Record, bool)>> {
    let Record::RationalSpline {
        u_knots,
        v_knots,
        homogeneous,
    } = nurbs
    else {
        return Ok(None);
    };
    let nu = homogeneous.len();
    let nv = homogeneous.first().map_or(0, Vec::len);
    if nu < 2
        || nv < 2
        || homogeneous.iter().any(|r| r.len() != nv)
        || !continuous_knots(u_knots, nu)
        || !continuous_knots(v_knots, nv)
    {
        return Ok(None);
    }
    let stopped = |e: &SolidError| {
        matches!(
            e,
            SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }
        )
    };
    let mut candidates = Vec::new();
    for max_spans in [TURN_SPANS, 2, 1] {
        if let Some(piece) = u_prefix_piece(nurbs, domain[1], max_spans) {
            candidates.push(piece);
        }
    }
    if let Some(transposed) = transpose_rational_spline(nurbs) {
        for max_spans in [TURN_SPANS, 2, 1] {
            if let Some(piece) = u_prefix_piece(&transposed, domain[0], max_spans) {
                candidates.push(piece);
            }
        }
    }
    for (piece_rec, piece_dom) in candidates {
        let (piece_net, _) = match spline(k, &piece_rec, piece_dom) {
            Ok(pair) => pair,
            Err(e) if stopped(&e) => return Err(e),
            Err(_) => continue,
        };
        let support = match AnalyticSupport::derive(k, SupportKind::Cylinder, &piece_net) {
            Ok(support) => support,
            Err(e) if stopped(&e) => return Err(e),
            Err(_) => continue,
        };
        let implicit_ok = match crate::surface::implicit::lies_on(net, &support.implicit()) {
            Ok(ok) => ok,
            Err(e) if stopped(&e) => return Err(e),
            Err(_) => continue,
        };
        if !implicit_ok || !valid_sweep(net, &support, true) {
            continue;
        }
        let Some(rec) = normalised_analytic_record(support, ref_pt) else {
            continue;
        };
        if let Some(flip) = orientation_flips(&rec) {
            return Ok(Some((rec, flip)));
        }
    }
    Ok(None)
}

/// The label of the cylinder or cone a NURBS form that winds round its axis more than a turn
/// proves (the form [`form::wound_surface`] makes for a thread's crest or flank: a quarter of a
/// turn to each knot span along u, as many as the face winds), with the kernel's own numbers;
/// `None` where it is not proved, and for a form of a turn or less, which is
/// [`analytic_label`]'s. For a writer whose format has the surface: STEP's cylinder is one turn
/// that a face's boundary may wind round, where the form laps over itself.
///
/// The proof is [`analytic_label`]'s, a turn at a time. The form is cut along u after every
/// four spans ([`turn_pieces`]: slices of its knots and rows, nothing computed). One support is
/// derived from the first piece ([`AnalyticSupport::derive`], which reads a form of one turn;
/// read off a form that laps over itself, its axis came out turned over for some numbers of
/// quarters), and every piece, the first too, must be that same support's
/// ([`AnalyticSupport::build`]: the piece lies on the surface, and the surface with the
/// support's own placement and radii evaluates as the piece). So every point of the form is
/// the support's point at the form's own parameter, and no tolerance is added to those of that
/// proof. A form whose spans are not quarters, or whose angle does not run along u, has a
/// piece the proof refuses, and is not labelled.
///
/// # Errors
///
/// `InvalidInput` for a form that is not a spline; those of [`from_parameters`], and `Unported`
/// or `Cancelled` from the proof.
pub fn wound_label(k: &Kernel, nurbs: &Record, domain: [[f64; 2]; 2]) -> Result<Option<Record>> {
    // the whole form is a spline the kernel takes, as `analytic_label` asks
    spline(k, nurbs, domain)?;
    let Some(pieces) = turn_pieces(nurbs, domain[1]) else {
        return Ok(None);
    };
    let mut nets = Vec::new();
    for (piece, piece_domain) in &pieces {
        nets.push(spline(k, piece, *piece_domain)?.0);
    }
    let Some(first) = nets.first() else {
        return Ok(None);
    };
    let stopped = |e: &SolidError| {
        matches!(
            e,
            SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }
        )
    };
    'kinds: for kind in [SupportKind::Cylinder, SupportKind::Cone] {
        let support = match AnalyticSupport::derive(k, kind, first) {
            Ok(support) => support,
            Err(e) if stopped(&e) => return Err(e),
            Err(_) => continue,
        };
        for net in &nets {
            match support.build(k, net.copy()) {
                Ok(_) => {}
                Err(e) if stopped(&e) => return Err(e),
                Err(_) => continue 'kinds,
            }
        }
        return support_record(support).map(Some);
    }
    Ok(None)
}
