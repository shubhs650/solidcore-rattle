// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::swept` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_step1::topology::swept::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::vec::Vec3Geom as _;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use solidcore_record::Vec3;
use solidcore_record::brep::{Curve as BCurve, Surface as BSurface};

use super::{MAX_NESTING, R, frame, map_bspline_curve, unsupported, v3};
use crate::assembly::SweptSurface;
use crate::geom::{Axis1, Curve, P3, Placement, Surface};
use solidcore::math::det;
use solidcore_record::brep::Frame;
use std::sync::Arc;

/// A profile that needs no bounds (a B-spline, a polyline), if it is one.
fn whole(c: &Curve) -> R<Option<BCurve>> {
    Ok(match c {
        Curve::BSpline(b) => Some(map_bspline_curve(b)?),
        Curve::Polyline(points) => {
            if points.len() < 2 || points.len() > super::MAX_SPLINE_POINTS || points.windows(2).any(|w| w.first() == w.get(1)) {
                return Err(unsupported(format!("a polyline profile of {} points", points.len())));
            }
            Some(polyline_spline(points))
        }
        Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. } | Curve::Hyperbola { .. } | Curve::Parabola { .. } => None,
        Curve::OffsetCurve3d { .. } => return Err(unsupported("an OFFSET_CURVE_3D profile")),
        Curve::Replica { .. } => return Err(unsupported("a CURVE_REPLICA profile")),
        Curve::Trimmed { .. } | Curve::SurfaceCurve { .. } => return Err(unsupported("nested profile curves")),
    })
}

/// SURFACE_OF_REVOLUTION: the profile turned about the axis, u the angle and v the profile's
/// parameter (`forward: false`), so the natural normal is ∂S/∂angle × ∂S/∂profile, STEP's.
fn revolution(profile: &Curve, axis: &Axis1, ext: &Extent) -> R<BSurface> {
    revolution_of(profile, axis, ext, None)
}

/// [`revolution`] of a profile whose distance from the axis is known: `tube` is a torus's
/// major and minor radius where the profile is its tube's circle ([`torus_revolved`]), the
/// circle's centre from the axis and its radius as the file gives them.
fn revolution_of(profile: &Curve, axis: &Axis1, ext: &Extent, tube: Option<(f64, f64)>) -> R<BSurface> {
    let c = basis(profile)?;
    let (o, k) = (v3(axis.origin), v3(axis.direction));
    let k = k.normalized().ok_or("a revolution about no direction")?;
    let curve = match whole(c)? {
        Some(curve) => curve,
        None => {
            // The meridian half-plane the profile lies in: the radial direction of its point
            // farthest from the axis among a few.
            let radial = |q: Vec3| {
                let d = q - o;
                d - k * d.dot(k)
            };
            let probe = |t: f64| c.point(t).map(v3);
            let mut e = None::<Vec3>;
            let mut best = 0.0;
            // A trimmed profile's own middle says which side of the axis it is on (a profile
            // across the axis covers the surface twice, once each way round).
            let probes = match trimmed_middle(profile) {
                Some(t) => vec![t],
                None => vec![-1.0, 0.0, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0],
            };
            for t in probes {
                if let Some(r) = probe(t).map(radial)
                    && r.len() > best
                {
                    best = r.len();
                    e = r.normalized();
                }
            }
            let e = e.ok_or_else(|| unsupported("a profile on its axis"))?;
            // Each boundary point turned into the meridian plane, then its profile parameter:
            // on whichever side of the axis the profile has a point where it lands.
            let meridian = |q: Vec3| ((q - o).dot(k), radial(q).len());
            let param = |q: Vec3| {
                let (h, r) = meridian(q);
                [e, -e]
                    .into_iter()
                    .filter_map(|side| {
                        let at = o + k * h + side * r;
                        let t = planar_param(c, at)?;
                        Some((t, probe(t)?.dist(at)))
                    })
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .map(|(t, _)| t)
            };
            let ts: Vec<f64> = ext.points.iter().filter_map(|q| param(*q)).collect();
            let seam: Vec<f64> = ext.seam.iter().filter_map(|q| param(*q)).collect();
            let walks: Vec<Vec<f64>> = ext.walks.iter().map(|w| w.iter().filter_map(|q| param(*q)).collect()).collect();
            // The profile's side of the axis where the face is.
            let mid = ts.get(ts.len() / 2).copied().ok_or("a face without boundary points")?;
            let e = probe(mid).map(radial).and_then(|r| r.normalized()).unwrap_or(e);
            // A trimmed profile is the file's range of its basis exactly; otherwise the face's
            // reach along it.
            let s = match trimmed_range(profile) {
                Some(r) => Span::Open { inner: r, outer: r },
                None => span(&ts, &seam, &walks, is_closed(c))?,
            };
            // Stop where the profile meets the axis outside the face: a circle or ellipse that
            // meets it is its whole arc on the face's side, pole to pole (closed form), so a face
            // with one bound around the axis reaches its pole and nothing folds over; another
            // profile stops where it crosses.
            let face_mid = match s {
                Span::Open { inner, .. } => 0.5 * (inner.0 + inner.1),
                Span::Turn { start } => start + (mid - start).rem_euclid(TAU),
            };
            let arc = conic_side_arc(c, o, e, face_mid, tube);
            let side = |t: f64| probe(t).map(|q| (q - o).dot(e));
            let s = match (s, arc) {
                (_, Some(arc)) => Span::Open { inner: arc, outer: arc },
                (Span::Open { inner, outer }, None) => {
                    let lo = crossing(&side, inner.0, outer.0).unwrap_or(outer.0);
                    let hi = crossing(&side, inner.1, outer.1).unwrap_or(outer.1);
                    Span::Open { inner, outer: (lo, hi) }
                }
                (turn, None) => turn,
            };
            let curve = bounded(c, s)?;
            match arc {
                Some(arc) => clip_form(curve, arc)?,
                None => curve,
            }
        }
    };
    Ok(revolved(curve, o, k))
}

/// A torus whose tube reaches its axis (a spindle or horn torus: major radius at most the
/// minor, or written with a negative major radius, its tube on the other side of the axis) as
/// what it is, its tube's meridian circle revolved about its axis: ISO 10303-42 gives the torus
/// `C + (R + r cos v)(cos u X + sin u Y) + r sin v Z`, the revolution of the circle about `C`'s
/// Z through `C + R X` with the same normal (∂S/∂u × ∂S/∂v). The revolution keeps the tube's
/// arc on the face's side of the axis, pole to pole (`revolution`): the face's boundary, not a
/// degenerate torus's `select_outer`, says which part (the apple or the lemon) it is on.
fn torus_revolved(position: &Placement, major: f64, minor: f64, ext: &Extent) -> R<BSurface> {
    // The circle in the X–Z half-plane: its parameter from X towards Z, as the torus's v.
    let circle = Curve::Circle {
        position: Placement {
            origin: crate::geom::add(position.origin, crate::geom::scale(position.ref_direction, major)),
            axis: crate::geom::scale(position.y(), -1.0),
            ref_direction: position.ref_direction,
        },
        radius: minor,
    };
    revolution_of(&circle, &Axis1 { origin: position.origin, direction: position.axis }, ext, Some((major, minor)))
}

/// SURFACE_OF_LINEAR_EXTRUSION: the profile as an exact spline along u, degree 1 along the
/// vector in v, over the face's reach along it.
fn extrusion(profile: &Curve, direction: P3, magnitude: f64, ext: &Extent) -> R<BSurface> {
    let c = basis(profile)?;
    let d = v3(direction) * magnitude;
    let dd = d.len2();
    if !(dd > 0.0 && dd.is_finite()) {
        return Err("an extrusion of no length".into());
    }
    let curve = match whole(c)? {
        Some(curve) => curve,
        None => {
            // Each boundary point slid along the vector onto the profile.
            let onto = |q: Vec3| -> Option<f64> {
                match c {
                    Curve::Line { origin, direction: e, magnitude: m } => {
                        // q − origin = s·m·e + v·d, least squares in (s, v).
                        let (e, r) = (v3(*e) * *m, q - v3(*origin));
                        let (a, b, cc) = (e.len2(), e.dot(d), dd);
                        let det = a * cc - b * b;
                        (det.abs() > 1e-12 * a * cc).then(|| (r.dot(e) * cc - r.dot(d) * b) / det)
                    }
                    Curve::Circle { position, .. }
                    | Curve::Ellipse { position, .. }
                    | Curve::Hyperbola { position, .. }
                    | Curve::Parabola { position, .. } => {
                        let n = v3(position.axis);
                        let dn = d.dot(n);
                        if !(dn.abs() > 1e-9 * d.len()) {
                            return None;
                        }
                        planar_param(c, q - d * ((q - v3(position.origin)).dot(n) / dn))
                    }
                    _ => None,
                }
            };
            let ts: Vec<f64> = ext.points.iter().filter_map(|q| onto(*q)).collect();
            if ts.len() < ext.points.len() {
                return Err(unsupported("an extrusion along its profile's plane"));
            }
            let seam: Vec<f64> = ext.seam.iter().filter_map(|q| onto(*q)).collect();
            let walks: Vec<Vec<f64>> = ext.walks.iter().map(|w| w.iter().filter_map(|q| onto(*q)).collect()).collect();
            let s = match trimmed_range(profile) {
                Some(r) => Span::Open { inner: r, outer: r },
                None => span(&ts, &seam, &walks, is_closed(c))?,
            };
            bounded(c, s)?
        }
    };
    extruded(curve, d, ext)
}

/// A face's surface as a schema surface, and whether the record's natural normal is opposite
/// STEP's surface normal (an extruded circle or revolved circle read as a cylinder or torus,
/// whose natural normals point away from their axes); `ext` bounds swept surfaces' profiles,
/// and a cone that stays within `tol` (the file's distance uncertainty) of its limit plane, or
/// of its cylinder, over `ext` is read as that — the cylinder reading only when
/// `cone_simplification` is set: a file read from STEP sets it, a record read back does not
/// (#33823).
pub fn map_surface(s: &Surface, ext: &Extent, tol: f64, cone_simplification: bool) -> R<(BSurface, bool)> {
    let mut reversed = false;
    // The face's own surface: nothing composes on top of it, so a cone may simplify here.
    let s = map_surface_in(s, ext, tol, 0, &mut reversed, true, false, cone_simplification)?;
    Ok((s, reversed))
}

/// The assembly's format-neutral surfaces ([`SweptSurface`], [`crate::assembly::Assembly::swept_surface`])
/// read by the code that reads STEP's: a linear sweep as a SURFACE_OF_LINEAR_EXTRUSION, a
/// revolution as a SURFACE_OF_REVOLUTION, a cone as a CONICAL_SURFACE, each through
/// [`map_surface`] (a spline profile, which STEP's needs no bounds for either, straight to the
/// surface it makes). The sweep's and revolution's own normals are STEP's (∂profile × the
/// vector; ∂angle × ∂profile), the cone's the record cone's: `true` where the record's natural
/// normal is opposite.
pub(crate) fn map_neutral(s: &SweptSurface, ext: &Extent, tol: f64, cone_simplification: bool) -> R<(BSurface, bool)> {
    let surface = match s {
        SweptSurface::LinearSweep { profile, direction } => {
            let d = v3(*direction);
            let (magnitude, unit) = (d.len(), d.normalized().ok_or("a linear sweep along no direction")?);
            match step_profile(profile)? {
                Some(c) => Surface::Extrusion { profile: Arc::new(c), direction: p3(unit), magnitude },
                None => return Ok((extruded(profile.clone(), d, ext)?, false)),
            }
        }
        SweptSurface::Revolution { profile, origin, axis } => {
            let k = v3(*axis).normalized().ok_or("a revolution about no direction")?;
            match step_profile(profile)? {
                Some(c) => Surface::Revolution { profile: Arc::new(c), axis: Axis1 { origin: *origin, direction: p3(k) } },
                None => return Ok((revolved(profile.clone(), v3(*origin), k), false)),
            }
        }
        SweptSurface::Cone { frame, radius, half_angle } => Surface::Cone { position: placement(frame)?, radius: *radius, semi_angle: *half_angle },
    };
    map_surface(&surface, ext, tol, cone_simplification)
}

/// `composed` says the mapped surface is an OFFSET_SURFACE's basis, composed on top of it: a
/// cone basis is not simplified to its cylinder here, for the composed surface — not the basis —
/// is what must stay within `tol` of its cylinder, and the Offset branch tests the composed cone.
/// `cone_simplification` says the reading simplifies a cone within `tol` of its cylinder to that
/// cylinder at all: a file read from STEP does, a record read back keeps its stored surface
/// (#33823).
fn map_surface_in(
    s: &Surface,
    ext: &Extent,
    tol: f64,
    depth: usize,
    reversed: &mut bool,
    recognise_bspline: bool,
    composed: bool,
    cone_simplification: bool,
) -> R<BSurface> {
    if depth > MAX_NESTING {
        return Err("surfaces nested too deeply".into());
    }
    if let Some(c) = canonical(s, reversed) {
        return Ok(c);
    }
    Ok(match s {
        Surface::Plane { position } => BSurface::Plane { origin: position.origin, u_axis: position.ref_direction, v_axis: position.y() },
        Surface::Cylinder { position, radius } => BSurface::Cylinder { frame: frame(position), radius: *radius },
        Surface::Cone { position, radius, semi_angle } => {
            if let Some(plane) = flat_cone(position, *radius, *semi_angle, ext, tol, reversed) {
                return Ok(plane);
            }
            // A cone an offset composes on is not simplified here: the offset shifts the cone's
            // reference radius by d / cos a, so the composed surface — not this cone — is what
            // must stay within tol of its cylinder. The Offset branch tests the composed cone.
            if !composed
                && cone_simplification
                && let Some(cyl) = round_cone(position, *radius, *semi_angle, ext, tol, reversed)
            {
                return Ok(cyl);
            }
            if !(*radius >= 0.0) || semi_angle.abs() >= FRAC_PI_2 {
                return Err(unsupported(format!("a cone of radius {radius} and semi-angle {semi_angle}")));
            }
            BSurface::Cone { frame: frame(position), radius_at_origin: *radius, half_angle: *semi_angle }
        }
        Surface::Sphere { position, radius } => BSurface::Sphere { frame: frame(position), radius: *radius },
        Surface::Torus { position, major_radius, minor_radius } => {
            if !(major_radius > minor_radius) {
                return torus_revolved(position, *major_radius, *minor_radius, ext);
            }
            BSurface::Torus { frame: frame(position), major_radius: *major_radius, minor_radius: *minor_radius, tube_start: 0.0 }
        }
        Surface::DegenerateTorus { position, major_radius, minor_radius, .. } => {
            return torus_revolved(position, *major_radius, *minor_radius, ext);
        }
        Surface::BSpline(b) => {
            let mapped = super::map_bspline_surface(b)?;
            if recognise_bspline && let Some((recognised, flip)) = crate::kernel::recognise_revolved_bspline(&mapped)? {
                *reversed ^= flip;
                recognised
            } else {
                mapped
            }
        }
        Surface::RectangularTrimmed { basis, u_sense, v_sense, .. } => {
            let b = map_surface_in(basis, ext, tol, depth + 1, reversed, recognise_bspline, composed, cone_simplification)?;
            *reversed ^= *u_sense != *v_sense;
            b
        }
        Surface::Revolution { profile, axis } => revolution(profile, axis, ext)?,
        Surface::Extrusion { profile, direction, magnitude } => extrusion(profile, *direction, *magnitude, ext)?,
        Surface::Offset { basis, distance, .. } => {
            // Along STEP's normal: the record's, or its opposite. If a rational B-spline basis
            // recognised as `PlacedRevolution` is offset by a non-zero distance, fall back to
            // offsetting the original B-spline so previously-supported offsets are never refused.
            // The basis is mapped composed: whatever it simplifies to, this offset composes on it.
            let mut rev = *reversed;
            let b = map_surface_in(basis, ext, tol, depth + 1, &mut rev, recognise_bspline, true, cone_simplification)?;
            let d = if rev { -*distance } else { *distance };
            if recognise_bspline && d != 0.0 && matches!(b, BSurface::PlacedRevolution { .. }) {
                let raw = map_surface_in(basis, ext, tol, depth + 1, reversed, false, true, cone_simplification)?;
                offset(raw, if *reversed { -*distance } else { *distance }, tol)?
            } else {
                *reversed = rev;
                let moved = offset(b, d, tol)?;
                // The composed surface is what must stay within tol of its cylinder, not the
                // basis: the offset shifted a cone's reference radius by d / cos a, which the
                // basis cone's taper over the face cannot see. An offset that is itself an
                // offset's basis is not simplified here either — an offset above it composes on
                // the result, so only the fully composed geometry is ever tested.
                if !composed
                    && cone_simplification
                    && let BSurface::Cone { frame, radius_at_origin, half_angle } = &moved
                    && let Ok(pos) = placement(frame)
                    && let Some(cyl) = round_cone(&pos, *radius_at_origin, *half_angle, ext, tol, reversed)
                {
                    return Ok(cyl);
                }
                moved
            }
        }
    })
}
