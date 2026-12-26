// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A curve made from a record's numbers and an interval: the one constructor that turns the
//! plain data of an edge's curve (a line's ends, a conic's frame and radii, a spline's knots and
//! points) and the interval it is wanted over into the kernel's [`Curve`] and that interval in
//! the kernel's parameter, and a pcurve's numbers into the kernel's UV trim over its edge.
//! Beside [`crate::surface::from_parameters`], for every layer that holds records (the
//! conversion of a body's edges).
//!
//! Not upstream: SolidCraft's flat-array import (its edge curves and UV trims), moved into the
//! kernel so the record and conversion layers compute no geometry (docs/layers.md §1). Every
//! geometric step of it is here: a line's direction, a conic's interval from the record's
//! radians to the kernel's degrees (snapped onto a quarter turn within rounding, and moved by
//! whole turns into one turn either way), a polyline's knots, and a trim's knots mapped onto
//! its edge's interval.
//!
//! **Exact classes at bound 0** (owner rule 13564): a circle or ellipse is made as that conic,
//! and is returned only once its NURBS form is proved to lie on the plane and the quadric
//! (sphere or elliptic cylinder) of the record's own numbers
//! ([`curve_on_quadrics_with_constants`], to the rounding of checking it). A conic given with
//! its NURBS form keeps that NURBS, proved on the record's conic the same way. A line is the
//! record's two points; a spline its own definition.
//!
//! The record's numbers are taken as they are: a frame's axes are the record's (not rebuilt by
//! cross products), a rational spline's homogeneous points are copied (not divided by their
//! weights and multiplied again).
//!
//! Deviations: none (no upstream counterpart). No recursion.

#![allow(clippy::neg_cmp_op_on_partial_ord)]pub(crate) use ::solidcore_geometry5::curve::from_parameters::*;
pub(crate) use ::solidcore_geometry6::curve::from_parameters::*;
pub(crate) use ::solidcore_geometry7::curve::from_parameters::*;
use crate::methods::*;
 // NaN-refusing tests

use crate::math::det;
use std::borrow::Cow;

use crate::curve::curve::Curve;
use crate::curve::ellipse::p2::foot_angle;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::Line;
use crate::error::{Result, SolidError};
use crate::eval::{Curve as Record, Curve2 as Record2, Frame};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::tol::scaled_zero2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::drop_empty_basis;
#[cfg(feature = "test-support")]
use crate::surface::implicit::curve_on_quadrics;
use crate::surface::implicit::{conic_turn, curve_on_quadrics_with_constants, QuadricEquation};

/// The curve the record's numbers `record` describe, over `interval` (in the record's
/// parameter: radians on a circle or ellipse), and that interval in the kernel's parameter.
///
/// - **Line:** through its start along `end - start` (unbounded; the interval as given).
/// - **Circle, ellipse:** on the record's frame, the interval in degrees, a whole number of
///   turns moved into `[-360, 360]` (the record lets an arc run past a full turn; the kernel's
///   conics take one turn either way), its NURBS parameter set to that interval. Proved on the
///   record's conic.
/// - **Polyline:** the degree-1 B-spline with segment `i` on `[i, i + 1]`.
/// - **Spline, rational spline:** the record's points (homogeneous ones copied); a knot vector
///   not clamped is clamped to its domain by the kernel's canonical constructor.
///
/// # Errors
///
/// `InvalidInput` for numbers not finite, an interval not increasing, a radius not positive, a
/// spline whose knots do not fit its points, or a conic whose NURBS is not proved on the
/// record's conic; `Unsupported` for a traced intersection curve; those of the constructors.
pub fn from_parameters(k: &Kernel, record: &Record, interval: [f64; 2]) -> Result<EdgeCurve> {
    let bad = |reason: &'static str| SolidError::invalid_input(OP, reason);
    let [lo, hi] = interval;
    if !(lo <= hi) {
        return Err(bad("the interval is not increasing"));
    }
    match record {
        Record::Line { start, end } => {
            let (a, b) = (p3(*start), p3(*end));
            Ok(EdgeCurve {
                curve: Curve::from(Line::create_canonical(a, b - a)),
                interval: Extent1d::from_raw(lo, hi),
            })
        }
        Record::Circle { frame, radius } => conic(k, frame, *radius, *radius, interval, true),
        Record::Ellipse { frame, radii } => conic(k, frame, radii[0], radii[1], interval, false),
        Record::Polyline { points } => {
            // segment i spans [i, i + 1]: a degree-1 B-spline with those knots
            let n = points.len();
            let mut knots = vec![0.0];
            knots.extend((0..n).map(|i| i as f64));
            knots.push(n.saturating_sub(1) as f64);
            let rows: Vec<[f64; 4]> = points.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect();
            Ok(EdgeCurve {
                curve: Curve::from(spline(&knots, &rows, 3, false, OP)?),
                interval: Extent1d::from_raw(lo, hi),
            })
        }
        Record::Spline { knots, points } => {
            let rows: Vec<[f64; 4]> = points.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect();
            Ok(EdgeCurve {
                curve: Curve::from(spline(knots, &rows, 3, false, OP)?),
                interval: Extent1d::from_raw(lo, hi),
            })
        }
        Record::RationalSpline { knots, homogeneous } => Ok(EdgeCurve {
            curve: Curve::from(spline(knots, homogeneous, 3, true, OP)?),
            interval: Extent1d::from_raw(lo, hi),
        }),
        Record::SurfaceIntersection { .. } => Err(SolidError::Unsupported {
            operation: OP,
            reason: "a traced intersection curve has no constructor from its numbers yet",
        }),
    }
}

/// A circle or ellipse edge on its NURBS form `form` (a spline or rational spline, the
/// parameter the edge's interval and trims are in): the conic of the record's numbers
/// (`conic`), keeping `form` as its NURBS, over the form's interval. The form must lie on the
/// record's conic (proved, [`curve_on_quadrics_with_constants`]) and turn anticlockwise about
/// the frame's z, at most once round (certified per Bézier segment, [`conic_turn`]); the
/// kernel's conic is over the angles from the form's start through the angle it turns.
///
/// # Errors
///
/// `InvalidInput` where `conic` is no circle or ellipse, `form` no spline, the form is not
/// proved on the conic, or it is not proved to turn anticlockwise at most once round; those
/// of the constructors.
pub fn conic_on_form(k: &Kernel, conic: &Record, form: &Record) -> Result<Curve> {
    conic_on_form_if_proved(k, conic, form)?.ok_or_else(|| {
        SolidError::invalid_input(OP, "a conic's NURBS form is off the record's conic")
    })
}

/// [`conic_on_form`], with `None` where the form is not proved on the record's conic: a label
/// its form does not prove, which a reader drops so the edge is its exact NURBS, as a face's
/// analytic label is dropped ([`face_surface`](crate::surface::face_surface::face_surface)).
///
/// # Errors
///
/// Those of [`conic_on_form`] but the form being off the conic.
pub fn conic_on_form_if_proved(k: &Kernel, conic: &Record, form: &Record) -> Result<Option<Curve>> {
    let bad = |reason: &'static str| SolidError::invalid_input(OP, reason);
    let (frame, rx, ry, circle) = match conic {
        Record::Circle { frame, radius } => (frame, *radius, *radius, true),
        Record::Ellipse { frame, radii } => (frame, radii[0], radii[1], false),
        _ => return Err(bad("a NURBS form is given for a circle or ellipse only")),
    };
    let nurbs = match form {
        Record::Spline { knots, points } => {
            let rows: Vec<[f64; 4]> = points.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect();
            spline(knots, &rows, 3, false, OP)?
        }
        Record::RationalSpline { knots, homogeneous } => spline(knots, homogeneous, 3, true, OP)?,
        _ => return Err(bad("a conic's NURBS form is not a spline")),
    };
    if !(rx > 0.0 && ry > 0.0 && rx.is_finite() && ry.is_finite()) {
        return Err(bad("a radius is not finite and positive"));
    }
    let (o, x, y) = axes(frame)?;
    if !on_conic(&nurbs, o, x, y, rx, ry, circle)? {
        return Ok(None);
    }
    let domain = form_angles(&nurbs, o, x, y, rx, ry)?.ok_or_else(|| {
        bad("a conic's NURBS form does not run anticlockwise round it at most once")
    })?;
    let opts = EllipseOptions {
        dim: 3,
        nurb: Some(&nurbs),
        inside_out: false,
    };
    let e = if circle {
        Ellipse::new_circle(k, o, x, y, domain, rx, &opts)?
    } else {
        Ellipse::new(k, o, x, y, domain, rx, ry, &opts)?
    };
    Ok(Some(Curve::from(e)))
}

/// The record of the kernel's edge curve `c` over `interval` (its kernel parameter), the
/// inverse of [`from_parameters`] and [`conic_on_form`]:
///
/// - **Line:** the line as the kernel holds it, its point and its point plus its vector, over
///   the STEP parameters of the interval's ends (`ConvertTFromNURBSToSTEP`); where those run
///   down, the vector and the parameters are negated so the interval increases. This is what
///   SolidCraft's flat export wrote (`FlatFromBrep`'s line origin and direction, its range in
///   STEP parameters), so a line comes back as it went in, not reparameterised onto `[0, 1]`.
/// - **Circle, ellipse:** the label on the conic's own frame (copied, not rebuilt by a cross
///   product), its y axis reversed where the conic's NURBS runs against its angle (its own
///   `inside_out`, no sampling), with that NURBS as its form, over the kernel's interval.
///   Exact class at bound 0: returned only once the form is proved on the label's plane and
///   sphere or elliptic cylinder ([`curve_on_quadrics_with_constants`]).
/// - **B-spline, hyperbola, parabola:** its NURBS as a spline or rational spline, homogeneous
///   points copied, over the kernel's interval; an interval past the knots by the rounding of
///   the kernel's parameter (10⁻¹² of its size) ends on them.
///
/// A NURBS (a conic's form or the spline) is written without the control points whose basis
/// function has no support ([`spline_record`]), the same curve on its domain.
///
/// # Errors
///
/// `InvalidInput` for an interval not finite and increasing, a curve without its NURBS, or a
/// conic's form not proved on its label; `Unsupported` for a curve with no B-spline form (an
/// offset, projected or surface curve), which the record cannot carry exactly.
pub fn record_of(k: &Kernel, c: &Curve, interval: &Extent1d) -> Result<RecordCurve> {
    use crate::curve::curve::CurveKind;
    let bad = |reason: &'static str| SolidError::invalid_input(OP_BACK, reason);
    let (lo, hi) = (interval.min(), interval.max());
    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return Err(bad("the interval is not finite and increasing"));
    }
    match c.kind() {
        CurveKind::Line(l) => {
            let can = l.canonical();
            let (mut s0, mut s1) = (
                c.convert_t_from_nurbs_to_step(k, lo)?,
                c.convert_t_from_nurbs_to_step(k, hi)?,
            );
            let mut v = can.vector;
            // a line whose parameter runs against its vector over the edge: the vector
            // reversed, the parameters negated, so the record's interval increases
            if s0 > s1 {
                (s0, s1) = (-s0, -s1);
                v = -v;
            }
            if !(s0.is_finite() && s1.is_finite() && s1 > s0) {
                return Err(bad("a line's parameters over the edge are not increasing"));
            }
            let p = can.point;
            return Ok(RecordCurve {
                curve: Record::Line {
                    start: [p.x, p.y, p.z],
                    end: [p.x + v.x, p.y + v.y, p.z + v.z],
                },
                nurbs: None,
                interval: [s0, s1],
            });
        }
        CurveKind::Ellipse(e) => {
            let can = e.canonical();
            let (o, x, y0) = can.position.canonical();
            let y = if can.inside_out { -y0 } else { y0 };
            let circle = e.is_circle_class();
            let (rx, ry) = (
                can.radius_x,
                if circle { can.radius_x } else { can.radius_y },
            );
            let made;
            let nurbs = if e.base().gw_nurb().is_some() {
                e.base()
            } else {
                let mut copy = e.clone();
                copy.make_nurb(k)?;
                made = copy;
                made.base()
            };
            if !on_conic(nurbs, o, x, y, rx, ry, circle)? {
                return Err(bad("a conic's NURBS is off its own frame and radii"));
            }
            let frame = Frame {
                origin: [o.x, o.y, o.z],
                x_axis: [x.x, x.y, x.z],
                y_axis: [y.x, y.y, y.z],
            };
            let curve = if circle {
                Record::Circle { frame, radius: rx }
            } else {
                Record::Ellipse {
                    frame,
                    radii: [rx, ry],
                }
            };
            return Ok(RecordCurve {
                curve,
                nurbs: Some(spline_record(nurbs)?),
                interval: [lo, hi],
            });
        }
        _ => (),
    }
    let base = b_spline_part(k, c)?.ok_or(SolidError::Unsupported {
        operation: OP_BACK,
        reason: "an edge curve with no B-spline form has no exact record",
    })?;
    let knots = base.natural_interval();
    let slack = 1e-12 * (1.0 + lo.abs().max(hi.abs()));
    let onto = |t: f64| {
        if t < knots.min() && t >= knots.min() - slack {
            knots.min()
        } else if t > knots.max() && t <= knots.max() + slack {
            knots.max()
        } else {
            t
        }
    };
    Ok(RecordCurve {
        curve: spline_record(&base)?,
        nurbs: None,
        interval: [onto(lo), onto(hi)],
    })
}

/// The B-spline a curve is (every kernel line, conic and spline is one, its NURB made on a
/// copy where it has none yet); `None` for the curves that are not.
pub fn b_spline_part<'c>(k: &Kernel, c: &'c Curve) -> Result<Option<Cow<'c, BSplineCurve>>> {
    use crate::curve::curve::CurveKind;
    Ok(Some(match c.kind() {
        CurveKind::BSpline(b) => Cow::Borrowed(b),
        CurveKind::Line(l) => l.base_with_nurb()?,
        CurveKind::Ellipse(e) if e.base().gw_nurb().is_none() => {
            let mut made = e.clone();
            made.make_nurb(k)?;
            Cow::Owned(made.base().clone_exact())
        }
        CurveKind::Ellipse(e) => Cow::Borrowed(e.base()),
        CurveKind::Hyperbola(h) if h.base().gw_nurb().is_none() => {
            let mut made = h.clone();
            made.make_nurb(None)?;
            Cow::Owned(made.base().clone_exact())
        }
        CurveKind::Hyperbola(h) => Cow::Borrowed(h.base()),
        CurveKind::Parabola(p) if p.base().gw_nurb().is_none() => {
            let mut made = p.clone();
            made.make_nurb(None)?;
            Cow::Owned(made.base().clone_exact())
        }
        CurveKind::Parabola(p) => Cow::Borrowed(p.base()),
        _ => return Ok(None),
    }))
}

/// The record's pcurve of the kernel's UV trim `trim`, the inverse of [`uv_trim`]: the trim
/// runs along its edge over `from` (the edge's kernel interval), the pcurve over `to` (the
/// edge's record interval), so the knots are mapped affinely from one onto the other (copied
/// as they are where the two are the same, the knots at the trim's ends set to `to`'s where
/// they are `from`'s), without the control points whose basis function has no support (as
/// [`spline_record`]). Leaving those out can end the trim a hair inside its edge (a last span
/// shorter than the scaled zero of its end knots is one knot to the kernel's fix-up): an end
/// that close to the edge's is the edge's, so the pcurve covers the edge's whole interval, its
/// points the same. The points are scaled by `scale` in u and v (the record's parameters
/// of a plane face, distances along its unit axes, are its kernel parameters times its
/// scales; `[1, 1]` elsewhere, copied).
///
/// # Errors
///
/// `InvalidInput` for a trim that is no 2D B-spline or has no NURB, or an interval of no
/// length.
pub fn record_trim(
    k: &Kernel,
    trim: &Curve,
    from: &Extent1d,
    to: [f64; 2],
    scale: [f64; 2],
) -> Result<Record2> {
    let bad = |reason: &'static str| SolidError::invalid_input(OP_BACK, reason);
    let b = b_spline_part(k, trim)?.ok_or_else(|| bad("a UV trim with no B-spline form"))?;
    let mut nurb = b
        .gw_nurb()
        .ok_or_else(|| bad("a UV trim without its NURB"))?
        .clone();
    drop_empty_basis(&mut nurb);
    let (f0, f1) = (from.min(), from.max());
    let [t0, t1] = to;
    if !(f1 > f0 && t1 > t0) {
        return Err(bad("an interval has no length"));
    }
    let mut knots = nurb.knots().to_vec();
    let one = scaled_zero2(&f0, &f1);
    let (p, n) = (nurb.degree(), nurb.cpts().len());
    if let (Some(&lo), Some(&hi)) = (knots.get(p), knots.get(n)) {
        if lo > f0 && lo - f0 < one {
            knots.iter_mut().take(p + 1).for_each(|t| *t = t.min(f0));
        }
        if hi < f1 && f1 - hi < one {
            knots.iter_mut().skip(n).for_each(|t| *t = t.max(f1));
        }
    }
    if (f0, f1) != (t0, t1) {
        let s = (t1 - t0) / (f1 - f0);
        knots = knots
            .into_iter()
            .map(|t| {
                if t == f0 {
                    t0
                } else if t == f1 {
                    t1
                } else {
                    t0 + (t - f0) * s
                }
            })
            .collect();
    }
    let [su, sv] = scale;
    let same = su == 1.0 && sv == 1.0;
    let polynomial = nurb.cpts().iter().all(|p| p.w == NOW || p.w == 1.0);
    Ok(if polynomial {
        Record2::Spline {
            knots,
            points: nurb
                .cpts()
                .iter()
                .map(|p| {
                    if same {
                        [p.x, p.y]
                    } else {
                        [su * p.x, sv * p.y]
                    }
                })
                .collect(),
        }
    } else {
        Record2::RationalSpline {
            knots,
            homogeneous: nurb
                .cpts()
                .iter()
                .map(|p| {
                    let w = if p.w == NOW { 1.0 } else { p.w };
                    if same {
                        [p.x, p.y, w]
                    } else {
                        [su * p.x, sv * p.y, w]
                    }
                })
                .collect(),
        }
    })
}

/// A circle or ellipse on the record's frame over `interval` (radians), proved on its conic.
fn conic(
    k: &Kernel,
    frame: &Frame,
    rx: f64,
    ry: f64,
    interval: [f64; 2],
    circle: bool,
) -> Result<EdgeCurve> {
    let bad = |reason: &'static str| SolidError::invalid_input(OP, reason);
    if !(rx > 0.0 && ry > 0.0 && rx.is_finite() && ry.is_finite()) {
        return Err(bad("a radius is not finite and positive"));
    }
    if !(interval[0].is_finite() && interval[1].is_finite()) {
        return Err(bad("a conic's interval is not finite"));
    }
    let (o, x, y) = axes(frame)?;
    let [lo, hi] = turned(interval);
    let deg = Extent1d::from_min_max(degrees(lo), degrees(hi));
    let placement = Axis2Placement::new(o, x, y);
    let mut e = if circle {
        Ellipse::create_canonical_circle(k, &placement, rx, Some(&deg), None)?
    } else {
        Ellipse::create_canonical(k, &placement, rx, ry, Some(&deg), None)?
    };
    e.edit_parameterization(k, &deg, true, None)?;
    if !on_conic(e.base(), o, x, y, rx, ry, circle)? {
        return Err(bad("the conic's NURBS is off the record's conic"));
    }
    Ok(EdgeCurve {
        curve: Curve::from(e),
        interval: deg,
    })
}
