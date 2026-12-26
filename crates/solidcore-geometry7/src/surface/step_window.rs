// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! (not upstream) A face's STEP parameter window from its boundary: the box in the
//! surface's STEP (u, v) parameters that the face's bounding edges span on it, each
//! edge's extremes found exactly, unwound along the surface's periodic directions.
//!
//! Upstream: none (solidcore's STEP reader, #2578). The idea is SolidCraft's reader
//! (`crates/step/src/topology/swept.rs` `span`, `range`, `trimmed_range`,
//! `widest_gap`, `common_angle`, `crates/step/src/topology.rs` `Builder::extent` and
//! `face_extent`, and `crates/geom/src/brep/form.rs` `extent`, at a5b71ca2; MIT OR
//! Apache-2.0), which samples each edge; here each edge's extremes are its
//! stationary points. The computations are the kernel's own: a point's parameters
//! are [`Surface::step_inversion_unbounded`]'s, the rates [`Surface::evaluate_step`]'s
//! where they have no closed form (on a copy that evaluates outside the surface's
//! current domain, as the inversion reads it), the edges' pieces their exact NURB
//! Bezier segments
//! ([`create_bez_segments`]) or their lines and conic arcs, and the stationary points
//! without a closed form are certified roots solved by
//! [`LocalSolve1d::solve_by_bisection`].
//!
//! | Rust                 | SolidCraft                                                  |
//! |----------------------|-------------------------------------------------------------|
//! | [`face_window`]      | `form::extent`, `Builder::extent`, `face_extent`; `swept::span`, `range`, `trimmed_range`, `widest_gap`, `common_angle` (a swept surface's profile range is its window's v) |
//! | [`BoundaryEdge`]     | `form::extent`'s `(&Curve, [f64; 2], bool)` loop entries    |
//! | [`WindowMargin`]     | `swept::MARGIN` (and step-brep's 5 %): ops' choice now      |
//!
//! Deviations: not a port. Recursion: halving a piece of an edge to decide its turn
//! round a period stops at [`MAX_SPLIT_DEPTH`] levels; the root isolation is a loop
//! over an explicit stack, at most [`MAX_ISOLATION_DEPTH`] halvings deep and
//! [`MAX_ISOLATION_BRACKETS`] brackets long.
pub(crate) use ::solidcore_geometry5::surface::step_window::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface::p1::LocationType;
use crate::nurbs::b_spline_surface_n_lib::EvaluateFlags;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::nurbs_crv::create_bez_segments;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;

/// One edge of a face's boundary loop, as the loop uses it: the edge's curve, its
/// STEP interval on that curve and the direction the loop runs along it.
///
/// A face's loops are lists of these in loop order, each edge running on from where
/// the one before it ends. The loops are oriented as they bound the face: the face
/// lies on their left about the surface's STEP normal `Su x Sv` (a file's
/// `FACE_BOUND.orientation` applied, and every loop reversed when the face's
/// `same_sense` is false).
#[derive(Debug, Clone, Copy)]
pub struct BoundaryEdge<'a> {
    /// The edge's curve (for a `CIRCLE` or an `ELLIPSE` the full conic), whose STEP
    /// parameters [`Self::interval`] is in (those of [`Curve::evaluate_step_point`]).
    pub curve: &'a Curve,
    /// The edge's STEP interval on [`Self::curve`], lower parameter first: the
    /// [`crate::curve::step_edge::StepEdgeInterval::interval`] of
    /// [`crate::curve::step_edge::edge_interval`].
    pub interval: Extent1d,
    /// The loop runs along the curve's parameter, from the interval's minimum to its
    /// maximum; when false, from the maximum down to the minimum.
    pub forward: bool,
}

/// The surface, the tolerance of its boundary and its shape.
pub struct Map<'a> {
    pub surface: &'a Surface,
    /// A copy of the surface that evaluates outside its current domain instead of
    /// clamping to it, when the surface clamps: a boundary is read wherever it lies on
    /// the surface, as its points' parameters are.
    pub unclamped: Option<Surface>,
    pub tol: f64,
    pub shape: Shape,
}

impl<'a> Map<'a> {
    pub fn of(surface: &'a Surface, tol: f64) -> Result<Self> {
        let shape = match surface.kind() {
            SurfaceKind::Plane(s) => Shape::Plane {
                frame: Frame::of(s.position()),
            },
            SurfaceKind::Cone(s) => {
                let c = s.canonical();
                Shape::Revolved {
                    frame: Frame::of(&c.origin),
                    along: Along::Height {
                        radius: c.radius,
                        tan: det::tan(c.semi_angle_deg.to_radians()),
                    },
                }
            }
            SurfaceKind::Sphere(s) => Shape::Revolved {
                frame: Frame::of(s.base().position()),
                along: Along::Latitude,
            },
            SurfaceKind::Torus(s) => Shape::Revolved {
                frame: Frame::of(s.base().position()),
                along: Along::Tube {
                    major: s.major_radius(),
                },
            },
            SurfaceKind::SurfOfRevolution(s) => Shape::Revolved {
                frame: Frame::of(s.position()),
                along: Along::Profile {
                    periodic: matches!(s.gen_curve().map(Curve::kind), Some(CurveKind::Ellipse(_))),
                },
            },
            SurfaceKind::SurfOfExtrusion(s) => {
                match (s.gen_curve(), s.extrusion_vector().unitize()) {
                    (Some(profile), Ok(dir)) => Shape::Extruded {
                        dir,
                        flat: across(profile, dir),
                        periodic: matches!(profile.kind(), CurveKind::Ellipse(_)),
                    },
                    _ => Shape::Other,
                }
            }
            _ => Shape::Other,
        };
        Ok(Self {
            surface,
            unclamped: with_out_of_bounds_enabled(surface)?,
            tol,
            shape,
        })
    }

    pub const fn periodic(&self, d: usize) -> bool {
        match &self.shape {
            Shape::Revolved { along, .. } => {
                d == 0
                    || matches!(
                        along,
                        Along::Tube { .. } | Along::Profile { periodic: true }
                    )
            }
            Shape::Extruded { periodic, .. } => d == 0 && *periodic,
            Shape::Plane { .. } | Shape::Other => false,
        }
    }

    /// The window of a face without edge loops: the whole of a closed surface.
    pub fn whole(&self) -> Result<Extent2d> {
        match &self.shape {
            Shape::Revolved {
                along: Along::Latitude,
                ..
            } => Ok(Extent2d::from_bounds(0.0, -90.0, PERIOD, 90.0)),
            Shape::Revolved {
                along: Along::Tube { .. },
                ..
            } => Ok(Extent2d::from_bounds(0.0, 0.0, PERIOD, PERIOD)),
            _ => Err(SolidError::invalid_input(
                OP,
                "no edge loop on a surface that is not closed",
            )),
        }
    }
}

/// Whether the curve `profile` lies in a plane across the unit `dir`: its NURB's
/// control points, which bound it, at one height along `dir` (false without a NURB).
fn across(profile: &Curve, dir: Vec3) -> bool {
    let natural = profile.natural_interval();
    let Ok(pieces) = Bezier::pieces(profile, natural.min(), natural.max(), false) else {
        return false;
    };
    let points: Vec<Vec3> = pieces.iter().flat_map(Bezier::points).collect();
    let (lo, hi) = points
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| {
            (a.min(p.dot(dir)), b.max(p.dot(dir)))
        });
    let size = points.iter().fold(0.0_f64, |m, p| m.max(p.length()));
    !points.is_empty() && hi - lo <= EFF_ZERO * (1.0 + size)
}

/// An edge's curve in the parameter its stationary points are found in (the STEP
/// parameter of a line or a conic, else the natural one), and where the loop enters
/// and leaves it.
pub struct EdgeCurve<'a> {
    pub curve: &'a Curve,
    pub from: f64,
    pub to: f64,
}

impl<'a> EdgeCurve<'a> {

    /// The parameters strictly between `from` and `to` where u or v is stationary (or
    /// the curve meets the axis), and the edge's middle, in loop order.
    pub fn stationary(&self, map: &Map<'_>) -> Result<Vec<f64>> {
        let (lo, hi) = (self.from.min(self.to), self.from.max(self.to));
        let mut ts = Vec::new();
        for d in 0..2 {
            match closed_form(self.curve, map, d) {
                Some(Roots::Monotone) => {}
                Some(Roots::Every { base, step }) => push_every(&mut ts, base, step, lo, hi),
                Some(Roots::Turns(roots)) => {
                    for r in roots.into_iter().flatten() {
                        push_every(&mut ts, r, PERIOD, lo, hi);
                    }
                }
                Some(Roots::Once(t)) => {
                    if t > lo && t < hi {
                        ts.push(t);
                    }
                }
                None => ts.extend(self.certified(map, d, lo, hi)?),
            }
        }
        // the edge's middle too: an edge from pole to pole has an angle there only
        if lo < hi {
            ts.push(0.5 * (lo + hi));
        }
        ts.sort_by(f64::total_cmp);
        ts.dedup();
        if self.to < self.from {
            ts.reverse();
        }
        Ok(ts)
    }

    /// The parameters strictly between `lo` and `hi` where direction `d` may be
    /// stationary (every one where it is), without a closed form: the certified roots
    /// ([`roots`]) of [`candidates`] on each exact Bezier piece of the curve, and the
    /// pieces' ends.
    fn certified(&self, map: &Map<'_>, d: usize, lo: f64, hi: f64) -> Result<Vec<f64>> {
        let step = matches!(
            self.curve.kind(),
            CurveKind::Line(_) | CurveKind::Ellipse(_)
        );
        let mut ts = Vec::new();
        for piece in Bezier::pieces(self.curve, lo, hi, step)? {
            let c = candidates(map, &piece, d).ok_or(SolidError::Unsupported {
                operation: OP,
                reason: "stationary points on this kind of surface (no polynomial for them)",
            })?;
            // the piece's ends too: a root on a knot is no piece's interior root
            for s in [0.0, 1.0].into_iter().chain(roots(&c)?) {
                let t = piece.param(s);
                if t > lo && t < hi {
                    ts.push(t);
                }
            }
        }
        Ok(ts)
    }
}

/// A Bezier piece of an edge's curve, exact: its homogeneous control points
/// (`w P`, `w`) over `s` in `[0, 1]`, and how `s` maps to the edge's parameter.
struct Bezier {
    cp: Vec<[f64; 4]>,
    param: PieceParam,
}

impl Bezier {
    /// The exact Bezier pieces of `curve` between its parameters `lo` and `hi`: in the
    /// STEP parameter (`step`) a line's one segment and a conic's arcs of at most a
    /// quarter turn, else the Bezier segments of the curve's NURB in its natural
    /// parameter, cut to `lo..hi`.
    fn pieces(curve: &Curve, lo: f64, hi: f64, step: bool) -> Result<Vec<Self>> {
        if lo.partial_cmp(&hi) != Some(core::cmp::Ordering::Less) {
            return Ok(Vec::new());
        }
        match (step, curve.kind()) {
            (true, CurveKind::Line(l)) => {
                let c = l.canonical();
                let at = |t: f64| c.point + t * c.vector;
                Ok(vec![Self {
                    cp: vec![homogeneous(at(lo), 1.0), homogeneous(at(hi), 1.0)],
                    param: PieceParam::Linear { t0: lo, t1: hi },
                }])
            }
            (true, CurveKind::Ellipse(e)) => {
                let c = e.canonical();
                let (o, x, y) = (
                    c.position.origin(),
                    c.position.x_axis(),
                    c.position.y_axis(),
                );
                let at = |deg: f64| {
                    let r = deg.to_radians();
                    o + c.radius_x * det::cos(r) * x + c.radius_y * det::sin(r) * y
                };
                // quarter turns at most (a conic's interval spans at most two turns)
                let n = ((hi - lo) / (PERIOD / 4.0)).ceil().clamp(1.0, 8.0);
                let step = (hi - lo) / n;
                let mut out = Vec::new();
                for i in 0..n as usize {
                    let a = lo + step * i as f64;
                    let half = 0.5 * step;
                    let mid = a + half;
                    let w = det::cos(half.to_radians());
                    let corner = o
                        + (c.radius_x * det::cos(mid.to_radians()) * x
                            + c.radius_y * det::sin(mid.to_radians()) * y)
                            / w;
                    out.push(Self {
                        cp: vec![
                            homogeneous(at(a), 1.0),
                            homogeneous(corner, w),
                            homogeneous(at(a + step), 1.0),
                        ],
                        param: PieceParam::Arc { mid, half },
                    });
                }
                Ok(out)
            }
            _ => {
                let nurb = curve_nurb(curve)?;
                let mut out = Vec::new();
                for seg in create_bez_segments(&nurb).map_err(SolidError::nurbs_routine(OP))? {
                    let (Some(&k0), Some(&k1)) = (seg.knots().first(), seg.knots().last()) else {
                        continue;
                    };
                    let (a, b) = (lo.max(k0), hi.min(k1));
                    if !(a < b && k0 < k1) {
                        continue;
                    }
                    let cp: Vec<[f64; 4]> = seg.cpts().iter().map(|p| control(*p)).collect();
                    let cp = cut(&cp, (a - k0) / (k1 - k0), (b - k0) / (k1 - k0));
                    out.push(Self {
                        cp,
                        param: PieceParam::Linear { t0: a, t1: b },
                    });
                }
                Ok(out)
            }
        }
    }

    /// The piece's Euclidean control points (they bound it: its weights are positive).
    fn points(&self) -> impl Iterator<Item = Vec3> + '_ {
        self.cp
            .iter()
            .map(|c| Vec3::new(c[0] / c[3], c[1] / c[3], c[2] / c[3]))
    }

    /// The edge's parameter at the piece's `s`.
    fn param(&self, s: f64) -> f64 {
        match self.param {
            PieceParam::Linear { t0, t1 } => t0 + s * (t1 - t0),
            PieceParam::Arc { mid, half } => {
                let q = (2.0 * s - 1.0) * det::tan(0.5 * half.to_radians());
                mid + 2.0 * det::atan(q).to_degrees()
            }
        }
    }

    /// The Bernstein polynomials, over `s`, of the piece's homogeneous coordinates in
    /// `frame` (`w (P - O)` along X, Y and Z) and of the numerator `w Q' - w' Q` of
    /// its tangent (`P' = D / w^2`, the same direction) along X, Y and Z.
    fn coordinates(&self, frame: &Frame) -> Coordinates {
        let w: Vec<f64> = self.cp.iter().map(|c| c[3]).collect();
        let along = |axis: Vec3| -> Vec<f64> {
            self.cp
                .iter()
                .map(|c| (Vec3::new(c[0], c[1], c[2]) - c[3] * frame.o).dot(axis))
                .collect()
        };
        let q = [along(frame.x), along(frame.y), along(frame.z)];
        // the tangent's numerator is independent of the origin: Q - w O has it too
        let dw = derivative(&w);
        let d = q
            .clone()
            .map(|qi| sub(&product(&w, &derivative(&qi)), &product(&dw, &qi)));
        Coordinates { w, q, d }
    }
}

/// The NURB of a curve that has one exactly.
fn curve_nurb(curve: &Curve) -> Result<NurbCurve> {
    let none = || SolidError::Unsupported {
        operation: OP,
        reason: "an edge curve without an exact NURB",
    };
    exact_nurb(curve)?.ok_or_else(none)
}

/// The NURB of `curve` where it has one exactly, `None` where it has none.
fn exact_nurb(curve: &Curve) -> Result<Option<NurbCurve>> {
    Ok(match curve.kind() {
        CurveKind::BSpline(b) => b.gw_nurb().cloned(),
        CurveKind::Ellipse(e) => e.base().gw_nurb().cloned(),
        CurveKind::Parabola(p) => p.base().gw_nurb().cloned(),
        CurveKind::Hyperbola(h) => h.base().gw_nurb().cloned(),
        CurveKind::Line(l) => l.base_with_nurb()?.gw_nurb().cloned(),
        _ => None,
    })
}

/// Whether `curve` has an exact NURB: the boundary curves the window reads
/// ([`crate::surface::step_seam::seam_into_widest_gap`]'s), any other refused.
///
/// # Errors
/// Those of making a line's NURB.
pub fn has_exact_nurb(curve: &Curve) -> Result<bool> {
    Ok(exact_nurb(curve)?.is_some())
}

/// A polynomial over a Bezier piece whose roots include every parameter where
/// direction `d` is stationary along it, or `None` where the surface has none.
fn candidates(map: &Map<'_>, piece: &Bezier, d: usize) -> Option<Vec<f64>> {
    let frame = match &map.shape {
        Shape::Plane { frame } | Shape::Revolved { frame, .. } => *frame,
        Shape::Extruded { dir, .. } => Frame::across(*dir),
        Shape::Other => return None,
    };
    let Coordinates { w, q, d: t } = piece.coordinates(&frame);
    let [qx, qy, qz] = &q;
    let [tx, ty, tz] = &t;
    // a component that vanishes on the piece is the next one's to give
    let first_of = |a: Vec<f64>, b: Vec<f64>| {
        let s = size(&a).max(size(&b));
        if vanishes(&a, s) {
            b
        } else {
            a
        }
    };
    Some(match (&map.shape, d) {
        // u and v along X and Y
        (Shape::Plane { .. }, 0) => tx.clone(),
        (Shape::Plane { .. }, _) => ty.clone(),
        // the angle about Z: ((P - O) x P') . Z, times w^3
        (Shape::Revolved { .. }, 0) => sub(&product(qx, ty), &product(qy, tx)),
        (Shape::Revolved { along, .. }, _) => match along {
            // the height, and the latitude (monotone in it): Z . P'
            Along::Height { .. } | Along::Latitude => tz.clone(),
            // the tube angle atan2(h, rho - R): its rate times w^4 is E - R w rho h'
            // (E = rho^2 h' - h (rad . P'), all times w's powers); its roots are among
            // those of E^2 - R^2 w^2 rho^2 h'^2
            Along::Tube { major } => {
                let rho2 = add(&product(qx, qx), &product(qy, qy));
                let e = sub(
                    &product(&rho2, tz),
                    &product(qz, &add(&product(qx, tx), &product(qy, ty))),
                );
                let f = product(&product(&product(&w, &w), &rho2), &product(tz, tz));
                sub(&product(&e, &e), &scaled(&f, major * major))
            }
            // the profile parameter: where it is stationary the point's meridian
            // coordinates (rho, h) are, so h' or else rho rho' vanishes
            Along::Profile { .. } => first_of(tz.clone(), add(&product(qx, tx), &product(qy, ty))),
        },
        // the profile parameter: stationary where the point's projection across the
        // extrusion is, so its X component (else its Y) vanishes
        (Shape::Extruded { .. }, 0) => first_of(tx.clone(), ty.clone()),
        // along the extrusion: P' . dir, when the profile lies across it
        (Shape::Extruded { flat: true, .. }, _) => tz.clone(),
        (Shape::Extruded { flat: false, .. } | Shape::Other, _) => return None,
    })
}

/// The stationary parameters of direction `d` of `map` along `curve` in closed form,
/// or `None` where there is none.
fn closed_form(curve: &Curve, map: &Map<'_>, d: usize) -> Option<Roots> {
    match curve.kind() {
        CurveKind::Line(l) => {
            let c = l.canonical();
            let (p, v) = (c.point, c.vector);
            match &map.shape {
                // linear in the parameter
                Shape::Plane { .. } => Some(Roots::Monotone),
                Shape::Revolved { frame, along } => {
                    let w = p - frame.o;
                    // ((P - O) x V) . Z is constant along the line: zero when it lies in
                    // a plane through the axis
                    let through = w.cross(v).dot(frame.z).abs()
                        <= EFF_ZERO * w.length().max(1.0) * v.length();
                    if d == 0 {
                        if !through {
                            return Some(Roots::Monotone);
                        }
                        // in a plane through the axis its angle is constant, but where it
                        // meets the axis
                        let (rw, rv) = (frame.radial(w), frame.radial(v));
                        let rv2 = rv.length_squared();
                        if rv2 == 0.0 {
                            return Some(Roots::Monotone);
                        }
                        return Some(Roots::Once(-rw.dot(rv) / rv2));
                    }
                    match along {
                        // linear in the parameter
                        Along::Height { .. } => Some(Roots::Monotone),
                        // a line in a plane through the axis is the profile's
                        Along::Profile { .. } if through => Some(Roots::Monotone),
                        _ => None,
                    }
                }
                Shape::Extruded { .. } | Shape::Other => None,
            }
        }
        CurveKind::Ellipse(e) => {
            let c = e.canonical();
            let (cx, xa, ya) = (
                c.position.origin(),
                c.position.x_axis(),
                c.position.y_axis(),
            );
            let (a, b) = (c.radius_x, c.radius_y);
            let size = a.max(b);
            // the extremes of (P - O) . w: -a sin t (X . w) + b cos t (Y . w) = 0
            let linear = |w: Vec3| -> Roots {
                let (s, t) = (a * xa.dot(w), b * ya.dot(w));
                if det::hypot(s, t) <= EFF_ZERO * size {
                    Roots::Monotone
                } else {
                    Roots::Every {
                        base: det::atan2(t, s).to_degrees(),
                        step: PERIOD / 2.0,
                    }
                }
            };
            match &map.shape {
                Shape::Plane { frame } => Some(linear(if d == 0 { frame.x } else { frame.y })),
                Shape::Revolved { frame, along } => {
                    let w = cx - frame.o;
                    let n = xa.cross(ya);
                    // ((P - O) x P') . Z = al cos t + be sin t + ga (per radian)
                    let al = b * w.cross(ya).dot(frame.z);
                    let be = -a * w.cross(xa).dot(frame.z);
                    let ga = a * b * n.dot(frame.z);
                    let scale = size * (w.length() + size);
                    let through =
                        det::hypot(al, be) <= EFF_ZERO * scale && ga.abs() <= EFF_ZERO * scale;
                    let about = frame.radial(w).length() <= EFF_ZERO * (w.length() + size)
                        && frame.radial(n).length() <= EFF_ZERO;
                    if d == 0 {
                        if through {
                            // in a plane through the axis its angle is constant, but where
                            // it meets the axis: (P - O) . m = 0 across the plane
                            let m = frame.z.cross(n).unitize().ok()?;
                            return Some(sine_roots(a * xa.dot(m), b * ya.dot(m), w.dot(m)));
                        }
                        return Some(sine_roots(al, be, ga));
                    }
                    match along {
                        Along::Height { .. } | Along::Latitude => Some(linear(frame.z)),
                        // an iso circle, or the profile (the tube) itself
                        Along::Tube { .. } | Along::Profile { .. } if about || through => {
                            Some(Roots::Monotone)
                        }
                        _ => None,
                    }
                }
                Shape::Extruded { .. } | Shape::Other => None,
            }
        }
        _ => None,
    }
}

/// The angle about the axis of the direction `w` (a loop's tangent at a point on the
/// axis, pointing into the piece).
pub fn limit(map: &Map<'_>, w: Vec3) -> Result<f64> {
    let Shape::Revolved { frame, .. } = &map.shape else {
        return Err(SolidError::invalid_input(
            OP,
            "an axis point on a surface without axis",
        ));
    };
    let r = frame.radial(w);
    if r.length() <= EFF_ZERO * w.length() {
        return Err(SolidError::Unsupported {
            operation: OP,
            reason: "a loop through a point on the axis along the axis",
        });
    }
    Ok(frame.angle(r))
}
