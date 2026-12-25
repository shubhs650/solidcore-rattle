// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_wall` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};
use crate::nurbs::srf_tool::p1::{extract_patch, insert_knots};
use crate::surface::bspline_coincide::{
    certify_nurbs_full_coincidence_map, certify_nurbs_within_tolerance,
};
use crate::surface::implicit::Implicit;

pub const OP_BALL: &str = "surface::offset_wall::medial_ball";
pub const OP_RELATION: &str = "surface::offset_wall::offset_relation";

/// The most steps [`medial_ball`] takes: each either a Newton step inside the bracket or a
/// bisection of it, so 60 bisections alone shrink any bracket below the rounding of its ends.
pub const MAX_BALL_STEPS: u32 = 60;

/// The ball inside a wall that touches its first face at a given point and its second face
/// ([`medial_ball`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ball {
    /// Its radius: half the wall's thickness there.
    pub radius: f64,
    /// Its centre: a point of the mid-surface.
    pub centre: Point3,
    /// Where it touches the first face.
    pub on_first: Point3,
    /// Where it touches the second face's surface: the centre's nearest point on it, over the
    /// face's parameter box.
    pub contact: Point3,
    /// The contact's parameters on the second face.
    pub contact_uv: [f64; 2],
    /// The dot product of the two faces' outward unit normals at the two points: `-1` where they
    /// point straight apart (a wall of even thickness), larger as they lean toward each other.
    pub opposed: f64,
    /// Whether the ball touches the second face's surface square: the line from the contact to
    /// the centre runs along the surface's normal there (within [`SQUARE_SINE`]). A contact held on
    /// a side of the face's parameter box, where the ball reaches past the surface's end, is not.
    pub square: bool,
}

/// The sine of the largest angle between a ball's radius at its contact and the surface's normal
/// there for the ball to touch the surface square ([`Ball::square`]): far above the nearest-point
/// search's own convergence, far below any angle a surface's end makes.
pub const SQUARE_SINE: f64 = 1e-6;

/// Whether the ball of centre `c` touches the surface at `contact`, whose unit normal is `n`,
/// square ([`Ball::square`]).
pub fn touches_square(c: Point3, contact: Point3, n: Vec3) -> bool {
    let e = c - contact;
    let len = e.length();
    len <= f64::EPSILON || e.cross(n).length() <= SQUARE_SINE * len
}

/// How a wall's two faces relate ([`offset_relation`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Relation {
    /// The second face is the first's offset by `thickness` into the material, by closed form or
    /// by definition: the wall is `thickness ± bound` thick everywhere, `bound` the faces'
    /// certified bounds against their definitions, or for analytic faces how far from exactly
    /// aligned they lie over the wall (0 for faces aligned exactly).
    Exact {
        /// The wall's thickness.
        thickness: f64,
        /// The certified bound on how far the wall's thickness departs from `thickness`.
        bound: f64,
    },
    /// The second face is proved within `bound` of the first's offset by `thickness`: the wall is
    /// `thickness ± bound` thick everywhere.
    Certified {
        /// The wall's thickness the proof is about.
        thickness: f64,
        /// The proved bound on how far the wall's thickness departs from `thickness`.
        bound: f64,
    },
    /// Neither: not shown to be an offset wall within the budget (its thickness varies by more,
    /// its faces' parameters are not related as the proof needs, or a step was refused).
    Unproved,
}

impl Relation {
    /// The wall's thickness and the bound on how far it departs from it, for an offset wall.
    #[must_use]
    pub const fn thickness(&self) -> Option<(f64, f64)> {
        match *self {
            Self::Exact { thickness, bound } | Self::Certified { thickness, bound } => {
                Some((thickness, bound))
            }
            Self::Unproved => None,
        }
    }
}

/// A curve in a half-plane of an axis: turned once about the axis, it makes a surface of
/// revolution ([`Revolution`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Profile {
    /// The segment from `start` to `end`.
    Line {
        /// Its start.
        start: Point3,
        /// Its end.
        end: Point3,
    },
    /// The arc about `centre` of `radius`, counter-clockwise about the unit `normal` from the
    /// angle `start` to `end` (radians), angle 0 along the unit `reference` (square to `normal`).
    Arc {
        /// Its centre.
        centre: Point3,
        /// The unit normal of its plane.
        normal: Vec3,
        /// The direction of angle 0.
        reference: Vec3,
        /// Its radius.
        radius: f64,
        /// The start angle.
        start: f64,
        /// The end angle.
        end: f64,
    },
}

/// A surface of revolution: `profile` turned once about the unit `axis` through `origin`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Revolution {
    /// A point of the axis.
    pub origin: Point3,
    /// The unit axis.
    pub axis: Vec3,
    /// The curve turned about it.
    pub profile: Profile,
}

/// The whole surface halfway through a wall one of whose faces lies on the analytic `surface`,
/// through `mid`, a point halfway across the wall, as the profile that turned about its axis
/// makes it. The wall is one of concentric spheres, coaxial cones of one half-angle or tori of
/// one ring ([`analytic_thickness`]), so its mid-surface is one of the same family:
/// - about a sphere's centre `c`: the sphere of radius `|mid - c|`, the half circle from pole to
///   pole about the axis through `c` along z (any axis through the centre makes it; z, as the
///   kernel's sphere is made);
/// - about a cone's axis (through `o` along `a`, radius `r(x) = r0 + x tan` at `o + x a`): the
///   cone of the same half-angle through `mid`, its radius at `o` the distance `rho` of `mid`
///   from the axis less `tan s`, `s = (mid - o) . a`: the apex moves along the axis. Its
///   generator runs over `along` (distances from `o` along `a`), held on the open side of the
///   apex;
/// - about a torus's ring (centre `c`, axis `a`, major radius `R`): the torus of the same ring
///   through `mid`, its minor radius the distance of `mid` from the ring,
///   `sqrt((rho - R)^2 + h^2)`, `h = (mid - c) . a`: its whole tube circle.
///
/// `None` for a plane, a point `mid` on the axis or the centre (no direction from it), or a cone
/// whose span is empty on the open side of its apex.
#[must_use]
pub fn mid_revolution(surface: &Implicit, mid: Point3, along: [f64; 2]) -> Option<Revolution> {
    use std::f64::consts::{PI, TAU};
    match *surface {
        Implicit::Sphere { centre, .. } => {
            let radius = (mid - centre).length();
            (radius > 0.0 && radius.is_finite()).then_some(Revolution {
                origin: centre,
                axis: Vec3::Z,
                profile: Profile::Arc {
                    centre,
                    normal: Vec3::X,
                    reference: Vec3::Z,
                    radius,
                    start: 0.0,
                    end: PI,
                },
            })
        }
        Implicit::Cone {
            origin,
            axis,
            tan_angle,
            ..
        } => {
            let d = mid - origin;
            let s = d.dot(axis);
            let (rho, out) = (d - axis * s).length_and_unit()?;
            let r0 = rho - tan_angle * s;
            let [mut x0, mut x1] = along;
            // the apex, where the radius is 0: the generator stays on the side it opens to
            if tan_angle > 0.0 {
                x0 = x0.max(-r0 / tan_angle);
            } else if tan_angle < 0.0 {
                x1 = x1.min(-r0 / tan_angle);
            }
            if !(x0.is_finite() && x1.is_finite() && x1 > x0) {
                return None;
            }
            let at = |x: f64| origin + axis * x + out * (r0 + tan_angle * x).max(0.0);
            Some(Revolution {
                origin,
                axis,
                profile: Profile::Line {
                    start: at(x0),
                    end: at(x1),
                },
            })
        }
        Implicit::Torus {
            centre,
            axis,
            major,
            ..
        } => {
            let d = mid - centre;
            let h = d.dot(axis);
            let (rho, out) = (d - axis * h).length_and_unit()?;
            let minor = det::hypot(rho - major, h);
            (minor > 0.0 && minor < major).then_some(Revolution {
                origin: centre,
                axis,
                profile: Profile::Arc {
                    centre: centre + out * major,
                    normal: out.cross(axis),
                    reference: out,
                    radius: minor,
                    start: 0.0,
                    end: TAU,
                },
            })
        }
        Implicit::Plane { .. } => None,
    }
}

/// The distinct knots strictly inside `knots` (a clamped knot vector), carried by the affine map
/// of its ends onto `to`, that `to` (another clamped vector) does not already have: what refines
/// `to`'s surface to break wherever `knots`' does.
pub fn knots_to_add(knots: &[f64], to: &[f64]) -> Vec<f64> {
    let (Some(&a0), Some(&a1), Some(&b0), Some(&b1)) =
        (knots.first(), knots.last(), to.first(), to.last())
    else {
        return Vec::new();
    };
    if !(a1 > a0 && b1 > b0) {
        return Vec::new();
    }
    let near = 1e-12 * (b1 - b0);
    let mut out: Vec<f64> = Vec::new();
    for &t in knots {
        let x = b0 + (t - a0) / (a1 - a0) * (b1 - b0);
        let inside = x > b0 + near && x < b1 - near;
        let new = !to.iter().chain(&out).any(|y| (x - y).abs() <= near);
        if inside && new {
            out.push(x);
        }
    }
    out.sort_by(f64::total_cmp);
    out
}

/// `b`, or `b` with its parameters swapped, each as it is or reversed in u, in v or both: the one
/// whose corners lie nearest `g`'s. Which correspondence the proximity proof is asked to prove,
/// not part of the proof: any it proves bounds the two surfaces' distance. `None` where no
/// corner evaluates.
pub fn aligned(g: &Nurb, b: &Nurb) -> Option<Nurb> {
    use crate::nurbs::knots::Side as End;
    let corners = |s: &Nurb| -> Option<[Vec3; 4]> {
        let (u0, u1) = (*s.u_knots().first()?, *s.u_knots().last()?);
        let (v0, v1) = (*s.v_knots().first()?, *s.v_knots().last()?);
        Some([
            s.eval(u0, v0, End::Left, End::Left).ok()?,
            s.eval(u1, v0, End::Right, End::Left).ok()?,
            s.eval(u0, v1, End::Left, End::Right).ok()?,
            s.eval(u1, v1, End::Right, End::Right).ok()?,
        ])
    };
    let target = corners(g)?;
    let mut best: Option<(f64, Nurb)> = None;
    for swap in [false, true] {
        for (ru, rv) in [(false, false), (true, false), (false, true), (true, true)] {
            let mut c = b.clone();
            if swap {
                c.swap_uv();
            }
            if ru {
                let Ok(r) = c.reversed(Direction::U) else {
                    continue;
                };
                c = r;
            }
            if rv {
                let Ok(r) = c.reversed(Direction::V) else {
                    continue;
                };
                c = r;
            }
            let Some(at) = corners(&c) else {
                continue;
            };
            let gap: f64 = target
                .iter()
                .zip(&at)
                .map(|(x, y)| (*x - *y).length())
                .sum();
            if best.as_ref().is_none_or(|(least, _)| gap < *least) {
                best = Some((gap, c));
            }
        }
    }
    best.map(|(_, c)| c)
}

/// The most control points a net refined for the proximity proof may hold ([`with_knots_of`]):
/// a 512 × 512 net, 8 MiB of points. A pair whose refinement would pass it is proved on its nets
/// as they are.
pub const MAX_REFINED_POINTS: usize = 1 << 18;

/// `s` refined, by knot insertion (the same surface, exactly), to break wherever `other` does in
/// its parameters carried onto `s`'s: two nets with a piece for each other's piece, which the
/// proximity proof ([`certify_nurbs_within_tolerance`]) needs where one is far finer than the
/// other (it splits a piece at each of the other's knots, to a set depth). `None` where the
/// refined net would hold more than `cap` control points (checked before anything is made), or an
/// insertion is refused.
pub fn with_knots_of(s: &Nurb, other: &Nurb, cap: usize) -> Option<Nurb> {
    let (u, v) = (
        knots_to_add(other.u_knots(), s.u_knots()),
        knots_to_add(other.v_knots(), s.v_knots()),
    );
    let points = (s.n() + 1 + u.len()).checked_mul(s.m() + 1 + v.len())?;
    if points > cap {
        return None;
    }
    let mut out = s.clone();
    for (dir, x) in [(Direction::U, u), (Direction::V, v)] {
        if !x.is_empty() {
            out = insert_knots(&out, &x, dir).ok()?;
        }
    }
    Some(out)
}

/// The thickness `values` (each derived exactly) give: the first, where every one is finite and
/// positive, all agree with it within `bounds`, and it lies within `budget + bounds` of
/// `estimate`. `None` with no values or any other.
pub fn agreed(values: &[f64], estimate: f64, budget: f64, bounds: f64) -> Option<f64> {
    let first = *values.first()?;
    let sound = values
        .iter()
        .all(|t| t.is_finite() && *t > 0.0 && (t - first).abs() <= bounds);
    (sound && (first - estimate).abs() <= budget + bounds).then_some(first)
}
