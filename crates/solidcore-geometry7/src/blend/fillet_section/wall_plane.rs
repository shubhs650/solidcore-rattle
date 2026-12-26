// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::wall_plane` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::blend::fillet_section::wall_plane::*;

use crate::error::Result;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::p1::CanonicalSurfaceData;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::knots::Side;
use crate::nurbs::planar_offset::{
    bezier_pieces, certify_offset_piece, elevate_points, fit_planar_offset, nearest_on_pieces,
    profile_on_knots, restrict, split_profile_at, PlanarSpline, ProfilePiece,
};
use crate::surface::procedural_blend::{BlendDefinitionInput, ProceduralBlend};
use crate::surface::surface::{Surface, SurfaceKind};

/// The plane as its affine parameter: `S(u, v) = o + u U + v V`.
pub struct PlaneFrame {
    pub o: Point3,
    pub u: Vec3,
    pub v: Vec3,
    pub n: Vec3,
}

impl PlaneFrame {
    /// The plane's own affine map, unclamped (its evaluation clamps to its domain, and the
    /// round's rails run past the face on an open edge).
    fn of(s: &Surface) -> Option<Self> {
        let SurfaceKind::Plane(p) = s.kind() else {
            return None;
        };
        let o = p.evaluate_point_fast(Point2::new(0.0, 0.0));
        let u = p.evaluate_point_fast(Point2::new(1.0, 0.0)) - o;
        let v = p.evaluate_point_fast(Point2::new(0.0, 1.0)) - o;
        let w = p.evaluate_point_fast(Point2::new(1.0, 1.0)) - o;
        let n = unit(u.cross(v))?;
        let scale = u.length().max(v.length()).max(1.0);
        if (w - u - v).length() > SHAPE_REL * scale {
            return None;
        }
        Some(Self { o, u, v, n })
    }

    /// The plane's point at its `(u, v)`.
    pub fn at(&self, q: Point2) -> Point3 {
        self.o + self.u * q.x + self.v * q.y
    }

    /// The plane's (u, v) of a point on it.
    pub fn uv(&self, x: Point3) -> Point2 {
        let d = x - self.o;
        let (uu, uv, vv) = (self.u.dot(self.u), self.u.dot(self.v), self.v.dot(self.v));
        let (du, dv) = (d.dot(self.u), d.dot(self.v));
        let det = uu * vv - uv * uv;
        Point2::new((du * vv - dv * uv) / det, (dv * uu - du * uv) / det)
    }
}

/// The wall as a profile pushed along the plane's normal: its curved direction's knots and
/// the profile's control points (`base`, on the wall's first linear row), the push `push`
/// (one linear step), whether the curved direction is the wall's v, and its linear knots.
pub struct Wall {
    pub knots: Vec<f64>,
    pub base: Vec<Point3>,
    pub push: Vec3,
    pub swapped: bool,
    pub lin: [f64; 2],
}

impl Wall {
    fn of(s: &Surface, plane_n: Vec3) -> Result<Option<Self>> {
        let SurfaceKind::BSpline(bs) = s.kind() else {
            return Ok(None);
        };
        let c = bs.canonical()?;
        if !c.weights.is_empty() {
            let w0 = c.weights.first().copied().unwrap_or(1.0);
            if c.weights
                .iter()
                .any(|&w| (w - w0).abs() > SHAPE_REL * w0.abs())
            {
                return Ok(None);
            }
        }
        let expand = |kn: &[f64], m: &[usize]| -> Vec<f64> {
            kn.iter()
                .zip(m)
                .flat_map(|(&x, &n)| core::iter::repeat_n(x, n))
                .collect()
        };
        let uk = expand(&c.u_knots, &c.u_multiplicities);
        let vk = expand(&c.v_knots, &c.v_multiplicities);
        let nu = uk.len().saturating_sub(c.u_degree + 1);
        let nv = vk.len().saturating_sub(c.v_degree + 1);
        if nu * nv != c.control_points.len() {
            return Ok(None);
        }
        let at = |i: usize, j: usize| c.control_points.get(i * nv + j).copied();
        // the linear direction: degree 1, two rows
        let (swapped, count, knots, lin_knots) = if c.v_degree == 1 && nv == 2 && c.u_degree == 3 {
            (false, nu, uk, vk)
        } else if c.u_degree == 1 && nu == 2 && c.v_degree == 3 {
            (true, nv, vk, uk)
        } else {
            return Ok(None);
        };
        let (Some(&l0), Some(&l1)) = (lin_knots.get(1), lin_knots.get(2)) else {
            return Ok(None);
        };
        let mut base = Vec::new();
        let mut push: Option<Vec3> = None;
        let mut scale = 1.0_f64;
        for i in 0..count {
            let (a, b) = if swapped {
                (at(0, i), at(1, i))
            } else {
                (at(i, 0), at(i, 1))
            };
            let (Some(a), Some(b)) = (a, b) else {
                return Ok(None);
            };
            scale = scale.max(a.length()).max(b.length());
            let d = b - a;
            match push {
                None => push = Some(d),
                Some(p) => {
                    if (d - p).length() > SHAPE_REL * scale {
                        return Ok(None);
                    }
                }
            }
            base.push(a);
        }
        let Some(push) = push else {
            return Ok(None);
        };
        // pushed along the plane's normal, and the profile in a plane parallel to it
        if push.cross(plane_n).length() > SHAPE_REL * scale * push.length().max(1.0) {
            return Ok(None);
        }
        let Some(&b0) = base.first() else {
            return Ok(None);
        };
        if base
            .iter()
            .any(|&b| (b - b0).dot(plane_n).abs() > SHAPE_REL * scale)
        {
            return Ok(None);
        }
        Ok(Some(Self {
            knots,
            base,
            push,
            swapped,
            lin: [l0, l1],
        }))
    }
}

/// A definition of one radius between such a pair, in closed form: the plane and its frame,
/// the wall, which support is the plane, the ball centre's height off the plane and the
/// plane foot's offset from the profile along the profile's right normal, and the profile
/// as its Bezier pieces in the plane's frame. One reading of the faces, for the build and
/// for the certificate ([`closed_form_distance`]).
pub struct ClosedForm {
    pub plane: PlaneFrame,
    pub wall: Wall,
    /// The plane's index among the supports.
    pub ip: usize,
    pub ex: Vec3,
    pub ey: Vec3,
    /// The ball centre's height off the plane, along its normal.
    pub h: f64,
    /// The plane foot's offset from the profile, along its right normal.
    pub d: f64,
    /// The wall's linear parameter at the centre's height.
    pub lin: f64,
    pub profile: Vec<ProfilePiece>,
}

impl ClosedForm {
    /// The closed form of a ball of `radius` on `sides` of `faces` (each +-1 along its
    /// face's normal, as the station's system reads them: the centre is the foot plus the
    /// side times the radius times the unit `S_u x S_v`). `None` where the faces are not a
    /// plane and a wall that is its profile pushed straight out of it, or the centre's
    /// height is off the wall.
    ///
    /// The plane's `S_u x S_v` is its frame's normal `n`, so the centre is at height
    /// `side_plane r`. The wall is `base(t) + lambda push`, `push = along n`, so its
    /// `S_u x S_v` is `base' x push = along (base' x n)`, and `base' x n` is the profile's
    /// right normal in the frame `(ex, ey, n)`; reversed where the wall's u is the push.
    pub fn of(faces: [&Surface; 2], sides: [f64; 2], radius: f64) -> Result<Option<Self>> {
        if !(radius > 0.0 && radius.is_finite()) || sides.iter().any(|s| s.abs() != 1.0) {
            return Ok(None);
        }
        let [f0, f1] = faces;
        let (ip, plane) = match (PlaneFrame::of(f0), PlaneFrame::of(f1)) {
            (Some(p), None) => (0usize, p),
            (None, Some(p)) => (1usize, p),
            _ => return Ok(None),
        };
        let iw = 1 - ip;
        let Some(wall) = Wall::of(if iw == 0 { f0 } else { f1 }, plane.n)? else {
            return Ok(None);
        };
        let along = wall.push.dot(plane.n);
        let Some(ex) = unit(plane.u) else {
            return Ok(None);
        };
        let ey = plane.n.cross(ex);
        let (Some(&b0), Some(&s_p), Some(&s_w)) = (wall.base.first(), sides.get(ip), sides.get(iw))
        else {
            return Ok(None);
        };
        if along == 0.0 || !along.is_finite() {
            return Ok(None);
        }
        let h = s_p * radius;
        // the wall's linear parameter there: on the wall
        let share = (h - (b0 - plane.o).dot(plane.n)) / along;
        if !(-SHAPE_REL..=1.0 + SHAPE_REL).contains(&share) {
            return Ok(None);
        }
        let lin = wall.lin[0] + share * (wall.lin[1] - wall.lin[0]);
        let flip = if wall.swapped { -1.0 } else { 1.0 };
        let d = s_w * radius * along.signum() * flip;
        let to2 = |x: Point3| Point2::new((x - plane.o).dot(ex), (x - plane.o).dot(ey));
        let profile = PlanarSpline {
            degree: 3,
            knots: wall.knots.clone(),
            points: wall.base.iter().map(|&b| to2(b)).collect(),
        };
        let Some(profile) = bezier_pieces(&profile) else {
            return Ok(None);
        };
        Ok(Some(Self {
            plane,
            wall,
            ip,
            ex,
            ey,
            h,
            d,
            lin,
            profile,
        }))
    }

    /// The run of the profile a round from `start` to `end` (points on the wall, or their
    /// images in the plane) covers: the whole profile where it is closed and so is the run
    /// (`start` and `end` one point), else from the profile's parameter nearest `start` to the
    /// one nearest `end` ([`nearest_on_pieces`]), each within `reach` of the profile, the run
    /// going the profile's way. Its pieces cut there, and its ends' parameters.
    pub fn run(&self, start: Point2, end: Point2, reach: f64) -> Option<(Vec<ProfilePiece>, f64, f64)> {
        let (first, last) = (self.profile.first()?, self.profile.last()?);
        let (p0, p1) = (*first.cps.first()?, *last.cps.last()?);
        let apart =
            |a: Point2, b: Point2| ((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y)).sqrt();
        if apart(p0, p1) <= reach && apart(start, end) <= reach && apart(start, p0) <= reach {
            return Some((self.profile.clone(), first.a, last.b));
        }
        let (ts, ds) = nearest_on_pieces(&self.profile, start)?;
        let (te, de) = nearest_on_pieces(&self.profile, end)?;
        if !(ds <= reach && de <= reach && positive(te - ts)) {
            return None;
        }
        let mut breaks = vec![ts];
        breaks.extend(
            self.profile
                .iter()
                .map(|p| p.b)
                .filter(|&b| b > ts && b < te),
        );
        breaks.push(te);
        Some((split_profile_at(&self.profile, &breaks)?, ts, te))
    }

    /// A point's coordinates in the plane's frame.
    pub fn to2(&self, x: Point3) -> Point2 {
        let r = x - self.plane.o;
        Point2::new(r.dot(self.ex), r.dot(self.ey))
    }

    /// The point of the frame's `p` at `height` off the plane.
    pub fn at(&self, p: Point2, height: f64) -> Point3 {
        self.plane.o + self.ex * p.x + self.ey * p.y + self.plane.n * height
    }
}

/// Whether the traced rail `rail` over `[c0, c1]` lies on the profile's run `[ta, tb]`: each of
/// [`RUN_SAMPLES`] inner points of it within `reach` of the profile, at a profile parameter in
/// the run (give or take a hundredth of the run's length, the samples being well inside it).
pub fn rail_on_run(
    cf: &ClosedForm,
    rail: &BSplineCurve,
    [c0, c1]: [f64; 2],
    [ta, tb]: [f64; 2],
    reach: f64,
) -> Result<bool> {
    let slack = 0.01 * (tb - ta);
    for i in 1..=RUN_SAMPLES {
        let f = f64::from(i) / f64::from(RUN_SAMPLES + 1);
        let x = rail.evaluate_point(c0 + (c1 - c0) * f)?;
        let Some((t, d)) = nearest_on_pieces(&cf.profile, cf.to2(x)) else {
            return Ok(false);
        };
        if !(d <= reach && t >= ta - slack && t <= tb + slack) {
            return Ok(false);
        }
    }
    Ok(true)
}
