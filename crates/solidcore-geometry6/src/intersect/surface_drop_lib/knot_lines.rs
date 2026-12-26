// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The knot lines of a drop surface across which its parameterisation is only
//! position-continuous, which a dropped UV curve turns a corner on (not upstream).
//!
//! Upstream: none. `SmSurface::DropCurve` (`source/SMLib/src/SmSurfaceDropLib.cpp`) does
//! not look at the surface's knots.
//!
//! | Rust          | Upstream |
//! |---------------|----------|
//! | [`KnotLines`] | none     |
//!
//! **Why.** Across a knot of multiplicity at least the degree a B-spline surface is only
//! `C0`: `S_u` (or `S_v`) may jump there, as it does at the sections of a loft and where a
//! surface was extended past its end. The UV curve of a smooth 3D curve solves
//! `S_u u' + S_v v' = C'` on the tangent plane, so where `S_u` jumps `u'` jumps with it:
//! the UV curve has a corner on the line, although its image on the surface is smooth.
//! `DropCurve` builds the UV curve from cubic pieces that share their end tangents. A
//! piece with the line inside it, or with an end a rounding error past it, takes one end
//! tangent from each side of the line and has to turn the corner inside itself: a notch a
//! fraction of the tolerance deep, with a radius of curvature far below the curve's.
//!
//! **The lines.** For a B-spline surface, every interior knot of multiplicity at least
//! the degree in its direction that lies inside the drop domain by more than the
//! parameter zero. A procedural blend has the lines of its net, the B-spline surface it is
//! evaluated as wherever the net's certified bound meets the caller's tolerance
//! ([`crate::surface::procedural_blend::NetScope`]). A round's net can be `C0` there
//! (#25729: a foot round on a lofted part, whose net's `S_u` turns 0.2 degrees across a
//! knot of full multiplicity). Where the blend answers from its definition a line whose
//! two sides agree is no line to [`KnotLines::settle`], which leaves a point where it is. No
//! other kind is given lines by [`KnotLines::of`]: an analytic surface is evaluated from
//! its definition, which has no such line.
//!
//! **In the marcher.** Where the surface/surface trace stalls beside a line across which
//! a first derivative jumps, the curve turns a corner on it ([`KnotLines::of_trace`],
//! `intersect::surface_intersector`, `corner_at_stall`; #18488). There a surface of
//! extrusion has the lines of its B-spline base, whose knots in the profile's direction
//! are the profile's, and a surface of revolution the base's lines in the profile's
//! direction only: the base's knots in the sweep direction are those of its circle's
//! arcs, not the surface's. The marcher takes only the lines where a derivative jumps
//! ([`KnotLines::jumps_at`]); "Smooth lines only" below is the drop's rule.
//!
//! **On a line.** A parameter within the kernel's parameter zero ([`EFF_ZERO_PARAM`]) of
//! a knot, relative to the surface's knot range in that direction, is the knot
//! ([`KnotLines::settle`]): only at the knot itself do the surface's evaluators answer
//! from the side asked for, and a piece shorter than that has no second derivative left
//! in double precision. The point moves by at most that zero times `|S_u|` (or `|S_v|`),
//! which the drop's measured deviation includes.
//!
//! **Smooth lines only.** A point is put on a line only where the surface is smooth
//! across it there: its unit normals on the two sides agree within one degree, the angle
//! within which `SmSurface::CalculateContinuities` reads a knot line as `G1`. Across
//! such a line only the parameterisation changes, and the corner above is the whole of
//! it. Across a crease the drop itself is not continuous (the points of a wedge all drop
//! onto the crease), the UV curve runs along the line for a stretch, and nothing here is
//! derived for it: a drop point on a crease is left where it is, as upstream's.
//!
//! **Where a derivative jumps.** A point is also left where it is where the first
//! derivatives of the two sides agree (to [`JUMP`]): the surface is `C1` there (a
//! rational circle's double knots), the UV curve turns no corner, and the pieces share
//! their tangent as upstream's.
//!
//! Deviations: not upstream. No recursion.
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::knot_lines::*;

use crate::error::{ignored, Result};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO_PARAM, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;

/// One knot line: the direction whose parameter is constant along it, and that knot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KnotLine {
    /// [`SurfParamType::U`] for a line `u = knot`, [`SurfParamType::V`] for `v = knot`.
    pub direction: SurfParamType,
    /// The knot.
    pub knot: f64,
}

impl KnotLine {
    /// How far `uv` is past the line in its direction: negative before the knot, zero on
    /// it.
    #[must_use]
    pub fn offset(&self, uv: Point2) -> f64 {
        if self.direction == SurfParamType::U {
            uv.x - self.knot
        } else {
            uv.y - self.knot
        }
    }

    /// Fraction of a straight step before reaching a line between `from` and `to`.
    pub fn fraction(&self, from: Point2, to: Point2) -> f64 {
        let a = self.offset(from);
        a / (a - self.offset(to))
    }

    /// `uv` with its parameter in this line's direction put on the knot.
    #[must_use]
    pub fn put_on(&self, uv: Point2) -> Point2 {
        if self.direction == SurfParamType::U {
            Point2::new(self.knot, uv.y)
        } else {
            Point2::new(uv.x, self.knot)
        }
    }
}

/// The `C0` knot lines of a drop surface inside its drop domain (module docs), with the
/// parameter zero of each direction.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct KnotLines {
    /// The `u = knot` lines, ascending.
    pub u: Vec<f64>,
    /// The `v = knot` lines, ascending.
    pub v: Vec<f64>,
    /// The parameter zero in u and in v.
    pub zero: [f64; 2],
}

impl KnotLines {
    /// No lines: the drop of a surface without `C0` knot lines.
    #[must_use]
    pub const fn none() -> Self {
        Self {
            u: Vec::new(),
            v: Vec::new(),
            zero: [0.0; 2],
        }
    }

    /// The lines of `surface` inside `uv_domain` (module docs).
    ///
    /// # Errors
    ///
    /// Those of the surface's knots (a B-spline surface without its NURB).
    pub fn of(surface: &Surface, uv_domain: &Extent2d) -> Result<Self> {
        Self::of_with_kernel(None, surface, uv_domain)
    }

    pub fn for_crossing(
        k: &Kernel,
        surface: &Surface,
        uv_domain: &Extent2d,
    ) -> Result<Self> {
        Self::of_with_kernel(Some(k), surface, uv_domain)
    }

    fn of_with_kernel(k: Option<&Kernel>, surface: &Surface, uv_domain: &Extent2d) -> Result<Self> {
        match surface.kind() {
            SurfaceKind::BSpline(b) => Self::of_net(k, b, uv_domain),
            SurfaceKind::ProceduralBlend(p) => Self::of_net(k, p.net(), uv_domain),
            _ => Ok(Self::none()),
        }
    }

    /// The lines of the B-spline surface `b` inside `uv_domain`.
    pub fn of_net(k: Option<&Kernel>, b: &BSplineSurface, uv_domain: &Extent2d) -> Result<Self> {
        const OP: &str = "intersect::surface_drop_lib::knot_lines::KnotLines::of_net";
        let poll = || k.map_or(Ok(()), |kernel| kernel.check_cancelled(OP));
        let mut lines = Self::none();
        for (direction, inside) in [
            (SurfParamType::U, uv_domain.u_interval()),
            (SurfParamType::V, uv_domain.v_interval()),
        ] {
            poll()?;
            let (knots, multiplicities) = b.knots(direction, None)?;
            let degree = b.degree(direction);
            let (Some(&first), Some(&last)) = (knots.first(), knots.last()) else {
                continue;
            };
            let zero = EFF_ZERO_PARAM * (last - first);
            let mut found = Vec::new();
            for (i, (&knot, &multiplicity)) in knots.iter().zip(&multiplicities).enumerate() {
                if i % 256 == 0 {
                    poll()?;
                }
                if multiplicity >= degree
                    && knot > first
                    && knot < last
                    && knot > inside.min() + zero
                    && knot < inside.max() - zero
                {
                    found.push(knot);
                }
            }
            if direction == SurfParamType::U {
                lines.u = found;
                lines.zero[0] = zero;
            } else {
                lines.v = found;
                lines.zero[1] = zero;
            }
        }
        Ok(lines)
    }

    /// Whether `uv` is within the parameter zero of `line`.
    #[must_use]
    pub fn is_within_zero(&self, line: KnotLine, uv: Point2) -> bool {
        let zero = if line.direction == SurfParamType::U {
            self.zero[0]
        } else {
            self.zero[1]
        };
        line.offset(uv).abs() <= zero
    }

    /// `uv` with each parameter within the parameter zero of a line put on that line.
    #[must_use]
    pub fn on_lines(&self, uv: Point2) -> Point2 {
        let put = |x: f64, knots: &[f64], zero: f64| {
            knots
                .iter()
                .copied()
                .find(|&knot| (x - knot).abs() <= zero)
                .unwrap_or(x)
        };
        Point2::new(
            put(uv.x, &self.u, self.zero[0]),
            put(uv.y, &self.v, self.zero[1]),
        )
    }

    /// Whether `uv` is exactly on a `u = knot` line and on a `v = knot` line.
    pub fn lines_through(&self, uv: Point2) -> [bool; 2] {
        [self.u.contains(&uv.x), self.v.contains(&uv.y)]
    }

    /// Whether this surface has no interior `C0` knot lines in the domain.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.u.is_empty() && self.v.is_empty()
    }

    /// Parameter zero for `direction` (`EFF_ZERO_PARAM` times the surface's knot range).
    #[must_use]
    pub fn zero(&self, direction: SurfParamType) -> f64 {
        if direction == SurfParamType::U {
            self.zero[0]
        } else {
            self.zero[1]
        }
    }

    /// Any `u = knot` and `v = knot` lines within parameter zero of `uv`.
    #[must_use]
    pub fn within_zero(&self, uv: Point2) -> [Option<KnotLine>; 2] {
        let find = |direction: SurfParamType, x: f64, knots: &[f64], zero: f64| {
            knots
                .iter()
                .copied()
                .find(|&knot| (x - knot).abs() <= zero)
                .map(|knot| KnotLine { direction, knot })
        };
        [
            find(SurfParamType::U, uv.x, &self.u, self.zero[0]),
            find(SurfParamType::V, uv.y, &self.v, self.zero[1]),
        ]
    }

    /// The line with `a` and `b` strictly on its two sides that the straight step from
    /// `a` to `b` reaches first; `None` when no line separates them (a point on a line is
    /// on neither side of it).
    #[must_use]
    pub fn crossed(&self, a: Point2, b: Point2) -> Option<KnotLine> {
        self.crossed_lines(a, b, false)
            .min_by(|x, y| x.fraction(a, b).total_cmp(&y.fraction(a, b)))
    }

    /// Lines inside a UV step, optionally including a line at the arriving point. Search
    /// the sorted knot lists so the work of a short step scales with the lines it reaches.
    pub fn crossed_lines(
        &self,
        a: Point2,
        b: Point2,
        include_arrival: bool,
    ) -> impl Iterator<Item = KnotLine> + '_ {
        [
            (SurfParamType::U, &self.u, a.x, b.x),
            (SurfParamType::V, &self.v, a.y, b.y),
        ]
        .into_iter()
        .flat_map(move |(direction, knots, from, to)| {
            let include_lo = include_arrival && to < from;
            let include_hi = include_arrival && from < to;
            let (min, max) = (from.min(to), from.max(to));
            let lo = knots.partition_point(|&x| x < min || (!include_lo && x == min));
            let hi = knots.partition_point(|&x| x < max || (include_hi && x == max));
            knots
                .get(lo..hi)
                .unwrap_or_default()
                .iter()
                .map(move |&knot| KnotLine { direction, knot })
        })
    }

    /// The line within the parameter zero of `from` ([`KnotLines::is_within_zero`]) that a
    /// trace at `from` with the UV tangent `along` heads for: `from` strictly before it
    /// and `along` pointing at it. The line a trace that stalls at `from` stalls beside
    /// (#18488); the nearest when two are that close.
    #[must_use]
    pub fn ahead_within_zero(&self, from: Point2, along: Vec2) -> Option<KnotLine> {
        self.ahead_within(from, along, self.zero)
    }

    /// The line within `reach` (in u for a `u = knot` line, in v for a `v = knot` line)
    /// of `from` that a curve at `from` with the UV tangent `along` heads for: `from`
    /// strictly before it and `along` pointing at it; the nearest when two are that close.
    /// [`KnotLines::ahead_within_zero`] with the parameter zero as the reach; the drop's
    /// span walk asks it with a share of its UV tolerances (`p3`'s `knot_beside_line`).
    #[must_use]
    pub fn ahead_within(&self, from: Point2, along: Vec2, reach: [f64; 2]) -> Option<KnotLine> {
        let mut nearest: Option<KnotLine> = None;
        for (direction, knots, x, dx, reach) in [
            (SurfParamType::U, &self.u, from.x, along.x, reach[0]),
            (SurfParamType::V, &self.v, from.y, along.y, reach[1]),
        ] {
            for &knot in knots {
                let line = KnotLine { direction, knot };
                let ahead = (x < knot && dx > 0.0) || (x > knot && dx < 0.0);
                if ahead
                    && line.offset(from).abs() <= reach
                    && nearest.is_none_or(|n| line.offset(from).abs() < n.offset(from).abs())
                {
                    nearest = Some(line);
                }
            }
        }
        nearest
    }
}
