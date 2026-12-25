// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile::line_family::clip` has in this crate, besides all that the crates below have under this name.


use super::support::{HatchSeg, HatchVec};
use crate::math::Vec2;
use crate::prism::profile::{Region2, Seg2};

use super::budget::{Budget, Limits};
use super::phase::Param;
use super::{Invalid, MAX_LENGTH_MM};

pub type Result<T> = std::result::Result<T, Invalid>;
pub const UNCERTAIN: Invalid = Invalid("unresolved clipping arithmetic");

/// An enclosure of a real arithmetic result on represented f64 inputs.
/// Open endpoints retain a strict certificate; rounding never decides contact.
/// A sign that an enclosure leaves open is read from the exact value ([`Exact`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bound {
    pub lo: f64,
    pub hi: f64,
    pub lo_open: bool,
    pub hi_open: bool,
}

impl Bound {
    pub fn point(x: f64) -> Result<Self> {
        Self::new(x, x)
    }

    pub fn new(lo: f64, hi: f64) -> Result<Self> {
        if lo.is_finite() && hi.is_finite() && lo <= hi {
            Ok(Self {
                lo,
                hi,
                lo_open: false,
                hi_open: false,
            })
        } else {
            Err(UNCERTAIN)
        }
    }

    pub fn parameter(value: Param) -> Result<Self> {
        let mut bound = Self::new(value.lo(), value.hi())?;
        // Distinct tight neighbours cannot equal the exact dyadic parameter.
        bound.lo_open = value.lo() != value.hi();
        bound.hi_open = bound.lo_open;
        let nearest = value.nearest();
        if nearest.is_finite() && nearest >= bound.lo && nearest <= bound.hi {
            Ok(bound)
        } else {
            Err(UNCERTAIN)
        }
    }

    pub fn add(self, other: Self) -> Result<Self> {
        let low = sum(self.lo, other.lo)?;
        let high = sum(self.hi, other.hi)?;
        let mut result = Self::new(low.lo, high.hi)?;
        result.lo_open = low.lo_open || self.lo_open || other.lo_open;
        result.hi_open = high.hi_open || self.hi_open || other.hi_open;
        Ok(result)
    }

    pub fn neg(self) -> Self {
        Self {
            lo: -self.hi,
            hi: -self.lo,
            lo_open: self.hi_open,
            hi_open: self.lo_open,
        }
    }

    pub fn sub(self, other: Self) -> Result<Self> {
        self.add(other.neg())
    }

    pub fn mul(self, other: Self) -> Result<Self> {
        let mut result = Self {
            lo: f64::INFINITY,
            hi: f64::NEG_INFINITY,
            lo_open: true,
            hi_open: true,
        };
        for (a, a_open) in [(self.lo, self.lo_open), (self.hi, self.hi_open)] {
            for (b, b_open) in [(other.lo, other.lo_open), (other.hi, other.hi_open)] {
                let v = product(a, b)?;
                // A zero factor makes the product attainable regardless of the
                // other endpoint. Otherwise an excluded factor excludes this corner.
                let open = (a_open && b != 0.0) || (b_open && a != 0.0);
                if v.lo < result.lo {
                    result.lo = v.lo;
                    result.lo_open = open || v.lo_open;
                } else if v.lo == result.lo {
                    result.lo_open &= open || v.lo_open;
                }
                if v.hi > result.hi {
                    result.hi = v.hi;
                    result.hi_open = open || v.hi_open;
                } else if v.hi == result.hi {
                    result.hi_open &= open || v.hi_open;
                }
            }
        }
        Self::new(result.lo, result.hi)?;
        Ok(result)
    }

    pub fn div(self, other: Self) -> Result<Self> {
        if other.lo <= 0.0 && other.hi >= 0.0 {
            return Err(UNCERTAIN);
        }
        let mut result = Self {
            lo: f64::INFINITY,
            hi: f64::NEG_INFINITY,
            lo_open: true,
            hi_open: true,
        };
        for (a, a_open) in [(self.lo, self.lo_open), (self.hi, self.hi_open)] {
            for (b, b_open) in [(other.lo, other.lo_open), (other.hi, other.hi_open)] {
                let q = a / b;
                let mut v = if a == 0.0 || b.abs() == 1.0 || a == b || a == -b {
                    Self::point(q)?
                } else {
                    let mut bound = Self::new(
                        -crate::geom::certified::next_up(-q),
                        crate::geom::certified::next_up(q),
                    )?;
                    // A nearest-rounded quotient lies strictly between its neighbours,
                    // including when the quotient itself happens to be exact.
                    bound.lo_open = true;
                    bound.hi_open = true;
                    bound
                };
                // A zero numerator is independent of the denominator's endpoint.
                let open = a_open || (b_open && a != 0.0);
                v.lo_open |= open;
                v.hi_open |= open;
                if v.lo < result.lo {
                    result.lo = v.lo;
                    result.lo_open = v.lo_open;
                } else if v.lo == result.lo {
                    result.lo_open &= v.lo_open;
                }
                if v.hi > result.hi {
                    result.hi = v.hi;
                    result.hi_open = v.hi_open;
                } else if v.hi == result.hi {
                    result.hi_open &= v.hi_open;
                }
            }
        }
        Self::new(result.lo, result.hi)?;
        Ok(result)
    }

    pub fn sign(self) -> Result<i8> {
        if self.lo > 0.0 || (self.lo == 0.0 && self.lo_open) {
            Ok(1)
        } else if self.hi < 0.0 || (self.hi == 0.0 && self.hi_open) {
            Ok(-1)
        } else if self.lo == 0.0 && self.hi == 0.0 {
            Ok(0)
        } else {
            Err(UNCERTAIN)
        }
    }

    pub fn middle(self) -> Result<f64> {
        let value = self.lo + (self.hi - self.lo) * 0.5;
        if value.is_finite() && value >= self.lo && value <= self.hi {
            Ok(value)
        } else {
            Err(UNCERTAIN)
        }
    }
}

// Error-free addition (with gradual underflow). Reject overflow before using
// the residual. Exact operations retain exact zero, rather than an EPS band.
pub fn sum(a: f64, b: f64) -> Result<Bound> {
    let value = a + b;
    if !value.is_finite() {
        return Err(UNCERTAIN);
    }
    let part = value - a;
    let error = (a - (value - part)) + (b - part);
    if !error.is_finite() {
        return Err(UNCERTAIN);
    }
    let mut bound = Bound::new(
        if error < 0.0 {
            -crate::geom::certified::next_up(-value)
        } else {
            value
        },
        if error > 0.0 {
            crate::geom::certified::next_up(value)
        } else {
            value
        },
    )?;
    // A nonzero error-free residual puts the exact sum strictly between these
    // adjacent doubles. Preserve that certificate through subsequent operations.
    bound.lo_open = error != 0.0;
    bound.hi_open = error != 0.0;
    Ok(bound)
}

pub fn product(a: f64, b: f64) -> Result<Bound> {
    let value = a * b;
    if !value.is_finite() {
        return Err(UNCERTAIN);
    }
    if a == 0.0 || b == 0.0 || a.abs() == 1.0 || b.abs() == 1.0 {
        return Bound::point(value);
    }
    // Bound the exact product's quantum from BOTH operands, not the exponent
    // of its rounded result (which can carry across a power-of-two boundary).
    // If this quantum is smaller than the least subnormal, even a normal
    // product can have a nonzero FMA residual that rounds to zero.
    if quantum_exponent(a) + quantum_exponent(b) < -1074 {
        return Bound::new(
            -crate::geom::certified::next_up(-value),
            crate::geom::certified::next_up(value),
        );
    }
    // Here the exact product and the rounded value are both multiples of
    // 2^-1074 or larger. A nonzero residual therefore cannot round to zero.
    let error = a.mul_add(b, -value);
    if !error.is_finite() {
        return Err(UNCERTAIN);
    }
    let mut bound = Bound::new(
        if error < 0.0 {
            -crate::geom::certified::next_up(-value)
        } else {
            value
        },
        if error > 0.0 {
            crate::geom::certified::next_up(value)
        } else {
            value
        },
    )?;
    // The guarded FMA residual is exact, so a nonzero residual excludes both
    // neighbours. The underflow enclosure above deliberately stays closed.
    bound.lo_open = error != 0.0;
    bound.hi_open = error != 0.0;
    Ok(bound)
}

fn quantum_exponent(value: f64) -> i32 {
    let exponent = ((value.to_bits() >> 52) & 0x7ff) as i32;
    if exponent == 0 {
        -1074
    } else {
        exponent - 1075
    }
}

/// The exact side of the directed line `a -> b` that `p` lies on: 1 left, -1 right, 0 on it.
pub fn orient(a: Vec2, b: Vec2, p: Vec2) -> Result<i8> {
    crate::geom::expansion::orient2d_sign([a.x, a.y], [b.x, b.y], [p.x, p.y])
        .map(|side| side as i8)
        .ok_or(UNCERTAIN)
}

pub fn in_box(p: Vec2, a: Vec2, b: Vec2) -> bool {
    p.x >= a.x.min(b.x) && p.x <= a.x.max(b.x) && p.y >= a.y.min(b.y) && p.y <= a.y.max(b.y)
}

pub fn intersect(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> Result<bool> {
    if a.x.max(b.x) < c.x.min(d.x)
        || c.x.max(d.x) < a.x.min(b.x)
        || a.y.max(b.y) < c.y.min(d.y)
        || c.y.max(d.y) < a.y.min(b.y)
    {
        return Ok(false);
    }
    let ab_c = orient(a, b, c)?;
    let ab_d = orient(a, b, d)?;
    let cd_a = orient(c, d, a)?;
    let cd_b = orient(c, d, b)?;
    Ok((ab_c == 0 && in_box(c, a, b))
        || (ab_d == 0 && in_box(d, a, b))
        || (cd_a == 0 && in_box(a, c, d))
        || (cd_b == 0 && in_box(b, c, d))
        || (ab_c * ab_d < 0 && cd_a * cd_b < 0))
}

pub fn push<T>(items: &mut Vec<T>, item: T) -> Result<()> {
    items
        .try_reserve(1)
        .map_err(|_| Invalid("clipping allocation failed"))?;
    items.push(item);
    Ok(())
}

pub fn edge(points: &[Vec2], i: usize) -> Result<(Vec2, Vec2)> {
    let a = points
        .get(i)
        .copied()
        .ok_or(Invalid("invalid prepared edge"))?;
    let next = if i + 1 == points.len() { 0 } else { i + 1 };
    let b = points
        .get(next)
        .copied()
        .ok_or(Invalid("invalid prepared edge"))?;
    Ok((a, b))
}

pub fn inside(points: &[Vec2], p: Vec2, budget: &mut Budget) -> Result<bool> {
    let mut parity = false;
    for i in 0..points.len() {
        budget.work(1)?;
        let (a, b) = edge(points, i)?;
        let crosses = (a.y > p.y) != (b.y > p.y);
        if crosses || in_box(p, a, b) {
            let side = orient(a, b, p)?;
            if side == 0 && in_box(p, a, b) {
                return Err(Invalid("region boundaries touch"));
            }
            if crosses && (side > 0) == (b.y > a.y) {
                parity = !parity;
            }
        }
    }
    Ok(parity)
}

/// `p`, where it is in the output range.
pub fn output(p: Vec2) -> Result<Vec2> {
    if p.x.abs() > MAX_LENGTH_MM || p.y.abs() > MAX_LENGTH_MM {
        return Err(Invalid("non-finite or excessive hatch output point"));
    }
    Ok(p)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Span {
    pub start: f64,
    pub end: f64,
}

#[derive(Clone, Copy)]
pub struct Projected {
    pub point: Vec2,
    pub t: Bound,
    pub sign: i8,
    pub key: usize,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Key {
    Vertex(usize),
    Edge(usize),
    Circle(usize, u8),
}

#[derive(Clone, Copy)]
pub struct Event {
    pub at: Bound,
    pub key: Key,
    pub toggle: bool,
    pub boundary: i32,
    pub site: Site,
}

/// Where a contact lies, in the region's own represented coordinates.
/// The line itself is not needed: each site is certified to touch or cross it.
#[derive(Clone, Copy)]
pub enum Site {
    /// A boundary vertex on the line.
    Point(Vec2),
    /// An edge crossing the line strictly, `below` on the negative normal side
    /// and `above` on the positive one.
    Crossing { below: Vec2, above: Vec2 },
    /// A contact with one of a region's concentric circles, by its place among
    /// them along the line: a wider circle is met before and after a narrower one.
    Circle(i8),
}

pub const UNORDERED: Invalid = Invalid("unresolved boundary contact ordering");

/// Whether `p` precedes `q` along `tangent`, for two points of one line in that
/// direction: their coordinates change with the tangent's, so no product is needed.
pub fn before_on_line(p: Vec2, q: Vec2, tangent: Vec2) -> bool {
    if tangent.x == 0.0 {
        (p.y < q.y) == (tangent.y > 0.0)
    } else {
        (p.x < q.x) == (tangent.x > 0.0)
    }
}

/// The side of the directed line `below -> above` that `site`'s contact lies on: the side of
/// its point, or the one its edge keeps to. `None` when the edge reaches both sides.
pub fn side_of(site: Site, below: Vec2, above: Vec2) -> Result<Option<i8>> {
    let (p, q) = match site {
        Site::Point(p) => (p, p),
        Site::Crossing { below: p, above: q } => (p, q),
        Site::Circle(_) => return Err(UNORDERED),
    };
    let (sp, sq) = (orient(below, above, p)?, orient(below, above, q)?);
    Ok((sp * sq >= 0 && sp + sq != 0).then(|| (sp + sq).signum()))
}
