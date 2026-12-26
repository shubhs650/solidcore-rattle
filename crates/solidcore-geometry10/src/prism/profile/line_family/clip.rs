// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Analytic polygon and canonical-circle clipping. Uncertain predicates refuse
//! the whole operation.
//!
//! Where a line meets the outline is decided from the represented inputs alone: enclosures
//! decide what they can, and exact arithmetic ([`exact`]) or the exact orientation of input
//! points decides the rest. So a line through a corner, within rounding of one, or along an
//! edge has one answer. Only products below 2^-968 can leave it uncertain.
//!
//! Preparation proves simple, exactly closed loops and disjoint interior holes.
//! Consequently even-odd crossings equal outer minus the union of holes. Boundary
//! intervals are removed separately; isolated contacts split, never join, spans.
pub(crate) use ::solidcore_geometry5::prism::profile::line_family::clip::*;
pub(crate) use ::solidcore_geometry7::prism::profile::line_family::clip::*;
pub(crate) use ::solidcore_geometry9::prism::profile::line_family::clip::*;

use super::support::{HatchSeg, HatchVec};
use crate::math::Vec2;
use crate::prism::profile::{Region2, Seg2};

use super::budget::{Budget, Limits};
use super::phase::Param;
use super::{Invalid, MAX_LENGTH_MM};

pub mod circle;
pub mod exact;

use exact::{Exact, Line};

fn difference(a: f64, b: f64) -> Result<Bound> {
    sum(a, -b)
}

fn simple(points: &[Vec2], budget: &mut Budget) -> Result<()> {
    for i in 0..points.len() {
        let (a, b) = edge(points, i)?;
        for j in i + 1..points.len() {
            budget.work(1)?;
            let (c, d) = edge(points, j)?;
            if j == i + 1 || (i == 0 && j + 1 == points.len()) {
                let (p, q, r) = if j == i + 1 { (a, b, d) } else { (c, d, b) };
                if orient(p, q, r)? == 0 && !in_box(q, p, r) {
                    return Err(Invalid("overlapping adjacent boundary edges"));
                }
            } else if intersect(a, b, c, d)? {
                return Err(Invalid("boundary is not a simple loop"));
            }
        }
    }
    Ok(())
}

fn separate(a: &[Vec2], b: &[Vec2], budget: &mut Budget) -> Result<()> {
    for i in 0..a.len() {
        let (p, q) = edge(a, i)?;
        for j in 0..b.len() {
            budget.work(1)?;
            let (r, s) = edge(b, j)?;
            if intersect(p, q, r, s)? {
                return Err(Invalid("region boundaries touch or intersect"));
            }
        }
    }
    Ok(())
}

/// Owned and immutable after complete, bounded topology validation.
#[derive(Debug)]
pub struct PreparedRegion {
    shape: PreparedShape,
}

#[derive(Debug)]
pub enum PreparedShape {
    Polygon(Vec<Vec<Vec2>>),
    Circular(circle::CircularRegion),
}

impl PreparedRegion {
    pub fn new(region: &Region2, budget: &mut Budget) -> Result<Self> {
        if matches!(region.outer.segs.first(), Some(Seg2::Arc { .. })) {
            return Ok(Self {
                shape: PreparedShape::Circular(circle::CircularRegion::new(region, budget)?),
            });
        }
        if region.holes.len() > Limits::default().input_pieces / 3 {
            return Err(Invalid("too many region holes"));
        }
        let mut loops = Vec::new();
        for boundary in region.loops() {
            let n = boundary.segs.len();
            budget.input_pieces(n)?;
            budget.work(n)?;
            if n < 3 {
                return Err(Invalid("a polygon loop needs at least three edges"));
            }
            let mut points = Vec::new();
            for (i, seg) in boundary.segs.iter().enumerate() {
                seg.check(MAX_LENGTH_MM).map_err(Invalid)?;
                let Seg2::Line { a, b } = *seg else {
                    return Err(Invalid("not supported yet: non-Line hatch boundary"));
                };
                let next = boundary
                    .segs
                    .get(if i + 1 == n { 0 } else { i + 1 })
                    .ok_or(Invalid("invalid boundary edge"))?;
                let Seg2::Line { a: next_start, .. } = *next else {
                    return Err(Invalid("not supported yet: non-Line hatch boundary"));
                };
                if b != next_start {
                    return Err(Invalid("hatch boundary must be exactly closed"));
                }
                push(&mut points, a)?;
            }
            simple(&points, budget)?;
            push(&mut loops, points)?;
        }
        let (outer, holes) = loops
            .split_first()
            .ok_or(Invalid("missing outer boundary"))?;
        for (i, hole) in holes.iter().enumerate() {
            separate(outer, hole, budget)?;
            let p = hole.first().copied().ok_or(Invalid("empty hole"))?;
            if !inside(outer, p, budget)? {
                return Err(Invalid("hole is not strictly inside outer boundary"));
            }
            for other in holes.iter().skip(i + 1) {
                separate(hole, other, budget)?;
                let q = other.first().copied().ok_or(Invalid("empty hole"))?;
                if inside(hole, q, budget)? || inside(other, p, budget)? {
                    return Err(Invalid("holes must not overlap or nest"));
                }
            }
        }
        Ok(Self {
            shape: PreparedShape::Polygon(loops),
        })
    }

    /// Encloses the complete boundary's normal range, including extremal candidates.
    pub fn normal_bounds(&self, frame: &Frame, budget: &mut Budget) -> Result<(f64, f64)> {
        let loops = match &self.shape {
            PreparedShape::Polygon(loops) => loops,
            PreparedShape::Circular(region) => return region.normal_bounds(frame, budget),
        };
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for points in loops {
            for &p in points {
                budget.work(1)?;
                let (_, h) = frame.project(p)?;
                lo = lo.min(h.lo);
                hi = hi.max(h.hi);
            }
        }
        let bounds = Bound::new(lo, hi)?;
        Ok((bounds.lo, bounds.hi))
    }

    /// Exact scalar offsets retained for the existing clipping fixtures.
    #[cfg(feature = "test-support")]
    pub fn clip(&self, frame: &Frame, offset: f64, budget: &mut Budget) -> Result<ClippedLine> {
        self.clip_line(&Line::new(frame, Exact::sum(&[offset])?)?, budget)
    }

    /// Classify the exact represented-input normal offset, through its enclosure first.
    /// `nearest()` is used only later, when constructing rounded output points.
    pub fn clip_parameter(
        &self,
        frame: &Frame,
        offset: Param,
        budget: &mut Budget,
    ) -> Result<ClippedLine> {
        budget.work(1)?;
        self.clip_line(&Line::new(frame, Exact::parameter(offset)?)?, budget)
    }

    fn clip_line(&self, line: &Line<'_>, budget: &mut Budget) -> Result<ClippedLine> {
        let loops = match &self.shape {
            PreparedShape::Polygon(loops) => loops,
            PreparedShape::Circular(region) => return region.clip(line, budget),
        };
        let mut events = Vec::new();
        let mut base = 0usize;
        for points in loops {
            let mut projected = Vec::new();
            for (i, &p) in points.iter().enumerate() {
                budget.work(1)?;
                let (t, height) = line.frame.project(p)?;
                // An enclosure that reaches both sides of the line leaves the side to the
                // exact height.
                let sign = if let Ok(sign) = height.sub(line.offset)?.sign() {
                    sign
                } else {
                    budget.work(1)?;
                    line.scaled_height(p)?.bound()?.sign()?
                };
                let key = base.checked_add(i).ok_or(UNCERTAIN)?;
                let vertex = Projected {
                    point: p,
                    t,
                    sign,
                    key,
                };
                if sign == 0 {
                    event(
                        &mut events,
                        Event {
                            at: t,
                            key: Key::Vertex(key),
                            toggle: false,
                            boundary: 0,
                            site: Site::Point(p),
                        },
                        budget,
                    )?;
                }
                push(&mut projected, vertex)?;
            }
            for (i, a) in projected.iter().copied().enumerate() {
                budget.work(1)?;
                let b = projected
                    .get(if i + 1 == projected.len() { 0 } else { i + 1 })
                    .copied()
                    .ok_or(UNCERTAIN)?;
                if a.sign == 0 && b.sign == 0 {
                    let (first, last) = if before_on_line(a.point, b.point, line.frame.tangent) {
                        (a, b)
                    } else {
                        (b, a)
                    };
                    event(
                        &mut events,
                        Event {
                            at: first.t,
                            key: Key::Vertex(first.key),
                            toggle: false,
                            boundary: 1,
                            site: Site::Point(first.point),
                        },
                        budget,
                    )?;
                    event(
                        &mut events,
                        Event {
                            at: last.t,
                            key: Key::Vertex(last.key),
                            toggle: false,
                            boundary: -1,
                            site: Site::Point(last.point),
                        },
                        budget,
                    )?;
                } else if (a.sign > 0) != (b.sign > 0) {
                    let (at, key, site) = if a.sign == 0 {
                        (a.t, Key::Vertex(a.key), Site::Point(a.point))
                    } else if b.sign == 0 {
                        (b.t, Key::Vertex(b.key), Site::Point(b.point))
                    } else {
                        // Both heights are enclosed within a few units in the last place of
                        // their own size, and they have opposite signs. So the fraction of the
                        // edge below the line is as narrow, however flat the edge lies to it.
                        let (below, above) = if a.sign < 0 { (a, b) } else { (b, a) };
                        let down = line.scaled_height(below.point)?.bound()?.neg();
                        let up = line.scaled_height(above.point)?.bound()?;
                        let fraction = down.div(down.add(up)?)?;
                        (
                            below.t.add(above.t.sub(below.t)?.mul(fraction)?)?,
                            Key::Edge(a.key),
                            Site::Crossing {
                                below: below.point,
                                above: above.point,
                            },
                        )
                    };
                    event(
                        &mut events,
                        Event {
                            at,
                            key,
                            toggle: true,
                            boundary: 0,
                            site,
                        },
                        budget,
                    )?;
                }
            }
            base = base.checked_add(points.len()).ok_or(UNCERTAIN)?;
        }
        sweep(events, line.frame.tangent, budget)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Frame {
    origin: Vec2,
    tangent: Vec2,
    norm_squared: Bound,
}

impl Frame {
    pub fn new(origin: Vec2, tangent: Vec2) -> Result<Self> {
        if !origin.is_finite()
            || origin.x.abs() > MAX_LENGTH_MM
            || origin.y.abs() > MAX_LENGTH_MM
            || !tangent.is_finite()
        {
            return Err(Invalid("invalid hatch frame"));
        }
        let scale = tangent.x.abs().max(tangent.y.abs());
        if scale == 0.0 {
            return Err(Invalid("invalid hatch tangent"));
        }
        // Scaling before hypot also handles subnormal and very large directions.
        // Refuse if normalization would erase a nonzero direction component.
        let scaled = Vec2::new(tangent.x / scale, tangent.y / scale);
        let length = scaled.len();
        let normalized = Vec2::new(scaled.x / length, scaled.y / length);
        if !normalized.is_finite()
            || (tangent.x != 0.0 && normalized.x == 0.0)
            || (tangent.y != 0.0 && normalized.y == 0.0)
        {
            return Err(UNCERTAIN);
        }
        let tangent = normalized;
        let norm_squared = product(tangent.x, tangent.x)?.add(product(tangent.y, tangent.y)?)?;
        if norm_squared.sign()? != 1 {
            return Err(UNCERTAIN);
        }
        Ok(Self {
            origin,
            tangent,
            norm_squared,
        })
    }

    pub fn tangent(&self) -> Vec2 {
        self.tangent
    }

    pub fn normal(&self) -> Vec2 {
        self.tangent().perp()
    }

    /// Rounded endpoint on the represented frame; never an accuracy certificate.
    pub fn point(&self, offset: f64, t: f64) -> Result<Vec2> {
        output(self.rounded(offset, t)?)
    }

    /// The rounded point at `t` on the member at `offset`, not checked against the output range:
    /// for comparing a stroke's ends, which are output only where they are drawn ([`output`]).
    pub fn rounded(&self, offset: f64, t: f64) -> Result<Vec2> {
        if !offset.is_finite() || !t.is_finite() {
            return Err(UNCERTAIN);
        }
        let p = self.origin + self.normal() * offset + self.tangent * t;
        if !p.is_finite() {
            return Err(Invalid("non-finite or excessive hatch output point"));
        }
        Ok(p)
    }

    fn project(&self, p: Vec2) -> Result<(Bound, Bound)> {
        let x = difference(p.x, self.origin.x)?;
        let y = difference(p.y, self.origin.y)?;
        let u = self.tangent;
        let t = x
            .mul(Bound::point(u.x)?)?
            .add(y.mul(Bound::point(u.y)?)?)?
            .div(self.norm_squared)?;
        let h = x
            .mul(Bound::point(-u.y)?)?
            .add(y.mul(Bound::point(u.x)?)?)?
            .div(self.norm_squared)?;
        Ok((t, h))
    }
}

/// Whether `a`'s contact strictly precedes `b`'s along the frame tangent, decided
/// from the input coordinates alone. In the frame's right-handed (t, h)
/// coordinates a contact on the line left of an upward crossing edge comes
/// before that crossing. Two edges that do not cross have one that keeps to a
/// side of the other's line, and prepared regions have no other edges.
fn exactly_before(a: Event, b: Event, tangent: Vec2) -> Result<bool> {
    match (a.site, b.site) {
        (Site::Point(p), Site::Point(q)) => return Ok(before_on_line(p, q, tangent)),
        (Site::Circle(a), Site::Circle(b)) => return Ok(a < b),
        _ => {}
    }
    if let Site::Crossing { below, above } = b.site {
        if let Some(side) = side_of(a.site, below, above)? {
            return Ok(side > 0);
        }
    }
    if let Site::Crossing { below, above } = a.site {
        if let Some(side) = side_of(b.site, below, above)? {
            return Ok(side < 0);
        }
    }
    Err(UNORDERED)
}

/// One key's repeated events coincide; disjoint enclosures order themselves;
/// overlapping ones are ordered by the exact predicate.
fn precedes(a: Event, b: Event, tangent: Vec2) -> Result<bool> {
    if a.key == b.key {
        Ok(false)
    } else if a.at.hi < b.at.lo {
        Ok(true)
    } else if b.at.hi < a.at.lo {
        Ok(false)
    } else {
        exactly_before(a, b, tangent)
    }
}

fn event(events: &mut Vec<Event>, e: Event, budget: &mut Budget) -> Result<()> {
    budget.events(1)?;
    budget.work(1)?;
    push(events, e)
}

// Fallible insertion sort charges every comparison/move and can stop immediately
// at the work limit. Ordinary polygon scanlines have few events; large cases may
// honestly exhaust this budget rather than run an unaccounted sorting phase.
fn sort(events: &mut [Event], tangent: Vec2, budget: &mut Budget) -> Result<()> {
    for i in 1..events.len() {
        let current = events.get(i).copied().ok_or(UNCERTAIN)?;
        let mut j = i;
        while j > 0 {
            budget.work(1)?;
            let previous = events.get(j - 1).copied().ok_or(UNCERTAIN)?;
            if !precedes(current, previous, tangent)? {
                break;
            }
            *events.get_mut(j).ok_or(UNCERTAIN)? = previous;
            j -= 1;
        }
        *events.get_mut(j).ok_or(UNCERTAIN)? = current;
    }
    Ok(())
}

fn sweep(mut events: Vec<Event>, tangent: Vec2, budget: &mut Budget) -> Result<ClippedLine> {
    sort(&mut events, tangent, budget)?;
    let mut spans = Vec::new();
    let mut ends = Vec::new();
    let mut events = events.into_iter().peekable();
    let mut previous: Option<Bound> = None;
    let mut parity = false;
    let mut boundary = 0i32;
    while let Some(first) = events.next() {
        budget.work(1)?;
        if let Some(start) = previous {
            // `sort` ordered every adjacent pair exactly, so there is ink between two
            // contacts here. Their enclosures are as narrow as rounding makes them. Where
            // those still meet, the ink is shorter than that rounding and has no two ends
            // to draw it between.
            if parity && boundary == 0 && start.hi < first.at.lo {
                push(
                    &mut spans,
                    Span {
                        start: start.middle()?,
                        end: first.at.middle()?,
                    },
                )?;
                push(&mut ends, (start, first.at))?;
            }
        }
        parity ^= first.toggle;
        boundary = boundary.checked_add(first.boundary).ok_or(UNCERTAIN)?;
        while events.peek().is_some_and(|next| next.key == first.key) {
            budget.work(1)?;
            let next = events.next().ok_or(UNCERTAIN)?;
            if next.at != first.at {
                return Err(UNCERTAIN);
            }
            parity ^= next.toggle;
            boundary = boundary.checked_add(next.boundary).ok_or(UNCERTAIN)?;
        }
        if boundary < 0 {
            return Err(Invalid("inconsistent boundary intervals"));
        }
        previous = Some(first.at);
    }
    if parity || boundary != 0 {
        return Err(Invalid("inconsistent boundary crossings"));
    }
    Ok(ClippedLine { spans, ends })
}
