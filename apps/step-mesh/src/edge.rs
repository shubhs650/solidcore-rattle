// SPDX-License-Identifier: Apache-2.0
//! The middle points of an edge's segments, on the edge's curve.

use solidcore::eval::CurveEval;
use solidcore_record::brep::{Brep, Curve};

use crate::vector::{Point, distance, dot, is_finite, middle, sub};
use crate::{Result, failed};

/// How far a mesh node may lie off its edge's curve, as a part of the segments beside it, before it isn't taken as
/// a node of that curve. The nodes at the ends are the vertices, which have a tolerance of their own.
const OFF_CURVE: f64 = 1e-3;

/// The point of an edge in the middle of each segment between its mesh nodes: the point of the curve that is as
/// far from one end as from the other, so that a quadratic element maps evenly.
pub fn middles(record: &Brep, index: usize, nodes: &[Point]) -> Result<Vec<Point>> {
    let wrong = |why: &str| failed(format!("edge {index}: {why}"));
    let edge = record.edges.get(index).ok_or_else(|| wrong("the record has no such edge"))?;
    if matches!(edge.curve, Curve::Line { .. }) {
        return Ok(nodes.windows(2).map(|pair| middle(pair[0], pair[1])).collect());
    }
    let curve = solidcore_convert::curve(edge.parameters()).map_err(failed)?;
    let curve = CurveEval::new(&curve).map_err(|error| wrong(&format!("{error:?}")))?;
    let at = |t: f64| -> Result<Point> {
        let point = curve.point(t).map(|p| [p.x, p.y, p.z]).filter(|p| is_finite(*p));
        point.ok_or_else(|| wrong(&format!("the curve has no point at {t}")))
    };
    let params = parameters(&at, edge.interval, edge.vertices[0] == edge.vertices[1], nodes)?
        .ok_or_else(|| wrong("a node isn't on the curve"))?;
    let mut middles = Vec::with_capacity(nodes.len().saturating_sub(1));
    for (ends, ts) in nodes.windows(2).zip(params.windows(2)) {
        middles.push(at(halfway(&at, [ends[0], ends[1]], [ts[0], ts[1]])?)?);
    }
    Ok(middles)
}

/// The curve's parameter at each node, or `None` when some node can't be found on the curve.
///
/// The mesher halves an edge's interval, so nearly every node is the curve's point at a parameter that halving
/// gives again, to the last bit. The others are looked for between their neighbours.
fn parameters(
    at: &impl Fn(f64) -> Result<Point>,
    [start, end]: [f64; 2],
    is_closed: bool,
    nodes: &[Point],
) -> Result<Option<Vec<f64>>> {
    let mut found = vec![None; nodes.len()];
    let Some(last) = nodes.len().checked_sub(1).filter(|last| *last > 0) else { return Ok(None) };
    found[0] = Some(start);
    found[last] = Some(end);
    // A closed edge starts from four segments, since its ends meet.
    let parts = if is_closed { 4 } else { 1 };
    let mut from = (start, 0);
    for part in 1..=parts {
        let t = if part == parts { end } else { start + (end - start) * f64::from(part) / f64::from(parts) };
        let to = if part == parts { Some(last) } else { position(nodes, from.1, last, at(t)?) };
        if let Some(to) = to {
            found[to] = Some(t);
            halve(at, nodes, &mut found, from, (t, to))?;
            from = (t, to);
        }
    }
    for index in 1..last {
        if found[index].is_none() {
            let next = (index + 1..=last).find_map(|it| found[it].map(|t| (it, t)));
            let (Some(before), Some((next, after))) = (found[index - 1], next) else { return Ok(None) };
            let reach = distance(nodes[index - 1], nodes[index]).max(distance(nodes[index], nodes[index + 1]));
            let guess = before + (after - before) / (next + 1 - index) as f64;
            let (t, off) = nearest(at, nodes[index], [before, after], guess)?;
            if !(off <= OFF_CURVE * reach && before < t && t < after) {
                return Ok(None);
            }
            found[index] = Some(t);
        }
    }
    Ok(found.into_iter().collect())
}

/// The node strictly between two others that is exactly at a point.
fn position(nodes: &[Point], after: usize, before: usize, point: Point) -> Option<usize> {
    (after + 1..before).find(|index| nodes[*index] == point)
}

/// Finds the parameters of the nodes between two found ones by halving the interval between them.
fn halve(
    at: &impl Fn(f64) -> Result<Point>,
    nodes: &[Point],
    found: &mut [Option<f64>],
    from: (f64, usize),
    to: (f64, usize),
) -> Result<()> {
    if to.1 <= from.1 + 1 {
        return Ok(());
    }
    let t = 0.5 * (from.0 + to.0);
    if let Some(index) = position(nodes, from.1, to.1, at(t)?) {
        found[index] = Some(t);
        halve(at, nodes, found, from, (t, index))?;
        halve(at, nodes, found, (t, index), to)?;
    }
    Ok(())
}

/// The parameter in an interval where the curve comes nearest to a point, and that distance: from the best of a
/// few places, narrowed by golden section.
fn nearest(at: &impl Fn(f64) -> Result<Point>, point: Point, [low, high]: [f64; 2], guess: f64) -> Result<(f64, f64)> {
    const PLACES: i32 = 32;
    const GOLDEN: f64 = 0.618_033_988_749_894_8;
    let step = (high - low) / f64::from(PLACES);
    let mut best = (guess, distance(at(guess)?, point));
    for place in 0..=PLACES {
        let t = low + step * f64::from(place);
        let off = distance(at(t)?, point);
        if off < best.1 {
            best = (t, off);
        }
    }
    let (mut a, mut b) = ((best.0 - step).max(low), (best.0 + step).min(high));
    for _ in 0..80 {
        let (c, d) = (b - (b - a) * GOLDEN, a + (b - a) * GOLDEN);
        if distance(at(c)?, point) < distance(at(d)?, point) { b = d } else { a = c }
    }
    let t = 0.5 * (a + b);
    let off = distance(at(t)?, point);
    Ok(if off < best.1 { (t, off) } else { best })
}

/// The parameter where the curve crosses the plane halfway between a segment's ends, square to it: by bisection,
/// which always ends. At the interval's middle if the curve doesn't cross it in between.
fn halfway(at: &impl Fn(f64) -> Result<Point>, ends: [Point; 2], [start, end]: [f64; 2]) -> Result<f64> {
    let (center, along) = (middle(ends[0], ends[1]), sub(ends[1], ends[0]));
    let ahead = |t: f64| -> Result<f64> { Ok(dot(sub(at(t)?, center), along)) };
    let (mut low, mut high) = (start, end);
    if !(ahead(low)? < 0.0 && ahead(high)? > 0.0) {
        return Ok(0.5 * (start + end));
    }
    loop {
        let t = 0.5 * (low + high);
        if t <= low || t >= high {
            return Ok(t);
        }
        let side = ahead(t)?;
        if side == 0.0 {
            return Ok(t);
        }
        if side < 0.0 { low = t } else { high = t }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A quarter of a circle, not run through evenly.
    fn at(t: f64) -> Result<Point> {
        let angle = t * t * std::f64::consts::FRAC_PI_2;
        Ok([angle.cos(), angle.sin(), 0.0])
    }

    #[test]
    fn finds_nodes_at_halves_and_elsewhere() {
        let ts = [0.0, 0.25, 0.375, 0.41, 0.5, 1.0];
        let nodes: Vec<Point> = ts.iter().map(|t| at(*t).unwrap()).collect();
        let found = parameters(&at, [0.0, 1.0], false, &nodes).unwrap().unwrap();
        for (a, b) in ts.iter().zip(&found) {
            assert!((a - b).abs() < 1e-7, "{ts:?} {found:?}");
        }
    }

    #[test]
    fn refuses_a_node_off_the_curve() {
        let nodes = [at(0.0).unwrap(), [0.5, 0.5, 0.0], at(1.0).unwrap()];
        assert_eq!(parameters(&at, [0.0, 1.0], false, &nodes).unwrap(), None);
    }

    #[test]
    fn the_halfway_point_is_as_far_from_both_ends() {
        let ends = [at(0.2).unwrap(), at(0.9).unwrap()];
        let point = at(halfway(&at, ends, [0.2, 0.9]).unwrap()).unwrap();
        assert!((distance(point, ends[0]) - distance(point, ends[1])).abs() < 1e-14);
        assert!((distance(point, [0.0; 3]) - 1.0).abs() < 1e-14);
    }
}
