// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Geometric agreement of a record (docs/native-brep.md, "Validation and trust"): what a kernel
//! assumes when it builds topology from the records without checking them itself. Each edge's
//! curve meets its vertices at its interval's ends; each oriented edge's pcurve, lifted through
//! its face's surface, lies on the edge's curve at the interval's ends and middle, and continues
//! the use before it without jumping a period; each edge loop's pcurves enclose (u, v) area,
//! one loop of each face counter-clockwise about the natural normal (the outer) and the rest
//! clockwise; each vertex loop's vertex lies on its surface.
//!
//! The winding check reports only errors established by certified signed-area bounds.
//! The other checks sample three points
//! of each edge, [`AREA_SAMPLES`] of each use and one projection per vertex loop.
//! Every distance is held to the record's own tolerance:
//! an edge's for its pcurves, an edge's and its vertex's together where they meet, a vertex's on
//! its surface. A point that cannot be evaluated is an error, never a panic.
//!
//! Origin: SolidCraft's `crates/geom/src/brep/geometry.rs` (MIT OR Apache-2.0), moved here with
//! its history (RFC 0003). It reads the record through a plain view of it ([`Edge`], [`Vertex`],
//! [`Face`]) in the kernel's evaluation types, which `solidcore-ops`' `record_check::agreement`
//! builds from a record.
pub(crate) use ::solidcore_geometry5::eval::agreement::*;
use super::pcurve::loop_is_clockwise;
use super::vec::{v3, VecExt};
use super::{Curve, Curve2, CurveEval, Surface, SurfaceEval};

/// Check that the record's geometry agrees with its topology, within its tolerances (module
/// docs). Call on a record its structural validation accepted: this checks geometry, not
/// structure, though a malformed record is refused, never a panic.
///
/// # Errors
/// The first record that disagrees, and how.
pub fn check(brep: &View<'_>) -> Result<()> {
    walk(brep, &mut within)
}

/// The largest distance [`check`] measures between two points of the record that should
/// coincide (an edge's curve and its vertex, a pcurve lifted onto its surface and its edge's
/// curve, a vertex loop's vertex and its surface), and where: how far the record's geometry
/// strays from its topology, whatever tolerances it declares. `Ok(None)` for a record with no
/// such point (no edges and no vertex loops).
///
/// The same samples as [`check`]; a gap past its tolerance is measured, not refused. A non-finite
/// gap is the largest.
///
/// # Errors
/// What [`check`] refuses other than a gap: a point that cannot be evaluated, a pcurve on
/// another period, a loop that encloses nothing or runs the wrong way.
pub fn largest_gap(brep: &View<'_>) -> Result<Option<Gap>> {
    let mut largest: Option<Gap> = None;
    walk(brep, &mut |record, what, gap, tolerance| {
        // A NaN gap (a point that came out not a number) outranks every number.
        let larger = match &largest {
            None => true,
            Some(g) => !g.gap.is_nan() && (gap.is_nan() || gap > g.gap),
        };
        if larger {
            largest = Some(Gap {
                record,
                what,
                gap,
                tolerance,
            });
        }
        Ok(())
    })?;
    Ok(largest)
}

/// [`check`], each measured distance handed to `on_gap` (where, what, the distance, the
/// tolerance) instead of held to its tolerance.
fn walk(
    brep: &View<'_>,
    on_gap: &mut dyn FnMut(Record, &'static str, f64, f64) -> Result<()>,
) -> Result<()> {
    // Each edge's curve at its interval's start, middle and end, shared by all its uses.
    let mut points = Vec::new();
    for (i, e) in brep.edges.iter().enumerate() {
        let at = Record::Edge(index(i));
        let curve = CurveEval::new(e.curve).map_err(|err| unevaluable(at, err))?;
        let [t0, t1] = e.interval;
        let p = [t0, 0.5 * (t0 + t1), t1].map(|t| curve.point(t).ok_or(t));
        let p = match p {
            [Ok(a), Ok(m), Ok(z)] => [a, m, z],
            [Err(t), ..] | [_, Err(t), _] | [.., Err(t)] => {
                return Err(unevaluable(at, format!("the curve has no point at {t}")))
            }
        };
        for (end, what) in [
            (0, "curve start misses its start vertex"),
            (1, "curve end misses its end vertex"),
        ] {
            let v = e
                .vertices
                .get(end)
                .and_then(|&v| brep.vertices.get(v as usize))
                .ok_or_else(|| unevaluable(at, "edge vertices"))?;
            let q = if end == 0 { p[0] } else { p[2] };
            on_gap(at, what, q.dist(v3(v.point)), v.tolerance + e.tolerance)?;
        }
        points.push(p);
    }
    let kernel = crate::Kernel::default();
    for (fi, f) in brep.faces.iter().enumerate() {
        let face = index(fi);
        let surface =
            SurfaceEval::new(f.surface).map_err(|err| unevaluable(Record::Face(face), err))?;
        let period = surface.domain().period;
        // Each certified winding with an estimate of its signed (u, v) area.
        let mut areas: Vec<(u32, bool, f64)> = Vec::new();
        let mut winding_undecided = false;
        for (li, l) in f.loops.iter().enumerate() {
            let r#loop = index(li);
            match l {
                Loop::Vertex(vertex) => {
                    let at = Record::VertexLoop { face, r#loop };
                    let v = brep
                        .vertices
                        .get(*vertex as usize)
                        .ok_or_else(|| unevaluable(at, "vertex reference"))?;
                    let p = v3(v.point);
                    let on = surface
                        .project(p, None, f64::INFINITY)
                        .and_then(|q| surface.point(q));
                    let gap = on.map_or(f64::INFINITY, |s| s.dist(p));
                    on_gap(at, "vertex lies off its face's surface", gap, v.tolerance)?;
                }
                Loop::Edges(edges) => {
                    // Where each use starts and ends in (u, v), in the loop's direction.
                    let mut ends: Vec<[[f64; 2]; 2]> = Vec::new();
                    for (position, u) in edges.iter().enumerate() {
                        let at = Record::Use {
                            face,
                            r#loop,
                            position: index(position),
                        };
                        let i = u.edge as usize;
                        let (e, p) = brep
                            .edges
                            .get(i)
                            .zip(points.get(i))
                            .ok_or_else(|| unevaluable(at, "edge reference"))?;
                        let [t0, t1] = e.interval;
                        let mut uv = [[0.0; 2]; 3];
                        for (k, t) in [t0, 0.5 * (t0 + t1), t1].into_iter().enumerate() {
                            let q = on_pcurve(u.pcurve, t).ok_or_else(|| {
                                unevaluable(at, format!("the pcurve has no point at {t}"))
                            })?;
                            let s = surface.point(q).ok_or_else(|| {
                                unevaluable(at, format!("the surface has no point at {q:?}"))
                            })?;
                            let (Some(c), Some(what), Some(slot)) =
                                (p.get(k), PCURVE_POINTS.get(k), uv.get_mut(k))
                            else {
                                return Err(unevaluable(at, "pcurve sample"));
                            };
                            on_gap(at, what, s.dist(*c), e.tolerance)?;
                            *slot = q;
                        }
                        ends.push(if u.forward {
                            [uv[0], uv[2]]
                        } else {
                            [uv[2], uv[0]]
                        });
                    }
                    // Each use continues the one before it (the last closes the loop), except
                    // along a direction that collapses there (a pole): at the vertex where
                    // they meet, to within the vertex's tolerance.
                    for (position, pair) in ends.iter().enumerate() {
                        let before = ends.get(
                            position
                                .checked_sub(1)
                                .unwrap_or_else(|| ends.len().saturating_sub(1)),
                        );
                        let (Some([_, end]), [start, _]) = (before, pair) else {
                            continue;
                        };
                        let reach = edges
                            .get(position)
                            .and_then(|u| {
                                brep.edges.get(u.edge as usize).map(|e| {
                                    if u.forward {
                                        e.vertices[0]
                                    } else {
                                        e.vertices[1]
                                    }
                                })
                            })
                            .and_then(|v| brep.vertices.get(v as usize))
                            .map_or(0.0, |v| v.tolerance);
                        let record = Record::Use {
                            face,
                            r#loop,
                            position: index(position),
                        };
                        let pole = surface
                            .pole_if_certified(*start, reach)
                            .map_err(|err| unevaluable(record, err))?;
                        for d in 0..2 {
                            let (Some(Some(p)), Some(false)) = (period.get(d), pole.get(d)) else {
                                continue;
                            };
                            let (Some(a), Some(b)) = (start.get(d), end.get(d)) else {
                                continue;
                            };
                            let gap = (a - b).abs();
                            #[allow(clippy::neg_cmp_op_on_partial_ord)] // a NaN gap is a jump
                            if !(gap < 0.5 * p) {
                                return Err(Mismatch {
                                    record,
                                    problem: Problem::Period { gap, period: *p },
                                });
                            }
                        }
                    }
                    // The sampled area detects collapsed loops and estimates their sizes.
                    // Where uses meet at a pole the ring runs along the pole's line.
                    let at = Record::Loop { face, r#loop };
                    let mut ring: Vec<[f64; 2]> = Vec::new();
                    for u in edges {
                        let [t0, t1] = brep
                            .edges
                            .get(u.edge as usize)
                            .ok_or_else(|| unevaluable(at, "edge reference"))?
                            .interval;
                        for k in 0..AREA_SAMPLES {
                            let f = k as f64 / AREA_SAMPLES as f64;
                            let t = if u.forward {
                                t0 + (t1 - t0) * f
                            } else {
                                t1 - (t1 - t0) * f
                            };
                            ring.push(on_pcurve(u.pcurve, t).ok_or_else(|| {
                                unevaluable(at, format!("the pcurve has no point at {t}"))
                            })?);
                        }
                    }
                    let area = signed_area(&ring);
                    let extent = (0..2)
                        .map(|d| {
                            let (lo, hi) = ring.iter().fold(
                                (f64::INFINITY, f64::NEG_INFINITY),
                                |(a, b), q| {
                                    let x = q.get(d).copied().unwrap_or(f64::NAN);
                                    (a.min(x), b.max(x))
                                },
                            );
                            hi - lo
                        })
                        .fold(0.0, f64::max);
                    // A NaN area is empty.
                    let encloses = area.abs() > EMPTY_AREA * extent * extent;
                    let curves: Vec<_> = edges.iter().map(|u| (u.pcurve, u.forward)).collect();
                    if let Some(clockwise) =
                        loop_is_clockwise(&kernel, &curves).map_err(|e| unevaluable(at, e))?
                    {
                        let signed = if clockwise { -area.abs() } else { area.abs() };
                        areas.push((r#loop, clockwise, signed));
                    } else {
                        if !encloses {
                            return Err(Mismatch {
                                record: at,
                                problem: Problem::Empty { area },
                            });
                        }
                        winding_undecided = true;
                    }
                }
            }
        }
        // One loop runs counter-clockwise, the outer; every other one clockwise. Which is
        // which comes from the areas, not the loops' order: the truck adapter writes a face's
        // wires in truck's order, which need not put the outer one first.
        let by_size = |a: &(u32, bool, f64), b: &(u32, bool, f64)| a.2.abs().total_cmp(&b.2.abs());
        let ccw: Vec<_> = areas
            .iter()
            .copied()
            .filter(|(_, clockwise, _)| !clockwise)
            .collect();
        let wrong = match ccw.len() {
            0 if !winding_undecided => areas
                .into_iter()
                .max_by(by_size)
                .map(|(l, _, area)| (l, true, area)),
            0 | 1 => None,
            _ => ccw
                .into_iter()
                .min_by(by_size)
                .map(|(l, _, area)| (l, false, area)),
        };
        if let Some((r#loop, outer, area)) = wrong {
            return Err(Mismatch {
                record: Record::Loop { face, r#loop },
                problem: Problem::Turn { outer, area },
            });
        }
    }
    Ok(())
}
