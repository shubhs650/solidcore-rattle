// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A B-rep assembled from loose faces, edges and vertices into the kernel-neutral record, schema
//! 4 ([`solidcore_record::brep`]), whatever file they were read from. A reader adds each vertex
//! ([`Assembly::add_vertex`]), each edge on its curve between two of them
//! ([`Assembly::add_edge`]) and each face on its surface with its bounds
//! ([`Assembly::add_face`]), then [`Assembly::finish`] makes the record: seams for faces that
//! wind around a periodic surface, frames turned so a round face's form covers it once, each
//! edge's label and NURBS form, every use's pcurve (closed forms where the geometry has them, the
//! kernel's [`Trims`] for the rest), outer loops and face sides checked against the pcurves,
//! loops of a face that touch at one vertex made one loop, tolerances raised to the gaps the
//! geometry has, regions, and the canonical order.
//!
//! A face on a surface whose record form depends on the face (a linear sweep or a revolution of
//! a record curve, a cone that may be the plane it nearly is) gets that surface from
//! [`Assembly::swept_surface`], by the code the STEP reader reads its own such surfaces with.
//!
//! `docs/import-assembly.md` (solidcore's docs) describes the stage as a whole.
//!
//! The STEP reader ([`crate::topology`]) is one such reader; it was where this was written, and
//! its notes and refusals still name a face by its file entity (`face #id`). Any other reader
//! gives each face an `origin` of its own to be named by.
//!
//! What a reader gives: curves and surfaces as record curves and surfaces, in millimetres and
//! radians; each edge's interval on its curve from min to max, its vertices at the interval's
//! start and end; each bound relative to the surface's natural normal (seen from that normal an
//! outer loop runs counter-clockwise), and whether the face's side is that normal.
pub(crate) use ::solidcore_step1::assembly::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::vec::Vec3Geom as _;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, TAU};

use crate::kernel::{CurveEval, SurfaceEval};
use solidcore_ops::curve_gap::GapFace;
use solidcore_ops::pcurve::{self, EdgeUse, TrimEdge, TrimFace, TrimUse, Trims};
use solidcore_record::Vec3;
use solidcore_record::brep::{
    self, Brep, Curve as BCurve, Curve2, Edge, EdgeUseRef, Face, Frame, Loop, Natural, OrientedEdge, OrientedFace, Region, Shell,
    Surface as BSurface, Vertex,
};

use crate::geom::P3;
use crate::read::R;
use crate::topology::swept::Extent;
use solidcore::math::det;
pub mod exterior_voids;
pub mod frames;
pub mod seams;
pub mod slivers;
pub mod walls;

/// Faces, edges and vertices being assembled into a record ([`Assembly::finish`]).
#[derive(Clone)]
pub struct Assembly<'t> {
    pub tol: f64,
    /// The tolerance the file states, when the solid is read at a finer one (`tol`) for edges
    /// shorter than it: a vertex's gap is covered up to it ([`vertex_cover`]). Else `tol`.
    pub stated: f64,
    /// Makes the pcurves of uses that have no closed form; without it such a face is refused.
    pub trims: Option<&'t dyn Trims>,
    /// Bytes of the STEP text this assembly was read from, or zero when it was not.
    /// [`Self::finish`] sizes the item budget from it, so a hand-built assembly keeps the floor.
    pub source_bytes: u64,
    pub vertices: Vec<Vertex>,
    pub edges: Vec<EdgeB>,
    pub faces: Vec<FaceB>,
    /// Edges the reader found running against the direction its file gave them (noted).
    pub sense_mismatches: usize,
    /// Line edges whose vertices lie off their line, read as the segment between the vertices.
    pub lines_between_vertices: usize,
    /// Straight B-spline edges (control points on one line) whose vertices lie off their curve,
    /// read as the segment between the vertices, as a line edge is.
    pub straight_splines_between_vertices: usize,
    /// Edges the file gives no curve, their curve traced where their two faces' surfaces meet.
    pub curves_rebuilt: usize,
    /// Inner loops written running the way the outer loop runs, run the other way.
    pub inner_loops_turned: usize,
    /// Loops that touched another loop of their face at one vertex, made one loop with it
    /// (`touching::join`).
    pub loops_joined: usize,
    /// The faces whose loops touch and are left as written: each one's origin and the first
    /// vertex they touch at.
    pub loops_left_touching: Vec<(u64, P3)>,
    /// Spline patches continued past their knot range to their face's trims ([`extend`]).
    pub patches_extended: usize,
    /// Loops run along a side of a spline face the file wrote as one vertex, its tolerance raised.
    pub sides_in_vertices: usize,
    /// Faces on a closed spline patch whose seam was moved off them ([`reseam`]).
    pub reseamed: HashSet<usize>,
    /// Edges added with their vertices at the other ends of their intervals, turned round
    /// ([`Assembly::add_edge`]).
    pub edges_turned: usize,
    /// Spline surfaces whose first and last control lines met within the tolerance, closed.
    pub splines_closed: usize,
    /// Control points of spline curves and surfaces whose polygon turned back on itself within
    /// the tolerance, moved to take the turn out ([`crate::topology::unfolded_curve`],
    /// [`crate::topology::unfolded_surface`]).
    pub points_unfolded: usize,
    /// Sides of spline surfaces that collapsed to within the tolerance of a point, made exact
    /// poles ([`crate::topology::poles_within`]).
    pub poles_made_exact: usize,
    /// Edges whose tolerance was raised to cover the gap their curve has to a face's surface,
    /// each with its largest gap (mm).
    pub raised_edges: BTreeMap<u32, f64>,
    /// Line edges whose LINE is held by points so far from the edge that a move would round the
    /// line into the edge's tolerance, held from the edge's own start instead ([`anchored_line`]).
    pub anchored_edges: HashSet<u32>,
    /// Whether [`Assembly::add_edge`] holds a far-held line from its edge's start
    /// ([`Assembly::anchoring_lines`]): the CADIR reader, which makes every pcurve after the edges
    /// are added. Off for a caller that gives pcurves on the edges' own parameters
    /// ([`Assembly::add_face_with_pcurves`]), which a line held anew would no longer match.
    pub anchor_lines: bool,
    /// Whether a cone face within the file's tolerance of its cylinder is simplified to that
    /// cylinder (#33823): a file read from STEP is, a record read back keeps its stored surface
    /// ([`Assembly::cones_as_stored`]).
    pub cone_simplification: bool,
}

impl<'t> Assembly<'t> {
    /// An empty assembly at tolerance `tolerance` (mm): the record's, and every vertex's and
    /// edge's to start with. `trims` makes the pcurves that have no closed form; without it a
    /// face with such a use is refused.
    pub fn new(tolerance: f64, trims: Option<&'t dyn Trims>) -> Self {
        Assembly {
            tol: tolerance,
            stated: tolerance,
            trims,
            source_bytes: 0,
            vertices: Vec::new(),
            edges: Vec::new(),
            faces: Vec::new(),
            sense_mismatches: 0,
            lines_between_vertices: 0,
            straight_splines_between_vertices: 0,
            curves_rebuilt: 0,
            inner_loops_turned: 0,
            loops_joined: 0,
            loops_left_touching: Vec::new(),
            patches_extended: 0,
            sides_in_vertices: 0,
            reseamed: HashSet::new(),
            edges_turned: 0,
            splines_closed: 0,
            points_unfolded: 0,
            poles_made_exact: 0,
            raised_edges: BTreeMap::new(),
            anchored_edges: HashSet::new(),
            anchor_lines: false,
            cone_simplification: true,
        }
    }

    /// This assembly, holding each line edge whose LINE is held by points far from it from the
    /// edge's own start ([`anchored_line`], noted): for a file reader, whose pcurves are all made
    /// after its edges are added, on the parameters the edges have then.
    pub fn anchoring_lines(mut self) -> Self {
        self.anchor_lines = true;
        self
    }

    /// This assembly, keeping a cone face that is within the tolerance of its cylinder as the
    /// cone it is stored as, instead of simplifying it to that cylinder: for a reader of
    /// records, whose stored surfaces read back as stored (#33823). A cone that is nearly a
    /// plane is still read as that plane.
    pub fn cones_as_stored(mut self) -> Self {
        self.cone_simplification = false;
        self
    }

    /// The assembly's tolerance (mm).
    pub fn tolerance(&self) -> f64 {
        self.tol
    }

    /// Where vertex `v` is, if there is one.
    pub fn vertex_point(&self, v: u32) -> Option<P3> {
        self.vertices.get(v as usize).map(|x| x.point)
    }

    /// A vertex at `point`, its index.
    pub fn add_vertex(&mut self, point: P3) -> R<u32> {
        let i = index(self.vertices.len())?;
        self.vertices.push(Vertex { point, tolerance: self.tol });
        Ok(i)
    }

    /// An edge between vertices `ends` on `curve` over `interval` (min to max), its index and
    /// whether it runs from `ends[0]` (at the interval's start) to `ends[1]`. The way round
    /// whose vertices lie nearer the curve's points at the interval's ends is taken, so an edge
    /// whose producer wrote it the other way round is turned (noted); each vertex then gets its
    /// gap (with margin) as its tolerance, and one too far off refuses the edge, named
    /// `edge #origin`.
    pub fn add_edge(&mut self, origin: u64, curve: BCurve, interval: [f64; 2], ends: [u32; 2]) -> R<(u32, bool)> {
        // A control polygon that turns back on itself within the tolerance is a wiggle of the
        // file's, taken out before anything is measured on the curve.
        let curve = match crate::topology::unfolded_curve(&curve, self.tol) {
            Some((unfolded, moved)) => {
                self.points_unfolded += moved;
                unfolded
            }
            None => curve,
        };
        // A line held by points far from the edge is held from the edge's start, before anything
        // is measured on it: the record's own rounding of the far points would otherwise grow
        // into the edge each time the body is moved.
        let anchored = if self.anchor_lines { anchored_line(&curve, interval, self.tol) } else { None };
        let held_anew = anchored.is_some();
        let (curve, interval) = anchored.unwrap_or((curve, interval));
        let eval = CurveEval::new(&curve).map_err(|m| format!("edge #{origin}: {m}"))?;
        let mut at = [Vec3::new(0.0, 0.0, 0.0); 2];
        for (slot, t) in at.iter_mut().zip(interval) {
            *slot = eval.point(t).ok_or_else(|| format!("edge #{origin}: no point at {t}"))?;
        }
        let [a, z] = [v3(self.point(ends[0])?), v3(self.point(ends[1])?)];
        let with = at[0].dist(a).max(at[1].dist(z));
        let against = at[0].dist(z).max(at[1].dist(a));
        // Not a number is no nearer either way round: the edge is taken as written.
        let along = !(against < with);
        let vertices = if along { ends } else { [ends[1], ends[0]] };
        if !along {
            self.edges_turned += 1;
        }
        for (t, v) in at.into_iter().zip(vertices) {
            let p = v3(self.point(v)?);
            self.raise_vertex(v, t.dist(p), origin)?;
        }
        let i = index(self.edges.len())?;
        if held_anew {
            self.anchored_edges.insert(i);
        }
        self.edges.push(EdgeB {
            curve,
            interval,
            vertices,
            tolerance: self.tol,
            pcurve_tolerance: self.pcurve_tolerance(),
            form: None,
            origin: Some(origin),
        });
        Ok((i, along))
    }

    /// A sphere face bounded by vertex loops alone, each at one of its poles (a face of a closed
    /// surface bounded by vertices is all of the surface): the whole sphere, its loop a meridian
    /// from the south pole to the north and back, which [`Assembly::complete_slits`] keeps as its
    /// seam. The sphere is about `origin`, `axis` its north, `reference` its meridian's plane. A
    /// vertex bound away from either pole is refused.
    pub fn whole_sphere(&mut self, origin: P3, axis: P3, reference: P3, radius: f64, loops: &[Bound]) -> R<Vec<Bound>> {
        let (o, z, x) = (v3(origin), v3(axis), v3(reference));
        let frame = Frame { origin, x_axis: [x.x, x.y, x.z], y_axis: [z.x, z.y, z.z] };
        let half = FRAC_PI_2;
        self.seam_between([o - z * radius, o + z * radius], BCurve::Circle { frame, radius }, [-half, half], loops)
    }

    /// A spline face bounded by vertex loops alone (#8269), or with no explicit bounds
    /// (#35356), may represent the whole surface. Open CASCADE writes an ellipsoid with
    /// the surface closed on itself in u, each of its v sides drawn to a pole, and each
    /// vertex at one of the poles. The same construction applies with u and v exchanged.
    ///
    /// For a surface closed in one direction, the loop follows the first control line
    /// from one pole to the other and back, as a sphere's meridian ([`Assembly::whole_sphere`]).
    ///
    /// The surface is clamped ([`spline_surface`]), so its boundary control lines define
    /// exact isocurves. Closure requires corresponding control points to coincide within
    /// tolerance and their weights to differ by one common factor. A pole requires all
    /// control points along its side to lie within tolerance of one point. The two poles
    /// must be distinct, and any supplied vertex loops must lie at those poles.
    ///
    /// Construct the seam in the original parameter frame to preserve the face's normal.
    pub fn whole_spline(&mut self, surface: &BSurface, loops: &[Bound]) -> R<Vec<Bound>> {
        let unsupported_here = || unsupported("a face without an edge loop");
        let (u_knots, v_knots, rows) = match surface {
            BSurface::Spline { u_knots, v_knots, points } => {
                (u_knots, v_knots, points.iter().map(|row| row.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect()).collect())
            }
            BSurface::RationalSpline { u_knots, v_knots, homogeneous } => (u_knots, v_knots, homogeneous.clone()),
            _ => return Err(unsupported_here()),
        };
        let point = |h: &[f64; 4]| (h[3] > 0.0).then(|| v3([h[0] / h[3], h[1] / h[3], h[2] / h[3]]));
        let (Some(first), Some(last)) = (rows.first(), rows.last()) else { return Err(unsupported_here()) };
        if rows.len() < 2 || first.len() < 2 || rows.iter().any(|row| row.len() != first.len()) {
            return Err(unsupported_here());
        }
        let column = |j: usize| rows.iter().map(|row| row.get(j).copied()).collect::<Option<Vec<_>>>().ok_or_else(unsupported_here);
        let left = column(0)?;
        let right = column(first.len().checked_sub(1).ok_or_else(unsupported_here)?)?;
        let tol = self.tol;
        // Equal rational boundary curves can have weights differing by a common factor.
        let coincident = |a: &[[f64; 4]], b: &[[f64; 4]]| {
            let (Some(p), Some(q)) = (a.first(), b.first()) else { return false };
            let ratio = q[3] / p[3];
            ratio.is_finite()
                && ratio > 0.0
                && a.iter().zip(b).all(|(x, y)| {
                    let r = y[3] / x[3];
                    r > 0.0 && (r - ratio).abs() <= 1e-9 * ratio && point(x).zip(point(y)).is_some_and(|(p, q)| p.dist(q) <= tol)
                })
        };
        let pole = |line: &[[f64; 4]]| {
            let p = point(line.first()?)?;
            line.iter().all(|h| point(h).is_some_and(|q| q.dist(p) <= tol)).then_some(p)
        };
        let closed_u = rows.len() >= 3 && coincident(first, last);
        let closed_v = first.len() >= 3 && coincident(&left, &right);
        let (sides, line, knots) = match (closed_u, closed_v) {
            (true, false) => ([left.as_slice(), right.as_slice()], first.as_slice(), v_knots),
            (false, true) => ([first.as_slice(), last.as_slice()], left.as_slice(), u_knots),
            _ => return Err(unsupported_here()),
        };
        let [a, b] = sides;
        let poles = [pole(a).ok_or_else(unsupported_here)?, pole(b).ok_or_else(unsupported_here)?];
        if !(poles[0].dist(poles[1]) > tol) {
            return Err(unsupported_here());
        }
        // spline_surface clamps both directions, so the boundary is an exact isocurve.
        let degree = knots.len().checked_sub(line.len() + 1).ok_or_else(unsupported_here)?;
        let interval = match (knots.get(degree), knots.get(line.len())) {
            (Some(&lo), Some(&hi)) if lo < hi => [lo, hi],
            _ => return Err(unsupported_here()),
        };
        let curve = match surface {
            BSurface::Spline { .. } => BCurve::Spline { knots: knots.clone(), points: line.iter().map(|h| [h[0], h[1], h[2]]).collect() },
            _ => BCurve::RationalSpline { knots: knots.clone(), homogeneous: line.to_vec() },
        };
        self.seam_between(poles, curve, interval, loops)
    }

    /// The loop of a whole closed surface bounded by vertices at its `poles`: one edge on `curve`
    /// over `interval` from the first pole to the second, used both ways (its seam). Each vertex
    /// bound must lie at a pole; a pole no bound names gets a vertex of its own.
    fn seam_between(&mut self, poles: [Vec3; 2], curve: BCurve, interval: [f64; 2], loops: &[Bound]) -> R<Vec<Bound>> {
        let unsupported_here = || unsupported("a face without an edge loop");
        let mut at = [None, None];
        for l in loops {
            let Bound::Vertex(v) = l else { return Err(unsupported_here()) };
            let p = v3(self.point(*v)?);
            let tol = self.vertices.get(*v as usize).map_or(self.tol, |x| x.tolerance.max(self.tol));
            let k = poles.iter().position(|q| q.dist(p) <= tol).ok_or_else(unsupported_here)?;
            if let Some(slot) = at.get_mut(k) {
                *slot = Some(*v);
            }
        }
        let mut ends = [0u32; 2];
        for ((end, found), pole) in ends.iter_mut().zip(at).zip(poles) {
            *end = match found {
                Some(v) => v,
                None => self.add_vertex([pole.x, pole.y, pole.z])?,
            };
        }
        let e = index(self.edges.len())?;
        self.edges.push(EdgeB {
            curve,
            interval,
            vertices: ends,
            tolerance: self.tol,
            pcurve_tolerance: self.pcurve_tolerance(),
            form: None,
            origin: None,
        });
        Ok(vec![Bound::Edges(vec![(e, true), (e, false)])])
    }

    /// A face on `surface` bounded by `bounds`, its index. Each bound is relative to the
    /// surface's natural normal; `outer` is the outer bound's index in `bounds` when the reader
    /// knows it (the pcurves decide otherwise, [`Assembly::finish`]); `forward` says the face's
    /// side is the natural normal. A spline surface whose first and last control lines meet
    /// within the tolerance is closed on itself (noted), a side that closes to a point within it is
    /// made an exact pole (noted), and a control net that turns back on itself within it is
    /// unfolded (noted). `origin` names the face.
    pub fn add_face(&mut self, origin: u64, surface: BSurface, bounds: Vec<Bound>, outer: Option<usize>, forward: bool) -> R<u32> {
        // A sphere bounded by its poles alone is the whole sphere, with a meridian for its seam.
        let bounds = match &surface {
            BSurface::Sphere { frame, radius } if !bounds.iter().any(|b| matches!(b, Bound::Edges(_))) => {
                let (x, y) = (v3(frame.x_axis), v3(frame.y_axis));
                let z = x.cross(y);
                self.whole_sphere(frame.origin, [z.x, z.y, z.z], frame.x_axis, *radius, &bounds)?
            }
            _ => bounds,
        };
        let mut surface = match crate::topology::closed_within(&surface, self.tol) {
            Some(closed) => {
                self.splines_closed += 1;
                closed
            }
            None => surface,
        };
        // A side only close to a point is an exact pole before anything is measured on it.
        let corners: Vec<Vec3> = bounds
            .iter()
            .flat_map(|b| match b {
                Bound::Edges(es) => es.iter().filter_map(|(e, _)| self.edges.get(*e as usize)).flat_map(|e| e.vertices).collect::<Vec<u32>>(),
                Bound::Vertex(v) => vec![*v],
            })
            .filter_map(|v| self.vertices.get(v as usize).map(|p| v3(p.point)))
            .collect();
        if let Some((poled, sides)) = crate::topology::poles_within(&surface, self.tol, &corners) {
            self.poles_made_exact += sides;
            surface = poled;
        }
        // A control net that turns back on itself within the tolerance is unfolded.
        if let Some((unfolded, moved)) = crate::topology::unfolded_surface(&surface, self.tol) {
            self.points_unfolded += moved;
            surface = unfolded;
        }
        // A face that has the sphere's own seam, beside a hole's rim or a point it touches something
        // at, keeps the axis that seam is a meridian of (#31933).
        if bounds.len() == 2
            && !bounds.iter().any(|b| matches!(b, Bound::Edges(es) if seam_only(es)))
            && let BSurface::Sphere { frame, .. } = &mut surface
        {
            let edges: Vec<&EdgeB> = bounds
                .iter()
                .filter_map(|b| match b {
                    Bound::Edges(es) => Some(es),
                    Bound::Vertex(_) => None,
                })
                .flatten()
                .filter_map(|(e, _)| self.edges.get(*e as usize))
                .collect();
            if let Some(EdgeB { curve: BCurve::Circle { frame: rim, .. }, .. }) = edges.first() {
                // Coaxial circular bounds are latitudes of the same sphere. Put its poles
                // on their axis so an arbitrary placement cannot put a pole on a rim.
                let aligned = Frame { origin: frame.origin, ..rim.clone() };
                if edges.iter().all(|e| crate::kernel::form::on_frame(&e.curve, e.interval, &aligned, self.tol).is_some()) {
                    *frame = aligned;
                }
            }
        }
        let i = index(self.faces.len())?;
        self.faces.push(FaceB { origin, surface, loops: bounds, outer, forward, extent: None, sided: false, given: None });
        Ok(i)
    }

    /// [`Assembly::add_face`], with the producer's pcurves of its uses: `pcurves` has one list
    /// for each edge bound, in the order of `bounds`, and in it one entry for each use, in the
    /// bound's order: the use's pcurve as a record use's is (on the edge's interval, running
    /// min → max) in `surface`'s own (u, v), or `None` where the producer has none. A use with a
    /// closed form keeps it; one without takes the given pcurve, in place of one fitted to its
    /// edge. A face on a surface that has its own NURBS form in the record (a cylinder, cone,
    /// sphere, torus or revolution) has every pcurve on that form, so none given is used; nor is
    /// one of an edge on a conic, whose pcurves run in its NURBS form's parameter, one on a bound
    /// the assembly joins, splits or turns, or one on a surface the assembly re-parametrises (a
    /// closed patch whose seam it moves). The record's check of the finished
    /// body holds them to their edges, as it holds every pcurve.
    pub fn add_face_with_pcurves(
        &mut self,
        origin: u64,
        surface: BSurface,
        bounds: Vec<Bound>,
        outer: Option<usize>,
        forward: bool,
        pcurves: Vec<Vec<Option<Curve2>>>,
    ) -> R<u32> {
        let loops: Vec<Vec<(u32, bool)>> = bounds
            .iter()
            .filter_map(|b| match b {
                Bound::Edges(es) => Some(es.clone()),
                Bound::Vertex(_) => None,
            })
            .collect();
        if loops.len() != pcurves.len() || loops.iter().zip(&pcurves).any(|(l, p)| l.len() != p.len()) {
            return Err(format!("face #{origin}: its pcurves are not one for each use of its bounds"));
        }
        // A pcurve given on an edge whose line was held anew is on the parameter the edge had.
        if loops.iter().zip(&pcurves).any(|(l, p)| l.iter().zip(p).any(|((e, _), c)| c.is_some() && self.anchored_edges.contains(e))) {
            return Err(format!("face #{origin}: a pcurve given on an edge whose line was held from its own start"));
        }
        let f = self.add_face(origin, surface, bounds, outer, forward)?;
        if let Some(face) = self.faces.get_mut(f as usize) {
            face.given = Some(Given { surface: face.surface.clone(), loops, pcurves });
        }
        Ok(f)
    }
    /// Points along a face's bounds (each edge at nine points, and its vertex bounds), along the
    /// edges its bounds use twice (its seams), each edge bound walked as it runs, and each
    /// boundary edge's curve with its parameter range: where the face lies on a surface whose
    /// record form depends on it ([`Assembly::swept_surface`]), whose heights a sample cannot
    /// bound between samples.
    pub fn extent(&self, loops: &[Bound]) -> R<Extent> {
        let mut ext = Extent::default();
        let mut count: HashMap<u32, usize> = HashMap::new();
        for l in loops {
            match l {
                Bound::Edges(es) => {
                    let mut walk = Vec::new();
                    for &(e, forward) in es {
                        *count.entry(e).or_default() += 1;
                        let edge = self.edges.get(e as usize).ok_or("edge reference")?;
                        let c = CurveEval::new(&edge.curve).map_err(|m| m.to_string())?;
                        let [lo, hi] = edge.interval;
                        for k in 0..8 {
                            let s = f64::from(k) / 8.0;
                            walk.push(c.point(if forward { lo + (hi - lo) * s } else { hi - (hi - lo) * s }).ok_or("edge point")?);
                        }
                    }
                    if let Some(&p) = walk.first() {
                        walk.push(p);
                    }
                    ext.walks.push(walk);
                }
                Bound::Vertex(v) => ext.points.push(v3(self.point(*v)?)),
            }
        }
        let mut edges: Vec<u32> = count.keys().copied().collect();
        edges.sort_unstable();
        for e in edges {
            let edge = self.edges.get(e as usize).ok_or("edge reference")?;
            let c = CurveEval::new(&edge.curve).map_err(|m| m.to_string())?;
            let [lo, hi] = edge.interval;
            ext.curves.push((edge.curve.clone(), edge.interval));
            for k in 0..=8 {
                let p = c.point(lo + (hi - lo) * f64::from(k) / 8.0).ok_or("edge point")?;
                ext.points.push(p);
                if count.get(&e).is_some_and(|n| *n > 1) {
                    ext.seam.push(p);
                }
            }
        }
        Ok(ext)
    }

    /// The record surface of a surface whose record form depends on the face it bounds
    /// ([`SweptSurface`]), for a face with `bounds` (the edges and vertices already added, the
    /// bounds as the reader has them, either way round), and whether its natural normal is
    /// opposite the definition's own (stated on each kind). The reader then adds the face on it
    /// ([`Assembly::add_face`]) with its bounds and side relative to that natural normal. A
    /// sweep or revolution's profile is bounded where the face's boundary needs it, and a cone
    /// that stays within the tolerance of the plane across its axis over the boundary is that
    /// plane. The STEP reader reads its swept surfaces and cones by the same code.
    pub fn swept_surface(&self, surface: &SweptSurface, bounds: &[Bound]) -> R<(BSurface, bool)> {
        crate::topology::swept::map_neutral(surface, &self.extent(bounds)?, self.tol, self.cone_simplification)
    }

    pub fn point(&self, v: u32) -> R<P3> {
        self.vertices.get(v as usize).map(|v| v.point).ok_or_else(|| "vertex reference".to_string())
    }

    /// A vertex `gap` mm from where its edge's curve puts it: refused if no tolerance a vertex may
    /// have ([`MAX_TOLERANCE`]) covers the gap, else its tolerance does.
    pub fn raise_vertex(&mut self, v: u32, gap: f64, edge: u64) -> R<()> {
        if !(gap <= MAX_TOLERANCE) {
            return Err(format!("edge #{edge}: a vertex lies {gap} mm off its curve"));
        }
        if let Some(x) = self.vertices.get_mut(v as usize) {
            x.tolerance = x.tolerance.max(vertex_cover(gap, self.stated));
        }
        Ok(())
    }

    /// An edge's curve as the file has it may lie off a face's surface by more than the file's
    /// uncertainty states (a B-spline edge whose control points stand 9 µm off its plane, in a
    /// file that states 10 µm, gets no closed-form pcurve, which is checked within half that).
    /// On a surface whose nearest point is in closed form (a plane, cylinder, cone, sphere or
    /// torus) the edge's distance from it is measured along the edge before its pcurve is made,
    /// and the edge's tolerance covers it. A spline face's gaps are measured on the pcurves its
    /// kernel makes (`raise_edges`): an iterative nearest point may settle elsewhere on it.
    ///
    /// `form_box` is the face's box on its NURBS form where it has one (`form::surface_within`).
    /// The form ends on a quarter line its boundary runs past by up to the file's tolerance, so
    /// an edge that runs past lies off the face as the record keeps it (the label over the
    /// form's box) by more than off the label: that gap is measured too, to the label's point at
    /// the nearest parameters in the box, and the edge's pcurve tolerance covers it, as it covers
    /// a gap to the label ([`Self::cover_edge`]), up to the file's tolerance: the form ends short
    /// of the boundary by no more than that, and pcurves are never made looser than the file
    /// states. Its closed-form pcurve then has its ends put in the box, which the pcurves'
    /// construction asks for; the record's tolerances cover the move as before (`onto_form`,
    /// `raise_edges`).
    fn measure_edges(&mut self, surface: &BSurface, edge_loops: &[Vec<(u32, bool)>], form_box: Option<[[f64; 2]; 2]>, loop_count: usize) -> R<()> {
        // Only where the nearest point is in closed form: on a spline the search may settle on
        // another part of the surface, or on its boundary for a point a hair past it, and report a
        // gap the edge does not have (2.9 mm on Poppy Humanoid's leg shells, whose edges lie within
        // 0.003 mm), widening tolerances past what SMLib takes. A spline face's gaps are measured
        // on the pcurves its kernel makes (`raise_edges`).
        if matches!(surface, BSurface::Spline { .. } | BSurface::RationalSpline { .. }) {
            return self.measure_boundary_edges(surface, edge_loops, form_box, loop_count);
        }
        if !matches!(
            surface,
            BSurface::Plane { .. }
                | BSurface::PlaneThrough { .. }
                | BSurface::Cylinder { .. }
                | BSurface::Cone { .. }
                | BSurface::Sphere { .. }
                | BSurface::Torus { .. }
        ) {
            return Ok(());
        }
        let on = SurfaceEval::new(surface).map_err(|m| m.to_string())?;
        let starts = crate::kernel::Starts::default();
        let period = on.domain().period;
        // The form's box in the label's angles, along the directions that are angles (a cylinder's
        // or cone's height is the form's own parameter, and its form does not end short of it,
        // but on a cone's apex where the domain ends within the tolerance of it).
        let angular = match surface {
            BSurface::Cylinder { .. } | BSurface::Cone { .. } => [true, false],
            BSurface::Sphere { .. } | BSurface::Torus { .. } => [true, true],
            _ => [false, false],
        };
        let bounds = form_box.map(|d| {
            [0, 1].map(|k| match (angular.get(k), d.get(k)) {
                (Some(true), Some(&[a, b])) => Some([crate::kernel::form::angle(a), crate::kernel::form::angle(b)]),
                _ => None,
            })
        });
        // `q` moved to the nearest parameters in the box, where it lies past it.
        let in_box = |q: [f64; 2]| -> Option<[f64; 2]> {
            let bounds = bounds.as_ref()?;
            let mut c = q;
            let mut moved = false;
            for ((x, range), p) in c.iter_mut().zip(bounds).zip(period) {
                let Some([lo, hi]) = *range else { continue };
                let y = crate::kernel::unwrap(*x, 0.5 * (lo + hi), p);
                let z = if y < lo {
                    lo
                } else if y > hi {
                    hi
                } else {
                    y
                };
                if z != y {
                    (*x, moved) = (z, true);
                }
            }
            moved.then_some(c)
        };
        for l in edge_loops {
            for &(e, _) in l {
                let edge = self.edges.get(e as usize).ok_or("edge reference")?;
                let (curve, [t0, t1]) = match &edge.form {
                    Some((c, i)) => (c, *i),
                    None => (&edge.curve, edge.interval),
                };
                let eval = CurveEval::new(curve).map_err(|m| m.to_string())?;
                let (mut gap, mut off_form) = (0.0f64, 0.0f64);
                for t in gap_samples(curve, [t0, t1], matches!(surface, BSurface::Plane { .. } | BSurface::PlaneThrough { .. })) {
                    let Some(p) = eval.point(t) else { continue };
                    // A point with no nearest point is the pcurves' to refuse, with why.
                    let Some(q) = on.project_with(&starts, p, None, f64::INFINITY) else { continue };
                    let Some(s) = on.point(q) else { continue };
                    gap = gap.max(s.dist(p));
                    if let Some(s) = in_box(q).and_then(|c| on.point(c)) {
                        off_form = off_form.max(s.dist(p));
                    }
                }
                self.cover_edge(e, gap, pcurve::SURFACE_GAP_MARGIN)?;
                let allowance = (pcurve::SURFACE_GAP_MARGIN * off_form).min(self.tol);
                if let Some(x) = self.edges.get_mut(e as usize) {
                    x.pcurve_tolerance = x.pcurve_tolerance.max(allowance);
                }
            }
        }
        Ok(())
    }

    /// A face that is a whole polynomial spline patch holds, on each of its four edges, the bound a
    /// proof puts on that edge's distance from the patch's boundary curve it runs along
    /// ([`pcurve::boundary_covers`]), before the pcurves are asked for: the pcurve is then the
    /// straight line along the boundary, whatever the few micrometres the file's edge stands off
    /// it, with no kernel in between. The face is asked as a whole, once: only a face of exactly
    /// one loop of four uses (`loop_count` counts every loop of the face, vertex loops too),
    /// whose edges are four, on the patch's four sides, each taken as the line at the tolerance
    /// the raise gives, and (where `domain` is known) whose box is the patch's, is raised, so no
    /// edge is held wider for a pcurve the kernel makes, nor for a trimmed face's. Nothing else is
    /// measured on a spline (see [`Self::measure_edges`]); a face the proof does not cover is left
    /// as it is, and its pcurves are made as they were.
    ///
    /// The honest limit: with no `domain` supplied, a face of four uses on the four natural sides
    /// is read as the whole patch, and a sliver face whose trim lies within the proof's cap of a
    /// natural side cannot be told apart from an exporter's rounding.
    fn measure_boundary_edges(
        &mut self,
        surface: &BSurface,
        edge_loops: &[Vec<(u32, bool)>],
        domain: Option<[[f64; 2]; 2]>,
        loop_count: usize,
    ) -> R<()> {
        if loop_count != 1 || edge_loops.len() != 1 || !matches!(edge_loops.first().map(Vec::len), Some(3 | 4)) {
            return Ok(());
        }
        // A face whose edges the closed forms already take at the tolerance in force is read as it
        // always was, nothing raised: the proof is for the faces they decline.
        let fit = self.pcurve_tolerance();
        let already = pcurve::exact_pcurves(surface, &uses_of(&self.edges, edge_loops, None)?, fit, domain);
        if matches!(&already, Ok(l) if l.iter().flatten().all(Option::is_some)) {
            return Ok(());
        }
        // As `exact_pcurves` takes it: within the larger of the face's and the edge's.
        let mut uses = uses_of(&self.edges, edge_loops, None)?;
        for u in uses.iter_mut().flatten() {
            u.tolerance = self.tol.max(u.tolerance);
        }
        let Some(uses) = uses.first() else { return Ok(()) };
        let gaps = match pcurve::boundary_covers(surface, uses, domain, pcurve::SURFACE_GAP_MARGIN, MAX_TOLERANCE) {
            Ok(Some(gaps)) => gaps,
            _ => return Ok(()),
        };
        let edges: Vec<u32> = uses.iter().map(|u| u.edge).collect();
        for (e, gap) in edges.into_iter().zip(gaps) {
            self.cover_edge(e, gap, pcurve::SURFACE_GAP_MARGIN)?;
        }
        Ok(())
    }

    /// Edge `e`'s tolerance covers `gap` with `margin`: refused if far off.
    fn cover_edge(&mut self, e: u32, gap: f64, margin: f64) -> R<()> {
        let Some(x) = self.edges.get_mut(e as usize) else { return Err("edge reference".into()) };
        // A real gap must be covered even when it is smaller than the file's uncertainty.
        x.pcurve_tolerance = x.pcurve_tolerance.max(margin * gap);
        if let Some(largest) = self.raised_edges.get_mut(&e) {
            *largest = largest.max(gap);
        }
        if margin * gap <= x.tolerance {
            return Ok(());
        }
        if !(margin * gap <= MAX_TOLERANCE) {
            return Err(format!("an edge lies {gap} mm off the face's surface"));
        }
        x.tolerance = margin * gap;
        let (tolerance, ends) = (x.tolerance, x.vertices);
        self.raised_edges.entry(e).or_insert(gap);
        // A vertex's tolerance covers every edge that meets it, as in any tolerant record.
        for v in ends {
            if let Some(vx) = self.vertices.get_mut(v as usize) {
                vx.tolerance = vx.tolerance.max(tolerance);
            }
        }
        Ok(())
    }

    /// What the body's notes say of the edges off their faces' surfaces: how many, the largest gap
    /// and where that edge runs. From a gap of [`REFUSED_GAP_RATIO`] times the body's tolerance on,
    /// the tolerance the reader gives the edge is one the check refuses: the faces themselves have
    /// to be put right, and the note says so.
    fn raised_edges_note(&self) -> Option<String> {
        // The first edge of the largest gap.
        let (&worst, &most) = self.raised_edges.iter().reduce(|a, b| if b.1 > a.1 { b } else { a })?;
        let at = |v: u32| self.vertices.get(v as usize).map(|v| v.point.map(|x| format!("{x:.3}")).join(", "));
        let place = self.edges.get(worst as usize).and_then(|e| {
            let [a, b] = e.vertices;
            Some(format!(", the edge from ({}) to ({})", at(a)?, at(b)?))
        });
        let mut note = format!(
            "{} edges lie off their faces' surfaces (up to {most:.3e} mm{}): their tolerances cover the gaps",
            self.raised_edges.len(),
            place.unwrap_or_default()
        );
        let limit = REFUSED_GAP_RATIO * self.tol;
        let past = self.raised_edges.values().filter(|&&gap| gap >= limit).count();
        if past > 0 {
            note += &format!(
                "; {past} of them by {limit:.2e} mm or more, too far for a part accurate to {} mm: in the program that made the file, rebuild the faces there so that they meet, then export it again",
                self.tol
            );
        }
        Some(note)
    }

    /// The edges and vertices of `bound` hold `deviation` (mm): how far, as their producer states
    /// it, the curves or the surface they stand on may lie from what they stand for (a sampled
    /// curve's chordal deflection, a fitted cache's fit tolerance), so the record keeps that
    /// allowance instead of taking the fit for the exact geometry. More than [`MAX_TOLERANCE`]
    /// is refused, as a gap that large is.
    pub fn hold_deviation(&mut self, bound: &Bound, deviation: f64) -> R<()> {
        if !(deviation <= MAX_TOLERANCE) {
            return Err(format!("a fit stated within {deviation} mm, more than an edge's tolerance holds"));
        }
        let mut vertices = Vec::new();
        match bound {
            Bound::Edges(uses) => {
                for &(e, _) in uses {
                    let Some(x) = self.edges.get_mut(e as usize) else { return Err("edge reference".into()) };
                    x.tolerance = x.tolerance.max(deviation);
                    x.pcurve_tolerance = x.pcurve_tolerance.max(deviation);
                    vertices.extend(x.vertices);
                }
            }
            Bound::Vertex(v) => vertices.push(*v),
        }
        // A vertex's tolerance covers every edge that meets it, as in any tolerant record.
        for v in vertices {
            let Some(x) = self.vertices.get_mut(v as usize) else { return Err("vertex reference".into()) };
            x.tolerance = x.tolerance.max(deviation);
        }
        Ok(())
    }

    /// An edge's curve as the file has it may lie off a face's surface by more than the file's
    /// uncertainty states (an intersection curve written looser than its context). Each use's
    /// gap, between its pcurve on the surface and its edge's curve at each parameter of the edge,
    /// is covered by the edge's tolerance, as a vertex's covers its gap: the pcurves are as made
    /// and the record says how far its geometry agrees. The kernel holds that gap to half the
    /// tolerance (the zone, [`PROVED_GAP_FACTOR`]), so an edge whose zone holds its gap keeps its
    /// tolerance (a proved gap within [`GAP_PROOF_FLOOR`] of the zone may raise it by that much).
    /// Where the kernel proves the gap over the whole edge
    /// ([`GapFace::same_parameter_gap`], #17740) the tolerance covers the bound
    /// [`PROVED_GAP_FACTOR`] times, with no margin: the bound holds between any two parameters.
    /// Elsewhere (a face whose trims the kernel builds itself, a pair it has no exact data for, a
    /// gap it does not enclose or one whose cover would pass [`MAX_TOLERANCE`] or
    /// [`EDGE_GROWTH_RATIO`] times the body's tolerance) the gap is measured at
    /// [`EDGE_GAP_SAMPLES`] intervals, and one past the zone is raised with
    /// [`pcurve::SURFACE_GAP_MARGIN`], as an edge off its face's surface is (solidcore#3388: a
    /// margin of 1.5 left the zone at 0.75 of the gap), or with [`EDGE_GAP_MARGIN`] where that
    /// margin would pass [`MAX_TOLERANCE`]. Only an edge whose gap its tolerance did not cover is
    /// named in the body's note.
    fn raise_edges(&mut self, surface: &BSurface, edge_loops: &[Vec<(u32, bool)>], pcs: &[Vec<Curve2>], producers: bool) -> R<()> {
        let on = SurfaceEval::new(surface).map_err(|m| m.to_string())?;
        // The surface the record's face evaluates as (its spline, its NURBS form or its plane),
        // made once for all the face's pcurves, over its natural box or, on a plane, the box the
        // record gives the face ([`face_domain`]: the pcurves' box with room round it). A box
        // that only just holds the pcurves would leave a circle's corner points on its edge,
        // where the kernel's structured bound on a plane does not take them as inside and the
        // proof bisects the circle instead (#17740). A surface the kernel does not take (or
        // whose trims it builds itself) leaves every gap to the samples, as a proof the reader
        // asks for elsewhere does (`measure_boundary_edges`); a cancelled read stops.
        let proving = match natural_box(surface).or_else(|| face_domain(surface, pcs).ok()).map(|domain| GapFace::new(surface, domain)) {
            Some(Ok(face)) => face,
            Some(Err(solidcore_ops::Error::Cancelled)) => return Err(solidcore_ops::Error::Cancelled.to_string()),
            Some(Err(_)) | None => None,
        };
        let most = MAX_TOLERANCE.min(EDGE_GROWTH_RATIO * self.tol);
        for (l, pc) in edge_loops.iter().zip(pcs) {
            for (&(e, _), c) in l.iter().zip(pc) {
                let edge = self.edges.get(e as usize).ok_or("edge reference")?;
                let (curve, [t0, t1]) = match &edge.form {
                    Some((c, i)) => (c, *i),
                    None => (&edge.curve, edge.interval),
                };
                let tolerance = edge.tolerance;
                // A bound within half of what the edge already holds (its tolerance and its
                // pcurve allowance) raises neither, whatever its value; one that would take the
                // tolerance past the most an edge is given is not one the edge can cover. A pair
                // the kernel does not take (an error other than a cancel is its refusal of the
                // records) is measured as one it does not enclose. The cutoff is checked again on
                // the bound: a line's adds its segment's slack after the kernel's cutoff, so it
                // may come back just past it, and is measured then, as a gap past it is.
                let held = tolerance.min(edge.pcurve_tolerance);
                let asked = proving
                    .as_ref()
                    .map(|f| f.same_parameter_gap(curve, [t0, t1], c, GAP_PROOF_FLOOR * held, [0.5 * held, most / PROVED_GAP_FACTOR]));
                let proved = match asked {
                    Some(Ok(Some(bound))) if PROVED_GAP_FACTOR * bound <= most => Some(bound),
                    Some(Err(solidcore_ops::Error::Cancelled)) => return Err(solidcore_ops::Error::Cancelled.to_string()),
                    _ => None,
                };
                let (gap, margin) = match proved {
                    Some(bound) => (bound, PROVED_GAP_FACTOR),
                    None => {
                        let eval = CurveEval::new(curve).map_err(|m| m.to_string())?;
                        let mut gap = 0.0f64;
                        for k in 0..=EDGE_GAP_SAMPLES {
                            let t = if k == EDGE_GAP_SAMPLES { t1 } else { t0 + (t1 - t0) * (k as f64 / EDGE_GAP_SAMPLES as f64) };
                            // A point a pcurve or surface lacks is the record check's to name.
                            let (Some(q), Some(p)) = (solidcore_ops::pcurve::eval(c, t), eval.point(t)) else { continue };
                            if let Some(s) = on.point(q) {
                                gap = gap.max(s.dist(p));
                            }
                        }
                        let margin = if gap <= 0.5 * tolerance {
                            EDGE_GAP_MARGIN
                        } else if pcurve::SURFACE_GAP_MARGIN * gap <= MAX_TOLERANCE {
                            pcurve::SURFACE_GAP_MARGIN
                        } else {
                            // Past what SMLib takes with the full margin: the most it takes, as before.
                            EDGE_GAP_MARGIN
                        };
                        (gap, margin)
                    }
                };
                // The note names edges that lie off their faces' surfaces: found so by
                // `measure_edges` (the file's geometry), or a pcurve past its edge's tolerance
                // that the producer gave, or one this reader made (a closed form, a wound
                // pcurve, the kernel's trim) more than PROVED_GAP_FACTOR times the tolerance it
                // was made to off: past that, what the gap says is the edge's own distance from
                // the surface (a helix of Bezier arcs that sags inside its cylinder by 37 times
                // the fit). Within it, it is the fit's slack between the points it was checked
                // at, which the raise covers and which says nothing about the file (#35256:
                // 39-tee-pipe's intersection edge, its trim on the cylinder's form proved 2.87e-5
                // mm off when fitted to 2e-5, the pcurve the export wrote within 5.8e-6 of it).
                let made_slack = !producers && gap <= PROVED_GAP_FACTOR * self.pcurve_tolerance();
                let noted = self.raised_edges.contains_key(&e) || (!made_slack && EDGE_GAP_MARGIN * gap > tolerance);
                self.cover_edge(e, gap, margin)?;
                if !noted {
                    self.raised_edges.remove(&e);
                }
            }
        }
        Ok(())
    }

    /// Pcurves, outer loops, domains and the canonical order: the finished record of body item
    /// `item` named `name`, whose shells are `shells` (each a list of faces and whether the shell
    /// uses each on its side), making a body of `kind`.
    ///
    /// A body with faces narrower than the tolerance ([`slivers`]) is read with them first; where
    /// that is refused, the slivers the refusal names (each refused on its own: such a face has
    /// no area in its own parameters) are left out, their sides made one, and it is read again. A
    /// sliver the refusal does not name reads, and is kept; a refusal that names none stands.
    /// So does the refusal where the read after a face of no area is left out (its edges not one
    /// pair, or none long) is refused again: it stays the first read's.
    pub fn finish(mut self, item: u64, name: String, shells: Vec<Vec<(u32, bool)>>, kind: Kind) -> R<Solid> {
        if !self.has_slivers()? {
            return self.finish_as_given(item, name, shells, kind, &mut Vec::new(), &mut Vec::new());
        }
        let (mut named, mut empty) = (Vec::new(), Vec::new());
        let refusal = match self.clone().finish_as_given(item, name.clone(), shells.clone(), kind, &mut named, &mut empty) {
            Ok(solid) => return Ok(solid),
            Err(m) => m,
        };
        let (shells, dropped) = self.collapse_slivers(shells, &named, &empty)?;
        if dropped.is_empty() {
            return Err(refusal);
        }
        // A face of the shapes the collapse was not first made for (a dot, several pairs of edges)
        // that leaves the body refused stays as the first read refused it: the body is refused as
        // it was, never by what the collapse made of it.
        let wide = dropped.iter().any(|(_, wide)| *wide);
        let mut note = format!("{} faces narrower than {} mm left out, their two sides made one edge", dropped.len(), self.tol);
        let faces = dropped.iter().map(|(origin, _)| format!("#{origin}")).collect::<Vec<_>>().join(", ");
        note += &format!(" (face {faces}: it encloses no area; the faces beside it meet where it was)");
        let mut solid = match self.finish_as_given(item, name, shells, kind, &mut Vec::new(), &mut Vec::new()) {
            Ok(solid) => solid,
            Err(_) if wide => return Err(refusal),
            Err(e) => return Err(e),
        };
        solid.notes.insert(0, note);
        Ok(solid)
    }

    /// [`Self::finish`] with the faces as the reader gave them. The file faces a refusal names
    /// (each whose pcurves failed, up to [`MAX_NAMED_FAILURES`], or the one the record check
    /// disagrees on) are added to `named`, and the one a loop of no (u, v) area refuses to `empty`.
    fn finish_as_given(
        mut self,
        item: u64,
        name: String,
        shells: Vec<Vec<(u32, bool)>>,
        kind: Kind,
        named: &mut Vec<u64>,
        empty: &mut Vec<u64>,
    ) -> R<Solid> {
        let mut notes = Vec::new();
        let mut shells = shells;
        let before_shells = shells.clone();
        let flat_voids = self.drop_flat_voids(&mut shells, kind)?;
        let retained: HashSet<u32> = shells.iter().flatten().map(|(f, _)| *f).collect();
        for (f, _) in before_shells.iter().flatten() {
            if !retained.contains(f) {
                if let Some(face) = self.faces.get(*f as usize) {
                    notes.push(format!("face #{} not imported: its flat void shell encloses no volume", face.origin));
                } else {
                    notes.push(format!("face index {f} not imported: no face at the discarded flat void reference"));
                }
            }
        }
        if flat_voids > 0 {
            notes.push(format!("{flat_voids} voids of no volume left out (each a flat sheet written on both sides, all its faces in one plane)"));
        }
        let before: Vec<u64> = self.faces.iter().map(|f| f.origin).collect();
        let hairpins = self.drop_hairpin_faces(&mut shells)?;
        let retained: HashSet<u64> = self.faces.iter().map(|f| f.origin).collect();
        for origin in before {
            if !retained.contains(&origin) {
                notes.push(format!("face #{origin} not imported: a hairpin wall or its cap has no area within tolerance"));
            }
        }
        if hairpins > 0 {
            notes.push(format!("{hairpins} walls no wider than {} mm left out (an outline running out and back along itself)", self.tol));
        }
        let twins = self.merge_twin_edges()?;
        if twins > 0 {
            notes.push(format!("{twins} edges the file writes twice (two edges on the same vertices and one curve, each used by one face) made one"));
        }
        let paired = self.pair_slit_edges()?;
        if paired > 0 {
            notes.push(format!("{paired} loops of no area written on two coincident edges rewritten to run out and back on one"));
        }
        // A shallow step's floor bounded straight by the edges of the face above it (its walls
        // left out) gets those walls back, before anything is measured on its edges.
        let (walls, highest) = self.rebuild_missing_walls(&mut shells)?;
        if walls > 0 {
            notes.push(format!(
                "{walls} walls of steps up to {highest:.3} mm deep built again (the file bounds each step's floor by the edges of the face above it)"
            ));
        }
        // A face bounded by a slit alone is the whole of its closed surface, closed by its seams
        // (a sphere's frame put on the slit), before anything is measured on the frame or split
        // at its poles.
        self.complete_slits()?;
        // A face on a sphere or torus that is the rest of it round a patch its loop bounds gets
        // the surface's seams, its loop a hole in it.
        let outsides = self.complete_outsides(&shells)?;
        if outsides > 0 {
            notes.push(format!("{outsides} faces on a sphere or torus that are the outside of their loops given the surface's seams"));
        }
        // A torus face's seams where its torus starts, so its (u, v) box is read whole.
        self.seat_torus_seams()?;
        let slits = self.drop_inner_slits()?;
        if slits > 0 {
            notes.push(format!("{slits} slits of no area left out of the faces they lie in"));
        }
        let at_poles = self.split_at_poles()?;
        if at_poles > 0 {
            notes.push(format!("{at_poles} edges split where they pass through a face's pole"));
        }
        // A face past both poles of its surface, wider than half a turn where the faces beside
        // it say so, before its box is measured.
        self.settle_lunes(&shells, kind)?;
        self.reduce_pole_closed_seams()?;
        self.start_splines_clear_of_faces()?;
        let (seams, split_bands) = self.add_seams(&mut shells)?;
        if split_bands > 0 {
            notes.push(format!("{split_bands} faces on a periodic surface with several bands split into one face per band"));
        }
        if seams > 0 {
            notes.push(format!("{seams} seam edges added to faces that wind around their surface"));
        }
        let long = self.split_long_wound_edges()?;
        if long > 0 {
            notes.push(format!("{long} edges of faces that wind round their axis split so each one's pcurve fits in a spline"));
        }
        if self.splines_closed > 0 {
            notes.push(format!(
                "{} spline surfaces whose ends meet within {} mm closed on themselves (their end control lines made one)",
                self.splines_closed, self.tol
            ));
        }
        if self.points_unfolded > 0 {
            notes.push(format!(
                "{} control points of spline curves and surfaces whose polygon turned back on itself by less than {} mm moved to take the turn out",
                self.points_unfolded, self.tol
            ));
        }
        if self.poles_made_exact > 0 {
            notes.push(format!(
                "{} sides of spline surfaces that close to a point within {} mm made exact poles (their control points made one)",
                self.poles_made_exact, self.tol
            ));
        }
        if self.curves_rebuilt > 0 {
            notes.push(format!("{} edges with no curve rebuilt from their faces' intersection", self.curves_rebuilt));
        }
        if self.lines_between_vertices > 0 {
            notes.push(format!("{} line edges whose vertices lie off their LINE read as the segment between them", self.lines_between_vertices));
        }
        if self.straight_splines_between_vertices > 0 {
            notes.push(format!(
                "{} straight B-spline edges whose vertices lie off their curve read as the segment between them",
                self.straight_splines_between_vertices
            ));
        }
        if self.edges_turned > 0 {
            notes.push(format!("{} edges whose vertices lie at the other ends of their intervals turned round", self.edges_turned));
        }
        if !self.anchored_edges.is_empty() {
            notes.push(format!(
                "{} line edges whose LINE is held by points far from them held from their own start instead, so a move of the body rounds them no more than their vertices",
                self.anchored_edges.len()
            ));
        }
        if self.sense_mismatches > 0 {
            notes.push(format!("{} edges run against their same_sense (read by their vertices)", self.sense_mismatches));
        }
        // Round faces whose forms would run past one turn start on a quarter line of their
        // frames, before their edges are labelled on them.
        self.turn_frames()?;
        // Each edge's label and NURBS form: a circle about a revolved face's axis labelled on that
        // face's frame, so its form lies on the face's quarter grid.
        // A circle round a torus face's tube is labelled from its tube start likewise.
        let mut frames: Vec<Vec<brep::Frame>> = vec![Vec::new(); self.edges.len()];
        let mut tori: Vec<Vec<BSurface>> = vec![Vec::new(); self.edges.len()];
        for f in &self.faces {
            let Some(frame) = crate::kernel::form::frame_of(&f.surface) else { continue };
            let torus = matches!(f.surface, BSurface::Torus { .. });
            for l in &f.loops {
                if let Bound::Edges(es) = l {
                    for (e, _) in es {
                        if let Some(slot) = frames.get_mut(*e as usize) {
                            slot.push(frame.clone());
                        }
                        if torus && let Some(slot) = tori.get_mut(*e as usize) {
                            slot.push(f.surface.clone());
                        }
                    }
                }
            }
        }
        for ((edge, fr), tr) in self.edges.iter_mut().zip(&frames).zip(&tori) {
            let (label, interval, form) = crate::kernel::form::edge_on(&edge.curve, edge.interval, fr, tr, self.tol)
                .ok_or_else(|| unsupported("an arc of more than one turn"))?;
            (edge.curve, edge.interval, edge.form) = (label, interval, form);
            if let Some(interval) = edge.circle_ends_on_grid(&self.vertices)
                && let Some(form) = crate::kernel::form::curve(&edge.curve, interval)
            {
                edge.interval = interval;
                edge.form = Some(form);
            }
        }
        // A face between two edges that run alongside each other within the tolerance is left
        // out, where the read's own pcurves take it so, decided before it is made.
        let before: Vec<u64> = self.faces.iter().map(|f| f.origin).collect();
        let lenses = self.collapse_coincident_pairs(&mut shells)?;
        let retained: HashSet<u64> = self.faces.iter().map(|f| f.origin).collect();
        for origin in before {
            if !retained.contains(&origin) {
                notes.push(format!("face #{origin} not imported: its coincident boundary edges were collapsed within tolerance"));
            }
        }
        if lenses > 0 {
            notes.push(format!(
                "{lenses} faces between two edges that lie within {} mm of each other left out, the two edges made one (SMLib's check fails such a face)",
                self.tol
            ));
        }
        // Each face's pcurves; a face whose loops disagree with its same_sense is turned over.
        let mut pcs: Vec<Vec<Vec<Curve2>>> = Vec::with_capacity(self.faces.len());
        let mut face_forms: Vec<Option<BSurface>> = Vec::with_capacity(self.faces.len());
        let mut domains = Vec::with_capacity(self.faces.len());
        let mut turned = vec![false; self.faces.len()];
        let (mut failed, mut first_failure, mut failed_faces) = (0usize, None, Vec::new());
        for fi in 0..self.faces.len() {
            let mut read = self.face_pcurves(fi);
            // A spline face refused while its edges run past its patch is read on the patch
            // continued to them; where that is refused too, it stays as it was.
            if read.is_err()
                && let Some(longer) = self.patch_to_edges(fi)
                && let Some(face) = self.faces.get_mut(fi)
            {
                let given = std::mem::replace(&mut face.surface, longer);
                match self.face_pcurves(fi) {
                    Ok(made) => {
                        self.patches_extended += 1;
                        read = Ok(made);
                    }
                    Err(_) => {
                        if let Some(face) = self.faces.get_mut(fi) {
                            face.surface = given;
                        }
                    }
                }
            }
            match read {
                Ok((pc, domain, flipped, form)) => {
                    face_forms.push(form);
                    if flipped && let Some(t) = turned.get_mut(fi) {
                        *t = true;
                    }
                    pcs.push(pc);
                    domains.push(domain);
                }
                Err(m) => {
                    failed += 1;
                    let origin = self.faces.get(fi).map_or(0, |f| f.origin);
                    if failed_faces.len() < MAX_NAMED_FAILURES {
                        failed_faces.push(format!("face #{origin}"));
                        named.push(origin);
                    }
                    first_failure.get_or_insert_with(|| format!("face #{origin}: {m}"));
                    pcs.push(Vec::new());
                    domains.push([[0.0; 2]; 2]);
                    face_forms.push(None);
                }
            }
        }
        if let Some(first) = first_failure {
            // Every face that failed is named (up to `MAX_NAMED_FAILURES`), the first first.
            let named = if failed > 1 { format!(" ({})", failed_faces.join(", ")) } else { String::new() };
            return Err(format!("pcurves failed on {failed} of {} faces{named}; first: {first}", self.faces.len()));
        }
        if !self.reseamed.is_empty() {
            notes.push(format!("{} closed spline patches started elsewhere, off the face across their seam", self.reseamed.len()));
        }
        if self.patches_extended > 0 {
            notes.push(format!("{} spline patches continued past their knot range to their faces' trims", self.patches_extended));
        }
        if self.inner_loops_turned > 0 {
            notes.push(format!("{} inner loops written the way their outer loop runs turned round", self.inner_loops_turned));
        }
        if self.sides_in_vertices > 0 {
            notes.push(format!(
                "{} sides of spline faces the file wrote as one vertex run along, the vertex's tolerance raised to reach along them",
                self.sides_in_vertices
            ));
        }
        notes.extend(self.raised_edges_note());
        if self.loops_joined > 0 {
            notes.push(format!(
                "{} loops that touch another loop of their face at one vertex (a hole that touches its face's edge) made one loop with it",
                self.loops_joined
            ));
        }
        if let Some((origin, [x, y, z])) = self.loops_left_touching.first() {
            let more = match self.loops_left_touching.len() {
                0 | 1 => String::new(),
                n => format!(", and {} more faces", n - 1),
            };
            notes.push(format!(
                "face #{origin}: its loops touch at ({x}, {y}, {z}) mm and are left as written{more}: they make no single loop through that point (three or more of their edges' ends meet there, or the loops touch at another point as well). A face whose loops share a vertex fails the body's check, so features on the body are refused until the loops are moved apart in the source model"
            ));
        }
        let flipped = turned.iter().filter(|t| **t).count();
        if flipped > 0 {
            notes.push(format!("{flipped} faces turned over: their loops disagree with their same_sense"));
        }
        let mut shells: Vec<Vec<(u32, bool)>> = shells
            .into_iter()
            .map(|s| s.into_iter().map(|(f, fwd)| (f, if turned.get(f as usize).copied().unwrap_or(false) { !fwd } else { fwd })).collect())
            .collect();

        // Regions: which shells are closed (every edge used at least twice among its faces).
        let closed: Vec<bool> = shells.iter().map(|s| self.closed(s)).collect();
        let kind = match kind {
            Kind::General if closed.len() > 1 && closed.iter().all(|c| *c) => Kind::Voids,
            Kind::General => Kind::Model,
            k => k,
        };
        // A closed solid's edge sides must cancel. Local loop normalization alone can
        // preserve an exporter's inconsistent shell sides (#17149).
        let mut reoriented = false;
        if matches!(kind, Kind::Solid | Kind::Voids) {
            for (shell, closed) in shells.iter_mut().zip(&closed) {
                if *closed {
                    reoriented |= self.orient_shell(shell)?;
                }
            }
        }
        let mut regions = vec![Region { shells: Vec::new(), void: false }];
        match kind {
            Kind::Solid | Kind::Voids => {
                if let Some(k) = closed.iter().position(|c| !c) {
                    return Err(format!("{} shell is not closed", if k == 0 { "the outer" } else { "a void" }));
                }
                if let Some(r) = regions.first_mut() {
                    r.shells.push(0);
                }
                regions.push(Region { shells: (0..index(shells.len())?).collect(), void: false });
                for v in 1..shells.len() {
                    regions.push(Region { shells: vec![index(v)?], void: true });
                }
            }
            Kind::Open { voids, outer } => {
                if let Some(r) = regions.first_mut() {
                    r.shells = (0..index(shells.len())?).collect();
                }
                // A closed shell bounds two regions: the cavity inside a void still whole, or
                // the inside of an outer shell or a model's shell still whole.
                for (k, c) in closed.iter().enumerate() {
                    if *c {
                        regions.push(Region { shells: vec![index(k)?], void: voids && (k > 0 || !outer) });
                    }
                }
            }
            Kind::Surface => {
                if let Some(r) = regions.first_mut() {
                    r.shells = (0..index(shells.len())?).collect();
                }
                for (k, c) in closed.iter().enumerate() {
                    if *c {
                        regions.push(Region { shells: vec![index(k)?], void: true });
                    }
                }
            }
            Kind::Model | Kind::General => {
                if let Some(r) = regions.first_mut() {
                    r.shells = (0..index(shells.len())?).collect();
                }
                for (k, c) in closed.iter().enumerate() {
                    if *c {
                        regions.push(Region { shells: vec![index(k)?], void: false });
                    }
                }
            }
        }
        let sheet = matches!(kind, Kind::Open { .. } | Kind::Surface) || !closed.iter().any(|c| *c);

        // Canonical order: faces walking regions → shells → oriented faces.
        let nf = self.faces.len();
        let mut face_new = vec![u32::MAX; nf];
        let mut face_order = Vec::with_capacity(nf);
        let mut direction = vec![true; nf];
        let mut seen_shell = vec![false; shells.len()];
        for r in &regions {
            for &s in &r.shells {
                let Some(seen) = seen_shell.get_mut(s as usize) else { continue };
                if std::mem::replace(seen, true) {
                    continue;
                }
                for &(f, fwd) in shells.get(s as usize).into_iter().flatten() {
                    let slot = face_new.get_mut(f as usize).ok_or("face reference")?;
                    if *slot == u32::MAX {
                        *slot = index(face_order.len())?;
                        face_order.push(f);
                        if let Some(d) = direction.get_mut(f as usize) {
                            *d = fwd;
                        }
                    }
                }
            }
        }
        // Edges walking faces → loops (outer first) → oriented edges, backwards in a face whose
        // first side is reversed; their uses in that order.
        let outer_first: Vec<Vec<usize>> = (0..nf).map(|f| self.loop_order(f)).collect();
        let mut edge_new = vec![u32::MAX; self.edges.len()];
        let mut edge_order = Vec::with_capacity(self.edges.len());
        let mut uses: Vec<Vec<EdgeUseRef>> = vec![Vec::new(); self.edges.len()];
        for (fnew, &f) in face_order.iter().enumerate() {
            let face = self.faces.get(f as usize).ok_or("face reference")?;
            let forward = direction.get(f as usize).copied().unwrap_or(true);
            for (lnew, &l) in outer_first.get(f as usize).into_iter().flatten().enumerate() {
                let Some(Bound::Edges(es)) = face.loops.get(l) else { continue };
                let n = es.len();
                for k in 0..n {
                    let p = if forward { k } else { n - 1 - k };
                    let &(e, fwd) = es.get(p).ok_or("edge reference")?;
                    let slot = edge_new.get_mut(e as usize).ok_or("edge reference")?;
                    if *slot == u32::MAX {
                        *slot = index(edge_order.len())?;
                        edge_order.push(e);
                    }
                    let at = EdgeUseRef { face: index(fnew)?, r#loop: index(lnew)?, position: index(p)?, upper: !fwd };
                    uses.get_mut(e as usize).ok_or("edge reference")?.push(at);
                }
            }
        }
        // Vertices walking edges (start, end), then vertex loops.
        let mut vertex_new = vec![u32::MAX; self.vertices.len()];
        let mut vertex_order = Vec::with_capacity(self.vertices.len());
        let mut visit = |v: u32, vertex_new: &mut Vec<u32>| -> R<u32> {
            let slot = vertex_new.get_mut(v as usize).ok_or("vertex reference")?;
            if *slot == u32::MAX {
                *slot = index(vertex_order.len())?;
                vertex_order.push(v);
            }
            Ok(*slot)
        };
        for &e in &edge_order {
            let edge = self.edges.get(e as usize).ok_or("edge reference")?;
            for v in edge.vertices {
                visit(v, &mut vertex_new)?;
            }
        }
        for &f in &face_order {
            for &l in outer_first.get(f as usize).into_iter().flatten() {
                if let Some(Bound::Vertex(v)) = self.faces.get(f as usize).and_then(|x| x.loops.get(l)) {
                    visit(*v, &mut vertex_new)?;
                }
            }
        }
        let vmap = |v: u32| vertex_new.get(v as usize).copied().filter(|x| *x != u32::MAX).ok_or("vertex reference".to_string());
        let emap = |e: u32| edge_new.get(e as usize).copied().filter(|x| *x != u32::MAX).ok_or("edge reference".to_string());
        let fmap = |f: u32| face_new.get(f as usize).copied().filter(|x| *x != u32::MAX).ok_or("face reference".to_string());
        let mut turned_faces = Vec::with_capacity(flipped);
        for (f, t) in turned.iter().enumerate() {
            if *t {
                turned_faces.push(fmap(index(f)?)?);
            }
        }
        turned_faces.sort_unstable();

        // Vertex loops: their vertex's distance from the surface is its tolerance.
        for &f in &face_order {
            let Some(face) = self.faces.get(f as usize) else { continue };
            let surface = SurfaceEval::new(&face.surface).map_err(|m| m.to_string())?;
            for l in &face.loops {
                if let Bound::Vertex(v) = l
                    && let Some(x) = self.vertices.get_mut(*v as usize)
                {
                    let p = v3(x.point);
                    let gap = surface.project(p, None, f64::INFINITY).and_then(|q| surface.point(q)).map_or(f64::INFINITY, |s| s.dist(p));
                    if !(gap <= MAX_TOLERANCE) {
                        return Err(format!("face #{}: a vertex loop's vertex lies {gap} mm off its surface", face.origin));
                    }
                    x.tolerance = x.tolerance.max(vertex_cover(gap, self.stated));
                }
            }
        }

        let mut vertices = Vec::with_capacity(vertex_order.len());
        for &v in &vertex_order {
            vertices.push(self.vertices.get(v as usize).cloned().ok_or("vertex reference")?);
        }
        let mut edges = Vec::with_capacity(edge_order.len());
        let mut edge_origin = Vec::new();
        for &e in &edge_order {
            let edge = self.edges.get(e as usize).ok_or("edge reference")?;
            edge_origin.push(edge.origin);
            let (nurbs, interval) = match &edge.form {
                Some((c, i)) => (Some(c.clone()), *i),
                None => (None, edge.interval),
            };
            edges.push(Edge {
                nurbs,
                curve: edge.curve.clone(),
                interval,
                vertices: [vmap(edge.vertices[0])?, vmap(edge.vertices[1])?],
                tolerance: edge.tolerance,
                uses: uses.get(e as usize).cloned().unwrap_or_default(),
            });
        }
        let mut faces = Vec::with_capacity(face_order.len());
        let mut face_origin = Vec::with_capacity(face_order.len());
        for &f in &face_order {
            let face = self.faces.get(f as usize).ok_or("face reference")?;
            face_origin.push(face.origin);
            let pc = pcs.get(f as usize).ok_or("face reference")?;
            let mut loops = Vec::with_capacity(face.loops.len());
            let mut edge_loop = 0;
            // pcurves come in the face's edge-loop order; loops go out outer first.
            let mut fitted: Vec<Option<&Vec<Curve2>>> = Vec::with_capacity(face.loops.len());
            for l in &face.loops {
                fitted.push(match l {
                    Bound::Edges(_) => {
                        edge_loop += 1;
                        pc.get(edge_loop - 1)
                    }
                    Bound::Vertex(_) => None,
                });
            }
            for &l in outer_first.get(f as usize).into_iter().flatten() {
                match face.loops.get(l) {
                    Some(Bound::Edges(es)) => {
                        let curves = fitted.get(l).copied().flatten().ok_or("pcurves")?;
                        let mut out = Vec::with_capacity(es.len());
                        for (&(e, forward), c) in es.iter().zip(curves) {
                            out.push(OrientedEdge { edge: emap(e)?, forward, pcurve: c.clone() });
                        }
                        loops.push(Loop::Edges { edges: out });
                    }
                    Some(Bound::Vertex(v)) => loops.push(Loop::Vertex { vertex: vmap(*v)? }),
                    None => return Err("loop reference".into()),
                }
            }
            let domain = *domains.get(f as usize).ok_or("face reference")?;
            let nurbs = face_forms.get(f as usize).cloned().flatten();
            faces.push(Face { nurbs, surface: face.surface.clone(), domain, loops });
        }
        let mut out_shells = Vec::with_capacity(shells.len());
        for s in &shells {
            let mut faces = Vec::with_capacity(s.len());
            for &(f, forward) in s {
                faces.push(OrientedFace { face: fmap(f)?, forward });
            }
            out_shells.push(Shell::Faces { faces, wires: Vec::new() });
        }
        // The file lists faces, not their radial order. At an edge more than two
        // faces use, order their inward directions on the actual shared segment.
        // Keep two-use edges in their existing order, including periodic seams.
        for edge in &mut edges {
            if edge.uses.len() <= 2 {
                continue;
            }
            let radial_faces = edge
                .uses
                .iter()
                .map(|u| {
                    let face = faces.get(u.face as usize).ok_or("radial face reference")?;
                    let Some(Loop::Edges { edges }) = face.loops.get(u.r#loop as usize) else {
                        return Err("radial loop reference");
                    };
                    let oriented = edges.get(u.position as usize).ok_or("radial edge use reference")?;
                    Ok((face.parameters(), &oriented.pcurve, oriented.forward))
                })
                .collect::<Result<Vec<_>, &str>>()?;
            let order = crate::kernel::radial_order(edge.parameters(), edge.interval, &radial_faces)?;
            edge.uses = order.into_iter().map(|i| edge.uses.get(i).copied().ok_or("radial edge use reference")).collect::<Result<Vec<_>, &str>>()?;
        }
        let mut brep = Brep { version: brep::VERSION, tolerance: self.tol, regions, shells: out_shells, faces, edges, vertices };
        let mut flipped_shells = false;
        let mut sides_known = false;
        if reoriented {
            // Parity fixes relative sides only. Every shell's absolute side is then certified,
            // including a cavity's: the traversal's starting face may itself be reversed, and a
            // repaired shell is not settled by the volume estimate (import-assembly.md, stage 13).
            for shell in 0..brep.shells.len() {
                let cavity = kind == Kind::Voids && shell > 0;
                let positive = crate::kernel::shell_volume_positive(&brep, shell)?;
                if positive == cavity {
                    let Some(Shell::Faces { faces, .. }) = brep.shells.get_mut(shell) else { return Err("shell reference".into()) };
                    for side in faces {
                        side.forward = !side.forward;
                    }
                    flipped_shells = true;
                }
            }
            sides_known = true;
        } else if matches!(kind, Kind::Solid | Kind::Voids) {
            // The outer shell faces out (encloses positive volume) even where the file writes it
            // consistently: an inside-out solid (#21738) is turned outward. A void's faces face
            // into the cavity, out of the material: it encloses volume of the opposite sign to
            // the outer shell's. The ORIENTED_CLOSED_SHELL flag alone doesn't say so: some
            // exporters write .F. over a shell already facing into the cavity (#3730), SolidCraft
            // .T.; read by the flag, such a void added its cavity's volume to the solid's.
            // Each shell's side is settled by the kernel's translation-invariant volume estimate
            // where it supports the side the shell's place gives it, and by its interval enclosure
            // otherwise, instead of world-origin `face_flux` quadrature (#23913). A shell whose
            // sign cannot be certified is left as read, and with it the body where the outer
            // shell's is not.
            sides_known = true;
            for shell in 0..brep.shells.len() {
                let cavity = shell > 0;
                // A solid without voids already has consistent sides. Checking whether it
                // faces outward is optional: an estimate that agrees with the file keeps its
                // sides, and only a certified negative sign, within a capped enclosure even for
                // small nets, turns it (#24948).
                let sign = if kind == Kind::Solid {
                    crate::kernel::solid_faces_out(&brep, shell)
                } else {
                    crate::kernel::shell_volume_positive_at_its_place(&brep, shell, cavity)
                };
                let Ok(positive) = sign else {
                    sides_known = false;
                    if cavity {
                        continue;
                    }
                    break;
                };
                if positive == cavity {
                    let Some(Shell::Faces { faces, .. }) = brep.shells.get_mut(shell) else { return Err("shell reference".into()) };
                    for side in faces {
                        side.forward = !side.forward;
                    }
                    flipped_shells = true;
                    if !cavity {
                        notes.push("solid turned outward: its shells faced inward".to_string());
                    }
                }
            }
        }
        if reoriented || flipped_shells {
            // Face order is unchanged; shell sides also determine the edge/vertex walk.
            let part = brep.canonical().map_err(|e| e.to_string())?;
            edge_origin = part.edges.iter().map(|&e| edge_origin.get(e as usize).copied().ok_or("edge reference")).collect::<Result<_, _>>()?;
            brep = part.brep;
        }
        // Trim construction returns a continuous lift on a periodic surface. Only now, with
        // the whole body mutable, can its crossed cuts become edges and its trim pieces be
        // moved into the base period. An internal seam used on both sides is replaced rather
        // than retained as a boundary that would divide the same material into sliver faces.
        seat_seam_trims(&mut brep);
        let (completion, skipped) = match pcurve::complete_periodic_seams_noted(&brep) {
            Ok((completion, None)) => (completion, None),
            // The completion failed, or was made and failed the import's checks. A face whose
            // trims lie past its closed spline surface's range is then put on the same surface
            // started elsewhere, off the face ([`start_patches_off_faces`]), which leaves it
            // nothing to complete; that body is taken where it needs no completion or its
            // completion is used. Otherwise the first answer stands.
            first => {
                let mut started = brep.clone();
                let moved = start_patches_off_faces(&mut started);
                match (moved > 0).then(|| pcurve::complete_periodic_seams_noted(&started)) {
                    Some(Ok((completion, None))) => {
                        brep = started;
                        notes.push(format!("{moved} closed spline patches started elsewhere, off the face across their seam"));
                        (completion, None)
                    }
                    _ => first.map_err(|e| e.to_string())?,
                }
            }
        };
        if let Some(why) = skipped {
            // A face kept with a trim wholly past its closed surface's range (lifted a period
            // round) is measured on the surface's continuation past its range, not on the
            // surface: refused, the face named, rather than kept as a closed body of the wrong
            // volume.
            if let Some(f) = face_with_trim_past_range(&brep) {
                if let Some(o) = face_origin.get(f) {
                    named.push(*o);
                }
                return Err(format!(
                    "the seams of faces on closed surfaces were not completed ({why}), and a trim of face {f} lies wholly past its surface's range"
                ));
            }
            // The body keeps its imported trims, which passed every check; say so rather than
            // leave a reader to find that its round faces were not tidied along their seams.
            notes.push(format!("the seams of faces on closed surfaces were not completed, the body keeps its imported trims ({why})"));
        }
        if let Some((mut completed, from)) = completion {
            // The completion raises a vertex to several times its gap, past what a record may
            // carry. The most it may carry covers every gap up to [`MAX_TOLERANCE`]; the record
            // check below names a larger one.
            let raised = completed.vertices.iter_mut().map(|v| &mut v.tolerance).chain(completed.edges.iter_mut().map(|e| &mut e.tolerance));
            for tolerance in raised {
                *tolerance = tolerance.min(MAX_TOLERANCE);
            }
            face_origin = from
                .iter()
                .map(|&i| face_origin.get(i).copied().ok_or_else(|| pcurve::PeriodicSeamError::InputFaceLost(i).to_string()))
                .collect::<R<Vec<_>>>()?;
            turned_faces =
                from.iter().enumerate().filter(|(_, i)| turned_faces.contains(&(**i as u32))).map(|(i, _)| index(i)).collect::<R<Vec<_>>>()?;
            brep = completed;
            edge_origin = Vec::new();
        }
        solidcore_ops::record_check::validate_file(&brep, self.source_bytes)
            .map_err(|e| if e.contains("the file is valid but too large") { e } else { format!("the record is invalid: {e}") })?;
        cover_use_ends(&mut brep, self.stated);
        // A disagreement on a face names the file's face too, so a reader can leave it out.
        solidcore_ops::record_check::agreement(&brep).map_err(|e| {
            use solidcore_ops::record_check::Record;
            if let Record::Face(f) | Record::Use { face: f, .. } | Record::VertexLoop { face: f, .. } | Record::Loop { face: f, .. } = e.record
                && let Some(o) = face_origin.get(f as usize)
            {
                named.push(*o);
                if matches!(e.problem, solidcore_ops::record_check::Problem::Empty { .. }) {
                    empty.push(*o);
                }
            }
            disagreement(&e, &face_origin)
        })?;
        let enclosing_shell_first = kind == Kind::Voids && sides_known && brep.shells.len() > 1;
        Ok(Solid { item, name, product: None, brep, face_origin, edge_origin, sheet, notes, turned: turned_faces, enclosing_shell_first })
    }

    /// Leaves out the voids of a solid with voids that enclose no volume: a shell after the first
    /// whose faces are all planar and all lie in one plane, a flat sheet written on both sides (as
    /// mesh converters write a cavity of no thickness). It bounds no material, and its faces,
    /// coincident two by two round the edges they share, have no radial order there: the body
    /// was refused for want of one (#15018). The number left out.
    fn drop_flat_voids(&self, shells: &mut Vec<Vec<(u32, bool)>>, kind: Kind) -> R<usize> {
        if kind != Kind::Voids || shells.len() < 2 {
            return Ok(0);
        }
        let mut flat = Vec::new();
        for (s, shell) in shells.iter().enumerate() {
            flat.push(s > 0 && self.is_flat_shell(shell)?);
        }
        let dropped = flat.iter().filter(|&&f| f).count();
        if dropped > 0 {
            let all = std::mem::take(shells);
            *shells = all.into_iter().zip(flat).filter_map(|(shell, f)| (!f).then_some(shell)).collect();
        }
        Ok(dropped)
    }

    /// Whether every face of `shell` is planar and every point of its edges and vertex loops lies
    /// within the tolerance of the first face's plane. A planar face whose boundary lies in that
    /// plane lies in it, so the shell encloses no volume.
    fn is_flat_shell(&self, shell: &[(u32, bool)]) -> R<bool> {
        let Some(&(first, _)) = shell.first() else { return Ok(false) };
        let face = self.faces.get(first as usize).ok_or("face reference")?;
        let Some((origin, normal)) = plane_frame(&face.surface) else { return Ok(false) };
        let off = |p: Vec3| (p - origin).dot(normal).abs() > self.tol;
        for &(f, _) in shell {
            let face = self.faces.get(f as usize).ok_or("face reference")?;
            if plane_frame(&face.surface).is_none() {
                return Ok(false);
            }
            for bound in &face.loops {
                match bound {
                    Bound::Vertex(v) => {
                        if off(v3(self.point(*v)?)) {
                            return Ok(false);
                        }
                    }
                    Bound::Edges(es) => {
                        for &(e, _) in es {
                            let edge = self.edges.get(e as usize).ok_or("edge reference")?;
                            let c = CurveEval::new(&edge.curve).map_err(|m| m.to_string())?;
                            let [lo, hi] = edge.interval;
                            for k in 0..=8 {
                                let p = c.point(lo + (hi - lo) * f64::from(k) / 8.0).ok_or("edge point")?;
                                if off(p) {
                                    return Ok(false);
                                }
                            }
                        }
                    }
                }
            }
        }
        Ok(true)
    }

    /// Leaves out each face that is no wider than the tolerance: one loop whose two open edges
    /// are the same curve record over the same interval between the same two vertices (its two
    /// sides one line), its other edges closed edges whose curves stay within the tolerance of
    /// their vertex. Such a face is a wall an outline makes where it runs out and back along
    /// itself (a hairpin some exporters write, tangency-labs/solidcore#3292's [T-24]); kept, its
    /// two sides are coincident edges of one face (`SmFace` tests #33 and #34) and the body
    /// fails the check before any operation. Left out, its closed edges (points at the
    /// tolerance) drop out of the faces beside it (a face they alone bound, the wall's cap, goes
    /// too), and its two sides, each now used by one face, are one edge
    /// ([`Self::merge_twin_edges`]). Faces are renumbered in `shells`. Returns how many walls were
    /// left out.
    ///
    /// [T-24]: https://tickets.solidcraft.io/t/24
    fn drop_hairpin_faces(&mut self, shells: &mut [Vec<(u32, bool)>]) -> R<usize> {
        let mut gone: Vec<usize> = Vec::new();
        let mut points: HashSet<u32> = HashSet::new();
        for (fi, face) in self.faces.iter().enumerate() {
            let [Bound::Edges(es)] = face.loops.as_slice() else { continue };
            let (mut open, mut closed): (Vec<u32>, Vec<u32>) = (Vec::new(), Vec::new());
            for &(e, _) in es {
                let edge = self.edges.get(e as usize).ok_or("edge reference")?;
                let [a, b] = edge.vertices;
                if a == b { closed.push(e) } else { open.push(e) }
            }
            let [x, y] = open.as_slice() else { continue };
            let (ex, ey) = (self.edges.get(*x as usize).ok_or("edge reference")?, self.edges.get(*y as usize).ok_or("edge reference")?);
            let same_ends = {
                let ([a, b], [c, d]) = (ex.vertices, ey.vertices);
                (a == c && b == d) || (a == d && b == c)
            };
            if x == y || !same_ends || ex.curve != ey.curve || ex.interval != ey.interval {
                continue;
            }
            let mut narrow = true;
            for &e in &closed {
                let edge = self.edges.get(e as usize).ok_or("edge reference")?;
                let at = v3(self.point(edge.vertices[0])?);
                let c = CurveEval::new(&edge.curve).map_err(|m| m.to_string())?;
                let [lo, hi] = edge.interval;
                for k in 0..=32 {
                    let p = c.point(lo + (hi - lo) * f64::from(k) / 32.0).ok_or("edge point")?;
                    if !(p.dist(at) <= self.tol) {
                        narrow = false;
                    }
                }
            }
            if narrow {
                gone.push(fi);
                points.extend(closed);
            }
        }
        if gone.is_empty() {
            return Ok(0);
        }
        let walls = gone.len();
        // A face bounded by those closed edges alone (the wall's cap, inside the outline's
        // excursion) is no wider than the tolerance either: it goes too.
        for (fi, face) in self.faces.iter().enumerate() {
            let edge_loops: Vec<&Vec<(u32, bool)>> = face
                .loops
                .iter()
                .filter_map(|l| match l {
                    Bound::Edges(es) => Some(es),
                    Bound::Vertex(_) => None,
                })
                .collect();
            if !gone.contains(&fi) && !edge_loops.is_empty() && edge_loops.iter().all(|es| es.iter().all(|(e, _)| points.contains(e))) {
                gone.push(fi);
            }
        }
        // The closed edges out of every other loop. A hole of nothing else (the outline's
        // excursion seen from the face it runs into) goes with them; an outer loop of nothing
        // else keeps its face whole.
        for (fi, face) in self.faces.iter_mut().enumerate() {
            if gone.contains(&fi) {
                continue;
            }
            let outer = face.outer.unwrap_or(0);
            let mut kept = Vec::new();
            let mut new_outer = None;
            for (k, mut l) in std::mem::take(&mut face.loops).into_iter().enumerate() {
                if let Bound::Edges(es) = &mut l {
                    if es.iter().all(|(e, _)| points.contains(e)) {
                        if k != outer {
                            continue;
                        }
                    } else {
                        es.retain(|(e, _)| !points.contains(e));
                    }
                }
                if k == outer && face.outer.is_some() {
                    new_outer = Some(kept.len());
                }
                kept.push(l);
            }
            face.loops = kept;
            if face.outer.is_some() {
                face.outer = new_outer;
            }
        }
        // The faces out, the rest renumbered in the shells.
        let mut new_index: Vec<Option<u32>> = Vec::new();
        let mut next = 0u32;
        for fi in 0..self.faces.len() {
            if gone.contains(&fi) {
                new_index.push(None);
            } else {
                new_index.push(Some(next));
                next += 1;
            }
        }
        let mut k = 0usize;
        self.faces.retain(|_| {
            let keep = !gone.contains(&k);
            k += 1;
            keep
        });
        for shell in shells.iter_mut() {
            shell.retain_mut(|(f, _)| match new_index.get(*f as usize).copied().flatten() {
                Some(n) => {
                    *f = n;
                    true
                }
                None => false,
            });
        }
        Ok(walls)
    }

    /// Edges the file writes twice: two EDGE_CURVEs on the same two vertices and the same curve
    /// record over the same interval (equal, not near), each used by one face of the solid. The
    /// faces share one boundary, so they share one edge: the second is the first, run the way its vertices run against the first's. An edge used more than once, or one whose
    /// twin is another curve, is left as the file has it. Returns how many.
    fn merge_twin_edges(&mut self) -> R<usize> {
        let mut uses: HashMap<u32, usize> = HashMap::new();
        for face in &self.faces {
            for l in &face.loops {
                if let Bound::Edges(es) = l {
                    for (e, _) in es {
                        *uses.entry(*e).or_default() += 1;
                    }
                }
            }
        }
        let mut by_vertices: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
        for (&e, &n) in &uses {
            let edge = self.edges.get(e as usize).ok_or("edge reference")?;
            let [a, b] = edge.vertices;
            if n == 1 && a != b {
                by_vertices.entry((a.min(b), a.max(b))).or_default().push(e);
            }
        }
        let mut pairs: Vec<(u32, u32)> =
            by_vertices.into_values().filter_map(|mut v| if let [a, b] = v.as_mut_slice() { Some((*a.min(b), *a.max(b))) } else { None }).collect();
        pairs.sort_unstable();
        // Each edge is in at most one pair, so no redirect meets another: all are applied in one pass.
        let mut redirect: HashMap<u32, (u32, bool)> = HashMap::new();
        for (a, b) in pairs {
            let (ea, eb) = (self.edges.get(a as usize).ok_or("edge reference")?, self.edges.get(b as usize).ok_or("edge reference")?);
            let against = ea.vertices[0] != eb.vertices[0];
            // Only the same curve record over the same interval: the two edges then coincide
            // exactly, and nothing is decided by how near two different curves come.
            if ea.curve != eb.curve || ea.interval != eb.interval {
                continue;
            }
            redirect.insert(b, (a, against));
        }
        for face in &mut self.faces {
            for l in &mut face.loops {
                if let Bound::Edges(es) = l {
                    for u in es.iter_mut() {
                        if let Some(&(a, against)) = redirect.get(&u.0) {
                            *u = (a, u.1 != against);
                        }
                    }
                }
            }
        }
        Ok(redirect.len())
    }

    /// A loop that walks a line, or lines that branch like a tree, out and back, where the way out
    /// is on one edge and the way back on another of the same vertices, curve record and interval
    /// (a bore or a cavity that touches a flat face along a line writes the loop so), and each of
    /// the two edges is also used by exactly one other face. The loop is a slit of no area, so it
    /// is rewritten to use one edge of each two twice, and the other faces then share the other
    /// edge: the pairing a file that writes the slit as one edge has. Without this the loop is not
    /// seen as a slit and the shell reads as contradictory. The line may be in several pieces, each
    /// with two edges of its own (#37222); a piece may also be one edge walked both ways.
    /// Returns how many loops were rewritten.
    fn pair_slit_edges(&mut self) -> R<usize> {
        let mut uses: HashMap<u32, Vec<(usize, usize, usize)>> = HashMap::new();
        for (fi, face) in self.faces.iter().enumerate() {
            for (li, l) in face.loops.iter().enumerate() {
                if let Bound::Edges(es) = l {
                    for (pos, (e, _)) in es.iter().enumerate() {
                        uses.entry(*e).or_default().push((fi, li, pos));
                    }
                }
            }
        }
        let mut work: Vec<SlitTwins> = Vec::new();
        let mut touched: HashSet<u32> = HashSet::new();
        let mut count = 0;
        for (fi, face) in self.faces.iter().enumerate() {
            for (li, l) in face.loops.iter().enumerate() {
                let Bound::Edges(es) = l else { continue };
                let Some(pairs) = self.slit_twins(es)? else { continue };
                let mut found = Vec::new();
                for (at, x, y, against) in pairs {
                    let (Some(ux), Some(uy)) = (uses.get(&x), uses.get(&y)) else { break };
                    if ux.len() != 2 || uy.len() != 2 || touched.contains(&x) || touched.contains(&y) {
                        break;
                    }
                    // Each edge's other use is a different face's, and not this loop's twin.
                    let other = |u: &Vec<(usize, usize, usize)>| u.iter().find(|&&(f, l, _)| !(f == fi && l == li)).copied();
                    let (Some(ox), Some(oy)) = (other(ux), other(uy)) else { break };
                    if ox.0 == fi || oy.0 == fi || ox.0 == oy.0 {
                        break;
                    }
                    found.push(SlitTwins { at: (fi, li, at), other: oy, x, y, against });
                }
                // All of the loop's pieces or none: half a slit is no slit.
                if found.len().saturating_mul(2) != es.len().saturating_sub(walked_twice(es)) {
                    continue;
                }
                touched.extend(found.iter().flat_map(|t| [t.x, t.y]));
                work.extend(found);
                count += 1;
            }
        }
        for SlitTwins { at, other, x, y, against } in work {
            // The other face that used y now uses x, run the way its vertices run against x's, and
            // this loop's use of x becomes a use of y, so the loop is y out and y back.
            for ((fi, li, pos), edge) in [(other, x), (at, y)] {
                let face = self.faces.get_mut(fi).ok_or("face reference")?;
                if let Some(Bound::Edges(es)) = face.loops.get_mut(li)
                    && let Some(u) = es.get_mut(pos)
                {
                    *u = (edge, u.1 != against);
                }
            }
        }
        Ok(count)
    }

    /// The pairs of edges the loop `es` runs out on one and back on the other of (the place of the
    /// first in the loop, the two edges, whether the second runs against the first), where the loop
    /// with each pair made one edge walks a tree out and back ([`Self::walks_a_tree`]); `None`
    /// where it has no such pair or is another loop.
    fn slit_twins(&self, es: &[(u32, bool)]) -> R<Option<Vec<(usize, u32, u32, bool)>>> {
        let mut between: HashMap<[u32; 2], Vec<usize>> = HashMap::new();
        for (at, (e, _)) in es.iter().enumerate() {
            let [a, b] = self.edges.get(*e as usize).ok_or("edge reference")?.vertices;
            between.entry([a.min(b), a.max(b)]).or_default().push(at);
        }
        let mut pairs = Vec::new();
        let mut one = es.to_vec();
        for (ends, ats) in between {
            let [i, j] = ats.as_slice() else { return Ok(None) };
            let (Some(&(x, dx)), Some(&(y, dy))) = (es.get(*i), es.get(*j)) else { return Ok(None) };
            if x == y {
                continue;
            }
            let (ex, ey) = (self.edges.get(x as usize).ok_or("edge reference")?, self.edges.get(y as usize).ok_or("edge reference")?);
            let against = ex.vertices[0] != ey.vertices[0];
            // Only the same curve record over the same interval: the two edges then coincide
            // exactly. Out along one, back along the other: the two uses run against each other
            // on the line.
            if ends[0] == ends[1] || ex.curve != ey.curve || ex.interval != ey.interval || (dx == dy) != against {
                return Ok(None);
            }
            if let Some(u) = one.get_mut(*j) {
                *u = (x, dy != against);
            }
            pairs.push((*i, x, y, against));
        }
        pairs.sort_unstable();
        Ok((!pairs.is_empty() && self.walks_a_tree(&one)?).then_some(pairs))
    }

    /// Orient a closed manifold shell by exact shared-edge parity. Across an edge,
    /// the two physical traversals oppose: equal directions require opposite flips.
    /// An already coherent shell keeps its sides, including a nonmanifold shell and one whose
    /// line where four faces meet is written as two edges paired either way; an inconsistent
    /// nonmanifold or disconnected shell has no supported repair.
    fn orient_shell(&self, shell: &mut [(u32, bool)]) -> R<bool> {
        let mut uses: BTreeMap<u32, Vec<(usize, bool)>> = BTreeMap::new();
        for (side, &(f, forward)) in shell.iter().enumerate() {
            let face = self.faces.get(f as usize).ok_or("face reference")?;
            for bound in &face.loops {
                if let Bound::Edges(edges) = bound {
                    for &(edge, along) in edges {
                        uses.entry(edge).or_default().push((side, along == forward));
                    }
                }
            }
        }
        // An edge the file writes twice where four faces meet along one line (two edges on the
        // same vertices, interval and curve, each used by two of them) counts as one edge: the
        // file may pair the faces across the twins either way, and the sides are coherent where
        // the line's uses cancel.
        let mut twins: HashMap<[u32; 2], Vec<u32>> = HashMap::new();
        let mut pooled: BTreeMap<u32, (usize, usize)> = BTreeMap::new();
        for (&e, sides) in &uses {
            let edge = self.edges.get(e as usize).ok_or("edge reference")?;
            let same = twins.entry(edge.vertices).or_default();
            let twin =
                same.iter().copied().find(|t| self.edges.get(*t as usize).is_some_and(|t| t.interval == edge.interval && t.curve == edge.curve));
            let key = twin.unwrap_or_else(|| {
                same.push(e);
                e
            });
            let along = sides.iter().filter(|(_, forward)| *forward).count();
            let count = pooled.entry(key).or_default();
            *count = (count.0 + along, count.1 + sides.len().saturating_sub(along));
        }
        if pooled.values().all(|(along, against)| along == against) {
            return Ok(false);
        }
        let mut adjacent: BTreeMap<usize, Vec<(usize, bool)>> = BTreeMap::new();
        for sides in uses.values() {
            let [(a, along_a), (b, along_b)] = sides.as_slice() else {
                return Err(unsupported("orienting an inconsistent shell with a nonmanifold edge"));
            };
            let opposite = along_a == along_b;
            adjacent.entry(*a).or_default().push((*b, opposite));
            adjacent.entry(*b).or_default().push((*a, opposite));
        }
        let mut flips = BTreeMap::new();
        let mut started = false;
        for seed in 0..shell.len() {
            if flips.contains_key(&seed) {
                continue;
            }
            if started {
                return Err(unsupported("orienting an inconsistent shell with disconnected faces"));
            }
            started = true;
            let mut pending = vec![(seed, false)];
            while let Some((side, flip)) = pending.pop() {
                if let Some(&known) = flips.get(&side) {
                    if known != flip {
                        return Err(unsupported("a shell with contradictory edge orientations"));
                    }
                    continue;
                }
                flips.insert(side, flip);
                for &(next, opposite) in adjacent.get(&side).into_iter().flatten() {
                    pending.push((next, flip != opposite));
                }
            }
        }
        for (side, (_, forward)) in shell.iter_mut().enumerate() {
            let flip = flips.get(&side).ok_or("face side reference")?;
            *forward ^= *flip;
        }
        Ok(true)
    }

    /// Every edge of the shell's faces used at least twice among them.
    fn closed(&self, shell: &[(u32, bool)]) -> bool {
        let mut count: HashMap<u32, u32> = HashMap::new();
        for &(f, _) in shell {
            for l in self.faces.get(f as usize).map(|f| f.loops.as_slice()).unwrap_or(&[]) {
                if let Bound::Edges(es) = l {
                    for (e, _) in es {
                        *count.entry(*e).or_default() += 1;
                    }
                }
            }
        }
        count.values().all(|n| *n >= 2)
    }

    /// The face's loops, outer first (the rest in the file's order).
    fn loop_order(&self, f: usize) -> Vec<usize> {
        let Some(face) = self.faces.get(f) else { return Vec::new() };
        let outer = face.outer.unwrap_or(0);
        std::iter::once(outer).chain((0..face.loops.len()).filter(|l| *l != outer)).collect()
    }

    /// A face's box on its label over its edge loops (`crate::kernel::form::extent`), a boundary
    /// point on a pole within the face's tolerance (the largest of its edges' and vertices': a
    /// cone's apex or a sphere's pole a file places a few µm off); `None` where the boundary does
    /// not project onto it.
    fn face_extent(&self, fi: usize) -> R<Option<[[f64; 2]; 2]>> {
        self.loops_extent(fi, None)
    }

    /// [`Self::face_extent`] over the face's loop `only` alone where given: each loop is followed
    /// from its own first point, so a loop's box is wider than a turn only where the loop itself
    /// goes round its axis more than once (a thread's helix and back).
    fn loops_extent(&self, fi: usize, only: Option<usize>) -> R<Option<[[f64; 2]; 2]>> {
        let face = self.faces.get(fi).ok_or("face reference")?;
        let vertex_tolerance = |v: u32| self.vertices.get(v as usize).map(|x| x.tolerance).ok_or("vertex reference");
        let (mut boundary, mut reach) = (Vec::new(), self.tol);
        for (li, l) in face.loops.iter().enumerate() {
            if only.is_some_and(|o| o != li) {
                continue;
            }
            let es = match l {
                Bound::Edges(es) => es,
                Bound::Vertex(v) => {
                    reach = reach.max(vertex_tolerance(*v)?);
                    continue;
                }
            };
            let mut b = Vec::new();
            for &(e, forward) in es {
                let edge = self.edges.get(e as usize).ok_or("edge reference")?;
                let [v0, v1] = edge.vertices;
                reach = reach.max(edge.tolerance).max(vertex_tolerance(v0)?).max(vertex_tolerance(v1)?);
                b.push((&edge.curve, edge.interval, forward));
            }
            boundary.push(b);
        }
        Ok(crate::kernel::form::extent(&face.surface, &boundary, reach, face.sided))
    }

    /// The pcurves of a face's edge loops (in its edge-loop order), its domain, whether it was
    /// turned over, and its NURBS form. Picks the outer loop when the file
    /// marks none (or marks one that another loop encloses), and turns the face over when its
    /// outer loop runs clockwise about the natural normal on a surface where that cannot be a
    /// face's outer boundary.
    /// Loops that touch at one vertex are then one loop through it ([`touching::join`]).
    fn face_pcurves(&mut self, fi: usize) -> R<(Vec<Vec<Curve2>>, [[f64; 2]; 2], bool, Option<BSurface>)> {
        let face = self.faces.get(fi).ok_or("face reference")?;
        let label = face.surface.clone();
        let face_given = face.given.clone();
        let edge_loops: Vec<Vec<(u32, bool)>> = face
            .loops
            .iter()
            .filter_map(|l| match l {
                Bound::Edges(es) => Some(es.clone()),
                Bound::Vertex(_) => None,
            })
            .collect();
        // Which loop index in `face.loops` each edge loop is.
        let positions: Vec<usize> = face.loops.iter().enumerate().filter(|(_, l)| matches!(l, Bound::Edges(_))).map(|(i, _)| i).collect();
        let tol = self.tol;
        // A cylinder, cone, sphere, torus or revolution on its NURBS form, over the extent of its
        // boundary on its label; then every pcurve on the forms.
        let form = match crate::kernel::form::frame_of(&label) {
            Some(_) => {
                let extent = match face.extent {
                    Some(e) => Some(e),
                    None => self.face_extent(fi)?,
                };
                let extent = extent.ok_or_else(|| unsupported("a face whose boundary does not lie on its surface"))?;
                let turns = (extent[0][1] - extent[0][0]) / TAU;
                let (f, d) = if crate::kernel::form::winds(extent) {
                    if !matches!(label, BSurface::Cylinder { .. } | BSurface::Cone { .. }) {
                        return Err(unsupported(format!(
                            "a face that winds {turns:.1} turns about its axis on a surface that is not a cylinder or a cone"
                        )));
                    }
                    crate::kernel::form::wound_surface(&label, extent, tol).ok_or_else(|| {
                        unsupported(format!(
                            "a face that winds {turns:.1} turns about its axis, past the {} a form takes",
                            crate::kernel::form::MAX_WOUND_QUARTERS / 4
                        ))
                    })?
                } else {
                    crate::kernel::form::surface_within(&label, extent, tol).ok_or_else(|| unsupported("a face of more than one turn"))?
                };
                Some((f, d, extent))
            }
            None => None,
        };
        let (mut form, box_on_form, extent) = match form {
            Some((f, d, e)) => (Some(f), Some(d), Some(e)),
            None => (None, None, None),
        };
        let mut surface = form.clone().unwrap_or_else(|| label.clone());
        // A face that winds round its axis more than a turn is on a form that does not close:
        // no analytic surface has it (SMLib's cylinder is one turn), so it is a spline face.
        let wound = extent.is_some_and(crate::kernel::form::winds);
        let mut extended = false;
        // How far each edge lies off this surface, so its closed form is checked at that.
        self.measure_edges(&label, &edge_loops, box_on_form.filter(|_| !wound), face.loops.len())?;
        // The producer's own pcurves, on a face with no form of its own, where its bounds are
        // still those they were given on ([`Assembly::add_face_with_pcurves`]).
        let given = match (&form, face_given) {
            (None, Some(g)) if g.loops == edge_loops && g.surface == label => Some(g.pcurves),
            _ => None,
        };
        // Closed forms where the geometry has them; the kernel makes the rest (`trims`).
        let fit = self.pcurve_tolerance();
        let mut exact = pcurve::exact_pcurves(&surface, &uses_of(&self.edges, &edge_loops, None)?, fit, box_on_form).map_err(|e| e.to_string())?;
        // The producer's pcurve of each use with no closed form, where it gives one.
        let mut took_given = false;
        for ((l, g), es) in exact.iter_mut().zip(given.iter().flatten()).zip(&edge_loops) {
            for ((pc, g), &(e, _)) in l.iter_mut().zip(g).zip(es) {
                // A use of an edge on a NURBS form runs in the form's parameter, not the curve's.
                let on_form = self.edges.get(e as usize).is_none_or(|x| x.form.is_some());
                if pc.is_none()
                    && !on_form
                    && let Some(c) = g
                {
                    *pc = Some(c.clone());
                    took_given = true;
                }
            }
        }
        // A form ends on the quarter line its face's boundary runs past by up to the tolerance,
        // so an edge that lies wholly past that line (a few µm of a tube circle beyond it) has no
        // closed form on it, and the kernel's trims are made for an edge off their surface. Its
        // closed form is taken on the face's form not cut short (the same quarter grid, so the
        // same parameters), and put on the range below as the others are ([`onto_form`]).
        let mut uncut_forms = false;
        if !wound
            && exact.iter().flatten().any(Option::is_none)
            && let (Some(e), Some(_)) = (extent, &form)
            && let Some((uncut, d)) = crate::kernel::form::surface_within(&label, e, 0.0)
        {
            let wide = pcurve::exact_pcurves(&uncut, &uses_of(&self.edges, &edge_loops, None)?, fit, Some(d)).map_err(|e| e.to_string())?;
            for (l, w) in exact.iter_mut().zip(wide) {
                for (pc, w) in l.iter_mut().zip(w) {
                    if pc.is_none() && w.is_some() {
                        *pc = w;
                        uncut_forms = true;
                    }
                }
            }
        }
        // On a form of many turns a closed form does not say which turn each of its ends is on:
        // an arc's two ends came out turns apart. An edge that goes round the axis (an arc, a
        // helix) takes its pcurve from its own angle, followed ([`wound::pcurve`]); a ruling,
        // at one angle, keeps its closed form, which the loop's unwinding moves by whole turns.
        if wound {
            for (l, given) in edge_loops.iter().zip(exact.iter_mut()) {
                for (&(e, _), pc) in l.iter().zip(given.iter_mut()) {
                    if !matches!(self.edges.get(e as usize).map(|x| &x.curve), Some(BCurve::Line { .. })) {
                        *pc = None;
                    }
                }
            }
        }

        // Without a kernel, a use with neither is refused below with why.
        let missing = exact.iter().flatten().any(Option::is_none);
        // Closed forms taken on the uncut form, and the producer's pcurves, are given as they
        // are: made again on the form, they would have none.
        // A maker that does not take every such use is as none.
        let trims = self.trims.filter(|t| {
            exact.iter().zip(&edge_loops).all(|(pcs, es)| {
                pcs.iter().zip(es).all(|(pc, &(e, _))| pc.is_some() || self.edges.get(e as usize).is_some_and(|x| t.takes(&label, &x.curve)))
            })
        });
        let made = match trims {
            _ if (uncut_forms || took_given) && !missing => {
                Some(exact.iter().map(|l| l.iter().cloned().collect::<Option<Vec<_>>>()).collect::<Option<Vec<_>>>().ok_or("a closed form")?)
            }
            // A face that winds round its axis is on a form SMLib's trims hop sheets on.
            _ if wound && missing => Some(self.wound_pcurves(&label, &edge_loops, &exact)?),
            Some(trims) if missing => {
                let domain = match box_on_form {
                    Some(d) => d,
                    None => match natural_box(&surface) {
                        Some(d) => d,
                        // An unbounded surface (a plane) is bounded where the face is: its
                        // boundary's box, with room round it.
                        None => self
                            .face_extent(fi)?
                            .and_then(|e| bounded_by(&surface, e, tol))
                            .ok_or_else(|| unsupported("a face on an unbounded surface without closed-form pcurves"))?,
                    },
                };
                Some(trims.trims(&self.trim_face(&label, form.as_ref(), domain, &edge_loops, exact)?)?)
            }
            _ => None,
        };
        let mut pcs =
            pcurve::pcurves_within(&surface, &uses_of(&self.edges, &edge_loops, made.as_ref())?, fit, box_on_form).map_err(|e| e.to_string())?;
        // A spline face's trim that lies far off its edge (the kernel's drop settled on another part
        // of the surface) is made again by following the edge along the surface.
        if form.is_none() {
            tracked::retrack(&surface, &self.edges, &edge_loops, &mut pcs)?;
        }
        // Each loop's uses are moved by whole turns (four form parameters) to run on from one
        // another, on the form that does not close.
        if wound {
            let range = match solidcore_ops::label::surface_natural(&surface).first() {
                Some(Natural::Range(a, b)) => [*a, *b],
                _ => return Err(unsupported("a face that winds round a surface that closes on itself")),
            };
            wound::unwind(&edge_loops, &mut pcs, range)?;
        }
        // A form ends on a quarter line its face's boundary runs past by up to the tolerance: the
        // pcurves are put on its range, as the face's domain is ([`face_domain`]), and the edges'
        // tolerances cover the move.
        // A cylinder or cone NURBS form is exact and linear in height (`v`). When a fitted smooth
        // pcurve's control polygon dips slightly past the form's height range (for example, a cubic
        // Bezier tangent to `v_min` on an obliquely trimmed cone), extending the linear `v` span
        // covers the control polygon exactly instead of shifting a joint group and creating an
        // artificial edge gap.
        if let (Some(f), Some(mut e)) = (form.as_ref(), extent)
            && !wound
            && let Some((wider_form, wider_v)) = widen_linear_height_form(&label, f, e, tol, &pcs)
        {
            e[1] = wider_v;
            form = Some(wider_form.clone());
            surface = wider_form;
            onto_form(&surface, &label, e, tol, &mut pcs);
        } else if let (Some(f), Some(e)) = (&form, extent) {
            onto_form(f, &label, e, tol, &mut pcs);
        }
        // A spline face's pcurve may end a little past the patch's knot range (a closed form
        // whose ends are where the edge's own lie, up to its tolerance past the corner): put on
        // the range, as the face's domain is, where that moves the surface within the edge's
        // tolerance ([`onto_knots`]).
        if form.is_none() {
            let tolerances = edge_loops
                .iter()
                .map(|l| {
                    l.iter().map(|&(e, _)| self.edges.get(e as usize).map(|x| x.tolerance).ok_or("edge reference")).collect::<Result<Vec<_>, _>>()
                })
                .collect::<Result<Vec<_>, _>>()?;
            onto_knots(&surface, &tolerances, &mut pcs);
            // Pcurves still past the range (moving them would move the surface more than their
            // edges' tolerance) are on the patch continued to reach them ([`extend`]).
            if let Some(longer) = extend::extended(&surface, pcurve_box(&pcs), tol) {
                surface = longer;
                extended = true;
                self.patches_extended += 1;
            }
        }
        // On a surface that closes on itself a pcurve may run past the seam by its fit's
        // rounding while the uses beside it end on it: put on the range ([`onto_seam`]).
        onto_seam(&surface, &edge_loops, &mut pcs);
        self.raise_edges(&surface, &edge_loops, &pcs, took_given)?;
        // Signed areas of the loops that close in (u, v).
        let periods = natural_periods(&surface);
        // Each use starts near where the one before it ends, along a bounded direction that
        // does not wrap: a loop around a closed spline surface without a seam edge jumps across
        // its domain.
        let natural = solidcore_ops::label::surface_natural(&surface);
        // At a pole (where the surface collapses to a point across a direction, to within the
        // tolerance of the vertex the two uses meet at) a loop may jump in that direction: the
        // seam's two uses meet there a period apart, and a side collapsed to within the vertex's
        // tolerance (a corner patch with one side shrunk to a few µm) is run along between them,
        // its boundary iso line. As the record check (`brep::geometry`) takes it.
        let poles = SurfaceEval::new(&surface).ok();
        let at_pole = |uv: [f64; 2], reach: f64| -> R<bool> {
            Ok(match &poles {
                Some(e) => e.pole_if_certified(uv, reach)?.iter().any(|p| *p),
                None => false,
            })
        };
        for (l, pc) in edge_loops.iter().zip(&pcs) {
            let mut ends = Vec::with_capacity(l.len());
            for (&(_, forward), c) in l.iter().zip(pc) {
                let [a, b] = c.interval().ok_or("pcurve interval")?;
                let (s, e) = (solidcore_ops::pcurve::eval(c, a).ok_or("pcurve start")?, solidcore_ops::pcurve::eval(c, b).ok_or("pcurve end")?);
                ends.push(if forward { (s, e) } else { (e, s) });
            }
            for k in 0..ends.len() {
                let (Some((start, _)), Some((_, end))) = (ends.get(k), ends.get(if k == 0 { ends.len() - 1 } else { k - 1 })) else { continue };
                // The vertex use k starts at, where the one before it ends.
                let &(e, forward) = l.get(k).ok_or("edge use")?;
                let v = self.edges.get(e as usize).ok_or("edge reference")?.vertices;
                let v = if forward { v[0] } else { v[1] };
                let reach = self.vertices.get(v as usize).ok_or("vertex reference")?.tolerance.max(tol);
                if at_pole(*start, reach)? || at_pole(*end, reach)? {
                    continue;
                }
                for d in 0..2 {
                    // Only a bounded direction has a seam to jump; half its width is no gap.
                    let Some(Natural::Range(a, b)) = natural.get(d) else { continue };
                    if !(b - a).is_finite() {
                        continue;
                    }
                    let (Some(sd), Some(ed)) = (start.get(d), end.get(d)) else { continue };
                    if !((sd - ed).abs() <= 0.5 * (b - a)) {
                        // The two uses meet a jump apart along `d`, but the iso-line run between
                        // them lies within the vertex's tolerance of it (a narrow strip's end
                        // an exporter closed with one vertex, not an edge): the loop runs along
                        // it there, as at a pole. Certified on the iso-lines through both ends.
                        let centre = v3(self.vertices.get(v as usize).ok_or("vertex reference")?.point);
                        let within = |at: &[f64; 2]| -> bool {
                            poles.as_ref().is_some_and(|s| matches!(s.iso_within(*at, d, (*ed, *sd), centre, reach), Ok(true)))
                        };
                        if within(start) && within(end) {
                            continue;
                        }
                        // Whether the surface closes across `d` there: its two boundaries meet.
                        let ends_at = |x: f64| {
                            let mut q = *start;
                            if let Some(c) = q.get_mut(d) {
                                *c = x;
                            }
                            poles.as_ref().and_then(|s| s.point(q))
                        };
                        let closed = matches!((ends_at(*a), ends_at(*b)), (Some(p), Some(q)) if p.dist(q) <= reach);
                        // A side of a spline face the file made one vertex (a corner patch's
                        // side a few µm long, its two corners written as one): where every point
                        // of it lies within the vertex's tolerance of the vertex, the loop runs
                        // along it, as at a pole, the vertex's tolerance raised to reach along
                        // it from the loop's point there, as the record check measures it.
                        if !closed
                            && form.is_none()
                            && let Some(e) = &poles
                            && let Some(x) = self.vertices.get(v as usize)
                            && let Some(r) = side_reach(e, *start, d, [*a, *b], Vec3::from(x.point), reach)
                        {
                            if let Some(x) = self.vertices.get_mut(v as usize) {
                                x.tolerance = x.tolerance.max(r);
                            }
                            self.sides_in_vertices += 1;
                            continue;
                        }
                        // The patch started instead inside the widest gap the face's boundary
                        // leaves round it ([`reseam`]), and the face's pcurves made on that
                        // (once: a face whose loop still jumps is refused).
                        if closed && form.is_none() && !self.reseamed.contains(&fi) {
                            // Each pcurve's control hull along `d` encloses it there, so the gap
                            // the seam goes in is one no pcurve reaches into.
                            let along: Option<Vec<[f64; 2]>> = pcs.iter().flatten().map(|c| pcurve_span(c, d)).collect();
                            if let Some(moved) =
                                along.and_then(|along| reseam::gap_middle_of(&along, [*a, *b])).and_then(|at| reseam::reseamed(&surface, d, at))
                            {
                                self.reseamed.insert(fi);
                                self.faces.get_mut(fi).ok_or("face reference")?.surface = moved;
                                return self.face_pcurves(fi);
                            }
                        }
                        return Err(unsupported(if closed {
                            "a loop across a closed spline surface's seam without a seam edge".to_string()
                        } else {
                            format!(
                                "a loop that jumps across its spline surface's {} range where the surface neither closes nor collapses to a point",
                                if d == 0 { "u" } else { "v" }
                            )
                        }));
                    }
                }
            }
        }
        // The areas the loops' pcurves enclose, integrated along them, not on polygons: both the
        // way a thin ring runs (the chords of a long arc can fall past its other side) and which
        // of two nested loops of nearly one size is the larger must not depend on how finely, or
        // in how many edges, each is sampled. The polygon only tells which loops close, and
        // gives the integration its scale. Each with an estimate of its error: `(area, error)`.
        let sizes: Vec<Option<(f64, f64)>> =
            edge_loops.iter().zip(&pcs).map(|(l, pc)| loop_area(l, pc, periods).and_then(|scale| loop_area_integrated(l, pc, scale.abs()))).collect();
        let shapes: Vec<Option<f64>> = sizes.iter().map(|a| a.map(|(a, _)| a)).collect();
        let face = self.faces.get_mut(fi).ok_or("face reference")?;
        let marked = face.outer.and_then(|o| positions.iter().position(|p| *p == o));
        // Certainly the largest; else the file's own outer bound; else, with nothing better, the
        // largest measured.
        let largest = largest_loop(&sizes).or(marked).or_else(|| {
            sizes.iter().enumerate().filter_map(|(i, a)| a.map(|(a, _)| (i, a.abs()))).max_by(|a, b| a.1.total_cmp(&b.1)).map(|(i, _)| i)
        });
        let outer = match (marked, largest) {
            // A marked outer loop that closes in (u, v) but another encloses more: that one.
            (Some(m), Some(l)) if shapes.get(m).copied().flatten().is_some() => l,
            (Some(m), _) => m,
            (None, Some(l)) if shapes.iter().all(Option::is_some) => l,
            (None, _) => 0,
        };
        face.outer = positions.get(outer).copied();
        if wound || extended {
            face.surface = surface.clone();
        }
        let can_turn = matches!(
            surface,
            BSurface::Plane { .. } | BSurface::Cylinder { .. } | BSurface::Cone { .. } | BSurface::Spline { .. } | BSurface::RationalSpline { .. }
        );
        let clockwise = shapes.get(outer).copied().flatten().is_some_and(|a| a < 0.0);
        // A face bounded by seam uses alone (a whole torus within its two seams) has loops that
        // run each edge both ways: run backwards they are the same uses, so they say nothing of
        // the face's side. One running clockwise is run the other way; the face keeps its side.
        let seams_only = edge_loops.iter().all(|l| seam_only(l));
        let flip = can_turn && clockwise && !seams_only;
        let rerun = flip || (clockwise && seams_only);
        if rerun {
            for l in &mut face.loops {
                if let Bound::Edges(es) = l {
                    reverse(es);
                }
            }
        }
        if flip {
            face.forward = !face.forward;
        }
        let mut pcs: Vec<Vec<Curve2>> = if rerun { pcs.into_iter().map(|l| l.into_iter().rev().collect()).collect() } else { pcs };
        // Each loop's area as it now runs.
        let mut areas: Vec<Option<f64>> = shapes.iter().map(|a| a.map(|a| if rerun { -a } else { a })).collect();
        // An inner bound written the way the outer one runs (its FACE_BOUND orientation wrong):
        // on a face whose loops all close in (u, v), each loop but the outer runs clockwise, so
        // such a loop is run the other way. Its uses and their pcurves are the same.
        if can_turn && !seams_only && shapes.iter().all(Option::is_some) {
            for (i, area) in shapes.iter().enumerate() {
                let Some(a) = *area else { continue };
                let a = if rerun { -a } else { a };
                if i == outer || !(a > 0.0) {
                    continue;
                }
                if let Some(Bound::Edges(es)) = positions.get(i).and_then(|&p| face.loops.get_mut(p)) {
                    reverse(es);
                }
                if let Some(l) = pcs.get_mut(i) {
                    l.reverse();
                }
                if let Some(slot) = areas.get_mut(i) {
                    *slot = Some(-a);
                }
                self.inner_loops_turned += 1;
            }
        }
        // Loops that touch at one vertex are one loop through it, where they bound one region
        // that way ([`touching::join`]); the others are noted, with where they touch.
        let mut starts: Vec<Vec<u32>> = Vec::new();
        let mut places: Vec<Vec<Option<[f64; 2]>>> = Vec::new();
        for (&p, pc) in positions.iter().zip(&pcs) {
            let Some(Bound::Edges(es)) = face.loops.get(p) else { return Err("loop reference".into()) };
            let mut vs = Vec::new();
            for &(e, forward) in es {
                let [a, z] = self.edges.get(e as usize).ok_or("edge reference")?.vertices;
                vs.push(if forward { a } else { z });
            }
            starts.push(vs);
            places.push(
                es.iter()
                    .zip(pc)
                    .map(|(&(_, forward), c)| {
                        let [a, b] = c.interval()?;
                        solidcore_ops::pcurve::eval(c, if forward { a } else { b })
                    })
                    .collect(),
            );
        }
        // The outer loop runs counter-clockwise and every other loop clockwise.
        let sound: Vec<bool> = areas.iter().enumerate().map(|(i, a)| a.is_some_and(|a| if i == outer { a > 0.0 } else { a < 0.0 })).collect();
        // Two uses that start at one vertex start at one place of (u, v), not a period apart.
        let place = |(l, k): (usize, usize)| places.get(l).and_then(|ps| ps.get(k)).copied().flatten();
        let same_place = |a: (usize, usize), b: (usize, usize)| {
            let (Some(p), Some(q)) = (place(a), place(b)) else { return false };
            natural.iter().zip(p.iter().zip(&q)).all(|(n, (x, y))| {
                let half = match n {
                    Natural::Periodic => 0.5 * TAU,
                    Natural::Range(lo, hi) => 0.5 * (hi - lo),
                };
                (x - y).abs() < half
            })
        };
        let joins = touching::join(&starts, Some(outer), &sound, &same_place);
        if let Some(&v) = joins.left.first() {
            let at = self.vertices.get(v as usize).ok_or("vertex reference")?.point;
            self.loops_left_touching.push((face.origin, at));
        }
        if !joins.walks.is_empty() {
            let written: Vec<Vec<(u32, bool)>> = positions
                .iter()
                .map(|&p| match face.loops.get(p) {
                    Some(Bound::Edges(es)) => es.clone(),
                    _ => Vec::new(),
                })
                .collect();
            for (stay, walk) in &joins.walks {
                let (mut uses, mut curves) = (Vec::new(), Vec::new());
                for &(l, k) in walk {
                    uses.push(*written.get(l).and_then(|es| es.get(k)).ok_or("edge use")?);
                    curves.push(pcs.get(l).and_then(|pc| pc.get(k)).cloned().ok_or("pcurve")?);
                }
                if let Some(Bound::Edges(es)) = positions.get(*stay).and_then(|&p| face.loops.get_mut(p)) {
                    *es = uses;
                }
                if let Some(pc) = pcs.get_mut(*stay) {
                    *pc = curves;
                }
            }
            // The loops now part of another leave the face, and the outer loop's index follows.
            let gone = |i: usize| joins.gone.get(i).copied().unwrap_or(false);
            let mut leaves = vec![false; face.loops.len()];
            for (i, &p) in positions.iter().enumerate() {
                if gone(i)
                    && let Some(slot) = leaves.get_mut(p)
                {
                    *slot = true;
                }
            }
            let outer_at = positions.get(outer).copied();
            face.outer = outer_at.map(|o| o - leaves.iter().take(o).filter(|g| **g).count());
            let mut at = 0;
            face.loops.retain(|_| {
                at += 1;
                !leaves.get(at - 1).copied().unwrap_or(false)
            });
            let mut at = 0;
            pcs.retain(|_| {
                at += 1;
                !gone(at - 1)
            });
            self.loops_joined += joins.gone.iter().filter(|g| **g).count();
        }
        let domain = face_domain(&surface, &pcs)?;
        Ok((pcs, domain, flip, if wound { None } else { form }))
    }

    /// Face `fi`'s spline patch continued ([`extend`]) just far enough to hold the edges that
    /// run off it. A producer may write a face bigger than its patch, its edges on the patch's
    /// polynomial continuation. `None` for another surface, where every edge is on the patch, or
    /// where one lies off the continued patch too.
    fn patch_to_edges(&self, fi: usize) -> Option<BSurface> {
        let face = self.faces.get(fi)?;
        let wide = extend::widest(&face.surface, self.tol)?;
        let (on, longer) = (SurfaceEval::new(&face.surface).ok()?, SurfaceEval::new(&wide).ok()?);
        let (starts, longer_starts) = (crate::kernel::Starts::default(), crate::kernel::Starts::default());
        let mut need = natural_box(&face.surface)?;
        let mut off = false;
        for l in &face.loops {
            let Bound::Edges(es) = l else { continue };
            for &(e, _) in es {
                let edge = self.edges.get(e as usize)?;
                let (curve, interval) = match &edge.form {
                    Some((c, i)) => (c, *i),
                    None => (&edge.curve, edge.interval),
                };
                let eval = CurveEval::new(curve).ok()?;
                let reach = edge.tolerance.max(self.tol).max(crate::topology::DEFAULT_TOLERANCE);
                for t in gap_samples(curve, interval, false) {
                    let p = eval.point(t)?;
                    let near = on.project_with(&starts, p, None, f64::INFINITY).and_then(|q| on.point(q));
                    if near.is_some_and(|s| s.dist(p) <= reach) {
                        continue;
                    }
                    let q = longer.project_with(&longer_starts, p, None, f64::INFINITY)?;
                    if !(longer.point(q)?.dist(p) <= reach) {
                        return None;
                    }
                    off = true;
                    for (range, x) in need.iter_mut().zip(q) {
                        *range = [range[0].min(x), range[1].max(x)];
                    }
                }
            }
        }
        if !off {
            return None;
        }
        extend::extended(&face.surface, need, self.tol)
    }

    /// Split each spline edge of a face that winds round its axis (a thread's helix, round it
    /// dozens of times) whose pcurve there ([`wound::pcurve`]) would take more control points than
    /// [`WOUND_PCURVE_PART`]: into the fewest parts of at most that many each, at ends of its pieces
    /// spread evenly along it, so each part's pcurve fits with room to spare. The parts share
    /// their new vertices with every face the edge bounds. Returns how many edges were split. A
    /// pcurve that cannot be made is left for the face's own pcurves to refuse.
    fn split_long_wound_edges(&mut self) -> R<usize> {
        let mut split = 0;
        for fi in 0..self.faces.len() {
            let Some(face) = self.faces.get(fi) else { continue };
            if !matches!(face.surface, BSurface::Cylinder { .. } | BSurface::Cone { .. }) {
                continue;
            }
            let label = face.surface.clone();
            let mut edges: Vec<u32> =
                face.loops.iter().filter_map(|l| if let Bound::Edges(es) = l { Some(es) } else { None }).flatten().map(|u| u.0).collect();
            edges.sort_unstable();
            edges.dedup();
            if !matches!(self.face_extent(fi), Ok(Some(e)) if crate::kernel::form::winds(e)) {
                continue;
            }
            for e in edges {
                let edge = self.edges.get(e as usize).ok_or("edge reference")?;
                // A line or circle on a cylinder or cone has its pcurve in closed form.
                if !matches!(edge.curve, BCurve::Spline { .. } | BCurve::RationalSpline { .. }) {
                    continue;
                }
                let Ok(ends) = wound::piece_ends(&label, &edge.curve, edge.interval, edge.pcurve_tolerance) else { continue };
                let pieces = ends.len().saturating_sub(1);
                let half = WOUND_PCURVE_PART;
                let parts = wound::points_of(pieces).saturating_add(half.saturating_sub(1)).checked_div(half).unwrap_or(0);
                if parts < 2 {
                    continue;
                }
                // From the last cut back, so the edge keeps the part before each cut.
                let [lo, hi] = edge.interval;
                let cuts: Vec<f64> = (1..parts)
                    .rev()
                    .filter_map(|j| pieces.checked_mul(j).and_then(|n| n.checked_div(parts)).and_then(|i| ends.get(i)).copied())
                    .filter(|t| lo < *t && *t < hi)
                    .collect();
                for t in cuts {
                    self.split_edge(e, t)?;
                    split += 1;
                }
            }
        }
        Ok(split)
    }

    /// The pcurve of every use of a face that winds round its axis: the closed form where `exact`
    /// has one, else the edge's own ([`wound::pcurve`]).
    fn wound_pcurves(&self, label: &BSurface, edge_loops: &[Vec<(u32, bool)>], exact: &[Vec<Option<Curve2>>]) -> R<Vec<Vec<Curve2>>> {
        let mut out = Vec::new();
        for (l, given) in edge_loops.iter().zip(exact) {
            let mut pcs = Vec::new();
            for (&(e, _), pc) in l.iter().zip(given) {
                pcs.push(match pc {
                    Some(c) => c.clone(),
                    None => {
                        let edge = self.edges.get(e as usize).ok_or("edge reference")?;
                        let (curve, interval) = match &edge.form {
                            Some((c, i)) => (c, *i),
                            None => (&edge.curve, edge.interval),
                        };
                        wound::pcurve(label, curve, interval, edge.pcurve_tolerance)?
                    }
                });
            }
            out.push(pcs);
        }
        Ok(out)
    }

    /// The face as a kernel takes it to make its missing pcurves: its edges and vertices
    /// numbered within it, each use with its closed-form pcurve where `exact` has one.
    fn trim_face<'s>(
        &'s self,
        surface: &'s BSurface,
        nurbs: Option<&'s BSurface>,
        domain: [[f64; 2]; 2],
        edge_loops: &[Vec<(u32, bool)>],
        exact: Vec<Vec<Option<Curve2>>>,
    ) -> R<TrimFace<'s>> {
        let (mut edge_at, mut vertex_at) = (HashMap::new(), HashMap::new());
        let (mut edges, mut vertices, mut vertex_tolerances) = (Vec::new(), Vec::new(), Vec::new());
        let mut loops = Vec::with_capacity(edge_loops.len());
        for (l, pcs) in edge_loops.iter().zip(exact) {
            let mut uses = Vec::with_capacity(l.len());
            for (&(e, forward), pcurve) in l.iter().zip(pcs) {
                let local = match edge_at.get(&e) {
                    Some(i) => *i,
                    None => {
                        let edge = self.edges.get(e as usize).ok_or("edge reference")?;
                        let mut ends = [0u32; 2];
                        for (end, v) in ends.iter_mut().zip(edge.vertices) {
                            *end = match vertex_at.get(&v) {
                                Some(i) => *i,
                                None => {
                                    let i = index(vertices.len())?;
                                    vertices.push(self.point(v)?);
                                    vertex_tolerances.push(self.vertices.get(v as usize).ok_or("vertex reference")?.tolerance);
                                    vertex_at.insert(v, i);
                                    i
                                }
                            };
                        }
                        let (curve, nurbs, interval) = match &edge.form {
                            Some((n, i)) => (&edge.curve, Some(n), *i),
                            None => (&edge.curve, None, edge.interval),
                        };
                        let i = index(edges.len())?;
                        edges.push(TrimEdge { curve, nurbs, interval, vertices: ends, tolerance: edge.pcurve_tolerance });
                        edge_at.insert(e, i);
                        i
                    }
                };
                uses.push(TrimUse { edge: local, forward, pcurve });
            }
            loops.push(uses);
        }
        Ok(TrimFace { surface, nurbs, domain, edges, vertices, vertex_tolerances, loops, tolerance: self.pcurve_tolerance() })
    }

    /// Source uncertainty bounds the data's gaps; it is not a target for fitting new curves.
    /// Keep finer declarations, but never fit more loosely than an import with no declaration.
    pub fn pcurve_tolerance(&self) -> f64 {
        self.tol.min(crate::topology::DEFAULT_TOLERANCE)
    }
}

/// The exact spline of a parabola edge over `interval` in the parabola's parameter: about
/// `vertex`, `axis` its plane's normal, `reference` its axis of symmetry, `focal` its focal
/// distance (`vertex + f t² x + 2 f t y`).
pub fn parabola_curve(vertex: P3, axis: P3, reference: P3, focal: f64, interval: [f64; 2]) -> BCurve {
    crate::topology::parabola_curve(&crate::geom::Placement { origin: vertex, axis, ref_direction: reference }, focal, interval)
}
