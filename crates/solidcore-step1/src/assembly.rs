// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `assembly` has in this crate, besides all that the crates below have under this name.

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

pub mod extend;
pub mod reseam;
pub mod touching;
pub mod tracked;
pub mod wound;

/// Most control points in one direction of a schema spline.
pub const MAX_SPLINE_POINTS: usize = solidcore_record::brep::MAX_SPLINE_CONTROLS;
/// Control points one part of a wound edge's pcurve is held to. Half of the `4_096` cap this
/// split was written against. The record cap is higher now; the split stays, so a coarse file
/// still cuts a long helix where the tighter pcurve fit needs it.
pub const WOUND_PCURVE_PART: usize = 2_048;
/// Highest schema spline degree.
pub const MAX_SPLINE_DEGREE: usize = 16;
/// The largest tolerance (mm) an edge or vertex is given: SMLib takes none larger (smlib.h's
/// EDGE_TOLERANCE and VERTEX_TOLERANCE). Geometry that
/// would need more is refused, with how far off it lies.
pub const MAX_TOLERANCE: f64 = 1.0;
/// A vertex's tolerance over its largest gap from its curves and surfaces, up to [`MAX_TOLERANCE`]
/// ([`vertex_cover`]).
pub const VERTEX_GAP_MARGIN: f64 = 1.5;
/// A record tolerance over the largest vertex gap SMLib's check passes: the kernel takes half a
/// record tolerance as its zone (`convert.rs`) and holds a vertex's gaps to half its zone
/// (`SmBrep::UpdateAndValidateTolerances`).
pub const CHECKED_GAP_FACTOR: f64 = 4.0;

/// The tolerance a vertex `gap` mm off its curve or surface needs, read at a tolerance finer than
/// the `stated` one ([`Assembly::stated`]): [`VERTEX_GAP_MARGIN`] of the gap, and as much as
/// SMLib's check asks of it ([`CHECKED_GAP_FACTOR`]) up to what the file states. A gap the stated
/// tolerance covers stays covered when the solid is read finer; one it does not stays a gap.
/// The margin stops at [`MAX_TOLERANCE`]: a gap below that is covered by a tolerance a vertex may
/// have, with less room over it.
pub fn vertex_cover(gap: f64, stated: f64) -> f64 {
    (VERTEX_GAP_MARGIN * gap).min(MAX_TOLERANCE.max(gap)).max((CHECKED_GAP_FACTOR * VERTEX_GAP_MARGIN * gap).min(stated))
}

/// The most a vertex's tolerance is given over the body's: the kernel grows a vertex to cover a
/// gap only below this ratio (`GROWTH_PAST_RATIO` times `LARGE_SMALL_SIZE_RATIO` in
/// `validate_and_update`), and its pointer check refuses one past it whatever its clearance
/// (`SmBrep` Test #82), where the gap it would cover is a refusal of its own that names it.
pub(crate) const VERTEX_GROWTH_RATIO: f64 = 2.0 * solidcore::geom::tol::LARGE_SMALL_SIZE_RATIO;

/// Each vertex of a finished record covers its gaps at the ends of the edge uses it bounds, as the
/// record check measures them (`SmBrep` tests #0 to #3): from the end of its edge's curve, and from
/// the face's surface where the use's pcurve ends. That is where the check's solve for the
/// vertex's point on the face starts, and the point it measures to on the NIST CTC files (its
/// offsets there are these distances, where the surface's nearest point is nearer). A vertex's
/// gap from its curve is covered as [`vertex_cover`] covers it, up to what the file states. Its
/// gap from the face is covered up to that, or up to as much as the edge's own gap from the
/// surface at that end asks of a vertex, where that is more: a vertex on the edge's end lies off
/// the face by that gap, which the edge's tolerance holds for the edge's own check (a raised
/// edge's, [`Assembly::cover_edge`], [`Assembly::raise_edges`]) whatever the file states, but the
/// check holds a vertex's gap to a quarter of its record tolerance, an edge's to a half
/// ([`CHECKED_GAP_FACTOR`]). A vertex on the face lies off the edge's end by that gap instead, so
/// its gap from the curve is covered too where the same bound reaches it, by the least record
/// tolerance the check takes for it: twice `geom::tol::vertex_tol_covering_gap`, whose pad covers
/// the check measuring the gap again. That vertex grows no more than it must, so its ball stays
/// clear of the edges near it. A vertex is raised only where its zone (half the cover) stays
/// short of every vertex it shares an edge with, so its ball reaches none of them, and the cover
/// is under [`MAX_TOLERANCE`] and [`VERTEX_GROWTH_RATIO`] times the body's tolerance; otherwise it
/// keeps its tolerance and the check names the gap, as before. Run on the finished, validated
/// record, so the reader's own decisions (vertices joined, poles, seams) keep the reach they were
/// made with; a curve, pcurve or surface that does not evaluate is the record check's to name.
/// The edges whose gaps these are are named in the body's note already (`raised_edges`).
pub fn cover_use_ends(brep: &mut Brep, stated: f64) {
    let curves: Vec<Option<CurveEval>> = brep.edges.iter().map(|e| CurveEval::new(e.parameters()).ok()).collect();
    let mut need = vec![0.0f64; brep.vertices.len()];
    // Each vertex's distance to the nearest vertex it shares an edge with.
    let mut apart = vec![f64::INFINITY; brep.vertices.len()];
    for e in &brep.edges {
        let [a, b] = e.vertices;
        if a == b {
            continue;
        }
        let (Some(p), Some(q)) = (brep.vertices.get(a as usize), brep.vertices.get(b as usize)) else { continue };
        let d = v3(p.point).dist(v3(q.point));
        for v in [a, b] {
            if let Some(x) = apart.get_mut(v as usize) {
                *x = x.min(d);
            }
        }
    }
    for face in &brep.faces {
        let Ok(surface) = SurfaceEval::new(face.parameters()) else { continue };
        for l in &face.loops {
            let Loop::Edges { edges } = l else { continue };
            for u in edges {
                let (Some(edge), Some(Some(curve))) = (brep.edges.get(u.edge as usize), curves.get(u.edge as usize)) else { continue };
                for (t, v) in edge.interval.into_iter().zip(edge.vertices) {
                    let (Some(x), Some(end)) = (brep.vertices.get(v as usize), curve.point(t)) else { continue };
                    let p = v3(x.point);
                    let gap = end.dist(p);
                    let mut cover = vertex_cover(gap, stated);
                    if let Some(s) = solidcore_ops::pcurve::eval(&u.pcurve, t).and_then(|q| surface.point(q)) {
                        let edge_gap = CHECKED_GAP_FACTOR * VERTEX_GAP_MARGIN * s.dist(end);
                        cover = cover.max(vertex_cover(s.dist(p), stated.max(edge_gap)));
                        // The least record tolerance the check takes for the gap from the curve's
                        // end: the kernel's zone is half of it.
                        let at = solidcore::geom::vector3d::Vec3::new(x.point[0], x.point[1], x.point[2]);
                        let least = 2.0 * solidcore::geom::tol::vertex_tol_covering_gap(gap, at);
                        if least <= edge_gap {
                            cover = cover.max(least);
                        }
                    }
                    if let Some(n) = need.get_mut(v as usize) {
                        *n = n.max(cover);
                    }
                }
            }
        }
    }
    let limit = MAX_TOLERANCE.min(VERTEX_GROWTH_RATIO * brep.tolerance);
    for ((x, cover), apart) in brep.vertices.iter_mut().zip(need).zip(apart) {
        if cover > x.tolerance && cover < limit && 0.5 * cover < apart {
            x.tolerance = cover;
        }
    }
}

/// Intervals an edge's curve is measured over against each face's surface it bounds.
pub const EDGE_GAP_SAMPLES: usize = 16;
/// The least span of a face's parameter box along a direction of its surface that is not
/// closed on itself, where its natural range has room ([`face_domain`]): 50 times the 2e-5 mm
/// within which SMLib takes two of a surface's sides for one (#12757: a planar sliver face
/// 1e-5 mm wide).
pub const OPEN_DOMAIN_SPAN: f64 = 1e-3;
/// Most faces a refusal of failed pcurves names (`face #origin` each), so a reader can leave
/// them out of one read again together; the rest are named by the next read's refusal.
pub const MAX_NAMED_FAILURES: usize = 64;
/// An edge's pcurve allowance over the largest gap measured between its pcurves and its curve,
/// as the record check measures it, where the edge's tolerance already holds that gap: with
/// margin, as a vertex's.
pub const EDGE_GAP_MARGIN: f64 = 1.5;
/// An edge's tolerance over its pcurve gap where the kernel proves the gap at every parameter
/// (`Assembly::raise_edges`): the kernel holds a trim's distance from its edge within the zone,
/// half the tolerance (a pcurve is accepted within half its edge's tolerance,
/// [`pcurve::SURFACE_GAP_MARGIN`]; a trim the kernel attaches raises its edge to at least twice
/// its proved distance, `trim_raise_distance`), and a proved bound needs no margin over it.
pub const PROVED_GAP_FACTOR: f64 = 2.0;
/// The scale, as a fraction of what an edge already holds, below which a tighter proof of its
/// pcurve gap changes nothing ([`GapFace::same_parameter_gap`]'s `floor`: a hundredth of the
/// gap the caller expects, here the allowance the proof is asked against). The bisection may
/// stop that far above the gap, so a raised tolerance may be up to 2 % of that allowance above
/// twice the gap.
pub const GAP_PROOF_FLOOR: f64 = 1e-2;
/// The most an edge's tolerance is given over the body's where the kernel proves its pcurve
/// gap: the record check refuses an edge whose tolerance passes `LARGE_SMALL_SIZE_RATIO` times
/// the body's (`SmBrep` Test #59; #29195's `knot_line_slab.step`, a body of 1e-7 mm whose
/// dropped trim lies 8.7e-5 mm off its edge between the samples). A proved gap that needs more
/// is measured at the samples, as before, as a vertex past [`VERTEX_GROWTH_RATIO`] keeps its
/// tolerance.
pub const EDGE_GROWTH_RATIO: f64 = solidcore::geom::tol::LARGE_SMALL_SIZE_RATIO;
/// The gap, in body tolerances, from which the record check refuses an edge off its face: the
/// check takes no edge tolerance of `LARGE_SMALL_SIZE_RATIO` times the body's or more (`SmBrep`
/// Test #59), and the reader gives such an edge [`pcurve::SURFACE_GAP_MARGIN`] times its gap.
pub const REFUSED_GAP_RATIO: f64 = solidcore::geom::tol::LARGE_SMALL_SIZE_RATIO / pcurve::SURFACE_GAP_MARGIN;

/// A body (a solid or a sheet) assembled into a record ([`Assembly::finish`]).
#[derive(Clone, Debug)]
pub struct Solid {
    /// The reader's name for the body item the record was assembled from, as given to
    /// [`Assembly::finish`] (the STEP reader gives the solid item's entity id).
    pub item: u64,
    /// The body's name, as given to [`Assembly::finish`]; a reader may fill it in afterwards
    /// (the STEP reader puts its product's name there when the item has none).
    pub name: String,
    /// The name of the product that holds the body, when the reader knows it.
    pub product: Option<String>,
    /// The record, in the coordinates its reader gave (no placement applied).
    pub brep: Brep,
    /// Each record face's `origin` as given to [`Assembly::add_face`], in the record's face
    /// order: how the reader names the face it came from.
    pub face_origin: Vec<u64>,
    /// Each record edge's `origin` as given to [`Assembly::add_edge`] (or
    /// [`Assembly::add_edge_on`]), in the record's edge order: how the reader names the edge it
    /// is (a part of, where the assembly split one). `None` for an edge the assembly made itself
    /// (a seam on a closed surface, a sphere's meridian), which lies within one face. Empty where
    /// the seams of faces on closed surfaces were completed after the record was ordered: that
    /// rebuilds the edges, and which edge each one is is not kept.
    pub edge_origin: Vec<Option<u64>>,
    /// No shell bounds a region: a body of open shells only.
    pub sheet: bool,
    /// What was repaired or noted on the way: seams added, edges turned or merged, faces turned
    /// over, tolerances raised, and what the reader noted itself.
    pub notes: Vec<String>,
    /// The record faces turned over because their outer loop runs clockwise about the side the
    /// reader gave them, in increasing order.
    pub turned: Vec<u32>,
    /// A solid with voids whose outer shell faces out and every void into its cavity, each side
    /// certified or met by the volume estimate on the side its place gives it: its region lists
    /// the enclosing shell first, as the file declares it. A kernel importing it may keep that
    /// order rather than prove it again; whether each void lies inside the outer shell is still
    /// the modelling check's to say.
    pub enclosing_shell_first: bool,
}

/// What a body's shells make ([`Assembly::finish`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A solid: its one shell, closed, bounds its material.
    Solid,
    /// A solid with voids: its first shell is the outer one, the others bound its cavities; all
    /// closed.
    Voids,
    /// A surface model: open shells in the infinite region, and closed ones each bounding a
    /// region of its own.
    Model,
    /// A declared surface model (`SHELL_BASED_SURFACE_MODEL`): open shells in the infinite
    /// region, and closed shells each bounding a void region so they remain surface bodies
    /// rather than solids (#35269).
    Surface,
    /// A region of a general body (CADIR's, a solid's regions beside a sheet's): a solid with
    /// voids ([`Kind::Voids`]) when it has several shells and every one is closed, else a
    /// surface model ([`Kind::Model`]).
    General,
    /// A solid with faces left out (`crate::topology::read_solid_without`): its shells are
    /// sheets, but for a shell still closed, which bounds a region of its own (a void's cavity,
    /// where `voids`: the solid's shells after the first are its voids).
    Open {
        /// The solid's shells after the first are its voids.
        voids: bool,
        /// The first shell is the solid's outer one. False where every face of the outer shell
        /// was left out: then each shell is one of its voids, a cavity still.
        outer: bool,
    },
}

/// A curve the edge can be read on, and how its parameter relates to its vertices.
#[derive(Clone)]
pub struct EdgeB {
    pub curve: BCurve,
    pub interval: [f64; 2],
    pub vertices: [u32; 2],
    pub tolerance: f64,
    /// Allowance for constructing pcurves: the importer's precision plus measured gaps,
    /// independent of the sending system's possibly coarse distance uncertainty.
    pub pcurve_tolerance: f64,
    /// The curve's NURBS form and its interval there (`form::edge`), set before the pcurves.
    pub form: Option<(BCurve, [f64; 2])>,
    /// What the reader names the edge by ([`Solid::edge_origin`]); `None` for one the assembly
    /// made. A piece of a split edge keeps its edge's.
    pub origin: Option<u64>,
}

impl EdgeB {
    /// A full circle whose seam is just off the face's quarter grid can have a clipped
    /// fifth span that the spline check sees as a pole. Put the seam on the grid before
    /// making the pcurves. The circle, its winding and its sole vertex stay the same.
    /// An arc (or a full circle of four spans) with an end a rounding off the grid gets that
    /// end on it too: its form's interval would start or end a rounding inside a knot span,
    /// and the kernel's structured bound on the gap of its pcurves, which takes the curve's
    /// spans as they are, does not apply there, so each use's proof bisects (#17740: a
    /// spline circle labelled on a face's frame 1e-16 rad off its quarter line, 0.3 to 0.5 s
    /// for each use instead of under 1 ms).
    pub fn circle_ends_on_grid(&self, vertices: &[Vertex]) -> Option<[f64; 2]> {
        let BCurve::Circle { radius, .. } = &self.curve else { return None };
        let Some((BCurve::RationalSpline { knots, .. }, _)) = &self.form else { return None };
        let [first, last] = self.vertices;
        let [lo, hi] = self.interval;
        let rounding = 4.0 * f64::EPSILON * lo.abs().max(hi.abs()).max(TAU);
        let quarter = |x: f64| (x / FRAC_PI_2).round() * FRAC_PI_2;
        // Five quadratic spans have two knots per interior join and three at each end.
        let (start, end) = if first == last && knots.len() == 14 {
            if (hi - lo - TAU).abs() > rounding {
                return None;
            }
            let start = quarter(lo);
            (start, start + TAU)
        } else {
            let on = |x: f64| if (quarter(x) - x).abs() <= rounding { quarter(x) } else { x };
            (on(lo), on(hi))
        };
        if start == lo && end == hi {
            return None;
        }
        // Arc length bounds the end displacement and the clipped span's control distances.
        // Round both the angular difference and the product outward before testing the budgets.
        let angular_shift = (start - lo).abs().max((end - hi).abs()).next_up();
        let displacement = (radius * angular_shift).next_up();
        let pole_tolerance = solidcore::geom::tol::ZONE_TOL_3D / 10.0;
        let fit_budget = self.pcurve_tolerance.min(self.tolerance) / CHECKED_GAP_FACTOR;
        if !(displacement < pole_tolerance && displacement <= fit_budget) {
            return None;
        }

        let curve = CurveEval::new(&self.curve).ok()?;
        for (t, v) in [(start, first), (end, last)] {
            let vertex = vertices.get(v as usize)?;
            if !(curve.point(t)?.dist(Vec3::from(vertex.point)) <= vertex.tolerance / CHECKED_GAP_FACTOR) {
                return None;
            }
        }

        Some([start, end])
    }
}

/// A face's bound: a closed chain of edge uses (each an edge and whether the loop runs along
/// it, from its start vertex to its end), or one vertex (a pole, or an apex).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Bound {
    /// A closed chain of edge uses, in order.
    Edges(Vec<(u32, bool)>),
    /// One vertex.
    Vertex(u32),
}

#[derive(Clone)]
pub struct FaceB {
    /// What the reader names the face by in notes and refusals (`face #origin`), and what
    /// [`Solid::face_origin`] gives back.
    pub origin: u64,
    pub surface: BSurface,
    /// Relative to the surface's natural normal.
    pub loops: Vec<Bound>,
    /// The index in `loops` of the outer bound, if the reader marks one.
    pub outer: Option<usize>,
    /// The face's normal is the surface's natural normal.
    pub forward: bool,
    /// A round face's box on its label (`crate::kernel::form::extent`), once measured.
    pub extent: Option<[[f64; 2]; 2]>,
    /// The faces beside it settle which side of its loops the face is on
    /// ([`Assembly::settle_lunes`]): its box is that side's, not the nearest way round.
    pub sided: bool,
    /// The producer's own pcurves ([`Assembly::add_face_with_pcurves`]): the face's surface and
    /// edge loops as they were given, and each use's pcurve. Taken only while the surface and
    /// the loops are still those (a seam moved round a closed patch moves its parameters).
    pub given: Option<Given>,
}

/// A face's surface and edge loops as its producer gave them, and the producer's pcurve of each
/// use, where it holds one ([`Assembly::add_face_with_pcurves`]).
#[derive(Clone)]
pub struct Given {
    pub surface: BSurface,
    pub loops: Vec<Vec<(u32, bool)>>,
    pub pcurves: Vec<Vec<Option<Curve2>>>,
}

/// A surface whose record form depends on the face on it, given by its definition
/// ([`Assembly::swept_surface`]): in millimetres and radians.
#[derive(Clone, Debug, PartialEq)]
pub enum SweptSurface {
    /// `profile` moved along `direction` (a vector of any length but zero): the surface
    /// `profile(s) + t direction`. Its own normal is ∂profile × `direction`.
    LinearSweep {
        /// The profile, a record curve.
        profile: BCurve,
        /// The sweep's direction.
        direction: P3,
    },
    /// `profile` turned about the axis through `origin` along `axis` (any length but zero), the
    /// angle counter-clockwise about `axis`. Its own normal is ∂angle × ∂profile.
    Revolution {
        /// The profile, a record curve.
        profile: BCurve,
        /// A point on the axis.
        origin: P3,
        /// The axis's direction.
        axis: P3,
    },
    /// The record's circular cone (`Surface::Cone`): `radius` at the frame's origin, opening at
    /// `half_angle` along the frame's z. Its own normal is the record cone's.
    Cone {
        /// The cone's frame.
        frame: Frame,
        /// The radius at the frame's origin.
        radius: f64,
        /// The half angle.
        half_angle: f64,
    },
}

pub fn unsupported(what: impl std::fmt::Display) -> String {
    format!("not supported yet: {what}")
}

pub fn index(i: usize) -> R<u32> {
    u32::try_from(i).map_err(|_| "too many items".to_string())
}

/// A planar surface's origin and unit normal; `None` for any other surface or a degenerate plane.
pub fn plane_frame(surface: &BSurface) -> Option<(Vec3, Vec3)> {
    let (origin, n) = match surface {
        BSurface::Plane { origin, u_axis, v_axis } => (v3(*origin), v3(*u_axis).cross(v3(*v_axis))),
        BSurface::PlaneThrough { origin, u_point, v_point } => {
            let o = v3(*origin);
            (o, (v3(*u_point) - o).cross(v3(*v_point) - o))
        }
        _ => return None,
    };
    Some((origin, n.normalized()?))
}

pub fn v3(p: P3) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

/// How many roundings of a coordinate a move of the record puts on each of a line's two points:
/// a rotation sums three products per coordinate and a translation adds one more term, each
/// rounded to half an ulp; four keeps the bound above that with room.
const LINE_MOVE_ROUNDINGS: f64 = 4.0;
/// The share of the tolerance a line's rounding under a move may take before the line is held
/// from its edge's start ([`anchored_line`]): far below what the record check notices.
const LINE_ANCHOR_SHARE: f64 = 0.01;

/// A line edge's `curve` (`start + t (end - start)`) over `interval`, held from the edge's own
/// start instead when its points are so far from the edge that rounding them could move the
/// edge by more than [`LINE_ANCHOR_SHARE`] of `tolerance`: the same line, its `start` the
/// point at the interval's start, its `end` one direction on from there, and the interval
/// `[0, t1 - t0]`. `None` (keep it as given) for any other curve, an interval that is not finite,
/// and a line already held near its edge.
///
/// A producer that measures a line's parameter from a point anywhere along it (OCCT, and so
/// FreeCAD's files, hold lines that way) can hold a short edge from a point hundreds of metres
/// away, at a parameter of the same size. Each coordinate of the line's points rounds by up to
/// ε times its size whenever the record is moved (a placement), and the parameter multiplies that
/// rounding into the edge: a 0.14 mm edge held from 705 m away at t ≈ −7·10⁵ came out 2.4·10⁻⁵
/// mm off its vertex after a rotation, past the 1.5·10⁻⁵ mm the record held it to, and the record
/// was then refused. Held from its own start, the parameter is at most the edge's length over the
/// direction's, and a move rounds the edge by no more than it rounds any vertex.
///
/// The bound is `LINE_MOVE_ROUNDINGS · ε · reach · (1 + 2 |t|)`, `reach` the larger distance of
/// the two points from the origin: a point at `t` is `(1 − t) start + t end`, so the rounding of
/// `start` and `end` reaches it `|1 − t| + |t| ≤ 1 + 2 |t|` times. Only the record's coordinates
/// are rounded: the direction `end - start` is taken as the line has it.
pub fn anchored_line(curve: &BCurve, [t0, t1]: [f64; 2], tolerance: f64) -> Option<(BCurve, [f64; 2])> {
    let BCurve::Line { start, end } = curve else { return None };
    if !(t0.is_finite() && t1.is_finite() && t0 < t1) {
        return None;
    }
    let (s, e) = (v3(*start), v3(*end));
    let reach = s.len().max(e.len());
    let rounding = LINE_MOVE_ROUNDINGS * f64::EPSILON * reach * (1.0 + 2.0 * t0.abs().max(t1.abs()));
    if !(rounding > LINE_ANCHOR_SHARE * tolerance) {
        return None;
    }
    let direction = e - s;
    let from = s + direction * t0;
    let to = from + direction;
    let length = t1 - t0;
    // Both new points must be numbers, and the edge must still run forward: a line whose points
    // coincide has no direction to keep, and is left as given for the record check to name.
    if ![from.x, from.y, from.z, to.x, to.y, to.z, length].iter().all(|x| x.is_finite()) || !(length > 0.0) || !(direction.len() > 0.0) {
        return None;
    }
    // The line held anew must be the edge it was: both its ends within the share of the tolerance
    // the anchoring is for, of where the given line puts them, with every rounding made in holding
    // it anew bounded (comparing rounded ends could find them equal where the lines differ). Where
    // that bound is past the share (a direction too small for the points it is taken from, a
    // parameter so large its rounding alone is), the line is kept as given.
    if !(anchoring_bound(direction, from, to, t0, length) <= LINE_ANCHOR_SHARE * tolerance) {
        return None;
    }
    Some((BCurve::Line { start: [from.x, from.y, from.z], end: [to.x, to.y, to.z] }, [0.0, length]))
}

/// An upper bound (mm) on how far the line `from + u (to - from)`, `u` in `[0, length]`, has its
/// ends from those of the given line `start + t (end - start)`, `t` in `[t0, t0 + length]`, where
/// `direction`, `from`, `to` and `length` are [`anchored_line`]'s, each computed in floating point
/// from the given line: `direction = end - start`, `from = start + direction · t0`,
/// `to = from + direction`, `length = t1 - t0`.
///
/// Each rounding is within `u = ε/2` of its rounded result. Per coordinate, with `d` the direction's,
/// the direction is off `end - start` by `δ = u |d| (1 + 2u)`, so the start is off by
/// `|t0| δ + u |t0 d| + u |from|` (the direction's error `t0` times, the product's rounding and the
/// sum's). The far end is `from + length (to - from)` against `start + t1 (end - start)`: the start's
/// error, the direction's over the edge (`length δ`), `to`'s rounding over the edge
/// (`length u |to|`), and `length`'s own rounding along the new direction
/// (`u length (|d| + u |to|)`). The sum of the three squares is taken for each end, and the
/// larger end's distance, from those few operations, is raised by 16 ε for their own rounding.
fn anchoring_bound(direction: Vec3, from: Vec3, to: Vec3, t0: f64, length: f64) -> f64 {
    let u = f64::EPSILON / 2.0;
    let (mut start, mut end) = (0.0_f64, 0.0_f64);
    for (d, f, t) in [(direction.x, from.x, to.x), (direction.y, from.y, to.y), (direction.z, from.z, to.z)] {
        let off = u * d.abs() * (1.0 + 2.0 * u);
        let near = t0.abs() * off + u * (t0 * d).abs() + u * f.abs();
        let far = near + length * off + length * u * t.abs() + u * length * (d.abs() + u * t.abs());
        start += near * near;
        end += far * far;
    }
    start.sqrt().max(end.sqrt()) * (1.0 + 16.0 * f64::EPSILON)
}

/// A face's uses on their edges' NURBS forms, with `given` pcurves where a kernel made them.
pub fn uses_of<'e>(edges: &'e [EdgeB], edge_loops: &[Vec<(u32, bool)>], given: Option<&'e Vec<Vec<Curve2>>>) -> R<Vec<Vec<EdgeUse<'e>>>> {
    let mut uses = Vec::with_capacity(edge_loops.len());
    for (li, l) in edge_loops.iter().enumerate() {
        let mut u = Vec::with_capacity(l.len());
        for (p, &(e, forward)) in l.iter().enumerate() {
            let edge = edges.get(e as usize).ok_or("edge reference")?;
            let (curve, interval) = match &edge.form {
                Some((c, i)) => (c, *i),
                _ => (&edge.curve, edge.interval),
            };
            let given = match given {
                Some(g) => Some(g.get(li).and_then(|l| l.get(p)).ok_or("a pcurve the kernel did not make")?),
                None => None,
            };
            u.push(EdgeUse { edge: e, curve, interval, forward, tolerance: edge.pcurve_tolerance, given });
        }
        uses.push(u);
    }
    Ok(uses)
}

/// Points along a side of a spline face measured against the vertex it was made ([`side_reach`]).
const SIDE_SAMPLES: usize = 32;

/// The tolerance a vertex at `start` (its point `vertex`, its tolerance `tolerance`) needs for a
/// loop to run along the face's side through `start` in direction `d` over `[a, b]` as at a pole:
/// the least of a few steps past the side's farthest sampled point from `start` at which the
/// side, certified, stays within that of `start` ([`SurfaceEval::pole_within`], which the record
/// check asks again of the finished record: what the vertex's raised tolerance claims is that
/// certificate, not the samples). `None` unless the side's points at `SIDE_SAMPLES + 1`
/// parameters lie within `tolerance` of the vertex: a screen for a side the file made one vertex
/// (it decides only whether the certificate is asked for), and where no step's reach is certified
/// up to two and a half times the tolerance.
pub fn side_reach(surface: &SurfaceEval, start: [f64; 2], d: usize, [a, b]: [f64; 2], vertex: Vec3, tolerance: f64) -> Option<f64> {
    let at = |x: f64| {
        let mut q = start;
        *q.get_mut(d)? = x;
        surface.point(q)
    };
    let from = surface.point(start)?;
    let mut far = 0.0f64;
    for k in 0..=SIDE_SAMPLES {
        let p = at(a + (b - a) * (k as f64 / SIDE_SAMPLES as f64))?;
        if !(p.dist(vertex) <= tolerance) {
            return None;
        }
        far = far.max(p.dist(from));
    }
    [1.01, 1.1, 1.25, 1.5]
        .into_iter()
        .map(|m| (m * far).min(MAX_TOLERANCE.max(far)))
        .filter(|r| *r > 0.0 && *r <= MAX_TOLERANCE && *r <= 2.5 * tolerance)
        .find(|r| surface.pole_within(start, *r).ok().and_then(|p| p.get(d).copied()).unwrap_or(false))
}

/// The refusal of a record whose geometry disagrees with its topology: on a face (not an edge
/// alone), naming the file's face too (`face #origin`, of `face_origin`), so a reader can leave it
/// out.
pub fn disagreement(e: &solidcore_ops::record_check::Mismatch, face_origin: &[u64]) -> String {
    use solidcore_ops::record_check::Record;
    let face = match e.record {
        Record::Face(f) | Record::Use { face: f, .. } | Record::VertexLoop { face: f, .. } | Record::Loop { face: f, .. } => Some(f),
        Record::Edge(_) => None,
    };
    match face.and_then(|f| face_origin.get(f as usize)) {
        Some(o) => format!("the record's geometry disagrees: {e}: face #{o}"),
        None => format!("the record's geometry disagrees: {e}"),
    }
}

/// The interval a pcurve's control points span along `d`: the pcurve lies within it (its control
/// hull). `None` for a rational pcurve with a weight that is not positive, whose hull does not
/// enclose it, or for no control points.
pub fn pcurve_span(c: &Curve2, d: usize) -> Option<[f64; 2]> {
    let xs: Vec<f64> = match c {
        Curve2::Spline { points, .. } => points.iter().map(|p| p.get(d).copied()).collect::<Option<_>>()?,
        Curve2::RationalSpline { homogeneous, .. } => {
            homogeneous.iter().map(|h| if h[2] > 0.0 { h.get(d).map(|x| x / h[2]) } else { None }).collect::<Option<_>>()?
        }
    };
    let out = xs.iter().fold([f64::INFINITY, f64::NEG_INFINITY], |o, x| [o[0].min(*x), o[1].max(*x)]);
    (out[0] <= out[1]).then_some(out)
}

/// On a plane also a spline's knot spans' middles, where its closed-form pcurve is checked:
/// crowded knots can lie off it only between the even samples, and a plane has no bounded
/// domain for the kernel's trims to fall back on (#11652).
pub fn gap_samples(curve: &BCurve, [t0, t1]: [f64; 2], on_plane: bool) -> Vec<f64> {
    let mut ts: Vec<f64> =
        (0..=EDGE_GAP_SAMPLES).map(|k| if k == EDGE_GAP_SAMPLES { t1 } else { t0 + (t1 - t0) * (k as f64 / EDGE_GAP_SAMPLES as f64) }).collect();
    if let (true, BCurve::Spline { knots, .. } | BCurve::RationalSpline { knots, .. }) = (on_plane, curve) {
        let mut cut = vec![t0];
        cut.extend(knots.iter().copied().filter(|k| *k > t0 && *k < t1));
        cut.push(t1);
        ts.extend(cut.windows(2).filter_map(|w| match w {
            [a, b] if a < b => Some(0.5 * (a + b)),
            _ => None,
        }));
    }
    ts
}

/// A spline surface's parameter box: its knot ranges.
pub fn natural_box(s: &BSurface) -> Option<[[f64; 2]; 2]> {
    match solidcore_ops::label::surface_natural(s) {
        [Natural::Range(a, b), Natural::Range(c, d)] if [a, b, c, d].iter().all(|x| x.is_finite()) => Some([[a, b], [c, d]]),
        _ => None,
    }
}

/// The box an unbounded surface's face is trimmed within: the face's `extent`, a quarter of its
/// size (and at least ten times `tol`) wider on every side along a direction the surface does not
/// bound, its natural range along one it does. `None` for an extent that is not finite.
pub fn bounded_by(s: &BSurface, extent: [[f64; 2]; 2], tol: f64) -> Option<[[f64; 2]; 2]> {
    let natural = solidcore_ops::label::surface_natural(s);
    let mut out = extent;
    for (d, o) in out.iter_mut().enumerate() {
        let [a, b] = *o;
        if !(a.is_finite() && b.is_finite() && a <= b) {
            return None;
        }
        *o = match natural.get(d) {
            Some(Natural::Range(lo, hi)) if lo.is_finite() && hi.is_finite() => [*lo, *hi],
            _ => {
                let pad = (0.25 * (b - a)).max(10.0 * tol);
                [a - pad, b + pad]
            }
        };
    }
    Some(out)
}

/// Two edges on one line that a loop of no area runs out and back on ([`Assembly::slit_twins`]):
/// the loop's use of `x` and the other face's use of `y`, each as face, loop and place in the loop.
pub struct SlitTwins {
    pub at: (usize, usize, usize),
    pub other: (usize, usize, usize),
    pub x: u32,
    pub y: u32,
    /// `y` runs against `x`.
    pub against: bool,
}

/// How many uses in the loop are of an edge the loop uses more than once.
pub fn walked_twice(uses: &[(u32, bool)]) -> usize {
    let mut times: HashMap<u32, usize> = HashMap::new();
    for (e, _) in uses {
        *times.entry(*e).or_default() += 1;
    }
    times.into_values().filter(|n| *n > 1).sum()
}

/// Every edge of the loop is used in it exactly twice, once each way: a loop of seam uses alone.
pub fn seam_only(uses: &[(u32, bool)]) -> bool {
    let mut ways: HashMap<u32, [u32; 2]> = HashMap::with_capacity(uses.len() / 2);
    for &(e, forward) in uses {
        if let Some(n) = ways.entry(e).or_default().get_mut(usize::from(forward)) {
            *n += 1;
        }
    }
    !uses.is_empty() && ways.values().all(|n| *n == [1, 1])
}

/// The loop run the other way.
pub fn reverse(uses: &mut [(u32, bool)]) {
    uses.reverse();
    for u in uses {
        u.1 = !u.1;
    }
}

/// How far, as a share of the period, a seam's trim may lie off its surface's boundary line and
/// still be put on it ([`seat_seam_trims`]); within that the edge's tolerance decides.
const SEAM_SLIVER: f64 = 1e-3;

/// The control points of `pcurve` in (u, v), a rational one's divided out (none of weight 0).
fn pcurve_points(pcurve: &Curve2) -> Vec<[f64; 2]> {
    match pcurve {
        Curve2::Spline { points, .. } => points.clone(),
        Curve2::RationalSpline { homogeneous, .. } => homogeneous.iter().filter(|h| h[2] != 0.0).map(|h| [h[0] / h[2], h[1] / h[2]]).collect(),
    }
}

/// Coordinate `d` of the control points of `pcurve` at `which` (all, or only its first or last)
/// set to `x`, a rational one's weights kept.
fn set_pcurve_coordinate(pcurve: &mut Curve2, d: usize, x: f64, which: Option<bool>) {
    fn set(points: &mut [[f64; 3]], d: usize, x: f64) {
        for h in points {
            let w = h[2];
            if let Some(c) = h.get_mut(d) {
                *c = x * w;
            }
        }
    }
    let pick = |n: usize| -> std::ops::Range<usize> {
        match which {
            None => 0..n,
            Some(true) => 0..n.min(1),
            Some(false) => n.saturating_sub(1)..n,
        }
    };
    match pcurve {
        Curve2::Spline { points, .. } => {
            let r = pick(points.len());
            for p in points.get_mut(r).into_iter().flatten() {
                if let Some(c) = p.get_mut(d) {
                    *c = x;
                }
            }
        }
        Curve2::RationalSpline { homogeneous, .. } => {
            let r = pick(homogeneous.len());
            if let Some(points) = homogeneous.get_mut(r) {
                set(points, d, x);
            }
        }
    }
}

/// An enclosed bound, rounded up, on how far the surface under `pcurve` moves, at any parameter,
/// when `which` of its control points (all, or only its first or last) have their coordinate `d`
/// set to `line`: `None` where it is not decided (a surface that is not a spline, a weight that is
/// not positive, anything not finite) or where a moved coordinate lies further than
/// [`SEAM_SLIVER`] of the period from `line`; the move is then not made.
///
/// A B-spline (a rational one with positive weights) is a convex combination of its control
/// points, so its point at each parameter has its coordinate `d` within `o` of where it is moved
/// to (`o` the largest move of a control point), and both lie in the hull of the coordinates of
/// the control points that count there (all of them, or the pcurve's degree and one more at the
/// end that moves: the other ones' B-splines are zero there) and `line`. Across, the hull is the
/// same points' other coordinate and does not change. The surface moves by at most `o` times its
/// partial along `d` over that strip, which [`SurfaceEval::strip_shift_bound`] encloses with its
/// rounding. Where `d` is the surface's period the strip is cut at the base period's ends and each
/// part taken on the range, the part past an end one period on (the surface is closed there); the
/// parts' bounds are added, as a move crosses the boundary at most once and each part's bound is
/// for the whole of `o`. The sum and `o` are rounded up.
pub fn seating_shift(eval: &SurfaceEval, d: usize, [lo, hi]: [f64; 2], period: f64, pcurve: &Curve2, which: Option<bool>, line: f64) -> Option<f64> {
    let (knots, count) = match pcurve {
        Curve2::Spline { knots, points } => (knots.len(), points.len()),
        Curve2::RationalSpline { knots, homogeneous } => (knots.len(), homogeneous.len()),
    };
    let degree = knots.checked_sub(count.checked_add(1)?)?;
    if let Curve2::RationalSpline { homogeneous, .. } = pcurve
        && !homogeneous.iter().all(|h| h[2] > 0.0 && h[2].is_finite())
    {
        return None;
    }
    let points = pcurve_points(pcurve);
    let n = points.len();
    let reach = degree.checked_add(1)?;
    // The control points whose B-splines move the pcurve, and the ones moved.
    let (window, moved) = match which {
        None => (points.get(..)?, points.get(..)?),
        Some(true) => (points.get(..reach.min(n))?, points.get(..1)?),
        Some(false) => (points.get(n.saturating_sub(reach)..)?, points.get(n.checked_sub(1)?..)?),
    };
    let coordinate = |ps: &[[f64; 2]], e: usize| -> Option<Vec<f64>> { ps.iter().map(|p| p.get(e).copied()).collect() };
    let (xs, ys, moved) = (coordinate(window, d)?, coordinate(window, 1 - d)?, coordinate(moved, d)?);
    if !(line.is_finite() && period > 0.0 && period.is_finite() && lo.is_finite() && hi.is_finite() && xs.iter().chain(&ys).all(|x| x.is_finite())) {
        return None;
    }
    let o = moved.iter().map(|x| (x - line).abs()).fold(0.0, f64::max);
    if !(o <= SEAM_SLIVER * period) {
        return None;
    }
    let ulp = f64::EPSILON;
    let o = o * (1.0 + 4.0 * ulp);
    let a = xs.iter().copied().fold(line, f64::min);
    let b = xs.iter().copied().fold(line, f64::max);
    let across = [ys.iter().copied().fold(f64::INFINITY, f64::min), ys.iter().copied().fold(f64::NEG_INFINITY, f64::max)];
    // The strip's parts on the base period, each widened past the rounding of its ends.
    let mut parts: Vec<[f64; 2]> = Vec::new();
    if b >= lo && a <= hi {
        parts.push([a.max(lo), b.min(hi)]);
    }
    if a < lo {
        parts.push([a + period, b.min(lo) + period]);
    }
    if b > hi {
        parts.push([a.max(hi) - period, b - period]);
    }
    let pad = 8.0 * ulp * (lo.abs() + hi.abs() + period + a.abs() + b.abs());
    let mut shift = 0.0;
    for [x0, x1] in parts {
        // A part of no width holds no stretch of the move.
        if !(x0 < x1) {
            continue;
        }
        shift += eval.strip_shift_bound(d, [x0 - pad, x1 + pad], across, o).ok()?;
    }
    let shift = shift * (1.0 + 4.0 * ulp);
    shift.is_finite().then_some(shift)
}

/// Seam trims put on their surface's boundary line: on a face closed in u or v, an edge its loop
/// uses twice (a seam the file writes) whose two trims lie along the two boundary lines of the
/// surface's base period, each within a sliver of its line and, by an enclosed bound rounded up
/// over the whole trim ([`seating_shift`]), within the edge's tolerance of it on the surface, has
/// each trim made the line itself (its coordinate across the line set to the line's, along it
/// kept), and the ends of the uses on either side that meet it there put on the line too, by the
/// same test; a trim whose bound is not decided or is past the tolerance stays as it is. An edge
/// fitted to a little off the surface's own boundary (a wire's
/// seam written on its exact tube, the surface fitted 0.2 % off it) is projected a sliver across
/// the line, its trims then crossing the base period; the seam completion takes such a seam for
/// one to delete and insert again, and that insertion, which projects the face's other edges
/// afresh, can put a trim of an edge that passes close to another part of the surface there
/// (a cut almost touching the next turn of a coil) and leave the loop a period short. On the line,
/// the seam stands as the file wrote it. Returns how many trims were moved.
pub fn seat_seam_trims(brep: &mut Brep) -> usize {
    let tolerances: Vec<f64> = brep.edges.iter().map(|e| e.tolerance).collect();
    let mut seated = 0;
    for face in &mut brep.faces {
        let Ok(eval) = SurfaceEval::new(face.parameters()) else { continue };
        let dom = eval.domain();
        let seated_before = seated;
        for d in 0..2 {
            let (Some(Some(period)), Some(Some((lo, hi)))) = (dom.period.get(d).copied(), dom.range.get(d).copied()) else { continue };
            if !(period > 0.0) {
                continue;
            }
            // Whether putting `which` of `pcurve`'s control points on `line` is proved, by an enclosed
            // bound over the whole pcurve ([`seating_shift`]), to move the surface under it by no more
            // than `tol`.
            let near = |pcurve: &Curve2, which: Option<bool>, line: f64, tol: f64| -> bool {
                seating_shift(&eval, d, [lo, hi], period, pcurve, which, line).is_some_and(|shift| shift <= tol)
            };
            for l in &mut face.loops {
                let Loop::Edges { edges } = l else { continue };
                // Each seam use and the boundary line its trim lies along.
                let mut lines: Vec<(usize, u32, f64)> = Vec::new();
                for (i, u) in edges.iter().enumerate() {
                    if edges.iter().filter(|o| o.edge == u.edge).count() != 2 {
                        continue;
                    }
                    let tol = tolerances.get(u.edge as usize).copied().unwrap_or(0.0);
                    let points = pcurve_points(&u.pcurve);
                    let Some(x) = points.first().and_then(|p| p.get(d)).copied() else { continue };
                    let line = if (x - lo).abs() <= (x - hi).abs() { lo } else { hi };
                    if near(&u.pcurve, None, line, tol) {
                        lines.push((i, u.edge, line));
                    }
                }
                // Only a seam whose two uses lie on the two lines, one each.
                let seams: Vec<(usize, f64)> = lines
                    .iter()
                    .filter(|(i, e, line)| lines.iter().any(|(j, f, other)| j != i && f == e && other != line))
                    .map(|(i, _, line)| (*i, *line))
                    .collect();
                let n = edges.len();
                for (i, line) in seams {
                    let on_line = |u: &OrientedEdge| pcurve_points(&u.pcurve).iter().all(|p| p.get(d) == Some(&line));
                    if let Some(u) = edges.get_mut(i)
                        && !on_line(u)
                    {
                        set_pcurve_coordinate(&mut u.pcurve, d, line, None);
                        seated += 1;
                    }
                    // The use before ends where the seam's starts; the use after starts where it ends.
                    for (k, at_loop_end) in [(i + n - 1, true), (i + 1, false)] {
                        let Some(k) = k.checked_rem(n) else { continue };
                        if seams_at(&lines, k) {
                            continue;
                        }
                        let Some(u) = edges.get_mut(k) else { continue };
                        let tol = tolerances.get(u.edge as usize).copied().unwrap_or(0.0);
                        // The pcurve runs along its edge; the loop runs it backwards on a reversed use.
                        let first = at_loop_end != u.forward;
                        let points = pcurve_points(&u.pcurve);
                        let end = if first { points.first() } else { points.last() };
                        if let Some(p) = end
                            && p.get(d) != Some(&line)
                            && near(&u.pcurve, Some(first), line, tol)
                        {
                            set_pcurve_coordinate(&mut u.pcurve, d, line, Some(first));
                            seated += 1;
                        }
                    }
                }
            }
        }
        if seated > seated_before {
            // The face's domain is around every loop (`Face::domain`), and a trim moved to the
            // base period's boundary can lie a sliver outside the box taken before: take it again
            // from the moved pcurves, by the rule that made it. `face_domain` refuses only a face
            // without finite pcurves, which the record check rejects; the box then stays as it was.
            let pcs: Vec<Vec<Curve2>> = face
                .loops
                .iter()
                .filter_map(|l| match l {
                    Loop::Edges { edges } => Some(edges.iter().map(|u| u.pcurve.clone()).collect()),
                    Loop::Vertex { .. } => None,
                })
                .collect();
            if let Ok(domain) = face_domain(face.parameters(), &pcs) {
                face.domain = domain;
            }
        }
    }
    seated
}

/// The closed spline patches started elsewhere, off the faces whose trims leave their base
/// period: on a face of its own spline surface (no separate NURBS form) closed exactly along a
/// direction, whose loops' pcurves (lifted continuously round the closed direction, as the trims
/// are made) leave the surface's parameter range along it, the surface is started instead in the
/// middle of the widest gap the loops leave round it ([`reseam`]), which leaves it the same
/// surface, and every pcurve of the face is moved the whole number of periods that puts the loops
/// inside the new range. The face is then the same face, its trims on its surface's range, with
/// no seam to complete. A face whose loops leave no gap round the closed direction, or whose
/// surface cannot be started elsewhere, stays as it is. Returns how many faces were moved.
///
/// The seam completion is the first answer to such a face; this is the one where it fails: a
/// split line that meets the seam at a vertex at one end and runs off it at the other (the
/// completion's pieces then end a whole period apart), or one a hair inside it (the completion
/// leaves a trim crossing the base period). Kept as lifted, a face lying half a period and more
/// past its surface's range is measured on the surface's polynomial continuation past it, not
/// on the surface: a closed body of the wrong volume.
pub fn start_patches_off_faces(brep: &mut Brep) -> usize {
    let mut moved = 0;
    for face in &mut brep.faces {
        if face.nurbs.is_some() {
            continue;
        }
        let Ok(eval) = SurfaceEval::new(&face.surface) else { continue };
        let dom = eval.domain();
        for d in 0..2 {
            let (Some(Some(period)), Some(Some((lo, hi)))) = (dom.period.get(d).copied(), dom.range.get(d).copied()) else { continue };
            if !(period > 0.0 && period.is_finite()) {
                continue;
            }
            let spans: Option<Vec<[f64; 2]>> = face
                .loops
                .iter()
                .filter_map(|l| match l {
                    Loop::Edges { edges } => Some(edges),
                    Loop::Vertex { .. } => None,
                })
                .flatten()
                .map(|u| pcurve_span(&u.pcurve, d))
                .collect();
            let Some(spans) = spans else { continue };
            let (Some(first), Some(last)) = (spans.iter().map(|s| s[0]).min_by(f64::total_cmp), spans.iter().map(|s| s[1]).max_by(f64::total_cmp))
            else {
                continue;
            };
            let round = 1e-9 * period;
            if first >= lo - round && last <= hi + round {
                continue;
            }
            // The lifted loops are connected and leave a gap round the period, so a whole number
            // of periods puts all of them inside the new range `[at, at + period]`.
            let Some(at) = reseam::gap_middle_of(&spans, [lo, hi]) else { continue };
            let Some(surface) = reseam::reseamed(&face.surface, d, at) else { continue };
            let shift = -((first - at) / period).floor() * period;
            if !(first + shift >= at && last + shift <= at + period) {
                continue;
            }
            for l in &mut face.loops {
                let Loop::Edges { edges } = l else { continue };
                for u in edges {
                    shift_pcurve(&mut u.pcurve, d, shift);
                }
            }
            face.surface = surface;
            let pcs: Vec<Vec<Curve2>> = face
                .loops
                .iter()
                .filter_map(|l| match l {
                    Loop::Edges { edges } => Some(edges.iter().map(|u| u.pcurve.clone()).collect()),
                    Loop::Vertex { .. } => None,
                })
                .collect();
            if let Ok(domain) = face_domain(&face.surface, &pcs) {
                face.domain = domain;
            }
            moved += 1;
            // One direction per face: the surface is now another, its range the new one.
            break;
        }
    }
    moved
}

/// The first face on its own spline surface (no separate NURBS form) with a trim lying wholly
/// past the surface's parameter range along a closed direction (beyond the period's rounding):
/// a face whose trims, lifted round the period, were kept off the base period, where the spline
/// has no points of its own, only its last span's polynomial carried on.
pub fn face_with_trim_past_range(brep: &Brep) -> Option<usize> {
    brep.faces.iter().position(|face| {
        if face.nurbs.is_some() {
            return false;
        }
        let Ok(eval) = SurfaceEval::new(&face.surface) else { return false };
        let dom = eval.domain();
        (0..2).any(|d| {
            let (Some(Some(period)), Some(Some((lo, hi)))) = (dom.period.get(d).copied(), dom.range.get(d).copied()) else { return false };
            let round = 1e-9 * period.abs();
            face.loops.iter().any(|l| match l {
                Loop::Edges { edges } => edges.iter().any(|u| pcurve_span(&u.pcurve, d).is_some_and(|[a, b]| a > hi + round || b < lo - round)),
                Loop::Vertex { .. } => false,
            })
        })
    })
}

/// Coordinate `d` of every control point of `pcurve` moved by `by`, a rational one's weights kept.
pub fn shift_pcurve(pcurve: &mut Curve2, d: usize, by: f64) {
    match pcurve {
        Curve2::Spline { points, .. } => {
            for p in points {
                if let Some(c) = p.get_mut(d) {
                    *c += by;
                }
            }
        }
        Curve2::RationalSpline { homogeneous, .. } => {
            for h in homogeneous {
                let w = h[2];
                if let Some(c) = h.get_mut(d) {
                    *c += by * w;
                }
            }
        }
    }
}

/// Whether use `k` of a loop is one of the seam uses in `lines`.
fn seams_at(lines: &[(usize, u32, f64)], k: usize) -> bool {
    lines.iter().any(|(i, _, _)| *i == k)
}

pub fn natural_periods(s: &BSurface) -> [bool; 2] {
    solidcore_ops::label::surface_natural(s).map(|n| matches!(n, Natural::Periodic))
}

/// The signed area a loop encloses in (u, v) (positive counter-clockwise), or `None` when it
/// does not close there (it winds around a periodic direction) or is degenerate.
pub fn loop_area(l: &[(u32, bool)], pcs: &[Curve2], periodic: [bool; 2]) -> Option<f64> {
    loop_area_sampled(l, pcs, periodic, 16)
}

/// The loop that encloses the most, by `sizes` (`(area, error estimate)` per loop, `None` for one
/// that doesn't close): only when its lead over every other loop is more than their error
/// estimates together and rounding. `None` when the areas can't tell; the file's own outer bound
/// (`FACE_OUTER_BOUND`, the file's declaration of which loop is outer) then decides.
pub fn largest_loop(sizes: &[Option<(f64, f64)>]) -> Option<usize> {
    let known: Vec<(usize, f64, f64)> = sizes.iter().enumerate().filter_map(|(i, s)| s.map(|(a, e)| (i, a.abs(), e))).collect();
    let &(best, area, error) = known.iter().max_by(|a, b| a.1.total_cmp(&b.1))?;
    let certain = known.iter().all(|&(i, other, other_error)| i == best || area - error > other + other_error + 4.0 * f64::EPSILON * (area + other));
    certain.then_some(best)
}

/// The signed area a closed loop of pcurves encloses in (u, v), integrated along the curves, and
/// an estimate of the integration's error: half of the integral of `(u - u0) dv - (v - v0) du`
/// (Green), with `(u0, v0)` the loop's first point. Each edge is integrated knot span by knot span
/// (the curve is smooth within a span) by an eight-point Gauss–Legendre rule, exact on a polynomial
/// span of degree at most [`GREEN_EXACT_DEGREE`] (halved once, the halves' disagreement its rounding
/// error), adaptive on a rational one: a piece is halved until its halves agree with it, so a rational arc is measured to rounding however its
/// parameter runs, and where the halving budget ends first the disagreement left is the reported
/// error. Halves agree once they differ by rounding: relative to the piece, or to `scale` (the
/// loop's rough area, [`loop_area`]) for a piece that adds little. A gap between one edge's end
/// and the next edge's start (within the file's tolerance) is closed by a straight chord. `None`
/// for a malformed pcurve. Only call it on a loop [`loop_area`] found closed.
pub fn loop_area_integrated(l: &[(u32, bool)], pcs: &[Curve2], scale: f64) -> Option<(f64, f64)> {
    loop_area_pieces(l, pcs, scale).map(|(area, _)| area)
}

/// [`loop_area_integrated`] and the pieces of curve it integrated (each by one eight-point rule).
pub fn loop_area_pieces(l: &[(u32, bool)], pcs: &[Curve2], scale: f64) -> Option<((f64, f64), usize)> {
    let floor = 1e-15 * scale;
    let mut pieces = 0usize;
    let ends = |c: &Curve2, forward: bool| -> Option<([f64; 2], [f64; 2])> {
        let [a, b] = c.interval()?;
        let (p, q) = (solidcore_ops::pcurve::eval(c, a)?, solidcore_ops::pcurve::eval(c, b)?);
        Some(if forward { (p, q) } else { (q, p) })
    };
    let (&(_, first_forward), first_curve) = (l.first()?, pcs.first()?);
    let origin = ends(first_curve, first_forward)?.0;
    let cross = |p: [f64; 2], q: [f64; 2]| (p[0] - origin[0]) * (q[1] - origin[1]) - (q[0] - origin[0]) * (p[1] - origin[1]);
    let mut budget = GREEN_BUDGET;
    let (mut twice, mut error) = (0.0, 0.0);
    let mut previous_end: Option<[f64; 2]> = None;
    for (&(_, forward), c) in l.iter().zip(pcs) {
        let [t0, t1] = c.interval()?;
        // the kernel's form once for the edge: each point converted again would copy the whole
        // curve, and a fitted pcurve of thousands of spans is evaluated thousands of times
        let kc = solidcore_convert::curve2(c);
        let knots = match c {
            Curve2::Spline { knots, .. } | Curve2::RationalSpline { knots, .. } => knots,
        };
        // A polynomial piece of degree p has a Green integrand of degree 2p - 1, which the
        // eight-point rule takes exactly up to p = 8: its halves differ from it by rounding alone,
        // which halving again only repeats (where the evaluations round, down to the depth or the
        // budget). One halving then, its disagreement the error; a rational piece is refined as
        // before.
        let exact = match c {
            Curve2::Spline { knots, points } => knots.len().checked_sub(points.len() + 1).is_some_and(|p| p <= GREEN_EXACT_DEGREE),
            Curve2::RationalSpline { .. } => false,
        };
        let depth = if exact { 0 } else { GREEN_DEPTH };
        let mut breaks = vec![t0];
        breaks.extend(knots.iter().copied().filter(|k| *k > t0 && *k < t1));
        breaks.push(t1);
        breaks.dedup();
        let mut edge = 0.0;
        for span in breaks.windows(2) {
            let (a, b) = (*span.first()?, *span.get(1)?);
            let whole = green_piece(&kc, origin, a, b)?;
            pieces += 1;
            let (value, e) = green_adaptive(&kc, origin, [a, b], whole, floor, depth, &mut budget)?;
            edge += value;
            error += e;
        }
        let (start, end) = ends(c, forward)?;
        if let Some(prev) = previous_end {
            twice += cross(prev, start);
        }
        twice += if forward { edge } else { -edge };
        previous_end = Some(end);
    }
    twice += cross(previous_end?, origin);
    let pieces = pieces + (GREEN_BUDGET - budget);
    (twice.is_finite() && error.is_finite()).then_some(((0.5 * twice, 0.5 * error), pieces))
}

/// Most halvings of one piece in [`loop_area_integrated`].
const GREEN_DEPTH: u32 = 40;
/// The highest degree of a polynomial pcurve whose Green integrand (degree `2p - 1`) the
/// eight-point Gauss–Legendre rule of [`green_piece`] integrates exactly (degree 15).
const GREEN_EXACT_DEGREE: usize = 8;
/// Most pieces [`loop_area_integrated`] integrates for one loop.
const GREEN_BUDGET: usize = 100_000;

/// `(u - u0) v' - (v - v0) u'` of `c` over `[a, b]` by eight-point Gauss–Legendre.
fn green_piece(c: &solidcore::eval::Curve2, origin: [f64; 2], a: f64, b: f64) -> Option<f64> {
    const NODES: &[f64] = &[0.1834346424956498, 0.525532409916329, 0.7966664774136267, 0.9602898564975363];
    const WEIGHTS: &[f64] = &[0.362683783378362, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
    let (mid, half) = (0.5 * (a + b), 0.5 * (b - a));
    let mut sum = 0.0;
    for (x, w) in NODES.iter().zip(WEIGHTS) {
        for t in [mid - half * x, mid + half * x] {
            let (p, d) = solidcore::eval::pcurve::eval_d1(c, t)?;
            sum += w * half * ((p[0] - origin[0]) * d[1] - (p[1] - origin[1]) * d[0]);
        }
    }
    Some(sum)
}

/// [`green_piece`] over `[a, b]` (`whole` its value there) refined by halving until the halves
/// agree with the whole to rounding (relative, or within `floor`), at most `depth` times and within
/// `budget` pieces: the value, and the disagreement left where the refining ended early.
fn green_adaptive(
    c: &solidcore::eval::Curve2,
    origin: [f64; 2],
    [a, b]: [f64; 2],
    whole: f64,
    floor: f64,
    depth: u32,
    budget: &mut usize,
) -> Option<(f64, f64)> {
    let m = 0.5 * (a + b);
    let (left, right) = (green_piece(c, origin, a, m)?, green_piece(c, origin, m, b)?);
    *budget = budget.saturating_sub(2);
    let halves = left + right;
    let gap = (halves - whole).abs();
    if gap <= 1e-13 * (left.abs() + right.abs()) + floor || depth == 0 || *budget == 0 {
        return Some((halves, gap));
    }
    let (l, el) = green_adaptive(c, origin, [a, m], left, floor, depth - 1, budget)?;
    let (r, er) = green_adaptive(c, origin, [m, b], right, floor, depth - 1, budget)?;
    Some((l + r, el + er))
}

/// [`loop_area`] with `steps` chords on each edge. A rational arc sampled evenly in its parameter
/// is not sampled evenly in its angle, so a coarse polygon of one circle can be a percent smaller
/// than a polygon of another circle of nearly the same size; telling nested loops apart by their
/// size takes a finer one.
fn loop_area_sampled(l: &[(u32, bool)], pcs: &[Curve2], periodic: [bool; 2], steps: u32) -> Option<f64> {
    let steps = steps.max(1);
    let mut pts: Vec<[f64; 2]> = Vec::new();
    for (&(_, forward), c) in l.iter().zip(pcs) {
        let [a, b] = c.interval()?;
        for k in 0..=steps {
            let s = f64::from(k) / f64::from(steps);
            let t = if forward { a + (b - a) * s } else { b - (b - a) * s };
            pts.push(solidcore_ops::pcurve::eval(c, t)?);
        }
    }
    let (first, last) = (*pts.first()?, *pts.last()?);
    for d in 0..2 {
        if periodic.get(d).copied().unwrap_or(false) && (first.get(d)? - last.get(d)?).abs() > 1.0 {
            return None;
        }
    }
    let mut area = 0.0;
    let mut magnitude = 0.0;
    for w in pts.windows(2) {
        let (p, q) = (w.first()?, w.get(1)?);
        let c = (p[0] - first[0]) * (q[1] - first[1]) - (q[0] - first[0]) * (p[1] - first[1]);
        area += c;
        magnitude += c.abs();
    }
    (area.abs() > 1e-9 * magnitude && magnitude > 0.0).then_some(0.5 * area)
}

/// The parameters `tolerance` (mm) moves a face on `label` over the height `v` by, along its two
/// directions: the angle on the widest circle of the face about the axis (a cylinder or cone), and
/// on a sphere's meridian or a torus's tube; along a cylinder's or cone's height, the height that
/// moves the surface by `tolerance` along its line (the whole of it on a cylinder, its cosine of
/// the half angle on a cone). `form::surface_within` ends a face's form on a quarter line its
/// domain ends within these angles of, and at the heights its domain ends at (on a cone's apex
/// where a height lies within this reach of it); zero along another direction.
fn form_reach(label: &BSurface, v: [f64; 2], tolerance: f64) -> [f64; 2] {
    let reach = |radius: f64| if tolerance > 0.0 && radius > 0.0 && radius.is_finite() { tolerance / radius } else { 0.0 };
    let along = |cosine: f64| if tolerance > 0.0 && cosine.is_finite() { tolerance * cosine } else { 0.0 };
    match label {
        BSurface::Cylinder { radius, .. } => [reach(radius.abs()), along(1.0)],
        BSurface::Cone { radius_at_origin, half_angle, .. } => {
            let slope = det::tan(*half_angle);
            [reach(v.iter().map(|h| (radius_at_origin + h * slope).abs()).fold(0.0, f64::max)), along(det::cos(*half_angle).abs())]
        }
        BSurface::Sphere { radius, .. } => [reach(radius.abs()), reach(radius.abs())],
        BSurface::Torus { major_radius, minor_radius, .. } => [reach(major_radius.abs() + minor_radius.abs()), reach(minor_radius.abs())],
        _ => [0.0, 0.0],
    }
}

/// A face's pcurves on the form `form::surface_within` made for it (`form`, over `domain` on
/// the label `label`), put on the form's range. Where the domain ends within `tolerance` of a
/// quarter's end the form ends there, but the boundary still lies where its edges do, as much as
/// `tolerance` past it: a pcurve control point past the form's end by no more than the form
/// parameter of that angle (less than the angle: a quarter's parameter changes by at most 1/√2
/// per radian, [`form_reach`]) is moved onto the end. Along a cylinder's or cone's height the form
/// ends where the domain does (or on a cone's apex, where the domain ends that near it), and a pcurve fitted a few µm past it (an edge's end that lies
/// within its tolerance of the vertex, not on it, or a rim whose middle rises a little over the
/// face) is moved onto it where that height moves the surface by no more than `tolerance`. There a
/// point is moved together with the points beside a joint it is part of ([`joint_groups`]), all by
/// the move the farthest of them needs: a B-spline turns only at a knot of its degree's
/// multiplicity, at the joint point, where the points either side of it are in line, and moving
/// some of the three and not the others would put a corner in a smooth pcurve (a kink SMLib's
/// check refuses), while the three moved alike stay in line. A group moves so only where that one
/// move lands every point of it on the range, within each one's share of the reach. One shift puts
/// all of a group on the range only when the group spans no more of the height than the range
/// does, and then the farthest point's own move is such a shift. Otherwise no shift does: the
/// points past the end are moved on their own, as a point of no joint is, so the pcurve still lies
/// on the form but may turn at that joint (a group as tall as the face is, within one reach: a face
/// about as tall as its tolerance). A B-spline is a convex combination of its control points, so
/// each pcurve whose points are all moved onto the range then lies on the form, and the face's
/// domain, which ends at the form's, holds it (SMLib's check refuses a pcurve past its face's
/// domain); the pcurve moves by no more than its points did, a gap the edges' tolerances are
/// measured to cover (`raise_edges`). A point further out than its share of the reach is left as
/// it is, for the record check to refuse. The number of control point coordinates moved.
/// Extend a cylinder or cone NURBS form's linear height (`v`) range to cover pcurve control points
/// that lie slightly outside `[v0, v1]` (within [`form_reach`]'s height allowance and strictly clear
/// of a cone's apex), keeping `u_knots` and the `(u, v)` parametrisation unchanged.
pub fn widen_linear_height_form(
    label: &BSurface,
    form: &BSurface,
    domain: [[f64; 2]; 2],
    tolerance: f64,
    pcs: &[Vec<Curve2>],
) -> Option<(BSurface, [f64; 2])> {
    let cone_params = match label {
        BSurface::Cylinder { .. } => None,
        BSurface::Cone { radius_at_origin, half_angle, .. } => Some((*radius_at_origin, det::tan(*half_angle))),
        _ => return None,
    };
    let BSurface::RationalSpline { u_knots, v_knots, homogeneous } = form else {
        return None;
    };
    let [v0, v0_dup, v1_dup, v1] = *v_knots.as_slice() else {
        return None;
    };
    if v0 != v0_dup || v1 != v1_dup || !(v0.is_finite() && v1.is_finite() && v1 > v0) {
        return None;
    }
    if homogeneous.is_empty() || homogeneous.iter().any(|row| row.len() != 2) {
        return None;
    }
    let reach = form_reach(label, domain[1], tolerance)[1];
    if !(reach.is_finite() && reach > 0.0) {
        return None;
    }
    let (mut new_v0, mut new_v1) = (v0, v1);
    for c in pcs.iter().flatten() {
        let mut consider = |v: f64| {
            if !v.is_finite() {
                return;
            }
            if v < new_v0 && v0 - v <= reach {
                new_v0 = v;
            } else if v > new_v1 && v - v1 <= reach {
                new_v1 = v;
            }
        };
        match c {
            Curve2::Spline { points, .. } => {
                for p in points {
                    consider(p[1]);
                }
            }
            Curve2::RationalSpline { homogeneous, .. } => {
                for h in homogeneous {
                    if h[2].is_finite() && h[2] > 0.0 {
                        consider(h[1] / h[2]);
                    }
                }
            }
        }
    }
    if new_v0 == v0 && new_v1 == v1 {
        return None;
    }
    // Keep a cone strictly on the same nappe, away from its apex.
    if let Some((r0, slope)) = cone_params {
        let r_old_lo = r0 + v0 * slope;
        let r_old_hi = r0 + v1 * slope;
        let max_r = r_old_lo.abs().max(r_old_hi.abs());
        let min_r = 1e-6 * max_r;
        let r_new_lo = r0 + new_v0 * slope;
        let r_new_hi = r0 + new_v1 * slope;
        let sign = if r_old_lo + r_old_hi >= 0.0 { 1.0 } else { -1.0 };
        if !(r_new_lo * sign > min_r) {
            new_v0 = v0;
        }
        if !(r_new_hi * sign > min_r) {
            new_v1 = v1;
        }
        if new_v0 == v0 && new_v1 == v1 {
            return None;
        }
    }
    let span = v1 - v0;
    let s0 = (new_v0 - v0) / span;
    let s1 = (new_v1 - v0) / span;
    let widened: Vec<Vec<[f64; 4]>> = homogeneous
        .iter()
        .map(|row| {
            let [a, b] = *row.as_slice() else {
                return None;
            };
            let (wa, wb) = (a[3], b[3]);
            if !(wa.is_finite() && wb.is_finite() && wa > 0.0 && wb > 0.0 && (wa - wb).abs() <= 1e-12 * wa.max(wb)) {
                return None;
            }
            let pa = [a[0] / wa, a[1] / wa, a[2] / wa];
            let pb = [b[0] / wb, b[1] / wb, b[2] / wb];
            let lerp = |s: f64, w: f64| [(pa[0] + (pb[0] - pa[0]) * s) * w, (pa[1] + (pb[1] - pa[1]) * s) * w, (pa[2] + (pb[2] - pa[2]) * s) * w, w];
            Some(vec![lerp(s0, wa), lerp(s1, wb)])
        })
        .collect::<Option<Vec<_>>>()?;
    Some((
        BSurface::RationalSpline { u_knots: u_knots.clone(), v_knots: vec![new_v0, new_v0, new_v1, new_v1], homogeneous: widened },
        [new_v0, new_v1],
    ))
}

pub fn onto_form(form: &BSurface, label: &BSurface, domain: [[f64; 2]; 2], tolerance: f64, pcs: &mut [Vec<Curve2>]) -> usize {
    let reach = form_reach(label, domain[1], tolerance);
    let ranges = solidcore_ops::label::surface_natural(form);
    let height = matches!(label, BSurface::Cylinder { .. } | BSurface::Cone { .. });
    let mut moved = 0;
    for c in pcs.iter_mut().flatten() {
        let (joints, mut points) = match &*c {
            Curve2::Spline { knots, points } => (joint_groups(knots, points.len()), points.iter().map(|p| Some(*p)).collect::<Vec<_>>()),
            Curve2::RationalSpline { knots, homogeneous } => {
                (joint_groups(knots, homogeneous.len()), homogeneous.iter().map(|h| (h[2] > 0.0).then(|| [h[0] / h[2], h[1] / h[2]])).collect())
            }
        };
        let singles: Vec<Vec<usize>> = (0..points.len()).map(|i| vec![i]).collect();
        // A move along one direction by its whole reach moves the surface by up to `tolerance`;
        // moves along both add (the triangle inequality), so a point is moved along a second
        // direction only while the two moves' shares of their reaches sum to at most one.
        let mut spent = vec![0.0_f64; points.len()];
        for (d, reach) in reach.iter().enumerate() {
            let Some(Natural::Range(a, b)) = ranges.get(d) else { continue };
            if *reach <= 0.0 {
                continue;
            }
            // The end a point lies past, and the move onto it.
            let past = |p: Option<[f64; 2]>| {
                let x = p?.get(d).copied()?;
                if x < *a {
                    Some((*a, *a - x))
                } else if x > *b {
                    Some((*b, *b - x))
                } else {
                    None
                }
            };
            for group in if height && d == 1 { &joints } else { &singles } {
                let needs: Vec<(usize, f64, f64)> =
                    group.iter().filter_map(|&i| past(points.get(i).copied().flatten()).map(|(end, by)| (i, end, by))).collect();
                let Some(&(far, end, by)) = needs.iter().max_by(|x, y| x.2.abs().total_cmp(&y.2.abs())) else { continue };
                let share = by.abs() / *reach;
                let fits = |i: usize| spent.get(i).is_some_and(|s| s + share <= 1.0);
                // (where the point lands, the farthest one exactly on its end)
                let lands = |i: usize| {
                    points.get(i).copied().flatten().and_then(|p| p.get(d).copied()).is_some_and(|x| {
                        let y = if i == far { end } else { x + by };
                        *a <= y && y <= *b
                    })
                };
                let together = needs.iter().all(|n| n.2.signum() == by.signum()) && group.iter().all(|&i| fits(i) && lands(i));
                if together {
                    for &i in group {
                        let (Some(Some(p)), Some(s)) = (points.get_mut(i), spent.get_mut(i)) else { continue };
                        let Some(x) = p.get_mut(d) else { continue };
                        *x = if i == far { end } else { *x + by };
                        *s += share;
                        moved += 1;
                    }
                    continue;
                }
                // No one move lands the whole group on the range: each point past an end alone.
                for &(i, end, by) in &needs {
                    let share = by.abs() / *reach;
                    let (Some(Some(p)), Some(s)) = (points.get_mut(i), spent.get_mut(i)) else { continue };
                    let Some(x) = p.get_mut(d) else { continue };
                    if *s + share <= 1.0 {
                        *x = end;
                        *s += share;
                        moved += 1;
                    }
                }
            }
        }
        match c {
            Curve2::Spline { points: out, .. } => {
                for (o, p) in out.iter_mut().zip(&points) {
                    if let Some(p) = p {
                        *o = *p;
                    }
                }
            }
            Curve2::RationalSpline { homogeneous, .. } => {
                for (h, p) in homogeneous.iter_mut().zip(&points) {
                    let Some(p) = p else { continue };
                    if *p != [h[0] / h[2], h[1] / h[2]] {
                        (h[0], h[1]) = (p[0] * h[2], p[1] * h[2]);
                    }
                }
            }
        }
    }
    moved
}

/// The control points of a pcurve of `count` points on `knots` that [`onto_form`] moves together:
/// at each interior knot of the degree's multiplicity (where the curve is a chain of Bézier pieces
/// and may turn), the joint point and the points either side of it, merged where two such
/// groups share a point (a quadratic's or a polyline's); every other point alone. Every point is
/// in one group, the groups in the order of their points; all alone where the knots do not fit
/// the count. Joints come in the knots' order and two groups share a point only when they are
/// consecutive, so each group is a run of consecutive points, found in one pass.
pub fn joint_groups(knots: &[f64], count: usize) -> Vec<Vec<usize>> {
    // each joint's run `[first, last]` of points, a run that reaches the one before joined to it
    let mut runs: Vec<[usize; 2]> = Vec::new();
    if let Some(degree) = knots.len().checked_sub(count + 1).filter(|d| *d > 0) {
        let mut i = degree + 1;
        while let Some(&k) = knots.get(i).filter(|_| i < count) {
            let m = knots.iter().skip(i).take_while(|&&x| x == k).count();
            if m == degree && i >= 2 {
                // The joint is point i - 1, between points i - 2 and i: one group.
                match runs.last_mut() {
                    Some(last) if last[1] >= i - 2 => last[1] = i,
                    _ => runs.push([i - 2, i]),
                }
            }
            i += m.max(1);
        }
    }
    let mut out: Vec<Vec<usize>> = Vec::new();
    let mut next = 0;
    for [first, last] in runs {
        out.extend((next..first).map(|j| vec![j]));
        out.push((first..=last).collect());
        next = last + 1;
    }
    out.extend((next..count).map(|j| vec![j]));
    out
}

/// A spline face's pcurves put on the surface's knot range where they run a little past it, when
/// that moves the surface within their edge's tolerance (`tolerances`, as `pcs`): the parameter
/// tolerance that edge has on this patch. The kernel moves the control points and proves the
/// bound, along u and v at once ([`SurfaceEval::pcurve_onto_knots`]); the gap to the edge is then
/// measured and covered (`raise_edges`). A pcurve it refuses (farther past, past both ranges of
/// a rational patch, or on a closed patch) is left as it is: the patch is continued to reach it
/// where it can be ([`extend`]), else the record check refuses it. The number of moves made.
pub fn onto_knots(surface: &BSurface, tolerances: &[Vec<f64>], pcs: &mut [Vec<Curve2>]) -> usize {
    let Ok(on) = SurfaceEval::new(surface) else { return 0 };
    let mut moved = 0;
    for (tl, pc) in tolerances.iter().zip(pcs.iter_mut()) {
        for (&tolerance, c) in tl.iter().zip(pc.iter_mut()) {
            if let Ok(Some((onto, _))) = on.pcurve_onto_knots(c, tolerance) {
                *c = onto;
                moved += 1;
            }
        }
    }
    moved
}

/// The parameter box around every pcurve's control points (`[[u_lo, u_hi], [v_lo, v_hi]]`): a
/// pcurve lies within it. Empty (lows above highs) where there are none.
pub fn pcurve_box(pcs: &[Vec<Curve2>]) -> [[f64; 2]; 2] {
    let mut out = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
    for c in pcs.iter().flatten() {
        let pts: Vec<[f64; 2]> = match c {
            Curve2::Spline { points, .. } => points.clone(),
            Curve2::RationalSpline { homogeneous, .. } => homogeneous.iter().filter(|h| h[2] > 0.0).map(|h| [h[0] / h[2], h[1] / h[2]]).collect(),
        };
        for p in pts {
            for (o, x) in out.iter_mut().zip(p) {
                o[0] = o[0].min(x);
                o[1] = o[1].max(x);
            }
        }
    }
    out
}

/// A face's pcurves on a surface that closes on itself (`surface`, its loops `edge_loops`, as
/// `pcs`) put on the surface's range along each closed direction where the fit leaves one past
/// it by more than a billionth of the period (as the base period holds a trim, and the seam
/// completion moves a trim further out by whole periods), but by no more than the use misses
/// the uses beside it in its loop at its own two vertices: its control points past an end move
/// onto that end. Left there, the seam completion moves the use a whole period, to the seam's
/// other side, a period from the uses it joins (face #553893 of the Pro Shop file, a period of
/// 0.0215 and a seam use 4.3e-11 past it). A use further past crosses the seam, and a loop of
/// one use has no neighbour: those stay. The miss counts only the uses beside it that end on the
/// seam, and a use with none stays: in a loop lifted past the seam, whose next use starts a turn
/// back (as at a sphere's pole), that jump is no rounding, and put on the seam the use would lie
/// a quarter turn from its edge. The miss is taken around the period, the seam's two sides being
/// one place: a use from one side beside a use ending on the other misses it by nothing. A
/// B-spline is a convex combination of its control points, so the pcurve then lies on the range,
/// and moves by no more than its points did; the gap to the edge is measured and covered
/// (`raise_edges`). The number of uses moved.
pub fn onto_seam(surface: &BSurface, edge_loops: &[Vec<(u32, bool)>], pcs: &mut [Vec<Curve2>]) -> usize {
    let Ok(on) = SurfaceEval::new(surface) else { return 0 };
    let domain = on.domain();
    let mut moved = 0;
    for (l, pc) in edge_loops.iter().zip(pcs.iter_mut()) {
        let n = pc.len();
        if n < 2 || l.len() != n {
            continue;
        }
        // Where each use starts and ends, in the loop's direction.
        let ends: Vec<Option<([f64; 2], [f64; 2])>> = l
            .iter()
            .zip(pc.iter())
            .map(|(&(_, forward), c)| {
                let [a, b] = c.interval()?;
                let (s, e) = (solidcore_ops::pcurve::eval(c, a)?, solidcore_ops::pcurve::eval(c, b)?);
                Some(if forward { (s, e) } else { (e, s) })
            })
            .collect();
        for d in 0..2 {
            let (Some(Some(period)), Some(Some((lo, hi)))) = (domain.period.get(d), domain.range.get(d)) else { continue };
            let (lo, hi) = (lo.min(*hi), lo.max(*hi));
            let round = 1e-9 * period;
            if !(round > 0.0 && lo.is_finite() && hi.is_finite()) {
                continue;
            }
            for k in 0..n {
                let (Some(before), Some(after)) = ((k + n - 1).checked_rem(n), (k + 1).checked_rem(n)) else {
                    continue;
                };
                let (Some(Some((start, end))), Some(Some((_, prev_end))), Some(Some((next_start, _)))) =
                    (ends.get(k), ends.get(before), ends.get(after))
                else {
                    continue;
                };
                // How far it misses the uses beside it that end on the seam, at its vertices, as
                // points on the surface (the seam's two sides, `lo` and `hi`, are one place, so a
                // use from `hi` beside one ending at `lo` misses it by nothing, not a turn); none
                // of them on the seam, it stays.
                let at = |q: &[f64; 2]| q.get(d).copied().unwrap_or(f64::NAN);
                let on_end = |x: f64| (x - lo).abs() <= round || (x - hi).abs() <= round;
                let apart = |a: f64, b: f64| {
                    let r = (a - b).rem_euclid(*period);
                    r.min(*period - r)
                };
                let misses: Vec<f64> = [(at(start), at(prev_end)), (at(end), at(next_start))]
                    .into_iter()
                    .filter(|&(_, beside)| on_end(beside))
                    .map(|(own, beside)| apart(own, beside))
                    .collect();
                if misses.is_empty() {
                    continue;
                }
                let miss = misses.into_iter().fold(0.0f64, f64::max);
                let Some(c) = pc.get_mut(k) else { continue };
                let xs: Vec<f64> = control_points(c).iter().map(at).collect();
                let past = xs.iter().fold(0.0f64, |m, &x| m.max(lo - x).max(x - hi));
                if !(past > round && past <= miss) {
                    continue;
                }
                let onto = |x: f64| x.max(lo).min(hi);
                match c {
                    Curve2::Spline { points, .. } => points.iter_mut().filter_map(|p| p.get_mut(d)).for_each(|x| *x = onto(*x)),
                    Curve2::RationalSpline { homogeneous, .. } => {
                        for h in homogeneous.iter_mut().filter(|h| h[2] > 0.0) {
                            let w = h[2];
                            if let Some(x) = h.get_mut(d) {
                                let y = onto(*x / w);
                                if y != *x / w {
                                    *x = y * w;
                                }
                            }
                        }
                    }
                }
                moved += 1;
            }
        }
    }
    moved
}

/// The control points of `c` in (u, v).
fn control_points(c: &Curve2) -> Vec<[f64; 2]> {
    match c {
        Curve2::Spline { points, .. } => points.clone(),
        Curve2::RationalSpline { homogeneous, .. } => homogeneous.iter().map(|h| [h[0] / h[2], h[1] / h[2]]).collect(),
    }
}

/// The parameter box around every pcurve's control points, padded a little, within the
/// surface's natural domain (at most one turn where periodic).
pub fn face_domain(surface: &BSurface, pcs: &[Vec<Curve2>]) -> R<[[f64; 2]; 2]> {
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for c in pcs.iter().flatten() {
        let pts: Vec<[f64; 2]> = match c {
            Curve2::Spline { points, .. } => points.clone(),
            Curve2::RationalSpline { homogeneous, .. } => homogeneous.iter().filter(|h| h[2] > 0.0).map(|h| [h[0] / h[2], h[1] / h[2]]).collect(),
        };
        for p in pts {
            for ((lo, hi), x) in lo.iter_mut().zip(hi.iter_mut()).zip(p) {
                *lo = lo.min(x);
                *hi = hi.max(x);
            }
        }
    }
    let natural = solidcore_ops::label::surface_natural(surface);
    let mut out = [[0.0; 2]; 2];
    for (d, (a, b)) in lo.into_iter().zip(hi).enumerate() {
        if !(a.is_finite() && b.is_finite() && a <= b) {
            return Err("a face without pcurves".into());
        }
        let pad = 1e-6 * (1.0 + (b - a)) + 1e-9 * a.abs().max(b.abs());
        let (mut x, mut y) = (a - pad, b + pad);
        match natural.get(d) {
            Some(Natural::Periodic) => {
                if y - x > TAU {
                    x = a;
                    y = a + TAU;
                }
            }
            // A direction not closed on itself: the box is the reader's to choose within the
            // natural range (all of it for a plane, or along a cylinder's axis), and SMLib
            // refuses a surface whose opposite sides lie within its tolerance of each other
            // (`SmSurface` test #6, "partially coincident boundaries"), so a sliver face's box
            // is at least `OPEN_DOMAIN_SPAN` across where its range has room: widened about its
            // middle, and shifted off a bound it would cross. Pcurves wholly outside the range
            // stay an empty box.
            Some(Natural::Range(n0, n1)) => {
                x = x.max(*n0);
                y = y.min(*n1);
                if x < y && y - x < OPEN_DOMAIN_SPAN {
                    let span = OPEN_DOMAIN_SPAN.min(*n1 - *n0);
                    // the box's latest start: the range's own where the range is narrower than
                    // the span (`n1 - span` there is `n0`, which rounding may put below it)
                    let last = if span < OPEN_DOMAIN_SPAN { *n0 } else { *n1 - span };
                    // the range is the surface's, from the file: refused where it leaves no
                    // room (crossed, or not a number), never clamped into one
                    if !(*n0 <= last) {
                        return Err(format!("a face's natural range [{n0}, {n1}] leaves no room for a box {span} across"));
                    }
                    let lo = (0.5 * (x + y) - 0.5 * span).clamp(*n0, last);
                    (x, y) = (lo, (lo + span).min(*n1));
                }
            }
            None => {}
        }
        if !(x < y) {
            return Err("an empty face domain".into());
        }
        if let Some(slot) = out.get_mut(d) {
            *slot = [x, y];
        }
    }
    Ok(out)
}

/// An edge on a closed (periodic) spline over `interval` in the spline's parameter, which may
/// lie a whole number of periods from the curve's own range and run across its seam (a producer
/// that evaluates a periodic spline modulo its period): the curve and interval the record takes,
/// the interval moved into the range by whole periods, and the curve restarted there (exactly:
/// knot insertion) when the edge runs across the seam, as the STEP reader reads such an edge.
/// An end a rounding from the seam is at the seam: an edge all the way round, start to end, is
/// the curve as it is.
pub fn periodic_edge(curve: BCurve, [t0, t1]: [f64; 2]) -> R<(BCurve, [f64; 2])> {
    let Natural::Range(a, b) = curve.natural() else { return Err("a periodic spline without a range".into()) };
    let period = b - a;
    // Rounding is allowed for (`eps`): an edge all the way round may be written a rounding long.
    let eps = 1e-9 * period;
    if !(period > 0.0) || !(t0 <= t1) || !(t1 - t0 <= period + eps) {
        return Err("an edge longer than its periodic spline's period".into());
    }
    let turns = ((t0 - a) / period).floor();
    let (mut lo, mut hi) = (t0 - turns * period, t1 - turns * period);
    // Moving by whole periods rounds: a start a rounding short of the range's end is the seam
    // (the range's start), and an end a rounding past it is that end, as the STEP reader takes an
    // end within a rounding of its seam. A restart is only ever strictly inside the range. An edge
    // that ends before the range does (a short one a rounding short of it) stays where it is.
    if b - lo <= eps && hi > b {
        (lo, hi) = (a, hi - period);
    }
    if lo - a <= eps {
        lo = a;
    }
    if hi <= b + eps {
        return Ok((curve, [lo, hi.min(b)]));
    }
    Ok((crate::kernel::restart_curve(&curve, lo)?, [lo, hi]))
}

/// A B-spline curve of `degree` on its full knot vector `knots` (one knot per entry, `points`
/// plus `degree` plus one of them) over `points`, rational with `weights` when given: the
/// record's spline, an unclamped knot vector (a periodic spline written with uniform knots)
/// clamped by knot insertion ([`clamped`]). The conversion is `solidcore_nurbs::net::curve_net`, which a
/// net given to the kernel shares.
pub fn spline_curve(degree: usize, knots: Vec<f64>, points: &[[f64; 3]], weights: Option<&[f64]>) -> R<BCurve> {
    let (knots, homogeneous) = solidcore_nurbs::net::curve_net(degree, knots, points, weights).map_err(|e| e.to_string())?;
    Ok(match weights {
        None => BCurve::Spline { knots, points: homogeneous.iter().map(|h| [h[0], h[1], h[2]]).collect() },
        Some(_) => BCurve::RationalSpline { knots, homogeneous },
    })
}

/// A B-spline surface of degrees `[u, v]` on full knot vectors `[u, v]` over `points` (row i
/// along u, entry j along v), rational with `weights` when given: the record's spline surface,
/// unclamped knots in either direction clamped by knot insertion, line by line. Within the reader's budget
/// of points, the conversion is `solidcore_nurbs::net::tensor_net`, which a net given to the
/// kernel (`surface.from_net`) shares, so one net makes one record either way.
pub fn spline_surface(degrees: [usize; 2], knots: [Vec<f64>; 2], points: &[Vec<[f64; 3]>], weights: Option<&[Vec<f64>]>) -> R<BSurface> {
    let nu = points.len();
    let nv = points.first().map_or(0, Vec::len);
    let net = solidcore::eval::MAX_EVAL_POINTS.min(crate::read::MAX_CTRL);
    if nu.checked_mul(nv).is_none_or(|n| n > net) {
        return Err(unsupported(format!("a B-spline surface with {nu} × {nv} control points")));
    }
    solidcore_nurbs::net::tensor_net(degrees, knots, points, weights).map_err(|e| e.to_string())
}

/// A spline of `degree` on `knots` over `homogeneous` control points with an unclamped knot
/// vector as the same spline clamped at its domain's ends, exactly (knot insertion); a clamped
/// one comes back as it is (`solidcore_nurbs::net::clamped`).
pub fn clamped(degree: usize, knots: Vec<f64>, homogeneous: Vec<[f64; 4]>) -> Result<(Vec<f64>, Vec<[f64; 4]>), String> {
    solidcore_nurbs::net::clamped(degree, knots, homogeneous).map_err(|e| e.to_string())
}

/// `grid`'s columns as rows.
pub fn transposed(grid: &[Vec<[f64; 4]>]) -> Vec<Vec<[f64; 4]>> {
    solidcore_nurbs::net::transposed(grid)
}
