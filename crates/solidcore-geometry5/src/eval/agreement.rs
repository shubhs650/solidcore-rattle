// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::agreement` has in this crate, besides all that the crates below have under this name.


use super::vec::{v3, VecExt};
use super::{Curve, Curve2, CurveEval, Surface, SurfaceEval};

/// An edge as the check reads it: the curve it is parameterised on (its NURBS form where it has
/// one), its interval there, its vertices (into the vertex list) and its tolerance.
#[derive(Clone, Copy, Debug)]
pub struct Edge<'a> {
    /// The curve the edge's interval is on.
    pub curve: &'a Curve,
    /// The edge's interval.
    pub interval: [f64; 2],
    /// Its start and end vertices.
    pub vertices: [u32; 2],
    /// Its tolerance.
    pub tolerance: f64,
}

/// A vertex: its point and tolerance.
#[derive(Clone, Copy, Debug)]
pub struct Vertex {
    /// The point.
    pub point: [f64; 3],
    /// Its tolerance.
    pub tolerance: f64,
}

/// One oriented edge of an edge loop: its edge (into the edge list), whether the loop runs along
/// it, and its pcurve.
#[derive(Clone, Copy, Debug)]
pub struct Use<'a> {
    /// Into the edge list.
    pub edge: u32,
    /// Whether the loop runs along the edge.
    pub forward: bool,
    /// The use's pcurve.
    pub pcurve: &'a Curve2,
}

/// A face's loop: a single vertex, or edge uses.
#[derive(Clone, Debug)]
pub enum Loop<'a> {
    /// A vertex loop (into the vertex list).
    Vertex(u32),
    /// An edge loop.
    Edges(Vec<Use<'a>>),
}

/// A face: the surface its parameters are on (its NURBS form where it has one), and its loops.
#[derive(Clone, Debug)]
pub struct Face<'a> {
    /// The surface the face's (u, v) are on.
    pub surface: &'a Surface,
    /// Its loops.
    pub loops: Vec<Loop<'a>>,
}

/// A record as the check reads it.
#[derive(Clone, Copy, Debug)]
pub struct View<'a> {
    /// The edges.
    pub edges: &'a [Edge<'a>],
    /// The vertices.
    pub vertices: &'a [Vertex],
    /// The faces.
    pub faces: &'a [Face<'a>],
}

/// Where a record disagrees with itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Record {
    /// `edges[edge]`.
    Edge(u32),
    /// `faces[face]`.
    Face(u32),
    /// `faces[face].loops[loop].edges[position]`.
    Use {
        /// The face.
        face: u32,
        /// The loop.
        r#loop: u32,
        /// The use's position in the loop.
        position: u32,
    },
    /// `faces[face].loops[loop]`, a vertex loop.
    VertexLoop {
        /// The face.
        face: u32,
        /// The loop.
        r#loop: u32,
    },
    /// `faces[face].loops[loop]`, an edge loop.
    Loop {
        /// The face.
        face: u32,
        /// The loop.
        r#loop: u32,
    },
}

impl std::fmt::Display for Record {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Record::Edge(e) => write!(f, "edge {e}"),
            Record::Face(i) => write!(f, "face {i}"),
            Record::Use {
                face,
                r#loop,
                position,
            } => write!(f, "face {face} loop {loop} use {position}"),
            Record::VertexLoop { face, r#loop } | Record::Loop { face, r#loop } => {
                write!(f, "face {face} loop {loop}")
            }
        }
    }
}

/// What disagrees.
#[derive(Clone, Debug, PartialEq)]
pub enum Problem {
    /// Two points that should coincide are `gap` mm apart, more than `tolerance`.
    Off {
        /// What should coincide.
        what: &'static str,
        /// How far apart.
        gap: f64,
        /// The tolerance.
        tolerance: f64,
    },
    /// A pcurve starts `gap` in a periodic parameter from where the use before it ends: on
    /// another period.
    Period {
        /// The jump.
        gap: f64,
        /// The period.
        period: f64,
    },
    /// An edge loop's pcurves enclose no (u, v) area, within rounding of the loop's size: its
    /// face has no surface to it (a seam's two uses on one parameter line).
    Empty {
        /// The signed area.
        area: f64,
    },
    /// An edge loop runs the wrong way round in (u, v), seen from the surface's natural normal:
    /// no loop of the face runs counter-clockwise (`outer`: the largest runs clockwise), or a
    /// second one does (an inner loop, the smaller of them).
    Turn {
        /// Whether it is the outer loop.
        outer: bool,
        /// The estimated area with its certified sign.
        area: f64,
    },
    /// A point of the record cannot be evaluated (an unsupported kind, a non-finite value).
    Unevaluable(String),
}

impl ::std::fmt::Display for Problem {
    fn fmt(&self, __f: &mut ::std::fmt::Formatter<'_>) -> ::std::fmt::Result {
        match self {
            Problem::Off { what, gap, tolerance } => write!(__f, "{what} by {gap} mm (tolerance {tolerance} mm)"),
            Problem::Period { gap, period } => write!(__f, "pcurve starts {gap} from the end of the use before it, on another period (period {period})"),
            Problem::Empty { area } => write!(__f, "loop encloses no (u, v) area (signed area {area})"),
            Problem::Turn { outer, area } => write!(__f, "{} loop runs {} in (u, v) (signed area {area})", if * outer { "outer" } else { "inner" }, if * outer { "clockwise" } else { "counter-clockwise" }),
            Problem::Unevaluable(__0) => write!(__f, "{__0}"),
        }
    }
}

impl ::std::error::Error for Problem {}

/// A record whose geometry disagrees with its topology, and where.
#[derive(Clone, Debug, PartialEq)]
pub struct Mismatch {
    /// Where.
    pub record: Record,
    /// What.
    pub problem: Problem,
}

impl ::std::fmt::Display for Mismatch {
    fn fmt(&self, __f: &mut ::std::fmt::Formatter<'_>) -> ::std::fmt::Result {
        match self {
            Mismatch { record, problem } => write!(__f, "portable B-rep: {record}: {problem}"),
        }
    }
}

impl ::std::error::Error for Mismatch {}

pub type Result<T> = std::result::Result<T, Mismatch>;

pub fn index(i: usize) -> u32 {
    u32::try_from(i).unwrap_or(u32::MAX)
}
pub fn unevaluable(record: Record, what: impl std::fmt::Display) -> Mismatch {
    Mismatch {
        record,
        problem: Problem::Unevaluable(what.to_string()),
    }
}
/// A use's pcurve at its edge's parameter `t`. The pcurve's interval is its edge's to within
/// rounding ([`Brep::validate`], `PCURVE_INTERVAL`), so an edge parameter just past it is read at
/// the pcurve's end.
pub fn on_pcurve(pc: &Curve2, t: f64) -> Option<[f64; 2]> {
    let [a, b] = pc.interval()?;
    super::pcurve::eval(pc, t.max(a.min(b)).min(a.max(b)))
}

/// `gap` within `tolerance` (a non-finite gap never is).
pub fn within(record: Record, what: &'static str, gap: f64, tolerance: f64) -> Result<()> {
    if gap <= tolerance {
        Ok(())
    } else {
        Err(Mismatch {
            record,
            problem: Problem::Off {
                what,
                gap,
                tolerance,
            },
        })
    }
}

/// Points of each use's pcurve that its loop's (u, v) area is taken over.
pub const AREA_SAMPLES: usize = 16;
/// Signed area this small against the square of the loop's (u, v) extent is none.
pub const EMPTY_AREA: f64 = 1e-9;

pub const PCURVE_POINTS: [&str; 3] = [
    "pcurve start lifts off its edge's curve",
    "pcurve middle lifts off its edge's curve",
    "pcurve end lifts off its edge's curve",
];

/// A distance [`largest_gap`] measured: between which points, how far, against which tolerance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gap {
    /// Where.
    pub record: Record,
    /// What should coincide.
    pub what: &'static str,
    /// How far apart, in mm.
    pub gap: f64,
    /// The tolerance the record holds it to, in mm.
    pub tolerance: f64,
}

/// Signed area of a closed polygon in (u, v): positive counter-clockwise.
pub fn signed_area(ring: &[[f64; 2]]) -> f64 {
    0.5 * ring
        .iter()
        .zip(ring.iter().cycle().skip(1))
        .map(|(p, q)| p[0] * q[1] - q[0] * p[1])
        .sum::<f64>()
}
