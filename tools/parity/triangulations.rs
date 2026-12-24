// SPDX-License-Identifier: Apache-2.0
//! Builds random triangulations and prints a hash of each step. `tools/parity/triangulations` compiles this
//! text with rustc and the real spade, and with Rattle and `support/spade`.
//!
//!     FIRST END [show]    the cases to run; `show` prints what is hashed

use robust::{Coord, Coord3D, incircle, insphere, orient2d, orient3d};
use spade::handles::FixedVertexHandle;
use spade::{
    AngleLimit, ConstrainedDelaunayTriangulation, DelaunayTriangulation, FloatTriangulation, HasPosition, Intersection,
    LineIntersectionIterator, Point2, PositionInTriangulation, RefinementParameters, Triangulation,
};
use std::fmt::Write;

type Cdt = ConstrainedDelaunayTriangulation<Point2<f64>>;

struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn below(&mut self, count: usize) -> usize {
        (self.next() % count as u64) as usize
    }

    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / 9_007_199_254_740_992.0
    }
}

/// A point in one of the ways that meshes have them.
fn point(r: &mut Random, style: usize, given: &[Point2<f64>]) -> Point2<f64> {
    if !given.is_empty() && r.below(12) == 0 {
        // Beside or on a point that is there already
        let near = given[r.below(given.len())];
        let steps = r.below(3) as u64;
        return Point2::new(f64::from_bits(near.x.to_bits() + steps), near.y);
    }
    let (a, b) = (r.unit(), r.unit());
    let p = match style {
        // Anywhere
        0 | 1 => Point2::new(a * 20.0 - 10.0, b * 20.0 - 10.0),
        // On a grid, where four points lie on a circle
        2 => Point2::new((a * 9.0).floor(), (b * 9.0).floor()),
        // On a circle
        3 => {
            let t = (a * 32.0).floor() / 32.0 * 2.0 - 1.0;
            Point2::new((1.0 - t * t) / (1.0 + t * t) * 3.0, 2.0 * t / (1.0 + t * t) * 3.0)
        }
        // Nearly on a line
        4 => Point2::new(a * 10.0, a * 5.0 + (b * 3.0).floor() * 1e-15),
        // Of very different sizes
        5 => Point2::new((a - 0.5) * 10f64.powi(r.below(24) as i32 - 12), (b - 0.5) * 10f64.powi(r.below(24) as i32 - 12)),
        // A long thin strip
        _ => Point2::new(a * 1000.0, b),
    };
    spade::mitigate_underflow(p)
}

fn bits(out: &mut String, p: Point2<f64>) {
    let _ = write!(out, "{:016x}{:016x} ", p.x.to_bits(), p.y.to_bits());
}

// Rattle can't settle the types in a function that is generic over the triangulation.
macro_rules! write_all {
    ($($name:ident $ty:ty;)*) => {$(
        /// Every vertex, edge and face, in the triangulation's own order.
        fn $name(out: &mut String, all: &$ty) {
            let _ = write!(out, "\nvertices {} ", all.num_vertices());
            for vertex in all.vertices() {
                bits(out, vertex.position());
            }
            let _ = write!(out, "\nedges ");
            for edge in all.directed_edges() {
                let _ = write!(out, "{}-{} ", edge.from().index(), edge.to().index());
            }
            let _ = write!(out, "\nfaces ");
            for face in all.inner_faces() {
                let [a, b, c] = face.vertices();
                let _ = write!(out, "{},{},{} ", a.index(), b.index(), c.index());
            }
            let _ = write!(out, "\nhull ");
            for edge in all.convex_hull() {
                let _ = write!(out, "{} ", edge.from().index());
            }
        }
    )*};
}

write_all! {
    write_plain DelaunayTriangulation<Point2<f64>>;
    write_constrained Cdt;
}

fn place(out: &mut String, at: PositionInTriangulation) {
    let _ = match at {
        PositionInTriangulation::OnVertex(vertex) => write!(out, "vertex {} ", vertex.index()),
        PositionInTriangulation::OnEdge(edge) => write!(out, "edge {} ", edge.index()),
        PositionInTriangulation::OnFace(face) => write!(out, "face {} ", face.index()),
        PositionInTriangulation::OutsideOfConvexHull(edge) => write!(out, "outside {} ", edge.index()),
        PositionInTriangulation::NoTriangulation => write!(out, "none "),
    };
}

fn constraints(out: &mut String, cdt: &Cdt) {
    let _ = write!(out, "\nconstraints {} ", cdt.num_constraints());
    for edge in cdt.undirected_edges() {
        if edge.is_constraint_edge() {
            let [a, b] = edge.vertices();
            let _ = write!(out, "{}-{} ", a.index(), b.index());
        }
    }
}

fn crossings(out: &mut String, cdt: &Cdt, from: Point2<f64>, to: Point2<f64>) {
    let _ = write!(out, "\nline ");
    for (count, crossing) in LineIntersectionIterator::new(cdt, from, to).enumerate() {
        let _ = match crossing {
            Intersection::EdgeIntersection(edge) => write!(out, "e{} ", edge.fix().index()),
            Intersection::VertexIntersection(vertex) => write!(out, "v{} ", vertex.fix().index()),
            Intersection::EdgeOverlap(edge) => write!(out, "o{} ", edge.fix().index()),
        };
        if count > 10_000 {
            break;
        }
    }
}

fn constrained(r: &mut Random, style: usize, out: &mut String) {
    let mut cdt = Cdt::new();
    let mut given = Vec::new();
    let mut handles: Vec<FixedVertexHandle> = Vec::new();
    for _ in 0..4 + r.below(if style == 0 { 400 } else { 60 }) {
        let p = point(r, style, &given);
        match cdt.insert(p) {
            Ok(handle) => {
                given.push(p);
                handles.push(handle);
            }
            Err(error) => {
                let _ = write!(out, "{error:?} ");
            }
        }
    }
    write_constrained(out, &cdt);
    for _ in 0..r.below(14) {
        let (a, b) = (handles[r.below(handles.len())], handles[r.below(handles.len())]);
        if a == b {
            continue;
        }
        let can = cdt.can_add_constraint(a, b);
        let _ = write!(out, "\n{can} {} ", cdt.exists_constraint(a, b));
        if can {
            let _ = write!(out, "{} ", cdt.add_constraint(a, b));
        } else if r.below(2) == 0 {
            for edge in cdt.add_constraint_and_split(a, b, |point| point) {
                let _ = write!(out, "{} ", edge.index());
            }
        } else {
            let _ = write!(out, "{} ", cdt.try_add_constraint(a, b).len());
        }
    }
    constraints(out, &cdt);
    write_constrained(out, &cdt);
    for _ in 0..6 {
        let (p, q) = (point(r, style, &given), point(r, style, &given));
        place(out, cdt.locate(p));
        crossings(out, &cdt, p, q);
    }
    for _ in 0..3 {
        let (a, b) = (r.below(cdt.num_vertices()), r.below(cdt.num_vertices()));
        if let Some(edge) = cdt.get_edge_from_neighbors(FixedVertexHandle::from_index(a), FixedVertexHandle::from_index(b)) {
            let edge = edge.fix().as_undirected();
            let _ = write!(out, "\nfreed {} ", cdt.remove_constraint_edge(edge));
        }
    }
    // Shewchuk's refinement, as solidcore calls it and with the other parameters
    let mut parameters = RefinementParameters::<f64>::new().with_max_additional_vertices(20 + r.below(400));
    parameters = match r.below(4) {
        0 => parameters.with_angle_limit(AngleLimit::from_deg(25.0)),
        1 => parameters.with_angle_limit(AngleLimit::from_deg(r.unit() * 32.0)).keep_constraint_edges(),
        2 => parameters.with_max_allowed_area(r.unit() * 4.0).with_min_required_area(r.unit() * 0.01),
        _ => parameters.with_angle_limit(AngleLimit::from_deg(25.0)).keep_constraint_edges(),
    };
    let result = cdt.refine(parameters);
    let _ = write!(out, "\nrefined {} ", result.refinement_complete);
    constraints(out, &cdt);
    write_constrained(out, &cdt);
    for face in cdt.inner_faces().take(40) {
        bits(out, face.circumcenter());
        bits(out, face.center());
        let _ = write!(out, "{:016x} ", face.area().to_bits());
    }
}

fn plain(r: &mut Random, style: usize, out: &mut String) {
    let mut all = DelaunayTriangulation::<Point2<f64>>::new();
    let mut given = Vec::new();
    for _ in 0..4 + r.below(80) {
        let p = point(r, style, &given);
        if all.insert(p).is_ok() {
            given.push(p);
        }
        if all.num_vertices() > 3 && r.below(6) == 0 {
            let gone = all.remove(FixedVertexHandle::from_index(r.below(all.num_vertices())));
            bits(out, gone);
        }
    }
    write_plain(out, &all);
    for _ in 0..8 {
        let p = point(r, style, &given);
        place(out, all.locate(p));
        if let Some(vertex) = all.nearest_neighbor(p) {
            let _ = write!(out, "near {} ", vertex.index());
        }
        let count = all.get_edges_in_circle(p, r.unit() * 4.0).count();
        let _ = write!(out, "edges {count} ");
        let q = point(r, style, &given);
        let count = all.get_vertices_in_rectangle(p, q).count();
        let _ = write!(out, "vertices {count} ");
    }
}

/// The predicates, on points that are nearly on one line, circle, plane or sphere.
fn predicates(r: &mut Random, style: usize, out: &mut String) {
    for _ in 0..200 {
        let p: Vec<Coord<f64>> = (0..4)
            .map(|_| {
                let p = point(r, style, &[]);
                let step = r.below(3) as u64;
                Coord { x: f64::from_bits(p.x.to_bits() + step), y: p.y }
            })
            .collect();
        let line = orient2d(p[0], p[1], p[2]);
        let circle = incircle(p[0], p[1], p[2], p[3]);
        let q: Vec<Coord3D<f64>> = (0..5)
            .map(|_| {
                let p = point(r, style, &[]);
                Coord3D { x: p.x, y: p.y, z: if style == 2 { r.below(4) as f64 } else { p.x * 0.3 + p.y } }
            })
            .collect();
        let plane = orient3d(q[0], q[1], q[2], q[3]);
        let ball = insphere(q[0], q[1], q[2], q[3], q[4]);
        for x in [line, circle, plane, ball] {
            let _ = write!(out, "{:016x} ", x.to_bits());
        }
    }
}

fn main() {
    let words: Vec<String> = std::env::args().skip(1).collect();
    let (first, end): (u64, u64) = (words[0].parse().unwrap(), words[1].parse().unwrap());
    for case in first..end {
        let mut r = Random(case.wrapping_mul(0xd1b5_4a32_d192_ed03));
        let style = r.below(7);
        let mut out = String::new();
        match case % 4 {
            0 => plain(&mut r, style, &mut out),
            1 => predicates(&mut r, style, &mut out),
            _ => constrained(&mut r, style, &mut out),
        }
        if words.len() > 2 {
            println!("{out}");
        }
        let mut hash = 0xcbf2_9ce4_8422_2325_u64;
        for byte in out.bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
        println!("{case} {style} {} {hash:016x}", out.len());
    }
}
