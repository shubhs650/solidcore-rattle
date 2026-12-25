// SPDX-License-Identifier: Apache-2.0
//! A body's surface as second-order triangles.
//!
//! solidcore's mesher makes the corners and the triangles, with every edge sampled once for all the faces along
//! it. This adds the middle nodes: on the edge's curve for a side along a CAD edge, on the face's surface for any
//! other. A side's middle node is made once, for both of its triangles, so a closed mesh stays closed.

use std::collections::{HashMap, HashSet};

use solidcore::math::det;
use solidcore_record::brep::Brep;
use solidcore_tess::eval::uv;
use solidcore_tess::{EvalSurface, FacePlan, MeshSpec, TessPlan, WeldedMesh};

use crate::closed::closes;
use crate::vector::{Point, cross, distance, dot, is_finite, length, middle, scale, sub};
use crate::{Result, edge, failed};

/// How finely to mesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshOptions {
    /// The farthest that a flat triangle may stand off the geometry, in mm. By default a thousandth of the body's
    /// extent. The second-order triangles come much closer than that.
    pub chord: Option<f64>,
    /// The longest side asked for, in mm. By default a fifth of the body's extent.
    pub size: Option<f64>,
    /// The smallest angle to aim for, in degrees, up to 30.
    pub min_angle: f64,
}

impl Default for MeshOptions {
    fn default() -> Self {
        MeshOptions { chord: None, size: None, min_angle: solidcore_tess::MESH_MIN_ANGLE }
    }
}

/// A surface mesh of triangles with six nodes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh {
    /// The nodes' places: first those at corners, then those in the middle of sides.
    pub nodes: Vec<Point>,
    /// How many of the nodes are corners.
    pub corner_count: usize,
    /// Three corners, counter-clockwise seen from outside the material, then the middle nodes of the sides 1-2,
    /// 2-3 and 3-1: the order that the faces of a C3D10 element have.
    pub triangles: Vec<[u32; 6]>,
    /// The CAD face of each triangle, as its place in the record's list of faces.
    pub faces: Vec<u32>,
    /// The nodes along each of the record's edges from its start: a corner, a middle node, a corner…
    pub edges: Vec<Vec<u32>>,
    /// Sides that don't have as many triangles on the one side as on the other: 0 for a closed mesh.
    pub open_sides: usize,
    /// Sides that more than two triangles share, where a body touches itself.
    pub shared_sides: usize,
}

/// What a middle node belongs to. Two triangles with the same side get the same node.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Side {
    /// A segment of an edge.
    Edge(u32, u32),
    /// A side within a face, by the face's own numbers for its ends: a face may hold a point twice, once on
    /// either side of its seam.
    Inside(u32, u32, u32),
    /// A side on the border of a face's parameters where the body has no edge, by the numbers of the mesh.
    Seam(u32, u32, u32),
}

/// Meshes a body of the given extent, the diagonal of its box.
///
/// # Errors
/// A face or edge can't be meshed, or a middle node can't be placed. Nothing is left out silently.
pub fn mesh(record: &Brep, extent: f64, options: &MeshOptions) -> Result<Mesh> {
    let chord = options.chord.unwrap_or(extent / 1000.0);
    let spec = MeshSpec { chord, size: options.size, min_angle: options.min_angle };
    let (plan, _) = solidcore_tess::mesh(record, &spec, extent, None).map_err(failed)?;
    let (welded, refused) = plan.welded().map_err(failed)?;
    if let Some(face) = refused.first() {
        return Err(failed(format!("face {}: {}", face.face, face.reason)));
    }
    if welded.triangles.len() != plan.faces.iter().map(|face| face.triangles.len()).sum::<usize>() {
        return Err(failed("a face has a triangle without all of its corners"));
    }
    let mut builder = Builder::new(record, &plan, &welded)?;
    let mut triangles = welded.triangles.iter();
    for face in &plan.faces {
        let corners: Vec<[u32; 3]> = triangles.by_ref().take(face.triangles.len()).copied().collect();
        builder.add_face(face, &corners)?;
    }
    builder.finish()
}

struct Builder<'a> {
    plan: &'a TessPlan,
    welded: &'a WeldedMesh,
    /// The point in the middle of each segment of each edge.
    on_edges: Vec<Vec<Point>>,
    /// The edge segments between two corners.
    segments: HashMap<[u32; 2], Vec<(u32, u32)>>,
    /// The middle nodes so far.
    made: HashMap<Side, u32>,
    out: Mesh,
}

impl<'a> Builder<'a> {
    fn new(record: &Brep, plan: &'a TessPlan, welded: &'a WeldedMesh) -> Result<Self> {
        let nodes: Vec<Point> = welded.positions.iter().map(|p| [p.x, p.y, p.z]).collect();
        let mut on_edges = Vec::with_capacity(welded.edges.len());
        let mut segments: HashMap<[u32; 2], Vec<(u32, u32)>> = HashMap::new();
        for (index, line) in welded.edges.iter().enumerate() {
            let points: Vec<Point> = line.iter().map(|node| nodes[*node as usize]).collect();
            on_edges.push(edge::middles(record, index, &points)?);
            for (segment, ends) in line.windows(2).enumerate() {
                segments.entry(sorted(ends[0], ends[1])).or_default().push((index as u32, segment as u32));
            }
        }
        let corner_count = nodes.len();
        let out = Mesh { nodes, corner_count, ..Mesh::default() };
        Ok(Builder { plan, welded, on_edges, segments, made: HashMap::new(), out })
    }

    /// Adds a face's triangles, given as the plan has them and with the corners' numbers in the mesh.
    fn add_face(&mut self, face: &FacePlan, corners: &[[u32; 3]]) -> Result<()> {
        let mut uses: HashMap<[u32; 2], u32> = HashMap::new();
        // At a pole, two of the face's points can be one corner. A triangle between them has no area and is left
        // out; its other two sides are then one side.
        let mut pinched: HashSet<[u32; 2]> = HashSet::new();
        for (own, all) in face.triangles.iter().zip(corners) {
            for (a, b) in sides(own) {
                *uses.entry(sorted(a, b)).or_default() += 1;
            }
            if is_collapsed(all) {
                pinched.extend(sides(own).map(|(a, b)| sorted(a, b)));
            }
        }
        for (own, all) in face.triangles.iter().zip(corners) {
            if is_collapsed(all) {
                continue;
            }
            let mut middles = [0; 3];
            for ((slot, (a, b)), (from, to)) in middles.iter_mut().zip(sides(own)).zip(sides(all)) {
                let key = sorted(a, b);
                let is_border = uses.get(&key).is_some_and(|count| *count == 1);
                *slot = if is_border || pinched.contains(&key) {
                    self.border(face, [a, b], [from, to])?
                } else {
                    self.inside(face, Side::Inside(face.face, key[0], key[1]), key, sorted_as(key, [a, b], [from, to]))?
                };
            }
            self.out.triangles.push([all[0], all[1], all[2], middles[0], middles[1], middles[2]]);
            self.out.faces.push(face.face);
        }
        Ok(())
    }

    /// The middle node of a side on a face's border: on an edge of the face that runs between its ends.
    fn border(&mut self, face: &FacePlan, own: [u32; 2], ends: [u32; 2]) -> Result<u32> {
        let along = |edge: u32| self.plan.edge_faces.get(edge as usize).is_some_and(|faces| faces.contains(&face.face));
        let found = self.segments.get(&sorted(ends[0], ends[1])).map_or(&[][..], Vec::as_slice);
        let mut found = found.iter().copied().filter(|(edge, _)| along(*edge));
        let Some(first) = found.next() else {
            let ends = sorted_as(sorted(own[0], own[1]), own, ends);
            let key = sorted(ends[0], ends[1]);
            return self.inside(face, Side::Seam(face.face, key[0], key[1]), sorted(own[0], own[1]), ends);
        };
        let mut best = first;
        let others: Vec<(u32, u32)> = found.collect();
        if !others.is_empty() {
            // Two edges with the same ends: the one whose middle is nearer to the side's on the surface
            let on_surface = self.on_surface(face, own, ends)?;
            let off = |it: (u32, u32)| distance(self.on_edges[it.0 as usize][it.1 as usize], on_surface);
            for other in others {
                if off(other) < off(best) {
                    best = other;
                }
            }
        }
        Ok(self.on_edge(best.0, best.1))
    }

    /// The middle node of an edge's segment.
    fn on_edge(&mut self, edge: u32, segment: u32) -> u32 {
        let point = self.on_edges[edge as usize][segment as usize];
        self.node(Side::Edge(edge, segment), point)
    }

    /// The middle node of a side that no edge runs along.
    fn inside(&mut self, face: &FacePlan, side: Side, own: [u32; 2], ends: [u32; 2]) -> Result<u32> {
        if let Some(node) = self.made.get(&side) {
            return Ok(*node);
        }
        let point = self.on_surface(face, own, ends)?;
        Ok(self.node(side, point))
    }

    fn node(&mut self, side: Side, point: Point) -> u32 {
        let nodes = &mut self.out.nodes;
        *self.made.entry(side).or_insert_with(|| {
            nodes.push(point);
            (nodes.len() - 1) as u32
        })
    }

    /// The point of a face's surface nearest to the middle of a side, given by the face's numbers for its ends and
    /// by the mesh's.
    fn on_surface(&self, face: &FacePlan, own: [u32; 2], ends: [u32; 2]) -> Result<Point> {
        let [a, b] = ends.map(|node| self.out.nodes[node as usize]);
        let center = middle(a, b);
        let surface = face.surface.and_then(|index| self.plan.surfaces.get(index as usize));
        let surface = surface.ok_or_else(|| failed(format!("face {}: it has no surface", face.face)))?;
        if matches!(surface, EvalSurface::Plane { .. }) {
            return Ok(center);
        }
        let [p, q] = own.map(|node| face.uv[node as usize]);
        // At a pole one of the parameters says nothing. A start that takes it from the other end finds the way.
        let half = [0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])];
        let starts = [half, [p[0], half[1]], [q[0], half[1]], [half[0], p[1]], [half[0], q[1]]];
        let reach = distance(a, b);
        let mut best: Option<(Point, f64)> = None;
        for start in starts {
            let found = nearest(surface, center, start).map(|point| (point, distance(point, center)));
            if let Some(found) = found
                && best.is_none_or(|it| found.1 < it.1)
            {
                best = Some(found);
            }
            // An arc of a quarter turn, the most that a side spans, rises 0.21 of its chord.
            if best.is_some_and(|it| it.1 <= 0.25 * reach) {
                break;
            }
        }
        best.map(|it| it.0).ok_or_else(|| failed(format!("face {}: its surface has no point near {center:?}", face.face)))
    }

    fn finish(mut self) -> Result<Mesh> {
        for (edge, line) in self.welded.edges.iter().enumerate() {
            let mut all = Vec::with_capacity(2 * line.len());
            for (segment, node) in line.iter().enumerate() {
                all.push(*node);
                if segment + 1 < line.len() {
                    all.push(self.on_edge(edge as u32, segment as u32));
                }
            }
            self.out.edges.push(all);
        }
        if u32::try_from(self.out.nodes.len()).is_err() {
            return Err(failed("more nodes than a 32-bit number counts"));
        }
        self.out.count_sides();
        Ok(self.out)
    }
}

/// The surface's point nearest to another, searched from a start.
fn nearest(surface: &EvalSurface, point: Point, start: [f64; 2]) -> Option<Point> {
    let target = solidcore_record::Vec3 { x: point[0], y: point[1], z: point[2] };
    let [u, v] = uv::project(surface, &uv::domain(surface), target, Some(start), f64::INFINITY)?;
    let (found, _, _) = surface.derivs(u, v)?;
    Some([found.x, found.y, found.z]).filter(|p| is_finite(*p))
}

fn sorted(a: u32, b: u32) -> [u32; 2] {
    if a <= b { [a, b] } else { [b, a] }
}

/// A side's ends in the mesh, in the order that its sorted ends in the face have.
fn sorted_as(sorted: [u32; 2], own: [u32; 2], ends: [u32; 2]) -> [u32; 2] {
    if sorted == own { ends } else { [ends[1], ends[0]] }
}

fn sides(corners: &[u32; 3]) -> [(u32, u32); 3] {
    [(corners[0], corners[1]), (corners[1], corners[2]), (corners[2], corners[0])]
}

fn is_collapsed(corners: &[u32; 3]) -> bool {
    sides(corners).iter().any(|(a, b)| a == b)
}

/// Places in a triangle and their weights, which integrate polynomials up to the fourth degree exactly
/// (Dunavant, 1985). The weights are those of a triangle of area 1.
const GAUSS: [([f64; 3], f64); 6] = {
    const A: f64 = 0.445_948_490_915_965;
    const B: f64 = 0.091_576_213_509_771;
    const WA: f64 = 0.223_381_589_678_011;
    const WB: f64 = 0.109_951_743_655_322;
    [
        ([1.0 - 2.0 * A, A, A], WA),
        ([A, 1.0 - 2.0 * A, A], WA),
        ([A, A, 1.0 - 2.0 * A], WA),
        ([1.0 - 2.0 * B, B, B], WB),
        ([B, 1.0 - 2.0 * B, B], WB),
        ([B, B, 1.0 - 2.0 * B], WB),
    ]
};

impl Mesh {
    /// Whether every side joins triangles that go on through it, so that the mesh encloses its volume. This looks at
    /// the triangles as they are now, with a check that is proved: `closed.rt`.
    #[must_use]
    pub fn is_closed(&self) -> bool {
        !self.triangles.is_empty() && self.open_sides == 0 && closes(&self.triangles)
    }

    /// The volume that the second-order triangles enclose, in mm³. It means nothing for an open mesh.
    #[must_use]
    pub fn volume(&self) -> f64 {
        let mut sum = 0.0;
        for triangle in &self.triangles {
            for (place, weight) in GAUSS {
                let (point, normal) = self.at(triangle, place);
                sum += weight * dot(point, normal);
            }
        }
        // Half of the normal's length is the area, and a third of the flux of the position is the volume.
        sum / 6.0
    }

    /// The area of the second-order triangles, in mm².
    #[must_use]
    pub fn area(&self) -> f64 {
        let at = |triangle: &[u32; 6]| GAUSS.iter().map(|(place, w)| w * length(self.at(triangle, *place).1)).sum::<f64>();
        self.triangles.iter().map(at).sum::<f64>() / 2.0
    }

    /// The smallest angle of the flat triangles between the corners, in degrees.
    #[must_use]
    pub fn least_angle(&self) -> f64 {
        let mut least = 180.0_f64;
        for triangle in &self.triangles {
            let [a, b, c, ..] = triangle.map(|node| self.nodes[node as usize]);
            for (corner, p, q) in [(a, b, c), (b, c, a), (c, a, b)] {
                let (p, q) = (sub(p, corner), sub(q, corner));
                least = least.min(det::atan2(length(cross(p, q)), dot(p, q)).to_degrees());
            }
        }
        least
    }

    /// Triangles that their middle nodes fold over: somewhere their normal turns more than a right angle from the
    /// flat triangle's. A solid element on such a triangle is not valid.
    #[must_use]
    pub fn folded(&self) -> usize {
        const PLACES: [[f64; 3]; 7] = [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.5, 0.5, 0.0],
            [0.0, 0.5, 0.5],
            [0.5, 0.0, 0.5],
            [1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0],
        ];
        let is_folded = |triangle: &&[u32; 6]| {
            let [a, b, c, ..] = triangle.map(|node| self.nodes[node as usize]);
            let flat = cross(sub(b, a), sub(c, a));
            PLACES.iter().any(|place| !(dot(self.at(triangle, *place).1, flat) > 0.0))
        };
        self.triangles.iter().filter(is_folded).count()
    }

    /// The point of a second-order triangle, and its normal with twice the area it stands for, at a place given by
    /// three weights that add up to 1.
    fn at(&self, triangle: &[u32; 6], [r, s, t]: [f64; 3]) -> (Point, Point) {
        let nodes = triangle.map(|node| self.nodes[node as usize]);
        let sum = |weights: [f64; 6]| {
            let mut total = [0.0; 3];
            for (node, weight) in nodes.iter().zip(weights) {
                for (x, y) in total.iter_mut().zip(scale(*node, weight)) {
                    *x += y;
                }
            }
            total
        };
        let point = sum([r * (2.0 * r - 1.0), s * (2.0 * s - 1.0), t * (2.0 * t - 1.0), 4.0 * r * s, 4.0 * s * t, 4.0 * t * r]);
        // Along s and t, with r = 1 - s - t
        let first = sum([1.0 - 4.0 * r, 4.0 * s - 1.0, 0.0, 4.0 * (r - s), 4.0 * t, -4.0 * t]);
        let second = sum([1.0 - 4.0 * r, 0.0, 4.0 * t - 1.0, -4.0 * s, 4.0 * s, 4.0 * (r - t)]);
        (point, cross(first, second))
    }

    /// Counts the triangles on either side of each side, middle node included.
    fn count_sides(&mut self) {
        let mut uses: HashMap<[u32; 3], (u32, u32)> = HashMap::new();
        for [a, b, c, ab, bc, ca] in &self.triangles {
            for (from, to, mid) in [(*a, *b, *ab), (*b, *c, *bc), (*c, *a, *ca)] {
                let [low, high] = sorted(from, to);
                let count = uses.entry([low, high, mid]).or_default();
                if from == low { count.0 += 1 } else { count.1 += 1 }
            }
        }
        self.open_sides = uses.values().filter(|count| count.0 != count.1).count();
        self.shared_sides = uses.values().filter(|count| count.0 + count.1 > 2).count();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A tetrahedron with straight sides, its corners at the origin and at 1 on each axis.
    fn tetrahedron() -> Mesh {
        let mut mesh = Mesh { nodes: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], ..Mesh::default() };
        mesh.corner_count = 4;
        let mut made: HashMap<[u32; 2], u32> = HashMap::new();
        for corners in [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]] {
            let middles = sides(&corners).map(|(a, b)| {
                *made.entry(sorted(a, b)).or_insert_with(|| {
                    mesh.nodes.push(middle(mesh.nodes[a as usize], mesh.nodes[b as usize]));
                    (mesh.nodes.len() - 1) as u32
                })
            });
            mesh.triangles.push([corners[0], corners[1], corners[2], middles[0], middles[1], middles[2]]);
            mesh.faces.push(0);
        }
        mesh.count_sides();
        mesh
    }

    #[test]
    fn measures_a_tetrahedron() {
        let mesh = tetrahedron();
        assert!(mesh.is_closed());
        assert_eq!(mesh.nodes.len(), 10);
        assert!((mesh.volume() - 1.0 / 6.0).abs() < 1e-14);
        assert!((mesh.area() - (1.5 + 0.75_f64.sqrt())).abs() < 1e-13);
        assert!((mesh.least_angle() - 45.0).abs() < 1e-12);
        assert_eq!(mesh.folded(), 0);
    }

    #[test]
    fn a_mesh_with_a_missing_triangle_does_not_close() {
        let mut mesh = tetrahedron();
        assert!(closes(&mesh.triangles));
        let last = mesh.triangles.pop();
        assert!(!closes(&mesh.triangles));
        mesh.triangles.extend(last.map(|[a, b, c, ab, bc, ca]| [a, c, b, ca, bc, ab]));
        assert!(!closes(&mesh.triangles), "a triangle that runs the other way");
    }

    #[test]
    fn a_missing_triangle_opens_three_sides() {
        let mut mesh = tetrahedron();
        mesh.triangles.pop();
        mesh.count_sides();
        assert!(!mesh.is_closed());
        assert_eq!(mesh.open_sides, 3);
    }

    #[test]
    fn sides_with_different_middles_are_open() {
        let mut mesh = tetrahedron();
        mesh.nodes.push([9.0; 3]);
        let last = (mesh.nodes.len() - 1) as u32;
        mesh.triangles[0][3] = last;
        mesh.count_sides();
        assert_eq!(mesh.open_sides, 2);
        assert!(mesh.folded() > 0);
    }

    #[test]
    fn a_curved_side_changes_the_volume_as_its_parabola_does() {
        let mut mesh = tetrahedron();
        // Side 1-2 bulges by h in the plane z = 0, on two triangles.
        let moved = mesh.triangles[0][4] as usize;
        assert_eq!(mesh.nodes[moved], [0.5, 0.5, 0.0]);
        let h = 0.1;
        mesh.nodes[moved] = [0.5 + h, 0.5 + h, 0.0];
        assert!(mesh.is_closed());
        assert!(mesh.volume() > 1.0 / 6.0);
    }
}
