// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::side_extend` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::USE_DEFAULT;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3};
use crate::query::api_queries::edge_closest_point;
use crate::surface::extend::Continuity;
use crate::surface::side::BoxSide;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1::{edges as brep_edges, faces as brep_faces};
use crate::topology::brep::p3::new_brep;
use crate::topology::brep::trim_extend::grown;
use crate::topology::brep::trim_extend::Built;
use crate::topology::brep::trim_extend::Move;
use crate::topology::brep::validation::CheckLevel;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p4::edges as face_edges;
use crate::topology::loopuse::notify_ref;
use crate::topology::{Brep, EdgeId, FaceId};

pub const OP: &str = "topology::brep::side_extend::extended_side";

/// The sheet with a side extended by [`extended_side`]: a new body, each old face and its new
/// one, and each old edge and the edge it is now (`None` for an edge with no counterpart).
#[derive(Debug)]
pub struct SideExtension {
    /// The new body.
    pub brep: Brep,
    /// Each face of the sheet and its face in `brep`.
    pub faces: Vec<(FaceId, FaceId)>,
    /// Each edge of the sheet and its edge in `brep` (a moved or lengthened edge's is the new
    /// one; a seam's the one the stitch kept).
    pub edges: Vec<(EdgeId, Option<EdgeId>)>,
}

pub fn unsupported(reason: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP,
        reason,
    }
}

/// How near a point must be to an edge to be on it: ten of the body's tolerance.
pub fn near(b: &Brep) -> f64 {
    10.0 * b.tolerance().max(1e-9)
}

/// Whether `p` lies on edge `e` of `b` within `on`.
pub fn on_edge(k: &Kernel, b: &Brep, e: EdgeId, p: Point3, on: f64) -> bool {
    edge_closest_point(k, b, e, p).is_ok_and(|c| c.closest.distance <= on)
}

/// The faces edge `e` bounds, each once.
pub fn faces_of(b: &Brep, e: EdgeId) -> Result<Vec<FaceId>> {
    let mut out = Vec::new();
    for eu in crate::topology::edge::edgeuses(b, e, None, None)? {
        if let Some(f) = crate::topology::edgeuse::p1::face(b, eu)? {
            if !out.contains(&f) {
                out.push(f);
            }
        }
    }
    Ok(out)
}

/// Whether face `f` is on a surface that reaches past its trims (a plane).
pub fn is_plane(b: &Brep, f: FaceId) -> Result<bool> {
    Ok(fp2::surface(b, f)?.is_some_and(Surface::reaches_past_trims))
}

/// The edge of `edges` whose middle side `t` of `dom` on `surf` passes through.
pub fn side_edge(
    k: &Kernel,
    b: &Brep,
    surf: &Surface,
    dom: &Extent2d,
    t: BoxSide,
    edges: &[EdgeId],
    on: f64,
) -> Result<Option<EdgeId>> {
    let m = surf.evaluate_point(k, t.point(dom, 0.5))?;
    Ok(edges.iter().copied().find(|&e| on_edge(k, b, e, m, on)))
}

/// The corner of `dom` where side `s` meets side `t` (one of the sides across it).
pub fn corner(dom: &Extent2d, s: BoxSide, t: BoxSide) -> Point2 {
    if s.is_u() {
        Point2::new(s.at(dom), t.at(dom))
    } else {
        Point2::new(t.at(dom), s.at(dom))
    }
}

/// The two sides at the ends of side `s`.
pub fn across(s: BoxSide) -> [BoxSide; 2] {
    if s.is_u() {
        [BoxSide::VMin, BoxSide::VMax]
    } else {
        [BoxSide::UMin, BoxSide::UMax]
    }
}

/// The ends of edge `e`.
pub fn ends(b: &Brep, e: EdgeId) -> Result<[Point3; 2]> {
    let [a, z] = b.edge(e)?.vertices;
    Ok([b.vertex(a)?.point, b.vertex(z)?.point])
}

/// The point at the middle of edge `e`'s interval.
pub fn middle(k: &Kernel, b: &Brep, e: EdgeId) -> Result<Point3> {
    let r = b.edge(e)?;
    let c = r
        .curve
        .as_ref()
        .ok_or_else(|| SolidError::invalid_input(OP, "an edge without a curve"))?;
    c.evaluate_point(k, r.interval.mid())
}

/// The curved face and its edge on the side to grow, for edge `e` of face `f` picked: `f`
/// itself where it is curved; for a plane, the curved face across the seam that shares a
/// vertex with `e`, and its edge at that vertex.
pub fn curved_of(b: &Brep, f: FaceId, e: EdgeId, on: f64) -> Result<(FaceId, EdgeId)> {
    if !is_plane(b, f)? {
        return Ok((f, e));
    }
    let picked = ends(b, e)?;
    let shares = |q: [Point3; 2]| {
        q.iter()
            .any(|&x| picked.iter().any(|&y| (x - y).length() <= on))
    };
    let mut found = None;
    for seam in face_edges(b, f, None, false, None)? {
        if seam == e {
            continue;
        }
        for g in faces_of(b, seam)? {
            if g == f || is_plane(b, g)? || !shares(ends(b, seam)?) {
                continue;
            }
            if found.is_some() {
                return Err(unsupported(
                    "a plane face's side that runs on into two curved faces",
                ));
            }
            // the shared vertex: the end of the seam on the picked edge
            let at = ends(b, seam)?
                .into_iter()
                .find(|&x| picked.iter().any(|&y| (x - y).length() <= on))
                .ok_or_else(|| unsupported("a seam without the picked edge's vertex"))?;
            found = Some((g, seam, at));
        }
    }
    let (g, seam, at) = found.ok_or_else(|| {
        unsupported("a side of a plane face that does not run on into a curved face")
    })?;
    // the curved face's edge at that vertex, other than the seam
    let mut edge = None;
    for c in face_edges(b, g, None, false, None)? {
        if c != seam && ends(b, c)?.iter().any(|&x| (x - at).length() <= on) {
            if edge.is_some() {
                return Err(unsupported("a corner of the curved face with three edges"));
            }
            edge = Some(c);
        }
    }
    let edge = edge.ok_or_else(|| unsupported("a curved face without its side at the seam"))?;
    Ok((g, edge))
}
