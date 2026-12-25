// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::tool_reach` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::intersect::api_intersectors::{curve_crossings, curve_face_contacts, Contact};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::mass::integrator::properties::region_material;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::query::face::calculate_bounding_box;
use crate::query::face::p1::point_inside_face;
use crate::surface::reach::side_curve;
use crate::surface::side::BoxSide;
use crate::surface::surface::Surface;
use crate::topology::{Brep, EdgeId, FaceId, VertexId};
use crate::EntityRef;

/// The runs an edge is cut into, the length of each run asked beside where a side meets it
/// (`edge_on`).
pub const EDGE_RUNS: usize = 64;

/// What a surface is continued into ([`sides_meeting`]): faces of a B-rep, and with `solid`
/// the solid they bound.
pub struct Target<'a> {
    /// The B-rep.
    pub brep: &'a mut Brep,
    /// The faces a cut is made in (every face of a solid for Split Body).
    pub faces: &'a [FaceId],
    /// Whether the B-rep is a solid whose inside counts.
    pub solid: bool,
}

/// Where a side meets an edge, for [`edge_on`].
pub enum Meets<'a> {
    /// The side `side` meets the edge inside it, at the side's parameter `t`.
    Along {
        /// The side's iso-curve.
        side: &'a Curve,
        /// Its parameter where it meets the edge.
        t: f64,
    },
    /// The side meets the edge at an end of it, the vertex at this point.
    End(Vec3),
}

/// How many uses of edge `e` of `b` are on faces of `faces`.
fn listed_uses(b: &Brep, e: EdgeId, faces: &[FaceId]) -> Result<usize> {
    let mut uses = 0usize;
    for eu in crate::topology::edge::edgeuses(b, e, None, None)? {
        if !crate::topology::edgeuse::p1::is_loop_edgeuse(b, eu)? {
            continue;
        }
        if crate::topology::edgeuse::p1::face(b, eu)?.is_some_and(|f| faces.contains(&f)) {
            uses += 1;
        }
    }
    Ok(uses)
}

/// Whether edge `e` of `b` is used twice or more by `faces` (it joins two of them, or is a seam
/// of one): inside the sheet they make, not on its rim.
pub fn inner_edge(b: &Brep, e: EdgeId, faces: &[FaceId]) -> Result<bool> {
    Ok(listed_uses(b, e, faces)? >= 2)
}

/// Whether vertex `v` of `b` is inside the sheet `faces` make: some edge through it is used by
/// them, and every such edge is inside the sheet ([`inner_edge`]). A corner of the sheet has an
/// edge of its rim through it.
pub fn inner_vertex(b: &Brep, v: VertexId, faces: &[FaceId]) -> Result<bool> {
    let mut used = false;
    for e in crate::topology::vertex::edges(b, v, None)? {
        match listed_uses(b, e, faces)? {
            0 => {}
            1 => return Ok(false),
            _ => used = true,
        }
    }
    Ok(used)
}
