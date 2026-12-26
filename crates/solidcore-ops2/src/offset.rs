// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::error::offset::OffsetFailure;
use solidcore::error::{ErrorKind, Reason};
use solidcore::geom::attribute::{ids, Attribute, Behavior};
use solidcore::offset::construction::extract::ConstructionOptions;
use solidcore::offset::construction::extract_sheet::construct_offset_sheet;
use solidcore::offset::construction::mitres::sheet_meets_sharply;
use solidcore::offset::draft::{draft_surfaces, Draft, DraftRefusal};
use solidcore::offset::offset_executive::by_shell::{offset_by_shell, shell_by_shell};
use solidcore::offset::offset_executive::closed_thicken::{
    orient_closed_sheet_outward, thicken_closed_symmetric,
};
use solidcore::offset::offset_executive::p1::certified_offset_surface_with_joints;
use solidcore::offset::offset_executive::p2::{
    inset_cutting_necks, local_operation_simple, offset_brep_simple, shell_brep_simple,
    OffsetOptions, ShellOptions,
};
use solidcore::offset::offset_executive::past_axis::torus_grown_past_its_hole;
use solidcore::offset::offset_executive::tube_pinch::offset_with_pinched_rims;
use solidcore::offset::offset_faces::{OffsetFacesExecutive, OffsetFacesRefusal};
use solidcore::offset::thin_features::shell_brep_with_walls;
use solidcore::offset::wall_room::{
    face_offset_room_of_proved, shell_wall_room, shell_wall_room_of_proved, WallRoom,
};
use solidcore::surface::surface::{Surface, SurfaceKind};
use solidcore::topology::brep::local_events::{
    classify_planar, Decision, EventKind as LocalKind, EventReport,
    Unclassified as LocalUnclassified,
};
use solidcore::topology::brep::local_operation::{transformed_face_surface, FaceMotion};
use solidcore::topology::brep::p2::is_manifold_solid;
use solidcore::topology::brep::sheet::turn_over_sheet;
use solidcore::{Brep, EntityRef, FaceId, Kernel, SolidError, Vec3};

use crate::body::{finish_closed, finish_proved, finish_under, Body, Contract, Expect, Proof};
use crate::error::status as kernel_status;
use crate::order::{self, Order};
use crate::session::{read_body, with_body, with_body_proof};
use crate::{Error, OffsetRefusal, RecordEntity, Result, Unsoundness};

use solidcore::offset::draft::drafted_through;

impl Body {
    /// Where a face of this body has an outline that touches itself ([`outline_touch`]): a
    /// loop through one vertex twice (not a seam's end), or a vertex of one loop on another
    /// loop of the face; the first such vertex's point, or `None`. What a shell that failed
    /// without saying why can be told: an offset cannot keep such a face's outline.
    ///
    /// # Errors
    /// The kernel's error; [`Error::Internal`] for a body a panic left unfinished.
    pub fn outline_touch(&self) -> Result<Option<[f64; 3]>> {
        read_body("outline_touch", self, |k, b| outline_touch(k, b))
    }
}

/// (#18568) For a shell that failed without saying why: where a face of `b` has an outline
/// that touches itself. That is a loop that passes through one vertex twice (not a seam's end),
/// or a vertex of one loop that is a vertex of another loop of the face too, or lies on one of
/// its edges within the vertex's and the edge's tolerances (exact distances to the edges'
/// curves). The first such vertex's point, if any.
pub fn outline_touch(k: &Kernel, b: &Brep) -> solidcore::Result<Option<[f64; 3]>> {
    use solidcore::topology::edgeuse::p1 as eu1;
    use solidcore::topology::vertex;
    for f in solidcore::topology::brep::p1::faces(b, None)? {
        let Some(fu) = b.face(f)?.faceuse else {
            continue;
        };
        let loopuses = eu1::faceuse_loopuses(b, fu, false, None)?;
        // each loop's vertices and edges
        let mut loops = Vec::new();
        for lu in loopuses {
            let (mut vertices, mut edges) = (Vec::new(), Vec::new());
            // each edge use's edge and the vertex it starts at
            for eu in eu1::loopuse_edgeuses(b, lu)? {
                let start = match eu1::vertexuse(b, eu)? {
                    Some(vu) => b.vertexuse(vu)?.vertex,
                    None => None,
                };
                if let (Some(e), Some(v)) = (b.edgeuse(eu)?.edge, start) {
                    edges.push(e);
                    vertices.push(v);
                }
            }
            // A loop through one vertex twice pinches there, unless it is a seam's end: the
            // seam's edge in the loop twice, once each way.
            for (n, &v) in vertices.iter().enumerate() {
                let again = vertices.iter().skip(n + 1).any(|&w| w == v);
                let seam_end = edges
                    .iter()
                    .zip(&vertices)
                    .any(|(e, &w)| w == v && edges.iter().filter(|&f| f == e).count() > 1);
                if again && !seam_end {
                    let p = vertex::point(b, v)?;
                    return Ok(Some([p.x, p.y, p.z]));
                }
            }
            loops.push((vertices, edges));
        }
        for (i, (vertices, _)) in loops.iter().enumerate() {
            for (j, (others, edges)) in loops.iter().enumerate() {
                if i == j {
                    continue;
                }
                for &v in vertices {
                    let p = vertex::point(b, v)?;
                    if others.contains(&v) {
                        return Ok(Some([p.x, p.y, p.z]));
                    }
                    for &e in edges {
                        // an edge the kernel cannot measure the point against is not touched
                        if matches!(
                            solidcore::query::api_queries::vertex_on_edge(k, b, v, e),
                            Ok(true)
                        ) {
                            return Ok(Some([p.x, p.y, p.z]));
                        }
                    }
                }
            }
        }
    }
    Ok(None)
}
