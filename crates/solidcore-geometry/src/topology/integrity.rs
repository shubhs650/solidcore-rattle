// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::integrity` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeSet;

use crate::error::{EntityRef, Result, SolidError};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::shell::ShellMembers;
use crate::topology::{
    edge, Arena, ArenaId, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopEdge,
    LoopId, LoopuseId, LoopuseStart, RegionId, ShellId, VertexId, VertexuseId, VertexuseOwner,
};
#[cfg(doc)]
use crate::topology::{Edge, Face, Loop, Shell};

/// The face of `l` as `SmLoop::GetFace` reads it: through its primary loop use and that
/// loop use's face use. `None` where a link is missing.
pub fn derived_loop_face(b: &Brep, l: LoopId) -> Option<FaceId> {
    let lu = b.loops().get(l)?.loopuse?;
    let fu = b.loopuses().get(lu)?.faceuse?;
    b.faceuses().get(fu)?.face
}
