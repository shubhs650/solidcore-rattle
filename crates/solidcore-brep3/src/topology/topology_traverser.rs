// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::topology_traverser` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry7::topology::topology_traverser::*;
pub(crate) use ::solidcore_brep1::topology::topology_traverser::*;
pub(crate) use ::solidcore_brep2::topology::topology_traverser::*;

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};

use cad_geom::interval::Ivl;

use crate::curve::curve::CurveKind;
use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::axes_are_orthonormal;
use crate::geom::context::{MarkLock, MarkType};
use crate::kernel::Kernel;
use crate::math::{Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_deviation::norm_up;
use crate::nurbs::math::{NOW, NOZ};
use crate::query::edge::edge_faces;
use crate::surface::surface::p8::HeldSolveCache;
use crate::surface::surface::SurfaceKind;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::face::p2 as face;
use crate::topology::topology::Topology;
use crate::topology::{
    shell, vertex, vertexuse, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId,
    LoopuseStart, ShellId, VertexId, VertexuseId, VertexuseOwner,
};

/// Traverse connected face uses, then move each to `new_shell` in visit order
/// (`Remove` / `PostInsert`, statuses ignored upstream; [`shell::move_faceuse`]).
pub fn faceuse_shell_replacement(
    k: &mut Kernel,
    b: &mut Brep,
    marks: &mut Marks,
    start: FaceuseId,
    new_shell: ShellId,
    replaced: &mut Vec<FaceuseId>,
    lock: &MarkLock,
) -> Result<()> {
    lock.new_mark(std::slice::from_mut(&mut k.context))?;
    faceuse_traversal(k, b, marks, start, lock.mark_type(), Some(replaced))?;
    shell::move_faceuses_to_shell(b, replaced, new_shell)?;
    Ok(())
}
