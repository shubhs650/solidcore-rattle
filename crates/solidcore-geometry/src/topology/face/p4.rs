// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p4` has in this crate, besides all that the crates below have under this name.


use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{self, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::intersect::curve_class::p1::{CrvDirOnFaceType, CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::profile::profile_scope;
use crate::query::face::p2::face_cache_tree;
use crate::query::face::p2::face_surface_cache;
use crate::query::face::p2::point_classify;
use crate::query::face::p2::BrepCacheFace;
use crate::query::face::p2::FaceSurfaceCache;
use crate::query::face::p2::PointClassifyOptions;
use crate::surface::surface::p5::{within_a_pole, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::surface::surface::p8::{FaceSolveCache, HeldSolveCache};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::SurfaceCache;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::loopuse::{self, AttributeFilter};
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseId, VertexId, VertexuseId};

pub const OP: &str = "topology::face::p4";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

// ---- upward-use getters ----------------------------------------------------------------

/// `GetBrep`: the B-rep of the face's upward face use's shell, `None` while the face has
/// no face use (during construction or destruction) or its shell no B-rep.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a face
/// use without shell (an assert upstream, then `NULL`: reported instead).
pub fn brep(b: &Brep, f: FaceId) -> Result<Option<&Brep>> {
    let Some(fu) = b.face(f)?.faceuse else {
        // Can be null during destruction or during construction before being connected
        return Ok(None);
    };
    let Some(sh) = b.faceuse(fu)?.shell else {
        return Ok(None);
    };
    crate::topology::shell::shell_brep(b, sh)
}

/// The loop uses of the upward face use selected as [`eu1::faceuse_loopuses`] selects
/// them; none without face use.
pub fn selected_loopuses(
    b: &Brep,
    f: FaceId,
    tgt_loops_only: bool,
    tgt_loops: Option<&[LoopId]>,
) -> Result<Vec<LoopuseId>> {
    match b.face(f)?.faceuse {
        Some(fu) => eu1::faceuse_loopuses(b, fu, tgt_loops_only, tgt_loops),
        None => Ok(Vec::new()),
    }
}

/// `GetEdges`: the edges of each selected loop use ([`loopuse::edges`]: distinct within
/// the loop, in CCW order) appended loop by loop, so an edge two loops share is listed
/// twice; with `attribute` only those holding the attribute. None without face use.
///
/// # Errors
///
/// Those of [`eu1::faceuse_loopuses`] and [`loopuse::edges`];
/// [`SolidError::InvalidInput`] for an edge use without edge.
pub fn edges(
    b: &Brep,
    f: FaceId,
    attribute: Option<AttributeFilter<'_>>,
    tgt_loops_only: bool,
    tgt_loops: Option<&[LoopId]>,
) -> Result<Vec<EdgeId>> {
    // init output
    let mut out = Vec::new();

    // for every UpwardFaceuse->Loopuse
    for lu in selected_loopuses(b, f, tgt_loops_only, tgt_loops)? {
        // accumulate edges
        for e in loopuse::edges(b, lu, attribute)? {
            out.push(e.ok_or_else(|| null("GetEdges: edge use without edge"))?);
        }
    }
    Ok(out)
}

/// `GetVertices`: the vertices of each selected loop use ([`loopuse::vertices`]: the
/// vertex of a vertex loop use, else the distinct start vertices of its edge uses in
/// CCW order) appended loop by loop; with `attribute` only those holding the attribute.
/// None without face use.
///
/// # Errors
///
/// Those of [`eu1::faceuse_loopuses`] and [`loopuse::vertices`];
/// [`SolidError::InvalidInput`] for a vertex use without vertex.
pub fn vertices(
    b: &Brep,
    f: FaceId,
    attribute: Option<AttributeFilter<'_>>,
    tgt_loops_only: bool,
    tgt_loops: Option<&[LoopId]>,
) -> Result<Vec<VertexId>> {
    // init output
    let mut out = Vec::new();

    // for every UpwardLoopuse
    for lu in selected_loopuses(b, f, tgt_loops_only, tgt_loops)? {
        // accumulate vertices
        for v in loopuse::vertices(b, lu, attribute)? {
            out.push(v.ok_or_else(|| null("GetVertices: vertex use without vertex"))?);
        }
    }
    Ok(out)
}

/// `GetUpwardLoopuses`: the loop uses of the upward face use selected as
/// [`eu1::faceuse_loopuses`] selects them (all, the outer one, or the uses of
/// `tgt_loops` on this face use); none without face use.
///
/// # Errors
///
/// Those of [`eu1::faceuse_loopuses`].
pub fn upward_loopuses(
    b: &Brep,
    f: FaceId,
    tgt_loops_only: bool,
    tgt_loops: Option<&[LoopId]>,
) -> Result<Vec<LoopuseId>> {
    selected_loopuses(b, f, tgt_loops_only, tgt_loops)
}

/// Whether face `f` has loop uses ([`upward_loopuses`] of all loops is not empty):
/// whether it has trim boundaries. A trimmed surface cache's point test classifies a
/// solution only on such a face; a face without loop uses keeps every solution. It
/// reads the face use's list in place (the point test asks it per solution).
///
/// # Errors
///
/// Those of [`upward_loopuses`].
pub fn has_loopuses(b: &Brep, f: FaceId) -> Result<bool> {
    match b.face(f)?.faceuse {
        Some(fu) => Ok(!b.faceuse(fu)?.loopuses.is_empty()),
        None => Ok(false),
    }
}

// ---- connection ------------------------------------------------------------------------

/// The face of a face use.
fn faceuse_face(b: &Brep, fu: crate::topology::FaceuseId) -> Result<Option<FaceId>> {
    Ok(b.faceuse(fu)?.face)
}

/// `pFaceuse->GetShell()` of a face use upstream dereferences (`None` is the null face
/// use).
fn faceuse_shell(
    b: &Brep,
    fu: Option<crate::topology::FaceuseId>,
) -> Result<Option<crate::topology::ShellId>> {
    let fu = fu.ok_or_else(|| null("IsConnectedTo: face without face use"))?;
    Ok(b.faceuse(fu)?.shell)
}

/// `pFaceuse->GetShell()->GetRegion()`: both dereferenced upstream.
fn faceuse_region(
    b: &Brep,
    fu: Option<crate::topology::FaceuseId>,
) -> Result<Option<crate::topology::RegionId>> {
    let sh = faceuse_shell(b, fu)?.ok_or_else(|| null("IsConnectedTo: face use without shell"))?;
    Ok(b.shell(sh)?.region)
}

/// `IsConnectedTo`: whether the face connects to `target`: itself, one of its face uses,
/// a loop or loop use of it, a vertex or edge on it, a vertex use or edge use of one of
/// its face uses, the shell or region of either face use; `true` for `None` and any
/// other kind.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`vertex::faces`] and
/// [`edge::faces`]; [`SolidError::InvalidInput`] where upstream dereferences null: a
/// loop use without face use; for a shell target a missing face use it reaches (the
/// second only when the first's shell is not the target); for a region target also a
/// face use without shell.
pub fn is_connected_to(b: &Brep, f: FaceId, target: Option<EntityRef>) -> Result<bool> {
    // no work - no Topo
    let Some(target) = target else {
        return Ok(true);
    };

    // switch on cpConnectTgt type
    match target {
        EntityRef::Vertexuse(vu) => match vertexuse::faceuse(b, vu)? {
            Some(fu) => Ok(faceuse_face(b, fu)? == Some(f)),
            None => Ok(false),
        },
        EntityRef::Vertex(v) => Ok(vertex::faces(b, v)?.contains(&f)),
        EntityRef::Edgeuse(eu) => match eu1::faceuse(b, eu)? {
            Some(fu) => Ok(faceuse_face(b, fu)? == Some(f)),
            None => Ok(false),
        },
        EntityRef::Edge(e) => Ok(edge::faces(b, e, None)?.contains(&f)),
        EntityRef::Face(x) => Ok(x == f),
        EntityRef::Faceuse(fu) => Ok(faceuse_face(b, fu)? == Some(f)),
        // `pLoop->GetFace()`: through the loop use and its face use (the port's
        // `Loop::face` cache only where those links are missing)
        EntityRef::Loop(l) => {
            let cached = b.loop_(l)?.face;
            Ok(crate::topology::integrity::derived_loop_face(b, l).unwrap_or(cached) == f)
        }
        EntityRef::Loopuse(lu) => {
            let fu = b
                .loopuse(lu)?
                .faceuse
                .ok_or_else(|| null("IsConnectedTo: loop use without face use"))?;
            Ok(faceuse_face(b, fu)? == Some(f))
        }
        EntityRef::Shell(s) => {
            let (fu1, fu2) = super::p2::faceuses(b, f)?;
            Ok(faceuse_shell(b, fu1)? == Some(s) || faceuse_shell(b, fu2)? == Some(s))
        }
        EntityRef::Region(r) => {
            let (fu1, fu2) = super::p2::faceuses(b, f)?;
            Ok(faceuse_region(b, fu1)? == Some(r) || faceuse_region(b, fu2)? == Some(r))
        }
        // arrive here when cpConnectTgt is an unsupported type - return TRUE
        EntityRef::Brep(_) => Ok(true),
    }
}

// ---- vertex sector ---------------------------------------------------------------------

/// `SmClassifyProblem` (`SmCurveClass.h`), co-ported by `query.face_p1`.
pub use crate::query::face::p1::ClassifyProblem;
