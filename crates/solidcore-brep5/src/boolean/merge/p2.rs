// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::boolean::merge::p2::*;
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};

use crate::boolean::merge::p1;
use crate::boolean::merge::p1::MergeOptions;
use crate::boolean::merge::p1::VertexCopy;
use crate::boolean::topology_intersector::p1::Relations;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{native_failure, Failure, Result, SolidError};
use crate::geom::assert_array::ObjectKey;
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::math::{CPoint, NOW};
use crate::surface::surface::p2::{Surface, SurfaceKind};
use crate::topology::brep::p7::{self as brep_p7, MakeFaceOptions};
use crate::topology::edgeuse::{p1 as eu, p3 as eu3};
use crate::topology::topology as topo;
use crate::topology::{
    edge, loopuse, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, ShellId,
    VertexId,
};

pub const OP: &str = "boolean::merge::p2";
pub const OP_EDGE: &str = "boolean::merge::p2::merge_edge";
pub const OP_FACEUSE: &str = "boolean::merge::p2::make_faceuse";

/// Copy a B-spline face with its pole and the parameterisation needed by its trims.
pub fn copy_face_surface(k: &Kernel, b: &Brep, f: FaceId, surface: &Surface) -> Result<Surface> {
    let copy = surface.copy_and_add_analytics(k)?;
    if !matches!(surface.kind(), SurfaceKind::BSpline(_))
        || surface.procedural_definition().is_some()
        || !matches!(
            copy.kind(),
            SurfaceKind::Sphere(_) | SurfaceKind::SurfOfRevolution(_)
        )
    {
        return Ok(copy);
    }

    for vertex in crate::topology::face::p4::vertices(b, f, None, false, None)? {
        k.check_cancelled(OP_FACEUSE)?;
        if !crate::topology::vertex::inside_face(b, vertex, f)? {
            continue;
        }

        // The fit can open the collapsed side into a ring while staying inside
        // the distance tolerance. Use the same singular sides that its trims use.
        let tolerance = crate::topology::face::p2::tolerance(b, f)?;
        let original_sides = surface
            .get_singularities_of_face(k, tolerance, false, false)?
            .singular;
        let copy_sides = copy
            .get_singularities_of_face(k, tolerance, false, false)?
            .singular;
        if original_sides & !copy_sides != 0 {
            return surface.copy(k);
        }

        // A sphere fit retains the original net, but its analytic generator must
        // also agree with that net before the new definition is used.
        if matches!(copy.kind(), SurfaceKind::Sphere(_))
            && native_failure(copy.assert_valid(k, None, 2, ObjectKey(0)))? != Some(true)
        {
            return surface.copy(k);
        }
        break;
    }
    Ok(copy)
}

/// `SM_REVERSE_ORIENTATION(a)`: `SM_OT_SAME` becomes `SM_OT_OPPOSITE`, anything
/// else (including `SM_OT_UNKNOWN`) becomes `SM_OT_SAME`.
pub const fn reverse_orientation(o: OrientType) -> OrientType {
    match o {
        OrientType::Same => OrientType::Opposite,
        OrientType::Opposite | OrientType::Unknown => OrientType::Same,
    }
}

// ---- the constructor ---------------------------------------------------------------

/// `SmBrep::GetMinEdgeBBoxSize(rpEdge)` (`topology::brep::p2::min_edge_bbox_size`); the
/// constructor drops the edge.
pub fn min_edge_bbox_size(k: &Kernel, brep: &Brep) -> Result<f64> {
    Ok(crate::topology::brep::p2::min_edge_bbox_size(k, brep)?.0)
}

/// The intersector's identities of the two operands of a merge built on concrete
/// [`Brep`]s ([`MergeState::with_breps`]): the only objects its constructor names.
/// Callers that walk the operands' topology through the intersector choose a richer
/// handle type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum MergeOperand {
    /// The B-rep receiving the merge (`pBrep`).
    Primary,
    /// The B-rep merged into it (`pOtherBrep`).
    Other,
}

impl ClassObject for MergeOperand {
    fn class_kind(&self) -> ClassObjectKind {
        ClassObjectKind::Other
    }
}

impl SolutionObject for MergeOperand {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Other
    }
}

// ---- copying topology from the other operand -----------------------------------------

/// The notification storage and identities of the topology copied from the other
/// operand (`Notify(SM_NO_COPY, pCopy, ...)` of vertices, edges and faces). Keys must
/// be distinct across operands even when their arena ids coincide.
pub struct TopologyCopy<'a> {
    /// Records, attributes and vertex identities ([`p1::merge_vertex`]).
    pub vertices: VertexCopy<'a>,
    /// Notification identity of each other-operand edge.
    pub edge_source_key: &'a dyn Fn(EdgeId) -> ObjectRef,
    /// Notification identity of each primary edge, including freshly created ids.
    pub edge_destination_key: &'a dyn Fn(EdgeId) -> ObjectRef,
    /// Notification identity of each other-operand face.
    pub face_source_key: &'a dyn Fn(FaceId) -> ObjectRef,
    /// Notification identity of each primary face, including freshly created ids.
    pub face_destination_key: &'a dyn Fn(FaceId) -> ObjectRef,
    /// Whether `MakeFaceuse` copies the other face's surface attributes
    /// ([`copy_surface_attributes`], upstream's surface copy in `CopyAndAddAnalytics`).
    /// `false` for a copy between two B-reps' own attribute stores
    /// (`topology::brep::p7::copy_faces_from`): there a surface goes by its owner face's
    /// name, which names the destination face of the same arena id, and the source's
    /// surfaces have no lists of their own.
    pub surface_attributes: bool,
}

impl TopologyCopy<'_> {
    /// `pSource->Notify(SM_NO_COPY, pCopy, SM_NO_GET_BREP(pCopy),
    /// SM_NO_GET_BREP(pSource))`: `SM_NO_GET_BREP` is null in the pinned source.
    pub fn notify(
        &mut self,
        context: Option<&mut Context>,
        source: ObjectRef,
        copy: ObjectRef,
    ) -> Result<()> {
        // Both objects are SmTopology objects upstream, each with the default record its
        // constructor gives it; a record this crate has not made yet (a source the
        // caller seeded no record for, or an edge or face the merge just created) is
        // that default one, as in `p1::merge_vertex` (#1869).
        self.vertices.records.or_default(source.key);
        self.vertices.records.or_default(copy.key);
        topo::notify(
            self.vertices.records,
            self.vertices.attributes,
            context,
            NotifyOperation::Copy,
            source,
            Some(copy),
            None,
            None,
        )
    }
}

/// The kernel `MergeEdge` copies the curve with (the primary B-rep's context) and the
/// context the source edge and vertices are notified through.
pub enum MergeContext<'a> {
    /// A kernel and a separate notification context (or none).
    Split(&'a mut Kernel, Option<&'a mut Context>),
    /// A kernel whose notification context is already lent to its caller.
    Lent(&'a mut Kernel, &'a mut Context),
    /// One kernel whose own context is notified (both B-reps share it).
    Shared(&'a mut Kernel),
}

impl MergeContext<'_> {
    pub fn kernel(&self) -> &Kernel {
        match self {
            Self::Split(k, _) | Self::Lent(k, _) | Self::Shared(k) => k,
        }
    }

    pub fn kernel_mut(&mut self) -> &mut Kernel {
        match self {
            Self::Split(k, _) | Self::Shared(k) | Self::Lent(k, _) => k,
        }
    }

    pub fn context(&mut self) -> Option<&mut Context> {
        match self {
            Self::Split(_, context) => context.as_deref_mut(),
            Self::Lent(_, context) => Some(context),
            Self::Shared(k) => Some(&mut k.context),
        }
    }

    pub fn reborrow(&mut self) -> MergeContext<'_> {
        match self {
            Self::Split(k, context) => MergeContext::Split(k, context.as_deref_mut()),
            Self::Lent(k, context) => MergeContext::Lent(k, context),
            Self::Shared(k) => MergeContext::Shared(k),
        }
    }
}

/// What [`make_faceuse`] returns.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MadeFaceuse {
    /// `pOldRegion`: the primary region receiving the new face (`None` when the face
    /// already had a mate).
    pub old_region: Option<RegionId>,
    /// `pNewRegion`: the region made when the new face splits `old_region`.
    pub new_region: Option<RegionId>,
}

/// What [`make_faceuse_attempt`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct MakeFaceuseAttempt {
    /// The status of the operation: `Ok(())` or the upstream error.
    pub status: Result<()>,
    /// `pOldRegion`: the primary region receiving the new face (`None` on error or when
    /// the face already had a mate).
    pub old_region: Option<RegionId>,
    /// `pNewRegion`: the region made when the new face splits `old_region`.
    pub new_region: Option<RegionId>,
}

pub fn shell_region_of(b: &Brep, fu: FaceuseId) -> Result<Option<RegionId>> {
    let shell: ShellId =
        eu::faceuse_shell(b, fu)?.ok_or(dangling(OP_FACEUSE, "face use without shell"))?;
    eu::shell_region(b, shell)
}

pub fn vertex_of_vertexuse(b: &Brep, vu: Option<crate::topology::VertexuseId>) -> Result<VertexId> {
    let vu = vu.ok_or(dangling(OP_FACEUSE, "null vertex use"))?;
    vertexuse::vertex(b, vu)?.ok_or(dangling(OP_FACEUSE, "vertex use without vertex"))
}

/// The orientation of the primary edge use to look for in the radial sector of
/// `brep_edge` for the other-operand edge use `edgeuse` (opposite to it relative to
/// the vertices, since it will end up radial to it).
pub fn orientation_to_find(
    k: &Kernel,
    brep: &mut Brep,
    other: &mut Brep,
    edgeuse: EdgeuseId,
    other_edge: EdgeId,
    brep_edge: EdgeId,
    relations: &Relations,
) -> Result<OrientType> {
    let v = vertex_of_vertexuse(other, eu::vertexuse(other, edgeuse)?)?;
    let v2 = edge::other_vertex(other, other_edge, Some(v))?;
    let prim = eu::primary_edgeuse(brep, brep_edge)?
        .ok_or(dangling(OP_FACEUSE, "edge without primary edge use"))?;
    let vb = vertex_of_vertexuse(brep, eu::vertexuse(brep, prim)?)?;
    let vb2 = edge::other_vertex(brep, brep_edge, Some(vb))?;
    if Some(v) == v2 {
        // Here need to do additional work for closed loop stuff
        let tangent = |k: &Kernel, b: &mut Brep, use_: EdgeuseId, t: f64| -> Result<_> {
            eu3::normalized_evaluate(k, b, use_, t, false, true, true)?
                .first_deriv
                .ok_or(dangling(OP_FACEUSE, "no first derivative"))
        };
        let tan1 = tangent(k, other, edgeuse, 0.0)?;
        // Pointing from the vertex into the curve...
        let tan2 = -tangent(k, other, edgeuse, 1.0)?;
        let tan_ref = tangent(k, brep, prim, 0.0)?;
        let tan1 = tan1.unitize()?;
        let tan2 = tan2.unitize()?;
        let tan_ref = tan_ref.unitize()?;
        let orient = eu::orientation(brep, prim)?;
        if tan1.dot(tan_ref) > tan2.dot(tan_ref) {
            Ok(orient)
        } else {
            Ok(reverse_orientation(orient))
        }
    } else {
        let vb_rel = relations.vertices.primary(v).ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP_FACEUSE,
                BooleanStage::Merge,
                "the other edge use's vertex has no related primary vertex, though the edge \
                 was merged first, which relates both its ends",
            )
        })?;
        if vb == vb_rel {
            eu::orientation(brep, prim)
        } else if vb2 == Some(vb_rel) {
            Ok(reverse_orientation(eu::orientation(brep, prim)?))
        } else {
            Err(SolidError::boolean_defect(
                OP_FACEUSE,
                BooleanStage::Merge,
                "the vertex related to the other edge use's vertex is not an end of the \
                 primary edge, though that edge was made or related between the vertices \
                 related to the other edge's ends",
            ))
        }
    }
}

/// The attributes of the copy `MakeFaceuse` makes of a face's surface: upstream's
/// `CopyAndAddAnalytics` copies the surface through its copy constructor (or
/// `IsNurbSurfacePlane`'s `SM_NO_COPY`), which copies every attribute of the other
/// face's surface onto the new face's, a reference attribute (`SM_AI_SURFACEMAP`)
/// gaining the copy as a user. A surface goes by its owner's name (the arena name
/// without one), as the merges' surface identities.
pub fn copy_surface_attributes(
    attributes: &mut crate::geom::attribute::AttributeStore,
    other: &Brep,
    from_face: FaceId,
    brep: &Brep,
    to_face: FaceId,
) -> Result<()> {
    let surface_key = |b: &Brep, f: FaceId| -> Result<ObjectRef> {
        let surface = b.face(f)?.surface.as_ref();
        let surface = surface.ok_or(dangling(OP_FACEUSE, "face without surface"))?;
        Ok(surface.owner().unwrap_or_else(|| {
            crate::topology::brep_cache::arena_identity(
                crate::topology::brep_cache::CacheObject::Face(f),
            )
        }))
    };
    let (from, to) = (surface_key(other, from_face)?, surface_key(brep, to_face)?);
    for h in attributes.attributes(from.key) {
        attributes.copy(h, from.key, to.key)?;
    }
    Ok(())
}

/// Not upstream (WR-450, #18923): the bisection pieces the same-parameter bound of a carried
/// trim may take ([`copy_uv_trim_curves_of_other_face`]): the bisection's own cap
/// ([`MAX_PIECES`](crate::query::curve_surface_gap::MAX_PIECES)), passed as a budget so that
/// the bisection stops as soon as the enclosure of an evaluated point is past the edge's
/// tolerance (then the bound cannot be within it: a trim that slips is turned away at once,
/// not after the whole bisection on a dense net). Pieces left open when the cap is reached
/// leave the gap unenclosed, so the trim is turned away, where without a budget they would
/// be bounded as they stand.
const CARRY_PIECES: usize = crate::query::curve_surface_gap::MAX_PIECES;

/// Whether an end of edge `e` of `b` lies at a pole of a face of it (a pole point of the
/// face's surface within the vertex's and the edge's tolerances), or a face's poles cannot be
/// found (then it is taken to).
fn ends_at_a_pole(k: &Kernel, b: &Brep, e: EdgeId) -> Result<bool> {
    let reach = b.edge(e)?.tolerance;
    let mut ends = Vec::new();
    let (v0, v1) = edge::start_end_vertices(b, e)?;
    for v in [v0, v1].into_iter().flatten() {
        ends.push((
            crate::topology::vertex::point(b, v)?,
            crate::topology::vertex::tolerance(b, v)? + reach,
        ));
    }
    for eu_id in edge::edgeuses(b, e, None, None)? {
        let Some(f) = eu::face(b, eu_id)? else {
            continue;
        };
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            continue;
        };
        let found = match surface.get_singularities(k, true, false) {
            Ok(s) => s,
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            Err(_) => return Ok(true),
        };
        if found.singular == 0 {
            continue;
        }
        let Some(poles) = found.pole_points else {
            return Ok(true);
        };
        for (bit, pole) in [1_u32, 2, 4, 8].into_iter().zip(poles) {
            if found.singular & bit != 0
                && ends.iter().any(|&(p, within)| {
                    let d = p.distance(pole);
                    d <= within || d.is_nan()
                })
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Whether `surface` has a singular side (a pole: a side the surface maps to one point, as a
/// sphere's or a cone's apex), or its singular sides cannot be found (then it is taken to).
fn has_singular_side(k: &Kernel, surface: &Surface) -> Result<bool> {
    match surface.get_singularities(k, false, false) {
        Ok(s) => Ok(s.singular != 0),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(true),
    }
}

/// Not upstream (tangency-labs/solidcore#488, the fork's
/// `sm_CopyUVTrimCurvesOfOtherFace`; WR-361): gives the
/// edge uses of `new_face`, just made in `brep` from the other operand's face use
/// `other_fu`, the UV trim curves of the other edge uses they stand for. A trim is
/// parameterised by its edge's curve on its face's surface, so it stays exact where
/// the new edge is the primary mate of the other edge that `MergeEdge` copied from it
/// (one of [`Relations::copied_edges`]: the other operand's own edge, not one the
/// intersection made or related, unless the other's trim ends at a singularity of the
/// surface, where no drop of the edge can find the parameter, or the surface is a
/// pole-free curved analytic one (a cylinder, a torus) and the trim's gap from the edge at
/// equal parameters is proved within the edge's tolerance), runs on a copy of its curve
/// (the same definition, [`Curve::same_definition`](crate::curve::curve::Curve::same_definition):
/// a closed curve run the other way round, or a re-fit, is not one) over the same
/// interval, has at least the other edge's tolerance, and the
/// new face lies on the copy `MakeFaceuse` made of the other face's surface, unless the
/// edge is a line and the face a plane (`MakeFace`'s trim is already exact there). The caller
/// calls it only when that copy keeps the other surface's parameterisation (not for a
/// B-spline recognised as an analytic in its own parameterisation). The new face's
/// face use of the other face use's orientation lists its edge
/// uses in the other's order (as `MakeFace` assigns `cpOptUVCurves`). Elsewhere the
/// new edge use keeps what `MakeFace` gave it.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` for a new face without both face uses; `SM_ERR` when the two
/// face uses list different numbers of edge uses; those of the topology reads, the
/// curve copies and evaluations and `SetUVTrimCurve`.
pub fn copy_uv_trim_curves_of_other_face(
    k: &Kernel,
    brep: &mut Brep,
    other: &Brep,
    other_fu: FaceuseId,
    new_face: FaceId,
    relations: &Relations,
) -> Result<()> {
    let (fu1, fu2) = crate::topology::face::p2::faceuses(brep, new_face)?;
    let (Some(fu1), Some(fu2)) = (fu1, fu2) else {
        return Err(SolidError::boolean_null_defect(
            OP_FACEUSE,
            BooleanStage::Merge,
            "the face just made has not both of its face uses, though the kernel makes every \
             face with a pair",
        ));
    };
    let orientation = other.faceuse(other_fu)?.orientation;
    let new_fu = if brep.faceuse(fu1)?.orientation == orientation {
        fu1
    } else {
        fu2
    };
    let plane = matches!(
        brep.face(new_face)?.surface.as_ref().map(Surface::kind),
        Some(SurfaceKind::Plane(_))
    );
    let other_uses = eu::faceuse_edgeuses(other, other_fu, false, None)?;
    let new_uses = eu::faceuse_edgeuses(brep, new_fu, false, None)?;
    if other_uses.len() != new_uses.len() {
        return Err(SolidError::boolean_defect(
            OP_FACEUSE,
            BooleanStage::Merge,
            "the face made as a copy of the other face has another number of edge uses, \
             though it was made from one primary edge use for each of the other face's",
        ));
    }
    for (other_eu, new_eu) in other_uses.into_iter().zip(new_uses) {
        let Some(trim) = eu::uv_trim_curve(other, other_eu)?.0 else {
            continue;
        };
        let other_edge = eu::edge(other, other_eu)?;
        let new_edge = eu::edge(brep, new_eu)?;
        let (Some(other_edge), Some(new_edge)) = (other_edge, new_edge) else {
            continue;
        };
        if relations.edges.primary(other_edge) != Some(new_edge) {
            continue;
        }
        // An edge the other operand holds on this surface's seam stays on the side of the seam
        // its face is on (tangency-labs/solidcraft#31802)
        if !relations.copied_edges.contains(&new_edge) {
            if let Some(seam) = trim_back_on_seam(k, brep, new_eu, new_face, trim)? {
                eu::set_uv_trim_curve(
                    brep,
                    new_eu,
                    eu::UvTrimCurveArg::New(Box::new(seam)),
                    0.0,
                    true,
                    None,
                )?;
            }
        }
        // The edge takes the other face's trim (the intersector's UV curve, or the imprint's
        // drop of this very edge curve onto this surface) on a free-form surface and on an
        // analytic one without a pole and other than a plane (a cylinder, a torus). Left
        // without it, the first reader that evaluates the edge in UV (`is_topological` in the
        // post process, a vertex's sectors) dropped the curve onto the surface again: a third
        // of a cut of a weld bead by a tube. There the carried trim may lie a little farther
        // from the exact curve than a fresh drop through the analytic parameterisation
        // (#17896: 9.6e-7 against 7.1e-8 off a box's plane), well within the edge's
        // tolerance, which the gates below require: the edge as tolerant as the other's, the
        // same interval and curve, and the trim's gap from the edge at equal parameters
        // proved within the edge's tolerance (`trim_same_parameter_deviation_bound`; a pair
        // with no exact data to bound keeps the drop). A plane's drop is its exact projection,
        // as cheap as the copy, and the mesher's crescents rely on it. On a surface with a
        // pole (a sphere, a cone) the two trims differ in how the face's loops pass the pole,
        // which decides the face's pole vertex: there the edge keeps the drop, unless the
        // curve ends at the pole (#17896: a ball cut with its poles on a roll's face), where
        // the drop has no parameter to end at and the trace's is the one to keep.
        let Some(surface) = brep.face(new_face)?.surface.as_ref() else {
            continue;
        };
        let made = !relations.copied_edges.contains(&new_edge);
        // (an intersection edge on a pole-free curved analytic surface, whose trim is carried
        // only on the proved gap below)
        let newly_carried =
            made && surface.is_analytic()? && !plane && !has_singular_side(k, surface)?;
        // (an edge ending at a pole of a face of either operand passes where the faces' loops
        // decide their pole vertices: it keeps the drop, as before; the near-tangent band of
        // a cylinder through a ball's poles left a ball's face without its pole vertex)
        if made
            && surface.is_analytic()?
            && !plane
            && !has_singular_side(k, surface)?
            && (ends_at_a_pole(k, brep, new_edge)? || ends_at_a_pole(k, other, other_edge)?)
        {
            continue;
        }
        if surface.is_analytic()? && made && (plane || has_singular_side(k, surface)?) {
            let interval = other.edge(other_edge)?.interval;
            let mut singular_end = false;
            for (t, from_left) in [(interval.min(), false), (interval.max(), true)] {
                // An end the trim or the surface cannot evaluate (an error, or a failed
                // status, which reads singular in no direction) is not a singular end: the
                // edge keeps MakeFace's trim
                let Some(p) = trim
                    .evaluate(k, t, 0, from_left, false)
                    .ok()
                    .and_then(|v| v.first().copied())
                else {
                    continue;
                };
                let Ok(at) = surface.is_singularity(k, Point2::new(p.x, p.y), EFF_ZERO, false)
                else {
                    continue;
                };
                singular_end |= at.singular && at.direction != SurfParamType::Neither;
            }
            if !singular_end {
                continue;
            }
        }
        let (other_record, new_record) = (other.edge(other_edge)?, brep.edge(new_edge)?);
        // A trim lies on its edge only within that edge's tolerance (the other operand's
        // edges may have grown theirs to cover trims that point off them, as WR-450's
        // split faces do), so it stays within tolerance only on an edge as tolerant.
        if new_record.tolerance < other_record.tolerance {
            continue;
        }
        let interval = other_record.interval;
        let new_interval = new_record.interval;
        if new_interval.min() != interval.min() || new_interval.max() != interval.max() {
            continue;
        }
        let (Some(other_curve), Some(new_curve)) =
            (other_record.curve.as_ref(), new_record.curve.as_ref())
        else {
            continue;
        };
        // MergeEdge's copy of the other edge's curve, by definition: the same kind and
        // equal defining data, so the same point at every parameter (a closed curve run
        // the other way round, or a re-fit, has other data and keeps MakeFace's trim)
        if !other_curve.same_definition(new_curve) {
            continue;
        }
        // On a plane, the trim MakeFace leaves for a line edge is `Plane::drop_curve`'s
        // UV line through the edge's two projected ends: exact but for the rounding of
        // those two projections, so the copy gains nothing there. It would carry the
        // other operand's representation instead (a box's degree-1 B-spline trims, their
        // ends an ulp off the lines), which later operations read differently (#17896: a
        // fillet whose corner patch an ulp-moved edge splits the drop of, and an edge
        // tolerance 2.6 times what the trims need)
        if plane && matches!(new_curve.kind(), CurveKind::Line(_)) {
            continue;
        }
        // Not upstream (WR-450, #18923): on the other operand's own edge, which MergeEdge
        // copied, the trim stands for MakeFace's, which is dropped from the edge's curve at
        // the edge's own parameters, and every reader pairs it with the edge's other trims at
        // one edge parameter (a volume enclosure's strips, a vertex's sectors). Nothing proves
        // the other operand's trim does: an edge's tolerance covers its trims' distance from
        // it as curves, not how far their parameters slip along it, and the other operand's
        // trims come from its own operations (fillet1019's corner round extended for a
        // defeature, kept as its B-spline: a trim within 4.2e-4 of its edge, tolerance
        // 4.3e-4, but 5.9e-3 from it at equal parameters, which held the volume enclosure's
        // strips there 5.9e-3 wide). So where the pair's exact data bound it, it is carried
        // only where its same-parameter gap is proved within the new edge's tolerance
        // (`trim_same_parameter_deviation_bound`, enclosed over the whole interval: no sample
        // decides it); elsewhere the edge keeps MakeFace's trim. An edge MergeEdge did not
        // copy (one the intersection made or related) on a free-form surface, or at a
        // singular end, is not gated, and its carry stays unproved: the intersector fitted
        // the edge's curve from that trace at the trace's own parameters, so the trace is the
        // curve's source rather than a stand-in for it (solidcraft#2992's traces lie up to
        // 1.07e-5 from their edges at equal parameters, at the fit's tolerance 1e-5, and
        // MakeFace's re-fit of them is the cusped trim the carry is there to avoid). One the
        // intersection made on a cylinder or a torus (`newly_carried`) is gated here as a
        // copied edge is, and with no exact data to bound it keeps the drop
        if !made || newly_carried {
            let tol = new_record.tolerance;
            let gap = crate::topology::edgeuse::p3::trim_same_parameter_deviation_bound(
                k,
                &*brep,
                new_eu,
                trim,
                tol,
                [tol, tol],
                Some(CARRY_PIECES),
            )?;
            // (`None` is a pair with no exact data to bound it from (a UV line, whose
            // rounding moves its parameters; a surface without an exact net; a curve on a
            // surface): it is carried as before, unproved either way. A pair with exact data
            // is carried only on a bound within the tolerance: one not enclosed is
            // `Some(INFINITY)`, and a NaN bound proves nothing)
            if gap.is_some_and(|g| g.is_nan() || g > tol) {
                continue;
            }
            // (an intersection edge's trim carried on a cylinder or a torus is carried only on
            // a bound: a pair with no exact data keeps the drop, as before)
            if newly_carried && gap.is_none() {
                continue;
            }
            if newly_carried {
                k.work_counters.add_intersection_trim_carried();
            }
        }
        let copy = trim.copy(k)?;
        // TRUE = delete a trim MakeFace made for sectoring
        eu::set_uv_trim_curve(
            brep,
            new_eu,
            eu::UvTrimCurveArg::New(Box::new(copy)),
            0.0,
            true,
            None,
        )?;
    }
    Ok(())
}

/// Not upstream (tangency-labs/solidcraft#31802): the trim of `new_eu` on `new_face`, moved
/// onto the side of the surface's seam that `trim`, the other operand's trim of the same edge,
/// lies along, where the trim dropped from the edge's curve lies across the seam.
///
/// An intersection curve that touches the other operand's seam runs within tolerance of it for
/// a short stretch, and there the other operand's edge is a piece of the seam (a ball whose pole
/// lies on a round post's wall: the last few thousandths of a millimetre into the pole). The
/// primary edge it merged with keeps the intersection's own curve, up to the tolerance beside
/// the seam. Where that is across the seam from the face, the drop gives the parameter at the
/// far end of the period, and the face's loop jumps by the period there and back. On the seam
/// it is where the face had it, its other parameter (the one along the seam) that of the drop.
///
/// `None` where `trim` does not lie along a seam, where the dropped trim is on its side, and
/// where the moved trim is not proved within the edge's tolerance of the edge at equal
/// parameters ([`eu3::trim_same_parameter_deviation_bound`]).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the drop, the curve copies and the
/// bound.
fn trim_back_on_seam(
    k: &Kernel,
    brep: &mut Brep,
    new_eu: EdgeuseId,
    new_face: FaceId,
    trim: &Curve,
) -> Result<Option<Curve>> {
    let Some(surface) = brep.face(new_face)?.surface.as_ref() else {
        return Ok(None);
    };
    let Some(held) = uv_net(trim)? else {
        return Ok(None);
    };
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let weight = |p: &CPoint| if p.w == NOW { 1.0 } else { p.w };
    let along = |param, p: &CPoint| if param == SurfParamType::U { p.x } else { p.y } / weight(p);
    let mut seam = None;
    for (param, period) in [
        (SurfParamType::U, domain.u_interval()),
        (SurfParamType::V, domain.v_interval()),
    ] {
        for side in [period.min(), period.max()] {
            if held.cpts().iter().all(|p| along(param, p) == side)
                && surface.is_closed(k, &domain, param, None, false)?.0
            {
                seam = Some((param, side, 0.5 * (period.min() + period.max())));
            }
        }
    }
    let Some((param, side, middle)) = seam else {
        return Ok(None);
    };
    // MakeFace attaches a trim only where it sorts an edge's uses; the others are dropped when
    // first read, as here
    let fetch = eu3::get_or_create_uv_trim_curve(k, brep, new_eu, false, false, true)?;
    crate::error::ignored(fetch.status)?;
    let Some(made) = eu::uv_trim_curve(brep, new_eu)?.0 else {
        return Ok(None);
    };
    let Some(mut moved) = uv_net(made)? else {
        return Ok(None);
    };
    if moved
        .cpts()
        .iter()
        .any(|p| (along(param, p) < middle) == (side < middle))
    {
        return Ok(None);
    }
    for p in moved.cpts_mut() {
        let on_seam = side * weight(p);
        if param == SurfParamType::U {
            p.x = on_seam;
        } else {
            p.y = on_seam;
        }
    }
    let moved = Curve::from(BSplineCurve::from_nurb(moved, 2, false));
    let Some(e) = eu::edge(brep, new_eu)? else {
        return Ok(None);
    };
    let tolerance = brep.edge(e)?.tolerance;
    let gap = eu3::trim_same_parameter_deviation_bound(
        k,
        brep,
        new_eu,
        &moved,
        tolerance,
        [tolerance, tolerance],
        Some(CARRY_PIECES),
    )?;
    Ok(gap.is_some_and(|g| g <= tolerance).then_some(moved))
}

/// The control net of a UV trim that is a B-spline or a line; `None` for any other.
fn uv_net(trim: &Curve) -> Result<Option<NlCurve>> {
    Ok(match trim.kind() {
        CurveKind::BSpline(c) => Some(c.nurb_ref()?.clone()),
        CurveKind::Line(c) => Some(c.base_with_nurb()?.nurb_ref()?.clone()),
        _ => None,
    })
}

// ---- merging added topology ------------------------------------------------------------

/// What [`MergeBrep::stitch_vertex_pairs`] returns (`SmStitch::StitchVertexPairs`,
/// two-list overload).
#[derive(Debug, Clone, PartialEq)]
pub struct StitchedVertices<O> {
    /// `rProcessedVerts`: the surviving glued vertices (from the first list).
    pub processed: Vec<O>,
    /// `rDeletedVerts`: the glued vertices deleted, in step with `processed`.
    pub deleted: Vec<O>,
    /// `rdMaxVertexGap`.
    pub max_vertex_gap: f64,
    /// `rdMinUnstitchedVertGap`.
    pub min_unstitched_vert_gap: f64,
}

/// What [`MergeBrep::split_edges_with_vertices`] returns
/// (`SmStitch::SplitEdgesWithVertices`).
#[derive(Debug, Clone, PartialEq)]
pub struct SplitEdges<O> {
    /// `rProcessedVerts`: the vertices that split an edge.
    pub processed_verts: Vec<O>,
    /// `rSplitEdges`: the edges that were split.
    pub split_edges: Vec<O>,
    /// `rNewEdges`: the edges the splits created (also appended to the edge list).
    pub new_edges: Vec<O>,
    /// `rdMaxVertexGap`.
    pub max_vertex_gap: f64,
    /// `rdMinUnstitchedVertGap`.
    pub min_unstitched_vert_gap: f64,
}

/// What [`MergeBrep::stitch_edges_of_vertices`] returns
/// (`SmStitch::StitchEdgesOfVertices`).
#[derive(Debug, Clone, PartialEq)]
pub struct StitchedEdges<O> {
    /// `rGluedEdges`: the edges that survived being glued.
    pub glued: Vec<O>,
    /// `rDeletedEdges`: the edges gluing deleted, in step with `glued`.
    pub deleted: Vec<O>,
    /// `rdMaxEdgeGap`.
    pub max_edge_gap: f64,
    /// `rdMinUnstitchedEdgeGap`.
    pub min_unstitched_edge_gap: f64,
}

/// The `SmStitch` [`MergeState::merge_added_topology`] builds (`SmStitch
/// sStitcher(sCB, dThisTol)` with a default `SmStitchCallback`) and the members it
/// sets; the stitch tolerance changes (`SetStitchTol3d`) between the three calls.
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean members
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StitchSettings {
    /// `m_dStitchTol3d`.
    pub stitch_tol_3d: f64,
    /// `m_bMakingManifoldSolid`.
    pub making_manifold_solid: bool,
    /// `m_bIgnoreProblems`.
    pub ignore_problems: bool,
    /// `m_bDoRegionNesting`.
    pub do_region_nesting: bool,
    /// `m_bFastEdgeCompare`.
    pub fast_edge_compare: bool,
    /// `m_bValidateResult` (`FALSE`).
    pub validate_result: bool,
    /// `m_bSqueezeSmallEdges` (`FALSE`).
    pub squeeze_small_edges: bool,
    /// `m_bSplitEdgesWithVertices` (`TRUE`).
    pub split_edges_with_vertices: bool,
    /// `m_bRemoveLaminarSlivers` (`FALSE`).
    pub remove_laminar_slivers: bool,
}

/// The four flags of [`MergeState::merge_added_topology`], in the order of
/// upstream's definition.
///
/// The header declares `bDoGluing` (unused) *before* the four flags, but the
/// definition takes it *after* them, so a caller relying on the declared defaults
/// `(TRUE, FALSE, TRUE, TRUE, TRUE)` passes `bMakingManifoldSolid = TRUE` and
/// `bFastEdgeCompare = FALSE`. [`Default`] is that effective result; both upstream callers pass all four explicitly.
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean arguments
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MergeAddedOptions {
    /// `m_bMakingManifoldSolid`.
    pub making_manifold_solid: bool,
    /// `m_bFastEdgeCompare`.
    pub fast_edge_compare: bool,
    /// `m_bDoRegionNesting`.
    pub do_region_nesting: bool,
    /// `m_bIgnoreProblems`.
    pub ignore_problems: bool,
}

impl Default for MergeAddedOptions {
    /// The declared defaults as the definition receives them: `(TRUE, FALSE, TRUE,
    /// TRUE)`.
    fn default() -> Self {
        Self {
            making_manifold_solid: true,
            fast_edge_compare: false,
            do_region_nesting: true,
            ignore_problems: true,
        }
    }
}

/// `MergeAddedFace`'s fixed flags: `(FALSE, TRUE, TRUE, TRUE)`.
pub const MERGE_ADDED_FACE_OPTIONS: MergeAddedOptions = MergeAddedOptions {
    making_manifold_solid: false,
    fast_edge_compare: true,
    do_region_nesting: true,
    ignore_problems: true,
};

/// What [`MergeState::merge_added_topology`] returns.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MergedTopology {
    /// `rnNumEdgesStitched`: the glued and imprinted edges (null entries included).
    pub num_edges_stitched: usize,
    /// `rdMaxVertGap`.
    pub max_vert_gap: f64,
    /// `rdMaxEdgeGap`.
    pub max_edge_gap: f64,
    /// `rdMinUnstitchedVertGap`.
    pub min_unstitched_vert_gap: f64,
    /// `rdMinUnstitchedEdgeGap`.
    pub min_unstitched_edge_gap: f64,
}

pub const OP_ADDED: &str = "boolean::merge::p2::merge_added_topology";

/// `SmTArray::FindElement` + `AddUnique`, backed by a deterministic membership set so
/// insertion stays O(log n) while preserving exact `Vec` order.
pub fn add_unique<O: Ord + Copy>(list: &mut Vec<O>, seen: &mut BTreeSet<O>, item: O) {
    if seen.insert(item) {
        list.push(item);
    }
}

/// Remove the first matching occurrence in `list` for each entry in `deleted` in a single
/// linear pass, preserving the exact order of all remaining elements.
pub fn remove_first_occurrences<O: Ord + Copy>(list: &mut Vec<O>, deleted: &[O]) {
    if deleted.is_empty() {
        return;
    }
    let mut counts: BTreeMap<O, usize> = BTreeMap::new();
    for &item in deleted {
        *counts.entry(item).or_insert(0) += 1;
    }
    list.retain(|item| {
        if let Some(remaining) = counts.get_mut(item) {
            if *remaining > 0 {
                *remaining -= 1;
                return false;
            }
        }
        true
    });
}

/// `if (list.FindElement(item, lIdx)) list[lIdx] = NULL;` (the first occurrence).
pub fn null_first<O: PartialEq + Copy>(list: &mut [Option<O>], item: O) {
    if let Some(slot) = list.iter_mut().find(|s| **s == Some(item)) {
        *slot = None;
    }
}
