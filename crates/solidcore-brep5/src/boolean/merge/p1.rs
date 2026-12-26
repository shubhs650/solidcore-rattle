// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::boolean::merge::p1::*;

use std::collections::{BTreeMap, BTreeSet, HashSet};

use crate::boolean::topology_intersector::p1::Relations;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::a_object::{self, BooleanOperation};
#[cfg(feature = "test-support")]
use crate::geom::attribute::ObjectKey;
use crate::geom::attribute::{ids, AttributeStore};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::Context;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep as qbrep;
use crate::query::brep::BoundingBoxOptions;
use crate::topology::brep::p4;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::shell;
use crate::topology::topology::{self as topo};
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, FaceuseId, RegionId, ShellId, VertexId};

/// Whether the surfaces of two faces coincide within their tolerances. A radial sector
/// only compares the faces at a mated edge, where tangent surfaces that part further
/// along (a fillet against a fillet 1e-4 off) read as coincident; faces are coincident
/// only when their surfaces are. Plane, cone (a cylinder is a cone of semi-angle 0),
/// sphere and torus pairs are decided from their definitions within the larger face
/// tolerance ([`crate::surface::surface::p2::Surface::same_analytic_surface`]), two planes and every other kind keep
/// the sector's answer.
///
/// # Errors
///
/// A null-pointer error for a face without a surface (the radial sector that found
/// the pair has dereferenced both); those of the face bounding boxes.
pub fn faces_coincide(
    k: &Kernel,
    brep: &Brep,
    face: FaceId,
    other: &Brep,
    other_face: FaceId,
) -> Result<bool> {
    // Both faces come from a radial sector, whose classification dereferenced their surfaces.
    let (Some(a), Some(b)) = (
        brep.face(face)?.surface.as_ref(),
        other.face(other_face)?.surface.as_ref(),
    ) else {
        return Err(SolidError::boolean(OP, BooleanFailure::FaceWithoutSurface));
    };
    // The larger face tolerance, and the two faces together: where the surfaces must agree.
    let (tol, region) =
        crate::query::face::p1::surface_comparison_extent(k, brep, face, other, other_face)?;
    // Two quadrics of one kind part where the sector cannot see: decided from their
    // definitions. The sector decides the rest: two planes (their gap is what its step-off
    // measures), two different kinds (tangent, they can stay within the tolerance over a
    // patch, #2412's sphere cap on a box face), and any kind with no definition to compare
    // (offset, B-spline, extrusion, revolution), where the sampled check is not exact enough
    // to overrule it (offset against offset reads the faces of the golden case
    // `round_merge_deleted_surface_user_problemShell15_face8_inset` as apart and moves it).
    Ok(a.same_analytic_surface(b, tol, &region).unwrap_or(true))
}

/// Reuse a mated primary vertex or create a shell vertex, relate it and notify
/// the source of its copy. Null source succeeds with no output, as upstream.
/// `region = None` forwards the infinite-region default of `MakeShellVertex`.
/// `SM_NO_GET_BREP` expands to null in the pinned source, so both B-rep
/// notification arguments remain `None`. The reference enables `SM_USE_OLDTOL`:
/// a larger source tolerance is copied before notification. `other` is mutable
/// because `Relate` of a new vertex may raise the source vertex's tolerance.
pub fn merge_vertex(
    brep: &mut Brep,
    other: &mut Brep,
    source: Option<VertexId>,
    region: Option<RegionId>,
    relations: &mut Relations,
    copy: &mut VertexCopy<'_>,
    mut context: Option<&mut Context>,
) -> Result<Option<VertexId>> {
    let Some(source) = source else {
        return Ok(None);
    };
    other.vertex(source)?;
    let dest = if let Some(dest) = relations.vertices.primary(source) {
        dest
    } else {
        let point = other.vertex(source)?.point;
        let mut env = edge::NotifyEnv {
            records: copy.records,
            attributes: copy.attributes,
            context: context.as_deref_mut(),
            key_of: copy.destination_key,
        };
        let (_, dest) =
            crate::topology::brep::p9::make_shell_vertex(brep, region, point, &mut env)?;
        relations.relate_vertices(brep, dest, other, source)?;
        dest
    };
    brep.vertex(dest)?;
    let tolerance = vertex::tolerance(other, source)?;
    if tolerance > vertex::tolerance(brep, dest)? {
        vertex::set_tolerance(brep, dest, tolerance, true, true)?;
    }
    // Both vertices are SmTopology objects upstream; a record this crate has not made
    // yet (a vertex the merge did not create) is the default one.
    let source_ref = (copy.source_key)(source);
    let dest_ref = (copy.destination_key)(EntityRef::Vertex(dest));
    copy.records.or_default(source_ref.key);
    copy.records.or_default(dest_ref.key);
    topo::notify(
        copy.records,
        copy.attributes,
        context,
        NotifyOperation::Copy,
        source_ref,
        Some(dest_ref),
        None, // SM_NO_GET_BREP(pBrepVertex) is NULL in pinned SmTypes.h.
        None, // SM_NO_GET_BREP(pVertexInOther) is NULL as well.
    )?;
    Ok(Some(dest))
}

/// The first half of `SmTemporaryBrepTransform(pTI)`, the scoped origin shift of
/// manifold Booleans: the union of the operands' boxes (`brep` boxed in
/// `primary_kernel`'s context, `other` in `other_kernel`'s; a failure is returned, where
/// upstream left the box initialised, WR-586) gives a center; when its squared length
/// exceeds `MIN_SHIFT_CENTER_LENGTH_SQ` the operands need the translation by `-center`.
/// [`TemporaryBrepShift::apply`] is the second half (the boxes are computed before either
/// operand moves, as upstream).
///
/// # Errors
///
/// Box errors.
pub fn temporary_brep_transform(
    primary_kernel: &Kernel,
    other_kernel: &Kernel,
    brep: &Brep,
    other: &Brep,
) -> Result<TemporaryBrepShift> {
    // A failed box must not select a shift from an unwritten extent.
    let bbox1 = qbrep::calculate_bounding_box(primary_kernel, brep, BoundingBoxOptions::default())?;
    let bbox2 = qbrep::calculate_bounding_box(other_kernel, other, BoundingBoxOptions::default())?;
    let bbox = bbox1.union(&bbox2);
    Ok(TemporaryBrepShift {
        shift: temporary_shift_of_box(&bbox),
    })
}
