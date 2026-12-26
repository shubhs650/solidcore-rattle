// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The check that every face a blend makes is a definition (tangency-labs/solidcore#2489).
//!
//! Not upstream. #2388's direction is that every blend face is its definition S with a
//! certified net B: a round, an exact-class round or a chamfer a
//! [`ProceduralBlend`](crate::surface::procedural_blend::ProceduralBlend), a corner a
//! corner definition ([`BallPatch`](crate::surface::ball_patch::BallPatch) today), and
//! the offset of a blend the blend of the offset definition. This module names the faces
//! that are still a bare surface.
//!
//! | Rust | Role |
//! |------|------|
//! | [`BlendFaceKind`], [`CornerKind`] | what made a face |
//! | [`MadeBlendFace`] | a face an operation made, with its kind |
//! | [`BlendFaceLog`] | the faces the blends on one kernel made, while it is switched on |
//! | [`is_definition`] | whether a surface is a blend's definition |
//! | [`bare_blend_faces`] | the made faces whose surface is not a definition |
//! | [`mark_blend_faces`], [`blend_face_marks`] | marks carried by a later operation's faces |
//! | [`offsets_of_blends`] | the faces of an offset that are offsets of blend faces |
//!
//! Where the faces come from: a fillet session marks each face of its intermediate body
//! with its kind (its solver's section and class, or its corner's event) before the merge,
//! reads the marks back from the target after it and appends the target's faces to
//! [`crate::kernel::Kernel::blend_face_log`] when that is on; nothing is marked or kept
//! when it is off (the default). A later operation on blend faces is followed by marking
//! them on its operand ([`mark_blend_faces`]): its result's faces made from them carry the
//! marks, as each offset face carries its source face's attributes
//! ([`offsets_of_blends`]).
//!
//! Deviations: none (not upstream). No recursion.
pub(crate) use ::solidcore_geometry1::blend::definition_check::*;

use crate::blend::blend_corner::event::{BlendCorner, BlendCornerEvent, BlendTurn};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeValue, Behavior, TagData};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::{Brep, FaceId};

const OP: &str = "blend::definition_check";

/// Methods of [`CornerKind`] that need more than its own crate has.
pub trait CornerKindInBrep4: Sized {
    #[must_use]
    fn of(blend: Option<BlendCorner>) -> Self;
}

impl CornerKindInBrep4 for CornerKind {
    /// The kind of the faces of a corner whose blend corner is `blend` (`None` for a
    /// pinned corner).
    #[must_use]
    fn of(blend: Option<BlendCorner>) -> Self {
        let Some(blend) = blend else {
            return Self::Pinned;
        };
        match blend.event {
            BlendCornerEvent::Ball | BlendCornerEvent::SupportBall => Self::Ball,
            BlendCornerEvent::Setback => Self::Setback,
            BlendCornerEvent::End => Self::End,
            BlendCornerEvent::Join
            | BlendCornerEvent::CliffJoin { .. }
            | BlendCornerEvent::TightCornerJoin => Self::Join,
            BlendCornerEvent::Turn => match blend.turn {
                BlendTurn::Mitre => Self::Mitre,
                BlendTurn::Swept => Self::Swept,
            },
            BlendCornerEvent::Mixed => Self::Mixed,
            BlendCornerEvent::Chamfer => Self::Chamfer,
            BlendCornerEvent::None => Self::Pinned,
        }
    }
}

/// Keep a blend operation's face records only if its surrounding edit commits.
pub fn keeping_blend_face_log<T>(
    k: &mut crate::kernel::Kernel,
    edit: impl FnOnce(&mut crate::kernel::Kernel) -> Result<T>,
) -> Result<T> {
    use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};

    let log_before = k.blend_face_log.clone();
    let result = catch_unwind(AssertUnwindSafe(|| edit(k)));
    if !matches!(&result, Ok(Ok(_))) {
        k.blend_face_log = log_before;
    }
    result.unwrap_or_else(|panic| resume_unwind(panic))
}

/// A blend face whose surface is not a definition.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BareBlendFace {
    /// The face.
    pub face: FaceId,
    /// What made it.
    pub kind: BlendFaceKind,
    /// The kind of its surface ([`surface_kind_name`]).
    pub surface: &'static str,
}

/// Whether `surface` is a blend's definition: the definition accessor's answer
/// ([`Surface::procedural_blend`]), whatever the surface's kind: a procedural blend, or a
/// round of an exact class (a chamfer between planes among them) keeping its definition
/// behind its analytic kind (#2485).
///
/// The one place the check decides it.
#[must_use]
pub fn is_definition(surface: &Surface) -> bool {
    surface.procedural_blend().is_some()
}

/// The name of `surface`'s kind, as [`BareBlendFace::surface`] gives it.
#[must_use]
pub fn surface_kind_name(surface: &Surface) -> &'static str {
    match surface.kind() {
        SurfaceKind::Cone(_) => "cone",
        SurfaceKind::BSpline(_) => "b-spline",
        SurfaceKind::CurveBounded(_) => "curve-bounded",
        SurfaceKind::Plane(_) => "plane",
        SurfaceKind::SurfOfRevolution(_) => "surface-of-revolution",
        SurfaceKind::Step(_) => "step",
        SurfaceKind::OffsetSurface(_) => "offset",
        SurfaceKind::SrfInVolume(_) => "surface-in-volume",
        SurfaceKind::Sphere(_) => "sphere",
        SurfaceKind::Torus(_) => "torus",
        SurfaceKind::SurfOfExtrusion(_) => "surface-of-extrusion",
        SurfaceKind::ProceduralBlend(_) => "procedural-blend",
        SurfaceKind::BallPatch(_) => "ball-patch",
    }
}

fn not_a_face(face: FaceId) -> SolidError {
    SolidError::NotFound {
        operation: OP,
        entity: EntityRef::Face(face),
    }
}

fn no_surface(face: FaceId) -> SolidError {
    SolidError::Degenerate {
        operation: OP,
        entity: Some(EntityRef::Face(face)),
    }
}

/// The faces of `made` (faces of `brep`) whose surface is not a definition
/// ([`is_definition`]), in `made`'s order, each with its kind and its surface's kind.
///
/// # Errors
/// [`SolidError::NotFound`] for a face of `made` that is not a live face of `brep`, and
/// [`SolidError::Degenerate`] naming one without a surface: `made` does not describe
/// `brep`.
pub fn bare_blend_faces(brep: &Brep, made: &[MadeBlendFace]) -> Result<Vec<BareBlendFace>> {
    let mut out = Vec::new();
    for m in made {
        let face = brep.face(m.face).map_err(|_| not_a_face(m.face))?;
        let surface = face.surface.as_ref().ok_or_else(|| no_surface(m.face))?;
        if !is_definition(surface) {
            out.push(BareBlendFace {
                face: m.face,
                kind: m.kind,
                surface: surface_kind_name(surface),
            });
        }
    }
    Ok(out)
}

/// Marks each face of `made` (faces of `brep`) with what made it: a tag attribute
/// [`ids::FILLET_BLEND_FACE`] whose primary id is the kind's code, passed on to the faces
/// a later operation makes from it ([`Behavior::Copy`]), so [`blend_face_marks`] finds
/// them in that operation's result. Each offset face is a copy of its source face's
/// attributes, so an offset's faces made from blend faces carry their marks.
///
/// # Errors
/// [`SolidError::NotFound`] for a face of `made` that is not a live face of `brep`.
pub fn mark_blend_faces(brep: &mut Brep, made: &[MadeBlendFace]) -> Result<()> {
    for m in made {
        let mark = Attribute::tag(
            ids::FILLET_BLEND_FACE,
            TagData {
                primary_id: m.kind.code(),
                ..TagData::default()
            },
            Behavior::Copy,
        );
        brep.add_attribute(EntityRef::Face(m.face), mark)?;
    }
    Ok(())
}

/// The faces of `brep` carrying a [`mark_blend_faces`] mark, in its face order, each
/// with the kind its mark names.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a mark that is not a tag or names no kind.
pub fn blend_face_marks(brep: &Brep) -> Result<Vec<MadeBlendFace>> {
    let mut out = Vec::new();
    for &face in brep.face_list() {
        let Some(mark) = brep.find_attribute(EntityRef::Face(face), ids::FILLET_BLEND_FACE) else {
            continue;
        };
        let AttributeValue::Tag(tag) = mark.value() else {
            return Err(SolidError::invalid_input(
                OP,
                "a blend face mark is not a tag",
            ));
        };
        let kind = BlendFaceKind::from_code(tag.primary_id)
            .ok_or_else(|| SolidError::invalid_input(OP, "a blend face mark names no kind"))?;
        out.push(MadeBlendFace { face, kind });
    }
    Ok(out)
}

/// The faces of `offset`, the offset of a body whose blend faces were marked
/// ([`mark_blend_faces`]), that are offsets of blend faces: each marked face of `offset`
/// as a [`BlendFaceKind::Offset`] face, in its face order.
///
/// # Errors
/// Those of [`blend_face_marks`].
pub fn offsets_of_blends(offset: &Brep) -> Result<Vec<MadeBlendFace>> {
    Ok(blend_face_marks(offset)?
        .into_iter()
        .map(|m| MadeBlendFace {
            face: m.face,
            kind: BlendFaceKind::Offset,
        })
        .collect())
}
