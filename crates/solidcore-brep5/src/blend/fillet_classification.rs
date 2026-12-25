// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_classification` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::object::ObjectRef;
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind};
use crate::math::Point3;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::{Brep, BrepId, EdgeId, EdgeuseId, FaceId, LoopId, VertexId, VertexuseId};

/// Which actual body owns fillet geometry or topology.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum FilletBody {
    /// The caller's target B-rep.
    Target,
    /// The executive's pseudo-B-rep.
    Pseudo,
    /// The B-rep of a surface/surface fillet's second base face when that face is not
    /// in the target (upstream `pBaseFace->GetBrep()` of the second rail).
    SecondBase,
}

/// An actual classification object, or an explicitly indexed legacy handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum FilletClassObject {
    /// A handle supplied by an existing indexed classification caller.
    Legacy(EntityRef),
    /// Topology in the specified actual body.
    Topology(FilletBody, EntityRef),
    /// The retained 3D curve of this body's edge.
    Curve(FilletBody, EdgeId),
    /// The retained UV curve of this body's edgeuse.
    TrimCurve(FilletBody, EdgeuseId),
    /// The retained surface of this body's face.
    Surface(FilletBody, FaceId),
    /// A curve in no body that a classification is given: 0 = its 3D curve, 1 = its UV
    /// curve (the fork's end section of `EndSectionsFitTheirFaces`, tangency-labs/smlib
    /// `a307480`, an intersection curve classified against the end face).
    FreeCurve(u8),
}

impl FilletClassObject {
    /// Resolve a base-face topology object (of the target or of a surface/surface
    /// fillet's second base B-rep) without accepting pseudo or geometry handles.
    ///
    /// # Errors
    /// A handle outside the target topology domain.
    pub fn target_entity(self) -> Result<EntityRef> {
        match self {
            Self::Legacy(entity)
            | Self::Topology(FilletBody::Target | FilletBody::SecondBase, entity) => Ok(entity),
            _ => Err(SolidError::invalid_input(
                "blend::fillet_classification",
                "classification object is not target topology",
            )),
        }
    }

    /// Project only an explicitly legacy handle for an indexed provider.
    #[must_use]
    pub const fn legacy(self) -> Option<EntityRef> {
        match self {
            Self::Legacy(entity) => Some(entity),
            _ => None,
        }
    }
}

impl ClassObject for FilletClassObject {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Legacy(entity) | Self::Topology(_, entity) => entity.class_kind(),
            Self::Curve(..) | Self::TrimCurve(..) | Self::FreeCurve(_) => ClassObjectKind::Curve,
            Self::Surface(..) => ClassObjectKind::Surface,
        }
    }
}
