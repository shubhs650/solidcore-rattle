// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p6` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ObjectKey;
use crate::geom::context::{MarkLock, MarkType, ALL_MARKS};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::intersect::point_class::PointClassification;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::Surface;
use crate::topology::brep::p1::SetRegionVoidType;
use crate::topology::brep::p2::{self as brep_p2, NotifyArg};
use crate::topology::brep::p5 as brep_p5;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{NotifyEnv, NotifyState};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p2::{self as eu2, StepOffOptions};
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::shell;
use crate::topology::shell::ShellMembers;
use crate::topology::shell::ShellType;
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{self as tr, Entity, Marks};
use crate::topology::{
    Brep, BrepId, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse, FaceuseId, Loop,
    Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId, VertexId, Vertexuse,
    VertexuseId, VertexuseOwner,
};

pub const OP: &str = "topology::brep::p6";

/// A defect of the B-rep's own links ([`TopologyFailure::Defect`]), with the status
/// `SM_ERR_NULL_POINTER` of the `NER` it replaces.
pub fn broken_link(why: &'static str) -> SolidError {
    Failure::new(OP, TopologyFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}
/// Why a transfer holds no surface where the face construction reads it.
pub const TRANSFER_INSTALLED: &str =
    "the surface to build the face on was already installed on a face, though a face \
     construction installs its transfer's surface only after it has read it";

/// The single canonical location of a face-construction input surface.
#[derive(Debug)]
pub enum FaceSurfaceLocation {
    /// The caller still owns the surface.
    Owned(Box<Surface>),
    /// The surface is installed on this face.
    Installed(FaceId),
}

/// Retains the actual input surface or its actual installed face on every return.
/// Unlike the legacy value API, the caller can recover ownership after failure.
#[derive(Debug)]
pub struct FaceSurfaceTransfer {
    pub owned: Option<Surface>,
    pub installed_face: Option<FaceId>,
    /// Not upstream: the orientation of the new face's face use that lies outside the solid
    /// the face alone closes, as its maker knows it ([`FaceSurfaceTransfer::with_outside`]).
    pub outside: Option<OrientType>,
}

impl FaceSurfaceTransfer {
    /// A transfer that owns `surface`.
    pub const fn new(surface: Surface) -> Self {
        Self {
            owned: Some(surface),
            installed_face: None,
            outside: None,
        }
    }

    /// The transfer, with the orientation (relative to the surface) of the new face's face
    /// use that lies on the outside of the solid the face closes by itself (a whole sphere
    /// or torus, made alone in an empty B-rep). Not upstream. The split of the infinite
    /// region the closed face makes then takes the half that face use is in as the infinite
    /// one ([`InfiniteHalf::Of`]) instead of firing a ray to find it. The caller answers
    /// for the premise; `None` searches as upstream.
    pub fn with_outside(mut self, outside: Option<OrientType>) -> Self {
        self.outside = outside;
        self
    }

    /// The outside face use's orientation [`FaceSurfaceTransfer::with_outside`] gave.
    pub const fn outside(&self) -> Option<OrientType> {
        self.outside
    }

    /// The face the surface is installed on, once it is.
    pub const fn installed_face(&self) -> Option<FaceId> {
        self.installed_face
    }

    /// Where the surface is now.
    pub fn into_location(self) -> Result<FaceSurfaceLocation> {
        match (self.owned, self.installed_face) {
            (Some(surface), None) => Ok(FaceSurfaceLocation::Owned(Box::new(surface))),
            (None, Some(face)) => Ok(FaceSurfaceLocation::Installed(face)),
            _ => Err(SolidError::invalid_input(
                OP,
                "invalid surface transfer state",
            )),
        }
    }

    /// The surface the transfer still holds; `None` once it is installed on a face.
    pub const fn owned_surface(&self) -> Option<&Surface> {
        self.owned.as_ref()
    }

    pub fn surface_mut<'a>(&'a mut self, brep: &'a mut Brep) -> Result<&'a mut Surface> {
        if let Some(face) = self.installed_face {
            brep.face_mut(face)?.surface.as_mut().ok_or_else(|| {
                broken_link(
                    "the face the transfer installed its surface on has no surface, though \
                     only the transfer sets it",
                )
            })
        } else {
            self.owned.as_mut().ok_or_else(|| {
                broken_link(
                    "the transfer holds no surface and names no face, though it gives up its \
                     surface only to install it on a face",
                )
            })
        }
    }

    pub fn install(&mut self, brep: &mut Brep, face: FaceId) -> Result<()> {
        // Validate the destination before taking ownership: no fallible step may
        // leave the source without a recorded canonical location.
        let destination = brep.face_mut(face)?;
        let surface = self
            .owned
            .take()
            .ok_or_else(|| broken_link(TRANSFER_INSTALLED))?;
        destination.surface = Some(surface);
        self.installed_face = Some(face);
        Ok(())
    }
}
