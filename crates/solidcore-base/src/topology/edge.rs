// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edge` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError};
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::topology::face::p2 as face2;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::FaceuseId;
use crate::topology::LoopuseId;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

/// Why an edge has no blend edge use ([`blend_edgeuse_or_why`]): the cases where
/// [`blend_edgeuse`] gives `None`, told apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum NotBlendable {
    /// Its faces meet tangentially all along it (within the blend's tangency angle at
    /// each of [`crate::topology::edgeuse::p2::is_tangent_sector`]'s stations): a smooth
    /// edge, nothing to round.
    Smooth,
    /// It is not between two faces: a lamina edge, one face on one side only.
    NotTwoFaces,
    /// Its faces are tangent where the blend edge use is chosen (a third of the way along
    /// it), though not all along it (a crease running out tangentially), or folded back on
    /// each other there (a cusp).
    Tangent,
    /// Its edge uses name no sector to blend: none of the interior side oriented with its
    /// face (an inconsistent edge use).
    Ambiguous,
}
