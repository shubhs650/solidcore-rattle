// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry::surface::procedural_blend::*;
use crate::methods::*;

pub mod convert;
pub mod corner;
pub mod offset;

use crate::math::det;
use std::cell::Cell;
use std::sync::Arc;

use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_section::shared_profile::SharedProfile;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
use chamfer::{ChamferDefinition, ChamferSize};
use record::{ChamferKindRecord, ChamferRecord, ChamferSizeRecord};

/// Re-certifies every face of `b` whose surface is a blend by its definition
/// ([`ProceduralBlend::recertify`]), as a body rebuilt from a record must be before its
/// faces are operands.
///
/// # Errors
///
/// `SM_ERR` naming the first face whose net is not proved within its bound of its
/// definition (or is not a net of its definition's stations); those of the face lookups.
pub fn recertify_faces(k: &Kernel, b: &crate::topology::Brep) -> Result<()> {
    for &f in b.face_list() {
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            continue;
        };
        if let Some(blend) = surface.procedural_blend() {
            blend.recertify(k).map_err(|e| {
                // (a cancel ends the operation; it is no refusal of the face)
                if e.is_cancelled() {
                    return e;
                }
                Failure::new(OP_RECERTIFY, SurfaceFailure::NetNotCertified)
                    .at(crate::error::EntityRef::Face(f))
                    .caused_by(e)
                    .into_error()
            })?;
        }
    }
    Ok(())
}

/// Methods of [`BlendRef`] that need more than its own crate has.
pub trait BlendRefInBrep<'a>: Sized {
    fn recertify(&self, k: &Kernel) -> Result<f64>;
}

impl<'a> BlendRefInBrep<'a> for BlendRef<'a> {
    /// Re-certifies the net against the definition ([`ProceduralBlend::recertify`],
    /// [`exact::ExactRound::recertify`]): the distance proved.
    ///
    /// # Errors
    ///
    /// Those of the two re-certifications.
    fn recertify(&self, k: &Kernel) -> Result<f64> {
        match *self {
            Self::Procedural(p) => p.recertify(k),
            Self::Exact { round, net } => round.recertify(k, net),
            Self::Corner { corner, net } => corner.recertify(k, net),
            Self::Draft { draft, net } => draft.recertify(k, net),
            Self::SectionBlend { blend, net } => blend.recertify(net),
            Self::FootBlend { blend, net } => blend.recertify(k, net),
        }
    }
}
