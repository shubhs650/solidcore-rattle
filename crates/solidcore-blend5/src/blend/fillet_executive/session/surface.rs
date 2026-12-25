// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::surface` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::classification;
use super::invalid;
use super::FilletObject;
use super::SolverObject;
use crate::blend::fillet_classification::FilletBody;
use crate::blend::fillet_custom_solver::SurfaceId;
use crate::blend::fillet_executive::p2::SurfaceFilletOptions;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_geom::p1::{FilletBrep, FilletSolverId};
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSurfaceGenerator};
use crate::blend::fillet_solver::p5::RailClassificationContext;
use crate::blend::fillet_standard_solver::p1::{BoundaryTrimmingType, SurfaceSurfaceFs};
use crate::blend::fillet_standard_solver::surface_surface::{BaseBodies, SurfaceSurfaceContext};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::vector2d::Vec2;
use crate::kernel::Kernel;
use crate::math::PI;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::{Brep, FaceId};

pub const OP: &str = "blend::fillet_executive::session::surface";

/// `SM_DEG2RAD(adeg)`.
pub fn deg_to_rad(deg: f64) -> f64 {
    deg * (PI / 180.0)
}

/// Entry `i` of an intersection's UV curve list (a [`BlendFailure::Defect`] with
/// `SM_ERR_NULL_POINTER` for a null curve, which upstream dereferences).
pub fn uv(list: &[Option<Curve>], i: usize) -> Result<&Curve> {
    list.get(i).and_then(Option::as_ref).ok_or_else(|| {
        Failure::new(
            OP,
            BlendFailure::Defect {
                why: "the offset surfaces' intersection has no UV curve for a curve it found: \
                      the intersection is asked for both surfaces' UV curves, one per curve",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })
}

/// A face given to the surface fillet without a surface
/// ([`BlendFailure::FaceHasNoSurface`] at the face; status `SM_ERR_NULL_POINTER`, upstream
/// `NER` of `GetSurface()`).
pub fn face_without_surface(face: FaceId) -> SolidError {
    Failure::new(OP, BlendFailure::FaceHasNoSurface)
        .with_status(SM_ERR_NULL_POINTER)
        .at(EntityRef::Face(face))
        .into_error()
}

/// The objects `SmSurfaceSurfaceFS::CalcFilletGeom` reaches in a live session.
pub struct SurfaceSurfaceSession<'a> {
    pub corners: &'a [crate::blend::fillet_corner::p3::FilletCorner],
}

impl RailClassificationContext for SurfaceSurfaceSession<'_> {
    fn rail_curve(
        &self,
        edge: crate::topology::EdgeId,
    ) -> crate::blend::fillet_classification::FilletClassObject {
        classification::Context {
            corners: self.corners,
        }
        .rail_curve(edge)
    }
    fn rail_mate_uv_curve(
        &self,
        pseudo: &Brep,
        mate: crate::topology::EdgeuseId,
    ) -> Option<crate::blend::fillet_classification::FilletClassObject> {
        classification::Context {
            corners: self.corners,
        }
        .rail_mate_uv_curve(pseudo, mate)
    }
    fn classify(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        pseudo: &Brep,
        face: FaceId,
        class: &mut crate::intersect::curve_class::p1::CurveClassification<
            crate::blend::fillet_classification::FilletClassObject,
        >,
    ) -> Result<()> {
        classification::Context {
            corners: self.corners,
        }
        .classify(k, target, pseudo, face, class)
    }
    fn corner_type(
        &self,
        corner: crate::blend::fillet_geom::p1::FilletCornerId,
    ) -> Result<crate::blend::fillet_geom::p1::FilletCornerType> {
        classification::Context {
            corners: self.corners,
        }
        .corner_type(corner)
    }
    fn corner_blend_tests(
        &self,
        corner: crate::blend::fillet_geom::p1::FilletCornerId,
    ) -> Result<(bool, bool)> {
        classification::Context {
            corners: self.corners,
        }
        .corner_blend_tests(corner)
    }
    fn corners(&self) -> crate::blend::fillet_geom::p1::CornerLookup<'_> {
        crate::blend::fillet_geom::p1::CornerLookup::table(self.corners)
    }
}

impl SurfaceSurfaceContext for SurfaceSurfaceSession<'_> {
    fn classify_rail(
        &mut self,
        k: &Kernel,
        bases: &mut BaseBodies<'_>,
        pseudo: &Brep,
        side: usize,
        face: FaceId,
        cc: &mut crate::intersect::curve_class::p1::CurveClassification<
            crate::blend::fillet_classification::FilletClassObject,
        >,
    ) -> Result<()> {
        let BaseBodies { target, second } = bases;
        let Some(second) = second.as_deref_mut().filter(|_| side == 1) else {
            return self.classify(k, target, pseudo, face, cc);
        };
        // The second rail's original face lies in the second base B-rep: classify it
        // there, naming that body's topology as the second base's.
        let mut cache = crate::query::face::p2::CurveOnClassifyCache::default();
        let result = {
            let objects = classification::Objects {
                target,
                pseudo,
                second: Some(second),
                classified: FilletBody::SecondBase,
                free: [None, None],
            };
            crate::query::face::p2::curve_on_classify_cached(
                k, second, face, &objects, true, cc, true, false, true, &mut cache,
            )
        };
        cache.apply_uv_trim_updates(second)?;
        result.map(|_| ())
    }
    fn split_and_trim(
        &mut self,
        k: &Kernel,
        solver: &mut FilletSolver,
        bases: &BaseBodies<'_>,
        pseudo: &mut FilletBrep,
        fillet_geom_index: usize,
        trim_type: BoundaryTrimmingType,
    ) -> Result<()> {
        // The classifications only read the rails' curves and the base topology,
        // which the split leaves as they are: resolve them in a copy of the pseudo body.
        let snapshot = pseudo.brep().clone_standing_for_self()?;
        let objects = classification::Objects {
            target: bases.target,
            pseudo: &snapshot,
            second: bases.second.as_deref(),
            classified: FilletBody::Target,
            free: [None, None],
        };
        solver.split_and_trim_fillet_surface_with(
            k,
            pseudo,
            &objects,
            fillet_geom_index,
            trim_type,
            // CreateEndCurve's SM_BT_BLEND tangents read the edge each rail's end
            // vertex is classified on: the second rail's lies in the second base
            [
                bases.target,
                bases.second.as_deref().unwrap_or(bases.target),
            ],
        )
    }
}
