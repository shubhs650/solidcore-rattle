// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::cliff_overflow` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::cliff_overflow::*;
pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::cliff_overflow::*;
pub(crate) use ::solidcore_blend6::blend::fillet_executive::session::cliff_overflow::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{invalid, FilletExecutive, FilletObject, FilletSession, SessionObjects, SolverObject};
use crate::blend::fillet_cliff_overflow::Refusal;
use crate::blend::fillet_executive::p3::{FaceFit, NoRoomReason, SolverGeometryAccess};
use crate::blend::fillet_geom::p1::{FilletErrorType, FilletGeomId, FilletSurfaceStorage};
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::error::blend::{BlendFailure, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Vec3, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::{edge, edgeuse::p1 as eu1, FaceId};

impl FilletSession<'_> {
    /// `GetFilletErrorInfo()->NoteError(code, comment)` of a [`Refusal`].
    pub(super) fn note_refusal(&mut self, refusal: Refusal) {
        self.executive.note_trim_refusal(refusal);
    }
}

impl FilletSession<'_> {
    /// Not the fork's (SolidCraft #27668): a cliff overflow whose trim at its creases failed
    /// or refused it (`trimmed`), where a chamfer of it overflows a face into the body's
    /// material at an end of mixed convexity
    /// ([`FilletExecutive::end_runs`](crate::blend::fillet_executive::p3::FilletExecutive::end_runs)):
    /// refused as running past its face into the material
    /// ([`NoRoomReason::RailRunsPastFaceIntoMaterial`]), naming the largest size at which
    /// those blends stay on their faces, the least of where a rail passes the far end of
    /// its side at such an end and of [`FilletExecutive::note_fit_on_its_faces`]: below it
    /// the overflow, the trim's cause, is absent. Open, so less the fit margin; the site
    /// named is the bound whose size is noted. Just past that size the flat the trim would
    /// leave on the wall beyond the face is smaller than the tolerance its pieces are sewn
    /// to, and the trim does not sew. Only the blends the failure is at count: where the
    /// trim notes an edge, that edge's blend; a failure it notes on no edge is no blend's. A
    /// cancelled call, a trim refused with its own reason, and a trim with no such blend or no
    /// size named keep the trim's result; the refusal keeps the trim's failure as its cause.
    ///
    /// # Errors
    /// The refusal, or `trimmed`'s; those of the sizing, where it is cancelled or unported.
    pub(super) fn refuse_end_overflow_not_trimmed(
        &mut self,
        k: &mut Kernel,
        trimmed: Result<()>,
    ) -> Result<()> {
        let Err(failed) = trimmed else {
            return Ok(());
        };
        // a trim refused with its own reason keeps it
        if failed.is_unported_or_cancelled()
            || self.executive.error.code == FilletErrorType::NoRoom as i32
        {
            return Err(failed);
        }
        let noted = self.executive.error.clone();
        // a failure the trim notes on no edge is no blend's
        let Some(at) = noted.edge else {
            return Err(failed);
        };
        let mut site: Option<(FilletObject, FaceFit<FilletObject>, f64)> = None;
        for (solver, run) in self.executive.end_runs.clone() {
            let Some(fit) = run.fit.filter(|_| run.into_material) else {
                continue;
            };
            if !self.objects.geometry_generator_is_linear(solver)? {
                continue;
            }
            // a failure the trim notes on an edge is that edge's blend's
            if self.objects.geometry_edge(solver)? != at {
                continue;
            }
            let on_faces = match self
                .executive
                .note_fit_on_its_faces(k, &mut self.objects, solver)
            {
                Ok(on_faces) => on_faces,
                Err(stopped) if stopped.is_unported_or_cancelled() => {
                    self.executive.error = noted;
                    return Err(stopped);
                }
                Err(_) => continue,
            };
            // of the blend's bounds, and of the blends, the one whose size is noted least
            for bound in std::iter::once(fit).chain(on_faces) {
                self.executive.note_open_fit(
                    &self.objects,
                    true,
                    bound.size,
                    bound.kind,
                    solver,
                )?;
                let Some((size, _)) =
                    FilletExecutive::open_fit(&self.objects, bound.size, bound.kind, solver)?
                else {
                    continue;
                };
                if site.as_ref().is_none_or(|(_, _, s)| size < *s) {
                    site = Some((solver, bound, size));
                }
            }
        }
        let Some((solver, fit, _)) = site.filter(|_| self.executive.fit_radius >= 0.0) else {
            self.executive.error = noted;
            return Err(failed);
        };
        let edge = self.objects.geometry_edge(solver)?;
        let refused = self.executive.record_no_room(
            NoRoomReason::RailRunsPastFaceIntoMaterial,
            "Fillet Error: a rail runs off the face it rolls on into the body's material at an end of the blend, and the blend past the face does not trim into the body",
        );
        self.executive.error.edge = Some(edge);
        if let (Some(face), Some(at)) = (fit.face, fit.at) {
            self.executive.error.vertex = None;
            self.executive.error.end_face = None;
            self.executive.error.side_face = Some(face);
            self.executive.error.location = Some(at);
            self.executive.error.no_room_without_site = false;
        }
        refused.map_err(|_| {
            Failure::new(
                OP,
                BlendFailure::NoRoom(NoRoomReason::RailRunsPastFaceIntoMaterial),
            )
            .caused_by(failed)
            .into_error()
        })
    }
}
