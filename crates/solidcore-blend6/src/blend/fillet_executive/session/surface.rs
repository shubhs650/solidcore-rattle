// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend5::blend::fillet_executive::session::surface::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::classification;
use super::invalid;
use super::FilletObject;
use super::SessionObjects;
use super::SolverObject;
use crate::blend::fillet_classification::FilletBody;
use crate::blend::fillet_custom_solver::SurfaceId;
use crate::blend::fillet_executive::p2::SurfaceFilletOptions;
use crate::blend::fillet_executive::p3::{ErrorInfo, FaceConstructionAccess, FaceStitchAccess};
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

impl SessionObjects<'_> {
    /// The B-rep of base surface `side`'s face: the second base B-rep for the second
    /// surface when the session has one, otherwise the target.
    pub fn base_body(&self, side: usize) -> &Brep {
        match &self.second_base {
            Some(base) if side == 1 => base.body,
            _ => self.target,
        }
    }

    /// `new SmSurfaceSurfaceFS(crContext, dTolerance, dAngTol, dTanTol, |r1|, |r2|,
    /// *pSur1, *pSur2, bOrient1, bOrient2, sGuess1, sGuess2)`, then
    /// `SetFilletTrimType(eFilTrimType)` and `SetReverseTrim(bReverseTrim)`. The surfaces
    /// are those of target faces `faces`.
    #[allow(clippy::too_many_arguments)] // the native constructor's parameters
    pub fn allocate_surface_surface_solver(
        &mut self,
        k: &Kernel,
        tolerance: f64,
        ang_tol: f64,
        tan_tol: f64,
        radii: [f64; 2],
        faces: [FaceId; 2],
        orientations: [bool; 2],
        guesses: [Vec2; 2],
        trim_type: BoundaryTrimmingType,
        reverse_trim: bool,
    ) -> Result<FilletSolverId> {
        let id = FilletSolverId(
            u32::try_from(self.solvers.len()).map_err(|_| invalid("too many solvers"))?,
        );
        let mut surfaces = Vec::with_capacity(2);
        for (side, face) in faces.into_iter().enumerate() {
            let surface = self
                .base_body(side)
                .face(face)?
                .surface
                .clone()
                .ok_or_else(|| face_without_surface(face))?;
            surfaces.push((surface, SurfaceId::Face(face)));
        }
        let [s1, s2]: [(Surface, SurfaceId); 2] = surfaces
            .try_into()
            .map_err(|_| invalid("two surfaces expected"))?;
        // Reserve the identity before construction writes a geometry pointing at it.
        self.solvers.push(None);
        let mut solver = SurfaceSurfaceFs::new(
            k,
            &mut self.pseudo,
            id,
            tolerance,
            ang_tol,
            tan_tol,
            radii,
            [s1, s2],
            orientations,
            guesses,
        )?;
        solver.set_fillet_trim_type(trim_type);
        solver.base.solver.set_reverse_trim(reverse_trim);
        *self
            .solvers
            .get_mut(id.0 as usize)
            .ok_or_else(|| invalid("lost solver slot"))? =
            Some(SolverObject::SurfaceSurface(Box::new(solver)));
        Ok(id)
    }
}
