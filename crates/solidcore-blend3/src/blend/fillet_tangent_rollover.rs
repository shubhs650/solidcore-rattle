// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_tangent_rollover` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_tangent_rollover::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_solver::p1::{test_manifold_tangent_rollover, FilletSolver};
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR};
use crate::geom::global_solver::SolverOperation;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::knots::Side as KnotSide;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::face::p4 as face_p4;
use crate::topology::{edge, Brep, EdgeId, FaceId};

/// Where a ball of radius 0 touches each of `solver`'s faces at the point `point` of its
/// filleted edge, the guesses of the ball's section there: the edge point, or for a rail
/// rolled over a smooth far edge of its face (`solver.rolled_faces`) the point of that edge
/// nearest it ([`rolled_edge_point`]), on the face beyond. The edge point lies off the face
/// beyond, and dropped on its surface it may land where the section solve finds the ball
/// rolling on another sheet of that surface (the far side of a boss). The rolled-over edge's
/// point may lie on the surface's seam (a boss whose seam runs up that edge), where it has two
/// parameters: the one on the side the ball rolls onto is the guess
/// ([`SectionSeed::seam_side`]).
///
/// # Errors
///
/// Those of the topology queries and of [`rolled_edge_point`].
pub fn section_seeds(
    k: &Kernel,
    target: &mut Brep,
    solver: &FilletSolver,
    point: Point3,
) -> Result<[SectionSeed; 2]> {
    let mut seeds = [SectionSeed {
        point,
        seam_side: None,
        rolled: false,
    }; 2];
    let tol = target.tolerance();
    for (rail, seed) in seeds.iter_mut().enumerate() {
        let Some(onto) = solver.rolled_faces.get(rail).copied().flatten() else {
            continue;
        };
        let Some(own) = solver.edgeuse(rail)? else {
            continue;
        };
        let Some(from) = crate::topology::edgeuse::p1::face(target, own)? else {
            continue;
        };
        if let Some(p) = rolled_edge_point(k, target, from, onto, point, solver.tangency_tolerance)?
        {
            *seed = SectionSeed {
                point: p,
                seam_side: seam_side_hint(p, point, tol),
                rolled: true,
            };
        }
    }
    Ok(seeds)
}
