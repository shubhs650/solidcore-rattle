// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::support_plan` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::support_plan::*;
pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::support_plan::*;
pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::support_plan::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::tangent_rollover::Inputs;
use super::{session_corner_of_vertex, FilletSession};
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover_at;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3};
use crate::query::brep::LazyBrep;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::topology::face::p2 as face2;
use crate::topology::face::p4 as face_p4;
use crate::topology::{edge, Brep, EdgeId, FaceId, VertexId};

impl FilletSession<'_> {
    /// Plans each end of each solver ([`plan_end`]) and keeps the plans that are kept. A
    /// query that fails while an end is planned leaves that end without a plan; only a
    /// cancellation and an unported step are passed on.
    ///
    /// # Errors
    /// A cancellation or an unported step.
    pub(super) fn plan_end_supports(&mut self, k: &Kernel) -> Result<()> {
        let ids: Vec<FilletSolverId> = self
            .executive
            .solvers
            .iter()
            .filter_map(|object| match object {
                super::FilletObject::Solver(id) => Some(*id),
                _ => None,
            })
            .collect();
        let mut plans: Vec<(FilletSolverId, usize, EndPlan)> = Vec::new();
        {
            let mut lazy = LazyBrep::from(&*self.objects.target);
            for &id in &ids {
                for end in 0..2 {
                    let planned = match self.plan_end(k, &mut lazy, id, end) {
                        Ok(planned) => planned,
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        Err(_) => Err(NoPlan::Uncertified("query failed")),
                    };
                    // kept: a run-out wholly on the last piece (the end face meets no ball
                    // section of a transfer)
                    if let Ok(plan) = planned {
                        if matches!(&plan.run_out, RunOut::Chain { ks } if ks.is_empty()) {
                            plans.push((id, end, plan));
                        }
                    }
                }
            }
        }
        // a solver planned at both of its ends is not planned: the pieces of one end are made
        // from the geometry the other end's are
        let twice: Vec<FilletSolverId> = plans
            .iter()
            .map(|(id, ..)| *id)
            .filter(|id| plans.iter().filter(|(other, ..)| other == id).count() > 1)
            .collect();
        plans.retain(|(id, ..)| !twice.contains(id));
        for (id, end, plan) in plans {
            if let Some(slot) = self
                .objects
                .solver_mut(id)?
                .base_mut()
                .end_plans
                .get_mut(end)
            {
                *slot = Some(plan);
            }
        }
        Ok(())
    }

    /// The plan of solver `id`'s end `end` (0: its edge's start, 1: its end), or why it has
    /// none.
    fn plan_end(
        &self,
        k: &Kernel,
        lazy: &mut LazyBrep<'_>,
        id: FilletSolverId,
        end: usize,
    ) -> Result<std::result::Result<EndPlan, NoPlan>> {
        // G1
        let Some(inputs) = self.rollover_inputs(id)? else {
            return Ok(Err(NoPlan::NotARound));
        };
        if inputs.chamfer {
            return Ok(Err(NoPlan::NotARound));
        }
        let target = &*self.objects.target;
        // G2
        let vertices = [
            edge::start_vertex(target, inputs.edge)?,
            edge::end_vertex(target, inputs.edge)?,
        ];
        let (Some(Some(at)), Some(Some(far_vertex))) = (
            vertices.get(end).copied(),
            vertices.get(1_usize.saturating_sub(end)).copied(),
        ) else {
            return Ok(Err(NoPlan::NotAnEnd));
        };
        if at == far_vertex || !self.is_lone_end(at) {
            return Ok(Err(NoPlan::NotAnEnd));
        }
        let tol = target
            .tolerance()
            .max(self.objects.solver(id)?.base().approx_tol_3d);
        let mut reader = Reader {
            k,
            lazy,
            tol,
            tangency: inputs.tangency,
        };
        let walk = match walk_sides(&mut reader, &inputs, at, far_vertex)? {
            Ok(walk) => walk,
            Err(why) => return Ok(Err(why)),
        };
        finish_plan(&mut reader, &walk, at)
    }

    /// Whether the corner at `vertex` is an End of one blended edge.
    fn is_lone_end(&self, vertex: VertexId) -> bool {
        session_corner_of_vertex(&self.executive, vertex)
            .and_then(|corner| self.objects.corners.get(corner.0 as usize))
            .is_some_and(|corner| {
                corner.kind == FilletCornerKind::NByOne
                    && corner.solver_eus.as_ref().is_some_and(|eus| eus.len() == 1)
            })
    }
}
