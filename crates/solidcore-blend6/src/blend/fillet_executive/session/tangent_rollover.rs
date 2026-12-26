// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::tangent_rollover` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::tangent_rollover::*;
pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::tangent_rollover::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use super::ball_regular::{ball_section_at, ball_section_from, set_ball_radius};
use super::FilletObject;
use super::SessionObjects;
use super::SolverObject;
use crate::blend::edge_support::{
    edge_support, EdgeSupport, FanParameter, CURVE_TOL, LINE_SAMPLES,
};
use crate::blend::fillet_custom_solver::{OffsetSurface, SurfaceId};
use crate::blend::fillet_geom::p1::{FilletBrep, FilletSolverId, FilletVertexType};
use crate::blend::fillet_solver::p1::{
    test_manifold_tangent_rollover, FilletSolver, FilletSurfaceGenerator,
    FilletSurfaceGeneratorType, OffsetSurfaceSlot, RolledEdge, RolloverProof, SeamDomain,
};
use crate::blend::fillet_solver::p5::{edge_bounds_material, is_concave_edge};
use crate::blend::fillet_tangent_rollover::{tangent_rollover_supports, Rollover};
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ANG_TOL_RAD;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::knots::Side as KnotSide;
use crate::query::api_queries::face_normal_at_uv;
use crate::surface::offset_surface::SS_UNKNOWN;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p1 as face_p1;
use crate::topology::face::p4 as face_p4;
use crate::topology::{edge, Brep, EdgeId, FaceId, VertexId};

impl SessionObjects<'_> {
    /// Whether every rail of solver `id` rolled over a smooth far edge of its face before the
    /// trace ([`rails_wholly_past`]) lies on the face beyond, proved on the rail as traced and
    /// trimmed ([`rail_within_face`]): the acceptance of that rollover, which the sections
    /// [`rails_wholly_past`] solves only propose. `false` where a rail is not proved so, also
    /// where its proof fails ([`probe`]). A rollover decided in closed form
    /// ([`tangent_rollover_supports`], [`RolloverProof::ClosedForm`]) is not taken again here.
    ///
    /// # Errors
    /// [`SolidError::Unported`] and a cancellation from the proofs; those of the lookups.
    pub(super) fn rolled_rails_on_their_faces(
        &mut self,
        k: &Kernel,
        id: FilletSolverId,
    ) -> Result<bool> {
        let (rolled, rolled_edges, proof, geoms, fit, edgeuses, crossed, seam_split) = {
            let base = self.solver(id)?.base();
            (
                base.rolled_faces,
                base.rolled_edges,
                base.rollover_proof,
                base.fillet_geoms(),
                base.approx_tol_3d,
                base.edgeuses,
                base.crossed_seams,
                base.seam_split,
            )
        };
        if proof == RolloverProof::ClosedForm || rolled.iter().all(Option::is_none) {
            return Ok(true);
        }
        for g in geoms {
            for (which, onto) in rolled.iter().enumerate() {
                let Some(onto) = *onto else {
                    continue;
                };
                let Some(rail) = self.pseudo.geom(g)?.rail(which) else {
                    return Ok(false);
                };
                let orig_face = match edgeuses.get(which).copied().flatten() {
                    Some(eu) => eu1::face(self.target, eu)?,
                    None => None,
                };
                let within = match rolled_edges.get(which).copied().flatten() {
                    Some(rolled) => {
                        rail_on_edge(k, &*self.target, &self.pseudo, rail, rolled.edge, fit)
                    }
                    None => rail_within_face(
                        k,
                        self.target,
                        &self.pseudo,
                        rail,
                        onto,
                        orig_face,
                        crossed.and_then(|seams| seams.get(which).copied()),
                        fit,
                        seam_split,
                    ),
                };
                if probe(within)? != Some(true) {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }
}
