// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_corner::topology::*;
pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
pub mod closed_turn;
pub mod end_corners;
pub mod end_smooth;

use crate::math::det;

use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, face_by_two_edgeuses, test_g1_continuity,
};
use crate::blend::fillet_corner::p3::{FilletCorner, FilletCornerKind};
use crate::blend::fillet_executive::session::{FilletObject, SolverObject};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletBrep, FilletCornerId, FilletEdgeType, FilletVertex, FilletVertexType,
};
use crate::blend::fillet_solver::p1::FilletSolver;
use crate::error::blend::{BlendFailure, CornerInput, CornerShape, FilletSetUp};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::surface::surface::Surface;
use crate::topology::edge;
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2, p3 as eu3};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, Vertex, VertexId};
use std::collections::BTreeMap;

pub mod nx1_end;

/// Actual objects used by `SmFilletConvexNxNCorner::MakeCornerTopology`.
#[derive(Debug)]
pub struct NxNTopologyEnv<'a> {
    /// The executive's kernel.
    pub k: &'a Kernel,
    /// The target whose edge uses the corner stores.
    pub target: &'a mut Brep,
    /// The executive's actual pseudo-B-rep.
    pub pseudo: &'a mut FilletBrep,
    /// This corner's identity in the executive's corner store.
    pub corner: FilletCornerId,
    /// The loaded solver of each outward edge use, in `m_pAllEUs` order
    /// (`GetFilletSolverOfEdgeuse` of the edge use, else of its mate).
    pub solvers: Vec<&'a FilletSolver>,
}

/// The side edge of an `NByOne` corner that leaves `vertex` along the filleted edge's tangent:
/// the face between them comes to a point there, so its rail crosses the side edge before the
/// vertex. A tangent seam is not one (the corner ends on it as a tangent end).
///
/// # Errors
/// Those of the edge lookups and the curve evaluations.
pub fn cusp_side_edge(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
) -> Result<Option<EdgeId>> {
    if corner.kind != FilletCornerKind::NByOne {
        return Ok(None);
    }
    let (Some(vertex), Some(solver_eus), Some(all)) = (
        corner.vertex,
        corner.solver_eus.as_deref(),
        corner.all_eus.as_deref(),
    ) else {
        return Ok(None);
    };
    let (Some(&filleted), Some(index)) = (
        solver_eus.first(),
        solver_eus
            .first()
            .and_then(|f| all.iter().position(|eu| eu == f)),
    ) else {
        return Ok(None);
    };
    let total = all.len();
    if total < 3 {
        return Ok(None);
    }
    let filleted_edge = edge_of(target, filleted)?;
    let Some(along) = leaving_tangent(k, target, filleted_edge, vertex)? else {
        return Ok(None);
    };
    let tol_deg = crate::math::rad_to_deg(corner.tangency_tol_radians);
    let cos_tol = det::cos(corner.tangency_tol_radians);
    for side in [
        *need(
            (index + total - 1)
                .checked_rem(total)
                .and_then(|i| all.get(i)),
            "preceding side edge use",
        )?,
        *need(
            (index + 1).checked_rem(total).and_then(|i| all.get(i)),
            "following side edge use",
        )?,
    ] {
        let side_edge = edge_of(target, side)?;
        if side_edge == filleted_edge
            || check_tangential_edgeuse_at_vertex(k, target, side, vertex, tol_deg)?
        {
            continue;
        }
        let Some(out) = leaving_tangent(k, target, side_edge, vertex)? else {
            continue;
        };
        if along.dot(out) >= cos_tol {
            return Ok(Some(side_edge));
        }
    }
    Ok(None)
}

impl FilletCorner {
    /// `SmFilletConvexNxNCorner::MakeCornerTopology`: one fillet vertex per face
    /// between consecutive filleted edge uses (rail/rail intersection, or a mate and a
    /// setback vertex for a setback corner), the rail edge uses of both fillets on that
    /// face, and the corner's cross edges (iso-curves of a blending corner, edges to a
    /// shared centre vertex of a three-edge bevel corner, plus the in-face edges of a
    /// setback corner).
    ///
    /// Allocations and corner-list insertions occur in native order and remain visible
    /// if a later operation fails. Vertex geometry is computed later.
    ///
    /// # Errors
    /// [`BlendFailure::CornerShapeNotBuilt`] when two consecutive edge uses share no face
    /// (`SM_ERR_NULL_POINTER`) or for a bevel corner other than three edge uses (`SM_ERR`);
    /// [`SolidError::InvalidInput`] for a different corner kind, a solver list that does
    /// not match the edge uses, or missing topology upstream dereferences; those of the
    /// solver and pseudo-topology operations.
    #[allow(clippy::too_many_lines)] // one upstream routine
    pub fn make_convex_nxn_corner_topology(&mut self, env: NxNTopologyEnv<'_>) -> Result<()> {
        fn lookup(corner: FilletCornerId, this: &FilletCorner) -> CornerLookup<'_> {
            CornerLookup {
                this: Some((Some(corner), this)),
                ..Default::default()
            }
        }
        let NxNTopologyEnv {
            k,
            target,
            pseudo,
            corner,
            solvers,
        } = env;
        let invalid = |reason: &'static str| SolidError::invalid_input(OP_NXN, reason);
        // SmFilletConcaveNxNCorner delegates its setback corners here.
        if !matches!(
            self.kind,
            FilletCornerKind::ConvexNByN | FilletCornerKind::ConcaveNByN
        ) {
            return Err(invalid("requires a convex or concave NxN corner"));
        }
        // Determine if this is a setback corner (the fork's dc757a6 drops this path, which
        // solidcore keeps, as the blend corner's Setback does not build every corner it
        // builds; `asked_setback_not_built`)
        let is_set_back = self.set_back_dist > self.approx_tol_3d * 100.0;

        // All the edges of corner are filletted
        let all = self
            .all_eus
            .clone()
            .ok_or_else(|| invalid("corner without outward edge uses"))?;
        let total_eus = all.len();
        if solvers.len() != total_eus {
            return Err(invalid("one solver per edge use required"));
        }
        let (Some(&last_eu), Some(&last_solver)) = (all.last(), solvers.last()) else {
            return Err(invalid("corner without edge uses"));
        };
        let unknown = crate::nurbs::b_spline_surface_n_lib::p2::OrientType::Unknown;

        let mut prev_eu = last_eu;
        let mut prev_solver = last_solver;
        // Create all fillet vertices
        for (&curr_eu, &curr_solver) in all.iter().zip(&solvers) {
            let common_face = face_by_two_edgeuses(target, Some(prev_eu), Some(curr_eu), None)?;
            if common_face.is_none() {
                //Unrecoverable error
                return Err(shape_not_built(OP_NXN, CornerShape::RingEdgesShareNoFace));
            }
            let prev_rail = prev_solver.find_index_of_rail_on_face(target, common_face)?;
            let curr_rail = curr_solver.find_index_of_rail_on_face(target, common_face)?;

            let curr_fv = new_corner_vertex(k, pseudo, corner)?;
            pseudo
                .fillet_vertex_mut(curr_fv)?
                .set_point_class(PointClassType::Face, common_face.map(EntityRef::Face));

            let prev_geom = prev_solver.first_fillet_geom()?;
            let curr_geom = curr_solver.first_fillet_geom()?;
            if is_set_back {
                // Will insert a new vertex before curr vert
                let new_v = new_corner_vertex(k, pseudo, corner)?;
                {
                    let fv = pseudo.fillet_vertex_mut(new_v)?;
                    fv.set_point_class(PointClassType::Face, common_face.map(EntityRef::Face));
                    fv.set_fillet_vertex_type(FilletVertexType::Mate);
                }
                self.vertices.push(new_v);
                self.vertices.push(curr_fv);
                // Setup rails of fillets
                pseudo.make_rail_edgeuse_on(
                    prev_geom,
                    prev_rail,
                    Some(new_v),
                    unknown,
                    None,
                    lookup(corner, self),
                    prev_solver,
                    target,
                )?;
                pseudo
                    .fillet_vertex_mut(curr_fv)?
                    .set_fillet_vertex_type(FilletVertexType::Setback);
                pseudo.make_rail_edgeuse_on(
                    curr_geom,
                    curr_rail,
                    Some(curr_fv),
                    unknown,
                    None,
                    lookup(corner, self),
                    curr_solver,
                    target,
                )?;
            } else {
                // Regular corner, no setbacks
                pseudo
                    .fillet_vertex_mut(curr_fv)?
                    .set_fillet_vertex_type(FilletVertexType::RailXRail);
                // Setup rails of fillets
                pseudo.make_rail_edgeuse_on(
                    prev_geom,
                    prev_rail,
                    Some(curr_fv),
                    unknown,
                    None,
                    lookup(corner, self),
                    prev_solver,
                    target,
                )?;
                pseudo.make_rail_edgeuse_on(
                    curr_geom,
                    curr_rail,
                    Some(curr_fv),
                    unknown,
                    None,
                    lookup(corner, self),
                    curr_solver,
                    target,
                )?;
                self.vertices.push(curr_fv);
            }
            prev_solver = curr_solver;
            prev_eu = curr_eu;
        }

        // Define center vert for Bevel cases
        let center_fv = if self.bevel {
            self.blending = false;
            if total_eus != 3 {
                // Will not handle other cases for now
                return Err(shape_not_built(OP_NXN, CornerShape::BevelNotOfThreeEdges));
            }
            let center = new_corner_vertex(k, pseudo, corner)?;
            pseudo
                .fillet_vertex_mut(center)?
                .set_fillet_vertex_type(FilletVertexType::FilletX2Fillets);
            Some(center)
        } else {
            // This is a blending corner (it blends all edge-fillets)
            self.blending = true;
            None
        };

        // Now, create all fillet edges
        let total = self.vertices.len();
        let vertex_at = |this: &Self, index: usize| {
            this.vertices
                .get(index)
                .copied()
                .ok_or_else(|| invalid("corner vertex index out of range"))
        };
        let mut prev_solver = last_solver;
        let mut count = 0;
        let mut curr_fv = vertex_at(self, count)?;
        for &curr_solver in &solvers {
            let prev_geom = prev_solver.first_fillet_geom()?;
            let curr_geom = curr_solver.first_fillet_geom()?;
            // Get next vertex
            count = (count + 1) % total;
            let mut next_fv = vertex_at(self, count)?;
            if is_set_back {
                // Insert a rail-rail-interpo edge
                let edge = pseudo.make_fillet_edge(Some(curr_fv), Some(next_fv), Some(corner))?;
                let Some(EntityRef::Face(common_face)) =
                    pseudo.fillet_vertex(next_fv)?.point_class_object()
                else {
                    return Err(missing_defect(
                        OP_NXN,
                        "the next corner vertex is not on a face, though the loop above set \
                         every vertex of a setback corner on the face its two edge uses share",
                    ));
                };
                {
                    let edge = pseudo.fillet_edge_mut(edge)?;
                    edge.set_fillet_edge_type(FilletEdgeType::RailRailInterpolation);
                    edge.set_original_face(Some(common_face));
                }
                self.edges.push(edge);
                curr_fv = next_fv;
                count = (count + 1) % total;
                next_fv = vertex_at(self, count)?;
            }
            let fillet_edge = if self.bevel {
                // Make edge from curr vert to center
                let edge = pseudo.make_fillet_edge(Some(curr_fv), center_fv, Some(corner))?;
                pseudo
                    .fillet_edge_mut(edge)?
                    .set_fillet_edge_type(FilletEdgeType::FilletXFillet);
                let primary = need(
                    eu1::primary_edgeuse(pseudo.brep(), edge)?,
                    "cross edge without primary edge use",
                )?;
                let mate = need(
                    eu1::mate(pseudo.brep(), primary)?,
                    "cross edge without mate edge use",
                )?;
                pseudo.set_edgeuse_fillet_geom(primary, Some(prev_geom))?;
                pseudo.set_edgeuse_fillet_geom(mate, Some(curr_geom))?;
                edge
            } else {
                // Make a cross-section (iso-curve) on fillet
                let edge = pseudo.make_fillet_edge(Some(curr_fv), Some(next_fv), Some(corner))?;
                pseudo
                    .fillet_edge_mut(edge)?
                    .set_fillet_edge_type(FilletEdgeType::CrossSection);
                let primary = need(
                    eu1::primary_edgeuse(pseudo.brep(), edge)?,
                    "cross edge without primary edge use",
                )?;
                pseudo.set_edgeuse_fillet_geom(primary, Some(curr_geom))?;
                if is_set_back {
                    pseudo
                        .fillet_vertex_mut(curr_fv)?
                        .set_mate(0, Some(next_fv));
                    pseudo
                        .fillet_vertex_mut(next_fv)?
                        .set_mate(0, Some(curr_fv));
                }
                edge
            };
            self.edges.push(fillet_edge);

            curr_fv = next_fv;
            prev_solver = curr_solver;
        }

        // Add center vertex for BEVEL case
        if let Some(center) = center_fv {
            self.vertices.push(center);
        }

        Ok(())
    }
}
