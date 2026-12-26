// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Topology at the end of one filleted edge.
//!
//! Upstream: `source/SMLib/src/SmFilletCorner.cpp` (44–119, 443–506, 5642–5815,
//! 5990–6443, 6487–6859).
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`FilletCorner::make_nx1_corner_topology`] | `SmFilletNx1Corner::MakeCornerTopology` |
//! | [`FilletCorner::make_nx2_corner_topology`] | `SmFilletNx2Corner::MakeCornerTopology` |
//! | [`FilletCorner::make_convex_nxn_corner_topology`] | `SmFilletConvexNxNCorner::MakeCornerTopology` |
//! | `find_side_edgeuse`, `find_closed_side_edgeuse` | `sm_FindSideEdgeuse`, `sm_FindClosedSideEdgeuse` |
//! | `same_convexity_edges` | `same_convexity_edges` |
//! | `is_tangent_seam_at_vertex` | `sm_IsTangentSeamAtVertex` (fork 856b54e) |
//! | [`FilletCorner::make_closed_turn_topology`] ([`closed_turn`]) | the blend corner's closed Turn, in place of `SmFilletNx1ClosedCorner::MakeCornerTopology` (#2349) |
//! | [`FilletCorner::make_3x2_mixed_corner_topology`] ([`mixed_3x2`]) | `SmFillet3x2MixedConvexityCorner::MakeCornerTopology` |
//! | `make_4x2_concave_corner_topology` (crate, `concave_4x2`) | `SmFilletNx2Corner::Make4x2ConcaveCornerTopology` |
//! | `FilletCorner::make_end_face_mitre_topology` (crate, `end_face_mitre`) | none: the Mitre turn of two blended edges next to each other round a vertex of four, which `SmFilletNx2Corner::MakeCornerTopology` refuses |
//! | 4x3, open and degenerate corners ([`end_corners`]) | `SmFillet4x3Corner`, `SmFilletOpenCorner`, `SmFilletDegenerateCorner` `::MakeCornerTopology` |
//!
//! Deviations: the caller lends the actual target, pseudo-B-rep and solver.
//! Not the fork's (#2843): a tangent seam whose across face does not reach the other side
//! edge is no tangent end; the rail ends on it as on an edge of opposite convexity.
//! Missing topology that native dereferences is an input error. The Nx1 end rib,
//! surface extension and cap topology are in [`nx1_end`]; the mixed-convexity 4x2
//! corner's `Make4x2ConcaveCornerTopology` is in `concave_4x2`. The Nx2 corner's two solvers are resolved by the
//! caller (upstream looks them up after the 4x2 checks; the lookup has no effects).
//! An unset `sm_TestG1Continuity` angle (upstream reads it uninitialised) is an input
//! error where the mixed-convexity tests read it. The convex `NxN` corner's solvers are
//! resolved by the caller before any allocation (upstream resolves each inside its
//! vertex loop; the lookups have no effects), and its unused `GetEdges` read is
//! omitted. The Nx2 corner has no mixed-convexity 3-sided face: it mitres the blends as at
//! a corner of uniform convexity (WR-642, the fork's tangency-labs/smlib@4f06e72; formerly
//! `Kernel::fixes.fillet_mitre_concave_face_corners`). The Nx2 corner is the blend
//! corner's Turn: never tangent or blending (`SmBlendCorner::Classify` made those pairs a
//! Join), at four edges mitred without the G1 and mixed-convexity tests (WR-697, the fork's
//! smlib#113 e4083c8). A tangent side that is a tangent seam is the rail's tangent end (a rail/edge
//! crossing, the end face across the seam; WR-600, the fork's
//! tangency-labs/smlib@856b54e). There is no recursion.
pub(crate) use ::solidcore_blend1::blend::fillet_corner::topology::*;
pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::*;
pub(crate) use ::solidcore_blend3::blend::fillet_corner::topology::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod ball;
pub mod closed_turn;
pub mod concave_4x2;
pub mod concave_nxn;
pub mod end_corners;
pub mod end_face_mitre;
pub(crate) mod end_smooth {
    pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::end_smooth::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_corner::topology::end_smooth::*;
}
pub mod join;
pub mod mixed;
pub mod mixed_3x2;
pub mod swept_turn;

use crate::math::det;
pub use ball::BallTopologyEnv;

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

/// Actual objects used by `SmFilletNx2Corner::MakeCornerTopology`.
#[derive(Debug)]
pub struct Nx2TopologyEnv<'a> {
    /// The executive's kernel.
    pub k: &'a Kernel,
    /// The target whose edge uses the corner stores.
    pub target: &'a mut Brep,
    /// The executive's actual pseudo-B-rep.
    pub pseudo: &'a mut FilletBrep,
    /// This corner's identity in the executive's corner store.
    pub corner: FilletCornerId,
    /// The loaded solvers of the corner's first and second filleted edge use
    /// (`GetFilletSolverOfEdgeuse`).
    pub solvers: [&'a FilletSolver; 2],
}

/// Actual objects used by `SmFilletNx1Corner::MakeCornerTopology`.
#[derive(Debug)]
pub struct Nx1TopologyEnv<'a> {
    /// The executive's kernel.
    pub k: &'a Kernel,
    /// The target whose edge uses the corner stores.
    pub target: &'a mut Brep,
    /// The executive's actual pseudo-B-rep.
    pub pseudo: &'a mut FilletBrep,
    /// This corner's identity in the executive's corner store.
    pub corner: FilletCornerId,
    /// The loaded concrete solver of the corner's filleted edge use.
    pub solver: &'a mut SolverObject,
    /// The executive's live global-merge switch.
    pub do_global_merge: &'a mut bool,
    /// The executive's `m_vExtendedSurfacesMap`.
    pub extended_surfaces: &'a mut BTreeMap<FaceId, Surface>,
    /// The executive's `m_vTopoEdges`.
    pub topo_edges: &'a mut Vec<Option<FilletObject>>,
}

fn find_closed_side_edgeuse(
    target: &Brep,
    solver: &FilletSolver,
    side: EdgeuseId,
    rail: usize,
) -> Result<EdgeuseId> {
    let filleted = need(solver.edgeuse(0)?, "solver without first edge use")?;
    let same_vertex = vertex_of(target, side)? == vertex_of(target, filleted)?;
    let neighbour = if same_vertex {
        need(
            eu1::cw_edgeuse(target, filleted)?,
            "filleted edge use without CW neighbour",
        )?
    } else {
        need(
            eu1::ccw_edgeuse(target, filleted)?,
            "filleted edge use without CCW neighbour",
        )?
    };
    if (rail == 0) == same_vertex {
        need(eu1::mate(target, neighbour)?, "side edge use without mate")
    } else {
        Ok(neighbour)
    }
}

/// Methods of [`FilletCorner`] that need more than its own crate has.
pub trait FilletCornerInBlend4Part6: Sized {
    fn make_nx1_corner_topology(
        &mut self,
        env: Nx1TopologyEnv<'_>,
    ) -> Result<Option<nx1_end::Nx1GapCheck>>;
}

impl FilletCornerInBlend4Part6 for FilletCorner {
    /// Construct the rails and end rib of an actual `NByOne` corner and, at a
    /// mixed-convexity corner, the extended end surface and the cap topology.
    ///
    /// Allocations and corner-list insertions occur in native order and remain
    /// visible if a later operation fails. Vertex geometry is computed later, except
    /// for the gap checks of a mixed-convexity end face spanning several faces: they
    /// end upstream's routine and are returned for the caller to run at once.
    ///
    /// # Errors
    /// Invalid topology or a different corner kind; those of the actual solver,
    /// convexity, surface-extension and pseudo-topology operations.
    fn make_nx1_corner_topology(
        &mut self,
        env: Nx1TopologyEnv<'_>,
    ) -> Result<Option<nx1_end::Nx1GapCheck>> {
        let Nx1TopologyEnv {
            k,
            target,
            pseudo,
            corner,
            solver: solver_object,
            do_global_merge,
            extended_surfaces,
            topo_edges,
        } = env;
        let solver = solver_object.base();
        if self.kind != FilletCornerKind::NByOne {
            return Err(invalid("requires an NByOne corner"));
        }
        let filleted = need(
            self.solver_eus
                .as_deref()
                .and_then(|eus| eus.first())
                .copied(),
            "corner without filleted edge use",
        )?;
        let geometry = solver.first_fillet_geom()?;
        let all = need(self.all_eus.as_deref(), "corner without outward edge uses")?;
        let total = all.len();
        let index = need(
            all.iter().position(|&eu| eu == filleted),
            "filleted edge use not in corner",
        )?;
        let mut sides = [
            *need(
                all.get((index + total - 1) % total),
                "preceding side edge use",
            )?,
            *need(all.get((index + 1) % total), "following side edge use")?,
        ];
        let [side0, side1] = sides;
        let closed_side = side0 == side1;
        let vertex = need(self.vertex, "corner without vertex")?;
        let same = [
            same_convexity_edges(k, target, filleted, side0, vertex)?,
            same_convexity_edges(k, target, filleted, side1, vertex)?,
        ];
        // A side edge whose faces meet tangentially at the vertex is of the filleted
        // edge's convexity with WR-600's fix (tangency-labs/smlib@7992ec7). Such an edge
        // is a tangent seam T, and the rail on its side ends at a tangent end there:
        // where it crosses T, on the edge or on T continued past the vertex
        // (`tangent_side`, tangency-labs/smlib@856b54e).
        let (mut same, mut tangent_side) = tangent_sides_same_convexity(
            k,
            target,
            filleted,
            sides,
            vertex,
            crate::math::rad_to_deg(self.tangency_tol_radians),
            same,
        )?;
        // A tangent seam closes the corner only when the face across it reaches the other
        // side edge: that face is the end face, and the end rib lies on it. With a face
        // between them (a half cylinder's end disc standing on the line where a flat runs
        // tangent into a round) nothing lies across the rail's end on that face, which
        // only touches the blend. The rail ends on the seam as on any edge of opposite
        // convexity, and the end face is the one past the other side edge (#2843).
        // One wall held as two faces is no face between them (SolidCraft #24512): where the
        // face across the seam meets the other side edge's face along the one edge between
        // them at the vertex, tangentially there, and its surface continued holds the other
        // side edge, the seam closes the corner as on one face (`wall_in_two_faces`).
        let mut seam_side = [false, false];
        if !closed_side && total > 3 {
            for kk in 0..2 {
                let other = 1 - kk;
                if !*need(tangent_side.get(kk), "side index")?
                    || *need(tangent_side.get(other), "side index")?
                {
                    continue;
                }
                let seam = *need(sides.get(kk), "side index")?;
                let seam_face = eu1::face(target, seam)?;
                // the seam's edge use on the face across it from the blend
                let seam_across = if is_fillet_side_face(target, filleted, seam_face)? {
                    radial(target, seam)?
                } else {
                    seam
                };
                let across = eu1::face(target, seam_across)?;
                let other_side = *need(sides.get(other), "side index")?;
                if across != eu1::face(target, other_side)?
                    && across != eu1::face(target, radial(target, other_side)?)?
                    && !wall_in_two_faces(
                        k,
                        target,
                        all,
                        index,
                        seam_across,
                        other_side,
                        vertex,
                        crate::math::rad_to_deg(self.tangency_tol_radians),
                        self.approx_tol_3d,
                    )?
                {
                    *need(seam_side.get_mut(kk), "side index")? = true;
                    *need(same.get_mut(kk), "convexity index")? = false;
                    *need(tangent_side.get_mut(kk), "side index")? = false;
                }
            }
        }
        // A side edge whose faces meet tangentially at the vertex (a flat top running
        // smoothly onto a round) is no edge of the corner: the corner's side edge is
        // the one reached past it round the vertex (tangency-labs/smlib@d5ebcb3, WR-457).
        let mut corner_sides = sides;
        let mut corner_total = total;
        if !closed_side && total > 3 {
            let tol_deg = crate::math::rad_to_deg(self.tangency_tol_radians);
            for kk in 0..2 {
                let other = 1 - kk;
                if *need(tangent_side.get(kk), "side index")?
                    || *need(seam_side.get(kk), "side index")?
                    || *need(same.get(other), "convexity index")?
                    || check_tangential_edgeuse_at_vertex(
                        k,
                        target,
                        *need(sides.get(other), "side index")?,
                        vertex,
                        tol_deg,
                    )?
                {
                    continue;
                }
                let behind = (index + total - 1) % total;
                let ahead = (index + 1) % total;
                let (mut idx, other_idx) = if kk == 0 {
                    (behind, ahead)
                } else {
                    (ahead, behind)
                };
                let mut skipped = 0;
                let mut passed_continuation = false;
                let mut next = *need(sides.get(kk), "side index")?;
                while total - skipped > 3 {
                    if !check_tangential_edgeuse_at_vertex(k, target, next, vertex, tol_deg)? {
                        // The filleted edge's continuation across the vertex, of the
                        // opposite convexity, is passed once as well: the overhang's rim
                        // continuing a boss's base circle past a wall. The rail on the side
                        // face runs alongside it and never meets it; the round ends on
                        // the end face past it (tangency-labs/smlib@420e47d, WR-499).
                        let filleted_edge = edge_of(target, filleted)?;
                        let next_edge = edge_of(target, next)?;
                        if passed_continuation
                            || next_edge == filleted_edge
                            || !test_g1_continuity(
                                k,
                                target,
                                Some(vertex),
                                Some(filleted_edge),
                                Some(next_edge),
                                tol_deg,
                            )?
                            .0
                            || same_convexity_edges_round_vertex(k, target, filleted, next_edge)?
                        {
                            break;
                        }
                        passed_continuation = true;
                    }
                    idx = if kk == 0 {
                        (idx + total - 1) % total
                    } else {
                        (idx + 1) % total
                    };
                    if idx == index || idx == other_idx {
                        skipped = 0;
                        break;
                    }
                    next = *need(all.get(idx), "side edge use")?;
                    skipped += 1;
                }
                if skipped > 0 {
                    let next_edge = edge_of(target, next)?;
                    // An edge reached past the tangent side edge whose own faces meet
                    // tangentially at the vertex (a bar's flat side running onto its round
                    // end, below a wall the bar's top meets) has no convexity: it is never
                    // of the opposite one, so it is the corner's edge
                    // (tangency-labs/smlib@1ff7353, WR-593).
                    if check_tangential_edgeuse_at_vertex(k, target, next, vertex, tol_deg)?
                        || same_convexity_edges_round_vertex(k, target, filleted, next_edge)?
                    {
                        *need(corner_sides.get_mut(kk), "side index")? = next;
                        *need(same.get_mut(kk), "convexity index")? = true;
                        // the end face lies past the tangent edge
                        *need(tangent_side.get_mut(kk), "side index")? = false;
                        corner_total -= skipped;
                        break;
                    }
                }
            }
        }
        let [same0, same1] = same;
        // A variable round whose radius is 0 at the vertex closes onto it: its rails end on
        // their side edges at the vertex and its end rib has no length, so at a corner of mixed
        // convexity there is no hole between the rib and the side edges' extensions to cap
        // (the cap extends the end face by 7.5 times that radius: by nothing). It ends as at a
        // corner of one convexity.
        let closes_onto_vertex = match &*solver_object {
            SolverObject::VariableRadius(vr) => {
                nx1_end::variable_radius_at_vertex(target, filleted, vr, vertex)? <= 0.0
            }
            _ => false,
        };
        let mixed = (!same0 || !same1) && !closes_onto_vertex;
        let mut end_face = None;
        let mut extend_edge = None;
        let mut turned_back = [None, None];
        let mut turned_back_past = 0.0_f64;

        for rail in 0..2 {
            let side = *need(sides.get(rail), "side index")?;
            let fv = new_corner_vertex(k, pseudo, corner)?;
            self.vertices.push(fv);
            let (side_use, solver_rail) = if closed_side {
                (find_closed_side_edgeuse(target, solver, side, rail)?, rail)
            } else {
                let found = need(
                    find_side_edgeuse(target, filleted, side)?,
                    "no side edge use intersects rail",
                )?;
                (
                    found,
                    solver.find_index_of_rail_x_side_edgeuse(target, found)?,
                )
            };
            pseudo
                .fillet_vertex_mut(fv)?
                .set_point_class(PointClassType::Edgeuse, Some(EntityRef::Edgeuse(side_use)));
            pseudo.make_rail_edgeuse_on(
                geometry,
                solver_rail,
                Some(fv),
                crate::nurbs::b_spline_surface_n_lib::p2::OrientType::Unknown,
                None,
                CornerLookup {
                    this: Some((Some(corner), self)),
                    ..Default::default()
                },
                solver,
                target,
            )?;

            let face = eu1::face(target, side)?;
            if mixed && *need(same.get(rail), "convexity index")? {
                // At a tangent side edge the rail's end is the tangent end, where the rail
                // crosses the seam T: an event of the fillet's trace, found with the other
                // rail ends by the solver's rail/edge crossing (`RailEdgeuseIntersect`,
                // which follows T on as itself past the vertex), and the end rib starts
                // there (tangency-labs/smlib@856b54e).
                let tangent = *need(tangent_side.get(rail), "side index")?;
                let fvm = pseudo.fillet_vertex_mut(fv)?;
                fvm.set_fillet_vertex_type(if tangent {
                    FilletVertexType::RailXEdgeuse
                } else {
                    FilletVertexType::RailXExtendedEdgeuse
                });
                fvm.set_tangent_end(tangent);
                // (Past a tangent side edge, the corner's side edge.)
                let extend = *need(corner_sides.get(rail), "side index")?;
                let other = *need(corner_sides.get(1 - rail), "other side index")?;
                // At a tangent end, the face across the seam T from the rail's face, whose
                // surface the end rib lies on.
                end_face = if tangent {
                    let across = eu1::face(target, extend)?;
                    if is_fillet_side_face(target, filleted, across)? {
                        eu1::face(target, radial(target, extend)?)?
                    } else {
                        across
                    }
                } else {
                    face_by_two_edgeuses(target, Some(extend), Some(other), None)?
                };
                extend_edge = eu1::edge(target, extend)?;
                if !is_fillet_side_face(target, filleted, face)? {
                    *need(sides.get_mut(rail), "side index")? = radial(target, side)?;
                }
            } else {
                // Not upstream (solidcore-native): a rail rolled onto a face whose foot edge
                // turns back at the rolled-over edge's vertex ends where it crosses the end
                // face's surface, inside that face (`nx1_end::TurnedBack`)
                // A rail that did not roll ends there too where it crosses the end face's
                // surface on the side edge's continuation past its far end, inside its own face
                // (`nx1_end::rail_passes_side_edge_end`)
                let turned = match solver.rolled_faces.get(solver_rail).copied().flatten() {
                    Some(rolled) if mixed => nx1_end::rolled_rail_turns_back(
                        k,
                        target,
                        side,
                        vertex,
                        rolled,
                        solver.tangency_tolerance,
                    )?,
                    // a failure in the decision finds nothing: the corner is main's (main
                    // never asks this decision's queries)
                    None if mixed => match nx1_end::rail_passes_side_edge_end(
                        k,
                        target,
                        solver,
                        matches!(&*solver_object, SolverObject::ConstantRadius(_)),
                        solver_rail,
                        side,
                        vertex,
                    ) {
                        Ok(Some((tb, past))) => {
                            if past > turned_back_past {
                                turned_back_past = past;
                            }
                            Some(tb)
                        }
                        // only Unported and a cancellation pass on: any other failure,
                        // `FaceTrimsUnavailable` from the classification included, declines
                        Err(
                            e @ (SolidError::Unported { .. }
                            | SolidError::Cancelled { .. }
                            | SolidError::OutOfFuel { .. }),
                        ) => return Err(e),
                        Ok(None) | Err(_) => None,
                    },
                    _ => None,
                };
                pseudo
                    .fillet_vertex_mut(fv)?
                    .set_fillet_vertex_type(if turned.is_some() {
                        FilletVertexType::RailXExtendedEdgeuse
                    } else {
                        FilletVertexType::RailXEdgeuse
                    });
                *need(turned_back.get_mut(rail), "side index")? = turned;
                if is_fillet_side_face(target, filleted, face)? {
                    *need(sides.get_mut(rail), "side index")? = radial(target, side)?;
                }
            }
        }
        if !mixed && corner_total > 3 {
            *do_global_merge = true;
            return Ok(None);
        }
        self.finish_nx1_end(nx1_end::Nx1End {
            k,
            target,
            pseudo,
            corner,
            solver: solver_object,
            extended_surfaces,
            topo_edges,
            geometry,
            filleted,
            vertex,
            total: corner_total,
            mixed,
            same,
            seam_side,
            tangent_side,
            sides,
            end_face,
            extend_edge,
            turned_back,
            turned_back_past,
        })
    }
}

/// Methods of [`FilletCorner`] that need more than its own crate has.
pub trait FilletCornerInBlend4Part7: Sized {
    #[allow(clippy::too_many_lines)]
    fn make_nx2_corner_topology(&mut self, env: Nx2TopologyEnv<'_>) -> Result<()>;
}

impl FilletCornerInBlend4Part7 for FilletCorner {
    /// `SmFilletNx2Corner::MakeCornerTopology`: the fillet vertices where the rails of
    /// the corner's two fillets cross its side edges, the face vertex (rail/rail
    /// intersection of a bevel) or the two mates of a mixed-convexity 3x2 corner, their rail
    /// edge uses and the corner's cross edge(s). The corner is the blend corner's Turn: its
    /// G1 and blending branches went with the Join that replaced them (#2400).
    ///
    /// Allocations and corner-list insertions occur in native order and remain visible
    /// if a later operation fails. Vertex geometry is computed later.
    ///
    /// Not upstream: at four edges with the two filleted edge uses next to each other
    /// round the vertex, the corner is the Mitre turn that ends on the face between its
    /// side edges ([`FilletCorner::make_end_face_mitre_topology`]).
    ///
    /// # Errors
    /// [`BlendFailure::CornerShapeNotBuilt`] (`SM_ERR`) for more than four edge uses around
    /// the corner, filleted edge uses not among them in a 4x2 corner, or a
    /// first blended edge not between two faces; [`BlendFailure::CornerUnbuildable`] for
    /// two filleted edges next to each other among four that are not mitred onto their end
    /// face (a side edge of the other convexity, or rails that do not cross beside the
    /// vertex); [`SolidError::InvalidInput`] for a different corner kind or missing
    /// topology upstream dereferences; those of the convexity, continuity, solver and
    /// pseudo-topology operations.
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn make_nx2_corner_topology(&mut self, env: Nx2TopologyEnv<'_>) -> Result<()> {
        fn lookup(corner: FilletCornerId, this: &FilletCorner) -> CornerLookup<'_> {
            CornerLookup {
                this: Some((Some(corner), this)),
                ..Default::default()
            }
        }
        let Nx2TopologyEnv {
            k,
            target,
            pseudo,
            corner,
            solvers: [fil_solver1, fil_solver2],
        } = env;
        let invalid = |reason: &'static str| SolidError::invalid_input(OP_NX2, reason);
        if self.kind != FilletCornerKind::NByTwo {
            return Err(invalid("requires an NByTwo corner"));
        }
        // The fork's (WR-697, e647dac): SmBlendCorner::MakeCornerTopology builds a Swept
        // turn its own way (MakeSweptTopology); its other events are the two-blend
        // construction below
        if self
            .blend
            .is_some_and(crate::blend::blend_corner::BlendCorner::is_swept)
        {
            return self.make_swept_topology(Nx2TopologyEnv {
                k,
                target,
                pseudo,
                corner,
                solvers: [fil_solver1, fil_solver2],
            });
        }
        // The fork's (WR-697, 6fd0411): SmBlendCorner::MakeCornerTopology builds a Mixed
        // corner its own way (MakeMixedTopology)
        if self
            .blend
            .is_some_and(crate::blend::blend_corner::BlendCorner::is_mixed)
        {
            return self.make_mixed_topology(Nx2TopologyEnv {
                k,
                target,
                pseudo,
                corner,
                solvers: [fil_solver1, fil_solver2],
            });
        }
        let all = self
            .all_eus
            .clone()
            .ok_or_else(|| invalid("corner without outward edge uses"))?;
        let total = all.len();

        // no work - unhandled case - Currently we handle only 3x2 and 4x2 (and the pinch, whose
        // other edges the rails do not cross)
        if total > 4 && !self.pinch {
            return Err(shape_not_built(OP_NX2, CornerShape::MoreThanFourEdges));
        }

        // Nx2 corner, get the two filleted edgeuses from the base brep
        let (base_eu1, base_eu2) = match self.solver_eus.as_deref() {
            Some([first, second, ..]) => (*first, *second),
            _ => return Err(invalid("corner without two filleted edge uses")),
        };
        let vertex = self
            .vertex
            .ok_or_else(|| invalid("corner without vertex"))?;

        // for 4 EU case (a pinch's rails meet at the vertex, below)
        if total == 4 && !self.pinch {
            // check state: to be filleted edgeuses are on list of outward edgeuses
            let (Some(found1), Some(found2)) = (
                all.iter().position(|&eu| eu == base_eu1),
                all.iter().position(|&eu| eu == base_eu2),
            ) else {
                return Err(shape_not_built(OP_NX2, CornerShape::BlendedEdgeOffRing));
            };
            // Not upstream (which refuses them): two filleted edge uses next to each other
            // round the vertex share a face, and a face between the two side edges
            // separates their other faces: the Mitre turn that ends on that face
            if (found1 + found2) % 2 != 0 {
                return self.make_end_face_mitre_topology(Nx2TopologyEnv {
                    k,
                    target,
                    pseudo,
                    corner,
                    solvers: [fil_solver1, fil_solver2],
                });
            }
            // Check the non-filleted (side) edges for mixed convexity
            for &side in &all {
                if side == base_eu1 || side == base_eu2 {
                    continue;
                }
                if check_face_complimentary_corner_concavity(
                    k,
                    target,
                    vertex,
                    base_eu1,
                    base_eu2,
                    Some(side),
                )? {
                    return self.make_4x2_concave_corner_topology(concave_4x2::Concave4x2 {
                        k,
                        target,
                        pseudo,
                        corner,
                        solvers: [fil_solver1, fil_solver2],
                        geoms: [
                            fil_solver1.first_fillet_geom()?,
                            fil_solver2.first_fillet_geom()?,
                        ],
                        vertex,
                        base_eus: [base_eu1, base_eu2],
                        all_eus: &all,
                    });
                }
            }
            self.bevel = true;
        }

        // The corner is the blend corner's Turn (WR-697): SmBlendCorner::Classify made a pair
        // whose balls are one at the vertex a Join, so the Turn never blends here
        // (`m_bG1Case` stays FALSE; the fork's smlib#113 e4083c8, #2400). Its edges may meet
        // within the solvers' tangency tolerance (a few degrees apart, or G1 where a sharp
        // edge stands between the blends' faces): the blends still meet on their crossing. At four edges it is the two blends mitred, one
        // FILLET_X_FILLET edge; at three the edges' angle and the face corner's convexity
        // choose the mitre's kind.
        let (angle_deg, mixed_convexity) = if total == 3 && !self.pinch {
            let tangency_tol_deg = crate::math::rad_to_deg(self.tangency_tol_radians);
            let (_, angle_deg) = test_g1_continuity(
                k,
                target,
                Some(vertex),
                Some(edge_of(target, base_eu1)?),
                Some(edge_of(target, base_eu2)?),
                tangency_tol_deg,
            )?;
            let mixed_convexity = check_face_complimentary_corner_concavity(
                k, target, vertex, base_eu1, base_eu2, None,
            )?;
            (angle_deg, mixed_convexity)
        } else {
            (None, false)
        };
        let angle = || angle_deg.ok_or_else(|| invalid("edge angle at the corner is unset"));

        // Get Solvers and FilletGeoms for the two filleted edges at this vertex
        let geom1 = fil_solver1.first_fillet_geom()?;
        let geom2 = fil_solver2.first_fillet_geom()?;
        let unknown = crate::nurbs::b_spline_surface_n_lib::p2::OrientType::Unknown;

        // For the non-filleted edge(s), we expect the rails to hit it (them).
        // Create a (fillet) vertex there, along with two rail edgeuses.
        // (Not at a pinch: its rails meet at the vertex, below.)
        for &curr in &all {
            if self.pinch || curr == base_eu1 || curr == base_eu2 {
                continue;
            }
            // This edgeuse is in between two filletted edgeuses
            let side = find_side_edgeuse(target, base_eu1, curr)?;
            let fv = new_corner_vertex(k, pseudo, corner)?;
            {
                let vertex = pseudo.fillet_vertex_mut(fv)?;
                vertex.set_point_class(PointClassType::Edgeuse, side.map(EntityRef::Edgeuse));
                vertex.set_fillet_vertex_type(FilletVertexType::RailXEdgeuse);
            }
            self.vertices.push(fv);
            let side = side.ok_or_else(|| invalid("no side edge use intersects rail"))?;
            let rail = fil_solver1.find_index_of_rail_x_side_edgeuse(target, side)?;
            let other_rail =
                fil_solver2.find_index_of_rail_x_side_edgeuse(target, radial(target, side)?)?;
            pseudo.make_rail_edgeuse_on(
                geom1,
                rail,
                Some(fv),
                unknown,
                None,
                lookup(corner, self),
                fil_solver1,
                target,
            )?;
            pseudo.make_rail_edgeuse_on(
                geom2,
                other_rail,
                Some(fv),
                unknown,
                None,
                lookup(corner, self),
                fil_solver2,
                target,
            )?;
        }

        // Not upstream (#16654): two edges alone at the vertex, of one pair of faces meeting
        // there tangentially (the Turn of `FilletCorner::create`): both blends shrink to the
        // vertex, so on each face their rails meet at the vertex itself (not where the
        // rails, run on past it, cross); the mitre between those two points has no length
        // and the corner is degenerate (`check_and_fix_degeneracy`). Where edges the faces
        // run on into smoothly stand between the blends, each blend's rail on a side is on
        // its own face there (`join::join_sides`), and the two still meet at the vertex.
        if self.pinch || total == 2 {
            let vertex_id = vertex;
            let sides = if total == 2 {
                edge::faces(target, edge_of(target, base_eu1)?, None)?
                    .into_iter()
                    .map(|face| [Some(face); 2])
                    .collect::<Vec<_>>()
            } else {
                join::join_sides(target, &[base_eu1, base_eu2], &all)?
                    .0
                    .to_vec()
            };
            for [face1, face2] in sides {
                let rail = fil_solver1.find_index_of_rail_on_face(target, face1)?;
                let other_rail = fil_solver2.find_index_of_rail_on_face(target, face2)?;
                let fv = new_corner_vertex(k, pseudo, corner)?;
                {
                    let vertex = pseudo.fillet_vertex_mut(fv)?;
                    vertex.set_point_class(
                        PointClassType::Vertex,
                        Some(EntityRef::Vertex(vertex_id)),
                    );
                    vertex.set_fillet_vertex_type(FilletVertexType::OnVertex);
                }
                self.vertices.push(fv);
                pseudo.make_rail_edgeuse_on(
                    geom1,
                    rail,
                    Some(fv),
                    unknown,
                    None,
                    lookup(corner, self),
                    fil_solver1,
                    target,
                )?;
                pseudo.make_rail_edgeuse_on(
                    geom2,
                    other_rail,
                    Some(fv),
                    unknown,
                    None,
                    lookup(corner, self),
                    fil_solver2,
                    target,
                )?;
            }
            self.bevel = true;
        }

        // Create the topology for the fillet corner (a pinch's is made above).
        if total == 3 && !self.pinch {
            // Find the side EU -- the un-filleted one.
            let side = all
                .iter()
                .copied()
                .find(|&eu| eu != base_eu1 && eu != base_eu2);
            let common_face = face_by_two_edgeuses(target, Some(base_eu1), Some(base_eu2), side)?;
            let rail = fil_solver1.find_index_of_rail_on_face(target, common_face)?;
            let other_rail = fil_solver2.find_index_of_rail_on_face(target, common_face)?;
            if self.vertices.is_empty() {
                return Err(invalid("no side fillet vertex"));
            }
            let face_fv = new_corner_vertex(k, pseudo, corner)?;
            pseudo
                .fillet_vertex_mut(face_fv)?
                .set_point_class(PointClassType::Face, common_face.map(EntityRef::Face));
            self.vertices.push(face_fv);

            // A face corner of the other convexity is mitred as at a corner of uniform
            // convexity (WR-642, the fork's tangency-labs/smlib@4f06e72; upstream sweeps a
            // 3-sided face round the side edge there when the edges meet at more than 5
            // degrees). Its angle is read, as upstream's test of it read it (an unset one
            // is an input error).
            if mixed_convexity {
                angle()?;
            }
            // The new face vertex will be the intersection of the rails.
            pseudo
                .fillet_vertex_mut(face_fv)?
                .set_fillet_vertex_type(FilletVertexType::RailXRail);
            self.bevel = true;
            // the fork's (WR-634, tangency-labs/smlib@9ba2b12): the mitre at the
            // face's concave corner
            self.mitre = mixed_convexity;

            // Setup rails of fillet
            pseudo.make_rail_edgeuse_on(
                geom1,
                rail,
                Some(face_fv),
                unknown,
                None,
                lookup(corner, self),
                fil_solver1,
                target,
            )?;
            pseudo.make_rail_edgeuse_on(
                geom2,
                other_rail,
                Some(face_fv),
                unknown,
                None,
                lookup(corner, self),
                fil_solver2,
                target,
            )?;
        } else if total == 4 && !self.pinch {
            // Regular BEVEL corner
            self.bevel = true;
            self.blending = false;
        }

        // At this point, we have only one fillet (cross) edge at this corner.
        if self.vertices.len() != 2 {
            // The side loop makes one vertex per side face of the blended edges; the
            // three-edge branch adds the face vertex. With both blended uses on one closed
            // edge, the ring walk keeps one use of that edge, so at three edges a blended use
            // is off the ring and three vertices are made: name that shape, as the four-edge
            // check does. Otherwise the first blended edge is not between two faces.
            let off_ring = total == 3 && (!all.contains(&base_eu1) || !all.contains(&base_eu2));
            let shape = if off_ring {
                CornerShape::BlendedEdgeOffRing
            } else {
                CornerShape::EdgeNotBetweenTwoFaces
            };
            return Err(shape_not_built(OP_NX2, shape));
        }
        let cross = pseudo.make_fillet_edge(
            self.vertices.first().copied(),
            self.vertices.get(1).copied(),
            Some(corner),
        )?;
        let primary = need(
            eu1::primary_edgeuse(pseudo.brep(), cross)?,
            "cross edge without primary edge use",
        )?;
        let mate = need(
            eu1::mate(pseudo.brep(), primary)?,
            "cross edge without mate edge use",
        )?;
        pseudo.set_edgeuse_fillet_geom(primary, Some(geom1))?;
        pseudo.set_edgeuse_fillet_geom(mate, Some(geom2))?;
        let edge_type = if self.blending {
            FilletEdgeType::CrossSection
        } else {
            FilletEdgeType::FilletXFillet
        };
        pseudo
            .fillet_edge_mut(cross)?
            .set_fillet_edge_type(edge_type);
        self.edges.push(cross);

        // all done
        Ok(())
    }
}
