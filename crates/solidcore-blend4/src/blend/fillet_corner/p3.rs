// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Fillet corners, part 3: corner classification ([`FilletCorner::create`]), the corner
//! constructors, the corner patch builders (default, 3x2 mixed-convexity, Nx1 and Nx2)
//! and the Nx2 corner's topology adjustment. `AdjustTangentCorner` is the base class's
//! success at every corner: the Nx2 override (`AdjustTwoBlendTangentCorner`) went with
//! the fork's smlib#113 (34288e5), every blend corner event's is the base class's, and
//! every two-blend corner is a blend corner (#2400).
//!
//! Upstream: `source/SMLib/src/SmFilletCorner.cpp`, `source/SMLib/inc/SmFilletCorner.h`.
//!
//! | Rust                                               | Upstream                                              |
//! |----------------------------------------------------|-------------------------------------------------------|
//! | [`FilletCorner`], [`FilletCornerKind`], [`FilletCorner::new`] | `SmFilletCorner` members and constructor, the derived classes and their constructors (CO-PORTED from `blend.fillet_corner_p1` / `_p2`, see below) |
//! | [`FilletCorner::new`] with [`FilletCornerKind::ConcaveNByN`] | `SmFilletConcaveNxNCorner::SmFilletConcaveNxNCorner` |
//! | [`FilletCorner::new`] with [`FilletCornerKind::ConvexNByN`] | `SmFilletConvexNxNCorner::SmFilletConvexNxNCorner` |
//! | [`FilletCorner::new`] with [`FilletCornerKind::FourByThree`] | `SmFillet4x3Corner::SmFillet4x3Corner`        |
//! | [`FilletCorner::new`] with [`FilletCornerKind::Open`] | `SmFilletOpenCorner::SmFilletOpenCorner`           |
//! | [`FilletCorner::new`] with [`FilletCornerKind::Degenerate`] | `SmFilletDegenerateCorner::SmFilletDegenerateCorner` |
//! | [`FilletCorner::corner_type`], [`FilletCornerKind::name`] | `GetCornerType`, `GetName` (per derived class)   |
//! | [`FilletCorner::create`] | `SmFilletCorner::Create` (with the fork's knife-edge refusal of a two-edge corner, `e418750`, WR-665; not upstream, the refusal of a 3x2 mixed-convexity corner whose rails cross, WR-710) |
//! | [`FilletCorner::is_mitre`], [`FilletCorner::filleted_edgeuses`] | the fork's `SmFilletNx2Corner::IsMitre`, `GetFilletedEdgeuses` (`9ba2b12`, WR-634) |
//! | [`FilletCorner::create_with_solver_lookup`] | `Create` with borrowed executive solvers |
//! | [`FilletCorner::calc_corner_geom`]                 | `SmFilletCorner::CalcCornerGeom`                      |
//! | [`FilletCorner::create_corner_patch`]              | `CreateCornerPatch` (virtual: `SmFilletCorner`, `SmFillet3x2MixedConvexityCorner`, `SmFilletNx1Corner`, `SmFilletNx2Corner`) |
//! | [`FilletCorner::create_corner_patch_default_with`], [`CornerPatchEnv`], [`CornerSolverStore`] | `SmFilletCorner::CreateCornerPatch` on a caller's objects (the executive's members it reads) |
//! | [`FilletCorner::adjust_topology`]                  | `AdjustTopology` (virtual; `SmFilletNx2Corner::AdjustTopology` here) |
//! | [`FilletCorner::adjust_topology_nx2_with`], [`Nx2AdjustContext`] | `SmFilletNx2Corner::AdjustTopology` (against a live or legacy context) |
//! | [`FilletExecutiveData`]                            | the `SmFilletExecutive` members the corner code reads and writes (`m_vEdgeuseSolverMap`, `GetFilletSolverOfEdgeuse`; `m_vExtendedSurfacesMap` for unit `blend.fillet_corner_p1`; CO-PORTED from `blend.fillet_executive_p1`) |
//!
//! Deviations:
//! - **The fork's mitre gap patch** (WR-644, tangency-labs/smlib@2223108):
//!   `adjust_topology_nx2` builds the concave
//!   corner's topology for a mitre whose rails meet the side edge apart
//!   ([`FilletCorner::bevel_gap_patch`]), and the Nx2 corner patch then fills only the gap.
//! - **Object model.** The class hierarchy is one [`FilletCorner`] record with a
//!   [`FilletCornerKind`]; the virtual methods dispatch on the kind. The pseudo-B-rep
//!   members (`m_vVertices`, `m_vEdges`) are ids of the executive's [`FilletBrep`];
//!   `m_cpVertex`, `m_pSolverEUs` and `m_pAllEUs` are ids of the B-rep being filleted.
//!   The executive and the fillet solvers are passed explicitly: the executive's
//!   edge-use-to-solver map as [`FilletExecutiveData`] with a solver slice, or a
//!   lookup borrowing its actual solver bases. A corner's identity (`this`, stored by
//!   new fillet vertices and edges) is [`CornerEnv::corner`]. The context is [`Kernel`].
//! - **Constructors.** `SmFilletCorner(...)` (unit `blend.fillet_corner_p1`) and the
//!   constructors of the derived classes owned by `blend.fillet_corner_p2`
//!   (`SmFilletNx1Corner`, `SmFillet3x2MixedConvexityCorner`, `SmFilletNx2Corner`, `SmFilletNxNCorner`) only
//!   initialise members: they are CO-PORTED here as [`FilletCorner::new`] so
//!   [`FilletCorner::create`] can build every kind. `m_eStatus` (never initialised
//!   upstream) starts as [`FilStatus::Unprocessed`]; `SmFilletNx2Corner`'s `m_bG1Case`
//!   (set by its `MakeCornerTopology`) starts as `false`.
//! - **Callees.** `MakeFaceBrep`, `sm_TestG1Continuity`,
//!   `SmFilletNx1Corner::CheckNx1Degeneracy`, `CreateEndPatch` and `CalcCornerVertGeom`
//!   are [`crate::blend::fillet_corner::p1`]'s. `NoteFilletError`
//!   ([`FilletExecutiveData::error`]) is CO-PORTED from `blend.fillet_executive_p1`.
//!   The corner methods take the kernel through [`CornerEnv::k`]
//!   (mutable: `MakeFaceBrep`'s `SmBrep::MakeFaceWithCurves` needs it). `MakeAnalyticCornerSurface` and
//!   the `SmFilletConvexNxNCorner` overrides are
//!   [`crate::blend::fillet_corner::p2`]'s, `SmFilletEdge::MakeFilletEdge` is
//!   `FilletBrep::make_fillet_edge` and `ReCalcFilletGeom` is
//!   `FilletBrep::re_calc_fillet_geom` on the corner's solvers.
//! - **Face sides** (not upstream; WR-613, the fork's tangency-labs/smlib@7fd9fb0):
//!   `CreateCornerPatch` marks the ordered edges that have an original face and builds
//!   its patch with [`BSplineSurface::create_corner_blend_on_faces`], so the patch meets
//!   the body's faces along those edges (upstream's `CreateCornerBlend` has no marks).
//! - **Nx2 adjustments.** The replaced corner edge of the Nx2 topology adjustment is
//!   deleted from the pseudo B-rep (`FilletBrep::delete_fillet_edge`, upstream's
//!   `delete`).
//! - **Topology moves.** `SmVertex::Remove` / `PostInsert` of a vertex use (the
//!   `SmOwningTopology` list operations) are applied to the pseudo B-rep's records
//!   directly; `SmVertex::SetPoint`'s notification resets the vertex uses' cached gaps.
//! - **Undefined inputs.** Where upstream dereferences `NULL` (a missing edge use
//!   neighbour, solver, surface generator, curve or vertex use; `m_pAllEUs` unset) or
//!   reads past an array (`(*pSolverEUs)[0]` of an empty list, the three vertices of a
//!   three-sided patch), the port returns [`SolidError::InvalidInput`] or
//!   `SM_ERR_NULL_POINTER`; a classification object of the wrong kind where upstream
//!   casts blindly is [`SolidError::InvalidInput`]. `SmFilletNx2Corner::CreateCornerPatch`
//!   walks `m_vVertices` down from `GetSize() - 1` with an unsigned index: an empty list
//!   wraps around upstream and is [`SolidError::InvalidInput`] here.
//! - **Iteration.** The walk around the corner vertex in [`FilletCorner::create`]
//!   (next edge use = radial of the clockwise neighbour) is a permutation of the edge
//!   uses, so it returns to its start; it is bounded by the B-rep's edge use count (an
//!   error past it, which only corrupt topology reaches). There is no recursion.
//!
//! The Nx1 selector reads a failed binormal status as a degenerate corner (the fork,
//! tangency-labs/smlib 66b02de, keeps it).
//!
pub(crate) use ::solidcore_blend1::blend::fillet_corner::p3::*;
pub(crate) use ::solidcore_blend2::blend::fillet_corner::p3::*;
pub(crate) use ::solidcore_blend3::blend::fillet_corner::p3::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use crate::blend::blend_corner::{BlendCornerEvent, BlendEnd};
use crate::blend::fillet_corner::p1;
use crate::blend::fillet_corner::p2::find_concave_edgeuses;
use crate::blend::fillet_corner::topology::{
    check_tangential_edgeuse_at_parameter, corner_input, is_tangent_seam_at_vertex,
    no_original_face, set_up, shape_not_built,
};
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletCornerId, FilletCornerType, FilletEdgeType, FilletErrorType,
    FilletGeomId, FilletSolverId, FilletVertex, FilletVertexType,
};
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverOps, FilletSurfaceGeneratorType};
use crate::blend::fillet_solver::p5::edge_bounds_material_linked;
pub(crate) use crate::blend::ids::FilletCornerKind;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, CornerInput, CornerPatchMiss, CornerShape, FilletSetUp};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2};
use crate::topology::{
    edge, vertex as vertex_of, Brep, EdgeId, EdgeuseId, FaceId, VertexId, VertexuseId,
};

/// What `SmFilletNx2Corner::AdjustTopology` reaches besides the corner itself.
pub trait Nx2AdjustContext {
    /// The kernel, the target B-rep, the pseudo-B-rep and the corner's identity.
    fn parts(&mut self) -> (&Kernel, &mut Brep, &mut FilletBrep, Option<FilletCornerId>);
    /// `SmFilletNx2Corner::AdjustConcaveCornerTopology` on `corner`.
    ///
    /// # Errors
    /// Those of the concave adjustment.
    fn adjust_concave_corner_topology(&mut self, corner: &mut FilletCorner) -> Result<()>;
}

impl Nx2AdjustContext for CornerEnv<'_> {
    fn parts(&mut self) -> (&Kernel, &mut Brep, &mut FilletBrep, Option<FilletCornerId>) {
        (&*self.k, &mut *self.target, &mut *self.pseudo, self.corner)
    }
    fn adjust_concave_corner_topology(&mut self, corner: &mut FilletCorner) -> Result<()> {
        corner.adjust_concave_corner_topology(self)
    }
}

/// Methods of [`FilletCorner`] that need more than its own crate has.
pub trait FilletCornerInBlend4Part5: Sized {
    fn create(
        k: &Kernel,
        b: &mut Brep,
        vertex: VertexId,
        solver_eus: &[EdgeuseId],
        exec: &FilletExecutiveData,
        solvers: &[FilletSolver],
    ) -> Result<Option<Self>>;
    fn create_with_solver_lookup<'solver>(
        k: &Kernel,
        b: &mut Brep,
        vertex: VertexId,
        solver_eus: &[EdgeuseId],
        earlier_pass_faces: &[FaceId],
        constant_offsets: impl Fn(EdgeuseId) -> bool,
        solver_of: impl Fn(EdgeuseId) -> Result<&'solver FilletSolver>,
    ) -> Result<Option<Self>>;
    fn create_noting_roll_overs<'solver>(
        k: &Kernel,
        b: &mut Brep,
        vertex: VertexId,
        solver_eus: &[EdgeuseId],
        earlier_pass_faces: &[FaceId],
        constant_offsets: impl Fn(EdgeuseId) -> bool,
        solver_of: impl Fn(EdgeuseId) -> Result<&'solver FilletSolver>,
        roll_overs: Option<&mut Vec<crate::blend::blend_corner::rollover::RollOver>>,
    ) -> Result<Option<Self>>;
    fn calc_corner_geom(&mut self, env: &mut CornerEnv<'_>) -> Result<()>;
    fn create_corner_patch(&mut self, env: &mut CornerEnv<'_>) -> Result<()>;
    fn create_corner_patch_default(&mut self, env: &mut CornerEnv<'_>) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn create_corner_patch_default_with(
        &mut self,
        env: &mut CornerPatchEnv<'_, '_>,
    ) -> Result<()>;
    fn create_corner_patch_3x2(&mut self, env: &mut CornerEnv<'_>) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn create_corner_patch_3x2_with(&mut self, env: &mut CornerPatchEnv<'_, '_>) -> Result<()>;
    fn create_corner_patch_nx1(&mut self, env: &mut CornerEnv<'_>) -> Result<()>;
    fn create_corner_patch_nx1_with(
        &mut self,
        env: &mut CornerPatchEnv<'_, '_>,
        extended_surface: impl Fn(FaceId) -> Option<Surface>,
        note_end_face_error: &mut dyn FnMut(&FilletCorner),
    ) -> Result<()>;
    fn create_corner_patch_nx2(&mut self, env: &mut CornerEnv<'_>) -> Result<()>;
    fn create_corner_patch_nx2_with(
        &mut self,
        env: &mut CornerPatchEnv<'_, '_>,
        extended_surface: impl Fn(FaceId) -> Option<Surface>,
        note_end_face_error: &mut dyn FnMut(&FilletCorner),
    ) -> Result<()>;
    fn adjust_topology(&mut self, env: &mut CornerEnv<'_>) -> Result<()>;
    fn adjust_topology_nx2(&mut self, env: &mut CornerEnv<'_>) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn adjust_topology_nx2_with(&mut self, env: &mut impl Nx2AdjustContext) -> Result<()>;
}

impl FilletCornerInBlend4Part5 for FilletCorner {
    /// `SmFilletCorner::Create`: the corner for `vertex` whose kind follows from the
    /// number of edges around the vertex and how many of them are filleted
    /// (`solver_eus`, outward edge uses at the vertex). Its tolerances are the smallest
    /// approximation and tangency tolerances of the solvers of `solver_eus`; it is a
    /// chamfer corner when all of them generate linear cross sections. `None` for
    /// corner cases upstream does not implement.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an empty `solver_eus`, an edge use without a
    /// clockwise neighbour, radial partner or edge, a filleted edge use without a
    /// solver (or a solver id past `solvers`) or a solver without surface generator
    /// (upstream dereferences them), and a walk that does not close; those of the
    /// sector convexity test; [`SolidError::Unported`] (module docs). Not upstream
    /// (WR-710), [`SolidError::Unsupported`] with the reason [`MIXED_CORNER_RAILS_CROSS`] for a 3x2
    /// mixed-convexity corner whose two filleted edges leave the vertex along one
    /// tangent, so their rails cross before the corner. [`SolidError::Unsupported`] with
    /// the reason [`MIXED_CORNER_OF_FOUR_EDGES`] for a convex and a concave blend at a
    /// vertex of four edges that are not the blend corner's Mixed one (#10876). Those of
    /// the Mixed classification ([`crate::blend::blend_corner::mixed::classify_mixed`]),
    /// which says "not mixed" as a value (#19829).
    fn create(
        k: &Kernel,
        b: &mut Brep,
        vertex: VertexId,
        solver_eus: &[EdgeuseId],
        exec: &FilletExecutiveData,
        solvers: &[FilletSolver],
    ) -> Result<Option<Self>> {
        Self::create_with_solver_lookup(
            k,
            b,
            vertex,
            solver_eus,
            &exec.earlier_pass_faces,
            // the base solvers do not tell a variable-radius law: none is taken as constant
            |_| false,
            |edge_use| {
                exec.fillet_solver_of_edgeuse(edge_use)
                    .and_then(|id| usize::try_from(id.0).ok())
                    .and_then(|i| solvers.get(i))
                    .ok_or_else(|| invalid(OP_CREATE, "filleted edge use without fillet solver"))
            },
        )
    }

    /// `SmFilletCorner::Create` using the executive's live solver objects.
    ///
    /// `earlier_pass_faces` are the faces an earlier pass of the same blend made
    /// (`EndAtSmoothVertex`'s `cpExec`, the fork's 9822462); empty without one.
    /// `solver_of` resolves each filleted edge use to its actual borrowed solver
    /// base. Lookups occur in `solver_eus` order after the topology walk, where the
    /// native factory reads tolerances and the surface generator. No solver is copied.
    /// `constant_offsets` tells whether an edge use's solver keeps its offsets constant
    /// along the edge (`OffsetRadiiCanChange` false: rounds and the two-offset chamfers, by
    /// construction): only such blends may take the second-order Join bound
    /// (`blend_corner::join_gap`, #13911).
    ///
    /// # Errors
    ///
    /// Those of [`Self::create`] and `solver_of`; the first lookup failure stops
    /// construction before any later solver is requested.
    fn create_with_solver_lookup<'solver>(
        k: &Kernel,
        b: &mut Brep,
        vertex: VertexId,
        solver_eus: &[EdgeuseId],
        earlier_pass_faces: &[FaceId],
        constant_offsets: impl Fn(EdgeuseId) -> bool,
        solver_of: impl Fn(EdgeuseId) -> Result<&'solver FilletSolver>,
    ) -> Result<Option<Self>> {
        Self::create_noting_roll_overs(
            k,
            b,
            vertex,
            solver_eus,
            earlier_pass_faces,
            constant_offsets,
            solver_of,
            None,
        )
    }

    /// [`Self::create_with_solver_lookup`], noting in `roll_overs` (when given) the vertex it
    /// refuses as a convex and a concave round meeting at four edges
    /// ([`MIXED_CORNER_OF_FOUR_EDGES`]) where that vertex is the blend corner's Roll-over
    /// ([`crate::blend::blend_corner::rollover::classify_roll_over`]; not upstream, #10876).
    /// The refusal is the same either way: the Roll-over is built by the caller, in two
    /// passes.
    ///
    /// # Errors
    ///
    /// Those of [`Self::create_with_solver_lookup`] and the classification.
    fn create_noting_roll_overs<'solver>(
        k: &Kernel,
        b: &mut Brep,
        vertex: VertexId,
        solver_eus: &[EdgeuseId],
        earlier_pass_faces: &[FaceId],
        constant_offsets: impl Fn(EdgeuseId) -> bool,
        solver_of: impl Fn(EdgeuseId) -> Result<&'solver FilletSolver>,
        mut roll_overs: Option<&mut Vec<crate::blend::blend_corner::rollover::RollOver>>,
    ) -> Result<Option<Self>> {
        // get number of edgeuses connected to this vertex to be filleted
        let total_solver_eus = solver_eus.len();

        // locals
        let mut is_open_end_corner = false;
        let mut is_chamfer_corner = true;
        let mut is_constant_round_corner = true;

        // get first to-be-filleted edgeuse connected to vertex
        let start_eu = *solver_eus
            .first()
            .ok_or_else(|| invalid(OP_CREATE, "no edge use to fillet"))?;

        // Create array of all outward edgeuses connected to unique edges that surround the corner
        let mut all_eus = vec![start_eu];
        let mut eu = start_eu;
        let edge_of = |b: &Brep, eu: EdgeuseId| -> Result<EdgeId> {
            eu1::edge(b, eu)?.ok_or_else(|| invalid(OP_CREATE, "edge use without edge"))
        };
        let mut steps = 0usize;
        let max_steps = b.edgeuses().len();
        loop {
            steps += 1;
            if steps > max_steps.saturating_add(1) {
                return Err(invalid(OP_CREATE, "walk around the vertex does not close"));
            }
            // get edgeuse neighbors circuling this vertex and march to next radial neighbor
            let eu0 = eu; // edgeuse starting at vertex
            let eu1_ = eu1::cw_edgeuse(b, eu0)?
                .ok_or_else(|| invalid(OP_CREATE, "edge use without clockwise neighbour"))?; // edgeuse in same loop ending at vertex
            let eu2_ = eu1::radial(b, eu1_)?
                .ok_or_else(|| invalid(OP_CREATE, "edge use without radial partner"))?; // next edgeuse starting at vertex in same region
            eu = eu2_;

            // quit - when we get back to StartEU
            if eu == start_eu {
                break;
            }

            // skip strut edgeuses
            if eu1::edge(b, eu0)? == eu1::edge(b, eu1_)? {
                continue;
            }

            // skip edgeuses that duplicate an edge - happens on closed curves
            let e = eu1::edge(b, eu)?;
            let mut found = false;
            for &eu3 in &all_eus {
                if e == eu1::edge(b, eu3)? {
                    found = true;
                    break;
                }
            }
            if found {
                continue;
            }

            // lamina edges have OpenEndCorners
            if eu1::edge_is_lamina(b, edge_of(b, eu)?)? {
                is_open_end_corner = true;
            }

            // If we have mixed convexity, pEU may not match the edgeuse in
            // pSolverEUs, use the one in pSolverEUs instead
            let mut solver_eu = None;
            for &s in solver_eus {
                if eu != s && e == eu1::edge(b, s)? {
                    // SM_DBG_WARN: CONFUSED CLASSIFICATION OF CORNER VERTEX
                    solver_eu = Some(s);
                    break; // mixed convexity
                }
            }
            all_eus.push(solver_eu.unwrap_or(eu));
        } // end while(TRUE) adding outward edgeuses to pAllEUs list

        // get total number of outward edgeuses connected to unique edges that are connected to vertex
        let total_eus = all_eus.len();

        // 3D tolerance for corner patch creation
        let mut approx_tol_3d = SM_BIG_DOUBLE;
        // Angle tol for tangent field approximation
        let mut tangency_tol_radians = SM_BIG_DOUBLE;

        // for every to-be-filleted edgeuse connected to vertex:
        // Collect max tolerances and check for Chamfer corner.
        for &edge_use in solver_eus {
            let solver = solver_of(edge_use)?;
            let tol = solver.approx_tol_3d;
            let tan_tol = solver.tangency_tolerance;

            // save tightest tolerance value
            if tol < approx_tol_3d {
                approx_tol_3d = tol;
            }
            if tan_tol < tangency_tol_radians {
                tangency_tol_radians = tan_tol;
            }

            // when any to-be-filleted edgeuse is not linear - this it not a ChamferCorner
            if is_chamfer_corner {
                let fsg = solver
                    .fsg
                    .as_ref()
                    .ok_or_else(|| invalid(OP_CREATE, "fillet solver without surface generator"))?;
                if fsg.fillet_surface_generator_type() != FilletSurfaceGeneratorType::Linear {
                    is_chamfer_corner = false;
                }
            }
            is_constant_round_corner &= constant_offsets(edge_use)
                && solver.fsg.as_ref().is_some_and(|generator| {
                    generator.fillet_surface_generator_type()
                        == FilletSurfaceGeneratorType::Circular
                });
        }
        let can_join_at_cliff = is_chamfer_corner || is_constant_round_corner;

        let tan_tol_deg = rad_to_deg(tangency_tol_radians);
        let make = |kind| {
            Self::new(
                kind,
                Some(vertex),
                Some(solver_eus.to_vec()),
                Some(all_eus.clone()),
                approx_tol_3d,
                tangency_tol_radians,
            )
        };

        // the fork's SmBlendCorner(..., eEvent, SM_BT_MITRE), its End's kind set (SetEnd)
        let blend_corner = |kind, event, end| {
            let mut c = make(kind);
            c.blend = Some(crate::blend::blend_corner::BlendCorner {
                event,
                turn: crate::blend::blend_corner::BlendTurn::Mitre,
                end,
            });
            c
        };

        // switch on number of to-be-filleted edgeuses connected to vertex
        let corner = match total_solver_eus {
            0 => None,
            1 => {
                let eu0 = start_eu;
                let e = edge_of(b, eu0)?;
                if edge::is_closed(b, e)? {
                    // The fork's (WR-697, smlib#79 step 4d, 543d25a): a closed edge meeting
                    // itself G1 is the blend corner's Join (its shared section)
                    let cliff_join = if can_join_at_cliff {
                        super::topology::join::tangent_cliff_join(
                            k,
                            b,
                            vertex,
                            solver_eus,
                            &all_eus,
                            tan_tol_deg,
                        )?
                    } else {
                        None
                    };
                    match (cliff_join, total_eus) {
                        (Some(event), _) => Some(blend_corner(
                            FilletCornerKind::NByTwo,
                            event,
                            BlendEnd::OnEndFace,
                        )),
                        (None, 1..=3) => {
                            if test_g1_continuity(k, b, vertex, e, e, tan_tol_deg)? {
                                Some(blend_corner(
                                    FilletCornerKind::NByTwo,
                                    BlendCornerEvent::Join,
                                    BlendEnd::OnEndFace,
                                ))
                            } else if total_eus == 1 {
                                None // MSG: Corner Case Not Implemented
                            } else {
                                // Not the fork's (#2349): at an angle it is the blend
                                // corner's Turn, Mitred: the blend meets itself on its
                                // mitre (in place of SmFilletNx1ClosedCorner)
                                Some(blend_corner(
                                    FilletCornerKind::NByTwo,
                                    BlendCornerEvent::Turn,
                                    BlendEnd::OnEndFace,
                                ))
                            }
                        }
                        _ => None, // MSG: Corner Case Not Implemented
                    }
                } else {
                    // The fork's (WR-697, 53c47b8): one blend ending at the vertex is the
                    // blend corner's End, its kind chosen here; the three kinds are the
                    // degenerate, open and Nx1 corners' constructions, moved unchanged
                    if check_nx1_degeneracy(k, b, vertex, eu0)? {
                        Some(blend_corner(
                            FilletCornerKind::Degenerate,
                            BlendCornerEvent::End,
                            BlendEnd::RunsOut,
                        ))
                    } else if is_open_end_corner {
                        Some(blend_corner(
                            FilletCornerKind::Open,
                            BlendCornerEvent::End,
                            BlendEnd::Open,
                        ))
                    } else if crate::blend::blend_corner::end::end_at_smooth_vertex(
                        k,
                        b,
                        vertex,
                        eu0,
                        &all_eus,
                        tan_tol_deg,
                        earlier_pass_faces,
                    )? {
                        // The fork's (41a39ec): a blended edge running on tangentially into
                        // an edge of its convexity not blended ends at the smooth vertex,
                        // cut square to its edge there (MakeEndAtSmoothVertex: its own
                        // construction, a blend corner of type SM_FCR_BLEND)
                        Some(blend_corner(
                            FilletCornerKind::NByTwo,
                            BlendCornerEvent::End,
                            BlendEnd::AtSmooth,
                        ))
                    } else {
                        // Not the fork's (#29842): a blended edge continuing tangentially into
                        // an edge of the opposite convexity where its other side meets a knife
                        // edge folded away from the blend (e.g. a tab overhanging a rounded
                        // edge) has no transverse end face; cap it on the plane through the
                        // vertex (`MakeEndAtSmoothVertex`). If the curvature probe is
                        // `Unmeasurable`, keep the existing `NByOne` path rather than turning
                        // an existing corner into a failure.
                        match crate::blend::blend_corner::end::end_at_knife_overhang(
                            k,
                            b,
                            vertex,
                            eu0,
                            &all_eus,
                            tan_tol_deg,
                            earlier_pass_faces,
                        )? {
                            crate::blend::blend_corner::end::KnifeOverhang::Capped => {
                                Some(blend_corner(
                                    FilletCornerKind::NByTwo,
                                    BlendCornerEvent::End,
                                    BlendEnd::Capped,
                                ))
                            }
                            crate::blend::blend_corner::end::KnifeOverhang::NotApplicable
                            | crate::blend::blend_corner::end::KnifeOverhang::Unmeasurable => {
                                Some(blend_corner(
                                    FilletCornerKind::NByOne,
                                    BlendCornerEvent::End,
                                    BlendEnd::OnEndFace,
                                ))
                            }
                        }
                    }
                }
            }
            2 => {
                let eu0 = start_eu;
                let eu1_ = *solver_eus
                    .get(1)
                    .ok_or_else(|| invalid(OP_CREATE, "second filleted edge use"))?;
                // The fork's (WR-665, tangency-labs/smlib@e418750): no two-edge corner is
                // built where an edge not blended there is a knife edge (its faces folded
                // back on each other, as where a hole's wall touches the bottom face along
                // a line): the corners take its faces to meet at an angle.
                let mut knife = false;
                let e0 = edge_of(b, eu0)?;
                let e1 = edge_of(b, eu1_)?;
                for &other in &all_eus {
                    if knife {
                        break;
                    }
                    let e = edge_of(b, other)?;
                    if e != e0
                        && e != e1
                        && crate::blend::fillet_solver::p5::is_knife_edge(
                            k,
                            b,
                            e,
                            tangency_tol_radians,
                        )?
                    {
                        knife = true;
                    }
                }
                if knife {
                    None // MSG: Corner Case Not Implemented
                } else {
                    match total_eus {
                        // two edges: we can handle this only if they continue each other
                        2 => {
                            let e0 = edge_of(b, eu0)?;
                            let e1 = edge_of(b, eu1_)?;
                            if test_g1_continuity(k, b, vertex, e0, e1, tan_tol_deg)? {
                                // The fork's (WR-697, 68e039c): two edges continuing each
                                // other alone at the vertex are the blend corner's Join
                                // (its shared section)
                                Some(blend_corner(
                                    FilletCornerKind::NByTwo,
                                    BlendCornerEvent::Join,
                                    BlendEnd::OnEndFace,
                                ))
                            } else if p1::check_nx1_degeneracy_status_tol(
                                k,
                                b,
                                vertex,
                                eu0,
                                tan_tol_deg.min(crate::geom::tol::ANG_TOL_DEG),
                            )?? {
                                // Not upstream (#16654): two edges of one pair of faces meet
                                // at an angle only where those faces touch tangentially (two
                                // tubes of one radius), and both blends shrink to the vertex
                                // there: the blend corner's Turn, its mitre the vertex
                                let mut c = blend_corner(
                                    FilletCornerKind::NByTwo,
                                    BlendCornerEvent::Turn,
                                    BlendEnd::OnEndFace,
                                );
                                c.pinch = true;
                                Some(c)
                            } else {
                                None // MSG: Corner Case Not Implemented
                            }
                        }
                        3 | 4 => {
                            let opposite = total_eus == 3
                                && eu2::is_convex_radial_sector(k, b, eu0, 4, false, 0.0)?
                                    != eu2::is_convex_radial_sector(k, b, eu1_, 4, false, 0.0)?;
                            // The fork's (WR-697, 6fd0411; smlib#82): a convex and a
                            // concave blend continuing each other across a tangent
                            // seam are the blend corner's Mixed
                            // (SmBlendCorner::ClassifyMixed). "Not mixed" is its
                            // `false`; its errors are failures and pass on (#19829).
                            // Four edges (not the fork's, #2953): the seam's line run
                            // on past the vertex as an edge; any other vertex of four
                            // goes on below.
                            // A blended sheet edge bounds no material, so this corner is
                            // neither the Mixed one nor the 3x2 one below: no corner
                            // (MSG: Corner Case Not Implemented), as before #19829, when
                            // the classification's convexity test failed on it.
                            // A loop use without a shell or region is refused, as the
                            // convexity test refused it.
                            if opposite {
                                let bounds = [
                                    edge_bounds_material_linked(b, edge_of(b, eu0)?)?,
                                    edge_bounds_material_linked(b, edge_of(b, eu1_)?)?,
                                ];
                                if !bounds[0] || !bounds[1] {
                                    return Ok(None);
                                }
                            }
                            let mixed = if opposite || total_eus == 4 {
                                let lookup = |eu: EdgeuseId| solver_of(eu).ok();
                                crate::blend::blend_corner::mixed::classify_mixed(
                                    k,
                                    b,
                                    vertex,
                                    solver_eus,
                                    &all_eus,
                                    &lookup,
                                    tan_tol_deg,
                                )?
                            } else {
                                false
                            };
                            // Not upstream (#10876): of four edges, a convex and a concave
                            // blend that are not the Mixed corner have no corner. The
                            // Turn below is for blends of one convexity: on their common
                            // face a convex blend lies in the material and a concave one
                            // outside it, so the two meet only on that face, at any size,
                            // and there is no crossing to mitre them on.
                            if !mixed
                                && total_eus == 4
                                && eu2::is_convex_radial_sector(k, b, eu0, 4, false, 0.0)?
                                    != eu2::is_convex_radial_sector(k, b, eu1_, 4, false, 0.0)?
                            {
                                // a classification that fails is no Roll-over: the
                                // refusal stands (a ledge, cusp or notch, #23148, is
                                // noted and built in two passes)
                                if let Some(noted) = roll_overs.as_mut() {
                                    match crate::blend::blend_corner::rollover::classify_roll_over(
                                        k,
                                        b,
                                        vertex,
                                        solver_eus,
                                        &all_eus,
                                        tan_tol_deg,
                                    ) {
                                        Ok(Some(found)) => noted.push(found),
                                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                                        Ok(None) | Err(_) => {}
                                    }
                                }
                                return Err(SolidError::Unsupported {
                                    operation: OP_CREATE,
                                    reason: MIXED_CORNER_OF_FOUR_EDGES,
                                });
                            }
                            if mixed {
                                let mut c = make(FilletCornerKind::NByTwo);
                                c.blend = Some(crate::blend::blend_corner::BlendCorner {
                                    event: BlendCornerEvent::Mixed,
                                    turn: crate::blend::blend_corner::BlendTurn::Mitre,
                                    end: BlendEnd::OnEndFace,
                                });
                                return Ok(Some(c));
                            }
                            if opposite {
                                // Not upstream (WR-710, #2256):
                                // where the two edges leave the vertex along one tangent,
                                // their common face closes to a cusp there and the rails
                                // cross before the corner; the corner patch built across
                                // them leaves the faces, so the corner is refused.
                                if mixed_corner_rails_cross(
                                    k,
                                    b,
                                    vertex,
                                    edge_of(b, eu0)?,
                                    edge_of(b, eu1_)?,
                                    tan_tol_deg,
                                )? {
                                    return Err(SolidError::Unsupported {
                                        operation: OP_CREATE,
                                        reason: MIXED_CORNER_RAILS_CROSS,
                                    });
                                }
                                // Not upstream (SolidCraft #23136, #35737): two chamfers'
                                // corner gets its closing face (`create_planar_surface` of
                                // the start vertices of its fillet edges) where the faces at
                                // the vertex other than the chamfered edges' common face are
                                // planes. Measured with a cylinder as the common face
                                // (#35737's hollowed quarter cylinder): the body checks and
                                // the volume gained is the integral's within 1e-9
                                let mut c = make(FilletCornerKind::ThreeByTwoMixed);
                                c.chamfer = is_chamfer_corner
                                    && faces_off_the_common_one_are_planes(
                                        b,
                                        vertex,
                                        edge_of(b, eu0)?,
                                        edge_of(b, eu1_)?,
                                    )?;
                                Some(c)
                            } else if pinched_across_smooth_edges(
                                k,
                                b,
                                vertex,
                                [eu0, eu1_],
                                &all_eus,
                                tan_tol_deg,
                            )? {
                                // Not upstream (#31367): the pinch (#16654, #31207) where the
                                // only other edges are ones the faces run on into smoothly
                                // (a revolved boss's own seam): the blends shrink to the
                                // vertex, so no join or mitre is built there
                                let mut c = blend_corner(
                                    FilletCornerKind::NByTwo,
                                    BlendCornerEvent::Turn,
                                    BlendEnd::OnEndFace,
                                );
                                c.pinch = true;
                                Some(c)
                            } else {
                                // The fork's (WR-697, smlib#79 step 4b, 74e9beb): two blends of
                                // one convexity among three or four edges are the blend
                                // corner's (SmBlendCorner::Classify: a Turn or a Join), built
                                // by the two-blend construction moved from SmFilletNx2Corner
                                // the blends join only where their sections at the joint
                                // vertex stand strictly within the B-rep's intersection
                                // tolerance, which the check holds every vertex to (#16627;
                                // `blend_corner::join_within_xsect_tolerance_deg`), a first-order
                                // gap only where the shared section lies behind the second
                                // blend's end; over it the gap is of second order (#13911;
                                // `blend_corner::join_gap`)
                                let mut size = 0.0_f64;
                                let mut blends = Vec::with_capacity(2);
                                for &eu in solver_eus {
                                    let solver = solver_of(eu)?;
                                    size = size.max(round_size(solver)?);
                                    let mut faces = [(None, 0.0); 2];
                                    for (rail, slot) in faces.iter_mut().enumerate() {
                                        let face = match solver.edgeuse(rail)? {
                                            Some(rail_eu) => eu1::face(b, rail_eu)?,
                                            None => None,
                                        };
                                        // only offsets fixed along the edge are a
                                        // constant reach: rounds, and two-distance and
                                        // distance-angle chamfers (constant-radius
                                        // solvers whose two offsets are fixed once at
                                        // preparation, `session::two_offsets`), by
                                        // construction. A variable-radius law, or a
                                        // constant-distance section (its offsets solved
                                        // per section), gets no offset, so the over-side
                                        // bound refuses it
                                        let offset = if constant_offsets(eu) {
                                            solver.surface(rail)?.map_or(f64::NAN, |s| {
                                                s.surface.offset_distance().abs()
                                            })
                                        } else {
                                            f64::NAN
                                        };
                                        *slot = (face, offset);
                                    }
                                    blends.push(crate::blend::blend_corner::join_gap::JoinBlend {
                                        eu,
                                        faces,
                                    });
                                }
                                let xsect_tol =
                                    crate::topology::vertex::corner::xsect_tol_3d_of_brep(k, b);
                                let behind_deg =
                                    crate::blend::blend_corner::join_within_xsect_tolerance_deg(
                                        size,
                                        xsect_tol,
                                        tan_tol_deg,
                                    );
                                let join_deg = match blends.as_slice() {
                                    [first, second] => {
                                        crate::blend::blend_corner::join_gap::join_tolerance_deg(
                                            k,
                                            b,
                                            vertex,
                                            [first, second],
                                            &all_eus,
                                            xsect_tol,
                                            tan_tol_deg,
                                            behind_deg,
                                        )?
                                    }
                                    _ => behind_deg,
                                };
                                let mut blend = crate::blend::blend_corner::classify(
                                    k,
                                    b,
                                    Some(vertex),
                                    solver_eus,
                                    &all_eus,
                                    tan_tol_deg,
                                    join_deg,
                                )?;
                                // Not the fork's: two blends rolled over (the whole edge,
                                // `session/tangent_rollover.rs`) onto the faces the other runs
                                // on, so that once rolled both run on the same two faces and
                                // continue each other at the vertex, are one round there: their
                                // spines are the one curve where those faces' offsets meet, and
                                // a section through the vertex is each one's ball. The edge
                                // between their faces as given (a sliver beside the face
                                // beyond, a quarter of a degree off it) no longer stands
                                // between them: a Join, its section's end on the face both
                                // roll on (`join::rolled_sides`).
                                if !blend.is_join()
                                    && rolled_onto_one_pair(
                                        k,
                                        b,
                                        vertex,
                                        solver_eus,
                                        &solver_of,
                                        tan_tol_deg,
                                    )?
                                {
                                    blend.event = BlendCornerEvent::Join;
                                }
                                if can_join_at_cliff && !blend.is_join() {
                                    if let Some(event) = super::topology::join::tangent_cliff_join(
                                        k, b, vertex, solver_eus, &all_eus, join_deg,
                                    )? {
                                        blend.event = event;
                                    }
                                }
                                let mut c = make(FilletCornerKind::NByTwo);
                                c.blend = Some(blend);
                                c.join_tol_deg = join_deg;
                                Some(c)
                            }
                        }
                        // Not upstream (#31207): the pinch above (#16654) where each side's face is
                        // split by edges it runs on into smoothly (a torus's seam, one
                        // cylinder cut in pieces), so more than four edges meet: no other
                        // corner is built at such a vertex.
                        _ if pinched_across_smooth_edges(
                            k,
                            b,
                            vertex,
                            [eu0, eu1_],
                            &all_eus,
                            tan_tol_deg,
                        )? =>
                        {
                            let mut c = blend_corner(
                                FilletCornerKind::NByTwo,
                                BlendCornerEvent::Turn,
                                BlendEnd::OnEndFace,
                            );
                            c.pinch = true;
                            Some(c)
                        }
                        // Not upstream (tangency-labs/solidcore#3466): a concave blend whose
                        // face narrows to the point where its rim touches the edge
                        // tangentially, its walls and cliffs split there by smooth edges (a
                        // mirrored or revolved boss on its plate): the section runs on through
                        // the vertex and the cliff, continued, trims the blend
                        _ if can_join_at_cliff => super::topology::join::tangent_cliff_join(
                            k,
                            b,
                            vertex,
                            solver_eus,
                            &all_eus,
                            tan_tol_deg,
                        )?
                        .map(|event| {
                            blend_corner(FilletCornerKind::NByTwo, event, BlendEnd::OnEndFace)
                        }),
                        _ => None, // MSG: Corner Case Not Implemented
                    }
                }
            }
            _ => {
                if total_solver_eus == 3 && total_eus == 4 {
                    Some(make(FilletCornerKind::FourByThree))
                } else if total_eus != total_solver_eus {
                    // Basically, we are handling NxN cases here
                    None // MSG: Corner Case Not Implemented
                } else {
                    let mut concave_eus: Vec<EdgeuseId> = Vec::new();
                    if !is_chamfer_corner {
                        concave_eus = find_concave_edgeuses(k, b, vertex, &all_eus)?;
                    }
                    if concave_eus.is_empty() {
                        let mut c = make(FilletCornerKind::ConvexNByN);
                        c.chamfer = is_chamfer_corner; // SetChamfer
                        Some(c)
                    } else {
                        Some(make(FilletCornerKind::ConcaveNByN))
                    }
                }
            }
        };
        Ok(corner)
    }

    /// `SmFilletCorner::CalcCornerGeom`: builds the corner patch (`CreateCornerPatch`)
    /// unless the corner is a bevel between several fillets or has fewer than three
    /// fillet edges.
    ///
    /// # Errors
    ///
    /// Those of [`FilletCorner::create_corner_patch`].
    fn calc_corner_geom(&mut self, env: &mut CornerEnv<'_>) -> Result<()> {
        self.calc_corner_geom_with(env, |corner, env| corner.create_corner_patch(env))
    }

    /// `CreateCornerPatch` (virtual): the 3x2 mixed-convexity, Nx1 (and open) and Nx2
    /// overrides, the default patch for every other kind.
    ///
    /// # Errors
    ///
    /// Those of the selected implementation.
    fn create_corner_patch(&mut self, env: &mut CornerEnv<'_>) -> Result<()> {
        env.k
            .check_cancelled("blend::fillet_corner::p3::create_corner_patch")?;
        // the fork's SmBlendCorner::CreateCornerPatch: a Join has no patch of its own, and
        // every End's is CreateEndPatchOfEnd, the Nx1 corner's moved (WR-697, 543d25a,
        // 53c47b8)
        if self
            .blend
            .is_some_and(crate::blend::blend_corner::BlendCorner::is_join)
        {
            return Ok(());
        }
        // the fork's (41a39ec): an End at a smooth vertex's patch is its cap; so is a capped
        // End's whose rail never reaches its side edge
        if self
            .blend
            .is_some_and(crate::blend::blend_corner::BlendCorner::has_end_cap)
        {
            let built = env.with_patch_env(|env| {
                crate::blend::blend_corner::end::create_end_cap_patch(self, env)
            })?;
            if !built {
                // the fork notes the cap's failure (SM_FILERR_VERTEX_PROBLEM), as the
                // session's path does
                env.exec.error.note_corner_error(
                    FilletErrorType::VertexProblem,
                    self.corner_type(),
                    FilStatus::Failure,
                    Some(self.kind.name()),
                    self.filleted_vertex()
                        .map(ExecutiveErrorObject::TargetVertex),
                    [None, None],
                    [None, None],
                    Some(crate::blend::blend_corner::end::SMOOTH_END_CAP_FAILED),
                );
                // (the cap's face error is not passed back by `create_end_cap_patch`)
                return Err(patch_miss(
                    "SmBlendCorner::CreateEndPatchOfEnd",
                    CornerPatchMiss::FaceNotMade,
                ));
            }
            return Ok(());
        }
        if self
            .blend
            .is_some_and(crate::blend::blend_corner::BlendCorner::is_end)
        {
            return self.create_corner_patch_nx1(env);
        }
        match self.kind {
            FilletCornerKind::ThreeByTwoMixed => self.create_corner_patch_3x2(env),
            FilletCornerKind::NByOne | FilletCornerKind::Open => self.create_corner_patch_nx1(env),
            FilletCornerKind::NByTwo => self.create_corner_patch_nx2(env),
            _ => self.create_corner_patch_default(env),
        }
    }

    /// `SmFilletCorner::CreateCornerPatch`: an analytic corner surface when one fits,
    /// else a three- or four-sided Coons patch over the corner's fillet edges (a
    /// three-sided one gets a degenerate point curve at the vertex selected for it),
    /// then the corner face (`MakeFaceBrep`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` after noting a vertex-problem fillet error when `MakeFaceBrep` fails;
    /// those of [`FilletCorner::make_analytic_corner_surface`]; `SM_ERR_NULL_POINTER`
    /// for a fillet edge without fillet geometry where one is needed;
    /// [`SolidError::InvalidInput`] where upstream dereferences null or indexes past the
    /// corner's arrays; those of the point curves and `CreateCornerBlend`.
    fn create_corner_patch_default(&mut self, env: &mut CornerEnv<'_>) -> Result<()> {
        env.with_patch_env(|env| self.create_corner_patch_default_with(env))
    }

    /// [`FilletCorner::create_corner_patch_default`] against any [`CornerPatchEnv`].
    ///
    /// # Errors
    /// As [`FilletCorner::create_corner_patch_default`].
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn create_corner_patch_default_with(
        &mut self,
        env: &mut CornerPatchEnv<'_, '_>,
    ) -> Result<()> {
        // if an AnalyticSurface can approx FilletCorner->Curves to tol,
        //   Make and store that AnalyticSurface in m_vSurfaces, and return TRUE
        // else return FALSE.
        let success = self.make_analytic_corner_surface_with(env)?;

        if !success {
            // When unable to create analytic corner - create COONS patch
            let mut init_index = 0usize;
            let mut total_edges = self.edges.len();
            let mut fv_of_degenerate_curve: Option<VertexId> = None; // used to indicate degenerate Curve of 3 sided patches

            // for corners with 3 edges - select a degenerate vertex (lInitIndex)
            if total_edges == 3 {
                // Select degenerate corner - Pay special attention to Nx2 corners
                let corner_type = self.corner_type();
                if corner_type == FilletCornerType::NByTwo
                    || corner_type == FilletCornerType::ThreeByTwoMixed
                    || corner_type == FilletCornerType::NByOne
                {
                    // for every corner vertex
                    for &fv in &self.vertices {
                        match env.pseudo.fillet_vertex(fv)?.fillet_vertex_type() {
                            FilletVertexType::RailXEdgeuse => {
                                if fv_of_degenerate_curve.is_none() {
                                    fv_of_degenerate_curve = Some(fv);
                                }
                            }
                            FilletVertexType::FilletXFillet => fv_of_degenerate_curve = Some(fv),
                            // the fork's IsEndOnEndFace() (53c47b8): the Nx1 corner's
                            // kind either way
                            FilletVertexType::OnVertex if self.kind == FilletCornerKind::NByOne => {
                                fv_of_degenerate_curve = Some(fv);
                            }
                            _ => {}
                        }
                    }
                }

                // when we have yet to select the degenerate corner
                let fv_degenerate = if let Some(fv) = fv_of_degenerate_curve {
                    fv
                } else {
                    // get distance between every filletCorner->FilletVertex pair
                    let vert = |i: usize| -> Result<VertexId> {
                        self.vertices
                            .get(i)
                            .copied()
                            .ok_or_else(|| invalid(OP_PATCH, "fewer than three corner vertices"))
                    };
                    let mut pnt_pnt_dist = [0.0f64; 4];
                    for (ii, d) in pnt_pnt_dist.iter_mut().enumerate().take(3) {
                        let next_vert = (ii + 1) % 3;
                        let pnt = env.pseudo.vertex_point(vert(ii)?)?;
                        *d = pnt.distance(env.pseudo.vertex_point(vert(next_vert)?)?);
                    }
                    pnt_pnt_dist[3] = pnt_pnt_dist[0];

                    // select degenerate vertex = vertex connected to edges most equal in length
                    let mut vert_of_deg_curve = 0usize;
                    let mut min_diff = (pnt_pnt_dist[2] - pnt_pnt_dist[0]).abs();
                    for (ii, w) in pnt_pnt_dist.windows(2).enumerate().take(2) {
                        let ii = ii + 1;
                        let &[prev, cur] = w else { continue };
                        let diff = (prev - cur).abs();
                        if diff < min_diff {
                            min_diff = diff;
                            vert_of_deg_curve = ii;
                        }
                    }

                    // set the Degenerate vertex pointer
                    vert(vert_of_deg_curve)?
                };
                fv_of_degenerate_curve = Some(fv_degenerate);

                // get index of degenerate vertex
                for ii in 0..3 {
                    let e = *self
                        .edges
                        .get(ii)
                        .ok_or_else(|| invalid(OP_PATCH, "corner edge index"))?;
                    if edge::vertex(env.pseudo.brep(), e)? == Some(fv_degenerate) {
                        init_index = ii; // Left curve index
                        break;
                    }
                }
            }
            // else for corners with 4 edges branch - set lInitIndex == EdgeOfType SM_FE_RAIL_RAIL_INTERPOLATION
            else if total_edges == 4 {
                for (ii, &fe) in self.edges.iter().enumerate() {
                    if env.pseudo.fillet_edge(fe)?.fillet_edge_type()
                        == FilletEdgeType::RailRailInterpolation
                    {
                        init_index = (ii + 1) % total_edges; // Left curve index
                        break;
                    }
                }
            }

            // Next - build ordered patch boundary arrays.
            let mut ordered_uv: Vec<Option<BSplineCurve>> = Vec::new();
            let mut ordered_3d: Vec<Option<Curve>> = Vec::new();
            // the fillet edge of each side (none for the degenerate side), to name a side
            // without curve
            let mut ordered_edges: Vec<Option<EdgeId>> = Vec::new();
            let mut orients: Vec<OrientType> = Vec::new();
            let mut ordered_surfs: Vec<Option<Surface>> = Vec::new();

            // Not upstream (WR-613; tangency-labs/smlib@7fd9fb0): the edges along a face
            // of the body (an original face), bit k for ordered edge k: the patch meets
            // those exactly at its corners
            let mut face_sides: u32 = 0;

            // for every edge - get edge shape as (neighborFace->Surface,UVTrimCurve) pair
            for ii in 0..total_edges {
                let fe = *self
                    .edges
                    .get((init_index + ii) % total_edges)
                    .ok_or_else(|| invalid(OP_PATCH, "corner edge index"))?;
                let prim_eu = primary_eu(env.pseudo, fe, OP_PATCH)?;
                let mate_eu = eu1::mate(env.pseudo.brep(), prim_eu)?;
                let mut ps_curve: Option<BSplineCurve> = None;
                let mut base_surface: Option<Surface> = None;

                // when build g1 patches - get UVTrimCurve and Surface
                if self.extended_surface_patch {
                    // when the edge has an OriginalFace
                    if let Some(orig_face) = env.pseudo.fillet_edge(fe)?.original_face() {
                        let mate_eu = mate_eu.ok_or_else(|| no_mate(OP_PATCH, prim_eu))?;
                        ps_curve = eu1::uv_trim_curve(env.pseudo.brep(), mate_eu)?
                            .0
                            .and_then(bspline_part);
                        base_surface.clone_from(&env.target.face(orig_face)?.surface);
                        face_sides |= u32::try_from(ii)
                            .ok()
                            .and_then(|ii| 1u32.checked_shl(ii))
                            .unwrap_or(0);
                    } else {
                        // no Original Face branch - curve is only connected to filletSurfaces
                        // use primaryEdgeuse to get (neighborFace,UVTrimCurve) pair
                        ps_curve = eu1::uv_trim_curve(env.pseudo.brep(), prim_eu)?
                            .0
                            .and_then(bspline_part);
                        let g = env
                            .pseudo
                            .fillet_edgeuse(prim_eu)?
                            .fillet_geom()
                            .ok_or_else(|| {
                                corner_input(
                                    OP_PATCH,
                                    CornerInput::EdgeUseWithoutFilletGeometry,
                                    Some(EntityRef::Edgeuse(prim_eu)),
                                    SM_ERR_NULL_POINTER,
                                )
                            })?;
                        base_surface = env.pseudo.geom(g)?.fillet_surface(None)?.cloned();
                    }
                }

                // add edge 3DCurve, NeighborSurface, NeighborSurface->UVTrimCurve, orients to ordered arrays
                ordered_uv.push(ps_curve);
                ordered_3d.push(env.pseudo.brep().edge(fe)?.curve.clone());
                ordered_edges.push(Some(fe));
                orients.push(OrientType::Same);
                ordered_surfs.push(base_surface);
            }

            // when building a 3 sided patch - add a degenerate curve to the Ordered arrays
            if let Some(fv) = fv_of_degenerate_curve {
                // make a temporary degenerate 3DCurve
                let pnt = env.pseudo.vertex_point(fv)?;
                let point_curve = BSplineCurve::create_point_curve(pnt)?;

                // when degenerate vertex classifies to a Face
                // and building g1 patches - give it a (surface,UVTrimCurve) pair
                let mut base_surface: Option<Surface> = None;
                let mut uv_point_curve: Option<BSplineCurve> = None;
                let rec = env.pseudo.fillet_vertex(fv)?;
                if let (Some(EntityRef::Face(face)), true) =
                    (rec.point_class_object(), self.extended_surface_patch)
                {
                    base_surface.clone_from(&env.target.face(face)?.surface);
                    let uv = rec.original_uv();
                    let pt = Point3::new(uv.x, uv.y, 0.0);
                    let mut c = BSplineCurve::create_point_curve(pt)?;
                    c.convert_to_2d()?;
                    uv_point_curve = Some(c);
                }

                // add degenerate curve to ordered boundary arrays
                ordered_uv.push(uv_point_curve);
                ordered_3d.push(Some(Curve::from(point_curve)));
                ordered_edges.push(None);
                orients.push(OrientType::Same);
                ordered_surfs.push(base_surface);
                total_edges += 1;
            }
            let _ = total_edges;

            // build the corner patch from the ordered array boundary information
            // CreateCornerBlend checks `cr3DCurves.GetSize() < 4 -> SM_ERR` before it
            // touches any curve (a null one is SM_ERR_NULL_POINTER afterwards).
            if ordered_3d.len() < 4 {
                return Err(patch_miss(
                    "nurbs::b_spline_surface_n_lib::p2::BSplineSurface::create_corner_blend",
                    CornerPatchMiss::TooFewBoundaryCurves {
                        curves: ordered_3d.len(),
                    },
                ));
            }
            let mut curves_3d = Vec::with_capacity(ordered_3d.len());
            for (c, fe) in ordered_3d.iter().zip(&ordered_edges) {
                // a corner edge without curve: a caller's, or one the analytic surface's
                // chamfer step deleted to recompute and left when its intersection failed
                // (WR-254); `fe` is `None` only for the degenerate side, which has its curve
                let c = c.as_ref().ok_or_else(|| {
                    corner_input(
                        OP_PATCH,
                        CornerInput::EdgeWithoutCurve,
                        fe.map(EntityRef::Edge),
                        SM_ERR_NULL_POINTER,
                    )
                })?;
                curves_3d.push(
                    bspline_part(c)
                        .ok_or_else(|| invalid(OP_PATCH, "boundary curve is not a B-spline"))?,
                );
            }
            let surfs: Vec<Option<BlendNeighbour<'_>>> = ordered_surfs
                .iter()
                .map(|s| s.as_ref().map(|surface| BlendNeighbour { surface }))
                .collect();
            let blends = BSplineSurface::create_corner_blend_on_faces(
                env.k,
                &curves_3d,
                &orients,
                &ordered_uv,
                &surfs,
                self.approx_tol_3d,
                self.tangency_tol_radians,
                !self.extended_surface_patch,
                face_sides,
            )?;

            // store New FilletSurface in m_vSurfaces
            let free_end = !self.extended_surface_patch
                && self
                    .blend
                    .is_some_and(super::super::blend_corner::BlendCorner::is_end);
            for blend in blends {
                let surface = Surface::from(blend);
                // A three-sided cap can have parallel parametric tangents at a corner.
                // When the full control net is planar, trim the same boundary on its
                // regular plane before computing pcurves for the cap.
                let plane = if free_end {
                    crate::sweep::skin_flat_walls::flat_spline_plane(env.k, &surface)
                } else {
                    None
                };
                self.surfaces.push(plane.unwrap_or(surface));
            }
        }

        // Create Face (and Edges and Verts) in m_pFilletBrep from m_vSurfaces with call m_pFilletBrep->MakeFaceWithCurves()
        match self.make_face_brep_with(env) {
            Ok(()) => {}
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(
                e @ SolidError::InvalidInput {
                    reason: p1::NULL_DEREF,
                    ..
                },
            ) => return Err(e),
            Err(e) => {
                // when MakeFaceBrep failed - note the error
                (env.note_face_error)(self);
                // FILEXEC_CORNER_ERR(this, "Corner Face Creation Error"): SM_ERR, the face's
                // error kept as the cause
                return Err(Failure::new(
                    OP_PATCH,
                    BlendFailure::CornerPatchNotMade(CornerPatchMiss::FaceNotMade),
                )
                .caused_by(e)
                .into_error());
            }
        }

        // all done
        Ok(())
    }

    /// `SmFillet3x2MixedConvexityCorner::CreateCornerPatch`: joins the on-edge fillet
    /// edge's curve onto the on-extended-edge fillet edge's curve, merges the two edges
    /// (the on-edge edge and its corner vertex are deleted, the vertex's uses moved to
    /// the edge's other vertex), drops the joined curve onto the original face for the
    /// mate edge use's UV curve and builds the three-sided default patch.
    ///
    /// # Errors
    ///
    /// `SM_ERR` unless the corner has four fillet edges, for a corner vertex that is
    /// not `SM_FV_ON_VERTEX` or starts the on-extended-edge edge, or one not in the
    /// corner; `SM_ERR_NULL_POINTER` for a missing on-edge / on-extended-edge edge, a
    /// non-B-spline curve or a missing original face; those of `JoinWith`;
    /// [`SolidError::Unported`] (the drop onto a surface kind whose `DropCurve` needs
    /// unported code, see [`Surface::drop_curve`]).
    fn create_corner_patch_3x2(&mut self, env: &mut CornerEnv<'_>) -> Result<()> {
        env.with_patch_env(|env| self.create_corner_patch_3x2_with(env))
    }

    /// [`FilletCorner::create_corner_patch_3x2`] against any [`CornerPatchEnv`].
    ///
    /// # Errors
    /// As [`FilletCorner::create_corner_patch_3x2`].
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn create_corner_patch_3x2_with(&mut self, env: &mut CornerPatchEnv<'_, '_>) -> Result<()> {
        // check state - 4 edges
        if self.edges.len() != 4 {
            // SM_DBG_WARN: Failed state check: 3x2 FilletCorner with other than 4 edges (the
            // topology makes four; the edge geometry step deletes a failed one in a global
            // merge)
            return Err(patch_miss(
                OP_3X2,
                CornerPatchMiss::MixedCornerNotFourEdges {
                    edges: self.edges.len(),
                },
            ));
        }

        // search for the onEdge and onExtended edges
        let mut fe_on_edge = None;
        let mut fe_on_extended_edge = None;
        let mut found_index = 0usize;
        for (ii, &fe) in self.edges.iter().enumerate() {
            match env.pseudo.fillet_edge(fe)?.fillet_edge_type() {
                FilletEdgeType::OnExtendEdge => fe_on_extended_edge = Some(fe),
                FilletEdgeType::OnEdge => {
                    // To be deleted later
                    found_index = ii;
                    fe_on_edge = Some(fe);
                }
                _ => {}
            }
        }

        // check state - must have onEdge and onExtendedEdge
        let at = self.vertex.map(EntityRef::Vertex);
        let fe_on_edge = fe_on_edge.ok_or_else(|| {
            corner_input(
                OP_3X2,
                CornerInput::MixedCornerWithoutOnEdgeEdge,
                at,
                SM_ERR_NULL_POINTER,
            )
        })?;
        let fe_on_extended_edge = fe_on_extended_edge.ok_or_else(|| {
            corner_input(
                OP_3X2,
                CornerInput::MixedCornerWithoutOnExtendedEdgeEdge,
                at,
                SM_ERR_NULL_POINTER,
            )
        })?;

        // get onEdge->Vertices
        let corner_v = edge::vertex(env.pseudo.brep(), fe_on_edge)?
            .ok_or_else(|| invalid(OP_3X2, "on-edge fillet edge without vertex"))?;
        let surviving_fv = edge::other_vertex(env.pseudo.brep(), fe_on_edge, Some(corner_v))?;

        // check state
        if env.pseudo.fillet_vertex(corner_v)?.fillet_vertex_type() != FilletVertexType::OnVertex
            || edge::vertex(env.pseudo.brep(), fe_on_extended_edge)? == Some(corner_v)
        {
            // Internal error, check corner topology
            return Err(corner_input(
                OP_3X2,
                CornerInput::MixedCornerEdgesDoNotMeet,
                Some(EntityRef::Vertex(corner_v)),
                SM_ERR,
            ));
        }

        // get onEdge and onExtended curves (SM_CAST_PTR(SmBSplineCurve, ..): the analytic
        // curves derived from SmBSplineCurve pass)
        let bspline_curve = |pseudo: &FilletBrep, e: EdgeId| -> Result<Curve> {
            let curve = pseudo.brep().edge(e)?.curve.as_ref().ok_or_else(|| {
                corner_input(
                    OP_3X2,
                    CornerInput::EdgeWithoutCurve,
                    Some(EntityRef::Edge(e)),
                    SM_ERR_NULL_POINTER,
                )
            })?;
            if !matches!(
                curve.kind(),
                CurveKind::BSpline(_)
                    | CurveKind::Line(_)
                    | CurveKind::Ellipse(_)
                    | CurveKind::Hyperbola(_)
                    | CurveKind::Parabola(_)
            ) {
                // (`SM_CAST_PTR` gives NULL, dereferenced: SM_ERR_NULL_POINTER)
                return Err(Failure::new(
                    OP_3X2,
                    BlendFailure::CornerPatchNotMade(CornerPatchMiss::CurveNotBSpline {
                        kind: curve.kind().name(),
                    }),
                )
                .at(EntityRef::Edge(e))
                .with_status(SM_ERR_NULL_POINTER)
                .into_error());
            }
            Ok(curve.clone())
        };
        let mut curve1 = bspline_curve(env.pseudo, fe_on_extended_edge)?;
        let mut curve2 = bspline_curve(env.pseudo, fe_on_edge)?;

        // join the 2 curves (JoinWith is virtual: SmLine and SmEllipse override it)
        join_with(&*env.k, &mut curve1, true, &mut curve2, false)?;
        // upstream joins the edges' curve objects in place: the edits go back into the
        // same objects, which keep their edge owners
        for (e, edited) in [(fe_on_extended_edge, curve1.clone()), (fe_on_edge, curve2)] {
            let slot = &mut env.pseudo.brep_mut().edge_mut(e)?.curve;
            match slot {
                Some(c) => c.assign_edited(edited),
                None => *slot = Some(edited),
            }
        }

        // Combine two edges
        self.edges.remove(found_index);
        let Some(idx) = self.vertices.iter().position(|&v| v == corner_v) else {
            return Err(corner_input(
                OP_3X2,
                CornerInput::MixedCornerVertexNotInCorner,
                Some(EntityRef::Vertex(corner_v)),
                SM_ERR,
            ));
        };
        self.vertices.remove(idx);

        env.pseudo.delete_fillet_edge(fe_on_edge)?;

        let surviving_fv = surviving_fv.ok_or_else(|| invalid(OP_3X2, "no surviving vertex"))?;
        for vu in env.pseudo.brep().vertex(corner_v)?.vertexuses.clone() {
            move_vertexuse(env.pseudo, vu, corner_v, surviving_fv)?;
        }

        env.pseudo.delete_fillet_vertex(corner_v)?;

        // Project pFEOnExtendedEdge onto original face
        let orig_face: FaceId = env
            .pseudo
            .fillet_edge(fe_on_extended_edge)?
            .original_face()
            // NER on a fillet edge without its original face
            .ok_or_else(|| no_original_face(OP_3X2, fe_on_extended_edge))?;
        let surface = env
            .target
            .face(orig_face)?
            .surface
            .as_ref()
            .ok_or_else(|| {
                Failure::new(OP_3X2, BlendFailure::FaceHasNoSurface)
                    .with_status(SM_ERR_NULL_POINTER)
                    .at(EntityRef::Face(orig_face))
                    .into_error()
            })?;
        // `pSurface->DropCurve(m_crContext, pSurface->GetNaturalUVDomain(), *pCurve1,
        // pCurve1->GetNaturalInterval(), m_dThisApproxTol3d, ..)` (virtual with the
        // defaults `bKeepAllDropCurves = TRUE`, no fail record): the `SmPlane`
        // override for a plane (with the surface's owner), the base body otherwise.
        let domain = surface.natural_uv_domain_with_nurb(env.k)?;
        let interval = curve1.natural_interval();
        // (the drop gives `SmBSplineCurve`s; for a plane a UV `SmLine` stays a line, as
        // upstream keeps the `SmLine` object behind the pointer, `SetUVCurve` stores it)
        let uv_curves: Vec<Curve> = surface
            .drop_curve::<NoObject>(
                &*env.k,
                &domain,
                &curve1,
                &interval,
                self.approx_tol_3d,
                true,
                None,
                true,
            )?
            .uv_curves;
        let curves = uv_curves.len();
        let Ok([new_ps_curve]) = <[Curve; 1]>::try_from(uv_curves) else {
            // Unknown problem
            return Err(patch_miss(
                OP_3X2,
                CornerPatchMiss::ExtendedEdgeDropNotOneCurve { curves },
            ));
        };
        let prim = primary_eu(env.pseudo, fe_on_extended_edge, OP_3X2)?;
        let mate_eu = eu1::mate(env.pseudo.brep(), prim)?.ok_or_else(|| no_mate(OP_3X2, prim))?;
        env.pseudo
            .set_edgeuse_uv_curve(mate_eu, Some(new_ps_curve), true, true)?;

        // Create a 3-sided corner patch
        self.create_corner_patch_default_with(env)
    }

    /// `SmFilletNx1Corner::CreateCornerPatch`: with three fillet edges an end patch
    /// from the extended side face (`CreateEndPatch`) or the default patch; otherwise
    /// nothing. Not upstream: a turned-back cap ([`FilletCorner::turned_back_cap`], four or
    /// five edges), and an end cap split at a support seam, take the end patch when the
    /// end face is extended and otherwise refuse (the default patch is three-sided).
    /// A cap across the cliff's tangent seam
    /// ([`FilletCorner::seam_cap`], #10876) takes the end patch too (its two faces), and
    /// fails when its end face is not extended: no other patch closes it.
    ///
    /// # Errors
    ///
    /// Those of the patch builders; [`SolidError::Unported`] (`CreateEndPatch`); a stage
    /// failure for a seam or wide cap whose end face is not extended.
    fn create_corner_patch_nx1(&mut self, env: &mut CornerEnv<'_>) -> Result<()> {
        self.cap_needs_its_end_patch()?;
        if self.edges.len() == 3 || (self.wide_cap() && self.extended_surface_patch) {
            if self.extended_surface_patch {
                self.create_end_patch(env)?;
            } else {
                self.create_corner_patch_default(env)?;
            }
        }
        // else SM_DBG_WARN: Unexpected SmFilletNx1Corner endFace construction case
        Ok(())
    }

    /// [`FilletCorner::create_corner_patch_nx1`] against any [`CornerPatchEnv`];
    /// `extended_surface` resolves the executive's extended surfaces and
    /// `note_end_face_error` notes a failed end face (`CreateEndPatch`).
    ///
    /// # Errors
    /// As [`FilletCorner::create_corner_patch_nx1`].
    fn create_corner_patch_nx1_with(
        &mut self,
        env: &mut CornerPatchEnv<'_, '_>,
        extended_surface: impl Fn(FaceId) -> Option<Surface>,
        note_end_face_error: &mut dyn FnMut(&FilletCorner),
    ) -> Result<()> {
        self.cap_needs_its_end_patch()?;
        if self.edges.len() == 3 || (self.wide_cap() && self.extended_surface_patch) {
            if self.extended_surface_patch {
                let mut end_env = CornerPatchEnv {
                    k: &mut *env.k,
                    target: env.target,
                    pseudo: &mut *env.pseudo,
                    solvers: env.solvers,
                    fillet: env.fillet.as_deref_mut(),
                    note_face_error: note_end_face_error,
                };
                self.create_end_patch_with(&mut end_env, extended_surface)?;
            } else {
                self.create_corner_patch_default_with(env)?;
            }
        }
        // else SM_DBG_WARN: Unexpected SmFilletNx1Corner endFace construction case
        Ok(())
    }

    /// `SmFilletNx2Corner::CreateCornerPatch`: with six fillet edges a small end patch
    /// over the last three first; then the three-sided default patch over the first
    /// three edges and vertices; the edges, vertices and end patch are put back.
    ///
    /// # Errors
    ///
    /// Those of the patch builders; [`SolidError::InvalidInput`] for more than three
    /// edges and no vertex (module docs).
    fn create_corner_patch_nx2(&mut self, env: &mut CornerEnv<'_>) -> Result<()> {
        let total_edges = self.edges.len();

        // The fork's (WR-644, tangency-labs/smlib@2223108): a mitre whose rails meet the
        // side edge at two places (`AdjustTopology`, `AdjustConcaveCornerTopology`): the
        // mitre's curve, then the three edges round the gap on the side face's
        // continuation, filled by a patch on that face's extended surface. The mitre needs
        // no patch of its own.
        if self.bevel_gap_patch {
            if total_edges != 4 {
                return Err(patch_miss(
                    OP_NX2_PATCH,
                    CornerPatchMiss::GapPatchNotFourEdges { edges: total_edges },
                ));
            }
            let all = self.edges.clone();
            self.edges.remove(0);
            let gap = self.create_end_patch(env);
            self.edges = all;
            return gap;
        }

        let mut first_three_edges: Vec<EdgeId> = Vec::new();
        let mut last_three_edges: Vec<EdgeId> = Vec::new();
        let mut last_two_verts: Vec<VertexId> = Vec::new();
        let mut end_patch: Option<Surface> = None;
        if total_edges > 3 {
            first_three_edges.extend(self.edges.iter().take(3).copied());
            last_three_edges.extend(self.edges.iter().skip(3).copied());

            if total_edges == 6 {
                // Use the last 3 edges to create a small patch
                self.edges.clone_from(&last_three_edges);
                // Create a small corner face
                self.create_end_patch(env)?;

                // Temporarily remove the small patch
                if self.surfaces.is_empty() {
                    return Err(invalid(OP_NX2_PATCH, "end patch built no surface"));
                }
                end_patch = Some(self.surfaces.remove(0));
                self.surfaces.clear();
            }

            self.edges.clone_from(&first_three_edges);

            // Temporarily remove the last two vertices
            if self.vertices.is_empty() {
                return Err(invalid(OP_NX2_PATCH, "unsigned vertex index wraps around"));
            }
            while self.vertices.len() > 3 {
                if let Some(v) = self.vertices.pop() {
                    last_two_verts.push(v);
                }
            }
        }

        // Create a 3-sided corner patch
        self.create_corner_patch_default(env)?;

        // Put the end patch back
        if let Some(p) = end_patch {
            self.surfaces.push(p);
        }

        if !last_three_edges.is_empty() {
            self.edges.extend(last_three_edges);
            self.vertices.extend(last_two_verts);
        }

        Ok(())
    }

    /// [`FilletCorner::create_corner_patch_nx2`] against any [`CornerPatchEnv`];
    /// `extended_surface` resolves the executive's extended surfaces and
    /// `note_end_face_error` notes a failed end face (`CreateEndPatch`).
    ///
    /// # Errors
    /// As [`FilletCorner::create_corner_patch_nx2`].
    fn create_corner_patch_nx2_with(
        &mut self,
        env: &mut CornerPatchEnv<'_, '_>,
        extended_surface: impl Fn(FaceId) -> Option<Surface>,
        note_end_face_error: &mut dyn FnMut(&FilletCorner),
    ) -> Result<()> {
        let total_edges = self.edges.len();

        // The fork's (WR-644): the gap's patch only, as in
        // [`FilletCorner::create_corner_patch_nx2`].
        if self.bevel_gap_patch {
            if total_edges != 4 {
                return Err(patch_miss(
                    OP_NX2_PATCH,
                    CornerPatchMiss::GapPatchNotFourEdges { edges: total_edges },
                ));
            }
            let all = self.edges.clone();
            self.edges.remove(0);
            let mut end_env = CornerPatchEnv {
                k: &mut *env.k,
                target: env.target,
                pseudo: &mut *env.pseudo,
                solvers: env.solvers,
                fillet: env.fillet.as_deref_mut(),
                note_face_error: note_end_face_error,
            };
            let gap = self.create_end_patch_with(&mut end_env, extended_surface);
            self.edges = all;
            return gap;
        }

        let mut first_three_edges: Vec<EdgeId> = Vec::new();
        let mut last_three_edges: Vec<EdgeId> = Vec::new();
        let mut last_two_verts: Vec<VertexId> = Vec::new();
        let mut end_patch: Option<Surface> = None;
        if total_edges > 3 {
            first_three_edges.extend(self.edges.iter().take(3).copied());
            last_three_edges.extend(self.edges.iter().skip(3).copied());

            if total_edges == 6 {
                // Use the last 3 edges to create a small patch
                self.edges.clone_from(&last_three_edges);
                // Create a small corner face
                let mut end_env = CornerPatchEnv {
                    k: &mut *env.k,
                    target: env.target,
                    pseudo: &mut *env.pseudo,
                    solvers: env.solvers,
                    fillet: env.fillet.as_deref_mut(),
                    note_face_error: note_end_face_error,
                };
                self.create_end_patch_with(&mut end_env, extended_surface)?;

                // Temporarily remove the small patch
                if self.surfaces.is_empty() {
                    return Err(invalid(OP_NX2_PATCH, "end patch built no surface"));
                }
                end_patch = Some(self.surfaces.remove(0));
                self.surfaces.clear();
            }

            self.edges.clone_from(&first_three_edges);

            // Temporarily remove the last two vertices
            if self.vertices.is_empty() {
                return Err(invalid(OP_NX2_PATCH, "unsigned vertex index wraps around"));
            }
            while self.vertices.len() > 3 {
                if let Some(v) = self.vertices.pop() {
                    last_two_verts.push(v);
                }
            }
        }

        // Create a 3-sided corner patch
        self.create_corner_patch_default_with(env)?;

        // Put the end patch back
        if let Some(p) = end_patch {
            self.surfaces.push(p);
        }

        if !last_three_edges.is_empty() {
            self.edges.extend(last_three_edges);
            self.vertices.extend(last_two_verts);
        }

        Ok(())
    }

    /// `AdjustTopology` (virtual): the Nx2 override and the convex (also the concave)
    /// `NxN` one; every other kind does nothing.
    ///
    /// # Errors
    ///
    /// Those of [`FilletCorner::adjust_topology_nx2`] and
    /// [`FilletCorner::adjust_topology_convex_nxn`].
    fn adjust_topology(&mut self, env: &mut CornerEnv<'_>) -> Result<()> {
        self.adjust_topology_with(
            env,
            Self::adjust_topology_nx2,
            Self::adjust_topology_convex_nxn,
        )
    }

    /// `SmFilletNx2Corner::AdjustTopology`: where the rails of the two fillets meet the
    /// side edge at different points of a bevel corner, splits the
    /// `SM_FV_RAIL_X_EDGEUSE` vertex in two (the farther point stays on the side edge,
    /// a new `SM_FV_FILLET_X_FILLET` vertex goes on the side face) joined by new fillet
    /// edges.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for more than four edges around the corner;
    /// [`SolidError::InvalidInput`] for an unset `m_pAllEUs`, a classification object
    /// that is not an edge use, a missing rail vertex use or side edge curve (upstream
    /// dereferences them); [`SolidError::Unported`] (module docs).
    fn adjust_topology_nx2(&mut self, env: &mut CornerEnv<'_>) -> Result<()> {
        self.adjust_topology_nx2_with(env)
    }

    /// [`FilletCorner::adjust_topology_nx2`] against any [`Nx2AdjustContext`] (the
    /// legacy [`CornerEnv`] or a live executive session).
    ///
    /// # Errors
    ///
    /// As [`FilletCorner::adjust_topology_nx2`], plus those of the context's
    /// concave-corner operation.
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn adjust_topology_nx2_with(&mut self, env: &mut impl Nx2AdjustContext) -> Result<()> {
        // Can't do it if more than four total edges
        let all_eus = self
            .all_eus
            .as_ref()
            .ok_or_else(|| invalid(OP_TOPO, "m_pAllEUs is NULL"))?;
        if all_eus.len() > 4 {
            return Err(shape_not_built(OP_TOPO, CornerShape::MoreThanFourEdges));
        }

        // Check for mixed-convexity case: special routine for that.
        let num_vertex_edges = self.edges.len();
        if num_vertex_edges == 3 {
            // Mixed-convexity corners
            return env.adjust_concave_corner_topology(self);
        }

        let mut ii = 0usize;
        while ii < self.vertices.len() {
            let adjust_vert = *self
                .vertices
                .get(ii)
                .ok_or_else(|| invalid(OP_TOPO, "vertex index"))?;

            let (k, target, pseudo, _) = env.parts();
            // Check whether this is the vertex that corresponds to the
            // rail hitting the side edge
            if pseudo.fillet_vertex(adjust_vert)?.fillet_vertex_type()
                != FilletVertexType::RailXEdgeuse
            {
                ii += 1;
                continue;
            }

            let geoms = pseudo.vertex_fillet_geoms(adjust_vert)?;
            let [fillet_geom1, fillet_geom2] = geoms[..] else {
                ii += 1;
                continue; // maybe already adjusted...
            };
            let Some(EntityRef::Edgeuse(side_eu1)) =
                pseudo.fillet_vertex(adjust_vert)?.point_class_object()
            else {
                return Err(invalid(OP_TOPO, "classification object is not an edge use"));
            };
            let vu1 = pseudo
                .vu_at_rail_end(adjust_vert, Some(fillet_geom1), None, None)?
                .ok_or_else(|| invalid(OP_TOPO, "no rail vertex use"))?;
            let vu2 = pseudo
                .vu_at_rail_end(adjust_vert, Some(fillet_geom2), Some(vu1), None)?
                .ok_or_else(|| invalid(OP_TOPO, "no rail vertex use"))?;
            let edge_param1 = pseudo.fillet_vertexuse(vu1)?.tsect_pnt().curve_parameter;
            let edge_param2 = pseudo.fillet_vertexuse(vu2)?.tsect_pnt().curve_parameter;
            let side_edge = eu1::edge(target, side_eu1)?
                .ok_or_else(|| invalid(OP_TOPO, "side edge use without edge"))?;
            let side_edge_curve = target
                .edge(side_edge)?
                .curve
                .as_ref()
                .ok_or_else(|| invalid(OP_TOPO, "side edge without curve"))?;

            // fork 66b02de passes these on (SER)
            let pnt1 = side_edge_curve.evaluate_point(k, edge_param1)?;
            let pnt2 = side_edge_curve.evaluate_point(k, edge_param2)?;

            let dist = pnt1.distance(pnt2);

            // A blending corner has no bevel to adjust: upstream checked it for the
            // big-radius case here and went on. The check went with the Join that replaced
            // the blending two-blend corner (the fork's smlib#113 fe980d7, #2400): the Turn
            // here never blends but at its 3-sided face, whose three edges took the concave
            // adjustment above.
            if self.blending {
                ii += 1;
                continue;
            }

            // SM_ASSERT(m_bBevel == TRUE); Bevel cases
            let (k, target, pseudo, this_id) = env.parts();

            // If rails hit side edge at same point, no adjustment is needed.
            if dist < self.approx_tol_3d {
                ii += 1;
                continue;
            }

            // The fork's (WR-644, tangency-labs/smlib@2223108): two rounds mitred at the
            // common face's concave corner whose rails meet the side edge at two places.
            // The larger round cut by the side face, and the smaller round's rail, run on
            // past the side edge onto the side face's continuation, where they meet the
            // mitre's curve: the gap is filled by a patch on the side face's extended
            // surface, as at a corner of mixed convexity whose rounds are swept, the
            // mitre's curve taking the place of the swept face (`CreateCornerPatch`).
            if self.all_eus.as_ref().map_or(0, Vec::len) == 3
                && p1::check_face_complimentary_corner_concavity(
                    k,
                    target,
                    self.vertex
                        .ok_or_else(|| invalid(OP_TOPO, "m_cpVertex is NULL"))?,
                    self.solver_eus
                        .as_ref()
                        .and_then(|eus| eus.first().copied())
                        .ok_or_else(|| invalid(OP_TOPO, "m_pSolverEUs[0] is NULL"))?,
                    self.solver_eus
                        .as_ref()
                        .and_then(|eus| eus.get(1).copied())
                        .ok_or_else(|| invalid(OP_TOPO, "m_pSolverEUs[1] is NULL"))?,
                    None,
                )?
            {
                env.adjust_concave_corner_topology(self)?;
                self.bevel_gap_patch = true;
                return Ok(());
            }

            self.topology_adjusted = true;

            let vert_pnt = target
                .vertex(
                    self.vertex
                        .ok_or_else(|| invalid(OP_TOPO, "m_cpVertex is NULL"))?,
                )?
                .point;
            let (side_face, vu_on_side_face, small_rad_geom, large_rad_geom, pnt_on_side_face);

            // We'll split this vertex and keep the farther point (along the edge)
            if pnt1.distance(vert_pnt) < pnt2.distance(vert_pnt) {
                set_vertex_point(pseudo, adjust_vert, pnt2)?;
                pseudo
                    .fillet_vertex_mut(adjust_vert)?
                    .set_original_t_param(edge_param2);

                side_face = eu1::face(target, side_eu1)?;
                vu_on_side_face = vu1;
                small_rad_geom = fillet_geom1;
                large_rad_geom = fillet_geom2;
                pnt_on_side_face = pnt1;
            } else {
                set_vertex_point(pseudo, adjust_vert, pnt1)?;
                pseudo
                    .fillet_vertex_mut(adjust_vert)?
                    .set_original_t_param(edge_param1);

                let radial = eu1::radial(target, side_eu1)?
                    .ok_or_else(|| invalid(OP_TOPO, "side edge use without radial partner"))?;
                side_face = eu1::face(target, radial)?;
                vu_on_side_face = vu2;
                small_rad_geom = fillet_geom2;
                large_rad_geom = fillet_geom1;
                pnt_on_side_face = pnt2;
            }

            // The vert that is farther from the filleted vertex is now done.
            pseudo
                .fillet_vertex_mut(adjust_vert)?
                .set_status(FilStatus::Processed);

            // Not upstream (#14073): where the side edge is a tangent seam (a drafted wall
            // running on smoothly into its upright round), its faces tangent at the vertex
            // within the angle the classification took a Join's side edges by, the larger
            // round's rail crosses it onto a face that still touches the round there, so the
            // round's cut by that face leaves the kept point as a tangent end
            // (`docs/generic-blend.md` §3.1): the rib is built from it outward
            // (`tangent_end_rib`), never intersected into the touch.
            if let (Some(vertex), Some(&filleted), true) = (
                self.vertex,
                self.solver_eus.as_ref().and_then(|eus| eus.first()),
                self.join_tol_deg > 0.0,
            ) {
                let tangent = is_tangent_seam_at_vertex(
                    k,
                    target,
                    filleted,
                    side_eu1,
                    vertex,
                    self.join_tol_deg,
                )? && check_tangential_edgeuse_at_parameter(
                    k,
                    target,
                    side_eu1,
                    pseudo.fillet_vertex(adjust_vert)?.original_t_param(),
                    self.join_tol_deg,
                )?;
                pseudo
                    .fillet_vertex_mut(adjust_vert)?
                    .set_tangent_end(tangent);
            }

            let vert_on_side_edge = adjust_vert;

            // Create new fillet vertex on the 'side' face
            let vert_on_side_face = pseudo.brep_mut().add_vertex(pnt_on_side_face)?;
            let mut fv = FilletVertex::new(k, this_id);
            fv.set_point_class(PointClassType::Face, side_face.map(EntityRef::Face));
            fv.set_fillet_vertex_type(FilletVertexType::FilletXFillet);
            pseudo.insert_fillet_vertex(vert_on_side_face, fv);

            let mut insert_after = true;
            let mut index = ii + 1;
            let other_vert = if index < self.vertices.len() {
                *self
                    .vertices
                    .get(index)
                    .ok_or_else(|| invalid(OP_TOPO, "vertex index"))?
            } else {
                // Insert new vertex before i
                index -= 1;
                insert_after = false;
                *index
                    .checked_sub(1)
                    .and_then(|i| self.vertices.get(i))
                    .ok_or_else(|| invalid(OP_TOPO, "vertex index"))?
            };

            self.vertices.insert(index, vert_on_side_face);

            // Find the vertexuse of rail which is on the
            // 'side' face and reconnect it to the newly created vertex.
            move_vertexuse(
                pseudo,
                vu_on_side_face,
                vert_on_side_edge,
                vert_on_side_face,
            )?;

            // Recreate fillet edges
            let fillet_edge1 = if insert_after {
                pseudo.make_fillet_edge(
                    Some(vert_on_side_edge),
                    Some(vert_on_side_face),
                    this_id,
                )?
            } else {
                pseudo.make_fillet_edge(
                    Some(vert_on_side_face),
                    Some(vert_on_side_edge),
                    this_id,
                )?
            };
            pseudo
                .fillet_edge_mut(fillet_edge1)?
                .set_fillet_edge_type(FilletEdgeType::FilletXSideFace);

            let prim_eu = primary_eu(pseudo, fillet_edge1, OP_TOPO)?;
            pseudo.set_edgeuse_fillet_geom(prim_eu, Some(large_rad_geom))?;
            pseudo
                .fillet_edge_mut(fillet_edge1)?
                .set_original_face(side_face);

            let fillet_edge2 = if insert_after {
                pseudo.make_fillet_edge(Some(vert_on_side_face), Some(other_vert), this_id)?
            } else {
                pseudo.make_fillet_edge(Some(other_vert), Some(vert_on_side_face), this_id)?
            };
            pseudo
                .fillet_edge_mut(fillet_edge2)?
                .set_fillet_edge_type(FilletEdgeType::FilletXFillet);

            let prim_eu = primary_eu(pseudo, fillet_edge2, OP_TOPO)?;
            let mate_eu = eu1::mate(pseudo.brep(), prim_eu)?
                .ok_or_else(|| invalid(OP_TOPO, "new fillet edge use without mate"))?;

            pseudo.set_edgeuse_fillet_geom(prim_eu, Some(large_rad_geom))?;
            pseudo.set_edgeuse_fillet_geom(mate_eu, Some(small_rad_geom))?;

            // (lIndex >= 1: it is ii + 1, or ii >= 1 when it was decremented)
            let index = index
                .checked_sub(1)
                .ok_or_else(|| invalid(OP_TOPO, "edge index"))?;
            if index >= self.edges.len() {
                // m_vEdges[lIndex] past the array
                return Err(invalid(OP_TOPO, "edge index"));
            }
            let removed_edge = self.edges.remove(index);
            pseudo.delete_fillet_edge(removed_edge)?;

            if insert_after {
                self.edges.push(fillet_edge1);
                self.edges.push(fillet_edge2);
            } else {
                self.edges.push(fillet_edge2);
                self.edges.push(fillet_edge1);
            }
            ii += 1;
            // (the loop's own ii++)
            ii += 1;
        }

        // all done
        Ok(())
    }
}
