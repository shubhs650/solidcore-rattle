// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_corner::p3::*;
pub(crate) use ::solidcore_blend2::blend::fillet_corner::p3::*;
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

/// The members of `SmFilletExecutive` read and written by the corner code (CO-PORTED from
/// `blend.fillet_executive_p1`).
#[derive(Debug, Clone, Default)]
pub struct FilletExecutiveData {
    /// `m_vEdgeuseSolverMap`: the fillet solver of each filleted edge use.
    pub edgeuse_solver_map: BTreeMap<EdgeuseId, FilletSolverId>,
    /// `m_vExtendedSurfacesMap`: the extended surface registered for a face of the
    /// original B-rep (`SmFilletCorner::AddExtendedOriginalSurface` /
    /// `GetExtendedSurface`, unit `blend.fillet_corner_p1`).
    pub extended_surfaces_map: BTreeMap<FaceId, Surface>,
    /// `m_bDoGlobalMerge` (read by `SmFilletCorner::CalcCornerEdgeGeom`).
    pub do_global_merge: bool,
    /// `m_vTopoEdges`: the fillet edges recorded for the topology insertion, in order
    /// (`None` keeps a null entry).
    pub topo_edges: Vec<Option<EdgeId>>,
    /// `m_sErrorInfo`: fillet error state recorded by `NoteFilletError` /
    /// `RecordFilletError`.
    pub error: ErrorInfo<ExecutiveErrorObject>,
    /// Corner arena indexed by [`FilletCornerId`] (`SmFilletCorner*` storage).
    pub corners: BTreeMap<FilletCornerId, FilletCorner>,
    /// `m_vFilletCorners`: ordered active corner ids in the executive.
    pub fillet_corners: Vec<FilletCornerId>,
    /// `m_vVertexCornerMap`: target B-rep vertex -> active corner id.
    pub vertex_corner_map: BTreeMap<VertexId, FilletCornerId>,
    /// `m_vFilletSolvers`: ordered active solver ids in the executive.
    pub fillet_solvers: Vec<FilletSolverId>,
    /// `m_vEarlierPassFaces` (the fork's, tangency-labs/smlib@9822462): the faces an
    /// earlier pass of the same blend made, for `EndAtSmoothVertex`.
    pub earlier_pass_faces: Vec<FaceId>,
    /// `m_pAttributeE->GetUsers()`: the fillet-B-rep edges carrying the executive's
    /// edge attribute (`SM_AI_ALL_FILLET_EDGES`), in the order they were added. The
    /// executive's constructor creates the attribute with no users; `CreateFilletBrep`
    /// adds it to every edge of the fillet B-rep.
    pub attribute_e_users: Vec<EdgeId>,
}

impl FilletExecutiveData {
    /// `SmFilletExecutive::GetFilletSolverOfEdgeuse`: the solver registered for `eu`,
    /// `None` when there is none.
    #[must_use]
    pub fn fillet_solver_of_edgeuse(&self, eu: EdgeuseId) -> Option<FilletSolverId> {
        self.edgeuse_solver_map.get(&eu).copied()
    }

    /// `SmFilletExecutive::RemoveFromTopoEdges` (CO-PORTED from
    /// `blend.fillet_executive_p1`): drops the first entry equal to `e`, if any.
    pub fn remove_from_topo_edges(&mut self, e: EdgeId) {
        if let Some(i) = self.topo_edges.iter().position(|&x| x == Some(e)) {
            self.topo_edges.remove(i);
        }
    }
}

/// A fillet corner (`SmFilletCorner` and its derived classes).
#[derive(Debug, Clone)]
#[allow(clippy::struct_excessive_bools)] // upstream's independent SmBoolean members
pub struct FilletCorner {
    /// The derived class.
    pub kind: FilletCornerKind,
    /// `m_cpVertex`: the vertex being filleted (B-rep being filleted).
    pub vertex: Option<VertexId>,
    /// `m_pSolverEUs`: the outward edge uses around the corner that are filleted.
    pub solver_eus: Option<Vec<EdgeuseId>>,
    /// `m_pAllEUs`: all outward edge uses around the corner.
    pub all_eus: Option<Vec<EdgeuseId>>,
    /// `m_vVertices`: the fillet vertices of the corner (pseudo B-rep).
    pub vertices: Vec<VertexId>,
    /// `m_vEdges`: the fillet edges around the corner (pseudo B-rep).
    pub edges: Vec<EdgeId>,
    /// `m_vSurfaces`: the surfaces built for the corner (`SM_FILLETSURF_TYPE` is
    /// `SmSurface`: an end patch copied with `CopyAndAddAnalytics` can be analytic).
    pub surfaces: Vec<Surface>,
    /// The fillet-B-rep faces `MakeFaceBrep` built on [`Self::surfaces`], in order
    /// (upstream the faces own the `m_vSurfaces` pointers, so the registered corner
    /// patch surfaces are those faces' surfaces).
    pub surface_faces: Vec<FaceId>,
    /// `m_bBevel`.
    pub bevel: bool,
    /// `m_bBlending`.
    pub blending: bool,
    /// `m_bChamfer`.
    pub chamfer: bool,
    /// `m_bDegenerate`.
    pub degenerate: bool,
    /// `m_bCalcAsConstRad`.
    pub calc_as_const_rad: bool,
    /// `m_bTopologyAdjusted`.
    pub topology_adjusted: bool,
    /// `m_bBevelGapPatch` (the fork's, WR-644, tangency-labs/smlib@2223108; `FALSE` from
    /// the constructor): a bevel (mitre) whose rails meet the side edge at two places, the
    /// gap between them on the side face's continuation filled by a patch
    /// (`SmFilletNx2Corner::AdjustTopology`).
    pub bevel_gap_patch: bool,
    /// `m_bExtendedSurfacePatch`.
    pub extended_surface_patch: bool,
    /// `m_dSetBackDist`.
    pub set_back_dist: f64,
    /// `m_dEaseDist` (the fork's, tangency-labs/smlib `e74bbd3`, #1376): the length along
    /// each edge before the setback over which each round's cross-section eases, by a C2
    /// law, from its own to the curvature-continuous section (the `G2` blend curve at
    /// thirds), and the corner's rail-rail curves meet the rails curvature-continuously.
    /// `0.0` (the default) is none: the pinned behaviour.
    pub ease_dist: f64,
    /// `m_dThisApproxTol3d`.
    pub approx_tol_3d: f64,
    /// `m_dTangencyTolRadians`.
    pub tangency_tol_radians: f64,
    /// `m_eStatus` (not initialised upstream).
    pub status: FilStatus,
    /// `m_bG1Case` of `SmFilletNx2Corner`.
    pub g1_case: bool,
    /// `m_bMitre` of `SmFilletNx2Corner` (the fork's, WR-634, tangency-labs/smlib@9ba2b12;
    /// `FALSE` from the constructor): the two blends are mitred at the common face's
    /// concave corner (`MakeCornerTopology`'s bevel at a corner of mixed convexity). Read
    /// by [`Self::is_mitre`].
    pub mitre: bool,
    /// The fork's blend corner (`SmBlendCorner`, smlib#79 step 4b; WR-697): its event and
    /// turn where the corner is one, `None` for the pinned corners that remain (the closed
    /// Nx1 corner's angle case, the 3x2 mixed-convexity, 4x3 and N x N corners). A blend
    /// corner is built by the Nx2 port (see [`crate::blend::blend_corner`]).
    pub blend: Option<crate::blend::blend_corner::BlendCorner>,
    /// The fork's Swept turn's own members (`m_pSideEU`, `m_pTurnSurface` and its loop;
    /// WR-697): set by its topology on a blend corner that is a Swept turn.
    pub swept: Option<crate::blend::blend_corner::swept::SweptTurn>,
    /// The fork's Ball's own members (`m_pBallSurface` and its loop; smlib#79 step 4c,
    /// WR-697): set by its topology on a blend corner that is a Ball.
    pub ball: Option<crate::blend::blend_corner::ball::BallCorner>,
    /// The blend corner's chamfer event (WR-716, #2345): its
    /// corner type, exact points and, until the patch takes it, the facet's face; set
    /// with [`Self::blend`] on a 3x3 chamfer corner that is the event.
    pub chamfer_corner: Option<crate::blend::blend_corner::chamfer::ChamferCorner>,
    /// The chamfer event's mitre of both convexities: the fillet geometries whose surfaces
    /// end at a rail short of the mitre point, each with that point. Their surfaces are
    /// continued to hold it once the rails are trimmed, before the faces are made
    /// (`chamfer::continue_chamfer_surfaces`): the rails' trim reads them at the ends of
    /// the surface's own parameter box.
    pub chamfer_reach: Vec<(FilletGeomId, Point3)>,
    /// The fork's Setback's own members (`m_vSetBacks`, `m_lFillOrder`, `m_bConvexSetBack`,
    /// `m_bSetBackOverflows`, `m_pFill`; smlib#104, WR-697): set at its creation on a blend
    /// corner that is a Setback.
    pub setback: Option<crate::blend::blend_corner::setback::SetbackCorner>,
    /// The fork's Mixed corner's own members (its ring and blends' solvers, and its two
    /// faces' surfaces and loops; smlib#82, WR-697): set by its topology on a blend corner
    /// that is a Mixed one.
    pub mixed: Option<crate::blend::blend_corner::mixed::MixedCorner>,
    /// Not the fork's (#19089): the support change's own members (its ring, its balls and,
    /// until the patches take them, its two faces): set at its creation on a blend corner
    /// that is one.
    pub support_ball: Option<crate::blend::blend_corner::support_ball::SupportBall>,
    /// Not the fork's (#17346 / solidcore#2546): a tight-corner Join's shared bridge geometry
    /// and side (`0` or `1`), set at corner classification once geometric room is proved.
    pub tight_corner: Option<crate::blend::blend_corner::tight_corner::TightCornerJoin>,
    /// The fork's `m_pEndCap` (smlib 41a39ec, WR-697): an End at a smooth vertex's plane
    /// square to its edge there (`GetEndCapSurface`), set by its topology.
    pub end_cap: Option<Surface>,
    /// Not upstream: the End of a chamfer that runs on past its edge's tangent end into the
    /// earlier chamfer's face there
    /// ([`crate::blend::fillet_corner::topology::nx1_end::RunsIntoEndFace`]), placed once
    /// the rails' ends are.
    pub runs_into_end_face: Option<crate::blend::fillet_corner::topology::nx1_end::RunsIntoEndFace>,
    /// Not upstream (#32020): where this End's blend ends on the blend of the End facing it
    /// ([`BlendEnd::Met`]): the rail's end and the end of the rib on the end face. The facing
    /// End's are the same two points ([`blends_meet`](crate::blend::blend_corner::end::blends_meet)).
    pub met_at: Option<[Point3; 2]>,
    /// Not upstream (solidcore-native): for each rail of an Nx1 end that ends inside the face
    /// it rolled onto ([`crate::blend::fillet_corner::topology::nx1_end::TurnedBack`]), the cap
    /// edge along the foot edge's continuation there (an `SM_FE_ON_EXTEND_EDGE` fillet edge).
    /// Such a cap has an edge for each piece, four or five in all
    /// ([`FilletCorner::turned_back_cap`]).
    pub turned_back_arcs: [Option<EdgeId>; 2],
    /// The cap follows this boundary of the continued end face, up to the rail crossing.
    pub continued_foot: Option<Box<(EdgeId, Curve)>>,
    /// Not upstream (#10876): the corner is made by the second pass of the blend corner's
    /// Roll-over ([`crate::blend::blend_corner::rollover`]), the concave chain's: a rail end
    /// is looked for across the cliff's tangent seam as well. Set only on the second pass's corner
    /// at V, where the concave chain meets the cliff.
    pub roll_over: bool,
    /// Not upstream (tangency-labs/solidcraft#34108): an Nx1 End at this corner whose two side
    /// edges lie on two faces meeting at the vertex along a straight notch edge is built split
    /// along the notch's line, each part of its cap on its own face
    /// ([`crate::blend::fillet_corner::topology::nx1_end`]'s `notch_split`). Set from the
    /// session's [`FilletSession::set_split_ends_at_notches`](crate::blend::fillet_executive::session::FilletSession::set_split_ends_at_notches).
    pub split_at_notch: bool,
    /// Not the fork's (tangency-labs/solidcraft#21940): a Join whose side seam on this face ends
    /// inside the band the round takes off (`join::seams_short_of_rails`): the rails never cross
    /// the seam, so the section's foot on this face keeps its name in the face's natural domain,
    /// and the blend's rail ends on it are not renamed to the trim curve's side of the seam.
    pub seam_short_of_rails: Option<FaceId>,
    /// Not upstream (#10876): the Roll-over's End across the cliff's tangent seam
    /// ([`crate::blend::blend_corner::rollover::seam_end`]), set by its topology: the end rib is
    /// two fillet edges, on the end face and on the wall, meeting at the seam, and the cap is
    /// two faces, one on each, split along the seam's line ([`FilletCorner::wide_cap`]).
    pub seam_cap: Option<SeamCap>,
    /// Not upstream (#17605): the face of the target an Nx1 End ends on, set by its topology
    /// (`finish_nx1_end`). The executive's extended surfaces are shared by all its corners, so
    /// a face having one does not make it this corner's end face.
    pub end_face: Option<FaceId>,
    /// Not upstream: how this End's end face was continued by its topology, before its rails
    /// were traced
    /// ([`reach_rail_ends`](crate::blend::fillet_corner::topology::nx1_end::reach::reach_rail_ends)).
    pub end_extension:
        Option<crate::blend::fillet_corner::topology::nx1_end::reach::EndExtension>,
    /// Not upstream: the ring of the Mitre turn that ends on the end face between its side
    /// edges ([`crate::blend::blend_corner::end_face_mitre`]), set by its topology on the
    /// blend corner that is one (two blended edges next to each other round a vertex of
    /// four). The later steps know the corner by it.
    pub end_face_mitre: Option<crate::blend::blend_corner::end_face_mitre::EndFaceMitre>,
    /// Not upstream (#16654, #31207): the Turn of two blends that both shrink to the vertex, their
    /// faces tangent there, so on each side their rails meet at the vertex itself and the mitre
    /// has no length. Each side may be one face or several the blends' faces run on into
    /// smoothly (a periodic face's seam, one surface split in pieces). Set at classification.
    pub pinch: bool,
    /// Not upstream (#14073): the angle (degrees) within which this two-blend corner's
    /// classification took a side edge's faces as tangent at the vertex (`classify`'s
    /// `join_tol_deg`: their sections stand within the B-rep's intersection tolerance).
    /// 0 where no two-blend classification ran: no side edge is tangent then.
    pub join_tol_deg: f64,
}

/// What the corner methods operate on besides the corner itself.
#[derive(Debug)]
pub struct CornerEnv<'a> {
    /// `m_crContext`.
    pub k: &'a mut Kernel,
    /// The B-rep being filleted (`m_cpVertex`, the edge uses, original faces).
    pub target: &'a mut Brep,
    /// `m_pPseudoBrep`.
    pub pseudo: &'a mut FilletBrep,
    /// `m_pExecutive`'s members the corner methods read and write.
    pub exec: &'a mut FilletExecutiveData,
    /// The corner's identity (`this`, as new fillet vertices and edges store it).
    pub corner: Option<FilletCornerId>,
    /// The fillet solvers the geometries' `GetFilletSolver()` ids index (`id.0`).
    pub solvers: &'a mut [FilletSolver],
    /// `m_pExecutive->m_pFilletBrep`, the B-rep `MakeFaceBrep` builds the corner's faces
    /// in (`None`: `NULL`).
    pub fillet: Option<CornerFilletBrep<'a>>,
}

/// The solver store the corner-patch builders resolve fillet geometries' solvers
/// through (`pFilletGeom->GetFilletSolver()`, indexed by `FilletSolverId.0`).
pub trait CornerSolverStore {
    /// The solver at `index`, or `None` when it is not in the store.
    fn get(&self, index: usize) -> Option<&FilletSolver>;
    /// The number of solver slots (the identity a temporary solver takes).
    fn len(&self) -> usize;
    /// `GetSolverType` (virtual upstream) of the solver at `index`, or `None` when it is
    /// not in the store. A plain table has only the bases; a live session answers for its
    /// concrete solvers.
    ///
    /// # Errors
    /// Those of [`FilletSolverOps::solver_type`].
    fn solver_type(
        &self,
        index: usize,
    ) -> Option<Result<crate::blend::fillet_solver::p1::FilletSolverType>> {
        self.get(index).map(FilletSolverOps::solver_type)
    }
    /// Whether the store has no slots.
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// A plain solver table as a [`CornerSolverStore`].
#[derive(Debug, Clone, Copy)]
pub struct IndexedSolvers<'s>(pub &'s [FilletSolver]);

impl CornerSolverStore for IndexedSolvers<'_> {
    fn get(&self, index: usize) -> Option<&FilletSolver> {
        self.0.get(index)
    }
    fn len(&self) -> usize {
        self.0.len()
    }
}

/// What the corner-patch builders (`CreateCornerPatch`, `MakeAnalyticCornerSurface`,
/// `MakeFaceBrep` and their helpers) operate on besides the corner itself: the
/// legacy [`CornerEnv`] ([`CornerEnv::with_patch_env`]) or a live executive session.
pub struct CornerPatchEnv<'e, 'a> {
    /// `m_crContext`.
    pub k: &'e mut Kernel,
    /// The B-rep being filleted.
    pub target: &'e Brep,
    /// `m_pPseudoBrep`.
    pub pseudo: &'e mut FilletBrep,
    /// The executive's solvers.
    pub solvers: &'e dyn CornerSolverStore,
    /// `m_pExecutive->m_pFilletBrep` (`None`: `NULL`).
    pub fillet: Option<&'e mut CornerFilletBrep<'a>>,
    /// `FILEXEC_CORNER_ERR(this, "Corner Face Creation Error")`: notes the failed
    /// corner face on the executive.
    pub note_face_error: &'e mut dyn FnMut(&FilletCorner),
}

impl std::fmt::Debug for CornerPatchEnv<'_, '_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CornerPatchEnv")
            .field("target", &self.target)
            .field("pseudo", &self.pseudo)
            .field("fillet", &self.fillet)
            .finish_non_exhaustive()
    }
}

impl CornerEnv<'_> {
    /// Run `f` on this environment's corner-patch view (its executive's error notes
    /// the failed corner face).
    ///
    /// # Errors
    /// Those of `f`.
    pub fn with_patch_env<T>(
        &mut self,
        f: impl FnOnce(&mut CornerPatchEnv<'_, '_>) -> Result<T>,
    ) -> Result<T> {
        let CornerEnv {
            k,
            target,
            pseudo,
            exec,
            solvers,
            fillet,
            ..
        } = self;
        let mut note = |corner: &FilletCorner| {
            exec.error.note_corner_error(
                FilletErrorType::VertexProblem,
                corner.corner_type(),
                FilStatus::Failure,
                Some(corner.kind.name()),
                corner
                    .filleted_vertex()
                    .map(ExecutiveErrorObject::TargetVertex),
                [None, None], // For now, we don't generally have just two surfaces.
                [None, None], // For now, we don't generally have just two edgeuses.
                Some("Fillet Corner Error: Corner Face Creation Error"),
            );
        };
        let store = IndexedSolvers(solvers);
        let mut env = CornerPatchEnv {
            k,
            target,
            pseudo,
            solvers: &store,
            fillet: fillet.as_mut(),
            note_face_error: &mut note,
        };
        f(&mut env)
    }
}

/// The largest offset of `solver`'s surfaces: how far its section's centre (a round's ball
/// centre, the corner of a chamfer's offset planes) stands off each face, a round's radius
/// and a chamfer's `(d' - d cos w) / sin w` off the face with setback `d` (`d'` on the other,
/// wedge angle `w`), not its setbacks. #16627: the centre lies on its side face's offset at
/// this distance, so where the side faces meet at an angle `a` the shared section of a Join
/// stands at most `2 size tan(a / 2)` off the blends
/// (`blend_corner::join_within_xsect_tolerance_deg` derives it). `0` where it has no offset
/// surface yet.
///
/// # Errors
///
/// Those of [`FilletSolver::surface`].
pub fn round_size(solver: &FilletSolver) -> Result<f64> {
    let mut size = 0.0_f64;
    for rail in 0..2 {
        if let Some(slot) = solver.surface(rail)? {
            size = size.max(slot.surface.offset_distance().abs());
        }
    }
    Ok(size)
}

impl FilletCorner {
    /// Not upstream (solidcore-native): whether this Nx1 end's cap runs along a foot edge's
    /// continuation inside the face a rail rolled onto ([`FilletCorner::turned_back_arcs`]).
    #[must_use]
    pub(crate) fn turned_back_cap(&self) -> bool {
        self.turned_back_arcs.iter().any(Option::is_some)
    }

    /// Not upstream: an Nx1 cap of more than three edges, built as an end patch: a
    /// turned-back cap ([`FilletCorner::turned_back_cap`]) or a cap across the cliff's tangent
    /// seam ([`FilletCorner::seam_cap`], four edges, two faces), or an end whose
    /// cap boundary is split where its rolled support changes across a G1 seam.
    pub fn wide_cap(&self) -> bool {
        self.turned_back_cap()
            || self.seam_cap.is_some()
            || (self.is_end_on_end_face() && self.edges.len() > 3)
    }

    /// A seam cap or a wide end cap requires its end patch. If the end surface
    /// failed the extension check, the three-sided default patch cannot replace it.
    /// Refuse before either entrypoint can return success with no cap geometry.
    pub fn cap_needs_its_end_patch(&self) -> Result<()> {
        if !self.extended_surface_patch {
            let shape = if self.seam_cap.is_some() {
                Some(CornerShape::SeamCapEndFaceNotExtended)
            } else if self.wide_cap() {
                Some(CornerShape::WideCapEndFaceNotExtended)
            } else {
                None
            };
            if let Some(shape) = shape {
                return Err(shape_not_built(OP_PATCH, shape));
            }
        }
        Ok(())
    }

    /// `SmFilletCorner(crContext, cpVertex, pSolverEUs, pAllEUs, pExec, dApproxTol3d,
    /// dTangencyTolRadians)` and the derived constructors (CO-PORTED, module docs):
    /// no fillet vertices, edges or surfaces, every flag off except
    /// `m_bExtendedSurfacePatch`, no setback; the degenerate corner sets
    /// `m_bDegenerate`; `m_bG1Case` starts `FALSE`. The closed Nx1 corner is not built:
    /// a closed edge meeting itself is the blend corner's Join or closed Turn (#2349).
    #[must_use]
    pub fn new(
        kind: FilletCornerKind,
        vertex: Option<VertexId>,
        solver_eus: Option<Vec<EdgeuseId>>,
        all_eus: Option<Vec<EdgeuseId>>,
        approx_tol_3d: f64,
        tangency_tol_radians: f64,
    ) -> Self {
        Self {
            kind,
            vertex,
            solver_eus,
            all_eus,
            vertices: Vec::new(),
            edges: Vec::new(),
            surfaces: Vec::new(),
            surface_faces: Vec::new(),
            bevel: false,
            blending: false,
            chamfer: false,
            // SmFilletDegenerateCorner: m_bDegenerate = TRUE
            degenerate: kind == FilletCornerKind::Degenerate,
            calc_as_const_rad: false,
            topology_adjusted: false,
            bevel_gap_patch: false,
            extended_surface_patch: true,
            set_back_dist: 0.0,
            ease_dist: 0.0,
            approx_tol_3d,
            tangency_tol_radians,
            status: FilStatus::Unprocessed,
            // SmFilletNx2Corner: m_bG1Case = FALSE until MakeCornerTopology
            g1_case: false,
            // SmFilletNx2Corner: m_bMitre = FALSE (the fork's, 9ba2b12)
            mitre: false,
            blend: None,
            swept: None,
            ball: None,
            chamfer_corner: None,
            chamfer_reach: Vec::new(),
            setback: None,
            mixed: None,
            support_ball: None,
            tight_corner: None,
            end_cap: None,
            runs_into_end_face: None,
            met_at: None,
            turned_back_arcs: [None, None],
            continued_foot: None,
            roll_over: false,
            split_at_notch: false,
            seam_short_of_rails: None,
            seam_cap: None,
            end_face: None,
            end_extension: None,
            end_face_mitre: None,
            pinch: false,
            join_tol_deg: 0.0,
        }
    }

    /// `SmFilletNx2Corner::IsMitre` (the fork's, WR-634, tangency-labs/smlib@9ba2b12):
    /// whether the two blends are mitred at the common face's concave corner.
    #[must_use]
    pub const fn is_mitre(&self) -> bool {
        self.mitre
    }

    /// `SmFilletNx2Corner::GetFilletedEdgeuses` (the fork's, WR-634,
    /// tangency-labs/smlib@9ba2b12): the corner's two filleted edge uses, outward from its
    /// vertex.
    ///
    /// # Errors
    ///
    /// Invalid input ([`BlendFailure::CornerInputInvalid`], at the corner's vertex): a
    /// caller builds the corner ([`FilletCorner::new`] takes its solver edge uses), so
    /// [`CornerInput::FilletedEdgeUsesNotGiven`] (`SM_ERR_NULL_POINTER`) without solver edge
    /// uses and [`CornerInput::FilletedEdgeUsesNotTwo`] (`SM_ERR`) unless there are exactly
    /// two.
    pub fn filleted_edgeuses(&self) -> Result<(EdgeuseId, EdgeuseId)> {
        const OP: &str = "blend::fillet_corner::p3::filleted_edgeuses";
        let at = self.vertex.map(EntityRef::Vertex);
        let kind = self.kind;
        let eus = self.solver_eus.as_ref().ok_or_else(|| {
            corner_input(
                OP,
                CornerInput::FilletedEdgeUsesNotGiven { kind },
                at,
                SM_ERR_NULL_POINTER,
            )
        })?;
        match eus.as_slice() {
            [first, second] => Ok((*first, *second)),
            _ => Err(corner_input(
                OP,
                CornerInput::FilletedEdgeUsesNotTwo {
                    kind,
                    given: eus.len(),
                },
                at,
                SM_ERR,
            )),
        }
    }

    /// `IsClosedJoin()` (virtual; the fork's 543d25a, WR-697): a blend corner's Join of
    /// one closed blended edge meeting itself. `FALSE` for every pinned corner.
    #[must_use]
    pub fn is_closed_join(&self) -> bool {
        self.blend
            .is_some_and(|blend| blend.is_closed_join(self.solver_eus.as_deref()))
    }

    /// Not the fork's (#2349): a blend corner's Turn of one closed blended edge meeting
    /// itself at an angle, Mitred ([`BlendCorner::is_closed_turn`]).
    ///
    /// [`BlendCorner::is_closed_turn`]: crate::blend::blend_corner::BlendCorner::is_closed_turn
    #[must_use]
    pub fn is_closed_turn(&self) -> bool {
        self.blend
            .is_some_and(|blend| blend.is_closed_turn(self.solver_eus.as_deref()))
    }

    /// One closed blended edge meeting itself: a closed Join or a closed Turn. Its blend
    /// is split in two at the corner, and the corner's edges hold both ends of it (where
    /// upstream tests `SM_FCR_N_x_1_CLOSED`, the fork its 1x1 corner's replacement,
    /// `IsClosedJoin`).
    #[must_use]
    pub fn meets_itself(&self) -> bool {
        self.is_closed_join() || self.is_closed_turn()
    }

    /// `IsEndOnEndFace()` (virtual; the fork's 53c47b8, WR-697): a blend corner's End on
    /// its end face(s). The fork asks it where pinned SMLib tests `SM_FCR_N_x_1`, so it
    /// holds for the pinned Nx1 corner too (the End on its end face is built by that
    /// corner's moved code, of its kind).
    #[must_use]
    pub fn is_end_on_end_face(&self) -> bool {
        match self.blend {
            Some(blend) => blend.is_end_on_end_face(),
            None => self.kind == FilletCornerKind::NByOne,
        }
    }

    /// `GetCornerType()`.
    #[must_use]
    pub const fn corner_type(&self) -> FilletCornerType {
        // the fork's SmBlendCorner::GetCornerType is SM_FCR_BLEND, which took over every
        // test of SM_FCR_N_x_2 one for one (74e9beb); the blend corner of any event is an
        // Nx2 corner by type here (WR-697). Not the chamfer event (WR-716, not the fork's):
        // it is closed by the convex NxN corner's topology, whose type it keeps, so the
        // executive's Nx2-only steps (the short rail squeeze, the Nx2 edge connectivity, a
        // mitred Turn's corner edges) do not take it for two blends meeting
        match self.blend {
            Some(blend) if !matches!(blend.event, BlendCornerEvent::Chamfer) => {
                FilletCornerType::NByTwo
            }
            _ => self.kind.corner_type(),
        }
    }

    /// Apply the native corner-patch predicate before lending the actual patch context.
    ///
    /// # Errors
    /// Those of the actual concrete patch operation when a patch is needed.
    pub fn calc_corner_geom_with<C>(
        &mut self,
        context: &mut C,
        create_patch: impl FnOnce(&mut Self, &mut C) -> Result<()>,
    ) -> Result<()> {
        let total_edges = self.edges.len();
        let fillet_edges = self.solver_eus.as_ref().map_or(0, Vec::len);

        // no work - Bevel corner or degenerate corner
        // (the fork's, WR-644: a bevel with a gap to fill on a side face's continuation,
        // `m_bBevelGapPatch`, builds the gap's patch)
        // Not upstream (SolidCraft #23136): two chamfers of opposite convexity meet in one
        // point only, their rails' crossing, so a bevel has no mitre there: their corner has
        // a face
        let mixed_chamfers = self.kind == FilletCornerKind::ThreeByTwoMixed && self.chamfer;
        let mitred = self.bevel && fillet_edges > 1 && !self.bevel_gap_patch && !mixed_chamfers;
        if mitred || total_edges < 3 {
            return Ok(());
        }

        // Otherwise, pass the call along to build a Corner->FilletSurface and store it in m_vSurfaces
        create_patch(self, context)
    }

    /// Dispatch topology adjustment using the caller's live derived-corner context.
    /// The inherited native base implementation needs no context and returns success.
    ///
    /// # Errors
    /// The selected concrete adjustment callback's errors.
    pub fn adjust_topology_with<C>(
        &mut self,
        context: &mut C,
        nx2: impl FnOnce(&mut Self, &mut C) -> Result<()>,
        nxn: impl FnOnce(&mut Self, &mut C) -> Result<()>,
    ) -> Result<()> {
        // the fork's SmBlendCorner::AdjustTopology: a Ball, a Setback, a Mixed corner, a Join,
        // an End or a Swept turn adjusts nothing (WR-697; 543d25a, 53c47b8); nor does the
        // chamfer event (WR-716: no patch to stretch)
        if self.blend.is_some_and(|blend| {
            blend.is_ball()
                || blend.is_setback()
                || blend.is_mixed()
                || blend.is_join()
                || blend.is_end()
                || blend.is_swept()
                || blend.is_chamfer()
                || blend.is_support_ball()
        }) {
            return Ok(());
        }
        // Not the fork's (#2349): a closed Turn's one rail crosses each side edge once, so
        // there is no gap at a side edge to adjust (the closed Nx1 corner it replaces
        // adjusted nothing either)
        if self.is_closed_turn() {
            return Ok(());
        }
        // Not the fork's: the Mitre turn that ends on its end face has each rail end at its
        // own side edge and its crease's end on the end face from its topology on, so no
        // rail end is split or moved
        if self.end_face_mitre.is_some() {
            return Ok(());
        }
        match self.kind {
            FilletCornerKind::NByTwo => nx2(self, context),
            FilletCornerKind::ConvexNByN | FilletCornerKind::ConcaveNByN => nxn(self, context),
            _ => Ok(()),
        }
    }
}

/// Whether the two blends of `solver_eus` at `vertex` continue each other (G1 within
/// `ang_tol_deg`) and run, each rail read on the face it rolled onto where its solver rolled
/// over (`FilletSolver::rolled_faces`), on the same two faces, one of them rolled. Other than
/// two blended edge uses: `false`.
///
/// # Errors
/// Those of the solver lookups, the rail and topology queries and the continuity test.
pub fn rolled_onto_one_pair<'s>(
    k: &Kernel,
    b: &Brep,
    vertex: VertexId,
    solver_eus: &[EdgeuseId],
    solver_of: &impl Fn(EdgeuseId) -> Result<&'s FilletSolver>,
    ang_tol_deg: f64,
) -> Result<bool> {
    let &[eu_a, eu_b] = solver_eus else {
        return Ok(false);
    };
    let mut pairs = [[None; 2]; 2];
    let mut rolled = false;
    for (pair, &eu) in pairs.iter_mut().zip([eu_a, eu_b].iter()) {
        let solver = solver_of(eu)?;
        // only the pieces of an edge split at a tangent seam meet so
        // (`FilletSolver::seam_split`); every other corner is classified as before
        if !solver.seam_split {
            return Ok(false);
        }
        for (rail, slot) in pair.iter_mut().enumerate() {
            let own = match solver.edgeuse(rail)? {
                Some(rail_eu) => eu1::face(b, rail_eu)?,
                None => None,
            };
            let onto = solver.rolled_faces.get(rail).copied().flatten();
            if onto.is_some() && solver.rolled_edges.get(rail).is_some_and(Option::is_none) {
                rolled = true;
                *slot = onto;
            } else {
                *slot = own;
            }
        }
        pair.sort();
    }
    let [first, second] = pairs;
    if !rolled || first != second || first.iter().any(Option::is_none) {
        return Ok(false);
    }
    let (Some(e1), Some(e2)) = (eu1::edge(b, eu_a)?, eu1::edge(b, eu_b)?) else {
        return Ok(false);
    };
    test_g1_continuity(k, b, vertex, e1, e2, ang_tol_deg)
}
