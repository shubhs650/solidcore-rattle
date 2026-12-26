// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::p1::*;
pub(crate) use ::solidcore_blend2::blend::fillet_executive::p1::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_executive::p3::ExecutionOptions;
use crate::blend::fillet_executive::p3::FilletExecutive;
pub(crate) use crate::blend::fillet_executive::supported::is_radius_supported;
pub(crate) use crate::blend::fillet_executive::supported::SUPPORTED_TOLERANCES;
use crate::blend::fillet_geom::p1::{FilStatus, FilletCornerType, FilletEdgeType, FilletErrorType};
use crate::blend::fillet_law::null_defect;
pub(crate) use crate::blend::fillet_law::{
    BSPLINE_FILLET_LAW_TYPE, FILLET_LAW_TYPE, LINEAR_FILLET_LAW_TYPE,
};
pub(crate) use crate::blend::fillet_standard_solver::p1::{FilletLaw, FilletLawKind};
#[cfg(feature = "test-support")]
use crate::blend::round_room::RoundRefusal;
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::error::blend::BlendFailure;
use crate::error::EntityRef;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionObject;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::Surface;
use crate::topology::brep::{p4 as brep_p4, p5 as brep_p5};
use crate::topology::edge as topo_edge;
use crate::topology::face::{p1 as face_p1, p2 as face_p2};
use crate::topology::{loopuse, vertex, Brep, EdgeId};

impl<O: ClassObject + SolutionObject + Ord + 'static> FilletExecutive<O> {
    /// `SmFilletExecutive(crContext, pTargetBrep)`: no fillet B-rep, empty lists and
    /// maps, the upstream switch defaults, the `SmMerge(crContext)` intersector
    /// (`SM_EFF_ZERO_SQ`, 30 degrees) ignoring tangency, and the error info pointing
    /// back at the executive.
    #[must_use]
    pub fn new(target: Option<O>, objects: ExecutiveObjects<O>) -> Self {
        let mut intersector =
            TopologyIntersector::new(None, None, EFF_ZERO_SQ, 30.0 * (PI / 180.0));
        intersector.ignore_tangency = true;
        Self {
            target,
            fillet: None,
            corners: Vec::new(),
            solvers: Vec::new(),
            topo_edges: Vec::new(),
            edge_attribute: Some(objects.edge_attribute),
            initialized: false,
            options: ExecutionOptions::default(),
            error: ErrorInfo::new(Some(objects.executive)),
            intersector,
            intersection_edges: Vec::new(),
            intersection_vertices: Vec::new(),
            law_sequence_edges: Vec::new(),
            pseudo_brep: Some(objects.pseudo_brep),
            surface_generators: Vec::new(),
            filleted_vertices: Vec::new(),
            vertex_corner_map: BTreeMap::new(),
            edgeuse_solver_map: BTreeMap::new(),
            self_intersection_handler: None,
            mark_corner_patches: false,
            cliff_overflow: false,
            end_runs: Vec::new(),
            continued_cliffs: BTreeMap::new(),
            open_ends: Vec::new(),
            overflow_first: false,
            classify_only: false,
            roll_over_pass: false,
            seam_split: false,
            concave_overflow_trim: true,
            keep_edges: false,
            split_ends_at_notches: false,
            tolerance_factor: 1.0,
            took_concave_overflow_trim: false,
            overflow_edges: Vec::new(),
            mitred_edges: Vec::new(),
            overflow_end_pairs: Vec::new(),
            fan_split_points: Vec::new(),
            earlier_pass_faces: Vec::new(),
            fit_radius: -1.0,
            fit_edge: None,
            fit_kind: super::p3::FitKind::Radius,
            fit_open_limit: -1.0,
            fit_setback: -1.0,
            rollover_adjusting: false,
            rail_retry: None,
            polygons_at_their_limit: false,
            polygons_near_their_limit: false,
        }
    }

    /// `AddFilletSurfaceGenerator(pFSG)`: the executive owns the generator from now on.
    pub fn add_fillet_surface_generator(&mut self, generator: O) {
        self.surface_generators.push(generator);
    }

    /// `RemoveFromTopoEdges(pTopoEdge)`: drop the first entry equal to `topo_edge`.
    pub fn remove_from_topo_edges(&mut self, topo_edge: Option<O>) {
        if let Some(index) = self.topo_edges.iter().position(|&e| e == topo_edge) {
            self.topo_edges.remove(index);
        }
    }

    /// `SetDoGlobalMerge`.
    pub fn set_do_global_merge(&mut self, value: bool) {
        self.options.global_merge = value;
    }

    /// `SetDoTrimming`.
    pub fn set_do_trimming(&mut self, value: bool) {
        self.options.trimming = value;
    }

    /// `SetMarkCornerPatches` (the fork's, tangency-labs/smlib `60af574`): before
    /// `DoFilleting`.
    pub fn set_mark_corner_patches(&mut self, value: bool) {
        self.mark_corner_patches = value;
    }

    /// `SetOverflowFirst` (the fork's, WR-634, tangency-labs/smlib@241f7ba): before
    /// `CreateFilletBrep`.
    pub fn set_overflow_first(&mut self, value: bool) {
        self.overflow_first = value;
    }

    /// `AddEarlierPassFace` (the fork's, tangency-labs/smlib@9822462, smlib#130): a face
    /// an earlier pass of the same blend made (the rounds that overflow go first).
    pub fn add_earlier_pass_face(&mut self, face: O) {
        self.earlier_pass_faces.push(face);
    }

    /// `IsEarlierPassFace` (the fork's, tangency-labs/smlib@9822462): whether `face` is
    /// one an earlier pass of the same blend made ([`Self::add_earlier_pass_face`]).
    pub fn is_earlier_pass_face(&self, face: &O) -> bool {
        self.earlier_pass_faces.contains(face)
    }

    /// `SetClassifyOnly` (the fork's, WR-634, tangency-labs/smlib@241f7ba): before
    /// `CreateFilletBrep`.
    pub fn set_classify_only(&mut self, value: bool) {
        self.classify_only = value;
    }

    /// Not upstream (#10876): the session is the blend corner's Roll-over's second pass
    /// ([`Self::roll_over_pass`]); before `CreateFilletBrep`.
    pub fn set_roll_over_pass(&mut self, value: bool) {
        self.roll_over_pass = value;
    }

    /// `GetOverflowEdges` (the fork's, WR-634, tangency-labs/smlib@241f7ba): the edges of
    /// the blends that overflow, when `CreateFilletBrep` stopped with
    /// `FilletErrorType::OverflowFirst`; empty otherwise.
    #[must_use]
    pub fn overflow_edges(&self) -> &[O] {
        &self.overflow_edges
    }

    /// `GetMitredEdges` (the fork's, WR-634, tangency-labs/smlib@9ba2b12): when
    /// `CreateFilletBrep` stopped with `FilletErrorType::OverflowFirst`, the edges of each
    /// two blends mitred at a face's concave corner, two by two; empty otherwise.
    #[must_use]
    pub fn mitred_edges(&self) -> &[O] {
        &self.mitred_edges
    }

    /// `SetSelfIntersectionHandler`.
    pub fn set_self_intersection_handler(&mut self, handler: Option<O>) {
        self.self_intersection_handler = handler;
    }

    /// `GetFilletCornerOfVertex(pVertex)`: the corner at `vertex`, `None` when there is
    /// none.
    ///
    /// # Errors
    /// A pending solver list is not a completed corner (native UB-209).
    pub fn fillet_corner_of_vertex(&self, vertex: O) -> Result<Option<O>> {
        match self.vertex_corner_map.get(&Some(vertex)) {
            None => Ok(None),
            Some(super::p3::VertexEntry::Corner(corner)) => Ok(Some(*corner)),
            Some(super::p3::VertexEntry::SolverEdgeuses(_)) => Err(SolidError::invalid_input(
                "blend::fillet_executive::p1::fillet_corner_of_vertex",
                "vertex still contains a pending solver list",
            )),
        }
    }

    /// `GetFilletSolverOfEdgeuse(pEdgeuse)`: the solver of `edgeuse`, `None` when there
    /// is none.
    #[must_use]
    pub fn fillet_solver_of_edgeuse(&self, edgeuse: O) -> Option<O> {
        self.edgeuse_solver_map.get(&edgeuse).copied()
    }

    /// Closure-backed form of [`FilletExecutive::fillet_solver_of_edge`].
    ///
    /// # Errors
    ///
    /// Those of `edgeuses_of`.
    pub fn fillet_solver_of_edge_with(
        &self,
        edge: O,
        mut edgeuses_of: impl FnMut(O) -> Result<Vec<O>>,
    ) -> Result<Option<O>> {
        Ok(edgeuses_of(edge)?
            .into_iter()
            .find_map(|eu| self.fillet_solver_of_edgeuse(eu)))
    }

    /// The body of [`FilletExecutive::note_fillet_error`] given the fillet edge's
    /// `GetName`, `GetFilletEdgeType()` and `GetStatus()`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a fillet edge type `GetName` writes no name for
    /// (upstream then prints an uninitialised buffer).
    pub fn note_fillet_edge(
        &mut self,
        code: FilletErrorType,
        fillet_edge: O,
        (name, edge_type, status): (Option<&'static str>, FilletEdgeType, FilStatus),
        comment: Option<&str>,
    ) -> Result<()> {
        let name = name.ok_or(SolidError::InvalidInput {
            operation: OP_NOTE,
            reason: "fillet edge type without a name (uninitialised name upstream)",
        })?;
        self.error.note_fillet_edge_error(
            code,
            status,
            edge_type,
            Some(fillet_edge),
            Some(name),
            comment,
        );
        Ok(())
    }

    /// `NoteFilletError(eErrorCode, eFilletStatus, pFilletedEdge, pTargetFace,
    /// pFilletEdge, pFilletSurface, cComment)`: [`ErrorInfo::note_merge_error`].
    #[allow(clippy::too_many_arguments)] // upstream's overload
    pub fn note_fillet_merge_error(
        &mut self,
        code: FilletErrorType,
        status: FilStatus,
        filleted_edge: Option<O>,
        target_face: Option<O>,
        fillet_edge: Option<O>,
        surface: Option<O>,
        comment: Option<&str>,
    ) {
        self.error.note_merge_error(
            code,
            status,
            filleted_edge,
            target_face,
            fillet_edge,
            surface,
            comment,
        );
    }

    /// `NoteFilletError(eErrorType, eCornerType, eFilletStat, sCornerName, ...)`:
    /// [`ErrorInfo::note_corner_error`].
    #[allow(clippy::too_many_arguments)] // upstream's overload
    pub fn note_fillet_corner_error(
        &mut self,
        code: FilletErrorType,
        corner_type: FilletCornerType,
        status: FilStatus,
        corner_name: Option<&str>,
        vertex: Option<O>,
        surfaces: [Option<O>; 2],
        fillet_vertices: [Option<O>; 2],
        comment: Option<&str>,
    ) {
        self.error.note_corner_error(
            code,
            corner_type,
            status,
            corner_name,
            vertex,
            surfaces,
            fillet_vertices,
            comment,
        );
    }

    /// `NoteFilletError(eErrorType, eFilletStat, pFilletedEdge, rapFilSurfs, ...)`:
    /// [`ErrorInfo::note_intersection_error`].
    #[allow(clippy::too_many_arguments)] // upstream's overload
    pub fn note_fillet_intersection_error(
        &mut self,
        code: FilletErrorType,
        status: FilStatus,
        filleted_edge: Option<O>,
        surfaces: &[Option<O>],
        curves: &[Option<O>],
        fillet_edges: &[Option<O>],
        location: Point3,
        comment: Option<&str>,
    ) {
        self.error.note_intersection_error(
            code,
            status,
            filleted_edge,
            surfaces,
            curves,
            fillet_edges,
            location,
            comment,
        );
    }
}

impl<O: ClassObject + SolutionObject + Ord + 'static> FilletExecutive<O> {
    /// `SmFilletExecutive::CreateFilletCorners`: create corners in the native
    /// filleted-vertex order using the owner's actual corner factory and store.
    ///
    /// `create` borrows the live executive and pending edge-use list. It returns
    /// the identity of the corner it allocated, or `None` for an unsupported
    /// corner. Successful corners replace pending entries; unsupported corners
    /// remain pending. The optional error info is assigned only after the loop.
    ///
    /// This keeps the original factory shape. An owner that can resolve a missing
    /// vertex's point uses [`Self::create_fillet_corners_recording_vertex_errors`].
    ///
    /// # Errors
    ///
    /// A missing pending entry is `SM_ERR_NULL_POINTER`, matching native `NER`.
    /// An already completed entry is `InvalidInput`: native would cast a corner
    /// to the pending edge-use array. Factory errors preserve completed prefixes
    /// and leave the optional error info untouched. Null vertices are passed to
    /// the owner, whose actual factory must reject the invalid topology.
    pub fn create_fillet_corners(
        &mut self,
        k: &Kernel,
        mut create: impl FnMut(&Kernel, &Self, Option<O>, &[O]) -> Result<Option<O>>,
        error_info: Option<&mut ErrorInfo<O>>,
    ) -> Result<()> {
        self.create_fillet_corners_recording_vertex_errors(
            k,
            |k, executive, vertex, pending| {
                Ok(match create(k, executive, vertex, pending)? {
                    Some(corner) => CornerCreation::Created(corner),
                    None => CornerCreation::Unsupported {
                        location: None,
                        cause: None,
                    },
                })
            },
            error_info,
        )
    }

    /// [`Self::create_fillet_corners`] with the vertex's point supplied on an
    /// unsupported corner, so the executive can retain the fields written by the fork's
    /// corrected vertex `NoteError` overload (WR-513, #1469).
    ///
    /// The pinned `CreateFilletCorners` records nothing for an unsupported corner. Here
    /// the executive records the vertex, its location, `SM_FIL_FAILURE`,
    /// `FilletErrorType::CornerUnsupported` and `"Corner case not implemented"` (the
    /// fork's note) and still keeps the pending entry: retaining the note does not change
    /// the operation's result or topology. A corner whose classification failed keeps that
    /// error with the note ([`ErrorInfo::unsupported_corner_cause`]; not the fork's).
    ///
    /// A [`CornerCreation::Refused`] corner (the fork's) is noted at its vertex with its own error and
    /// reason, no later unsupported corner's note replaces it, and the operation fails
    /// (`SM_ERR`) after the loop, once the error info is assigned (the fork's
    /// `bRefused` and `bMissingCorner`).
    ///
    /// # Errors
    ///
    /// Those of [`Self::create_fillet_corners`]; `SM_ERR` after a refused corner: the refusal
    /// of the corner last noted as data ([`SolidError::BlendRefused`]) where it has one, else
    /// [`BlendFailure::CornerRefused`].
    pub fn create_fillet_corners_recording_vertex_errors(
        &mut self,
        k: &Kernel,
        mut create: impl FnMut(&Kernel, &Self, Option<O>, &[O]) -> Result<CornerCreation<O>>,
        error_info: Option<&mut ErrorInfo<O>>,
    ) -> Result<()> {
        use crate::blend::fillet_executive::p3::VertexEntry;

        const OP: &str = "blend::fillet_executive::p1::FilletExecutive::create_fillet_corners";
        let mut refused = false;
        // the typed refusal of the corner last noted, whose note the error info keeps
        let mut typed = None;
        for &vertex in &self.filleted_vertices {
            let pending = match self.vertex_corner_map.get(&vertex) {
                Some(VertexEntry::SolverEdgeuses(edgeuses)) => edgeuses,
                Some(VertexEntry::Corner(_)) => {
                    return Err(SolidError::invalid_input(OP, "corner already created"));
                }
                None => return Err(null_defect(OP, NO_CORNER_ENTRY)),
            };
            match create(k, self, vertex, pending)? {
                CornerCreation::Created(corner) => {
                    self.corners.push(corner);
                    self.vertex_corner_map
                        .insert(vertex, VertexEntry::Corner(corner));
                }
                CornerCreation::Refused {
                    location,
                    error,
                    comment,
                    fit_edge,
                    fit,
                    refusal,
                } => {
                    // `note_vertex_error` notes nothing for a null vertex
                    if vertex.is_some() {
                        typed = refusal;
                    }
                    // NoteFitRadius(0.0, edge), or the size that builds where one does
                    if let Some(edge) = fit_edge {
                        let (size, kind) =
                            fit.unwrap_or((0.0, crate::blend::fillet_executive::FitKind::Radius));
                        self.fit_radius = size;
                        self.fit_edge = Some(edge);
                        self.fit_kind = kind;
                        self.fit_open_limit = -1.0;
                    }
                    self.error.note_vertex_error(
                        vertex,
                        location,
                        FilStatus::Failure,
                        error,
                        Some(&comment),
                    );
                    refused = true;
                }
                CornerCreation::Unsupported { location, cause } => {
                    // `note_vertex_error` notes nothing for a null vertex, so the note is
                    // made exactly when it was before; the null-vertex test only keeps the
                    // cause off an earlier vertex's note, which it does not explain
                    if !refused && vertex.is_some() {
                        self.error.note_vertex_error(
                            vertex,
                            location,
                            FilStatus::Failure,
                            FilletErrorType::CornerUnsupported,
                            Some("Corner case not implemented"),
                        );
                        self.error.corner_cause = cause;
                    }
                }
            }
        }
        if let Some(info) = error_info {
            info.assign(&self.error);
        }
        if refused {
            return Err(match typed {
                Some(refusal) => refusal.error(OP, crate::error::SM_ERR),
                None => SolidError::blend(OP, BlendFailure::CornerRefused),
            });
        }
        Ok(())
    }

    /// `SmFilletExecutive::SetBevelCorner`: makes the corner of `vertex` a bevel
    /// (`SetBevel(TRUE)`) through `set_bevel`, the owner's access to its corner
    /// objects.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` ([`SolidError::null_pointer`]) when `vertex` has no entry
    /// (`NER`); [`SolidError::InvalidInput`] when its entry is still the pending
    /// edge-use list (upstream casts the list to a corner); those of `set_bevel`.
    pub fn set_bevel_corner(
        &self,
        vertex: Option<O>,
        set_bevel: impl FnOnce(O) -> Result<()>,
    ) -> Result<()> {
        use crate::blend::fillet_executive::p3::VertexEntry;

        const OP: &str = "blend::fillet_executive::p1::FilletExecutive::set_bevel_corner";
        match self.vertex_corner_map.get(&vertex) {
            Some(VertexEntry::Corner(corner)) => set_bevel(*corner),
            Some(VertexEntry::SolverEdgeuses(_)) => Err(SolidError::invalid_input(
                OP,
                "no corner created for the vertex",
            )),
            None => Err(SolidError::blend(OP, BlendFailure::BevelVertexNotFilleted)),
        }
    }
}
