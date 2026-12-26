// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub(crate) mod insertion {
    pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::insertion::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::*;
    pub(crate) mod geometry {
        pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::insertion::geometry::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::geometry::*;
    }
}

use std::collections::{BTreeMap, BTreeSet};

use super::p1::CornerCreation;
use super::p1::ExecutiveObjects;
use super::p2::FilletParameters;
use super::p2::RunOn;
use super::p2::SolverSpec;
use super::p3::BandFit;
use super::p3::CornerView;
use super::p3::ErrorInfo;
use super::p3::FilletExecutive;
use super::p3::OpenEnd;
use super::p3::StitchAttempt;
use super::p3::VertexEntry;
use crate::blend::fillet_corner::p1::{EndRibDrop, LawIntervalSolvers};
use crate::blend::fillet_corner::p3::CornerFilletBrep;
use crate::blend::fillet_corner::p3::CornerPatchEnv;
use crate::blend::fillet_corner::p3::CornerSolverStore;
use crate::blend::fillet_corner::p3::ExecutiveErrorObject;
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_corner::p3::MIXED_CORNER_OF_FOUR_EDGES;
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletBrep, FilletCornerId, FilletCornerType, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p3::SplitCorners;
use crate::blend::fillet_geom::p4::rail_crossing_nearest;
use crate::blend::fillet_geom::p5::FilletEdgeContext;
use crate::blend::fillet_section::section::OperationScope;
use crate::blend::fillet_solver::curve_blend_sih::MakeCurveBlendSih;
use crate::blend::fillet_solver::p1::{
    FilletSolver, FilletSolverOps, FilletSurfaceGenerator, MakeSurfaceBlendSih,
};
use crate::blend::fillet_solver::p4::FilletGeometryContext;
use crate::blend::fillet_standard_solver::p1::{
    constant_radius_from_edgeuse, ConstantDistanceFs, ConstantRadiusFs, FilletLaw,
    FilletSolverType, FilletSurfaceGeneratorType, SurfaceSurfaceFs, VariableRadiusFs,
};
use crate::curve::curve_cache::CurveCache;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeHandle, AttributeStore, Behavior};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::heal::stitch::p1::{
    select_topology_to_keep, DefaultStitchCallback, KeepChoice, StitchCallback,
};
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::surface::surface::Surface;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub mod ball_regular;
pub mod classification;
pub mod cliff_overflow;
pub mod support_plan;
pub(crate) use trim_at_creases::straight_seam;
pub(crate) use original_trim::{OriginalSurfaceDeletion, OriginalSurfaceSelection};

pub(crate) use crate::blend::fillet_classification::FilletBody;
use crate::error::{TargetEdge, TargetFace, TargetVertex};

/// An owned concrete solver, including its one authoritative mutable base.
#[derive(Debug)]
pub enum SolverObject {
    /// `SmConstantRadiusFS` / its assisted implementation.
    ConstantRadius(Box<ConstantRadiusFs>),
    /// `SmConstantDistanceFS`.
    ConstantDistance(Box<ConstantDistanceFs>),
    /// `SmVariableRadiusFS`, retaining its actual radius law.
    VariableRadius(Box<VariableRadiusFs>),
    /// `SmSurfaceSurfaceFS`.
    SurfaceSurface(Box<SurfaceSurfaceFs>),
}

impl SolverObject {
    /// Borrow the base of this actual concrete solver.
    #[must_use]
    pub fn base(&self) -> &FilletSolver {
        match self {
            Self::ConstantRadius(solver) => &solver.solver,
            Self::ConstantDistance(solver) => &solver.solver,
            Self::VariableRadius(solver) => &solver.curve_based.solver,
            Self::SurfaceSurface(solver) => &solver.base.solver,
        }
    }

    /// `GetSolverType` of this actual concrete solver (the derived class's override).
    ///
    /// # Errors
    /// Those of the concrete solver's [`FilletSolverOps::solver_type`].
    pub fn solver_type(&self) -> Result<FilletSolverType> {
        match self {
            Self::ConstantRadius(solver) => FilletSolverOps::solver_type(solver.as_ref()),
            Self::ConstantDistance(solver) => FilletSolverOps::solver_type(solver.as_ref()),
            Self::VariableRadius(solver) => FilletSolverOps::solver_type(solver.as_ref()),
            Self::SurfaceSurface(solver) => FilletSolverOps::solver_type(solver.as_ref()),
        }
    }

    /// Not upstream (#15906): the fixed offset distances of a constant-radius solver's two
    /// surfaces ([`ConstantRadiusFs::oriented_offsets`]); `None` for a solver whose offsets
    /// change along the blend (constant distance: its offset is solved at each section;
    /// variable radius: its law's).
    ///
    /// # Errors
    /// Those of [`ConstantRadiusFs::oriented_offsets`].
    pub fn constant_offsets(&self) -> Result<Option<[f64; 2]>> {
        match self {
            Self::ConstantRadius(solver) => Ok(Some(solver.oriented_offsets()?)),
            Self::SurfaceSurface(solver) => Ok(Some(solver.base.oriented_offsets()?)),
            Self::ConstantDistance(_) | Self::VariableRadius(_) => Ok(None),
        }
    }

    /// Borrow the same base for a native member write.
    pub fn base_mut(&mut self) -> &mut FilletSolver {
        match self {
            Self::ConstantRadius(solver) => &mut solver.solver,
            Self::ConstantDistance(solver) => &mut solver.solver,
            Self::VariableRadius(solver) => &mut solver.curve_based.solver,
            Self::SurfaceSurface(solver) => &mut solver.base.solver,
        }
    }
}

/// The retained solvers of every fillet geometry at pseudo vertex `fv`, with their
/// actual identities, for the corner-vertex calculators.
impl LawIntervalSolvers for Option<SolverObject> {
    fn variable_radius_mut(
        solvers: &mut [Self],
        id: FilletSolverId,
    ) -> Result<Option<&mut VariableRadiusFs>> {
        let solver = solvers
            .get_mut(id.0 as usize)
            .and_then(Option::as_mut)
            .ok_or_else(|| invalid("fillet geometry solver is not live"))?;
        // pThisFS->OffsetRadiiCanChange() (FALSE for SmConstantRadiusFS), then the
        // SM_CAST_PTR(SmVariableRadiusFS, pThisFS) that only a variable-radius solver passes.
        match solver {
            SolverObject::VariableRadius(vrfs) => {
                if !vrfs.offset_radii_can_change()? {
                    return Ok(None);
                }
                Ok(Some(vrfs))
            }
            _ => Ok(None),
        }
    }
}

/// The fork's Setback noting why it refused at its vertex (`SetBackNotBuilt`, its
/// `NoteError(m_cpVertex, SM_FIL_FAILURE, ..)`), and the setback that builds
/// (`NoteFitSetBack`) where it names one.
pub fn note_setback_refusal(
    executive: &mut FilletExecutive<FilletObject>,
    target: &Brep,
    vertex: Option<VertexId>,
    refusal: &crate::blend::blend_corner::setback::SetbackRefusal,
) {
    if let Some(fit) = refusal.fit_setback {
        executive.fit_setback = fit;
    }
    let location = vertex.and_then(|v| crate::topology::vertex::point(target, v).ok());
    executive.error.note_vertex_error(
        vertex.map(|v| FilletObject::Topology(FilletBody::Target, EntityRef::Vertex(v))),
        location,
        crate::blend::fillet_geom::p1::FilStatus::Failure,
        refusal.error,
        Some(&refusal.comment),
    );
}

/// Notes at its vertex why the Mitre turn that ends on its end face is refused at `step`
/// ([`crate::blend::blend_corner::end_face_mitre`]): a corner not supported, in the step's
/// words, so the executive keeps that reason over its own note of the stage that failed.
pub fn note_end_face_mitre_refusal(
    executive: &mut FilletExecutive<FilletObject>,
    target: &Brep,
    vertex: Option<VertexId>,
    step: crate::error::blend::CornerStep,
) {
    let location = vertex.and_then(|v| crate::topology::vertex::point(target, v).ok());
    executive.error.note_vertex_error(
        vertex.map(|v| FilletObject::Topology(FilletBody::Target, EntityRef::Vertex(v))),
        location,
        crate::blend::fillet_geom::p1::FilStatus::Failure,
        crate::blend::fillet_geom::p1::FilletErrorType::CornerUnsupported,
        Some(step.what()),
    );
}

/// Not the fork's (#3465): the failure `error` of End `failed`'s edges, where it is no refusal
/// already and a rail of the End runs past the end of its side edge onto the face its end face
/// runs on into tangentially ([`end_face_runs_on_past_a_side_edge`]), as the refusal of a
/// contact line leaving the face it runs along (`RailLeavesFace`), noted at the End's vertex
/// with no size: the End's rib on its end face alone cannot close the blend there, and an end
/// across both faces is not built yet. A smaller blend whose rails end on the side edges
/// builds. `error` as it is otherwise, or where the test fails.
///
/// [`end_face_runs_on_past_a_side_edge`]: crate::blend::blend_corner::end::end_face_runs_on_past_a_side_edge
///
/// # Errors
/// [`SolidError::Unported`] and a cancellation from the test.
pub fn end_running_on_past_end_face(
    k: &Kernel,
    target: &mut Brep,
    corners: &[FilletCorner],
    failed: usize,
    executive: &mut FilletExecutive<FilletObject>,
    error: SolidError,
) -> Result<SolidError> {
    use crate::blend::blend_corner::end::{
        end_face_runs_on_past_a_side_edge, END_RUNS_ON_PAST_END_FACE,
    };
    use crate::blend::fillet_executive::NoRoomReason;
    if matches!(
        error.blend_failure(),
        Some(crate::error::blend::BlendFailure::NoRoom(_))
    ) {
        return Ok(error);
    }
    let Some(corner) = corners.get(failed) else {
        return Ok(error);
    };
    match end_face_runs_on_past_a_side_edge(k, target, corner) {
        Ok(true) => {}
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Ok(false) | Err(_) => return Ok(error),
    }
    let vertex = corner.filleted_vertex();
    let location = match vertex {
        Some(v) => crate::topology::vertex::point(target, v).ok(),
        None => None,
    };
    executive.error.note_vertex_error(
        vertex.map(|v| FilletObject::Topology(FilletBody::Target, EntityRef::Vertex(v))),
        location,
        crate::blend::fillet_geom::p1::FilStatus::Failure,
        crate::blend::fillet_geom::p1::FilletErrorType::NoRoom,
        Some(END_RUNS_ON_PAST_END_FACE),
    );
    executive.error.no_room = Some(NoRoomReason::RailLeavesFace);
    let mut failure = crate::error::Failure::new(
        error.operation(),
        crate::error::blend::BlendFailure::NoRoom(NoRoomReason::RailLeavesFace),
    );
    if let Some(v) = vertex {
        failure = failure.at(EntityRef::Vertex(v));
    }
    Ok(failure.caused_by(error).into_error())
}

/// The live executive's `GetFilletCornerOfVertex` (`m_vVertexCornerMap`) and corner
/// table, with the running corner (out of its slot) when one is, as
/// [`SplitCorners`].
pub struct SessionSplitCorners<'a> {
    pub(super) executive: &'a FilletExecutive<FilletObject>,
    pub(super) corners: &'a mut [FilletCorner],
    pub(super) this: Option<(FilletCornerId, &'a mut FilletCorner)>,
    /// The session's extended surfaces, as [`SessionRollOver`] holds them.
    pub(super) extended: Option<&'a crate::blend::fillet_corner::p3::FilletExecutiveData>,
}

/// `GetFilletCornerOfVertex(vertex)` of the live executive (`None`: `NULL`).
pub fn session_corner_of_vertex(
    executive: &FilletExecutive<FilletObject>,
    vertex: VertexId,
) -> Option<FilletCornerId> {
    let key = Some(FilletObject::Topology(
        FilletBody::Target,
        EntityRef::Vertex(vertex),
    ));
    match executive.vertex_corner_map.get(&key) {
        Some(VertexEntry::Corner(FilletObject::Corner(id))) => Some(*id),
        _ => None,
    }
}

impl SplitCorners for SessionSplitCorners<'_> {
    fn corner_of_vertex(&self, vertex: VertexId) -> Option<FilletCornerId> {
        session_corner_of_vertex(self.executive, vertex)
    }
    fn lookup(&self) -> CornerLookup<'_> {
        CornerLookup {
            table: Some(&*self.corners),
            this: self.this.as_ref().map(|(id, c)| (Some(*id), &**c)),
            // only the extended surfaces: the corners are the table's
            exec: self.extended,
        }
    }
    fn corner_mut(&mut self, id: FilletCornerId) -> Result<&mut FilletCorner> {
        if let Some((this_id, this)) = self.this.as_mut() {
            if *this_id == id {
                return Ok(this);
            }
        }
        self.corners
            .get_mut(id.0 as usize)
            .ok_or_else(|| null_defect(OP, CORNER_OF_ITS_ID))
    }
}

pub struct SessionGeometryContext<'a> {
    pub current: FilletSolverId,
    pub before: &'a [Option<SolverObject>],
    pub after: &'a [Option<SolverObject>],
    pub executive: &'a FilletExecutive<FilletObject>,
    pub corners: &'a mut [FilletCorner],
}

impl crate::blend::fillet_solver::p1::ExtensionCorners for SessionGeometryContext<'_> {
    fn corner_of(&self, vertex: Option<VertexId>) -> Result<&FilletCorner> {
        self.corner(vertex)
    }
}

impl SplitCorners for SessionGeometryContext<'_> {
    fn corner_of_vertex(&self, vertex: VertexId) -> Option<FilletCornerId> {
        session_corner_of_vertex(self.executive, vertex)
    }
    fn lookup(&self) -> CornerLookup<'_> {
        CornerLookup::table(self.corners)
    }
    fn corner_mut(&mut self, id: FilletCornerId) -> Result<&mut FilletCorner> {
        self.corners
            .get_mut(id.0 as usize)
            .ok_or_else(|| null_defect(OP, CORNER_OF_ITS_ID))
    }
}

impl SessionGeometryContext<'_> {
    fn corner(&self, vertex: Option<VertexId>) -> Result<&FilletCorner> {
        let key =
            vertex.map(|id| FilletObject::Topology(FilletBody::Target, EntityRef::Vertex(id)));
        let Some(VertexEntry::Corner(FilletObject::Corner(id))) =
            self.executive.vertex_corner_map.get(&key)
        else {
            // upstream dereferences the NULL corner
            return Err(SolidError::blend(
                OP,
                crate::error::blend::BlendFailure::FilletVertexWithoutCorner,
            ));
        };
        self.corners
            .get(id.0 as usize)
            .ok_or_else(|| invalid("corner is not live in this session"))
    }
}

impl FilletGeometryContext for SessionGeometryContext<'_> {
    fn set_extension_flags(
        &self,
        solver: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &Brep,
    ) -> Result<()> {
        // the virtual SetExtensionFlags (SmVariableRadiusFS extends its edge curve)
        solver.set_extension_flags(k, target, self)
    }

    fn solver<'s>(
        &'s self,
        id: FilletSolverId,
        current: &'s FilletSolver,
    ) -> Result<&'s FilletSolver> {
        if id == self.current {
            return Ok(current);
        }
        let index = id.0 as usize;
        let slot = if index < self.current.0 as usize {
            self.before.get(index)
        } else {
            (self.current.0 as usize)
                .checked_add(1)
                .and_then(|first| index.checked_sub(first))
                .and_then(|index| self.after.get(index))
        };
        slot.and_then(Option::as_ref)
            .map(SolverObject::base)
            .ok_or_else(|| invalid("peer solver is not live in this session"))
    }

    fn corners(&self) -> CornerLookup<'_> {
        CornerLookup::table(self.corners)
    }

    fn split_corners(&mut self) -> &mut dyn SplitCorners {
        self
    }
}

/// A corner's face-error note (`FILEXEC_CORNER_ERR`).
pub type CornerNote<'n> = &'n mut dyn FnMut(&FilletCorner);

/// The live rollover context: the retained classification context over the corner
/// table, and the executive's corners as `ProcessRollOver`'s `TopologySplit` changes
/// them.
pub struct SessionRollOver<'a> {
    pub corners: &'a mut [FilletCorner],
    pub executive: &'a FilletExecutive<FilletObject>,
    /// Not upstream (#29742): the session's extended surfaces of the original faces, for the
    /// corners the rollover's recovery reads (an End's rail end found again on its end
    /// face's surface continued past its side edge); `None` where no corner is read.
    pub extended: Option<&'a crate::blend::fillet_corner::p3::FilletExecutiveData>,
}

impl SessionRollOver<'_> {
    fn classification(&self) -> classification::Context<'_> {
        classification::Context {
            corners: self.corners,
        }
    }
}

impl crate::blend::fillet_solver::p5::RailClassificationContext for SessionRollOver<'_> {
    fn rail_curve(&self, edge: EdgeId) -> crate::blend::fillet_classification::FilletClassObject {
        self.classification().rail_curve(edge)
    }
    fn rail_mate_uv_curve(
        &self,
        pseudo: &Brep,
        mate: EdgeuseId,
    ) -> Option<crate::blend::fillet_classification::FilletClassObject> {
        self.classification().rail_mate_uv_curve(pseudo, mate)
    }
    fn classify(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        pseudo: &Brep,
        face: FaceId,
        class: &mut crate::intersect::curve_class::p1::CurveClassification<
            crate::blend::fillet_classification::FilletClassObject,
        >,
    ) -> Result<()> {
        self.classification()
            .classify(k, target, pseudo, face, class)
    }
    fn trims_concave_overflow(&self) -> bool {
        self.executive.concave_overflow_trim
    }
    fn continued_cliff(&self, vertex: VertexId, edge: EdgeId) -> Option<FaceId> {
        use crate::blend::blend_corner::BlendCornerEvent;
        let corner = session_corner_of_vertex(self.executive, vertex)?;
        match self.corners.get(corner.0 as usize)?.blend?.event {
            BlendCornerEvent::CliffJoin { rim, cliff } => rim
                .iter()
                .position(|r| *r == edge)
                .and_then(|i| cliff.get(i).copied()),
            _ => None,
        }
    }

    fn corner_type(&self, corner: FilletCornerId) -> Result<FilletCornerType> {
        self.classification().corner_type(corner)
    }
    fn corner_blend_tests(&self, corner: FilletCornerId) -> Result<(bool, bool)> {
        self.classification().corner_blend_tests(corner)
    }
    fn corner_of_vertex(&self, vertex: VertexId) -> Result<Option<FilletCornerId>> {
        Ok(session_corner_of_vertex(self.executive, vertex))
    }
    #[allow(clippy::too_many_arguments)]
    fn classify_free_curve(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        pseudo: &Brep,
        face: FaceId,
        curve: &crate::curve::curve::Curve,
        interval: crate::geom::extent1d::Extent1d,
        uv_curve: Option<&crate::curve::curve::Curve>,
        zone_tol_3d: f64,
    ) -> Result<
        Vec<
            crate::intersect::curve_class::p1::CurveInterval<
                crate::blend::fillet_classification::FilletClassObject,
            >,
        >,
    > {
        self.classification().classify_free_curve(
            k,
            target,
            pseudo,
            face,
            curve,
            interval,
            uv_curve,
            zone_tol_3d,
        )
    }
    fn corners(&self) -> CornerLookup<'_> {
        CornerLookup::table(self.corners)
    }
    fn with_split_corners(
        &mut self,
        f: &mut dyn FnMut(&mut dyn SplitCorners) -> Result<()>,
    ) -> Result<()> {
        f(&mut SessionSplitCorners {
            executive: self.executive,
            corners: self.corners,
            this: None,
            extended: self.extended,
        })
    }
}
