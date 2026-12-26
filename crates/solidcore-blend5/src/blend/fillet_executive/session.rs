// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub(crate) mod insertion {
    pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::insertion::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::insertion::*;
    pub(crate) mod corner {
        pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::corner::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::insertion::corner::*;
    }
    pub(crate) mod geometry {
        pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::insertion::geometry::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::geometry::*;
    }
    pub(crate) mod live {
        pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::live::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::insertion::live::*;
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
use crate::blend::fillet_corner::p3::{
    CornerFilletBrep, CornerPatchEnv, CornerSolverStore, ExecutiveErrorObject, FilletCorner,
    FilletCornerKind, Nx2AdjustContext, MIXED_CORNER_OF_FOUR_EDGES,
};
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

pub(crate) mod ball_regular {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::ball_regular::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::ball_regular::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::ball_regular::*;
}
pub mod band_cuts;
pub(crate) mod classification {
    pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::classification::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::classification::*;
}
pub(crate) mod cliff_overflow {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::cliff_overflow::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::cliff_overflow::*;
}
pub mod corner_marks;
pub mod edge_refusals;
pub mod end_rib_knees;
pub mod finish;
pub mod fit_size;
pub mod keep_features;
pub mod law_corners;
pub mod original_merge;
pub mod outline_rims;
pub mod piecewise;
pub mod planar_bands;
pub(crate) mod support_plan {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::support_plan::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::support_plan::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::support_plan::*;
}
pub mod surface;
pub(crate) mod tangent_rollover {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::tangent_rollover::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::tangent_rollover::*;
}
pub(crate) mod trace_reach {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::trace_reach::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::trace_reach::*;
}
pub(crate) use trim_at_creases::straight_seam;
pub mod two_offsets;
pub(crate) use original_trim::{OriginalSurfaceDeletion, OriginalSurfaceSelection};

pub(crate) use crate::blend::fillet_classification::FilletBody;
use crate::error::{TargetEdge, TargetFace, TargetVertex};

/// The retained virtual operations of a concrete solver.
pub fn live_solver_ops(solver: &mut SolverObject) -> &mut dyn FilletSolverOps {
    match solver {
        SolverObject::ConstantRadius(solver) => solver.as_mut(),
        SolverObject::VariableRadius(solver) => solver.as_mut(),
        SolverObject::ConstantDistance(solver) => solver.as_mut(),
        SolverObject::SurfaceSurface(solver) => solver.as_mut(),
    }
}

/// The session's solver slots, and the executive's edge-use map where it is at hand, as
/// the blend corner's Swept turn reads them (WR-697).
pub struct SweptSessionSolvers<'s> {
    pub solvers: &'s [Option<SolverObject>],
    pub executive: Option<&'s FilletExecutive<FilletObject>>,
}

impl SweptSessionSolvers<'_> {
    pub fn live(&self, eu: EdgeuseId) -> Result<&SolverObject> {
        let object = FilletObject::Topology(FilletBody::Target, EntityRef::Edgeuse(eu));
        let Some(FilletObject::Solver(id)) = self
            .executive
            .and_then(|executive| executive.fillet_solver_of_edgeuse(object))
        else {
            return Err(null_defect(
                "SmBlendCorner::Classify",
                SOLVER_OF_BLENDED_EDGEUSE,
            ));
        };
        self.solvers
            .get(id.0 as usize)
            .and_then(Option::as_ref)
            .ok_or_else(|| invalid("swept turn solver is not live"))
    }
}

impl crate::blend::blend_corner::swept::SweptSolvers for SweptSessionSolvers<'_> {
    fn solver_of_edgeuse(&self, eu: EdgeuseId) -> Result<&FilletSolver> {
        Ok(self.live(eu)?.base())
    }
    fn offset_radii_can_change(&self, eu: EdgeuseId) -> Result<bool> {
        match self.live(eu)? {
            SolverObject::ConstantRadius(s) => FilletSolverOps::offset_radii_can_change(&**s),
            SolverObject::VariableRadius(s) => FilletSolverOps::offset_radii_can_change(&**s),
            SolverObject::ConstantDistance(s) => FilletSolverOps::offset_radii_can_change(&**s),
            SolverObject::SurfaceSurface(s) => FilletSolverOps::offset_radii_can_change(&**s),
        }
    }
    fn solver(&self, id: FilletSolverId) -> Result<&FilletSolver> {
        self.solvers
            .get(id.0 as usize)
            .and_then(Option::as_ref)
            .map(SolverObject::base)
            .ok_or_else(|| invalid("swept turn solver is not live"))
    }
    fn constant_offsets(&self, id: FilletSolverId) -> Result<Option<[f64; 2]>> {
        self.solvers
            .get(id.0 as usize)
            .and_then(Option::as_ref)
            .ok_or_else(|| invalid("swept turn solver is not live"))?
            .constant_offsets()
    }
}

impl SweptSessionSolvers<'_> {
    fn slot(&self, id: FilletSolverId) -> Result<&SolverObject> {
        self.solvers
            .get(id.0 as usize)
            .and_then(Option::as_ref)
            .ok_or_else(|| invalid("ball solver is not live"))
    }
}

impl crate::blend::blend_corner::ball::BallSolvers for SweptSessionSolvers<'_> {
    fn solver_of_edgeuse(&self, eu: EdgeuseId) -> Result<Option<FilletSolverId>> {
        let executive = self
            .executive
            .ok_or_else(|| invalid("ball solver lookup without the executive"))?;
        let object = FilletObject::Topology(FilletBody::Target, EntityRef::Edgeuse(eu));
        match executive.fillet_solver_of_edgeuse(object) {
            Some(FilletObject::Solver(id)) => Ok(Some(id)),
            None => Ok(None),
            Some(_) => Err(invalid("edge use does not name an actual solver")),
        }
    }
    fn solver(&self, id: FilletSolverId) -> Result<&FilletSolver> {
        Ok(self.slot(id)?.base())
    }
    fn solver_type(&self, id: FilletSolverId) -> Result<FilletSolverType> {
        self.slot(id)?.solver_type()
    }
    fn offset_radii_can_change(&self, id: FilletSolverId) -> Result<bool> {
        match self.slot(id)? {
            SolverObject::ConstantRadius(s) => FilletSolverOps::offset_radii_can_change(&**s),
            SolverObject::VariableRadius(s) => FilletSolverOps::offset_radii_can_change(&**s),
            SolverObject::ConstantDistance(s) => FilletSolverOps::offset_radii_can_change(&**s),
            SolverObject::SurfaceSurface(s) => FilletSolverOps::offset_radii_can_change(&**s),
        }
    }
}

/// The live objects a Setback's fill reaches: the solvers as [`SweptSessionSolvers`] reads
/// them, and (to grow its setbacks beside curved faces, solidcore#2343) the concrete solvers'
/// `CalcSetBackVert` of its setback vertices.
pub struct SetbackSessionSolvers<'s> {
    pub solvers: &'s mut [Option<SolverObject>],
    pub executive: &'s FilletExecutive<FilletObject>,
    pub corner: FilletCornerId,
}

impl SetbackSessionSolvers<'_> {
    fn lookup(&self) -> SweptSessionSolvers<'_> {
        SweptSessionSolvers {
            solvers: &*self.solvers,
            executive: Some(self.executive),
        }
    }
}

impl crate::blend::blend_corner::ball::BallSolvers for SetbackSessionSolvers<'_> {
    fn solver_of_edgeuse(&self, eu: EdgeuseId) -> Result<Option<FilletSolverId>> {
        crate::blend::blend_corner::ball::BallSolvers::solver_of_edgeuse(&self.lookup(), eu)
    }
    fn solver(&self, id: FilletSolverId) -> Result<&FilletSolver> {
        self.solvers
            .get(id.0 as usize)
            .and_then(Option::as_ref)
            .map(SolverObject::base)
            .ok_or_else(|| invalid("setback solver is not live"))
    }
    fn solver_type(&self, id: FilletSolverId) -> Result<FilletSolverType> {
        crate::blend::blend_corner::ball::BallSolvers::solver_type(&self.lookup(), id)
    }
    fn offset_radii_can_change(&self, id: FilletSolverId) -> Result<bool> {
        crate::blend::blend_corner::ball::BallSolvers::offset_radii_can_change(&self.lookup(), id)
    }
}

impl crate::blend::blend_corner::setback::SetbackSolvers for SetbackSessionSolvers<'_> {
    fn calc_set_back_vert(
        &mut self,
        k: &Kernel,
        target: &Brep,
        pseudo: &mut FilletBrep,
        corner: &FilletCorner,
        fv: VertexId,
    ) -> Result<()> {
        let live = live_vertex_solvers(pseudo, self.solvers, fv)?;
        pseudo.calc_set_back_vert_with_live_solvers(
            k,
            fv,
            CornerLookup {
                this: Some((Some(self.corner), corner)),
                ..CornerLookup::default()
            },
            live,
            target,
        )
    }
}

impl crate::blend::blend_corner::chamfer::ChamferSolvers for SweptSessionSolvers<'_> {
    fn chamfer_solver(
        &self,
        b: &Brep,
        eu: EdgeuseId,
    ) -> Result<
        Option<(
            &FilletSolver,
            Option<crate::blend::blend_corner::chamfer::ChamferSizeKind>,
        )>,
    > {
        use crate::blend::blend_corner::chamfer::ChamferSizeKind;
        let executive = self
            .executive
            .ok_or_else(|| invalid("chamfer solver lookup without the executive"))?;
        let of = |eu: EdgeuseId| {
            let object = FilletObject::Topology(FilletBody::Target, EntityRef::Edgeuse(eu));
            match executive.fillet_solver_of_edgeuse(object) {
                Some(FilletObject::Solver(id)) => Some(id),
                _ => None,
            }
        };
        let id = match of(eu) {
            Some(id) => Some(id),
            None => crate::topology::edgeuse::p1::mate(b, eu)?.and_then(of),
        };
        let Some(id) = id else {
            return Ok(None);
        };
        let slot = self
            .solvers
            .get(id.0 as usize)
            .and_then(Option::as_ref)
            .ok_or_else(|| invalid("chamfer solver is not live"))?;
        let size = match slot {
            SolverObject::ConstantRadius(s) if !FilletSolverOps::offset_radii_can_change(&**s)? => {
                Some(ChamferSizeKind::Offsets)
            }
            SolverObject::ConstantDistance(s) if s.solver.station_setbacks().is_none() => {
                Some(ChamferSizeKind::Chord(s.distance()))
            }
            _ => None,
        };
        Ok(Some((slot.base(), size)))
    }
}

/// The session's solver slots as the corner-patch builders' solver store.
pub struct SessionSolvers<'s>(pub &'s [Option<SolverObject>]);

impl CornerSolverStore for SessionSolvers<'_> {
    fn get(&self, index: usize) -> Option<&FilletSolver> {
        self.0
            .get(index)
            .and_then(Option::as_ref)
            .map(SolverObject::base)
    }
    fn len(&self) -> usize {
        self.0.len()
    }
    fn solver_type(&self, index: usize) -> Option<Result<FilletSolverType>> {
        self.0
            .get(index)
            .and_then(Option::as_ref)
            .map(SolverObject::solver_type)
    }
}

/// `SmFilletVertex::CalcCornerVertGeom` over the live session's objects: dispatches an
/// unprocessed corner vertex to its calculator by type. `depth` counts the mate
/// vertices whose main vertex is being computed (bounded by
/// [`crate::blend::fillet_geom::p3::MAX_MATE_DEPTH`]).
#[allow(clippy::too_many_arguments)] // the session's borrowed object stores
fn live_corner_vert_geom(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &mut FilletBrep,
    solvers: &mut [Option<SolverObject>],
    corners: &[FilletCorner],
    extended_surfaces: &BTreeMap<FaceId, Surface>,
    fv: VertexId,
    depth: usize,
) -> Result<()> {
    let vertex = pseudo.fillet_vertex(fv)?;
    if vertex.is_processed() {
        return Ok(());
    }
    match vertex.fillet_vertex_type() {
        FilletVertexType::OnVertex => pseudo.calc_vert_on_vert(fv, target),
        FilletVertexType::RailXEdgeuse => {
            let live = live_vertex_solvers(pseudo, solvers, fv)?;
            pseudo.calc_rail_int_edgeuse_with_live_solvers(
                k,
                fv,
                None,
                CornerLookup::table(corners),
                live,
                target,
            )
        }
        FilletVertexType::RailXRail => {
            let live = live_vertex_solvers(pseudo, solvers, fv)?;
            pseudo.calc_rail_int_rail_with_solver_ops(
                k,
                fv,
                CornerLookup::table(corners),
                live,
                target,
            )
        }
        FilletVertexType::FilletXFillet => pseudo.calc_fillet_int_fillet_with_context(
            k,
            fv,
            CornerLookup::table(corners),
            &SessionEdgeLookup {
                solvers,
                extended_surfaces,
            },
            target,
        ),
        FilletVertexType::RailXExtendedEdgeuse => pseudo
            .calc_rail_int_extended_edgeuse_with_context(
                k,
                fv,
                CornerLookup::table(corners),
                &SessionEdgeLookup {
                    solvers,
                    extended_surfaces,
                },
                target,
            ),
        FilletVertexType::FilletX2Fillets => pseudo.calc_fillet_int_2_fillets_with_context(
            k,
            fv,
            CornerLookup::table(corners),
            &SessionEdgeLookup {
                solvers,
                extended_surfaces,
            },
            target,
        ),
        FilletVertexType::Mate => pseudo.calc_mate_geom_with(
            k,
            fv,
            target,
            solvers,
            depth,
            |pseudo, target, solvers, main| {
                live_corner_vert_geom(
                    k,
                    target,
                    pseudo,
                    solvers,
                    corners,
                    extended_surfaces,
                    main,
                    depth + 1,
                )
            },
            |solvers, target, solver, side| {
                solvers
                    .get(solver.0 as usize)
                    .and_then(Option::as_ref)
                    .ok_or_else(|| invalid("mate vertex solver is not live"))?
                    .base()
                    .find_index_of_rail_x_side_edgeuse(target, side)
            },
        ),
        FilletVertexType::OnCrossSection => {
            let live = live_vertex_solvers(pseudo, solvers, fv)?;
            pseudo.calc_vert_on_cross_section_with_live_solvers(
                k,
                fv,
                None,
                CornerLookup::table(corners),
                live,
                target,
            )
        }
        FilletVertexType::Setback => {
            let live = live_vertex_solvers(pseudo, solvers, fv)?;
            pseudo.calc_set_back_vert_with_live_solvers(
                k,
                fv,
                CornerLookup::table(corners),
                live,
                target,
            )
        }
        // the fork's SM_FV_JOIN_SECTION (543d25a; WR-697)
        FilletVertexType::JoinSection => {
            let live = live_vertex_solvers(pseudo, solvers, fv)?;
            pseudo.calc_join_section_with_live_solvers(
                k,
                fv,
                CornerLookup::table(corners),
                live,
                target,
            )
        }
        // SM_FV_FILLET_X_EDGEUSE and the rest: nothing to calculate.
        FilletVertexType::FilletXEdgeuse
        | FilletVertexType::CliffRailXEdge
        | FilletVertexType::RailEnd
        | FilletVertexType::RailXVertex
        | FilletVertexType::Unknown
        // the fork's SM_FV_PRECOMPUTED (61547af): placed by its corner's own build
        | FilletVertexType::Precomputed => Ok(()),
    }
}

/// Not the fork's (SolidCraft #19454): the vertices, the edges or a face of the blend of
/// corner `failed` failed with `error`. Where that corner is an End on its end face whose
/// contact line passes over that face
/// ([`crate::blend::blend_corner::end::largest_ball_ending_on_end_face`]: the largest ball
/// whose rail still ends on the end face is smaller than the round), the round is refused as
/// too large: `SM_FILERR_NO_ROOM` noted at the vertex, the fit on the blended edge (that
/// largest ball less the fork's `FitMargin`, a thousand of the edge's tolerances, as the
/// other open fits: at that radius the rail's end only touches the end face's surface), and
/// the returned error the typed [`crate::error::blend::BlendFailure::NoRoom`]
/// ([`super::NoRoomReason::EndPassesOverEndFace`]) carrying that fit. Anything else returns
/// `error` as it is. Asked only after the failure, so it never refuses an End that builds.
/// A round within the margin of that largest ball is refused with the larger ones: its End
/// takes all of its blend, and its edges or its face fail. With `missed` (the vertices'
/// failure) only a rail is judged whose end the vertices did not find on the end face. The
/// refusal keeps `error`'s operation, the step that failed. A judgement that itself fails
/// establishes no fit, and `error` stands.
///
/// The fit named is the least over every such End of the session (the other corners are
/// judged the same way, on their topology, whether or not their vertices are computed yet),
/// at its vertex and on its edge: a size under one End's limit and over another's builds
/// neither.
///
/// # Errors
/// Those of the judgement and of the topology queries.
#[allow(clippy::too_many_arguments)] // the session's borrowed object stores
pub fn end_passing_over_end_face(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    solvers: &[Option<SolverObject>],
    extended_surfaces: &BTreeMap<FaceId, Surface>,
    corners: &[FilletCorner],
    failed: usize,
    missed: bool,
    executive: &mut FilletExecutive<FilletObject>,
    error: SolidError,
) -> Result<SolidError> {
    use crate::blend::blend_corner::end::{
        describe_end_passing_over_end_face, largest_ball_ending_on_end_face,
    };
    use crate::blend::fillet_executive::NoRoomReason;
    // the refusal keeps the operation of the failure it stands for: the step that failed
    let operation = error.operation();
    let lookup = SweptSessionSolvers {
        solvers,
        executive: None,
    };
    // the fit of one corner, with its blended edge: `None` where it is not such an End.
    // `missed`: only of a rail whose end the corner's vertices did not find on the end face
    let judge = |target: &mut Brep,
                 corner: &FilletCorner,
                 missed: bool|
     -> Result<Option<(f64, Option<EdgeId>)>> {
        let Some(first) = corner
            .solver_eus
            .as_deref()
            .and_then(|eus| eus.first().copied())
        else {
            return Ok(None);
        };
        let edge = crate::topology::edgeuse::p1::edge(target, first)?;
        // FitMargin: a thousand of the blended edge's tolerances
        let margin = match edge {
            Some(e) => 1000.0 * crate::topology::edge::tolerance(target, e)?,
            None => 0.0,
        };
        let largest = largest_ball_ending_on_end_face(
            k,
            target,
            pseudo,
            corner,
            &lookup,
            extended_surfaces,
            margin,
            missed,
        )?;
        Ok(largest.map(|largest| (largest - margin, edge)))
    };
    let Some(this) = corners.get(failed) else {
        return Ok(error);
    };
    // a judgement that fails establishes no fit: the construction's own failure stands
    let mut least = match judge(target, this, missed) {
        Ok(Some(found)) => found,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Ok(None) | Err(_) => return Ok(error),
    };
    let mut at = this;
    for (i, other) in corners.iter().enumerate() {
        if i == failed {
            continue;
        }
        // another corner's judgement that fails proves nothing of this one's
        let judged = match judge(target, other, false) {
            Ok(judged) => judged,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => None,
        };
        if let Some(found) = judged {
            if found.0 < least.0 {
                least = found;
                at = other;
            }
        }
    }
    let (fit, edge) = least;
    if fit <= 0.0 {
        return Ok(error);
    }
    let vertex = at.filleted_vertex();
    let location = match vertex {
        Some(v) => crate::topology::vertex::point(target, v).ok(),
        None => None,
    };
    executive.error.note_vertex_error(
        vertex.map(|v| FilletObject::Topology(FilletBody::Target, EntityRef::Vertex(v))),
        location,
        crate::blend::fillet_geom::p1::FilStatus::Failure,
        crate::blend::fillet_geom::p1::FilletErrorType::NoRoom,
        Some(&describe_end_passing_over_end_face(fit)),
    );
    executive.error.no_room = Some(NoRoomReason::EndPassesOverEndFace);
    let edge_object = edge.map(|e| FilletObject::Topology(FilletBody::Target, EntityRef::Edge(e)));
    executive.note_fit_radius(
        fit,
        edge_object,
        crate::blend::fillet_executive::p3::FitKind::Radius,
    );
    let mut failure = crate::error::Failure::new(
        operation,
        crate::error::blend::BlendFailure::NoRoom(NoRoomReason::EndPassesOverEndFace),
    )
    .with_fit(crate::error::Fit::closed(
        fit,
        crate::error::FitMeasure::Radius,
        crate::error::Bound::AtMost,
        edge_object.as_ref().and_then(TargetEdge::of_fillet_object),
    ));
    if let Some(v) = vertex {
        failure = failure.at(EntityRef::Vertex(v));
    }
    Ok(failure.into_error())
}

/// The approximation tolerance of the live solver `id`.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a solver that is not live.
pub fn approximation_tolerance(solvers: &[Option<SolverObject>], id: FilletSolverId) -> Result<f64> {
    solvers
        .get(id.0 as usize)
        .and_then(Option::as_ref)
        .map(|solver| solver.base().this_approx_tol_3d())
        .ok_or_else(|| invalid("solver is not live in this session"))
}

/// Not upstream: the failure `error` of End `failed`'s vertices, where it is a rail that does not
/// meet the end face's surface, and that rail meets the surface nowhere even closed round its
/// axis ([`reach::a_rail_passes_over_the_closed_face`]): the blend refused as too large
/// (`EndPassesOverEndFace`), noted at the End's vertex, with no size. Asked after
/// [`end_passing_over_end_face`], which names the size where it can. `error` as it is otherwise,
/// or where the test fails.
///
/// [`reach::a_rail_passes_over_the_closed_face`]: crate::blend::fillet_corner::topology::nx1_end::reach::a_rail_passes_over_the_closed_face
///
/// # Errors
/// [`SolidError::Unported`] and a cancellation from the test.
#[allow(clippy::too_many_arguments)] // the session's borrowed object stores
pub fn end_missing_its_closed_end_face(
    k: &Kernel,
    target: &Brep,
    pseudo: &FilletBrep,
    solvers: &[Option<SolverObject>],
    extended_surfaces: &BTreeMap<FaceId, Surface>,
    corners: &[FilletCorner],
    failed: usize,
    executive: &mut FilletExecutive<FilletObject>,
    error: SolidError,
) -> Result<SolidError> {
    use crate::blend::fillet_executive::NoRoomReason;
    use crate::error::blend::BlendFailure;
    let (Some(corner), Some(BlendFailure::RailMissesEndSurface { .. })) =
        (corners.get(failed), error.root_cause().blend_failure())
    else {
        return Ok(error);
    };
    match crate::blend::fillet_corner::topology::nx1_end::reach::a_rail_passes_over_the_closed_face(
        k,
        target,
        pseudo,
        corner,
        |id| approximation_tolerance(solvers, id),
        extended_surfaces,
    ) {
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
        Some("Fillet Error: the blend's contact line passes over the whole of the face the blend ends on, so no section of that face ends it (the blend is larger than the faces allow)"),
    );
    executive.error.no_room = Some(NoRoomReason::EndPassesOverEndFace);
    let mut failure = crate::error::Failure::new(
        error.operation(),
        BlendFailure::NoRoom(NoRoomReason::EndPassesOverEndFace),
    );
    if let Some(v) = vertex {
        failure = failure.at(EntityRef::Vertex(v));
    }
    Ok(failure.caused_by(error).into_error())
}

/// `SmFilletCorner::CalcCornerVertGeom` of the ordinary Nx1, Nx2 (the blend corners, the
/// closed Turn among them) and `NxN`
/// corner `id` over the live session's objects (the corner sits in its slot of
/// `corners`). Not upstream (#2406): at an End that can wait
/// for its rails' rollover (`rolled_end`), a rail end its rail does not reach on the End's
/// plane takes the rail's traced end for now
/// ([`crate::blend::blend_corner::end::place_rolled_rail_end`]).
#[allow(clippy::too_many_arguments)] // the session's borrowed object stores
pub fn live_corner_vertices_geom(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &mut FilletBrep,
    solvers: &mut [Option<SolverObject>],
    corners: &[FilletCorner],
    extended_surfaces: &BTreeMap<FaceId, Surface>,
    id: FilletCornerId,
    rolled_end: bool,
) -> Result<()> {
    let corner = corners
        .get(id.0 as usize)
        .ok_or_else(|| invalid("corner is not live"))?;
    // Not the fork's (#17346 / solidcore#2546): a tight-corner Join places its wall vertex at
    // U_i = V_i + R n_F and its base vertex at the exact sharp-corner apex P in closed form.
    if corner
        .blend
        .is_some_and(crate::blend::blend_corner::BlendCorner::is_tight_corner_join)
    {
        let lookup = SweptSessionSolvers {
            solvers: &*solvers,
            executive: None,
        };
        return crate::blend::blend_corner::tight_corner::place_tight_corner_vertices(
            k, target, pseudo, corner, &lookup,
        );
    }
    let mut context = (
        k,
        &mut *target,
        &mut *pseudo,
        &mut *solvers,
        corners,
        extended_surfaces,
    );
    corner.calc_corner_vert_geom_with(
        &mut context,
        |(_, _, pseudo, _, _, _), fv| Ok(pseudo.fillet_vertex(fv)?.is_processed()),
        |(k, target, pseudo, solvers, corners, extended_surfaces), fv| match live_corner_vert_geom(
            k,
            target,
            pseudo,
            solvers,
            corners,
            extended_surfaces,
            fv,
            0,
        ) {
            Err(e) if rolled_end && !e.is_unported_or_cancelled() => {
                if crate::blend::blend_corner::end::place_rolled_rail_end(
                    k, target, pseudo, corner, fv,
                )? {
                    Ok(())
                } else {
                    Err(e)
                }
            }
            result => result,
        },
        |(_, target, pseudo, solvers, _, _), corner, processed| {
            corner.adjust_vertex_law_intervals(pseudo, target, &mut **solvers, processed)
        },
    )?;
    // The fork's (WR-697, 4241a1b): SmBlendCorner::CalcCornerVertGeom places a Ball's
    // contacts in closed form after the base's vertex geometry (PlaceBallContacts)
    if corner
        .blend
        .is_some_and(crate::blend::blend_corner::BlendCorner::is_ball)
    {
        let lookup = SweptSessionSolvers {
            solvers: &*solvers,
            executive: None,
        };
        crate::blend::blend_corner::ball::place_ball_contacts(k, target, pseudo, corner, &lookup)?;
    }
    // Not the fork's (#19089): the support change's vertices at its balls' contacts, after
    // the base's vertex geometry
    if corner
        .blend
        .is_some_and(crate::blend::blend_corner::BlendCorner::is_support_ball)
    {
        let lookup = SweptSessionSolvers {
            solvers: &*solvers,
            executive: None,
        };
        crate::blend::blend_corner::support_ball::place_support_ball_vertices(
            k, pseudo, corner, &lookup,
        )?;
    }
    // WR-716: the chamfer event's vertices at their exact points
    if corner
        .blend
        .is_some_and(crate::blend::blend_corner::BlendCorner::is_chamfer)
    {
        crate::blend::blend_corner::chamfer::place_chamfer_vertices(pseudo, corner)?;
    }
    // The fork's (WR-697, 6fd0411): a Mixed corner places its vertices A, P, Q and B once
    // both blends are traced (CalcMixedVertGeom), after the base's vertex geometry
    if corner
        .blend
        .is_some_and(crate::blend::blend_corner::BlendCorner::is_mixed)
    {
        let lookup = SweptSessionSolvers {
            solvers: &*solvers,
            executive: None,
        };
        crate::blend::blend_corner::mixed::calc_mixed_vert_geom(
            k, target, pseudo, corner, &lookup,
        )?;
    }
    Ok(())
}

fn live_vertex_solvers<'s>(
    pseudo: &FilletBrep,
    solvers: &'s mut [Option<SolverObject>],
    fv: VertexId,
) -> Result<Vec<(FilletSolverId, &'s mut dyn FilletSolverOps)>> {
    let mut ids = Vec::new();
    for geometry in pseudo.vertex_fillet_geoms(fv)? {
        let id = pseudo.geom(geometry)?.solver.ok_or_else(|| {
            SolidError::blend_solver(
                OP,
                crate::error::blend::SolverFailure::FilletGeomWithoutSolver {
                    fillet_geom: geometry,
                },
            )
        })?;
        if !ids.contains(&id) {
            ids.push(id);
        }
    }
    let mut live = Vec::new();
    for (index, slot) in solvers.iter_mut().enumerate() {
        let Some(id) = ids.iter().copied().find(|id| id.0 as usize == index) else {
            continue;
        };
        let solver = slot
            .as_mut()
            .ok_or_else(|| invalid("vertex solver is not live"))?;
        live.push((id, live_solver_ops(solver)));
    }
    if live.len() != ids.len() {
        return Err(invalid("vertex solver is not live"));
    }
    Ok(live)
}

/// The live objects `SmFilletNx2Corner::AdjustTopology` reaches.
pub struct SessionNx2Adjust<'a> {
    pub k: &'a Kernel,
    pub target: &'a mut Brep,
    pub pseudo: &'a mut FilletBrep,
    pub corner: FilletCornerId,
    pub solvers: &'a mut [Option<SolverObject>],
    /// The executive's `m_vExtendedSurfacesMap`.
    pub extended_surfaces: &'a mut BTreeMap<FaceId, Surface>,
}

impl Nx2AdjustContext for SessionNx2Adjust<'_> {
    fn parts(&mut self) -> (&Kernel, &mut Brep, &mut FilletBrep, Option<FilletCornerId>) {
        (
            self.k,
            &mut *self.target,
            &mut *self.pseudo,
            Some(self.corner),
        )
    }
    fn adjust_concave_corner_topology(&mut self, corner: &mut FilletCorner) -> Result<()> {
        corner.adjust_concave_corner_topology_with(
            self.k,
            self.target,
            self.pseudo,
            Some(self.corner),
            self.extended_surfaces,
        )
    }
}

pub struct SessionEdgeLookup<'a> {
    pub solvers: &'a mut [Option<SolverObject>],
    pub extended_surfaces: &'a BTreeMap<FaceId, Surface>,
}

impl FilletEdgeContext for SessionEdgeLookup<'_> {
    fn solver(&self, id: FilletSolverId) -> Result<&FilletSolver> {
        self.solvers
            .get(id.0 as usize)
            .and_then(Option::as_ref)
            .map(SolverObject::base)
            .ok_or_else(|| invalid("solver is not live in this session"))
    }
    fn extended_surface(&self, _corner: &FilletCorner, face: FaceId) -> Result<Option<&Surface>> {
        Ok(self.extended_surfaces.get(&face))
    }
    fn solver_pair_ops_mut(
        &mut self,
        id1: FilletSolverId,
        id2: FilletSolverId,
    ) -> Result<(&mut dyn FilletSolverOps, &mut dyn FilletSolverOps)> {
        let (i, j) = (id1.0 as usize, id2.0 as usize);
        if i == j {
            return Err(invalid("one solver for both rails of a rail/rail solve"));
        }
        let (lo, hi) = if i < j { (i, j) } else { (j, i) };
        let (head, tail) = self.solvers.split_at_mut(hi);
        let not_live = || invalid("solver is not live in this session");
        let a = head
            .get_mut(lo)
            .and_then(Option::as_mut)
            .ok_or_else(not_live)?;
        let b = tail
            .first_mut()
            .and_then(Option::as_mut)
            .ok_or_else(not_live)?;
        let (a, b) = (live_solver_ops(a), live_solver_ops(b));
        Ok(if i < j { (a, b) } else { (b, a) })
    }
}

pub struct SessionCornerEdgeContext<'a> {
    pub k: &'a mut Kernel,
    pub target: &'a mut Brep,
    pub pseudo: &'a mut FilletBrep,
    pub lookup: SessionEdgeLookup<'a>,
    pub corner: FilletCornerId,
    pub do_global_merge: bool,
    /// The executive's `m_sErrorInfo`, for `SmFilletCorner::RecordFilletError`.
    pub error: &'a mut ErrorInfo<FilletObject>,
}
