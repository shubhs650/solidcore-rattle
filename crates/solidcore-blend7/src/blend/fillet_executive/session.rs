// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend5::blend::fillet_executive::session::*;
pub(crate) use ::solidcore_blend6::blend::fillet_executive::session::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod insertion;

use std::collections::{BTreeMap, BTreeSet};

use super::p1::{CornerCreation, ExecutiveObjects, SolverLoadingAccess};
use super::p2::{EdgeMapAccess, FilletParameters, FilletParametersAccess, RunOn, SolverSpec};
use super::p3::{
    BandFit, BrepCreationAccess, CornerAdjustmentAccess, CornerEdgeAccess, CornerVertexAccess,
    CornerView, ErrorInfo, FaceConstructionAccess, FaceShrinkAccess, FaceStitchAccess,
    FilletExecutive, OpenEnd, RailClassificationAccess, RailTrimAccess, SolverGeometryAccess,
    StitchAttempt, VertexEntry,
};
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
pub mod blend_face_log;
pub(crate) mod classification {
    pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::classification::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_executive::session::classification::*;
}
pub mod cliff_overflow;
pub mod corner_marks;
pub(crate) mod ease {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::ease::*;
    pub(crate) use ::solidcore_blend6::blend::fillet_executive::session::ease::*;
}
pub mod edge_refusals;
pub mod end_rib_knees;
pub mod finish;
pub mod keep_features;
pub mod law_corners;
pub mod original_merge;
pub mod original_trim;
pub mod outline_rims;
pub mod overflow_first;
pub mod piecewise;
pub(crate) mod planar_bands {
    pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::planar_bands::*;
    pub(crate) use ::solidcore_blend5::blend::fillet_executive::session::planar_bands::*;
}
pub mod support_plan;
pub mod surface;
pub mod tangent_rollover;
pub(crate) mod touching_rails {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::touching_rails::*;
    pub(crate) use ::solidcore_blend6::blend::fillet_executive::session::touching_rails::*;
}
pub(crate) mod trace_reach {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::trace_reach::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::trace_reach::*;
}
pub mod trim_at_creases;
pub(crate) use trim_at_creases::straight_seam;
pub mod two_offsets;
pub(crate) use original_trim::{OriginalSurfaceDeletion, OriginalSurfaceSelection};

pub(crate) use crate::blend::fillet_classification::FilletBody;
use crate::error::{TargetEdge, TargetFace, TargetVertex};

/// One actual executive and its live target, pseudo-B-rep, solvers and corners.
#[derive(Debug)]
pub struct FilletSession<'target> {
    pub riser_traced: bool,
    #[cfg(feature = "test-support")]
    pub ordinary_corners_entered: bool,
    #[cfg(feature = "test-support")]
    pub riser_trace_times: Vec<std::time::Duration>,
    pub consumed_riser: Option<crate::blend::paired_riser::ConsumedRiser>,
    pub consumed_riser_installed: bool,
    pub executive: FilletExecutive<FilletObject>,
    pub objects: SessionObjects<'target>,
    /// The fork's `SmFilletExecutive::m_sGnScope` (b8ec238, smlib#109): the blend
    /// operation's scope, for the kernel's memo of equal area thumbweights. Opened first
    /// and declared last, so it ends after the session's own teardown.
    pub _gn_scope: OperationScope,
}

/// `~SmFilletExecutive`: `m_pAttributeE` leaves each of its users and is deleted.
/// (not upstream) Then the bodies get their attributes back from the session store.
impl Drop for FilletSession<'_> {
    fn drop(&mut self) {
        if let Some(FilletObject::Attribute(handle)) = self.executive.edge_attribute {
            // a handle the session allocated; nothing to report from a destructor
            let _ = self.objects.attributes.destroy(handle);
        }
        let objects = &mut self.objects;
        let (target_before, second_before) = core::mem::take(&mut objects.attributes_before);
        // (a hand-back that fails puts the body's store from before the session back,
        // rather than leaving it empty)
        let store = body_attributes(&objects.attributes, objects.target, objects.target_serial)
            .unwrap_or(target_before);
        objects.target.set_attributes(store);
        if let Some(second) = &mut objects.second_base {
            let store = body_attributes(&objects.attributes, second.body, second.serial)
                .unwrap_or(second_before);
            second.body.set_attributes(store);
        }
    }
}

impl<'target> FilletSession<'target> {
    /// Construct the native executive-owned objects, with its ordinary defaults.
    ///
    /// # Errors
    /// Context B-rep construction, attribute allocation or identity exhaustion.
    pub fn new(k: &mut Kernel, target: &'target mut Brep) -> Result<Self> {
        Self::with_second_base(k, target, None)
    }

    /// [`Self::new`] for a surface/surface fillet whose second base face lies in
    /// `second_base`, a B-rep other than `target` (upstream the two original surfaces
    /// may come from different B-reps; each rail merges into its base face's B-rep).
    /// Only [`Self::surface_surface_fillet`] reads the second base B-rep.
    ///
    /// # Errors
    /// Those of [`Self::new`].
    pub fn with_second_base(
        k: &mut Kernel,
        target: &'target mut Brep,
        second_base: Option<&'target mut Brep>,
    ) -> Result<Self> {
        let gn_scope = OperationScope::new(k);
        let target_serial = crate::topology::brep::p3::notify_serial(&mut k.context, target)?;
        let mut second_base = match second_base {
            Some(body) => Some(SecondBase {
                serial: crate::topology::brep::p3::notify_serial(&mut k.context, body)?,
                body,
                intersector: None,
            }),
            None => None,
        };
        let mut pseudo = FilletBrep::new();
        // SmFilletBrep derives from SmBrep: use the actual context constructor,
        // including its context tolerances and construction notifications.
        *pseudo.brep_mut() = crate::topology::brep::p3::new_brep(
            k,
            crate::geom::tol::USE_DEFAULT,
            crate::geom::tol::USE_DEFAULT,
        )?;
        let mut attributes = AttributeStore::new();
        let attribute = attributes.insert(Attribute::new(
            ids::ALL_FILLET_EDGES,
            Behavior::StandaloneReference,
        ))?;
        // (not upstream: upstream the attributes stay on the bodies' objects.) The
        // session's store holds the bodies' own attributes under its identities while it
        // runs, after the executive's own; `Drop` hands them back.
        seed_body_attributes(&mut attributes, target, target_serial)?;
        if let Some(second) = &second_base {
            seed_body_attributes(&mut attributes, &*second.body, second.serial)?;
        }
        // Every seed succeeded: only now do the bodies' own stores move to the session.
        let attributes_before = (
            target.take_attributes(),
            second_base
                .as_mut()
                .map(|second| second.body.take_attributes())
                .unwrap_or_default(),
        );
        let executive = FilletExecutive::new(
            Some(FilletObject::Body(FilletBody::Target)),
            ExecutiveObjects {
                executive: FilletObject::Executive,
                pseudo_brep: FilletObject::Body(FilletBody::Pseudo),
                edge_attribute: FilletObject::Attribute(attribute),
            },
        );
        Ok(Self {
            riser_traced: false,
            #[cfg(feature = "test-support")]
            ordinary_corners_entered: false,
            #[cfg(feature = "test-support")]
            riser_trace_times: Vec::new(),
            consumed_riser: None,
            consumed_riser_installed: false,
            executive,
            objects: SessionObjects {
                target,
                second_base,
                pseudo,
                intermediate: None,
                insertion_curves: insertion::curves::InsertionCurves::default(),
                notification_records: crate::topology::topology::NotifyRecords::new(),
                solvers: Vec::new(),
                corners: Vec::new(),
                generators: Vec::new(),
                laws: Vec::new(),
                attributes,
                attributes_before,
                merge_attributes: None,
                cleanup_kept: None,
                cleanup_face_marks: Vec::new(),
                open_input: finish::OpenInput::default(),
                vertices_before: BTreeSet::new(),
                extended_surfaces: BTreeMap::new(),
                edge_caches: BTreeMap::new(),
                target_serial,
                self_intersection_handler: None,
                curve_blend_self_intersection_handler: None,
                turns: crate::blend::blend_corner::TurnChoice::Mitre,
                edge_turns: Vec::new(),
                roll_over_classify: false,
                roll_overs: Vec::new(),
                roll_over_ends: Vec::new(),
                rolled_ends_unbuilt: Vec::new(),
                narrowing_vertex: None,
                narrowing_walls_gap: None,
                auto_turn_asked: false,
                met_a_turn: false,
                set_back_vertices: Vec::new(),
                set_back_fills: Vec::new(),
                radius_corner_surfaces: Vec::new(),
                setback_refusal: None,
                blend_face_marks: Vec::new(),
                chamfer_corner: None,
                band_cut_cache: None,
                knife_chamfers: Vec::new(),
                open_held_chamfers: Vec::new(),
                own_offset_chamfers: Vec::new(),
                measure: ChamferMeasure::Exact,
                bands_crossing_past_ends: Vec::new(),
                run_ons_along_rails: Vec::new(),
                bands_meeting_at_free_ends: Vec::new(),
            },
            _gn_scope: gn_scope,
        })
    }

    /// Borrow the actual extended surface registered for a target face.
    /// Faces and this owning map belong to this session's target identity domain.
    #[must_use]
    pub fn extended_surface(&self, face: FaceId) -> Option<&Surface> {
        self.objects.extended_surfaces.get(&face)
    }

    /// Retain an actual target-face extension using the native domain-selection rule.
    /// The session owns the selected surface; later producers and readers share this map.
    ///
    /// # Errors
    /// A face absent from the actual target.
    pub fn add_extended_original_surface(&mut self, face: FaceId, surface: Surface) -> Result<()> {
        self.objects.target.face(face)?;
        FilletCorner::add_extended_original_surface_with_map(
            &mut self.objects.extended_surfaces,
            face,
            surface,
        );
        Ok(())
    }

    /// The actual executive, for shared reads.
    #[must_use]
    pub const fn executive(&self) -> &FilletExecutive<FilletObject> {
        &self.executive
    }

    /// The real target (kept exclusively borrowed until the session is dropped).
    #[must_use]
    pub fn target(&self) -> &Brep {
        self.objects.target
    }

    /// The target entity's actual identity issued by the kernel context.
    /// This is the same canonical identity used by context-owned notifications.
    #[must_use]
    pub fn target_identity(&self, entity: EntityRef) -> crate::geom::object::ObjectRef {
        crate::topology::brep::p3::topology_ref(self.objects.target_serial, entity)
    }

    /// The actual pseudo-B-rep that owns the solver geometries.
    #[must_use]
    pub const fn pseudo_brep(&self) -> &FilletBrep {
        &self.objects.pseudo
    }

    /// The actual attribute store, including the executive's fillet-edge attribute.
    #[must_use]
    pub const fn attributes(&self) -> &AttributeStore {
        &self.objects.attributes
    }

    /// Read a retained concrete solver, without copying its base.
    ///
    /// # Errors
    /// An absent or failed-construction solver slot.
    pub fn solver(&self, id: FilletSolverId) -> Result<&SolverObject> {
        self.objects.solver(id)
    }

    /// Read an actual retained corner.
    ///
    /// # Errors
    /// A corner not issued by this session.
    pub fn corner(&self, id: FilletCornerId) -> Result<&FilletCorner> {
        self.objects
            .corners
            .get(id.0 as usize)
            .ok_or_else(|| invalid("corner is not live in this session"))
    }

    /// Retain a real cross-section generator, as the executive takes ownership.
    ///
    /// # Errors
    /// Generator identity exhaustion.
    pub fn add_surface_generator(
        &mut self,
        generator: FilletSurfaceGenerator,
    ) -> Result<FilletObject> {
        let object = self.objects.allocate_generator(generator)?;
        self.executive.add_fillet_surface_generator(object);
        Ok(object)
    }

    /// Construct `SmConstantRadiusFS` on the actual target sector and pseudo-B-rep.
    ///
    /// # Errors
    /// Solver identity exhaustion or the real native constructor's query failures.
    #[allow(clippy::too_many_arguments)] // the native constructor's parameters
    pub fn new_constant_radius_solver(
        &mut self,
        k: &Kernel,
        edgeuse: EdgeuseId,
        radius: f64,
        approx_tol: f64,
        ang_tol_rad: f64,
        tan_tol_rad: f64,
    ) -> Result<FilletSolverId> {
        self.objects.allocate_constant_radius_solver(
            k,
            edgeuse,
            radius,
            approx_tol,
            ang_tol_rad,
            tan_tol_rad,
            None,
        )
    }

    /// [`FilletSession::new_constant_radius_solver`] with `SmConstantRadiusFS`'s
    /// `pdOptSecondRadius`: the offset radius of the second surface (`radius` is the
    /// first's), for the unequal setbacks of a chamfer.
    ///
    /// # Errors
    /// Those of [`FilletSession::new_constant_radius_solver`].
    #[allow(clippy::too_many_arguments)] // the native constructor's parameters
    pub fn new_constant_radius_solver_with_second(
        &mut self,
        k: &Kernel,
        edgeuse: EdgeuseId,
        radius: f64,
        second_radius: f64,
        approx_tol: f64,
        ang_tol_rad: f64,
        tan_tol_rad: f64,
    ) -> Result<FilletSolverId> {
        self.objects.allocate_constant_radius_solver(
            k,
            edgeuse,
            radius,
            approx_tol,
            ang_tol_rad,
            tan_tol_rad,
            Some(second_radius),
        )
    }

    /// Assign a retained generator's descriptor to the actual solver base.
    /// This copies the port's immutable value descriptor; it does not promise native
    /// shared mutable generator-pointer identity.
    ///
    /// # Errors
    /// Unresolved solver or generator identities.
    pub fn set_solver_generator(
        &mut self,
        solver: FilletSolverId,
        generator: FilletObject,
    ) -> Result<()> {
        self.objects.assign_generator(solver, generator)
    }

    /// Run the exact constant-radius `SmApiFilletEdges` setup through
    /// `SetFilletParameters`, before topology/geometry execution.
    ///
    /// Zero selects linear, two blend-curve, every other cross-section code circular.
    /// All four tolerance arguments use the native `-1.0` defaults. The native flag
    /// reset in `SetFilletParameters` is retained after the wrapper's global-merge write.
    ///
    /// # Errors
    /// Native invalid input for an empty edge list; real parameter/constructor/loader errors.
    pub fn prepare_constant_radius_edges(
        &mut self,
        k: &mut Kernel,
        edges: &[EdgeId],
        radius: f64,
        xsect_type: u32,
        continuity: u32,
        thumbweight: f64,
    ) -> Result<()> {
        crate::profile::profile_scope!(k, "blend::session::prepare");
        if edges.is_empty() {
            return Err(SolidError::blend(
                OP,
                crate::error::blend::BlendFailure::NoEdgesGiven,
            ));
        }
        let xsect = match xsect_type {
            0 => FilletSurfaceGeneratorType::Linear,
            2 => FilletSurfaceGeneratorType::BlendCurve,
            _ => FilletSurfaceGeneratorType::Circular,
        };
        self.refuse_rounds_too_small(k, edges, &[radius], &[xsect])?;
        let edges = edges
            .iter()
            .map(|id| FilletObject::Topology(FilletBody::Target, EntityRef::Edge(*id)))
            .collect::<Vec<_>>();
        self.executive.set_do_global_merge(true);
        let prepared = self.executive.set_fillet_parameters(
            k,
            &mut self.objects,
            &FilletParameters {
                brep: Some(FilletObject::Body(FilletBody::Target)),
                edges: &edges,
                xsect_types: &[xsect],
                radius_types: &[FilletSolverType::ConstRadius],
                radius_values: &[radius],
                var_rad_laws: None,
                approx_tol: -1.0,
                ang_tol_deg: -1.0,
                tan_tol_deg: -1.0,
                xsect_tol: -1.0,
                continuity,
                thumbweight,
                second_radii: None,
            },
        );
        self.typed_unblendable(k, prepared)
    }

    #[cfg(feature = "test-support")]
    pub fn test_riser_event(
        &mut self,
        event: Option<crate::blend::paired_riser::ConsumedRiser>,
    ) {
        self.riser_traced = true;
        self.consumed_riser = event;
    }

    #[cfg(feature = "test-support")]
    pub fn test_ordinary_corners_entered(&self) -> bool {
        self.ordinary_corners_entered
    }

    /// Construct a consumed-riser pair after the ordinary blend workflow refuses.
    /// Returns false when the selected solvers do not describe this section event.
    /// Call on a fresh session: the ordinary attempt must leave the input unchanged.
    ///
    /// # Errors
    /// Cancellation, construction and topology errors propagate.
    pub fn consume_riser(&mut self, k: &mut Kernel) -> Result<bool> {
        self.ensure_riser_traced(k)?;
        if self.consumed_riser.is_none() {
            return Ok(false);
        }
        self.do_filleting(k, None)?;
        if !self.consumed_riser_installed {
            return Err(SolidError::blend(
                OP,
                crate::error::blend::BlendFailure::Defect {
                    why: "the paired-riser construction was not installed",
                },
            ));
        }
        Ok(true)
    }

    fn ensure_riser_traced(&mut self, k: &Kernel) -> Result<()> {
        if !self.riser_traced {
            #[cfg(feature = "test-support")]
            let start = std::time::Instant::now();
            let result = match self.trace_consumed_riser(k) {
                Err(error) if !error.is_cancelled() => Ok(None),
                result => result,
            };
            #[cfg(feature = "test-support")]
            self.riser_trace_times.push(start.elapsed());
            self.consumed_riser = result?;
            self.riser_traced = true;
        }
        Ok(())
    }

    /// Trace the shared rail when two circular solvers consume a prism riser.
    /// The live solver parameters are authoritative, including programmatic sessions.
    fn trace_consumed_riser(
        &mut self,
        k: &Kernel,
    ) -> Result<Option<crate::blend::paired_riser::ConsumedRiser>> {
        if self.objects.second_base.is_some() {
            return Ok(None);
        }
        let mut edges = Vec::new();
        let mut radii = Vec::new();
        for solver in self.objects.solvers.iter().flatten() {
            let SolverObject::ConstantRadius(round) = solver else {
                return Ok(None);
            };
            if round
                .solver
                .fsg
                .as_ref()
                .map(FilletSurfaceGenerator::fillet_surface_generator_type)
                != Some(FilletSurfaceGeneratorType::Circular)
            {
                return Ok(None);
            }
            let r = round.fillet_radius(0)?;
            if r != round.fillet_radius(1)? {
                return Ok(None);
            }
            let Some(eu) = round.solver.edgeuses.first().copied().flatten() else {
                return Ok(None);
            };
            let Some(edge) = crate::topology::edgeuse::p1::edge(self.objects.target, eu)? else {
                return Ok(None);
            };
            edges.push(edge);
            radii.push(r);
        }
        crate::blend::paired_riser::trace(k, self.objects.target, &edges, &radii)
    }

    /// `SetDoGlobalMerge(TRUE)` then the per-edge `SetFilletParameters` overload
    /// (`SmFilletExecutive.cpp:865`) with constant-radius solvers, as
    /// `SmApiFilletEdgesPerEdge` does: one cross-section type and radius per edge
    /// (or one for all), default tolerances and no laws.
    ///
    /// # Errors
    /// Native invalid input for an empty edge list or mismatched list sizes; real
    /// parameter/constructor/loader errors.
    pub fn prepare_per_edge_constant_radius(
        &mut self,
        k: &mut Kernel,
        edges: &[EdgeId],
        radii: &[f64],
        xsect_types: &[FilletSurfaceGeneratorType],
        continuity: u32,
        thumbweight: f64,
    ) -> Result<()> {
        self.prepare_per_edge(
            k,
            edges,
            radii,
            xsect_types,
            FilletSolverType::ConstRadius,
            continuity,
            thumbweight,
        )
    }

    /// [`FilletSession::prepare_per_edge_constant_radius`] with the fork's
    /// `pOptSecondRadii` (tangency-labs/smlib `f653ac9`): `second_radii` holds one entry
    /// per edge, the offset of the second edge use's surface (`radii` gives the first's).
    /// With a linear cross-section that is a chamfer with setbacks `radii[i]` and
    /// `second_radii[i]`. It runs the same `SetFilletParameters`, so the fork's vertex-fan
    /// split (WR-665) applies to it.
    ///
    /// # Errors
    /// Those of [`FilletSession::prepare_per_edge_constant_radius`]; native invalid input
    /// when `second_radii` does not hold one entry per edge.
    #[allow(clippy::too_many_arguments)] // the native overload's parameters
    pub fn prepare_per_edge_constant_radius_with_second(
        &mut self,
        k: &mut Kernel,
        edges: &[EdgeId],
        radii: &[f64],
        second_radii: &[f64],
        xsect_types: &[FilletSurfaceGeneratorType],
        continuity: u32,
        thumbweight: f64,
    ) -> Result<()> {
        self.prepare_per_edge_with_second(
            k,
            edges,
            radii,
            Some(second_radii),
            xsect_types,
            FilletSolverType::ConstRadius,
            continuity,
            thumbweight,
        )
    }

    /// [`FilletSession::prepare_per_edge_constant_radius`] with constant-distance solvers
    /// (`SM_FS_CONST_DIST`): `distances` are the chords across each blend.
    ///
    /// # Errors
    /// Those of [`FilletSession::prepare_per_edge_constant_radius`].
    pub fn prepare_per_edge_constant_distance(
        &mut self,
        k: &mut Kernel,
        edges: &[EdgeId],
        distances: &[f64],
        xsect_types: &[FilletSurfaceGeneratorType],
        continuity: u32,
        thumbweight: f64,
    ) -> Result<()> {
        self.prepare_per_edge(
            k,
            edges,
            distances,
            xsect_types,
            FilletSolverType::ConstDist,
            continuity,
            thumbweight,
        )
    }

    /// The per-edge `SetFilletParameters` overload (`SmFilletExecutive.cpp:865`) with a
    /// solver type per edge (`radius_types`, one per edge or one for all): what the
    /// SolidCraft fork's `SmOffsetFacesExecutive` calls on a bare `SmFilletExecutive`
    /// (not upstream's API wrappers: no `SetDoGlobalMerge`), default tolerances and no
    /// laws.
    ///
    /// # Errors
    /// Native invalid input for an empty edge list or mismatched list sizes; real
    /// parameter/constructor/loader errors.
    #[allow(clippy::too_many_arguments)] // the native overload's parameters
    pub fn prepare_per_edge_solvers(
        &mut self,
        k: &mut Kernel,
        edges: &[EdgeId],
        sizes: &[f64],
        xsect_types: &[FilletSurfaceGeneratorType],
        radius_types: &[FilletSolverType],
        continuity: u32,
        thumbweight: f64,
    ) -> Result<()> {
        crate::profile::profile_scope!(k, "blend::session::prepare");
        if edges.is_empty() {
            return Err(SolidError::blend(
                OP,
                crate::error::blend::BlendFailure::NoEdgesGiven,
            ));
        }
        let edges = edges
            .iter()
            .map(|id| FilletObject::Topology(FilletBody::Target, EntityRef::Edge(*id)))
            .collect::<Vec<_>>();
        let prepared = self.executive.set_fillet_parameters(
            k,
            &mut self.objects,
            &FilletParameters {
                brep: Some(FilletObject::Body(FilletBody::Target)),
                edges: &edges,
                xsect_types,
                radius_types,
                radius_values: sizes,
                var_rad_laws: None,
                approx_tol: -1.0,
                ang_tol_deg: -1.0,
                tan_tol_deg: -1.0,
                xsect_tol: -1.0,
                continuity,
                thumbweight,
                second_radii: None,
            },
        );
        self.typed_unblendable(k, prepared)
    }

    #[allow(clippy::too_many_arguments)] // the native overload's parameters
    fn prepare_per_edge(
        &mut self,
        k: &mut Kernel,
        edges: &[EdgeId],
        radii: &[f64],
        xsect_types: &[FilletSurfaceGeneratorType],
        radius_type: FilletSolverType,
        continuity: u32,
        thumbweight: f64,
    ) -> Result<()> {
        self.prepare_per_edge_with_second(
            k,
            edges,
            radii,
            None,
            xsect_types,
            radius_type,
            continuity,
            thumbweight,
        )
    }

    #[allow(clippy::too_many_arguments)] // the native overload's parameters
    fn prepare_per_edge_with_second(
        &mut self,
        k: &mut Kernel,
        edges: &[EdgeId],
        radii: &[f64],
        second_radii: Option<&[f64]>,
        xsect_types: &[FilletSurfaceGeneratorType],
        radius_type: FilletSolverType,
        continuity: u32,
        thumbweight: f64,
    ) -> Result<()> {
        if edges.is_empty() {
            return Err(SolidError::blend(
                OP,
                crate::error::blend::BlendFailure::NoEdgesGiven,
            ));
        }
        if radius_type == FilletSolverType::ConstRadius && second_radii.is_none() {
            self.refuse_rounds_too_small(k, edges, radii, xsect_types)?;
        }
        let radius_types = vec![radius_type; edges.len()];
        let edges = edges
            .iter()
            .map(|id| FilletObject::Topology(FilletBody::Target, EntityRef::Edge(*id)))
            .collect::<Vec<_>>();
        self.executive.set_do_global_merge(true);
        let prepared = self.executive.set_fillet_parameters(
            k,
            &mut self.objects,
            &FilletParameters {
                brep: Some(FilletObject::Body(FilletBody::Target)),
                edges: &edges,
                xsect_types,
                radius_types: &radius_types,
                radius_values: radii,
                var_rad_laws: None,
                approx_tol: -1.0,
                ang_tol_deg: -1.0,
                tan_tol_deg: -1.0,
                xsect_tol: -1.0,
                continuity,
                thumbweight,
                second_radii,
            },
        );
        self.typed_unblendable(k, prepared)
    }

    /// `SetDoGlobalMerge(TRUE)` then the same-parameters `SetFilletParameters`
    /// overload with `SM_FS_VARIABLE_RADIUS`, as `SmApiVariableRadiusFillet` does:
    /// one cross-section type for every edge, `radius` as the (unused) solver
    /// distance, `law` shared by every edge's solver and default tolerances. The
    /// thumbweight is `SetFilletParameters`' default with the G^n section, the fork's
    /// `SM_GN_DEFAULT_THUMBWEIGHT` (upstream's `1.0`, which the G^n section refuses).
    ///
    /// Zero selects linear, two blend-curve, every other cross-section code circular.
    ///
    /// # Errors
    /// Native invalid input for an empty edge list; the refusal of a closed edge whose law
    /// ends at another radius than it starts at, past the body's intersection tolerance
    /// ([`crate::blend::blend_refusal::law_ends_apart`]); real parameter/constructor/loader errors.
    pub fn prepare_variable_radius_edges(
        &mut self,
        k: &mut Kernel,
        edges: &[EdgeId],
        radius: f64,
        law: FilletLaw,
        xsect_type: u32,
        continuity: u32,
    ) -> Result<()> {
        crate::profile::profile_scope!(k, "blend::session::prepare");
        if edges.is_empty() {
            return Err(SolidError::blend(
                OP,
                crate::error::blend::BlendFailure::NoEdgesGiven,
            ));
        }
        self.refuse_law_ends_apart(k, edges, std::slice::from_ref(&law))?;
        let law = self.objects.allocate_law(law)?;
        // The same-parameters overload passes the one law to every edge's solver.
        let laws = vec![Some(law); edges.len()];
        self.prepare_variable_radius_with(k, edges, radius, &laws, xsect_type, continuity)
    }

    /// [`FilletSession::prepare_variable_radius_edges`] with each edge's own law, in the
    /// order of `edges`: the laws of one radius running along a tangent chain
    /// ([`FilletLaw::chain_of_radii`]), each edge's solver given its part.
    ///
    /// # Errors
    /// Native invalid input for an empty edge list or one law fewer or more than edges; the
    /// refusal of a closed edge whose law ends at another radius than it starts at, past the
    /// body's intersection tolerance ([`crate::blend::blend_refusal::law_ends_apart`]); real
    /// parameter/constructor/loader errors.
    pub fn prepare_variable_radius_edge_laws(
        &mut self,
        k: &mut Kernel,
        edges: &[EdgeId],
        radius: f64,
        laws: Vec<FilletLaw>,
        xsect_type: u32,
        continuity: u32,
    ) -> Result<()> {
        crate::profile::profile_scope!(k, "blend::session::prepare");
        if edges.is_empty() {
            return Err(SolidError::blend(
                OP,
                crate::error::blend::BlendFailure::NoEdgesGiven,
            ));
        }
        if laws.len() != edges.len() {
            return Err(invalid("one variable-radius law per edge"));
        }
        self.refuse_law_ends_apart(k, edges, &laws)?;
        let mut objects = Vec::new();
        for law in laws {
            objects.push(Some(self.objects.allocate_law(law)?));
        }
        self.prepare_variable_radius_with(k, edges, radius, &objects, xsect_type, continuity)
    }

    /// The `SetFilletParameters` call of [`FilletSession::prepare_variable_radius_edges`],
    /// with the laws already retained, one per edge.
    fn prepare_variable_radius_with(
        &mut self,
        k: &mut Kernel,
        edges: &[EdgeId],
        radius: f64,
        laws: &[Option<FilletObject>],
        xsect_type: u32,
        continuity: u32,
    ) -> Result<()> {
        let xsect = match xsect_type {
            0 => FilletSurfaceGeneratorType::Linear,
            2 => FilletSurfaceGeneratorType::BlendCurve,
            _ => FilletSurfaceGeneratorType::Circular,
        };
        let edges = edges
            .iter()
            .map(|id| FilletObject::Topology(FilletBody::Target, EntityRef::Edge(*id)))
            .collect::<Vec<_>>();
        self.executive.set_do_global_merge(true);
        let prepared = self.executive.set_fillet_parameters(
            k,
            &mut self.objects,
            &FilletParameters {
                brep: Some(FilletObject::Body(FilletBody::Target)),
                edges: &edges,
                xsect_types: &[xsect],
                radius_types: &[FilletSolverType::VariableRadius],
                radius_values: &[radius],
                var_rad_laws: Some(laws),
                approx_tol: -1.0,
                ang_tol_deg: -1.0,
                tan_tol_deg: -1.0,
                xsect_tol: -1.0,
                continuity,
                // SetFilletParameters' default thumbweight: the fork's
                // SM_GN_DEFAULT_THUMBWEIGHT with its G^n section (WR-685), which refuses
                // upstream's 1.0
                thumbweight: crate::blend::fillet_section::section::GN_DEFAULT_THUMBWEIGHT,
                second_radii: None,
            },
        );
        self.typed_unblendable(k, prepared)
    }

    /// The run-on step pairs among the loaded corners, classified by the same rails and
    /// tangency test as the end-face mitre. No corner topology is built here.
    ///
    /// # Errors
    /// Cancellation, missing loaded solvers or topology, and the rail classifier's errors.
    pub(crate) fn step_end_pairs(&mut self, k: &Kernel) -> Result<Vec<[EdgeId; 2]>> {
        use crate::blend::blend_corner::end_face_mitre::{classify, end_face_ring};
        use crate::error::blend::CornerStep;
        use crate::topology::edgeuse::p1 as eu1;

        let executive = &self.executive;
        let SessionObjects {
            target,
            solvers,
            corners,
            ..
        } = &mut self.objects;
        let mut pairs = Vec::new();
        for corner in corners.iter() {
            k.check_cancelled("blend::session::step_end_pairs")?;
            // Preserve corners that already have a different construction.
            if corner.kind != FilletCornerKind::NByTwo
                || corner.pinch
                || corner.blend.is_some_and(|b| {
                    b.is_ball()
                        || b.is_setback()
                        || b.is_mixed()
                        || b.is_join()
                        || b.is_end()
                        || b.is_swept()
                        || b.is_support_ball()
                })
            {
                continue;
            }
            let (Some(vertex), Some(blended), Some(all)) = (
                corner.vertex,
                corner.solver_eus.as_deref(),
                corner.all_eus.as_deref(),
            ) else {
                continue;
            };
            let Some(ring) = end_face_ring(target, blended, all)? else {
                continue;
            };
            let solver = |eu| {
                let object = FilletObject::Topology(FilletBody::Target, EntityRef::Edgeuse(eu));
                let Some(FilletObject::Solver(id)) = executive.fillet_solver_of_edgeuse(object)
                else {
                    return Err(invalid(
                        "step corner has no solver for its blended edge use",
                    ));
                };
                solvers
                    .get(id.0 as usize)
                    .and_then(Option::as_ref)
                    .map(SolverObject::base)
                    .ok_or_else(|| invalid("step corner solver is not live"))
            };
            let [a, z] = ring.blended;
            if classify(
                k,
                target,
                vertex,
                &ring,
                [solver(a)?, solver(z)?],
                crate::math::rad_to_deg(corner.tangency_tol_radians),
            )? == Some(CornerStep::EndFaceMitreRailsRunOn)
            {
                let edge = |eu| {
                    eu1::edge(target, eu)?
                        .ok_or_else(|| invalid("step corner edge use has no edge"))
                };
                pairs.push([edge(a)?, edge(z)?]);
            }
        }
        Ok(pairs)
    }

    /// Create and retain the actual corners in native executive order.
    ///
    /// # Errors
    /// A missing pending entry, undefined native null-vertex access, a failed factory
    /// query or exhausted corner identities. Earlier successful corners stay stored.
    pub fn create_corners(
        &mut self,
        k: &Kernel,
        error_info: Option<&mut ErrorInfo<FilletObject>>,
    ) -> Result<()> {
        crate::profile::profile_scope!(k, "blend::session::create_corners");
        if self.consumed_riser.is_some() {
            return Ok(());
        }
        #[cfg(feature = "test-support")]
        {
            self.ordinary_corners_entered = true;
        }
        // solvers loaded since the last sync (`SetFilletParameters`) read the handler
        // during the corners' traces
        self.sync_self_intersection_handler();
        // (not upstream, #2541, #30466) a lone round's solver takes the rims it ends on, so
        // it keeps the edges past a wall it is bigger than, before the corners trace it
        self.end_round_on_outline(k)?;
        // (not upstream) a round rolls over its faces' smooth far edges, the whole length
        self.roll_over_tangent_edges(k)?;
        let SessionObjects {
            target,
            solvers,
            corners,
            turns,
            edge_turns,
            set_back_vertices,
            chamfer_corner,
            set_back_fills,
            roll_over_classify,
            roll_overs,
            roll_over_ends,
            narrowing_vertex,
            narrowing_walls_gap,
            auto_turn_asked,
            met_a_turn,
            ..
        } = &mut self.objects;
        let turns = *turns;
        let edge_turns = edge_turns.as_slice();
        let roll_over_classify = *roll_over_classify;
        let roll_over_ends = &*roll_over_ends;
        let chamfer_corner = *chamfer_corner;
        let set_back_vertices = &*set_back_vertices;
        let set_back_fills = &*set_back_fills;
        let expected_corners = self.executive.filleted_vertices.len();
        let split_ends_at_notches = self.executive.split_ends_at_notches;
        let mut completed_corners = 0;
        let mut unclassified_roll_over = false;
        let mut roll_over_refusal = None;
        let created = {
            let mut create = |k: &Kernel,
                              executive: &FilletExecutive<FilletObject>,
                              vertex: Option<FilletObject>,
                              edgeuses: &[FilletObject]| {
                let Some(FilletObject::Topology(FilletBody::Target, EntityRef::Vertex(vertex))) =
                    vertex
                else {
                    return Err(invalid(
                        "native corner factory requires an actual target vertex",
                    ));
                };
                let edgeuses = edgeuses
                    .iter()
                    .map(|object| match object {
                        FilletObject::Topology(FilletBody::Target, EntityRef::Edgeuse(id)) => {
                            Ok(*id)
                        }
                        _ => Err(invalid("corner edge use is not in the target")),
                    })
                    .collect::<Result<Vec<_>>>()?;
                // the faces an earlier pass of this blend made (the fork's 9822462)
                let earlier_pass_faces: Vec<FaceId> = executive
                    .earlier_pass_faces
                    .iter()
                    .filter_map(|face| match face {
                        FilletObject::Topology(FilletBody::Target, EntityRef::Face(face)) => {
                            Some(*face)
                        }
                        _ => None,
                    })
                    .collect();
                // Not upstream (T-7073): a chamfer held at every station meets its corner with
                // the offsets of its station there, its wedge at the vertex, not with whatever
                // station its solver's offsets were last set to by its trace: the corner's
                // tests and its end's room (`blend_corner::end`) read the solver's offsets as
                // the blend's reach
                for &edgeuse in &edgeuses {
                    let object =
                        FilletObject::Topology(FilletBody::Target, EntityRef::Edgeuse(edgeuse));
                    let Some(FilletObject::Solver(id)) = executive.fillet_solver_of_edgeuse(object)
                    else {
                        continue;
                    };
                    let Some(solver) = solvers.get_mut(id.0 as usize).and_then(Option::as_mut)
                    else {
                        continue;
                    };
                    let Some(setbacks) = solver.base().station_setbacks() else {
                        continue;
                    };
                    let Some(edge) = crate::topology::edgeuse::p1::edge(target, edgeuse)? else {
                        continue;
                    };
                    let Some(other) = crate::topology::edgeuse::p1::radial(target, edgeuse)? else {
                        continue;
                    };
                    let ivl = target.edge(edge)?.interval;
                    let t = if crate::topology::edge::vertex(target, edge)? == Some(vertex) {
                        ivl.min()
                    } else {
                        ivl.max()
                    };
                    let Ok(wedge) = two_offsets::wedge_at(k, target, edgeuse, other, t) else {
                        continue;
                    };
                    let p = -crate::math::det::cos(wedge);
                    let Ok(([r0, r1], _)) =
                        crate::surface::procedural_blend::chamfer::ChamferDefinition::station_offsets(
                            setbacks, p,
                        )
                    else {
                        continue;
                    };
                    let base = solver.base_mut();
                    base.station_ratio = r1 / r0;
                    crate::blend::fillet_standard_solver::p1::SolverRails::set_offsets(base, r0)?;
                }
                let noted_before = roll_overs.len();
                let made = FilletCorner::create_noting_roll_overs(
                    k,
                    target,
                    vertex,
                    &edgeuses,
                    &earlier_pass_faces,
                    |edgeuse| {
                        let object =
                            FilletObject::Topology(FilletBody::Target, EntityRef::Edgeuse(edgeuse));
                        let Some(FilletObject::Solver(id)) =
                            executive.fillet_solver_of_edgeuse(object)
                        else {
                            return false;
                        };
                        solvers
                            .get(id.0 as usize)
                            .and_then(Option::as_ref)
                            .is_some_and(|s| {
                                // only offsets fixed along the edge are a constant reach
                                // (`OffsetRadiiCanChange`, as the swept corners read it): a
                                // constant-distance solver's offsets are solved per section
                                let can_change = match s {
                                    SolverObject::ConstantRadius(s) => {
                                        FilletSolverOps::offset_radii_can_change(&**s)
                                    }
                                    SolverObject::VariableRadius(s) => {
                                        FilletSolverOps::offset_radii_can_change(&**s)
                                    }
                                    SolverObject::ConstantDistance(s) => {
                                        FilletSolverOps::offset_radii_can_change(&**s)
                                    }
                                    SolverObject::SurfaceSurface(s) => {
                                        FilletSolverOps::offset_radii_can_change(&**s)
                                    }
                                };
                                matches!(can_change, Ok(false))
                            })
                    },
                    |edgeuse| {
                        let object =
                            FilletObject::Topology(FilletBody::Target, EntityRef::Edgeuse(edgeuse));
                        let Some(FilletObject::Solver(id)) =
                            executive.fillet_solver_of_edgeuse(object)
                        else {
                            return Err(invalid("corner edge use has no loaded solver"));
                        };
                        solvers
                            .get(id.0 as usize)
                            .and_then(Option::as_ref)
                            .map(SolverObject::base)
                            .ok_or_else(|| invalid("corner solver is not live"))
                    },
                    roll_over_classify.then_some(&mut *roll_overs),
                );
                let mut made = match made {
                    Err(
                        e @ SolidError::Unsupported {
                            reason: MIXED_CORNER_OF_FOUR_EDGES,
                            ..
                        },
                    ) if roll_over_classify => {
                        // Keep the refusal, but classify the other vertices too: the far end
                        // of the same concave edge may need a different Roll-over check.
                        unclassified_roll_over |= roll_overs.len() == noted_before;
                        if roll_over_refusal.is_none() {
                            roll_over_refusal = Some(e);
                        }
                        return Ok(CornerCreation::Unsupported {
                            location: crate::topology::vertex::point(target, vertex).ok(),
                            cause: None,
                        });
                    }
                    made => made?,
                };
                // Not upstream (#16404): a face beside a blended edge that closes to a point at
                // the vertex (between that edge and one of the other convexity not blended
                // there, or two blended edges of one convexity) leaves no room for a blend of
                // any size. The vertex is noted, and a later failure of the blend that gives no
                // other reason is given as it (the boss's base circle touching the rim of the
                // face it stands on, whose corner builds and then fails to make its topology; a
                // chamfer's tangent chain from a hole's rim on to the bottom edge the hole
                // touches, #1390, whose corner is unsupported). Nothing is refused for the note,
                // so a blend that builds is not refused for it. A round that runs out at the
                // vertex (the degenerate corner) has no width there and builds, so it is not
                // read.
                // Where every edge of the vertex is blended, the corner is the NxN patch
                // between the blends' crossings on its faces (#32171: a pocket's rim touching
                // the plate's side edge, both rounded). On a face that closes to a point the
                // two blends overlap from the vertex to their crossing, so the patch, where the
                // crossing is found, folds back over both: there is no corner.
                let every_edge_blended = made.as_ref().is_some_and(|c| {
                    matches!(
                        c.kind,
                        FilletCornerKind::ConvexNByN | FilletCornerKind::ConcaveNByN
                    )
                });
                // why that vertex has no corner, for the callers that read the refusal's cause
                let mut closed = None;
                if every_edge_blended
                    || (narrowing_vertex.is_none()
                        && !made
                            .as_ref()
                            .is_some_and(|c| c.kind == FilletCornerKind::Degenerate))
                {
                    // the tightest tangency tolerance of the vertex's solvers, as the corner
                    // takes it
                    let mut tangency_tol_radians = f64::INFINITY;
                    for &edgeuse in &edgeuses {
                        let object =
                            FilletObject::Topology(FilletBody::Target, EntityRef::Edgeuse(edgeuse));
                        let Some(FilletObject::Solver(id)) =
                            executive.fillet_solver_of_edgeuse(object)
                        else {
                            continue;
                        };
                        if let Some(s) = solvers.get(id.0 as usize).and_then(Option::as_ref) {
                            tangency_tol_radians =
                                tangency_tol_radians.min(s.base().tangency_tolerance);
                        }
                    }
                    // a walk the test cannot make notes nothing; cancellation stops the step
                    let closes = tangency_tol_radians.is_finite()
                        && match crate::blend::fillet_corner::p3::face_closes_to_a_point(
                            k,
                            target,
                            &edgeuses,
                            tangency_tol_radians,
                        ) {
                            Ok(closes) => closes,
                            Err(e) if e.is_cancelled() => return Err(e),
                            Err(_) => false,
                        };
                    if closes {
                        *narrowing_vertex = crate::topology::vertex::point(target, vertex).ok();
                        // two walls touching along a line pinch that face: how wide it gets
                        // beside the blend, for the refusal's remedy (a walk the test cannot
                        // make notes nothing)
                        *narrowing_walls_gap =
                            match crate::blend::fillet_corner::p3::walls_touch_beside_closing_face(
                                k,
                                target,
                                vertex,
                                &edgeuses,
                                tangency_tol_radians,
                            ) {
                                Ok(gap) => gap,
                                Err(e) if e.is_cancelled() => return Err(e),
                                Err(_) => None,
                            };
                        if every_edge_blended {
                            made = None;
                            let step = crate::error::blend::CornerStep::EndFaceMitreEdgesTurnBack;
                            let failure =
                                crate::error::blend::BlendFailure::CornerUnbuildable(step);
                            closed = Some(SolidError::blend(OP, failure));
                        }
                    }
                }
                let Some(mut corner) = made else {
                    // The vertex's point feeds the opt-in vertex error note, as the
                    // fork's corrected overload reads it from the vertex itself.
                    unclassified_roll_over = true;
                    let location = crate::topology::vertex::point(target, vertex).ok();
                    return Ok(CornerCreation::Unsupported {
                        location,
                        cause: closed,
                    });
                };
                // the Roll-over's second pass (#10876): its corner at V, where the concave
                // chain meets the cliff, looks for rail ends across the cliff's tangent seam;
                // its other corners are made as in any pass
                corner.roll_over = roll_over_ends.contains(&vertex);
                // (#34108) the End split along a notch's line, as the session's caller asked
                corner.split_at_notch = split_ends_at_notches;
                // #22151: the Mixed corner of a round is a Coons fill, no rolling ball's
                // surface: refused at its vertex, and noted as the Roll-over's cusp, which the
                // caller builds in two passes, B1 first (`rollover::classify_cusp`). Two
                // chamfers meet their faces G0, and their Coons patches are the corner's
                // faces (`calc_mixed_edge_geom`): they still build.
                let round_at_mixed = corner
                    .blend
                    .is_some_and(crate::blend::blend_corner::BlendCorner::is_mixed)
                    && edgeuses.iter().any(|&edgeuse| {
                        let object =
                            FilletObject::Topology(FilletBody::Target, EntityRef::Edgeuse(edgeuse));
                        let Some(FilletObject::Solver(id)) =
                            executive.fillet_solver_of_edgeuse(object)
                        else {
                            return false;
                        };
                        solvers
                            .get(id.0 as usize)
                            .and_then(Option::as_ref)
                            .and_then(|s| s.base().fillet_surface_generator())
                            .is_some_and(|g| {
                                g.fillet_surface_generator_type()
                                    != FilletSurfaceGeneratorType::Linear
                            })
                    });
                if round_at_mixed {
                    // a classification that fails is no Roll-over: the refusal stands
                    if roll_over_classify {
                        let all_eus = corner.all_eus.clone().unwrap_or_default();
                        match crate::blend::blend_corner::rollover::classify_cusp(
                            k, target, vertex, &edgeuses, &all_eus,
                        ) {
                            Ok(Some(found)) => roll_overs.push(found),
                            Err(e) if e.is_unported_or_cancelled() => return Err(e),
                            Ok(None) | Err(_) => unclassified_roll_over = true,
                        }
                    }
                    let location = crate::topology::vertex::point(target, vertex).ok();
                    return Ok(CornerCreation::Refused {
                        location,
                        error: crate::blend::fillet_geom::p1::FilletErrorType::CornerUnsupported,
                        comment: crate::blend::blend_corner::mixed::MIXED_ROUNDS_NOT_BUILT
                            .to_owned(),
                        fit_edge: None,
                        fit: None,
                        refusal: None,
                    });
                }
                // Not the fork's (WR-716, #2345): chamfers meeting at a vertex where every
                // edge is chamfered are the blend corner's chamfer event, closed by their
                // planes, of the session's corner type; refused where that type does not
                // exist there (with no type asked, the type that exists: see
                // `classify_chamfer`); a corner the event declines (an edge not straight, a face
                // not a plane, a chamfer not of constant width) stays the pinned 3x3 one
                if corner.chamfer && corner.kind == FilletCornerKind::ConvexNByN {
                    use crate::blend::blend_corner::chamfer::{classify_chamfer, ChamferClass};
                    let lookup = SweptSessionSolvers {
                        solvers: solvers.as_slice(),
                        executive: Some(executive),
                    };
                    let all_eus = corner.all_eus.clone().unwrap_or_default();
                    match classify_chamfer(
                        k,
                        target,
                        vertex,
                        &all_eus,
                        chamfer_corner,
                        corner.approx_tol_3d,
                        &lookup,
                    )? {
                        ChamferClass::Event(event) => {
                            corner.blend = Some(crate::blend::blend_corner::BlendCorner {
                                event: crate::blend::blend_corner::BlendCornerEvent::Chamfer,
                                turn: crate::blend::blend_corner::BlendTurn::Mitre,
                                end: crate::blend::blend_corner::BlendEnd::OnEndFace,
                            });
                            corner.chamfer_corner = Some(*event);
                        }
                        ChamferClass::Refused(refusal) => {
                            let location = crate::topology::vertex::point(target, vertex).ok();
                            return Ok(CornerCreation::Refused {
                                location,
                                error: refusal.error,
                                comment: refusal.comment,
                                fit_edge: refusal.fit_edge.map(|e| {
                                    FilletObject::Topology(FilletBody::Target, EntityRef::Edge(e))
                                }),
                                fit: refusal.fit,
                                refusal: None,
                            });
                        }
                        ChamferClass::Declined(_) => {}
                    }
                }
                // The fork's (WR-697, 79d4763): three equal rounds of one convexity, every
                // edge there blended, are the blend corner's Ball
                // (SmBlendCorner::ClassifyBall, in SmFilletCorner::Create's three-solver
                // case before the 3x3 corner); a failed classification builds no corner and
                // its error stays with the note of the vertex.
                // Since smlib#125 (278bf77) four or more rounds that one ball touches are
                // the Ball too (ClassifyBall in the NxN case, before ClassifySetBack, where
                // every edge use is a solver's). A chamfer corner's rounds are not
                // circular, so ClassifyBall finds no Ball there before any test that could
                // fail.
                if matches!(
                    corner.kind,
                    FilletCornerKind::ConvexNByN | FilletCornerKind::ConcaveNByN
                ) && corner.all_eus.as_ref().map_or(0, Vec::len) >= 3
                    && corner.solver_eus.as_ref().map_or(0, Vec::len)
                        == corner.all_eus.as_ref().map_or(0, Vec::len)
                    && !corner.chamfer
                {
                    let lookup = SweptSessionSolvers {
                        solvers: solvers.as_slice(),
                        executive: Some(executive),
                    };
                    let all_eus = corner.all_eus.clone().unwrap_or_default();
                    // a vertex asked to be set back is no Ball, by either door: marked
                    // (AddSetBackVertex, IsSetBackVertex) or asked a fill (SetSetBackFill,
                    // which only the Setback builds; solidcore#2365)
                    let set_back = set_back_vertices.contains(&vertex)
                        || crate::blend::blend_corner::setback::set_back_fill_of(
                            set_back_fills,
                            vertex,
                        )
                        .is_some();
                    let event = crate::blend::blend_corner::ball::classify_ball(
                        k, target, vertex, &edgeuses, &all_eus, set_back, &lookup,
                    );
                    match event {
                        Err(cause) => {
                            unclassified_roll_over = true;
                            return unclassified_corner(target, vertex, cause);
                        }
                        Ok(crate::blend::blend_corner::BlendCornerEvent::Ball) => {
                            let mut ball = FilletCorner::new(
                                FilletCornerKind::NByTwo,
                                corner.vertex,
                                corner.solver_eus.clone(),
                                corner.all_eus.clone(),
                                corner.approx_tol_3d,
                                corner.tangency_tol_radians,
                            );
                            ball.blend = Some(crate::blend::blend_corner::BlendCorner {
                                event: crate::blend::blend_corner::BlendCornerEvent::Ball,
                                turn: crate::blend::blend_corner::BlendTurn::Mitre,
                                end: crate::blend::blend_corner::BlendEnd::OnEndFace,
                            });
                            corner = ball;
                        }
                        Ok(_) => {}
                    }
                }
                // Not the fork's (#19089): a 4x3 vertex whose edge not blended is a tangent
                // seam from a plane into a cylinder, the ball of the round beside the seam
                // rolling on across it onto the cylinder (a torus) to the ball touching the
                // cylinder and the other two rounds' faces (a sphere): the support change.
                // The rails beside the seam on the common face run apart there, so the 4x3
                // corner's crossing does not exist.
                if corner.blend.is_none()
                    && corner.kind == FilletCornerKind::FourByThree
                    && !corner.chamfer
                {
                    let lookup = SweptSessionSolvers {
                        solvers: solvers.as_slice(),
                        executive: Some(executive),
                    };
                    let all_eus = corner.all_eus.clone().unwrap_or_default();
                    let solver_eus = corner.solver_eus.clone().unwrap_or_default();
                    let classified =
                        crate::blend::blend_corner::support_ball::classify_support_ball(
                            k,
                            target,
                            vertex,
                            &solver_eus,
                            &all_eus,
                            corner.tangency_tol_radians,
                            &lookup,
                        );
                    match classified {
                        Err(cause) => {
                            unclassified_roll_over = true;
                            return unclassified_corner(target, vertex, cause);
                        }
                        Ok(Some((ring, geometry))) => {
                            corner =
                                crate::blend::blend_corner::support_ball::support_ball_corner_of(
                                    &corner, ring, &geometry,
                                );
                        }
                        Ok(None) => {}
                    }
                }
                // The fork's (smlib#104 61547af): a corner where every edge is blended,
                // three or more, that the blend corner sets back and fills
                // (SmBlendCorner::ClassifySetBack, in SmFilletCorner::Create's NxN case,
                // after the Ball); a failed classification builds no corner and its error
                // stays with the note of the vertex. The others as before.
                if corner.blend.is_none()
                    && matches!(
                        corner.kind,
                        FilletCornerKind::ConvexNByN | FilletCornerKind::ConcaveNByN
                    )
                    && !corner.chamfer
                {
                    let lookup = SweptSessionSolvers {
                        solvers: solvers.as_slice(),
                        executive: Some(executive),
                    };
                    let all_eus = corner.all_eus.clone().unwrap_or_default();
                    let classified = crate::blend::blend_corner::setback::classify_setback(
                        k,
                        target,
                        vertex,
                        &edgeuses,
                        &all_eus,
                        &lookup,
                        crate::math::rad_to_deg(corner.tangency_tol_radians),
                        set_back_fills,
                    );
                    match classified {
                        Err(cause) => {
                            unclassified_roll_over = true;
                            return unclassified_corner(target, vertex, cause);
                        }
                        Ok(class)
                            if class.event
                                == crate::blend::blend_corner::BlendCornerEvent::Setback =>
                        {
                            corner = crate::blend::blend_corner::setback::setback_corner_of(
                                &corner,
                                class.order,
                            );
                        }
                        Ok(_) => {}
                    }
                }
                // solidcore-native (WR-697 addendum; the fork refuses this only in its capi): a
                // corner asked to be set back (SetSetBackFill) that builds no setback at all
                // (neither the Setback nor an N x N corner) would drop it silently, so it is
                // refused, decided from the request and the classification alone (the second
                // door, SetSetBackDist on the made corner, is refused by `do_filleting` on
                // the same `builds_setback`).
                if crate::blend::blend_corner::setback::set_back_fill_of(set_back_fills, vertex)
                    .is_some()
                    && !crate::blend::blend_corner::setback::builds_setback(&corner)
                {
                    let location = crate::topology::vertex::point(target, vertex).ok();
                    return Ok(CornerCreation::Refused {
                        location,
                        error: crate::blend::fillet_geom::p1::FilletErrorType::CornerUnsupported,
                        comment: crate::blend::blend_corner::setback::SETBACK_NOT_BUILT.to_owned(),
                        fit_edge: None,
                        fit: None,
                        refusal: None,
                    });
                }
                // The fork's (WR-697, e647dac): with GetSweptTurns() a blend corner's
                // Turn is Swept, or refused with its reason (SmBlendCorner::Classify); with
                // Auto (not upstream) it is Swept where that classification builds it and
                // stays Mitred where it does not. With per-edge turn overrides
                // (`set_edge_turns`), each Turn corner takes the choice of whichever blended
                // edge at the vertex carries the highest order.
                // (the turn choice is read here only, and only at a Turn: a session that
                // comes to none makes every corner as it would with any other choice)
                if corner.blend.as_ref().is_some_and(|blend| {
                    blend.event == crate::blend::blend_corner::BlendCornerEvent::Turn
                }) {
                    *met_a_turn = true;
                }
                let corner_turn = resolve_turn_choice(target, vertex, &edgeuses, turns, edge_turns);
                if let Some(blend) = corner.blend.as_mut().filter(|blend| {
                    corner_turn != crate::blend::blend_corner::TurnChoice::Mitre
                        && blend.event == crate::blend::blend_corner::BlendCornerEvent::Turn
                }) {
                    let lookup = SweptSessionSolvers {
                        solvers: solvers.as_slice(),
                        executive: Some(executive),
                    };
                    let refusal = crate::blend::blend_corner::swept::classify_swept(
                        k,
                        target,
                        vertex,
                        &edgeuses,
                        corner.all_eus.as_deref().unwrap_or_default(),
                        crate::math::rad_to_deg(corner.tangency_tol_radians),
                        &lookup,
                    );
                    // T-5606: Auto made this corner other than the Mitre would (swept, or
                    // failing the swept construction), unless it fell back to the Mitre
                    if corner_turn == crate::blend::blend_corner::TurnChoice::Auto
                        && !matches!(refusal, Ok(Some(_)))
                    {
                        *auto_turn_asked = true;
                    }
                    let refusal = refusal?;
                    match refusal {
                        None => blend.turn = crate::blend::blend_corner::BlendTurn::Swept,
                        // Auto: the Turn the Swept construction does not build is Mitred
                        Some(_) if corner_turn == crate::blend::blend_corner::TurnChoice::Auto => {}
                        Some(refusal) => {
                            let location = crate::topology::vertex::point(target, vertex).ok();
                            return Ok(CornerCreation::Refused {
                                location,
                                error: refusal.error,
                                comment: refusal.comment,
                                fit_edge: refusal.fit_edge.map(|e| {
                                    FilletObject::Topology(FilletBody::Target, EntityRef::Edge(e))
                                }),
                                fit: None,
                                refusal: refusal.refusal,
                            });
                        }
                    }
                }
                let id = FilletCornerId(
                    u32::try_from(corners.len()).map_err(|_| invalid("too many corners"))?,
                );
                corners.push(corner);
                Ok(CornerCreation::Created(FilletObject::Corner(id)))
            };
            self.executive
                .create_fillet_corners_recording_vertex_errors(
                    k,
                    |k, executive, vertex, edgeuses| {
                        let made = create(k, executive, vertex, edgeuses);
                        if made.is_ok() {
                            completed_corners += 1;
                        }
                        made
                    },
                    error_info,
                )
        };
        // A partial list must never authorize splitting the blend: a corner not classified
        // as a Roll-over still needs its original refusal, including at an edge's far end.
        if unclassified_roll_over || completed_corners != expected_corners {
            roll_overs.clear();
        }
        if completed_corners == expected_corners {
            if let Some(refusal) = roll_over_refusal {
                return Err(refusal);
            }
        }
        created?;
        // Not the fork's (#17346 / solidcore#2546): upgrade Join pairs flanking a tighter
        // same-convexity vertical cylinder (r < R) to TightCornerJoin once geometric room is
        // proved on the base face, both flanking edges, and both vertical seam edges.
        let SessionObjects {
            target,
            solvers,
            corners,
            ..
        } = &mut self.objects;
        let live: Vec<(FilletSolverId, bool, &FilletSolver)> = solvers
            .iter()
            .enumerate()
            .filter_map(|(index, slot)| {
                let solver = slot.as_ref()?;
                let id_u32 = u32::try_from(index).ok()?;
                let (rolls, law) = ball_regular::rolls_a_ball(solver);
                Some((FilletSolverId(id_u32), rolls && !law, solver.base()))
            })
            .collect();
        crate::blend::blend_corner::tight_corner::classify_tight_corners(
            k, target, &live, corners,
        )?;
        self.plan_end_supports(k)
    }

    /// Build one actual `NByOne` corner's pseudo-topology.
    ///
    /// This is a single-corner operation: the executive interleaves topology and
    /// vertex geometry per corner, so this does not batch-reorder those stages.
    ///
    /// # Errors
    /// Unresolved corner/solver identities or the real concrete topology producer's errors.
    pub fn make_nx1_corner_topology(&mut self, k: &Kernel, id: FilletCornerId) -> Result<()> {
        self.objects
            .make_nx1_corner_topology(k, id, &mut self.executive)
    }

    /// Build one corner's pseudo-topology by its class (`SmFilletCorner::MakeCornerTopology`,
    /// virtual): the dispatch the executive's corner-vertex loop runs per corner, so an
    /// `NByOne` corner builds as [`FilletSession::make_nx1_corner_topology`] and a blend
    /// corner (the closed Turn among them, #2349) by its event.
    ///
    /// # Errors
    /// Unresolved corner/solver identities or the corner's topology producer's errors.
    pub fn make_corner_topology(&mut self, k: &mut Kernel, id: FilletCornerId) -> Result<()> {
        self.objects
            .vertices_make_topology(k, FilletObject::Corner(id), &mut self.executive)
    }

    /// Calculate one ordinary `NByOne` corner's vertices using its retained solver.
    ///
    /// This follows the shared corner loop, actual derived solver operations and
    /// geometry-owned offset surfaces. Variable-law adjustment remains unwired.
    ///
    /// # Errors
    /// Actual topology/solver resolution errors, native calculation failures, or a
    /// genuine unsupported live-context dependency reached by the calculation.
    pub fn calc_nx1_corner_vert_geom(&mut self, k: &Kernel, id: FilletCornerId) -> Result<()> {
        self.objects.calc_nx1_corner_vert_geom(k, id)
    }

    /// Run the actual executive corner-vertex component in native corner order.
    ///
    /// Each corner's topology, calculation flag and vertex geometry complete before
    /// the next corner starts. Ordinary `NByOne`, `NByTwo` and convex `NxN` corners are
    /// supported (a mixed-convexity 4x2, tangent 4x2 or blending Nx2 adjustment stays
    /// unported); other concrete corner context remains unported. Smoothing and later adjustment are separate.
    ///
    /// # Errors
    /// Actual corner operations or lookups, with native failure metadata retained.
    pub fn create_corner_vertices(&mut self, k: &mut Kernel) -> Result<()> {
        self.executive.create_corner_vertices(k, &mut self.objects)
    }

    /// Run post-vertex corner topology adjustment on the actual retained objects.
    ///
    /// Ordinary nondegenerate corners use the inherited native base operation.
    /// Degenerate mutation and other concrete adjustment contexts remain unported.
    ///
    /// # Errors
    /// Actual point/state lookup failures or missing concrete mutation context.
    pub fn adjust_corner_topology(&mut self, k: &mut Kernel) -> Result<()> {
        self.executive.adjust_corner_topology(k, &mut self.objects)
    }

    /// Calculate one retained solver's fillet geometry using its actual context.
    ///
    /// Call after the executive's complete corner-vertex and adjustment stages.
    /// Constant-radius operations use the same owned solver, endpoint corners and
    /// pseudo-B-rep; unsupported concrete operation contexts remain explicit. A solver
    /// with a planned end gets its pieces here as in the executive's stage
    /// ([`Self::calculate_solver_geometry`]), which is why the kernel is taken mutably.
    ///
    /// # Errors
    /// Actual solver/corner resolution, native geometry failures or missing callees.
    pub fn calc_solver_geometry(&mut self, k: &mut Kernel, id: FilletSolverId) -> Result<()> {
        self.objects
            .calc_solver_geometry(k, id, &mut self.executive)
    }

    /// Calculate all actual solver geometries through the shared executive stage.
    ///
    /// # Errors
    /// Actual solver failures with native failure metadata, or missing dependencies.
    pub fn calculate_solver_geometry(&mut self, k: &mut Kernel) -> Result<()> {
        self.executive
            .calculate_solver_geometry(k, &mut self.objects)
    }

    /// Complete every corner's post-surface geometry in native corner order.
    /// Tangent adjustment and repeated vertex calculation precede each edge loop.
    ///
    /// # Errors
    /// Actual geometry failures or unsupported concrete operation contexts.
    pub fn calculate_corner_edges(&mut self, k: &mut Kernel) -> Result<()> {
        self.executive.calculate_corner_edges(k, &mut self.objects)
    }

    /// Trim the actual solvers' rail curves after all corner geometry is complete.
    ///
    /// # Errors
    /// Actual solver/geometry lookup or native trimming failures.
    pub fn trim_solver_rails(&mut self, k: &mut Kernel) -> Result<()> {
        self.executive.trim_solver_rails(k, &mut self.objects)
    }

    /// Run the executive's smooth-sequence prelude on its retained solvers.
    ///
    /// # Errors
    /// Pending corner entries (when `create_corners` has not run yet) or smooth-sequence
    /// curve construction errors.
    pub fn process_smooth_edge_sequences(&mut self, k: &mut Kernel) -> Result<()> {
        self.objects.creation_smooth(k, &mut self.executive)
    }

    /// Classify real solver rails and repair any adjusted corners in native order.
    ///
    /// # Errors
    /// Real classification/recovery failures, or a genuine missing recovery context.
    pub fn classify_solver_rails(&mut self, k: &mut Kernel) -> Result<()> {
        self.executive.classify_solver_rails(k, &mut self.objects)
    }

    /// Classify rails through the same shared stage and return actual adjusted-corner IDs.
    /// The referenced corners remain retained in this session after their repair.
    ///
    /// # Errors
    /// The same operation failures as [`Self::classify_solver_rails`].
    pub fn classify_solver_rails_with_adjusted(
        &mut self,
        k: &mut Kernel,
    ) -> Result<Vec<FilletObject>> {
        self.executive
            .classify_solver_rails_with_adjusted(k, &mut self.objects)
    }

    /// Allocate the actual intermediate B-rep and construct its corner and solver faces.
    ///
    /// # Errors
    /// Native face-construction failures, or a genuine missing corner-patch context.
    pub fn build_fillet_faces(&mut self, k: &mut Kernel) -> Result<()> {
        self.executive
            .build_fillet_faces(k, &mut self.objects)
            .map(|_| ())
    }

    /// The actual intermediate face body, absent until its native allocation stage.
    #[must_use]
    pub fn intermediate_brep(&self) -> Option<&Brep> {
        self.objects.intermediate.as_ref()
    }

    /// Borrow the actual fillet surface from its current owned or face-managed location.
    ///
    /// # Errors
    /// Missing geometry, an unavailable owning body, a foreign issued domain, or a
    /// partial face whose installed surface no longer exists.
    pub fn fillet_surface(
        &self,
        geom: crate::blend::fillet_geom::p1::FilletGeomId,
    ) -> Result<Option<&Surface>> {
        self.objects.fillet_surface(geom)
    }

    /// Resolve topology in the actual intermediate body's issued identity domain.
    ///
    /// # Errors
    /// The intermediate body has not been allocated or has no issued identity.
    pub fn intermediate_identity(
        &self,
        entity: EntityRef,
    ) -> Result<crate::geom::object::ObjectRef> {
        self.objects.intermediate_identity(entity)
    }

    /// Attach the real executive edge attribute and stitch the actual intermediate body.
    /// Successful counts and gaps describe this operation; failures retain prior mutations.
    ///
    /// # Errors
    /// Native stitching failure or a genuine missing mutation-context capability.
    pub fn stitch_fillet_faces(&mut self, k: &mut Kernel) -> Result<StitchAttempt> {
        self.executive
            .stitch_fillet_faces(k, &mut self.objects, FilletObject::IntermediateBrep)
    }

    /// Shrink the actual surface-owner face of each solver's first geometry.
    /// This component does not change the caller's Boolean/fillet context flags.
    ///
    /// # Errors
    /// Missing actual ownership or shrink context; ordinary native shrink errors
    /// are ignored by the shared executive algorithm.
    pub fn shrink_fillet_faces(&mut self, k: &mut Kernel) -> Result<()> {
        self.executive.shrink_fillet_faces(k, &mut self.objects)
    }

    /// Run the complete native intermediate fillet-body construction algorithm
    /// after solver setup and [`Self::create_corners`].
    /// This constructor ends after attribute attachment and stitching; it does not
    /// merge the intermediate body into the target or complete the public fillet API.
    ///
    /// # Errors
    /// The original stage error or genuine missing live capability, retaining its
    /// actual mutation prefix. Optional error information is assigned only on success.
    pub fn create_fillet_brep(
        &mut self,
        k: &mut Kernel,
        error_info: Option<&mut ErrorInfo<FilletObject>>,
    ) -> Result<()> {
        let res = self
            .executive
            .create_fillet_brep(k, &mut self.objects, error_info);
        self.objects.band_cut_cache = None;
        res
    }

    /// `GetPreviewFilletSurfaces`: `CreateFilletCorners` (its default null error info),
    /// then [`FilletExecutive::preview_fillet_geometry`], then the fillet surface of each
    /// retained solver's fillet geometries in order (`GetFilletGeoms`), `None` for a
    /// geometry without one (upstream adds the null pointer). The surfaces are exact
    /// copies: the session's geometries keep the originals, which upstream hands out
    /// (and never frees).
    ///
    /// # Errors
    /// Those of [`Self::create_corners`] and the preview stages, retaining their
    /// mutations.
    pub fn preview_fillet_surfaces(&mut self, k: &mut Kernel) -> Result<Vec<Option<Surface>>> {
        // NER(m_pTargetBrep) comes first upstream; a session always has its target
        self.create_corners(k, None)?;
        self.executive
            .preview_fillet_geometry(k, &mut self.objects)?;
        let mut surfaces = Vec::new();
        let mut index = 0;
        while let Some(solver) = self.executive.solvers.get(index).copied() {
            let FilletObject::Solver(id) = solver else {
                return Err(invalid("preview solver is not an actual solver"));
            };
            for geom in self.objects.solver(id)?.base().fillet_geoms() {
                let surface = self.objects.fillet_surface(geom)?;
                surfaces.push(surface.map(Surface::clone_for_evaluation).transpose()?);
            }
            index += 1;
        }
        Ok(surfaces)
    }

    /// Map actual pseudo fillet edges to the constructed intermediate body's edges.
    /// The native mapping algorithm reads candidate raw intervals without repairing them.
    ///
    /// # Errors
    /// Native curve-evaluation/mapping errors, preserving prior mappings and error notes.
    pub fn set_fillet_brep_edge_map(&mut self, k: &mut Kernel) -> Result<()> {
        self.executive
            .set_fillet_brep_edge_map(k, &mut self.objects)
    }

    /// Load this actual solver through the native executive algorithm.
    ///
    /// # Errors
    /// The real loader's surface, cache, topology or lifecycle errors; prior writes remain.
    pub fn load_solver(&mut self, k: &Kernel, solver: FilletSolverId) -> Result<()> {
        let result =
            self.executive
                .load_fillet_solver(k, &mut self.objects, FilletObject::Solver(solver));
        self.sync_self_intersection_handler();
        result
    }

    /// `SetSelfIntersectionHandler`: retain `handler` as the executive's handler,
    /// which every loaded solver reads through its executive.
    pub fn set_self_intersection_handler(&mut self, handler: Option<MakeSurfaceBlendSih>) {
        self.objects.self_intersection_handler = handler;
        // the executive holds one handler
        self.objects.curve_blend_self_intersection_handler = None;
        self.executive
            .set_self_intersection_handler(handler.map(|_| FilletObject::SelfIntersectionHandler));
        self.sync_self_intersection_handler();
    }

    /// `SetSelfIntersectionHandler` with an `SmMakeCurveBlendSIH`: retain `handler`
    /// as the executive's (only) handler, replacing a surface-blend one, so every
    /// `FlushCurve` of a loaded solver runs its `SmoothOutIntersection`.
    pub fn set_curve_blend_self_intersection_handler(
        &mut self,
        handler: Option<MakeCurveBlendSih>,
    ) {
        self.objects.self_intersection_handler = None;
        self.objects.curve_blend_self_intersection_handler = handler;
        self.executive
            .set_self_intersection_handler(handler.map(|_| FilletObject::SelfIntersectionHandler));
        self.sync_self_intersection_handler();
    }

    /// The retained self-intersection handler (`m_pSelfIntersectionHandler`).
    #[must_use]
    pub const fn self_intersection_handler(&self) -> Option<MakeSurfaceBlendSih> {
        self.objects.self_intersection_handler
    }

    /// Make every solver with an executive see the retained handler, as upstream
    /// solvers read `m_pExecutive->m_pSelfIntersectionHandler` on each use.
    pub(super) fn sync_self_intersection_handler(&mut self) {
        let algorithm = self
            .objects
            .self_intersection_handler
            .as_ref()
            .map(MakeSurfaceBlendSih::algorithm_type);
        let curve_blend = self.objects.curve_blend_self_intersection_handler;
        let algorithm = algorithm.or_else(|| curve_blend.map(|h| h.algorithm_type()));
        for solver in self.objects.solvers.iter_mut().flatten() {
            let base = solver.base_mut();
            if base.executive.is_some() {
                base.executive_self_intersection_handler = algorithm;
                base.executive_curve_blend_sih = curve_blend;
            }
        }
    }

    /// `GetFilletErrorInfo`: what the executive recorded of its last failure
    /// (`SmFilletErrorInfo`; the code is the `SmFilletErrorType` value, `FilletErrorType::NoRoom` = 8 for the
    /// fork's `SM_FILERR_NO_ROOM`).
    #[must_use]
    pub const fn error_info(&self) -> &ErrorInfo<FilletObject> {
        &self.executive.error
    }

    /// Where the executive noted its last failure, on the caller's body, as the typed failure
    /// record names it ([`crate::error::Site`]): the error info's filleted edge, side face (else
    /// end face) and filleted vertex where each is topology of the target body (an object of
    /// an intermediate body names nothing), and its point. A no-room refusal noted without a
    /// site (`ErrorInfo::no_room_without_site`) names none: the record's site fields are
    /// then an earlier failure's. Reading it changes nothing.
    #[must_use]
    pub fn error_site(&self) -> crate::error::Site {
        use crate::error::{Site, TargetEdge, TargetFace, TargetVertex};
        let info = &self.executive.error;
        // a no-room refusal noted without a site: what the record holds is an earlier
        // failure's
        if info.no_room_without_site
            && info.code == crate::blend::fillet_geom::p1::FilletErrorType::NoRoom as i32
        {
            return Site::default();
        }
        // `Site` is the kernel's and not exhaustive: filled field by field from outside it.
        let mut site = Site::default();
        site.edge = info.edge.as_ref().and_then(TargetEdge::of_fillet_object);
        site.face = info
            .side_face
            .as_ref()
            .and_then(TargetFace::of_fillet_object)
            .or_else(|| {
                info.end_face
                    .as_ref()
                    .and_then(TargetFace::of_fillet_object)
            });
        site.vertex = info
            .vertex
            .as_ref()
            .and_then(TargetVertex::of_fillet_object);
        site.at = info.location;
        site
    }

    /// The fork's `SetSweptTurns` (smlib#79 step 4b; WR-697): a blend corner's Turn (two rounds of one
    /// convexity that turn at a sharp side edge) is Swept, its corner face the rounds' end
    /// section revolved about the side edge (an exact torus), instead of Mitred; a Swept
    /// turn the blend corner does not build is refused with its reason. Set it before
    /// [`Self::do_fillet`] (the corners are made there).
    pub fn set_swept_turns(&mut self, swept: bool) {
        self.set_turns(if swept {
            crate::blend::blend_corner::TurnChoice::Swept
        } else {
            crate::blend::blend_corner::TurnChoice::Mitre
        });
    }

    /// How the blend corners' Turns are made ([`crate::blend::blend_corner::TurnChoice`]):
    /// Mitred (the default), Swept (refused where the Swept construction does not build, as
    /// [`Self::set_swept_turns`]), or Auto, each Turn Swept where it builds and Mitred where
    /// not. Set it before [`Self::do_fillet`] (the corners are made there).
    pub fn set_turns(&mut self, turns: crate::blend::blend_corner::TurnChoice) {
        self.objects.turns = turns;
    }

    /// Not upstream: per-edge (and optionally per-vertex) turn overrides
    /// `(edge, vertex, turn, order)` read when corners are created. An entry with `vertex == None`
    /// applies to both ends of `edge`; `Some(v)` applies only when resolving a `Turn` corner at
    /// `v`. At a two-round `Turn` corner, the corner takes the [`TurnChoice`] of whichever
    /// matching blended edge meeting at its vertex carries the highest `order` (ties broken
    /// deterministically), falling back to [`Self::set_turns`] when none of the corner's edges
    /// is listed. Set before [`Self::create_corners`] / [`Self::do_fillet`].
    pub fn set_edge_turns(
        &mut self,
        edge_turns: Vec<(
            EdgeId,
            Option<VertexId>,
            crate::blend::blend_corner::TurnChoice,
            u32,
        )>,
    ) {
        self.objects.edge_turns = edge_turns;
    }

    /// Not upstream (#10876): note the blend corner's Roll-over corners
    /// ([`crate::blend::blend_corner::rollover::classify_roll_over`]) that the corners step
    /// refuses as a convex and a concave round meeting at four edges; read them with
    /// [`Self::roll_overs`]. The refusal is unchanged: the caller builds the event in two
    /// passes. Off by default. Set it before [`Self::create_corners`].
    pub fn set_roll_over_classify(&mut self, classify: bool) {
        self.objects.roll_over_classify = classify;
    }

    /// Not upstream (#16404): the point of the first vertex where the corners step found a
    /// face beside a blended edge closing to a point, so that no blend of any size fits there;
    /// `None` where it found none.
    #[must_use]
    pub fn narrowing_vertex(&self) -> Option<crate::math::Point3> {
        self.objects.narrowing_vertex
    }

    /// Not upstream (T-5710): where the face closing to a point at [`Self::narrowing_vertex`]
    /// lies between two walls that touch along a line through that vertex, the widest that face
    /// is beside the blend (the far ends of its two edges from the other edge); `None` otherwise.
    #[must_use]
    pub fn narrowing_walls_gap(&self) -> Option<f64> {
        self.objects.narrowing_walls_gap
    }

    /// Not upstream (T-5606): whether the corners step built a Turn corner whose choice was
    /// Auto other than as the Mitre: swept, or stopped by the swept construction's failure.
    /// `false` where every such corner fell back to the Mitre, or there was none: the session
    /// with those turns mitred is this one.
    #[must_use]
    pub fn auto_turn_asked(&self) -> bool {
        self.objects.auto_turn_asked
    }

    /// Not upstream: whether the corners step came to a blend corner whose event is a Turn.
    /// The turn choices ([`Self::set_turns`], [`Self::set_edge_turns`]) are read at such a
    /// corner only, so where it came to none (made every corner, or stopped first) the
    /// session with any other choices is this one, up to where this one stopped.
    #[must_use]
    pub fn met_a_turn(&self) -> bool {
        self.objects.met_a_turn
    }

    /// Not upstream (#10876): the Roll-over corners noted by the corners step
    /// ([`Self::set_roll_over_classify`]), in vertex order. Empty if collection stopped
    /// before every vertex was checked or a corner had no classification, so a partial list
    /// cannot authorize splitting the blend.
    #[must_use]
    pub fn roll_overs(&self) -> &[crate::blend::blend_corner::rollover::RollOver] {
        &self.objects.roll_overs
    }

    /// Not upstream (#22798): where the band check refused the blends only because bands
    /// cross past free ends of their edges (two edges that share no vertex and end on a face
    /// beyond, their rails running on past those ends and crossing on the face they share,
    /// as on the top of a block whose corners a sphere trims), the target edges of each such
    /// pair, two by two in the check's order; empty otherwise. Each pair's blends, built one
    /// after the other, meet where their surfaces cross: the later one runs on into the
    /// earlier one's face and the two are trimmed at their mitre there.
    #[must_use]
    pub fn bands_crossing_past_ends(&self) -> &[EdgeId] {
        &self.objects.bands_crossing_past_ends
    }

    /// Not upstream (#19967): where the band check refused the blends only for bands that
    /// overlap near free ends of both their edges, and not near their other ends, or cross past
    /// them: each such pair's target edges, two by two; empty otherwise.
    #[must_use]
    pub fn bands_meeting_at_free_ends(&self) -> &[EdgeId] {
        &self.objects.bands_meeting_at_free_ends
    }

    /// Not upstream (#24996): the pairs of blends, two by two, one of whose rails lies on the
    /// other's run-on (the part its trace extends past a free end of its edge, for the merge to
    /// cut), as on collinear edges either side of a notch rounded at one radius: the two blends
    /// are one surface there. The band check passes them, and most merge as one; where both
    /// run-ons cut the faces at an end along one curve, the merge cannot relate it twice and
    /// the session fails. Neither band reaches the other, so built one after the other they
    /// take off what both together do.
    #[must_use]
    pub fn run_ons_along_rails(&self) -> &[EdgeId] {
        &self.objects.run_ons_along_rails
    }

    /// Not upstream (#10876): the session is the blend corner's Roll-over's second pass, the
    /// concave chain (B2's remainder with B1's end arc on its end face), handed the first
    /// pass's faces, with `ends` its vertices V where the chain meets the cliff
    /// ([`crate::blend::blend_corner::rollover::concave_chain_ends`]). Its blends' concave
    /// overflow across the cliff is accepted, built as a cliff overflow and trimmed at the
    /// creases (with `fixes.fillet_cliff_overflow` and
    /// `fixes.fillet_refuse_rails_leaving_faces`), and its corners at the vertices of `ends`
    /// (only those) look for a rail's end across the cliff's tangent seam. Empty `ends`: not
    /// the second pass (the default). Set it before [`Self::create_corners`].
    pub fn set_roll_over_pass(&mut self, ends: Vec<VertexId>) {
        self.executive.set_roll_over_pass(!ends.is_empty());
        self.objects.roll_over_ends = ends;
    }

    /// Not upstream: the session builds the pieces of edges split where their ball's contact
    /// crosses a tangent seam ([`crate::blend::contact_crossings`]). Only then do its solvers
    /// take the roll-over's and corners' handling of a piece's end on that seam
    /// ([`crate::blend::fillet_solver::p1::FilletSolver::seam_split`]); every other session
    /// rolls over and builds corners as before. Off by default. Set it before
    /// [`Self::create_corners`], which rolls the rounds over.
    pub fn set_seam_split(&mut self, on: bool) {
        self.executive.seam_split = on;
    }

    /// Not the fork's (owner 2026-12-06: overflow builds): whether a concave blend (one that
    /// adds material) whose rail runs off its face across convex rims is trimmed by the
    /// planar walls beyond them (keep-surface overflow) instead of refused as a concave
    /// overflow. On by default; the ops blend turns it off only to build again a blend that
    /// took the trim ([`Self::took_concave_overflow_trim`]) and then failed, so it gets the
    /// refusal it had before the trim. Set it before [`Self::do_filleting`].
    pub fn set_concave_overflow_trim(&mut self, on: bool) {
        self.executive.concave_overflow_trim = on;
    }

    /// Whether a lone round bigger than a face beside its edge keeps that face's far edge
    /// (`true`: the ball touches the edge and stays tangent to the other face,
    /// [`crate::blend::fillet_outline`]) or rolls past it on the face continued and is trimmed
    /// at its crease (`false`, the default, how designs saved before #30466 were built, and
    /// what a session nobody asks does: a reblend after a moved face, a sub-session).
    ///
    /// Whether it is on.
    #[must_use]
    pub fn keeps_edges(&self) -> bool {
        self.executive.keep_edges
    }

    /// Sets it. Set it before
    /// [`Self::create_corners`], which decides it.
    pub fn set_keep_edges(&mut self, keep: bool) {
        self.executive.keep_edges = keep;
    }

    /// Not upstream (tangency-labs/solidcraft#34108): whether an Nx1 End whose two side edges
    /// lie on two faces meeting at the vertex along a straight notch edge is built split along
    /// the notch's line, each part of its cap on its own face. Off (the default): the End keeps
    /// its cap on one face, as every round that builds so is built. A caller turns it on to
    /// build again a round whose first construction left no valid body (the ops blend, after
    /// its pointer check failed). Set it before [`Self::create_corners`], which reads it.
    pub fn set_split_ends_at_notches(&mut self, split: bool) {
        self.executive.split_ends_at_notches = split;
    }

    /// Not upstream (tangency-labs/solidcraft#36577): the tolerance the blends are approximated to
    /// is `factor` times the one worked out from their edges (1, the default). A caller sets
    /// more to build again a blend whose pieces missed each other at a corner by little more
    /// than the tolerance. Set it before preparing the blends.
    pub fn set_tolerance_factor(&mut self, factor: f64) {
        self.executive.tolerance_factor = factor;
    }

    /// Whether chamfers are made as designs saved before their sizes were measured exactly were
    /// built (`on`): a knife edge's chamfer is the chord between the contacts of the ball of
    /// radius its distance, equal distances only. Off (the default), the sizes asked: a knife
    /// edge's distances are measured along its faces from the edge, as on any other edge
    /// ([`crate::blend::chamfer_section::knife`]). Set it before preparing the chamfers.
    pub fn set_chamfers_as_before(&mut self, on: bool) {
        self.objects.measure = if on {
            ChamferMeasure::AsBefore
        } else {
            ChamferMeasure::Exact
        };
    }

    /// Whether this session's blends took the trim of [`Self::set_concave_overflow_trim`]
    /// (a rail's run off its face handed to the walls beyond it), whatever the session's
    /// outcome.
    #[must_use]
    pub fn took_concave_overflow_trim(&self) -> bool {
        self.executive.took_concave_overflow_trim
    }

    /// How chamfers meeting at a vertex where every edge is chamfered close the corner
    /// (the blend corner's chamfer event, WR-716): the Mitre (the chamfer planes run on to
    /// meet each other) or the Facet (one plane through the rails' crossings), refused
    /// where the asked type does not exist; at four or more chamfers either ask gives the
    /// patch or (crossings in one plane) the Facet, as unset. Unset, the corner is the Mitre where it exists,
    /// at four or more chamfers the patch or (crossings in one plane) the Facet, and
    /// otherwise the pinned corner, never a refusal of the type (`classify_chamfer`). Three
    /// chamfers of both convexities are the exception: the pinned corner builds nothing
    /// there, so where their mitre point is outside the corner they are refused with the fit
    /// whether a type was set or not. It
    /// overrides the corner's bevel flag ([`Self::set_corner_bevel`]) at
    /// such a corner. Set it before [`Self::do_fillet`] (the corners are made there).
    pub fn set_chamfer_corner(&mut self, corner: crate::blend::blend_corner::BlendChamferCorner) {
        self.objects.chamfer_corner = Some(corner);
    }

    /// The fork's `AddSetBackVertex` (smlib#79 step 4c; WR-697): the caller sets
    /// `vertex` back (its corner's setback distance, set after the corners are made), so
    /// no Ball is built there (`IsSetBackVertex`, read by `SmBlendCorner::ClassifyBall`).
    /// Between planes, with a setback set on its corner ([`Self::set_corner_setback`], its
    /// ease with [`Self::set_corner_ease`]), the corner is then the blend corner's Setback,
    /// decided when the corners are filleted and filled as one asked with
    /// [`Self::set_set_back_fill`]; without one it stays the N x N corner (not the fork,
    /// solidcore#2933).
    /// Add it before [`Self::do_fillet`].
    pub fn add_set_back_vertex(&mut self, vertex: VertexId) {
        self.objects.set_back_vertices.push(vertex);
    }

    /// The fork's `SetSetBackFill` (smlib#104 61547af): the corner at `vertex` set back
    /// `setback` along each of its edges, with an ease `ease` before it (0: none): asked
    /// before [`Self::do_fillet`], which then makes that corner the blend corner's Setback
    /// (the vertex is no Ball, as one marked with [`Self::add_set_back_vertex`] is not),
    /// filled by the setback split, where it can.
    /// Left `open`, a G1 corner is the Setback's hole (its spring curves, no fill, ef57570);
    /// only a G2 corner (eased, or curvature-continuous sections) stays the fill's patches
    /// the caller removes. A corner asked for here that is not the Setback is refused
    /// (`CornerUnsupported`), except an N x N corner, which ignores the request as before
    /// (it builds a setback given with [`Self::set_corner_setback`] on its own setback
    /// path). Without the flag it changes nothing.
    pub fn set_set_back_fill(&mut self, vertex: VertexId, setback: f64, ease: f64, open: bool) {
        self.objects
            .set_back_fills
            .push(crate::blend::blend_corner::setback::SetBackFill {
                vertex,
                setback,
                ease,
                open,
            });
    }

    /// Not the fork (solidcore#2933): each N x N corner at a vertex marked set back
    /// ([`Self::add_set_back_vertex`]) with a setback set on it ([`Self::set_corner_setback`],
    /// its ease with [`Self::set_corner_ease`]) is classified where its setback is first read,
    /// before any corner's geometry is made: by `classify_setback` with that setback asked as
    /// its vertex's fill. The setback is not known when [`Self::create_corners`] classifies the
    /// corners: it is set on a made corner, by its identity (the fork's `SetSetBackDist`), and
    /// every caller sets it after the corners are made: `solidcore-ops`' `blend::pass` makes
    /// them and `blend::corners` sets it, SolidCraft's `smlib::core::blend` likewise
    /// (`blend_edges_stopping`, then `corners`), and the goldens runner's
    /// `setback_fillet_edges`. Where the corner is the Setback it takes the N x N
    /// corner's place, with its fill asked as [`Self::set_set_back_fill`] asks one; elsewhere
    /// (a corner `classify_setback` does not take, no setback set) it stays the N x N corner.
    ///
    /// Likewise a corner that is the Setback already (rounds of unequal radii, or
    /// curvature-continuous sections, which [`Self::create_corners`] classifies without being
    /// asked), marked or not, with a setback set on it: that setback, with its ease, is asked
    /// as its vertex's fill, so the corner builds it (or refuses it, naming one that builds:
    /// `make_setback_topology`) instead of the rule's setbacks, which read no setback set on
    /// the made corner (#16408). It is classified again with the fill asked, as the fill's
    /// order follows the ease. The one Setback that cannot take the ask is one beside a curved
    /// face asked an ease (its fill is G1 only, `classify_setback`): that corner is returned,
    /// for the session to refuse rather than build the rule's setbacks without the ask.
    ///
    /// # Errors
    /// Those of the classification.
    pub(super) fn set_back_marked_corners(&mut self, k: &Kernel) -> Result<Option<VertexId>> {
        use crate::blend::blend_corner::setback::{
            classify_setback, set_back_fill_of, setback_corner_of, SetBackFill, SetbackCorner,
        };
        let SessionObjects {
            target,
            solvers,
            corners,
            set_back_vertices,
            set_back_fills,
            ..
        } = &mut self.objects;
        let lookup = SweptSessionSolvers {
            solvers: solvers.as_slice(),
            executive: Some(&self.executive),
        };
        for corner in corners.iter_mut() {
            let Some(vertex) = corner.vertex else {
                continue;
            };
            let setback = corner.set_back_dist;
            // the Setback already (#16408), or an N x N corner a mark keeps from the Ball
            let is_setback = corner
                .blend
                .is_some_and(crate::blend::blend_corner::BlendCorner::is_setback);
            let marked_nxn = matches!(
                corner.kind,
                FilletCornerKind::ConvexNByN | FilletCornerKind::ConcaveNByN
            ) && corner.blend.is_none()
                && set_back_vertices.contains(&vertex);
            if !(is_setback || marked_nxn)
                || corner.chamfer
                || setback.is_nan()
                || setback <= 0.0
                || set_back_fill_of(set_back_fills, vertex).is_some()
            {
                continue;
            }
            let fill = SetBackFill {
                vertex,
                setback,
                ease: if corner.ease_dist > 0.0 {
                    corner.ease_dist
                } else {
                    0.0
                },
                open: false,
            };
            let mut asked = set_back_fills.clone();
            asked.push(fill);
            let class = classify_setback(
                k,
                target,
                vertex,
                corner.solver_eus.as_deref().unwrap_or_default(),
                corner.all_eus.as_deref().unwrap_or_default(),
                &lookup,
                crate::math::rad_to_deg(corner.tangency_tol_radians),
                &asked,
            )?;
            if class.event != crate::blend::blend_corner::BlendCornerEvent::Setback {
                if is_setback {
                    return Ok(Some(vertex));
                }
                continue;
            }
            if is_setback {
                // its fill's order with the ease asked (2 with one, as created without it)
                corner.setback = Some(SetbackCorner::with_order(class.order));
            } else {
                *corner = setback_corner_of(corner, class.order);
            }
            set_back_fills.push(fill);
        }
        Ok(None)
    }

    /// The fork's `GetFitSetBack` (smlib#104 f1d81f4): with a setback corner refused as too
    /// short for a convex fill (`FilletErrorType::NoRoom`), the least setback that builds
    /// one: `> 0`, `0` when none does, `< 0` when not that cause.
    #[must_use]
    pub fn fit_setback(&self) -> f64 {
        self.executive.fit_setback
    }

    /// Not the fork's (SolidCraft #27832): the open bound the fit of [`Self::fit_size`] is the
    /// fit margin under (`FilletExecutive::fit_open_limit`): no size at or past it builds.
    /// `None` where the fit is not such a bound less its margin.
    #[must_use]
    pub fn fit_open_limit(&self) -> Option<f64> {
        self.executive.fit_open_limit()
    }

    /// Not the fork's: whether the blends were refused for taking polygon faces whole
    /// exactly at their limit ([`FilletExecutive::polygons_at_their_limit`]): every such face
    /// a point or a segment within the edges' tolerance, none taken past it.
    #[must_use]
    pub fn polygons_taken_at_their_limit(&self) -> bool {
        self.executive.polygons_at_their_limit
    }

    /// Not the fork's: whether the blends take some polygon face nearly whole, a strip of it
    /// narrower than the fit margin left, none past its limit
    /// ([`FilletExecutive::polygons_near_their_limit`]).
    #[must_use]
    pub fn polygons_near_their_limit(&self) -> bool {
        self.executive.polygons_near_their_limit
    }

    /// `GetFitRadius`, `GetFitEdge`, `GetFitKind` (the fork's, tangency-labs/smlib#79
    /// a3d6d81): with a refusal as too large ([`ErrorInfo::no_room_reason`]), the largest
    /// size that builds the refused blend and its edge, computed from the refusal's cause;
    /// `None` when its cause has no size (a radius law) or no refusal noted one.
    #[must_use]
    pub fn fit_size(&self) -> Option<crate::blend::fillet_executive::FitSize<EdgeId>> {
        let fit = self.executive.fit_size()?;
        // the mapping to the caller's body the typed failure record's site uses
        let edge = fit
            .edge
            .as_ref()
            .and_then(TargetEdge::of_fillet_object)
            .map(TargetEdge::id);
        Some(crate::blend::fillet_executive::FitSize {
            size: fit.size,
            edge,
            kind: fit.kind,
        })
    }

    /// The chamfer's first distance (its setback along its first face) at which a chamfer
    /// refused as too large builds: the fit `fit` ([`Self::fit_size`], or a refusal's) read
    /// through the chamfer's definition on its edge ([`FilletSolver::chamfer`]). At the
    /// edge's wedge the offsets are linear in the sizes, `r_1 = (d_2 - d_1 cos a) / sin a`,
    /// `r_2 = (d_1 - d_2 cos a) / sin a` ([`ChamferDefinition`]), so the chamfer whose offsets
    /// are `lambda` times the asked ones is the asked chamfer scaled by `lambda`
    /// ([`ChamferDefinition::scaled`]): exact in the maps, the distance named to the rounding
    /// of the fit and of the offset and distance conversions. A fit of a radius
    /// (`FitKind::Radius`, an equal chamfer's one offset) is `lambda = fit / r_1`; a fit of a
    /// scale on two unequal offsets (`FitKind::Scale`) is `lambda` itself. A knife edge's
    /// chamfer by the ball ([`Self::set_chamfers_as_before`]: equal distances, the chord
    /// between the contacts of the ball of that radius) has offsets equal to its distance and
    /// no definition: a radius fit is its distance. One measured along its faces has none.
    /// `None` for a fit on no edge or a chord, an edge whose solver keeps no chamfer and is no
    /// knife edge chamfered, a scale fit of a knife edge, or a radius fit of a chamfer whose
    /// two offsets differ (the fit is then a scale).
    ///
    /// [`FilletSolver::chamfer`]: crate::blend::fillet_solver::p1::FilletSolver::chamfer
    /// [`ChamferDefinition`]: crate::surface::procedural_blend::chamfer::ChamferDefinition
    /// [`ChamferDefinition::scaled`]: crate::surface::procedural_blend::chamfer::ChamferDefinition::scaled
    #[must_use]
    pub fn chamfer_fit(&self, fit: crate::blend::fillet_executive::FitSize<EdgeId>) -> Option<f64> {
        use crate::blend::fillet_executive::p3::FitKind;
        let edge = fit.edge?;
        let target = self.target();
        let chamfer = self.objects.solvers.iter().flatten().find_map(|solver| {
            let base = solver.base();
            let eu = base.edgeuse(0).ok()??;
            (crate::topology::edgeuse::p1::edge(target, eu).ok()? == Some(edge))
                .then_some(base.chamfer)?
        });
        let Some(chamfer) = chamfer else {
            // a knife edge: its offsets are its distance, so the radius that fits is the
            // distance that fits
            let knife = self.objects.knife_chamfers.contains(&edge);
            return (knife
                && fit.kind == FitKind::Radius
                && fit.size.is_finite()
                && fit.size > 0.0)
                .then_some(fit.size);
        };
        let [r1, _] = chamfer.offsets().ok()?;
        // (T-7073) a chamfer held at every station: the end's checks size it by the setback
        // its ball holds (`blend_corner::end::ball_touching_on`), its own setback's factor
        if let (FitKind::Radius, Some([d, d2])) = (fit.kind, chamfer.station_setbacks()) {
            let lambda = fit.size / d;
            let [s1, _] = chamfer.scaled(lambda).setbacks();
            return (d == d2 && lambda.is_finite() && lambda > 0.0).then_some(s1);
        }
        let lambda = match fit.kind {
            // an equal chamfer's one offset: both offsets are r_1, to the conversion's rounding
            FitKind::Radius if chamfer.holds([r1, r1]) => fit.size / r1,
            FitKind::Scale => fit.size,
            FitKind::Radius | FitKind::Chord => return None,
        };
        let [d1, _] = chamfer.scaled(lambda).setbacks();
        (lambda.is_finite() && lambda > 0.0).then_some(d1)
    }

    /// `SetDoGlobalMerge`.
    pub fn set_do_global_merge(&mut self, do_global_merge: bool) {
        self.executive.set_do_global_merge(do_global_merge);
    }

    /// `SetDoPiecewiseMerge`: `DoFilleting` then merges the intermediate body into the
    /// target one face at a time (`DoPiecewiseMerge`). `SetFilletParameters` resets
    /// it, so set it after preparing the edges.
    pub fn set_do_piecewise_merge(&mut self, do_piecewise_merge: bool) {
        self.executive.options.piecewise_merge = do_piecewise_merge;
    }

    /// Not upstream: whether `DoFilleting` also keeps the pins and holes standing in the band
    /// of a concave round, which fills the corner over them: a pin's own walls cut the round,
    /// and a hole's walls are continued up to it. Without it such a feature is left to the
    /// merge, which may take it out with no error. `SetFilletParameters` resets it, so set it
    /// after preparing the edges.
    pub fn set_keep_features_in_fills(&mut self, keep: bool) {
        self.executive.options.keep_in_fills = keep;
    }

    /// `SmEdge::GetBlendEdgeuse` of a target edge.
    ///
    /// # Errors
    /// Those of [`crate::topology::edge::blend_edgeuse`].
    pub fn blend_edgeuse(&mut self, k: &Kernel, edge: EdgeId) -> Result<Option<EdgeuseId>> {
        crate::topology::edge::blend_edgeuse(k, self.objects.target, edge)
    }

    /// Construct `SmConstantDistanceFS` on the actual target sector and pseudo-B-rep.
    ///
    /// # Errors
    /// Solver identity exhaustion or the real native constructor's query failures.
    pub fn new_constant_distance_solver(
        &mut self,
        k: &Kernel,
        edgeuse: EdgeuseId,
        distance: f64,
        approx_tol: f64,
        ang_tol_rad: f64,
        tan_tol_rad: f64,
    ) -> Result<FilletSolverId> {
        self.objects.allocate_constant_distance_solver(
            k,
            edgeuse,
            distance,
            approx_tol,
            ang_tol_rad,
            tan_tol_rad,
        )
    }

    /// `GetFilletCorners`: the executive's corners in creation order.
    ///
    /// # Errors
    /// A corner list entry that is not a session corner.
    pub fn fillet_corners(&self) -> Result<Vec<FilletCornerId>> {
        self.executive
            .corners
            .iter()
            .map(|object| match object {
                FilletObject::Corner(id) => Ok(*id),
                _ => Err(invalid("executive corner is not a session corner")),
            })
            .collect()
    }

    /// `SmFilletCorner::SetSetBackDist` on one live corner. A setback (`distance > 0`) set on
    /// a corner that builds none (neither the blend corner's Setback nor an N x N corner,
    /// `blend_corner::setback::builds_setback`) is refused by [`Self::do_filleting`]
    /// (`CornerUnsupported`) rather than built without it. On a corner that is the Setback
    /// already it is the corner's asked setback, as one asked with [`Self::set_set_back_fill`]
    /// is (`set_back_marked_corners`).
    ///
    /// # Errors
    /// An unresolved corner identity.
    pub fn set_corner_setback(&mut self, id: FilletCornerId, distance: f64) -> Result<()> {
        self.objects
            .corners
            .get_mut(id.0 as usize)
            .ok_or_else(|| invalid("corner is not live in this session"))?
            .set_back_dist = distance;
        Ok(())
    }

    /// `SmFilletCorner::SetEaseDist` on one live corner (the fork's, tangency-labs/smlib
    /// `e74bbd3`, #1376): over `distance` along each edge before the corner's setback, each
    /// round's cross-section eases from its own into the curvature-continuous one, and the
    /// corner's rail-rail curves meet the rails curvature-continuously. `0.0` (the default)
    /// is none, the pinned behaviour; it acts only with a setback
    /// ([`Self::set_corner_setback`]).
    ///
    /// # Errors
    /// An unresolved corner identity.
    pub fn set_corner_ease(&mut self, id: FilletCornerId, distance: f64) -> Result<()> {
        self.objects
            .corners
            .get_mut(id.0 as usize)
            .ok_or_else(|| invalid("corner is not live in this session"))?
            .ease_dist = distance;
        Ok(())
    }

    /// `SmFilletCorner::SetBevel` on one live corner.
    ///
    /// # Errors
    /// An unresolved corner identity.
    pub fn set_corner_bevel(&mut self, id: FilletCornerId, is_bevel: bool) -> Result<()> {
        self.objects
            .corners
            .get_mut(id.0 as usize)
            .ok_or_else(|| invalid("corner is not live in this session"))?
            .set_bevel(is_bevel);
        Ok(())
    }

    /// `SetBevelCorner(pVertex)`: make the corner of a target vertex a bevel.
    ///
    /// # Errors
    /// Those of [`FilletExecutive::set_bevel_corner`]: `SM_ERR_NULL_POINTER` for a
    /// vertex without an entry, invalid input for one without a created corner.
    pub fn set_bevel_corner(&mut self, vertex: VertexId) -> Result<()> {
        let corners = &mut self.objects.corners;
        self.executive.set_bevel_corner(
            Some(FilletObject::Topology(
                FilletBody::Target,
                EntityRef::Vertex(vertex),
            )),
            |object| {
                let FilletObject::Corner(id) = object else {
                    return Err(invalid("object is not a corner"));
                };
                corners
                    .get_mut(id.0 as usize)
                    .ok_or_else(|| invalid("corner is not live in this session"))?
                    .set_bevel(true);
                Ok(())
            },
        )
    }
}
