// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Part 1 of `SmFilletExecutive`: the fillet laws (the radius and its derivatives
//! along a filleted edge, constant, linear or given by a B-spline), the error info and
//! the executive object.
//!
//! Upstream: `source/SMLib/src/SmFilletExecutive.cpp` (lines 30-292, 488-523,
//! 1601-1881, 3979-4120, 4909-4929, 5126-6132), `source/SMLib/inc/SmFilletExecutive.h`.
//!
//! The law type itself ([`FilletLaw`], [`FilletLawKind`]) was CO-PORTED by unit
//! `blend.fillet_standard_solver_p1` into
//! [`crate::blend::fillet_standard_solver::p1`]; it is extended there (edge map, arc
//! length, cached extension) and re-exported here. This module holds its behaviour.
//!
//! | Rust                                   | Upstream                                              |
//! |----------------------------------------|-------------------------------------------------------|
//! | [`FilletLaw::new`] (co-port)           | `SmFilletLaw::SmFilletLaw`, `~SmFilletLaw`, `~SmBSplineFilletLaw` (`Drop`) |
//! | [`FilletLaw::evaluate`]                | `SmFilletLaw::Evaluate`, `SmLinearFilletLaw::Evaluate`, `SmBSplineFilletLaw::Evaluate` |
//! | [`FilletLaw::fillet_radius`]           | `SmVariableRadiusFS::GetFilletRadius`                 |
//! | [`FilletLaw::is_linear_law`] (co-port) | `SmFilletLaw::IsLinearLaw`, `SmLinearFilletLaw::IsLinearLaw`, `SmBSplineFilletLaw::IsLinearLaw` |
//! | [`FilletLaw::law_curve`]               | `SmBSplineFilletLaw::GetLawCurve`                     |
//! | [`FilletLaw::extended_curve`]          | `SmBSplineFilletLaw::GetExtendedCurve`                |
//! | field `FilletLawKind::BSpline::law_curve` / `extended_law` | `SetLawCurve`, `SetExtendedCurve`     |
//! | field `FilletLawKind::Linear::start_radius` / `end_radius` | `Get/SetStartRadius`, `Get/SetEndRadius` |
//! | field `FilletLaw::edge_arc_length`     | `SmFilletLaw::SetEdgeArcLength`                       |
//! | [`FilletLaw::extended_edge_curve`], [`FilletLaw::set_extended_edge_curve`] (co-port) | `GetExtendedEdgeCurve`, `SetExtendedEdgeCurve` |
//! | [`FilletLaw::type_code`], [`FilletLaw::type_string`] | `GetType`, `GetTypeString` of the three classes |
//! | [`FilletLaw::is_kind_of`]              | `IsKindOf` of the three classes                       |
//! | [`FILLET_LAW_TYPE`], [`LINEAR_FILLET_LAW_TYPE`], [`BSPLINE_FILLET_LAW_TYPE`] | `SmFilletLaw_TYPE`, `SmLinearFilletLaw_TYPE`, `SmBSplineFilletLaw_TYPE` |
//!
//! The `SmLinearFilletLaw` and `SmBSplineFilletLaw` constructors are unit
//! `blend.fillet_executive_p2`'s.
//!
//! The executive's member data ([`FilletExecutive`], [`ErrorInfo`]) was CO-PORTED by
//! unit `blend.fillet_executive_p3` and is extended there; this module holds the
//! constructor and the members of this part.
//!
//! | Rust                                   | Upstream                                              |
//! |----------------------------------------|-------------------------------------------------------|
//! | [`ErrorInfo::new`], `ErrorInfo::default` (co-port) | `SmFilletErrorInfo(pFilletExec)`, `SmFilletErrorInfo()`, `set()` |
//! | [`ErrorInfo::note_error`], [`ErrorInfo::note_edge_error`], [`ErrorInfo::note_vertex_error`], [`ErrorInfo::note_merge_error`], [`ErrorInfo::note_corner_error`], [`ErrorInfo::note_fillet_edge_error`], [`ErrorInfo::note_intersection_error`] | the seven `SmFilletErrorInfo::NoteError` overloads (cpp:117, 131, 150, 173, 199, 231, 256) |
//! | `ErrorInfo::assign` (co-port)          | `SmFilletErrorInfo::operator=`                        |
//! | [`FilletExecutive::new`], [`ExecutiveObjects`] | `SmFilletExecutive::SmFilletExecutive`        |
//! | [`FilletExecutive::load_fillet_solver`] | `LoadFilletSolver` |
//! | [`FilletExecutive::create_fillet_corners`] | `CreateFilletCorners` |
//! | [`FilletExecutive::create_smooth_edge_sequence`] | `CreateSmoothEdgeSequence` |
//! | [`remove_topo_edges`]                  | `RemoveTopoEdges`                                     |
//! | [`FilletExecutive::set_bevel_corner`]  | `SetBevelCorner`                                      |
//! | [`FilletExecutive::add_fillet_surface_generator`] | `AddFilletSurfaceGenerator`                |
//! | [`FilletExecutive::remove_from_topo_edges`] | `RemoveFromTopoEdges`                            |
//! | [`FilletExecutive::set_do_global_merge`], [`FilletExecutive::set_do_trimming`], [`FilletExecutive::set_self_intersection_handler`] | `SetDoGlobalMerge`, `SetDoTrimming`, `SetSelfIntersectionHandler` |
//! | [`FilletExecutive::set_mark_corner_patches`] | the fork's `SetMarkCornerPatches` (`60af574`); off by default |
//! | [`is_radius_supported`]                | `SmFilletExecutive::IsRadiusSupported` (static)       |
//! | fields `fillet`, `pseudo_brep`, `corners`, `solvers`, `error` | `GetFilletBrep`, `GetPseudoBrep`, `GetFilletCorners`, `GetFilletSolvers`, `GetFilletErrorInfo` |
//! | [`FilletExecutive::fillet_corner_of_vertex`] | `GetFilletCornerOfVertex`                       |
//! | [`FilletExecutive::fillet_solver_of_edgeuse`], [`FilletExecutive::fillet_solver_of_edge`] | `GetFilletSolverOfEdgeuse`, `GetFilletSolverOfEdge` |
//! | [`FilletExecutive::note_fillet_error`], [`FilletExecutive::note_fillet_merge_error`], [`FilletExecutive::note_fillet_corner_error`], [`FilletExecutive::note_fillet_intersection_error`] | the four `NoteFilletError` overloads |
//!
//! Deviations:
//! - The class hierarchy is the enum [`FilletLawKind`]; the trivial getters and setters
//!   are public fields.
//! - `Evaluate` is `const` upstream and caches the B-spline extension through a cast
//!   away from `const`; here [`FilletLaw::evaluate`] takes `&mut self` and stores it in
//!   `FilletLawKind::BSpline::extended_law`. The context passed to
//!   `CreateExtendedCurve` only allocates, so no `Kernel` is needed. Not upstream: inside
//!   the law curve's domain the evaluation reads the curve, not a cached extension (which
//!   reproduces it there only to rounding: a law that is 0 at its end read 3e-15 through it,
//!   and the corner at that end took the round for one of positive width).
//! - The "unable to extend non-B-spline laws" branch is unreachable (both the law curve
//!   and its extension are B-splines) and not ported.
//! - The law curve is extended as the function of its parameter it is (solidcore's, #2706):
//!   [`BSplineCurve::create_continued_curve`], upstream's `CreateExtendedCurve` (C-infinity,
//!   precise) without its test for G1 closure. Upstream hands a G1-closed law curve back
//!   unextended, so its evaluation clamps at the ends, and fails on a law curve that is one
//!   point (a constant law with all its control points equal), whose end derivatives vanish
//!   so the closure test has no answer. Every other law curve is extended as upstream, to
//!   the bit. The extension returning no curve at all (its `Ok(None)`: the parameter lies
//!   inside the NURB's own bounds, possible only if they disagreed with
//!   `natural_interval`) is a `NULL` dereference upstream and `SM_ERR_NULL_POINTER`
//!   ([`SolidError::null_pointer`]) here. A continued law whose radius or slope is not
//!   finite (it overflowed) is refused ([`RoundRefusal::LawRadiusUnusable`], naming the
//!   station); upstream passes it on.
//! - `GetClassType` / `GetClassTypeString` (the `SM_COMMON` statics) are not ported.
//! - The out-parameter `dValues[3]` is the returned `[f64; 3]`.
//! - Error info: the overloads of `NoteError` and `NoteFilletError` have their own
//!   names. Comments and names are `Option<&str>` (null upstream is `None`); a null one
//!   is printed as glibc's `(null)` (`"%s"` with a null pointer is undefined in C) and
//!   text is cut to 1023 bytes as `snprintf` into the `SM_TBLOCK_SIZE` buffers does, at
//!   a character boundary (upstream may cut inside a UTF-8 sequence; that case is not
//!   compared). The vertex overload of `NoteError` (cpp:131) reads the vertex's number
//!   but stores nothing in the pin; [`ErrorInfo::note_vertex_error`] ports the fork's
//!   recording behaviour, which the executive uses for an unsupported corner (WR-513,
//!   #1469).
//!   The caller supplies the vertex's point (the C++ overload reads it from the vertex).
//!   The codes are typed
//!   ([`FilletErrorType`], [`FilStatus`], [`FilletEdgeType`]) and stored as their
//!   upstream values. `NoteFilletError` on a fillet edge whose type `GetName` writes
//!   no name for is [`SolidError::InvalidInput`]: upstream prints an uninitialised
//!   buffer.
//! - The executive's objects (pseudo B-rep, the fillet-edges attribute, its own
//!   identity) are handles the owner allocates ([`ExecutiveObjects`]). The constructor
//!   leaves `m_bIsInitialized` unset; it is `false` here, the value the first upstream
//!   write (`SetFilletParameters`) gives it. A null surface generator is not
//!   representable (no upstream caller adds one). `GetContext` is
//!   not ported (no context object). The destructor (deleting the owned objects)
//!   waits for the owner's object model. `SetBevelCorner` reaches the corner through
//!   the owner's closure.
//! - `RemoveTopoEdges` is the free function [`remove_topo_edges`] over the target
//!   B-rep and the topo edges (the executive holds handles; its owner resolves them and
//!   calls it from `ExecutiveAccess::remove_topo_edges`). Faces own their surfaces, so
//!   two faces' surfaces differ unless both are null or the faces are the same face; a
//!   face with a surface beside one without is [`SolidError::InvalidInput`] (upstream
//!   dereferences null). The copy replacing a deleted surface keeps the identity that
//!   surface named its face by. An edge or vertex freed by an earlier deletion is
//!   [`SolidError::NotFound`] (upstream reads freed memory). A failed
//!   `DeleteTopologicalVertex` is ignored as upstream does, except
//!   [`SolidError::Unported`] and the port's own [`SolidError::InvalidInput`] /
//!   [`SolidError::NotFound`]. The deletions run with local notification
//!   environments, and the replaced surface is dropped without a destruction
//!   notification: an owner whose attributes (the fillet-edges attribute the topo
//!   edges are users of) must follow the deletions keeps them itself.
//! - No recursion.
pub(crate) use ::solidcore_blend1::blend::fillet_executive::p1::*;
pub(crate) use ::solidcore_blend2::blend::fillet_executive::p1::*;
pub(crate) use ::solidcore_blend3::blend::fillet_executive::p1::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use crate::blend::fillet_executive::p3::{
    ErrorInfo, ExecutionOptions, ExecutiveAccess, FilletExecutive,
};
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

// ---- SmFilletExecutive: the object ---------------------------------------------------------

/// The live objects read or written by `LoadFilletSolver`.
///
/// A production session can load its concrete solvers without implementing unrelated
/// executive operations. Full adapters retain their behavior through delegation.
pub trait SolverLoadingAccess<O: ClassObject + SolutionObject + Ord + 'static> {
    /// The retained concrete solver's mutable base.
    ///
    /// # Errors
    /// Caller object resolution or the delegated native query failure.
    fn load_solver_base_mut(
        &mut self,
        solver: O,
    ) -> Result<&mut crate::blend::fillet_solver::p1::FilletSolver>;
    /// Actual `GetSurface(rail)`, including geometry-backed surfaces.
    ///
    /// # Errors
    /// Caller object resolution or the delegated native query failure.
    fn load_solver_has_surface(&self, solver: O, rail: usize) -> Result<bool>;
    /// Actual edge knots whose curve-cache continuity is G1, in order.
    ///
    /// # Errors
    /// Caller object resolution or the delegated native query failure.
    fn load_edge_g1_knots(&mut self, k: &Kernel, edge: O) -> Result<Vec<f64>>;
    /// Actual `GetEdgeuse(rail)` of the retained solver.
    ///
    /// # Errors
    /// Caller object resolution or the delegated native query failure.
    fn load_solver_edgeuse(&self, solver: O, rail: usize) -> Result<Option<O>>;
    /// The edge use's owning edge.
    ///
    /// # Errors
    /// Caller object resolution or the delegated native query failure.
    fn load_edgeuse_edge(&self, edgeuse: O) -> Result<Option<O>>;
    /// The edge use's start vertex (a null vertex stays null).
    ///
    /// # Errors
    /// Caller object resolution or the delegated native query failure.
    fn load_edgeuse_vertex(&self, edgeuse: O) -> Result<Option<O>>;
}

impl<O, A> SolverLoadingAccess<O> for A
where
    O: ClassObject + SolutionObject + Ord + 'static,
    A: ExecutiveAccess<O> + ?Sized,
{
    fn load_solver_base_mut(
        &mut self,
        solver: O,
    ) -> Result<&mut crate::blend::fillet_solver::p1::FilletSolver> {
        ExecutiveAccess::solver_base_mut(self, solver)
    }
    fn load_solver_has_surface(&self, solver: O, rail: usize) -> Result<bool> {
        ExecutiveAccess::solver_has_surface(self, solver, rail)
    }
    fn load_edge_g1_knots(&mut self, k: &Kernel, edge: O) -> Result<Vec<f64>> {
        ExecutiveAccess::edge_g1_knots(self, k, edge)
    }
    fn load_solver_edgeuse(&self, solver: O, rail: usize) -> Result<Option<O>> {
        ExecutiveAccess::solver_edgeuse(self, solver, rail)
    }
    fn load_edgeuse_edge(&self, edgeuse: O) -> Result<Option<O>> {
        ExecutiveAccess::edgeuse_edge(self, edgeuse)
    }
    fn load_edgeuse_vertex(&self, edgeuse: O) -> Result<Option<O>> {
        ExecutiveAccess::edgeuse_vertex(self, edgeuse)
    }
}

/// Methods of [`FilletExecutive`] that need more than its own crate has.
pub trait FilletExecutiveInBlend6<O: ClassObject + SolutionObject + Ord + 'static>: Sized {
    fn load_fillet_solver<A: SolverLoadingAccess<O> + ?Sized>(
        &mut self,
        k: &Kernel,
        access: &mut A,
        solver: O,
    ) -> Result<()>;
    fn fillet_solver_of_edge<A>(&self, access: &A, edge: O) -> Result<Option<O>>
    where
        A: ExecutiveAccess<O> + ?Sized,;
    fn note_fillet_error<A>(
        &mut self,
        access: &A,
        code: FilletErrorType,
        fillet_edge: O,
        comment: Option<&str>,
    ) -> Result<()>
    where
        A: ExecutiveAccess<O> + ?Sized,;
}

impl<O: ClassObject + SolutionObject + Ord + 'static> FilletExecutiveInBlend6<O> for FilletExecutive<O> {
    /// `LoadFilletSolver`: retain the solver, its actual executive binding and the
    /// incident edge uses of its vertices, preserving native insertion order.
    ///
    /// # Errors
    /// Missing offset surfaces, unresolved caller objects, or a native undefined
    /// vertex-array read when an absent rail reaches an existing vertex entry.
    /// Earlier native mutations remain visible on a later error.
    fn load_fillet_solver<A: SolverLoadingAccess<O> + ?Sized>(
        &mut self,
        k: &Kernel,
        access: &mut A,
        solver: O,
    ) -> Result<()> {
        const OP: &str = "blend::fillet_executive::p1::load_fillet_solver";
        for rail in 0..2 {
            if !access.load_solver_has_surface(solver, rail)? {
                return Err(null_defect(
                    OP,
                    "a solver to load has no surface for a rail: the solver set-up gives each \
                     rail the offset of its face's surface before the solver is loaded",
                ));
            }
        }
        if let Some(edgeuse) = access.load_solver_edgeuse(solver, 0)? {
            let edge = access
                .load_edgeuse_edge(edgeuse)?
                .ok_or_else(|| SolidError::invalid_input(OP, "edge use without edge"))?;
            for knot in access.load_edge_g1_knots(k, edge)? {
                access.load_solver_base_mut(solver)?.g1_knots.push(knot);
            }
        }
        self.solvers.push(solver);
        access
            .load_solver_base_mut(solver)?
            .set_fillet_executive(Some(crate::blend::fillet_solver::p1::FilletExecutiveRef));
        let mut edgeuses = [None; 2];
        // Outer None is an unwritten native pVerts entry; inner None is a null vertex.
        let mut vertices = [None; 2];
        for (rail, (edgeuse_slot, vertex_slot)) in
            edgeuses.iter_mut().zip(vertices.iter_mut()).enumerate()
        {
            let edgeuse = access.load_solver_edgeuse(solver, rail)?;
            if let Some(edgeuse) = edgeuse {
                self.edgeuse_solver_map.insert(edgeuse, solver);
                *vertex_slot = Some(access.load_edgeuse_vertex(edgeuse)?);
            }
            *edgeuse_slot = edgeuse;
        }
        let first_edgeuse_present = edgeuses.first().is_some_and(Option::is_some);
        for (edgeuse, vertex_entry) in edgeuses.into_iter().zip(vertices) {
            let mut found = false;
            for &vertex in &self.filleted_vertices {
                let current = vertex_entry.ok_or_else(|| {
                    SolidError::invalid_input(
                        OP,
                        "native pVerts entry is uninitialized (absent solver rail)",
                    )
                })?;
                if current == vertex {
                    found = true;
                    let entry = self
                        .vertex_corner_map
                        .get_mut(&vertex)
                        .ok_or_else(|| null_defect(OP, NO_CORNER_ENTRY))?;
                    let super::p3::VertexEntry::SolverEdgeuses(pending) = entry else {
                        return Err(SolidError::invalid_input(
                            OP,
                            "native pending list has already been replaced by a corner",
                        ));
                    };
                    let edgeuse = edgeuse.ok_or_else(|| {
                        SolidError::invalid_input(
                            OP,
                            "native pending array would read an absent edge use",
                        )
                    })?;
                    let edge = access.load_edgeuse_edge(edgeuse)?;
                    let mut coincident = false;
                    for &pending_edgeuse in pending.iter() {
                        if edge == access.load_edgeuse_edge(pending_edgeuse)? {
                            coincident = true;
                            break;
                        }
                    }
                    if !coincident {
                        pending.push(edgeuse);
                    }
                    break;
                }
            }
            if !found && first_edgeuse_present {
                let vertex = vertex_entry.ok_or_else(|| {
                    SolidError::invalid_input(
                        OP,
                        "native pVerts entry is uninitialized (absent solver rail)",
                    )
                })?;
                let edgeuse = edgeuse.ok_or_else(|| {
                    SolidError::invalid_input(
                        OP,
                        "native pending array would store an absent edge use",
                    )
                })?;
                self.filleted_vertices.push(vertex);
                self.vertex_corner_map.insert(
                    vertex,
                    super::p3::VertexEntry::SolverEdgeuses(vec![edgeuse]),
                );
            }
        }
        Ok(())
    }

    /// `GetFilletSolverOfEdge(pEdge)`: the solver of the first edge use of `edge` that
    /// has one.
    ///
    /// # Errors
    ///
    /// Those of [`ExecutiveAccess::edge_edgeuses`].
    fn fillet_solver_of_edge<A>(&self, access: &A, edge: O) -> Result<Option<O>>
    where
        A: ExecutiveAccess<O> + ?Sized,
    {
        self.fillet_solver_of_edge_with(edge, |e| access.edge_edgeuses(e))
    }

    /// `NoteFilletError(eErrorType, pFilletEdge, cComment)`: an error at a fillet edge,
    /// with the edge's name, type and status from the adapter.
    ///
    /// # Errors
    ///
    /// Those of [`ExecutiveAccess::fillet_edge_note`] and
    /// [`FilletExecutive::note_fillet_edge`].
    fn note_fillet_error<A>(
        &mut self,
        access: &A,
        code: FilletErrorType,
        fillet_edge: O,
        comment: Option<&str>,
    ) -> Result<()>
    where
        A: ExecutiveAccess<O> + ?Sized,
    {
        let note = access.fillet_edge_note(fillet_edge)?;
        self.note_fillet_edge(code, fillet_edge, note, comment)
    }
}

/// Methods of [`FilletExecutive`] that need more than its own crate has.
pub trait FilletExecutiveInBlend6Part2<O: ClassObject + SolutionObject + Ord + 'static>: Sized {
    fn create_smooth_edge_sequence<A>(
        &mut self,
        k: &mut Kernel,
        access: &mut A,
        sequence: &[O],
    ) -> Result<()>
    where
        A: SmoothSequenceAccess<O> + ?Sized,;
}

impl<O: ClassObject + SolutionObject + Ord + 'static> FilletExecutiveInBlend6Part2<O> for FilletExecutive<O> {
    /// `SmFilletExecutive::CreateSmoothEdgeSequence(rSmoothSequence)` (`SmFilletExecutive.cpp:4704`):
    /// orients the edges of `sequence` into sequence order, trims each edge curve to its
    /// edge interval, rescales and translates intervals after the first so consecutive
    /// segments meet with C1 derivative continuity, joins all segments into one
    /// [`BSplineCurve`], updates any `CurveBasedFs` original curve / `VariableRadiusFs`
    /// law interval, and installs copies of the joined curve on every edge.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when a solver has no primary edge use, an edge has no curve
    /// derived from `SmBSplineCurve`, or `CreateByJoining` fails (`NER(pCompCurve)`);
    /// those of the adapter and B-rep operations.
    fn create_smooth_edge_sequence<A>(
        &mut self,
        k: &mut Kernel,
        access: &mut A,
        sequence: &[O],
    ) -> Result<()>
    where
        A: SmoothSequenceAccess<O> + ?Sized,
    {
        const OP: &str =
            "blend::fillet_executive::p1::FilletExecutive::create_smooth_edge_sequence";
        if sequence.len() < 2 {
            return Ok(());
        }

        let mut edges = Vec::new();
        let mut shares_edge_curve = Vec::new();
        for &fs in sequence {
            let edge_id = access.smooth_solver_edge0_id(fs)?;
            let shares = match (
                access.smooth_solver_original_curve(fs)?,
                access.smooth_target_brep()?.edge(edge_id)?.curve.as_ref(),
            ) {
                (Some(orig), Some(edge_crv)) => orig.approx_eq(k, edge_crv)?,
                _ => false,
            };
            edges.push(edge_id);
            shares_edge_curve.push(shares);
        }
        let (mut bs_curves, turned) = access.smooth_with_target_mut(&edges, |target| {
            let mut starts = Vec::new();
            for &edge_id in &edges {
                starts.push(topo_edge::start_vertex(target, edge_id)?);
            }
            // fork 873c7c9 passes this on (SER)
            topo_edge::orient_edge_sequence(k, target, &edges)?;
            // Not upstream: the edges the orientation reversed, whose solvers' laws must run
            // back along their reversed curves to keep their radius where it was.
            let mut turned = Vec::new();
            for (&edge_id, start) in edges.iter().zip(&starts) {
                turned.push(topo_edge::start_vertex(target, edge_id)? != *start);
            }

            let mut prev_ivl = Extent1d::new();
            let mut curves = Vec::new();
            // `if (ii > 0)`: the edge before this one, read as `aEdges[ii-1]`
            let mut prev_edge: Option<EdgeId> = None;
            for &edge_id in &edges {
                let mut edge_ivl = topo_edge::interval(target, edge_id)?;
                let edge_tol = topo_edge::tolerance(target, edge_id)?;
                let mut tk = Kernel::new(&crate::kernel::KernelOptions {
                    tolerances: crate::kernel::Tolerances {
                        zone_tol_3d: edge_tol,
                        ..k.tolerances
                    },
                    ..crate::kernel::KernelOptions::default()
                });
                tk.seed = k.seed;
                tk.cancel.clone_from(&k.cancel);
                let mut trim_ivl = edge_ivl;
                let crv = edge_curve_mut(OP, target, edge_id)?;
                // fork 873c7c9 passes this on (SER)
                crv.trim(
                    &tk,
                    &mut trim_ivl,
                    crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                )?;

                if let Some(prev_edge_id) = prev_edge {
                    let prev_param1 = prev_ivl.max();
                    let curr_param0 = edge_ivl.min();
                    let prev_crv = edge_curve(OP, target, prev_edge_id)?;
                    let curr_crv = edge_curve(OP, target, edge_id)?;
                    // fork 873c7c9 passes these on (SER)
                    let prev_deriv = eval_first_deriv(k, prev_crv, prev_param1)?;
                    let curr_deriv = eval_first_deriv(k, curr_crv, curr_param0)?;
                    let prev_len = prev_deriv.length();
                    let curr_len = curr_deriv.length();

                    // Keep the Min of the current interval the same, scale its Max by the deriv length ratio.
                    let scale = curr_len / prev_len;
                    let scaled_end = edge_ivl.min() + scale * edge_ivl.length();
                    // fork 873c7c9 passes this on (SER)
                    edge_ivl.set_min_max(edge_ivl.min(), scaled_end)?;

                    // Domains are the right lengths, make sure they're consecutive.
                    if !crate::geom::tol::are_same(edge_ivl.min(), prev_ivl.max()) {
                        edge_ivl.translate(prev_ivl.max() - edge_ivl.min());
                    }

                    let crv = edge_curve_mut(OP, target, edge_id)?;
                    // fork 873c7c9 passes this on (SER)
                    crv.edit_parameterization(k, &edge_ivl)?;
                    topo_edge::set_interval(target, edge_id, &edge_ivl)?;
                }

                let curr_crv = edge_curve(OP, target, edge_id)?;
                curves.push(curve_as_bspline(curr_crv, OP, edge_id)?);
                prev_ivl = edge_ivl;
                prev_edge = Some(edge_id);
            }
            Ok((curves, turned))
        })?;

        for (&fs, &reversed) in sequence.iter().zip(&turned) {
            if reversed {
                access.smooth_reverse_solver_law(fs)?;
            }
        }

        for ((&fs, &edge_id), &shares) in sequence.iter().zip(&edges).zip(&shares_edge_curve) {
            if shares {
                if let Some(edited) = access.smooth_target_brep()?.edge(edge_id)?.curve.clone() {
                    access.smooth_set_solver_original_curve(fs, edited)?;
                }
            }
        }

        // fork 873c7c9 passes this on (SER) before the NER (WR-661)
        let comp_curve = BSplineCurve::create_by_joining(&mut bs_curves, None)?;

        for (ii, ((&fs, &edge_id), &shares)) in sequence
            .iter()
            .zip(&edges)
            .zip(&shares_edge_curve)
            .enumerate()
        {
            let new_curve = if ii == 0 {
                crate::curve::curve::Curve::from(comp_curve.clone())
            } else {
                crate::curve::curve::Curve::from(comp_curve.copy())
            };
            if shares {
                access.smooth_set_solver_original_curve(fs, new_curve.clone())?;
            }
            let ivl = topo_edge::interval(access.smooth_target_brep()?, edge_id)?;
            access.smooth_set_solver_law_interval(fs, ivl)?;
            access.smooth_set_edge_curve(k, edge_id, new_curve)?;
        }

        Ok(())
    }
}

/// Live adapter operations used by `CollectTangentEdgeSequence` and
/// `CreateSmoothEdgeSequence`.
pub trait SmoothSequenceAccess<O: ClassObject + SolutionObject + Ord + 'static> {
    /// `pEdge->GetEdgeuses(sEdgeuses)` (used by `GetFilletSolverOfEdge`).
    ///
    /// # Errors
    /// Object resolution or topology query failures.
    fn smooth_edge_edgeuses(&self, edge: O) -> Result<Vec<O>>;
    /// `pFS->GetEdge()`: the target edge handle of `solver`.
    ///
    /// # Errors
    /// Object resolution or missing solver edge (`SM_ERR_NULL_POINTER`).
    fn smooth_solver_edge(&self, solver: O) -> Result<O>;
    /// `pFS->GetFilletCorner(index)`: corner of `solver`'s start (`0`) or end (`1`) vertex.
    ///
    /// # Errors
    /// Object resolution or pending corner-map failures.
    fn smooth_solver_corner(
        &self,
        executive: &FilletExecutive<O>,
        solver: O,
        index: usize,
    ) -> Result<Option<O>>;
    /// `pFS->GetOtherFilletCorner(corner)`: the corner at the opposite end of `solver`.
    ///
    /// # Errors
    /// Those of [`SmoothSequenceAccess::smooth_solver_corner`].
    fn smooth_solver_other_corner(
        &self,
        executive: &FilletExecutive<O>,
        solver: O,
        corner: O,
    ) -> Result<Option<O>> {
        let c0 = self.smooth_solver_corner(executive, solver, 0)?;
        let c1 = self.smooth_solver_corner(executive, solver, 1)?;
        if c0 == Some(corner) {
            Ok(c1)
        } else if c1 == Some(corner) {
            Ok(c0)
        } else {
            Ok(None)
        }
    }
    /// `pCorner->GetTangentFilletSolver(solver)`.
    ///
    /// # Errors
    /// Object resolution or continuity evaluation failures.
    fn smooth_corner_tangent_solver(
        &self,
        k: &Kernel,
        executive: &FilletExecutive<O>,
        corner: O,
        solver: O,
    ) -> Result<Option<O>>;
    /// Target `EdgeId` of `pFS->GetEdgeuse(0)->GetEdge()` for `CreateSmoothEdgeSequence`.
    ///
    /// # Errors
    /// Object resolution or missing edge use / edge (`SM_ERR_NULL_POINTER`).
    fn smooth_solver_edge0_id(&self, solver: O) -> Result<EdgeId>;
    /// Borrow the target `Brep` (`CreateSmoothEdgeSequence`).
    ///
    /// # Errors
    /// Missing target B-rep.
    fn smooth_target_brep(&self) -> Result<&Brep>;
    /// Mutate the target `Brep` during `OrientEdgeSequence`, `Trim`, `EditParameterization`,
    /// and `SetInterval`, invalidating any cached `CurveCache` for `edges`.
    ///
    /// # Errors
    /// Missing target B-rep or callback errors.
    fn smooth_with_target_mut<T>(
        &mut self,
        edges: &[EdgeId],
        f: impl FnOnce(&mut Brep) -> Result<T>,
    ) -> Result<T>;
    /// Set a joined curve on `edge` (`pE->SetCurve(pNewCurve, TRUE)`) and invalidate caches.
    ///
    /// # Errors
    /// Topology notification or B-rep mutation failures.
    fn smooth_set_edge_curve(
        &mut self,
        k: &mut Kernel,
        edge: EdgeId,
        curve: crate::curve::curve::Curve,
    ) -> Result<()>;
    /// `SM_CAST_PTR(SmCurveBasedFS, solver)->GetOriginalCurve()`.
    ///
    /// # Errors
    /// Solver lookup failure.
    fn smooth_solver_original_curve(
        &self,
        solver: O,
    ) -> Result<Option<&crate::curve::curve::Curve>>;
    /// `SM_CAST_PTR(SmCurveBasedFS, solver)->SetOriginalCurve(curve)`.
    ///
    /// # Errors
    /// Solver lookup failure.
    fn smooth_set_solver_original_curve(
        &mut self,
        solver: O,
        curve: crate::curve::curve::Curve,
    ) -> Result<()>;
    /// `SM_CAST_PTR(SmVariableRadiusFS, solver)->SetFilletLawInterval(interval)`.
    ///
    /// # Errors
    /// Solver lookup failure.
    fn smooth_set_solver_law_interval(&mut self, solver: O, interval: Extent1d) -> Result<()>;
    /// Not upstream: flip a variable-radius solver's law orientation (`m_bLawOrientation`)
    /// after `OrientEdgeSequence` reversed its edge, so the law keeps running along the edge
    /// as it did: a law that varies along a chain (`FilletLaw::chain_of_radii`) then agrees
    /// with its neighbours where the edges meet. Other solvers have no law: nothing to do.
    ///
    /// # Errors
    /// Solver lookup failure.
    fn smooth_reverse_solver_law(&mut self, _solver: O) -> Result<()> {
        Ok(())
    }
}
