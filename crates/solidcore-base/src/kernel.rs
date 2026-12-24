// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The [`Kernel`] value: tolerances, deterministic RNG and caches, passed explicitly to
//! operations in place of upstream's process-global context.
//!
//! Upstream: `source/SMLib/inc/SmContext.h` (`SmContext`), `SmTol.h` (`SmTol`,
//! `SmTol3d`), the tolerance defaults of `SmMath.h`, the `SmCacheMgr*` classes, and
//! `SM_API`'s `SmApiGetOrCreateContext()`.
//!
//! | Rust                                   | Upstream                                  |
//! |----------------------------------------|-------------------------------------------|
//! | [`Kernel`]                             | `SmContext`                               |
//! | [`Kernel::context`]                    | `SmContext` marks, flags and own tolerance (see [`crate::geom::context`]) |
//! | [`Tolerances::zone_tol_3d`]            | `SmContext::m_sThisZoneTol3d`, `SM_ZONE_TOL_3D` |
//! | [`Tolerances::xsect_tol_3d`]           | `SM_XSECT_TOL_3D`                         |
//! | [`Tolerances::approx_tol_3d`]          | `SM_APPROX_TOL_3D`                        |
//! | [`Tolerances::ang_tol_deg`]            | `SM_ANG_TOL_DEG`                          |
//! | [`Tolerances::tol_gap_gain`]           | `SM_TOL_GAP_GAIN`                         |
//! | [`Tolerances::model_size_estimate`]    | `SmContext::m_dThisModelSizeEstimate`, `SM_MODEL_SIZE_ESTIMATE` |
//! | [`Tolerances::large_small_size_ratio`] | `SM_LARGE_SMALL_SIZE_RATIO`               |
//! | [`Rng`], [`Kernel::seed`], [`Kernel::seeded_rng`] | C `rand()` / `srand(time(NULL))` (e.g. `SmShell.cpp`) |
//! | [`Caches`]                             | `SmCacheMgr`, `SmCacheMgrCrv/Srf/TSrf/Brep` |
//! | [`Kernel::upstream_ub_passed`], [`Kernel::note_upstream_ub`] | (none: upstream undefined behaviour the port went past) |
//! | [`CancelToken`], [`Kernel::cancel`], [`Kernel::set_cancel_token`], [`Kernel::check_cancelled`] | (none: cooperative cancellation for worker-thread jobs) |
//! | [`CancelToken::with_fuel`], [`CancelToken::out_of_fuel`] | (none: a deterministic work budget, [`SolidError::OutOfFuel`]) |
//! | [`WorkCounters`], [`Kernel::work_counters`] | the SolidCraft fork's `SmWorkCounters` (process-wide there) |
//!
//! Upstream seeds `rand()` from the clock in a few places; the port replaces that with an
//! [`Rng`] each such call makes for itself from [`KernelOptions::seed`]
//! ([`Kernel::seeded_rng`]), so a call's draws are the same whatever ran before it. Results
//! that depend on random draws therefore cannot match the C++ bit for bit; difftests of such
//! code must compare outcomes that are invariant to the draw.
//!
//! Upstream also keeps a few process-global function statics whose first use fixes
//! their value for the rest of the process. The kernel keeps no such state: a value
//! upstream fixes on first use is chosen here from the call's own input (the
//! finite-difference step of `SmFilletSolver::ComputePointValues`, `sdStaticStep`, is
//! chosen for each point), so a result never depends on the calls before it.

use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::{Arc, Mutex};

use crate::error::SolidError;

/// Geometric tolerances in model units (upstream defaults from `SmMath.h`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tolerances {
    /// Local-neighbourhood size: points closer than this are coincident
    /// (`SM_ZONE_TOL_3D` = `1e-5`).
    pub zone_tol_3d: f64,
    /// Default gap / intersection tolerance (`SM_XSECT_TOL_3D` = `2 * zone`).
    pub xsect_tol_3d: f64,
    /// Default approximation tolerance (`SM_APPROX_TOL_3D` = `zone / 2`).
    pub approx_tol_3d: f64,
    /// Maximum angle between parallel vectors, degrees (`SM_ANG_TOL_DEG` = `0.5`).
    pub ang_tol_deg: f64,
    /// Over-size factor applied above an object's max gap (`SM_TOL_GAP_GAIN` = `1.1`).
    pub tol_gap_gain: f64,
    /// Expected model size used to pick tolerances
    /// (`SM_MODEL_SIZE_ESTIMATE` = `50.0`).
    pub model_size_estimate: f64,
    /// Ratio of largest to smallest feature size
    /// (`SM_LARGE_SMALL_SIZE_RATIO` = `1000`).
    pub large_small_size_ratio: f64,
}

impl Default for Tolerances {
    fn default() -> Self {
        let zone = 1.0e-5;
        Self {
            zone_tol_3d: zone,
            xsect_tol_3d: 2.0 * zone,
            approx_tol_3d: zone / 2.0,
            ang_tol_deg: 0.5,
            tol_gap_gain: 1.1,
            model_size_estimate: 50.0,
            large_small_size_ratio: 1000.0,
        }
    }
}

impl Tolerances {
    /// [`Tolerances::ang_tol_deg`] in radians (`SM_ANG_TOL_RAD`).
    #[must_use]
    pub fn ang_tol_rad(&self) -> f64 {
        self.ang_tol_deg * crate::math::PI / 180.0
    }
}

/// Deterministic pseudo-random generator: `SplitMix64` (Steele, Lea & Flood,
/// "Fast splittable pseudorandom number generators", OOPSLA 2014).
///
/// Chosen because it is tiny, has no dependencies, passes `BigCrush`, behaves the same
/// on every target (including wasm32) and is `Send`. It is not cryptographic.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Rng {
    state: u64,
}

impl Rng {
    /// Default seed used by [`KernelOptions::default`].
    pub const DEFAULT_SEED: u64 = 0x5EED_5EED_5EED_5EED;

    /// Creates a generator from a seed. Equal seeds give equal sequences.
    #[must_use]
    pub const fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    /// Next 64 random bits.
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform `f64` in `[0, 1)` built from the top 53 bits.
    pub fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }

    /// Uniform `f64` in `[-1, 1)`; the port of upstream's
    /// `2.0*((double)rand()/RAND_MAX) - 1.0` idiom.
    pub fn next_signed_unit(&mut self) -> f64 {
        2.0 * self.next_f64() - 1.0
    }
}

/// How an intersection reads a contact at which two surfaces stay within the tolerance of each
/// other around a point and part beyond it on both sides (not upstream,
/// tangency-labs/solidcraft#36480): `z = x^4` on a plane touches it along a line, and a spline
/// that lies in the plane for one span and then leaves it coincides with it over a strip. Near
/// the tolerance the two cannot always be told apart, and a boolean may build from one reading
/// and not from the other.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ContactReading {
    /// By how the gap between the surfaces grows from the point.
    #[default]
    Measured,
    /// Each such contact is a region where the surfaces coincide.
    Coincident,
    /// Each such contact is a line along which the surfaces touch.
    Touching,
    /// As [`ContactReading::Measured`], and a screw-swept wall that only touches a cylinder on its
    /// axis meets it along the one exact helix (`surface::procedural_sweep::cylinder_section`,
    /// tangency-labs/solidcraft#36481), where the general intersection traces hundreds of short
    /// curves. For an operation that is done again by [`ContactReading::Measured`] where its
    /// result is refused.
    Exact,
}

/// The [`ContactReading`] an operation's intersections use, and which readings
/// [`ContactReading::Measured`] gave. A clone notes into the same record, so what an
/// operation's worker threads read is known to the caller that made it.
#[derive(Clone, Debug, Default)]
pub struct ContactReadings {
    reading: ContactReading,
    given: Arc<AtomicU8>,
}

impl ContactReadings {
    const COINCIDENT: u8 = 1;
    const TOUCHING: u8 = 2;
    const EXACT: u8 = 4;

    /// Readings by `reading`, with none given yet.
    #[must_use]
    pub fn by(reading: ContactReading) -> Self {
        Self {
            reading,
            given: Arc::default(),
        }
    }

    /// How contacts are read.
    #[must_use]
    pub const fn reading(&self) -> ContactReading {
        self.reading
    }

    /// Notes that a contact was measured as a touching line (`touching`) or a coincident region.
    pub fn note(&self, touching: bool) {
        let given = if touching {
            Self::TOUCHING
        } else {
            Self::COINCIDENT
        };
        self.given.fetch_or(given, Ordering::Relaxed);
    }

    /// Whether a screw-swept wall that only touches a cylinder is to be given its exact helix.
    pub fn takes_exact(&self) -> bool {
        self.reading == ContactReading::Exact
    }

    /// Notes that a contact was given its exact helix ([`ContactReading::Exact`]).
    pub fn note_exact(&self) {
        self.given.fetch_or(Self::EXACT, Ordering::Relaxed);
    }

    /// Whether some contact was given its exact helix ([`ContactReading::Exact`]).
    #[must_use]
    pub fn gave_exact(&self) -> bool {
        self.given.load(Ordering::Relaxed) & Self::EXACT != 0
    }

    /// The readings that would have read some contact otherwise than it was measured: none where
    /// no contact was in doubt.
    pub fn others(&self) -> impl Iterator<Item = ContactReading> {
        let given = self.given.load(Ordering::Relaxed);
        [
            (Self::TOUCHING, ContactReading::Coincident),
            (Self::COINCIDENT, ContactReading::Touching),
        ]
        .into_iter()
        .filter(move |(bit, _)| given & bit != 0)
        .map(|(_, other)| other)
    }
}

/// How many counters [`WorkCounters`] holds.
const COUNTERS: usize = 92;

/// Counts taken from a kernel's [`WorkCounters`] ([`WorkCounters::take_counted`]): each
/// counter that was not zero, by its place in the struct, with its count. Kept per answer
/// worked out beside the caller (`crate::beside`), so it holds only what that work counted.
#[derive(Debug, Default)]
pub struct Counted(Vec<(u8, u64)>);

/// Counts of the work done by the steps of a boolean, a blend or a tight box whose cost once
/// grew with the square of the body's size, so a test can check how that work grows: the same
/// on every machine, where a ratio of times is not (the SolidCraft fork's `SmWorkCounters`,
/// tangency-labs/smlib@2e9e6b2 and @edf7414).
///
/// Each count is added where its work is done; counting changes no result. The fork's
/// counters are process-wide atomics; these belong to their [`Kernel`] (no global state)
/// and are [`Cell`]s, so operations that take `&Kernel` can add to them and the kernel
/// stays `Send`. Only [`WorkCounters::reset`] zeroes them.
#[derive(Debug, Default)]
pub struct WorkCounters {
    face_pairs: Cell<u64>,
    ssi_leaf_pairs_apart: Cell<u64>,
    ssi_apart_pieces: Cell<u64>,
    ssi_starts_skipped: Cell<u64>,
    ssi_starts_solved: Cell<u64>,
    loops_classified: Cell<u64>,
    wall_body_copies: Cell<u64>,
    keep_feature_creases: Cell<u64>,
    proto_edge_intersections: Cell<u64>,
    shell_traversal_faces: Cell<u64>,
    proto_vertex_point_solves: Cell<u64>,
    merge_record_visits: Cell<u64>,
    infinite_region_searches: Cell<u64>,
    face_extreme_control_points: Cell<u64>,
    feet_tm_coefficients: Cell<u64>,
    mass_iso_evaluations: Cell<u64>,
    mass_closure_evaluations: Cell<u64>,
    mass_turned_passes: Cell<u64>,
    coincident_curves_classified: Cell<u64>,
    containment_edge_drops: Cell<u64>,
    loop_walks: Cell<u64>,
    loop_walk_edge_uses: Cell<u64>,
    target_record_seedings: Cell<u64>,
    classification_snapshots: Cell<u64>,
    orient_boxes: Cell<u64>,
    ball_certified_roots: Cell<u64>,
    curved_edge_runs: Cell<u64>,
    blends_recertified: Cell<u64>,
    vertex_drops: Cell<u64>,
    seam_tests: Cell<u64>,
    line_scratch_boxes: Cell<u64>,
    line_roots_added: Cell<u64>,
    line_leaves_not_run: Cell<u64>,
    line_leaves_finished: Cell<u64>,
    line_leaves_at_limit: Cell<u64>,
    line_roots_unshown: Cell<u64>,
    line_exclusion_boxes: Cell<u64>,
    line_exclusions_out_of_budget: Cell<u64>,
    line_solves: Cell<u64>,
    line_solves_at_limit: Cell<u64>,
    line_searches_reused: Cell<u64>,
    edge_source_caches_built: Cell<u64>,
    line_components: Cell<u64>,
    line_strips: Cell<u64>,
    line_strip_boxes: Cell<u64>,
    line_strips_at_limit: Cell<u64>,
    line_drop_enclosures: Cell<u64>,
    line_boxes_dropped: Cell<u64>,
    line_boxes_dropped_across: Cell<u64>,
    contact_stretch_certifications: Cell<u64>,
    uv_trim_builds: Cell<u64>,
    moved_edges_unproved: Cell<u64>,
    trim_deviation_bounds: Cell<u64>,
    split_face_classifications: Cell<u64>,
    fillet_split_face_classifications: Cell<u64>,
    face_intersections: Cell<u64>,
    same_parameter_bisections: Cell<u64>,
    fitted_trim_bisections: Cell<u64>,
    cone_net_residuals: Cell<u64>,
    cone_residual_pieces: Cell<u64>,
    cone_residual_evaluations: Cell<u64>,
    band_face_solves: Cell<u64>,
    band_edge_solves: Cell<u64>,
    band_pairs_sampled: Cell<u64>,
    tangent_rollover_tests: Cell<u64>,
    fillet_record_visits: Cell<u64>,
    rollover_edge_visits: Cell<u64>,
    meeting_target_reads: Cell<u64>,
    shells: Cell<u64>,
    booleans: Cell<u64>,
    cylinder_rings: Cell<u64>,
    mates_worked_ahead: Cell<u64>,
    apart_unions: Cell<u64>,
    volume_sign_decisions: Cell<u64>,
    move_trim_bisection_pieces: Cell<u64>,
    trim_bisection_pieces: Cell<u64>,
    moved_trims_proved: Cell<u64>,
    intersection_trims_carried: Cell<u64>,
    edge_tight_box_solves: Cell<u64>,
    fit_gap_calcs: Cell<u64>,
    ball_sections: Cell<u64>,
    geometry_owner_visits: Cell<u64>,
    blend_knot_line_checks: Cell<u64>,
    surface_control_net_weight_passes: Cell<u64>,
    rational_surface_approximation_rounds: Cell<u64>,
    boundary_solve_cache_copies: Cell<u64>,
    derived_cache_tree_builds: Cell<u64>,
    face_trim_domains: Cell<u64>,
    flat_wall_snapshots: Cell<u64>,
    heal_candidate_snapshots: Cell<u64>,
    heal_candidate_checks: Cell<u64>,
    inner_shell_ray_solves: Cell<u64>,
}

impl WorkCounters {
    /// Pairs of faces of the two B-reps examined for intersection
    /// (`SmWorkCounters::eFacePairs`): each pair the face loop of
    /// `TopologyIntersector::intersect_topology` visits.
    #[must_use]
    pub fn face_pairs(&self) -> u64 {
        self.face_pairs.get()
    }

    /// Leaf pairs of a surface intersection whose pseudo boxes meet but whose patches the
    /// hull test proves farther apart than its margin (`AdvSurfaceIntersector::patches_apart`).
    /// It stops at the first pair it cannot prove apart.
    #[must_use]
    pub fn ssi_leaf_pairs_apart(&self) -> u64 {
        self.ssi_leaf_pairs_apart.get()
    }

    /// The pieces that hull test measured, over every pair it was asked about: its work.
    #[must_use]
    pub fn ssi_apart_pieces(&self) -> u64 {
        self.ssi_apart_pieces.get()
    }

    /// Start points of surface intersections not solved because every leaf pair was proved
    /// apart (`AdvSurfaceIntersector::find_interior_curves`).
    #[must_use]
    pub fn ssi_starts_skipped(&self) -> u64 {
        self.ssi_starts_skipped.get()
    }

    /// Start points of surface intersections that `AdvSurfaceIntersector::find_interior_curves`
    /// goes on to solve: with [`Self::ssi_starts_skipped`], every start point its tree search
    /// found.
    #[must_use]
    pub fn ssi_starts_solved(&self) -> u64 {
        self.ssi_starts_solved.get()
    }

    /// Inner loops of a face classified against the new face that a closed loop
    /// imprinted in it makes (`SmWorkCounters::eLoopsClassified`): each inner loop
    /// `make_edge_in_face_with_vu` goes on to classify after its box test (WR-527).
    #[must_use]
    pub fn loops_classified(&self) -> u64 {
        self.loops_classified.get()
    }

    /// Copies keep features makes of the body a feature's walls lie in (the sheet of
    /// rounds for a boss, the target for a cut) to read the walls' boxes and creases from.
    /// Not the fork's.
    #[must_use]
    pub fn wall_body_copies(&self) -> u64 {
        self.wall_body_copies.get()
    }

    /// Creases keep features computes, each the section of a sheet face of rounds by a
    /// feature's wall (a planar section, or a surface intersection). Not the fork's.
    #[must_use]
    pub fn keep_feature_creases(&self) -> u64 {
        self.keep_feature_creases.get()
    }

    /// Curve intersections a boolean ran to split its proto edges where they cross
    /// (`SplitIntersectingProtoEdges`): pairs of lines whose boxes are apart are not
    /// counted, as no intersection runs for them (#14329). Not the fork's.
    #[must_use]
    pub fn proto_edge_intersections(&self) -> u64 {
        self.proto_edge_intersections.get()
    }

    /// Faces marked by shell traversals (`SmTopologyTraverser::ShellTraversal`): each
    /// face a walk over what a shell joins to a vertex reaches. Deleting a face starts
    /// one to learn whether the face's vertices are still joined to the shell. Not the
    /// fork's.
    #[must_use]
    pub fn shell_traversal_faces(&self) -> u64 {
        self.shell_traversal_faces.get()
    }

    /// Point solves a boolean ran to learn whether a proto vertex lies on a proto edge
    /// (`RemoveCoincidentNoEdgeProtoVertex`): each solve of a proto vertex's position
    /// against a proto edge's curve. A proto vertex found on a proto edge is removed
    /// only when it has no proto edges of its own. Not the fork's.
    #[must_use]
    pub fn proto_vertex_point_solves(&self) -> u64 {
        self.proto_vertex_point_solves.get()
    }

    /// The work done on the notification records of the B-reps merged into one list operand
    /// (`BooleanLists`' `MergeBrep` of each B-rep after the first,
    /// `boolean::merge::p3::combine_brep`): one for each arena slot, key or record a pass
    /// touches in the reserved-key check, the seeding of default records and the reset of a
    /// kept store, for the operand and for the B-rep merged into it
    /// (`NotifyRecords::note_visits` says what a pass is and what is outside the count). Not
    /// the fork's.
    #[must_use]
    pub fn merge_record_visits(&self) -> u64 {
        self.merge_record_visits.get()
    }

    /// Searches for a B-rep's infinite region (`FindInfiniteRegion`): each time a B-rep
    /// of more than one region goes on to choose a ray and classify it. Not the fork's.
    #[must_use]
    pub fn infinite_region_searches(&self) -> u64 {
        self.infinite_region_searches.get()
    }

    /// Control points of the B-spline nets the trimmed-face tight box's directed solves
    /// ran on (`face_directed_max`, WR-588), summed over its solves: a solve's control-net
    /// guesses read every control point of the surface it is given. Each cell of a
    /// B-spline face is solved on its own subpatch, so the count grows with the cells'
    /// spans, not with the cells times the whole net. Not the fork's.
    #[must_use]
    pub fn face_extreme_control_points(&self) -> u64 {
        self.face_extreme_control_points.get()
    }

    /// Series coefficients of G the G^n certificate's feet Taylor models compute
    /// (`blend::fillet_section::feet_tm::gn_enclose_tm`): each position `(sigma^i, eps^k)`
    /// of the system's series that an evaluation computes, its order-by-order solve's and
    /// its last. Not the fork's.
    #[must_use]
    pub fn feet_tm_coefficients(&self) -> u64 {
        self.feet_tm_coefficients.get()
    }

    /// Integrand evaluations of the precise mass properties' iso-curve integrals
    /// (`OdeIsoCurveLength::evaluate`): each point of a surface line the face integration
    /// samples. A face's bands between its v knots are integrated each on its own, so the
    /// count grows with the knot spans a face crosses, not with their square. Not the
    /// fork's.
    #[must_use]
    pub fn mass_iso_evaluations(&self) -> u64 {
        self.mass_iso_evaluations.get()
    }

    /// Integrand evaluations of the ruled strips the precise mass properties close a face
    /// onto its edges' curves with (`gap_closure`): each point of a strip's trim the
    /// strip's integration samples. Not the fork's.
    #[must_use]
    pub fn mass_closure_evaluations(&self) -> u64 {
        self.mass_closure_evaluations.get()
    }

    /// Bodies the precise mass properties measured a second time, turned so that the one
    /// direction they are thin along is z (`turned_pass`). Not the fork's.
    #[must_use]
    pub fn mass_turned_passes(&self) -> u64 {
        self.mass_turned_passes.get()
    }

    /// Edge curves of two coincident faces that `FaceIntersect` classifies on both: those
    /// of each face within reach of the other face's box. Not upstream (the fork's counters
    /// have none).
    #[must_use]
    pub fn coincident_curves_classified(&self) -> u64 {
        self.coincident_curves_classified.get()
    }

    /// Edge curves the loop containment test (`query::loop::contains_uv_point`) drops the
    /// test point onto: those whose box, grown by the edge's tolerance, reaches the point.
    /// Not upstream (upstream drops it onto every edge of the loop it walks).
    #[must_use]
    pub fn containment_edge_drops(&self) -> u64 {
        self.containment_edge_drops.get()
    }

    /// Walks of a loop's UV trim curves around a point to classify it against that loop
    /// (`SmLoop::ContainsUVPoint`, [`crate::query::r#loop::contains_uv_point`]): each one
    /// drops the point's surface point on every edge curve of the loop and steps along
    /// every trim. Not the fork's.
    #[must_use]
    pub fn loop_walks(&self) -> u64 {
        self.loop_walks.get()
    }

    /// Edge uses the loop walks ([`Self::loop_walks`]) step along. Not the fork's.
    #[must_use]
    pub fn loop_walk_edge_uses(&self) -> u64 {
        self.loop_walk_edge_uses.get()
    }

    /// Seedings of a fillet session's notification records over every entity of its target
    /// (`seed_records` on the target, in the merge's tail): each one walks the whole target.
    /// Not the fork's.
    #[must_use]
    pub fn target_record_seedings(&self) -> u64 {
        self.target_record_seedings.get()
    }

    /// Copies of a whole B-rep that curve-on-face classifications run on
    /// ([`crate::query::face::p2::curve_on_classify`]'s snapshot): one per classification
    /// that starts without a shared snapshot. Each copy walks every entity of the B-rep.
    /// Not the fork's.
    #[must_use]
    pub fn classification_snapshots(&self) -> u64 {
        self.classification_snapshots.get()
    }

    /// Bounding boxes of a whole B-rep the orientation of its faces computes for its ray
    /// votes (`orient_trimmed_surfaces`): each one walks every vertex of the B-rep, and one
    /// pass needs one, not one per face. Not the fork's.
    #[must_use]
    pub fn orient_boxes(&self) -> u64 {
        self.orient_boxes.get()
    }

    /// Ball corners whose centre a certified root proves
    /// (`blend::blend_corner::ball`'s `ball_certified_root`, `sm_BallCertifiedRoot`): a corner
    /// of three equal rounds with fewer than two planes among its faces, whose centre has no
    /// closed form. Not the fork's (a test's witness that a body reaches the solve, #15140).
    #[must_use]
    pub fn ball_certified_roots(&self) -> u64 {
        self.ball_certified_roots.get()
    }

    /// Parameter boxes the certified pass of the line/surface leaf solve enclosed
    /// (`surface::surface::certified_line`), over all leaves. Not the fork's.
    #[must_use]
    pub fn line_scratch_boxes(&self) -> u64 {
        self.line_scratch_boxes.get()
    }

    /// Crossings the certified pass of the line/surface leaf solve added: certified
    /// roots that the leaf solve's guesses had not found. Not the fork's.
    #[must_use]
    pub fn line_roots_added(&self) -> u64 {
        self.line_roots_added.get()
    }

    /// Leaves whose certified pass did not run: nothing could be proved of the line or the
    /// leaf's domain (`certified_line::Stop::NotRun`). Not the fork's.
    #[must_use]
    pub fn line_leaves_not_run(&self) -> u64 {
        self.line_leaves_not_run.get()
    }

    /// Leaves whose certified pass decided, excluded or left every box
    /// (`certified_line::Stop::Finished`). Not the fork's.
    #[must_use]
    pub fn line_leaves_finished(&self) -> u64 {
        self.line_leaves_finished.get()
    }

    /// Leaves whose certified pass stopped at its bound on boxes
    /// (`certified_line::MAX_SCRATCH_BOXES`) with boxes still to visit
    /// (`certified_line::Stop::AtLimit`). Not the fork's.
    #[must_use]
    pub fn line_leaves_at_limit(&self) -> u64 {
        self.line_leaves_at_limit.get()
    }

    /// Certified roots the pass did not report because the gap at the point to report
    /// was not enclosed within the tolerance. Not the fork's.
    #[must_use]
    pub fn line_roots_unshown(&self) -> u64 {
        self.line_roots_unshown.get()
    }

    /// Enclosures the exclusion phases of the certified line pass made, over all leaves
    /// (`certified_line`, "The exclusion phase"). Not the fork's.
    #[must_use]
    pub fn line_exclusion_boxes(&self) -> u64 {
        self.line_exclusion_boxes.get()
    }

    /// Exclusion phases that stopped at their budget, keeping what they had not decided.
    /// Not the fork's.
    #[must_use]
    pub fn line_exclusions_out_of_budget(&self) -> u64 {
        self.line_exclusions_out_of_budget.get()
    }

    /// Line/surface solves the certified pass searched (a solve of a kind whose net is the
    /// surface, its line not of zero length). Not the fork's.
    #[must_use]
    pub fn line_solves(&self) -> u64 {
        self.line_solves.get()
    }

    /// Of [`WorkCounters::line_solves`], those with a leaf whose pass stopped at its bound.
    /// Not the fork's.
    #[must_use]
    pub fn line_solves_at_limit(&self) -> u64 {
        self.line_solves_at_limit.get()
    }

    /// Line/surface solves that took the certified pass's search their operation had made
    /// on the same inputs (`certified_line::LinePasses`) instead of searching: not counted
    /// in [`WorkCounters::line_solves`]. Not the fork's.
    #[must_use]
    pub fn line_searches_reused(&self) -> u64 {
        self.line_searches_reused.get()
    }

    /// Caches of the source curve that the edge loops of a curve classification built
    /// (`CurveClassification::intersect_edges` and `intersect_edges_mut`): one for a loop
    /// whose insertions left the curve as it was, one more after each insertion that
    /// could have edited it. Not the fork's.
    #[must_use]
    pub fn edge_source_caches_built(&self) -> u64 {
        self.edge_source_caches_built.get()
    }

    /// Components of what the certified passes of a solve kept (`certified_line`,
    /// "Components"), over all solves. Not the fork's.
    #[must_use]
    pub fn line_components(&self) -> u64 {
        self.line_components.get()
    }

    /// Culled strips the certified line pass enclosed: leaves and subtrees the traversal
    /// culled by the line's distance or parameter (`certified_line`, "Culled strips"). Not
    /// the fork's.
    #[must_use]
    pub fn line_strips(&self) -> u64 {
        self.line_strips.get()
    }

    /// Enclosures the culled strips made, over all strips. Not the fork's.
    #[must_use]
    pub fn line_strip_boxes(&self) -> u64 {
        self.line_strip_boxes.get()
    }

    /// Culled strips that ran out of their budget, keeping what they left undecided. Not the
    /// fork's.
    #[must_use]
    pub fn line_strips_at_limit(&self) -> u64 {
        self.line_strips_at_limit.get()
    }

    /// Side enclosures the solves' drops made (`certified_line`, "The drop"). Not the
    /// fork's.
    #[must_use]
    pub fn line_drop_enclosures(&self) -> u64 {
        self.line_drop_enclosures.get()
    }

    /// Boxes with no root the solves' drops proved farther than the tolerance and dropped.
    /// Not the fork's.
    #[must_use]
    pub fn line_boxes_dropped(&self) -> u64 {
        self.line_boxes_dropped.get()
    }

    /// Of [`WorkCounters::line_boxes_dropped`], those in sets that read another leaf's
    /// records across a leaf's border. Not the fork's.
    #[must_use]
    pub fn line_boxes_dropped_across(&self) -> u64 {
        self.line_boxes_dropped_across.get()
    }

    /// Curved intersection pieces classified as running along a face edge
    /// (`CurveClassification::classify_edge_interval`, WR-305): each one certified within the
    /// intersection tolerance of it as a whole (`curve_runs_along`, or the worst-first bound of
    /// #18065). Not the fork's (a test's witness that a body reaches the
    /// certificate).
    #[must_use]
    pub fn curved_edge_runs(&self) -> u64 {
        self.curved_edge_runs.get()
    }

    /// Procedural blends recertified as a record's faces got their definitions back
    /// (`surface::procedural_blend::convert::definition_surface`): each certificate that
    /// ran, not each blend [`Kernel::certificates`] answered. Not the fork's (a test's
    /// witness that an unchanged blend is certified once, #17640).
    #[must_use]
    pub fn blends_recertified(&self) -> u64 {
        self.blends_recertified.get()
    }

    /// Face vertices a curve being classified on a face is solved against (the drops of
    /// `CurveClassification::intersect_vertices_in`): each vertex not passed over as out of
    /// the curve's reach. Not the fork's.
    #[must_use]
    pub fn vertex_drops(&self) -> u64 {
        self.vertex_drops.get()
    }

    /// Edges and vertices of a face asked whether they are a seam or a pole of it while a
    /// face intersection classifies its curves on the face (docs/booleans.md, "Seams and
    /// poles"): each edge [`crate::topology::edge::face_on_both_sides`] is asked about and
    /// each vertex [`crate::topology::vertex::inside_face`] is asked about, for a curve's
    /// boundary edges and vertices, its reach and the face's own seam. A face without a
    /// seam has no pole either, so once its edges are found to hold none, its curves skip
    /// both questions until the B-rep changes. Not the fork's (#18705).
    #[must_use]
    pub fn seam_tests(&self) -> u64 {
        self.seam_tests.get()
    }

    /// Stretches a curve intersection certified to keep its two curves within the
    /// tolerance, from a point solution to an end of either curve, to learn whether the
    /// solution moves to that end (`move_contacts_to_curve_ends`): each certificate
    /// subdivides the stretch. The count grows with the point solutions near an end, so
    /// two curves that coincide within the tolerance along many turns, crossing at
    /// thousands of points, show here. Not the fork's.
    #[must_use]
    pub fn contact_stretch_certifications(&self) -> u64 {
        self.contact_stretch_certifications.get()
    }

    /// UV trim curves built for an edge use
    /// (`topology::edgeuse::p3::create_uv_trim_curve`): each build, whether it
    /// attaches its curve or fails. Not the fork's (#21105).
    #[must_use]
    pub fn uv_trim_builds(&self) -> u64 {
        self.uv_trim_builds.get()
    }

    /// Moved edges a curved trim extension took on its measured gaps alone
    /// (`topology::brep::trim_extend::curved`): their distance from the surface could not be
    /// enclosed (a procedural blend's net only approximates the surface; a surface with no
    /// net), so nothing bounds it between the points measured. Not the fork's.
    #[must_use]
    pub fn moved_edges_unproved(&self) -> u64 {
        self.moved_edges_unproved.get()
    }

    /// Certified bounds on a new UV trim's distance from its edge
    /// (`topology::edgeuse::p3::trim_deviation_bound`, and its same-parameter form
    /// `trim_same_parameter_deviation_bound` that gates a boolean's carried trims): each
    /// bisection the bound starts, the costly part of building a trim. Not the fork's (#21105).
    #[must_use]
    pub fn trim_deviation_bounds(&self) -> u64 {
        self.trim_deviation_bounds.get()
    }

    /// Points a boolean's imprint classifies on the two faces a face was just split into,
    /// to tell which of them a definition still to be imprinted lies on
    /// (`ProtoTopologyManager::update_faces`): one for each classification past the faces'
    /// domain boxes. Upstream's `UpdateFaces` also classified every coincident proto edge
    /// of every proto face on the split face, at every split of it, which grew with the
    /// cube of the coincident edges of a union of crossing strips on one plane. Not the
    /// fork's.
    #[must_use]
    pub fn split_face_classifications(&self) -> u64 {
        self.split_face_classifications.get()
    }

    /// Points a fillet's split-face update classifies on the two faces a target face was
    /// split into (`SmFilletVertex::UpdateSplitFace`, `SmFilletEdge::ShouldSwapFaces`): one
    /// for each vertex or rail the update reaches that is not proved apart from the
    /// split-off face (#2811). Not the fork's.
    #[must_use]
    pub fn fillet_split_face_classifications(&self) -> u64 {
        self.fillet_split_face_classifications.get()
    }

    /// Pairs of faces of the two B-reps a boolean intersected (`FaceIntersect`): the
    /// pairs of [`WorkCounters::face_pairs`] that neither the box test nor the exact tests
    /// of `intersect_topology` showed apart: a planar face's plane, the edges of two planar
    /// faces near each other's plane, the spans of a curved face's control net. Not the
    /// fork's.
    #[must_use]
    pub fn face_intersections(&self) -> u64 {
        self.face_intersections.get()
    }

    /// Same-parameter bounds on a carried trim's distance from its edge
    /// (`query::curve_surface_gap::trim_same_parameter_gap_bound_within`, which gates a
    /// boolean's carried trims) that the trim's structure did not answer at once, so that its
    /// bisection ran: the costly ones. Not the fork's (#22034).
    #[must_use]
    pub fn same_parameter_bisections(&self) -> u64 {
        self.same_parameter_bisections.get()
    }

    /// Bounds on a trim's distance from its edge as sets
    /// (`query::curve_surface_gap::trim_image_gap_bound_within`, which the stitch's and a
    /// move's trim covers take) that the trim's structure did not answer at once, so that
    /// their bisection ran: the costly ones. Not the fork's.
    #[must_use]
    pub fn fitted_trim_bisections(&self) -> u64 {
        self.fitted_trim_bisections.get()
    }

    /// Enclosures of a cone's (or cylinder's) net against the cone as it evaluates its points
    /// (`query::curve_surface_gap::cone_residual::cone_net_residual_within`, the residual every
    /// bound of a trim or curve on the face adds): the sweeps actually run, not the answers the
    /// kernel's certificates gave back. Not the fork's (#21609).
    #[must_use]
    pub fn cone_net_residuals(&self) -> u64 {
        self.cone_net_residuals.get()
    }

    /// Pieces of a cone net's sweep partition bounded by bisection inside those enclosures:
    /// the pieces actually bisected, not the ones whose kept bound was read back. Not the
    /// fork's.
    #[must_use]
    pub fn cone_residual_pieces(&self) -> u64 {
        self.cone_residual_pieces.get()
    }

    /// Bounds of single pieces taken in those bisections (each piece and each half bounded).
    /// Not the fork's.
    #[must_use]
    pub fn cone_residual_evaluations(&self) -> u64 {
        self.cone_residual_evaluations.get()
    }

    /// Intersections of a convex blend's section with a face of the part, run to learn whether
    /// the blend cuts the part or breaks through it
    /// (`blend::fillet_executive::session::band_cuts`). Not the fork's (#21434).
    #[must_use]
    pub fn band_face_solves(&self) -> u64 {
        self.band_face_solves.get()
    }

    /// Intersections of an edge of the part with a station's plane, run to learn whether a
    /// convex blend cuts the part (`blend::fillet_executive::session::band_cuts`). Not the
    /// fork's (#21434).
    #[must_use]
    pub fn band_edge_solves(&self) -> u64 {
        self.band_edge_solves.get()
    }

    /// Pairs of rails of two blends on one face whose points the band check samples to learn
    /// whether one rail lies in the other's band
    /// (`blend::fillet_executive::session::SessionObjects::geometry_bands_clear_other_rails`):
    /// those its boxes do not prove apart. Not the fork's (#13611).
    #[must_use]
    pub fn band_pairs_sampled(&self) -> u64 {
        self.band_pairs_sampled.get()
    }

    /// Edges asked whether the faces beside them meet tangentially, for a blend's rail to
    /// roll over them (`blend::fillet_solver::test_manifold_tangent_rollover`). Not the
    /// fork's (#6478).
    #[must_use]
    pub fn tangent_rollover_tests(&self) -> u64 {
        self.tangent_rollover_tests.get()
    }

    /// Records a blend's face shrinks and solver faces visited to give every object of the
    /// fillet body a notification record before their edits (`seed_records`). Not the fork's
    /// (#6478).
    #[must_use]
    pub fn fillet_record_visits(&self) -> u64 {
        self.fillet_record_visits.get()
    }

    /// Edges of the faces beside a blend's rounds that its roll-over pass listed to find the
    /// smooth edges a rail may roll over. Not the fork's (#6478).
    #[must_use]
    pub fn rollover_edge_visits(&self) -> u64 {
        self.rollover_edge_visits.get()
    }

    /// Asked vertices a shell's meeting walk read to know whether every one is joined to its
    /// start (`topology_traverser::shell_meeting_walk`). Not the fork's (#6478).
    #[must_use]
    pub fn meeting_target_reads(&self) -> u64 {
        self.meeting_target_reads.get()
    }

    /// Shells made of a whole body (`offset::offset_executive::p2::shell_brep_simple`), built
    /// or refused: an inward shell refused for a thin feature makes one more for each step
    /// that takes features off (`offset::thin_features`), each as costly as the first. Not
    /// the fork's (solidcore#3353).
    #[must_use]
    pub fn shells(&self) -> u64 {
        self.shells.get()
    }

    /// Booleans of two B-reps run (`boolean::api_brep`'s `merge_boolean_by`, under every
    /// two-B-rep entry point): a union of many bodies runs one for each pair of operands it
    /// intersects. Not the fork's.
    #[must_use]
    pub fn booleans(&self) -> u64 {
        self.booleans.get()
    }

    /// Whole cylinder walls moved by a ring and committed
    /// (`topology::brep::local_operation::offset_complete_cylinder`, #27064): the ring's
    /// Boolean ran and its result passed the local operation's final gate; a call that is then
    /// not kept (cancelled, out of fuel, refused) puts the count back
    /// ([`WorkCounters::set_cylinder_rings`]). Not the fork's.
    #[must_use]
    pub fn cylinder_rings(&self) -> u64 {
        self.cylinder_rings.get()
    }

    /// Offset mates an offset lists for the work ahead on the kept workers
    /// (`work_out_mates_ahead`, #27064): each one an intersection its mate may take, so one its
    /// mate never makes is work for nothing. Counted as listed, before the machine decides
    /// whether any worker takes them (none where the kernel works alone, or no worker is
    /// spare), so the count is the offset's and the same on any machine, as every work counter
    /// is. Not the fork's.
    #[must_use]
    pub fn mates_worked_ahead(&self) -> u64 {
        self.mates_worked_ahead.get()
    }

    /// Unions of two solids proved apart made side by side, without a boolean
    /// (`boolean::apart::union_apart`). Not the fork's.
    #[must_use]
    pub fn apart_unions(&self) -> u64 {
        self.apart_unions.get()
    }

    /// Signs of a closed body's volume decided from its enclosure: the calls of
    /// `mass::enclosure::volume_sign`, the step that ends a proof that a body is valid and
    /// faces out (`topology::brep::valid_and_outward_failure`), its `volume_sign_within_cells`,
    /// and `faces_volume_sign` (a closed shell's part, as a record's cavities are read). Not
    /// the fork's.
    #[must_use]
    pub fn volume_sign_decisions(&self) -> u64 {
        self.volume_sign_decisions.get()
    }

    /// Calls that test whether a support's knot line turns while placing a blend's
    /// crossing stations.
    #[must_use]
    pub fn blend_knot_line_checks(&self) -> u64 {
        self.blend_knot_line_checks.get()
    }

    /// Bisection pieces evaluated while certifying trim-image gaps across rigid moves
    /// (`topology::edgeuse::p3::cover_moved_trims`, through `query::curve_surface_gap`),
    /// so a far-origin boolean test can catch regressions back to `MAX_PIECES` pole-trim
    /// bisections or repeated `reparametrisation` work (#22467). Not the fork's.
    #[must_use]
    pub fn move_trim_bisection_pieces(&self) -> u64 {
        self.move_trim_bisection_pieces.get()
    }

    /// Bisection pieces evaluated by the bounds of a trim's distance from its edge
    /// (`query::curve_surface_gap`'s `bound_trim_pair`: a boolean's carried trims, a moved
    /// trim's cover, a raised tolerance), so a test can check that a trim along a join of
    /// its surface's net closes in as many pieces as one beside it
    /// (tangency-labs/solidcraft#25065). Not the fork's.
    #[must_use]
    pub fn trim_bisection_pieces(&self) -> u64 {
        self.trim_bisection_pieces.get()
    }

    /// Trims a rigid move proved covered again (`topology::edgeuse::p3::cover_moved_trims`),
    /// counted per trim whose proof ran, whether its bound settled at once or bisected, so a
    /// far-origin boolean test can check that a cut proves only the trims it makes, not those
    /// of every earlier cut (#22596). Not the fork's.
    #[must_use]
    pub fn moved_trims_proved(&self) -> u64 {
        self.moved_trims_proved.get()
    }

    /// Trims a boolean carried onto an edge its intersection made on a cylinder or a torus
    /// (`boolean::merge::p2`'s `copy_uv_trim_curves_of_other_face`), each after its gap from
    /// the edge at equal parameters was proved within the edge's tolerance, so a test can
    /// check that the carry happens. Not the fork's.
    #[must_use]
    pub fn intersection_trims_carried(&self) -> u64 {
        self.intersection_trims_carried.get()
    }

    /// Tight boxes of edge curves solved
    /// (`query::edge::calculate_tight_bounding_box`, for an edge whose curve's loose box
    /// is not already inside its vertices' box), so a test can check that a B-rep's tight
    /// box does not solve an edge again for each planar face on it. Not the fork's.
    #[must_use]
    pub fn edge_tight_box_solves(&self) -> u64 {
        self.edge_tight_box_solves.get()
    }

    /// Uncached edge/face gap evaluations (`topology::edgeuse::p1::calc_max_edge_face_gap`)
    /// performed by `topology::edgeuse::p3::fit_tolerance` (#20158). Not the fork's.
    #[must_use]
    pub fn fit_gap_calcs(&self) -> u64 {
        self.fit_gap_calcs.get()
    }

    /// Ball sections solved square to a blended edge
    /// (`blend::fillet_executive::session::ball_regular::ball_section_at`), so a test can
    /// check how many the refusals before a blend's construction solve per edge. Not the
    /// fork's (#21435).
    #[must_use]
    pub fn ball_sections(&self) -> u64 {
        self.ball_sections.get()
    }

    /// Edges, edge uses and faces asked whether an edit bound their geometry under its
    /// kernel identities, at its end (`topology::brep::p3::kernel_named_edit`): those
    /// written since the B-rep's last such rebind, or all of a B-rep without that log, so a
    /// stitch's glues each ask what they wrote, not the whole body (#13844). Not the fork's.
    #[must_use]
    pub fn geometry_owner_visits(&self) -> u64 {
        self.geometry_owner_visits.get()
    }

    /// Full passes to give missing weights a value in measured surface control-point edits.
    #[must_use]
    pub fn surface_control_net_weight_passes(&self) -> u64 {
        self.surface_control_net_weight_passes.get()
    }

    /// Rounds that fit Bézier patches to a rational starter surface.
    #[must_use]
    pub fn rational_surface_approximation_rounds(&self) -> u64 {
        self.rational_surface_approximation_rounds.get()
    }

    /// Whole copies of a surface cache (its tree, patches and surface) made for the solves
    /// of a surface/surface intersection's boundary start points
    /// (`SurfaceIntersector::find_boundary_start_points`), which upstream runs on the
    /// surface's one cache: each a pass over the surface's whole decomposition. Not the
    /// fork's (#26359).
    #[must_use]
    pub fn boundary_solve_cache_copies(&self) -> u64 {
        self.boundary_solve_cache_copies.get()
    }

    /// Builds of the surface decomposition a trimmed surface cache starts from
    /// (`SmSurfaceCache::BuildTree` for a derived cache): each a pass over the surface's
    /// whole net, before any face boundary is implanted. One the surface's memo answers
    /// (`BaseTreeMemo`) is not counted. Not the fork's (#26359).
    #[must_use]
    pub fn derived_cache_tree_builds(&self) -> u64 {
        self.derived_cache_tree_builds.get()
    }

    /// Face trim domains a fillet's split worked out from the face's trim curves, to classify
    /// points on the two faces of a split (#6478): a split keeps each face's domain for all
    /// its classifications, so this grows with the faces split, not with the points.
    #[must_use]
    pub fn face_trim_domains(&self) -> u64 {
        self.face_trim_domains.get()
    }

    /// Snapshots of a skin's B-rep that its pass making flat walls planes took
    /// (`flat_walls_as_planes`, #32999): one for the pass when every flat wall is replaced, so
    /// this grows with the skins made, not with their walls. Not the fork's.
    #[must_use]
    pub fn flat_wall_snapshots(&self) -> u64 {
        self.flat_wall_snapshots.get()
    }

    /// Copies of a whole B-rep that the partial-coincidence heal took to try a candidate edit
    /// and roll it back if refused (`heal::partial_coincidence`'s rollback guard). A candidate
    /// its certification refuses takes none (#32995): with one copy each, the heal grew with
    /// the candidates times the body's size. Not the fork's.
    #[must_use]
    pub fn heal_candidate_snapshots(&self) -> u64 {
        self.heal_candidate_snapshots.get()
    }

    /// Checks of a B-rep as it was before a candidate edit of the partial-coincidence heal
    /// (its local check, loop crossings and seams), made only for an edit that is kept up to
    /// them (#32995). Not the fork's.
    #[must_use]
    pub fn heal_candidate_checks(&self) -> u64 {
        self.heal_candidate_checks.get()
    }

    /// Lines intersected with a face to tell which side of a shell is its inside
    /// ([`is_inner_shell`](crate::topology::topology_traverser::is_inner_shell),
    /// SolidCraft#36481). Not the fork's.
    #[must_use]
    pub fn inner_shell_ray_solves(&self) -> u64 {
        self.inner_shell_ray_solves.get()
    }

    /// Zeroes every count (`SmWorkCounters::Reset`).
    pub fn reset(&self) {
        self.face_pairs.set(0);
        self.ssi_leaf_pairs_apart.set(0);
        self.ssi_apart_pieces.set(0);
        self.ssi_starts_skipped.set(0);
        self.ssi_starts_solved.set(0);
        self.loops_classified.set(0);
        self.wall_body_copies.set(0);
        self.keep_feature_creases.set(0);
        self.proto_edge_intersections.set(0);
        self.shell_traversal_faces.set(0);
        self.proto_vertex_point_solves.set(0);
        self.merge_record_visits.set(0);
        self.infinite_region_searches.set(0);
        self.face_extreme_control_points.set(0);
        self.feet_tm_coefficients.set(0);
        self.mass_iso_evaluations.set(0);
        self.mass_closure_evaluations.set(0);
        self.mass_turned_passes.set(0);
        self.coincident_curves_classified.set(0);
        self.containment_edge_drops.set(0);
        self.loop_walks.set(0);
        self.loop_walk_edge_uses.set(0);
        self.target_record_seedings.set(0);
        self.classification_snapshots.set(0);
        self.orient_boxes.set(0);
        self.ball_certified_roots.set(0);
        self.line_scratch_boxes.set(0);
        self.line_roots_added.set(0);
        self.line_leaves_not_run.set(0);
        self.line_leaves_finished.set(0);
        self.line_leaves_at_limit.set(0);
        self.line_roots_unshown.set(0);
        self.line_exclusion_boxes.set(0);
        self.line_exclusions_out_of_budget.set(0);
        self.line_solves.set(0);
        self.line_solves_at_limit.set(0);
        self.line_searches_reused.set(0);
        self.edge_source_caches_built.set(0);
        self.line_components.set(0);
        self.line_strips.set(0);
        self.line_strip_boxes.set(0);
        self.line_strips_at_limit.set(0);
        self.line_drop_enclosures.set(0);
        self.line_boxes_dropped.set(0);
        self.line_boxes_dropped_across.set(0);
        self.curved_edge_runs.set(0);
        self.blends_recertified.set(0);
        self.vertex_drops.set(0);
        self.seam_tests.set(0);
        self.contact_stretch_certifications.set(0);
        self.uv_trim_builds.set(0);
        self.moved_edges_unproved.set(0);
        self.trim_deviation_bounds.set(0);
        self.split_face_classifications.set(0);
        self.fillet_split_face_classifications.set(0);
        self.face_intersections.set(0);
        self.same_parameter_bisections.set(0);
        self.fitted_trim_bisections.set(0);
        self.cone_net_residuals.set(0);
        self.cone_residual_pieces.set(0);
        self.cone_residual_evaluations.set(0);
        self.band_face_solves.set(0);
        self.band_edge_solves.set(0);
        self.band_pairs_sampled.set(0);
        self.tangent_rollover_tests.set(0);
        self.fillet_record_visits.set(0);
        self.rollover_edge_visits.set(0);
        self.meeting_target_reads.set(0);
        self.shells.set(0);
        self.booleans.set(0);
        self.cylinder_rings.set(0);
        self.mates_worked_ahead.set(0);
        self.apart_unions.set(0);
        self.volume_sign_decisions.set(0);
        self.move_trim_bisection_pieces.set(0);
        self.trim_bisection_pieces.set(0);
        self.moved_trims_proved.set(0);
        self.intersection_trims_carried.set(0);
        self.edge_tight_box_solves.set(0);
        self.fit_gap_calcs.set(0);
        self.ball_sections.set(0);
        self.geometry_owner_visits.set(0);
        self.blend_knot_line_checks.set(0);
        self.surface_control_net_weight_passes.set(0);
        self.rational_surface_approximation_rounds.set(0);
        self.boundary_solve_cache_copies.set(0);
        self.derived_cache_tree_builds.set(0);
        self.face_trim_domains.set(0);
        self.flat_wall_snapshots.set(0);
        self.heal_candidate_snapshots.set(0);
        self.heal_candidate_checks.set(0);
        self.inner_shell_ray_solves.set(0);
    }

    /// Counts one solve of an edge curve's tight box.
    pub fn add_edge_tight_box_solve(&self) {
        self.edge_tight_box_solves
            .set(self.edge_tight_box_solves.get().saturating_add(1));
    }

    /// Counts one trim a rigid move proved covered again.
    pub fn add_moved_trim_proved(&self) {
        self.moved_trims_proved
            .set(self.moved_trims_proved.get().saturating_add(1));
    }

    /// Counts one trim carried onto an intersection edge on a cylinder or a torus.
    pub fn add_intersection_trim_carried(&self) {
        self.intersection_trims_carried
            .set(self.intersection_trims_carried.get().saturating_add(1));
    }

    /// Counts `pieces` bisection pieces evaluated while certifying a moved trim's gap.
    pub fn add_move_trim_bisection_pieces(&self, pieces: u64) {
        self.move_trim_bisection_pieces
            .set(self.move_trim_bisection_pieces.get().saturating_add(pieces));
    }

    /// Counts `pieces` bisection pieces evaluated while bounding a trim's distance from its
    /// edge.
    pub fn add_trim_bisection_pieces(&self, pieces: u64) {
        self.trim_bisection_pieces
            .set(self.trim_bisection_pieces.get().saturating_add(pieces));
    }

    /// Counts one ball section solved square to a blended edge.
    pub fn add_ball_section(&self) {
        self.ball_sections
            .set(self.ball_sections.get().saturating_add(1));
    }

    /// Counts one uncached edge/face gap calculation inside `fit_tolerance`.
    pub fn add_fit_gap_calc(&self) {
        self.fit_gap_calcs
            .set(self.fit_gap_calcs.get().saturating_add(1));
    }

    /// Counts one intersection of a blend's section with a face.
    pub fn add_band_face_solve(&self) {
        self.band_face_solves
            .set(self.band_face_solves.get().saturating_add(1));
    }

    /// Counts one intersection of an edge with a station's plane.
    pub fn add_band_edge_solve(&self) {
        self.band_edge_solves
            .set(self.band_edge_solves.get().saturating_add(1));
    }

    /// Counts one pair of rails the band check samples.
    pub fn add_band_pair_sampled(&self) {
        self.band_pairs_sampled
            .set(self.band_pairs_sampled.get().saturating_add(1));
    }

    /// Counts one edge asked whether a rail may roll over it.
    pub fn add_tangent_rollover_test(&self) {
        self.tangent_rollover_tests
            .set(self.tangent_rollover_tests.get().saturating_add(1));
    }

    /// Counts `visits` records a blend's seeding before an edit visited.
    pub fn add_fillet_record_visits(&self, visits: u64) {
        self.fillet_record_visits
            .set(self.fillet_record_visits.get().saturating_add(visits));
    }

    /// Counts `edges` listed by a blend's roll-over pass.
    pub fn add_rollover_edge_visits(&self, edges: u64) {
        self.rollover_edge_visits
            .set(self.rollover_edge_visits.get().saturating_add(edges));
    }

    /// Counts `reads` of asked vertices by a meeting walk.
    pub fn add_meeting_target_reads(&self, reads: usize) {
        self.meeting_target_reads.set(
            self.meeting_target_reads
                .get()
                .saturating_add(u64::try_from(reads).unwrap_or(u64::MAX)),
        );
    }

    /// Counts one shell of a whole body.
    pub fn add_shell(&self) {
        self.shells.set(self.shells.get().saturating_add(1));
    }

    /// Counts one boolean of two B-reps.
    pub fn add_boolean(&self) {
        self.booleans.set(self.booleans.get().saturating_add(1));
    }

    /// Counts one cylinder wall moved by a ring and committed.
    pub fn add_cylinder_ring(&self) {
        self.cylinder_rings
            .set(self.cylinder_rings.get().saturating_add(1));
    }

    /// Puts the count of [`WorkCounters::cylinder_rings`] back to `n`, taken before a call
    /// whose edit was then not kept: its ring was rolled back with the body.
    pub fn set_cylinder_rings(&self, n: u64) {
        self.cylinder_rings.set(n);
    }

    /// Counts `n` offset mates worked out ahead.
    pub fn add_mates_worked_ahead(&self, n: usize) {
        let n = u64::try_from(n).unwrap_or(u64::MAX);
        self.mates_worked_ahead
            .set(self.mates_worked_ahead.get().saturating_add(n));
    }

    /// Counts one union of two solids made side by side.
    pub fn add_apart_union(&self) {
        self.apart_unions
            .set(self.apart_unions.get().saturating_add(1));
    }

    /// Counts one sign of a closed body's volume decided.
    pub fn add_volume_sign_decision(&self) {
        self.volume_sign_decisions
            .set(self.volume_sign_decisions.get().saturating_add(1));
    }

    /// Counts one support knot-line check in the blend's crossing-station walk.
    pub fn add_blend_knot_line_check(&self) {
        self.blend_knot_line_checks
            .set(self.blend_knot_line_checks.get().saturating_add(1));
    }

    /// Counts one UV trim curve built.
    pub fn add_uv_trim_build(&self) {
        self.uv_trim_builds
            .set(self.uv_trim_builds.get().saturating_add(1));
    }

    /// Counts one moved edge taken on its measured gaps alone.
    pub fn add_moved_edge_unproved(&self) {
        self.moved_edges_unproved
            .set(self.moved_edges_unproved.get().saturating_add(1));
    }

    /// Counts one certified bound on a trim's distance from its edge.
    pub fn add_trim_deviation_bound(&self) {
        self.trim_deviation_bounds
            .set(self.trim_deviation_bounds.get().saturating_add(1));
    }

    /// Counts one point classified on the two faces a face was split into.
    pub fn add_split_face_classification(&self) {
        self.split_face_classifications
            .set(self.split_face_classifications.get().saturating_add(1));
    }

    /// Counts one point a fillet's split-face update classifies on the two faces a
    /// target face was split into.
    pub fn add_fillet_split_face_classification(&self) {
        self.fillet_split_face_classifications.set(
            self.fillet_split_face_classifications
                .get()
                .saturating_add(1),
        );
    }

    /// Counts one pair of faces intersected.
    pub fn add_face_intersection(&self) {
        self.face_intersections
            .set(self.face_intersections.get().saturating_add(1));
    }

    /// Counts one same-parameter bound that runs its bisection.
    pub fn add_same_parameter_bisection(&self) {
        self.same_parameter_bisections
            .set(self.same_parameter_bisections.get().saturating_add(1));
    }

    /// Counts one trim bound as sets that runs its bisection.
    pub fn add_fitted_trim_bisection(&self) {
        self.fitted_trim_bisections
            .set(self.fitted_trim_bisections.get().saturating_add(1));
    }

    /// Counts one enclosure of a cone's net against the cone that runs its sweep.
    pub fn add_cone_net_residual(&self) {
        self.cone_net_residuals
            .set(self.cone_net_residuals.get().saturating_add(1));
    }

    /// Counts one piece of a cone net's sweep partition bisected.
    pub fn add_cone_residual_piece(&self) {
        self.cone_residual_pieces
            .set(self.cone_residual_pieces.get().saturating_add(1));
    }

    /// Counts one piece bound taken in a cone net's bisection.
    pub fn add_cone_residual_evaluation(&self) {
        self.cone_residual_evaluations
            .set(self.cone_residual_evaluations.get().saturating_add(1));
    }

    /// Counts one edge or vertex asked whether it is a seam or a pole of a face.
    pub fn add_seam_test(&self) {
        self.seam_tests.set(self.seam_tests.get().saturating_add(1));
    }

    /// Counts one stretch certified for a contact's move to a curve end.
    pub fn add_contact_stretch_certification(&self) {
        self.contact_stretch_certifications
            .set(self.contact_stretch_certifications.get().saturating_add(1));
    }

    /// Counts one vertex a classified curve is solved against.
    pub fn add_vertex_drop(&self) {
        self.vertex_drops
            .set(self.vertex_drops.get().saturating_add(1));
    }

    /// Counts one face pair examined for intersection.
    pub fn add_face_pair(&self) {
        self.face_pairs.set(self.face_pairs.get().saturating_add(1));
    }

    /// Counts one leaf pair proved apart.
    pub fn add_ssi_leaf_pair_apart(&self) {
        self.ssi_leaf_pairs_apart
            .set(self.ssi_leaf_pairs_apart.get().saturating_add(1));
    }

    /// Counts `n` pieces measured by the leaf pair hull test.
    pub fn add_ssi_apart_pieces(&self, n: u64) {
        self.ssi_apart_pieces
            .set(self.ssi_apart_pieces.get().saturating_add(n));
    }

    /// Counts `n` start points not solved.
    pub fn add_ssi_starts_skipped(&self, n: u64) {
        self.ssi_starts_skipped
            .set(self.ssi_starts_skipped.get().saturating_add(n));
    }

    /// Counts `n` start points solved.
    pub fn add_ssi_starts_solved(&self, n: u64) {
        self.ssi_starts_solved
            .set(self.ssi_starts_solved.get().saturating_add(n));
    }

    /// Counts one inner loop classified against a new face.
    pub fn add_loop_classified(&self) {
        self.loops_classified
            .set(self.loops_classified.get().saturating_add(1));
    }

    /// Counts one copy of a body keep features reads feature walls from.
    pub fn add_wall_body_copy(&self) {
        self.wall_body_copies
            .set(self.wall_body_copies.get().saturating_add(1));
    }

    /// Counts one crease keep features computes between a sheet face and a wall.
    pub fn add_keep_feature_crease(&self) {
        self.keep_feature_creases
            .set(self.keep_feature_creases.get().saturating_add(1));
    }

    /// Counts one curve intersection of two proto edges.
    pub fn add_proto_edge_intersection(&self) {
        self.proto_edge_intersections
            .set(self.proto_edge_intersections.get().saturating_add(1));
    }

    /// Counts one face marked by a shell traversal.
    pub fn add_shell_traversal_face(&self) {
        self.shell_traversal_faces
            .set(self.shell_traversal_faces.get().saturating_add(1));
    }

    /// Counts one point solve of a proto vertex against a proto edge.
    pub fn add_proto_vertex_point_solve(&self) {
        self.proto_vertex_point_solves
            .set(self.proto_vertex_point_solves.get().saturating_add(1));
    }

    /// Counts `visits` entities an edit's geometry owner rebind asked.
    pub fn add_geometry_owner_visits(&self, visits: u64) {
        self.geometry_owner_visits
            .set(self.geometry_owner_visits.get().saturating_add(visits));
    }

    pub fn add_surface_control_net_weight_pass(&self) {
        self.surface_control_net_weight_passes.set(
            self.surface_control_net_weight_passes
                .get()
                .saturating_add(1),
        );
    }

    pub fn add_rational_surface_approximation_round(&self) {
        self.rational_surface_approximation_rounds.set(
            self.rational_surface_approximation_rounds
                .get()
                .saturating_add(1),
        );
    }

    /// Counts one whole copy of a surface cache made for a boundary start-point solve.
    pub fn add_boundary_solve_cache_copy(&self) {
        self.boundary_solve_cache_copies
            .set(self.boundary_solve_cache_copies.get().saturating_add(1));
    }

    /// Counts one build of the surface decomposition a trimmed surface cache starts from.
    pub fn add_derived_cache_tree_build(&self) {
        self.derived_cache_tree_builds
            .set(self.derived_cache_tree_builds.get().saturating_add(1));
    }

    /// Counts `visits` slots and keys visited for a list operand merge's records.
    pub fn add_merge_record_visits(&self, visits: u64) {
        self.merge_record_visits
            .set(self.merge_record_visits.get().saturating_add(visits));
    }

    /// Counts one search for a B-rep's infinite region.
    pub fn add_infinite_region_search(&self) {
        self.infinite_region_searches
            .set(self.infinite_region_searches.get().saturating_add(1));
    }

    /// Counts the control points of the net one trimmed-face extreme solve ran on.
    pub fn add_face_extreme_control_points(&self, n: u64) {
        self.face_extreme_control_points
            .set(self.face_extreme_control_points.get().saturating_add(n));
    }

    /// Counts one face trim domain worked out for a split's classifications.
    pub fn add_face_trim_domain(&self) {
        self.face_trim_domains
            .set(self.face_trim_domains.get().saturating_add(1));
    }

    /// Counts one snapshot a pass making a skin's flat walls planes took.
    pub fn add_flat_wall_snapshot(&self) {
        self.flat_wall_snapshots
            .set(self.flat_wall_snapshots.get().saturating_add(1));
    }

    /// Counts one copy of a B-rep taken to try a partial-coincidence heal candidate.
    pub fn add_heal_candidate_snapshot(&self) {
        self.heal_candidate_snapshots
            .set(self.heal_candidate_snapshots.get().saturating_add(1));
    }

    /// Counts one check of a B-rep as it was before a partial-coincidence heal candidate.
    pub fn add_heal_candidate_check(&self) {
        self.heal_candidate_checks
            .set(self.heal_candidate_checks.get().saturating_add(1));
    }

    /// Counts one line intersected with a face to tell which side of a shell is its inside.
    pub fn add_inner_shell_ray_solve(&self) {
        self.inner_shell_ray_solves
            .set(self.inner_shell_ray_solves.get().saturating_add(1));
    }

    /// Counts one evaluation of a mass-property iso-curve integrand.
    pub fn add_mass_iso_evaluation(&self) {
        self.mass_iso_evaluations
            .set(self.mass_iso_evaluations.get().saturating_add(1));
    }

    /// Counts one evaluation of a mass-property closure strip's integrand.
    pub fn add_mass_closure_evaluation(&self) {
        self.mass_closure_evaluations
            .set(self.mass_closure_evaluations.get().saturating_add(1));
    }

    /// Counts one body measured again turned ([`WorkCounters::mass_turned_passes`]).
    pub fn add_mass_turned_pass(&self) {
        self.mass_turned_passes
            .set(self.mass_turned_passes.get().saturating_add(1));
    }

    /// Every counter, in the order the struct declares them ([`Counted`] names them by it).
    fn cells(&self) -> [&Cell<u64>; COUNTERS] {
        // every counter, by name: a new counter must be added here to compile
        let Self {
            face_pairs,
            ssi_leaf_pairs_apart,
            ssi_apart_pieces,
            ssi_starts_skipped,
            ssi_starts_solved,
            loops_classified,
            wall_body_copies,
            keep_feature_creases,
            proto_edge_intersections,
            shell_traversal_faces,
            proto_vertex_point_solves,
            merge_record_visits,
            infinite_region_searches,
            face_extreme_control_points,
            feet_tm_coefficients,
            mass_iso_evaluations,
            mass_closure_evaluations,
            mass_turned_passes,
            coincident_curves_classified,
            containment_edge_drops,
            loop_walks,
            loop_walk_edge_uses,
            target_record_seedings,
            classification_snapshots,
            orient_boxes,
            ball_certified_roots,
            curved_edge_runs,
            blends_recertified,
            vertex_drops,
            seam_tests,
            line_scratch_boxes,
            line_roots_added,
            line_leaves_not_run,
            line_leaves_finished,
            line_leaves_at_limit,
            line_roots_unshown,
            line_exclusion_boxes,
            line_exclusions_out_of_budget,
            line_solves,
            line_solves_at_limit,
            line_searches_reused,
            edge_source_caches_built,
            line_components,
            line_strips,
            line_strip_boxes,
            line_strips_at_limit,
            line_drop_enclosures,
            line_boxes_dropped,
            line_boxes_dropped_across,
            contact_stretch_certifications,
            uv_trim_builds,
            moved_edges_unproved,
            trim_deviation_bounds,
            split_face_classifications,
            fillet_split_face_classifications,
            face_intersections,
            same_parameter_bisections,
            fitted_trim_bisections,
            cone_net_residuals,
            cone_residual_pieces,
            cone_residual_evaluations,
            band_face_solves,
            band_edge_solves,
            band_pairs_sampled,
            tangent_rollover_tests,
            fillet_record_visits,
            rollover_edge_visits,
            meeting_target_reads,
            shells,
            booleans,
            cylinder_rings,
            mates_worked_ahead,
            apart_unions,
            volume_sign_decisions,
            move_trim_bisection_pieces,
            trim_bisection_pieces,
            moved_trims_proved,
            intersection_trims_carried,
            edge_tight_box_solves,
            fit_gap_calcs,
            ball_sections,
            geometry_owner_visits,
            blend_knot_line_checks,
            surface_control_net_weight_passes,
            rational_surface_approximation_rounds,
            boundary_solve_cache_copies,
            derived_cache_tree_builds,
            face_trim_domains,
            flat_wall_snapshots,
            heal_candidate_snapshots,
            heal_candidate_checks,
            inner_shell_ray_solves,
        } = self;
        [
            face_pairs,
            ssi_leaf_pairs_apart,
            ssi_apart_pieces,
            ssi_starts_skipped,
            ssi_starts_solved,
            loops_classified,
            wall_body_copies,
            keep_feature_creases,
            proto_edge_intersections,
            shell_traversal_faces,
            proto_vertex_point_solves,
            merge_record_visits,
            infinite_region_searches,
            face_extreme_control_points,
            feet_tm_coefficients,
            mass_iso_evaluations,
            mass_closure_evaluations,
            mass_turned_passes,
            coincident_curves_classified,
            containment_edge_drops,
            loop_walks,
            loop_walk_edge_uses,
            target_record_seedings,
            classification_snapshots,
            orient_boxes,
            ball_certified_roots,
            curved_edge_runs,
            blends_recertified,
            vertex_drops,
            seam_tests,
            line_scratch_boxes,
            line_roots_added,
            line_leaves_not_run,
            line_leaves_finished,
            line_leaves_at_limit,
            line_roots_unshown,
            line_exclusion_boxes,
            line_exclusions_out_of_budget,
            line_solves,
            line_solves_at_limit,
            line_searches_reused,
            edge_source_caches_built,
            line_components,
            line_strips,
            line_strip_boxes,
            line_strips_at_limit,
            line_drop_enclosures,
            line_boxes_dropped,
            line_boxes_dropped_across,
            contact_stretch_certifications,
            uv_trim_builds,
            moved_edges_unproved,
            trim_deviation_bounds,
            split_face_classifications,
            fillet_split_face_classifications,
            face_intersections,
            same_parameter_bisections,
            fitted_trim_bisections,
            cone_net_residuals,
            cone_residual_pieces,
            cone_residual_evaluations,
            band_face_solves,
            band_edge_solves,
            band_pairs_sampled,
            tangent_rollover_tests,
            fillet_record_visits,
            rollover_edge_visits,
            meeting_target_reads,
            shells,
            booleans,
            cylinder_rings,
            mates_worked_ahead,
            apart_unions,
            volume_sign_decisions,
            move_trim_bisection_pieces,
            trim_bisection_pieces,
            moved_trims_proved,
            intersection_trims_carried,
            edge_tight_box_solves,
            fit_gap_calcs,
            ball_sections,
            geometry_owner_visits,
            blend_knot_line_checks,
            surface_control_net_weight_passes,
            rational_surface_approximation_rounds,
            boundary_solve_cache_copies,
            derived_cache_tree_builds,
            face_trim_domains,
            flat_wall_snapshots,
            heal_candidate_snapshots,
            heal_candidate_checks,
            inner_shell_ray_solves,
        ]
    }

    /// The counts this kernel holds, taken from it (each counter left at zero): those that
    /// are not zero, by counter, for work done beside the caller's kernel that the caller may
    /// take as its own ([`Self::add_counted`]).
    pub fn take_counted(&self) -> Counted {
        let mut taken = Vec::new();
        for (i, cell) in (0u8..).zip(self.cells()) {
            let n = cell.replace(0);
            if n != 0 {
                taken.push((i, n));
            }
        }
        Counted(taken)
    }

    /// Adds `counted` (taken by [`Self::take_counted`] from a worker's kernel) to this
    /// kernel's counts.
    pub fn add_counted(&self, counted: &Counted) {
        let cells = self.cells();
        for &(i, n) in &counted.0 {
            if let Some(cell) = cells.get(usize::from(i)) {
                cell.set(cell.get().saturating_add(n));
            }
        }
    }

    /// Counts `n` series coefficients a feet Taylor model computed.
    pub fn add_feet_tm_coefficients(&self, n: u64) {
        self.feet_tm_coefficients
            .set(self.feet_tm_coefficients.get().saturating_add(n));
    }

    /// Counts one edge curve of coincident faces classified on both.
    pub fn add_coincident_curve_classified(&self) {
        self.coincident_curves_classified
            .set(self.coincident_curves_classified.get().saturating_add(1));
    }

    /// Counts one drop of a containment test's point onto an edge curve.
    pub fn add_containment_edge_drop(&self) {
        self.containment_edge_drops
            .set(self.containment_edge_drops.get().saturating_add(1));
    }

    /// Counts one walk of a loop around a point.
    pub fn add_loop_walk(&self) {
        self.loop_walks.set(self.loop_walks.get().saturating_add(1));
    }

    /// Counts one edge use a loop walk steps along.
    pub fn add_loop_walk_edge_use(&self) {
        self.loop_walk_edge_uses
            .set(self.loop_walk_edge_uses.get().saturating_add(1));
    }

    /// Counts one seeding of a fillet session's records over its whole target.
    pub fn add_target_record_seeding(&self) {
        self.target_record_seedings
            .set(self.target_record_seedings.get().saturating_add(1));
    }

    /// Counts one copy of a B-rep made for a curve-on-face classification.
    pub fn add_classification_snapshot(&self) {
        self.classification_snapshots
            .set(self.classification_snapshots.get().saturating_add(1));
    }

    /// Counts one whole-B-rep box computed for orienting its faces.
    pub fn add_orient_box(&self) {
        self.orient_boxes
            .set(self.orient_boxes.get().saturating_add(1));
    }

    /// Counts one ball corner's certified root.
    pub fn add_ball_certified_root(&self) {
        self.ball_certified_roots
            .set(self.ball_certified_roots.get().saturating_add(1));
    }

    /// Counts one leaf's certified line pass: the boxes it enclosed, the roots it left
    /// unreported, and how it ended.
    pub fn add_line_pass(
        &self,
        boxes: u64,
        unshown: u64,
        stop: crate::surface::surface::certified_line::Stop,
    ) {
        use crate::surface::surface::certified_line::Stop;
        self.line_scratch_boxes
            .set(self.line_scratch_boxes.get().saturating_add(boxes));
        self.line_roots_unshown
            .set(self.line_roots_unshown.get().saturating_add(unshown));
        let leaves = match stop {
            Stop::NotRun => &self.line_leaves_not_run,
            Stop::Finished => &self.line_leaves_finished,
            Stop::AtLimit => &self.line_leaves_at_limit,
        };
        leaves.set(leaves.get().saturating_add(1));
    }

    /// Counts one leaf's exclusion phase: the enclosures it made, and whether it stopped
    /// at its budget.
    pub fn add_line_exclusion(&self, boxes: u64, out_of_budget: bool) {
        self.line_exclusion_boxes
            .set(self.line_exclusion_boxes.get().saturating_add(boxes));
        if out_of_budget {
            self.line_exclusions_out_of_budget
                .set(self.line_exclusions_out_of_budget.get().saturating_add(1));
        }
    }

    /// Counts one culled strip: the enclosures it made, and whether it ran out of its
    /// budget.
    pub fn add_line_strip(
        &self,
        boxes: u64,
        stop: crate::surface::surface::certified_line::Stop,
    ) {
        use crate::surface::surface::certified_line::Stop;
        self.line_strips
            .set(self.line_strips.get().saturating_add(1));
        self.line_strip_boxes
            .set(self.line_strip_boxes.get().saturating_add(boxes));
        if stop == Stop::AtLimit {
            self.line_strips_at_limit
                .set(self.line_strips_at_limit.get().saturating_add(1));
        }
    }

    /// Counts one solve's drop: its side enclosures and the boxes it dropped.
    pub fn add_line_drops(&self, drops: &crate::surface::surface::certified_line::Drops) {
        let n = |x: usize| u64::try_from(x).unwrap_or(u64::MAX);
        self.line_drop_enclosures.set(
            self.line_drop_enclosures
                .get()
                .saturating_add(n(drops.enclosures)),
        );
        self.line_boxes_dropped.set(
            self.line_boxes_dropped
                .get()
                .saturating_add(n(drops.no_root.saturating_add(drops.edge))),
        );
        self.line_boxes_dropped_across.set(
            self.line_boxes_dropped_across
                .get()
                .saturating_add(n(drops.across)),
        );
    }

    /// Counts one solve the certified line pass searched: its components, and whether a
    /// leaf of it stopped at its bound.
    pub fn add_line_solve(&self, components: u64, at_limit: bool) {
        self.line_solves
            .set(self.line_solves.get().saturating_add(1));
        self.line_components
            .set(self.line_components.get().saturating_add(components));
        if at_limit {
            self.line_solves_at_limit
                .set(self.line_solves_at_limit.get().saturating_add(1));
        }
    }

    /// Counts one solve that took a kept search of the certified line pass.
    pub fn add_line_search_reused(&self) {
        self.line_searches_reused
            .set(self.line_searches_reused.get().saturating_add(1));
    }

    /// Counts one source curve cache an edge loop of a curve classification built.
    pub fn add_edge_source_cache_built(&self) {
        self.edge_source_caches_built
            .set(self.edge_source_caches_built.get().saturating_add(1));
    }

    /// Counts one crossing the certified line pass added.
    pub fn add_line_root(&self) {
        self.line_roots_added
            .set(self.line_roots_added.get().saturating_add(1));
    }

    /// Counts one curved piece certified to run along a face edge.
    pub fn add_curved_edge_run(&self) {
        self.curved_edge_runs
            .set(self.curved_edge_runs.get().saturating_add(1));
    }

    /// Counts one procedural blend recertified as its record's face got it back.
    pub fn add_blend_recertified(&self) {
        self.blends_recertified
            .set(self.blends_recertified.get().saturating_add(1));
    }
}

/// Emits the [`UpstreamFixes`] definition it wraps unchanged, plus
/// [`UpstreamFixes::NAMES`], [`UpstreamFixes::flags`], [`UpstreamFixes::all`] and
/// [`UpstreamFixes::flag_mut`]
/// read from that same field list, so a field is listed by name with no second
/// place to edit (#2014). It
/// accepts only `pub <name>: bool` fields (each with its doc comment), so a field of
/// another type fails to compile instead of being left out of the list.
///
/// The field list itself is generated: `build.rs` reads `src/kernel/fixes/`, one file per
/// field (`<field>.md`, holding the field's doc), and writes `upstream_fix_fields!`, which
/// passes the struct's attributes and name given to it here with every field, sorted by
/// name. So adding or retiring a flag adds or deletes its own file, and no line that
/// another flag's change touches.
macro_rules! upstream_fixes {
    (
        $(#[$meta:meta])*
        pub struct $name:ident {
            $(
                $(#[$field_meta:meta])*
                pub $field:ident: bool
            ),* $(,)?
        }
    ) => {
        $(#[$meta])*
        pub struct $name {
            $(
                $(#[$field_meta])*
                pub $field: bool,
            )*
        }

        impl $name {
            /// The name of every flag (its field name), sorted by name (the fields'
            /// declaration order).
            pub const NAMES: &'static [&'static str] = &[$(stringify!($field)),*];

            /// Every flag as `(name, on)`, sorted by name: the names of
            /// [`Self::NAMES`], each with its field's value.
            pub fn flags(&self) -> impl Iterator<Item = (&'static str, bool)> {
                Self::NAMES.iter().copied().zip([$(self.$field),*])
            }

            /// Every flag on: all the opt-in fixes, none of upstream's behaviour where
            /// a fix exists. Unlike [`Default`] (every flag off, the pinned C++), this
            /// includes fixes that are known not to combine cleanly or to be
            /// incomplete; each field's doc says
            /// which.
            pub fn all() -> Self {
                Self {
                    $($field: true,)*
                }
            }

            /// The flag whose field name is `name` (one of [`Self::NAMES`]), to set
            /// or read by name; `None` for any other name.
            pub fn flag_mut(&mut self, name: &str) -> Option<&mut bool> {
                match name {
                    $(stringify!($field) => Some(&mut self.$field),)*
                    _ => None,
                }
            }

            /// Calls `emit` for each 64-bit word of packed flag bits (in the sorted field
            /// order of [`Self::NAMES`]) and returns the total number of flags.
            pub fn for_each_flag_word(&self, mut emit: impl FnMut(u64)) -> usize {
                let flags = [$(self.$field),*];
                let mut word = 0u64;
                let mut bit = 0u32;
                for on in flags {
                    if on {
                        word |= 1u64 << bit;
                    }
                    bit += 1;
                    if bit == 64 {
                        emit(word);
                        word = 0;
                        bit = 0;
                    }
                }
                if bit > 0 {
                    emit(word);
                }
                flags.len()
            }
        }
    };
}

// `upstream_fix_fields!`: the field list, one file per flag in `src/kernel/fixes/`
// (generated by build.rs; see `upstream_fixes!`).
// @generated by solidcore's build.rs from src/kernel/fixes/ (one file per flag, sorted by name).
macro_rules! upstream_fix_fields {
    ($($head:tt)*) => {
        upstream_fixes! {
            $($head)*
            {
                #[doc = " `N_SrfIsClosedSmooth` ([`crate::nurbs::srf_basic::Surface::is_closed_smooth_with_fixes`]) takes the G1 test across the seam at a station where the derivative across the seam vanishes (a collapsed row, a pole on the seam: shorter than `0.001 * NL_MTOL`, the pole test of `N_SrfEvalPtNormalAtPole`) by its limit, the mixed derivative `S_uv` (`S_uv` for the v seam), negated at the end of the domain, where upstream takes the angle of the two vanishing vectors: their rounding then decides between `NL_GEO_ERR` (two exact zeros), not smooth (two noise vectors at any angle) and smooth, so a sphere is not reported closed and smooth in u (WR-725, #2521; solidcore-native, no fork commit)."]
                pub closed_smooth_pole_tangent_limit: bool,
                #[doc = " `CalcTorusFilletGeom` revolves a linear section into a cone (WR-421, #420), stored as the `SmCone` it is: the revolution's NURBS form is copied (`SmBSplineSurface::Copy`) and passed through `CopyAndAddAnalytics`, and when that gives a cone it is the fillet surface and the rails are made on it (as a straight edge's round is stored as its cylinder); anything else stays the surface of revolution (WR-572, #1503; the fork's tangency-labs/smlib@b5743ec)."]
                pub fillet_chamfer_cone_on_arc: bool,
                #[doc = " The fillet solver decides whether a constant round is exact by one classification of its spine (the curve the ball's centre runs on) from its faces' kinds and placement, read as the natural quadrics they lie on (plane, sphere, circular cylinder or cone, an offset of one): a line (two planes; a plane or cylinder parallel to a cylinder's axis) is built as the cylinder (a chamfer on it between two planes, a linear section, as the plane through its two rails, run on past its stations as the cylinder is and keeping its chord definition, not traced: #22797), a circle about a common axis (coaxial quadrics, a plane square to the axis, a sphere's centre on it) as the section turned about that axis, a point (two cylinders as wide as the ball, axes meeting) as the ball's piece; every other round is traced. This replaces upstream's try-and-fall-through chain (`CanMakeAnalytic`, planes and cones only, then cylinder, torus and the sphere, each deciding from the edge's shape) at `CalcFilletGeom` and at `ReCalcFilletGeom` (where a line round is rebuilt as its cylinder, not the cone), and a builder's failure is then an error, not a trace. So a round on a sphere is exact, and a circular round's frame comes from the faces' axis, not the edge's `IsArc` (WR-669; the fork's tangency-labs/smlib@b5f2867 and 7ac037e). The torus builder's own flags still apply inside it: the fork's behaviour is this with `fillet_chamfer_cone_on_arc` on (a chamfer round a circle is traced without `fillet_chamfer_cone_on_arc`). A conic spine (a plane with a cylinder or cone at any other angle; two cylinders or cones touching a common ball the same way round) is built as the exact rational surface of the ball's arcs, checked against the ball before it is kept (the fork's tangency-labs/smlib@0061c41 and 1b5f1e7); the fork's nodal-quartic rounds are classified but still traced here. A line round's cylinder is built on its exact spine, the line its offsets meet in, its rails on the faces' feet of it, and keeps that frame instead of the stations' centres and a frame refitted from its net (#2405, solidcore-native)."]
                pub fillet_exact_round_classes: bool,
                #[doc = " A knife edge (a cusp: faces tangent along the edge that fold back on each other,"]
                #[doc = " their binormals pointing the same way) is rounded with the ball touching both faces"]
                #[doc = " back from the edge: `SmEdge::GetBlendEdgeuse` no longer takes it for a smooth edge,"]
                #[doc = " the constant radius, constant distance and variable radius solvers offset each face"]
                #[doc = " to the side the other lies on, from the difference of the faces' normal curvatures"]
                #[doc = " across the edge where the faces are tangent (`sm_SectorSides`), and the Nx1"]
                #[doc = " corner's degeneracy test takes anti-parallel side normals for an ordinary corner."]
                #[doc = " Upstream refuses the edge as tangent (WR-570; the fork's tangency-labs/smlib@b7ec55b)."]
                pub fillet_knife_edge_rounds: bool,
                #[doc = " `SmFilletExecutive::CreateFilletBrep` stitches the fillet body keeping a fillet's own edge where an edge of corner-patch faces only meets an edge of other fillet faces only (`SmFilletPatchStitchCallback`): an N-sided corner patch is bounded by its surfaces' isoparametric curves, the approximations it was fitted to, and the default choice between the two near-equal distances left one half of a set-back section the exact arc and the other the polynomial approximation, off the round (WR-546, #1377; the fork's tangency-labs/smlib@1072d1b)."]
                pub fillet_patch_keeps_fillet_edges: bool,
                #[doc = " `CreateFilletBrep` sets each solver's trace reach before the corners (`sm_ExtendTraceToItsRails`): where the base surfaces' domains extended by the solver's factor (half their size) do not reach as far as a rail can lie from the edge (`r / tan(t/2)`, `t` the smallest angle between the faces' planes along it, `r` the largest radius over the trace, a variable round's law included), they reach twice that and `r` more, in the parameter directions that run across the edge (`GetDomainExtension`), so a blend wider than its faces is traced to its rails instead of being clamped at the extended domain's border; and `RailEdgeuseIntersect` runs a straight side edge on a plane on along its line as far, so a rail meeting the side edge's line past the edge's end is found (WR-609, WR-610, #960; the fork's tangency-labs/smlib@a9277fd and @6e77631). It runs such an edge on along its line on a cylinder or cone too, a ruling of it, so a disc's rim rounded past its wall meets the seam's line below the wall at its closed corner (the fork's @779cb9b)."]
                pub fillet_trace_reaches_rails: bool,
                #[doc = " `SmBrep::CreateFaceInRegionFromSurface` passes the natural iso-line pcurves of the face it makes on its surface's parameter rectangle (`CreateNaturalUVTrimCurves`) to `SmBrep::MakeFaceWithCurves` with `pbOptCrvOnSurf` set, so they are the face's edge uses' trims, where upstream drops them and projects each edge's curve again later, a fit; reprojecting a closed section at a collapsed horn rail can choose a different singular parameter. The draft walls, `CopyFaces` without the merge and the opposite-face keep step this flag first covered keep their exact pcurves always (#18923, part 1) (WR-722, #2405; solidcore-native, no fork commit)."]
                pub keep_exact_pcurves: bool,
                #[doc = " `CreateLinearSweep` makes a circular arc short of a whole turn that is swept square to its plane an `SmCylinder` bounded 0..its sweep angle by 0..the distance, its frame turned to the arc's start (for a sweep against the arc's normal, to its end and then flipped), where upstream makes a cylinder only of a whole circle and an `SmSurfOfExtrusion` of any other arc; a sweep that is not square stays a surface of extrusion (WR-565, #1477; SolidCraft change, tangency-labs/smlib 12918e9)."]
                pub linear_sweep_arc_is_cylinder: bool,
            }
        }
    };
}

upstream_fix_fields! {
/// Opt-in fixes of upstream SMLib defects, all off by default
/// (upstream behaviour). Set them on [`Kernel::fixes`] before running operations; each
/// field names its record (`WR-…`) and the `tangency-labs/solidcore` issue.
///
/// [`UpstreamFixes::flags`] lists every field with its value and
/// [`UpstreamFixes::NAMES`] every field name, both sorted by name;
/// [`UpstreamFixes::flag_mut`] finds a field by its name; [`UpstreamFixes::all`] turns
/// every field on. `upstream_fixes!` generates
/// them from this definition. Each field is its own file, `src/kernel/fixes/<field>.md`
/// holding its doc, so adding or retiring a flag adds or deletes that file and edits no
/// shared list.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools)]
pub struct UpstreamFixes
}

/// Options for [`Kernel::new`].
#[derive(Debug, Clone, PartialEq)]
pub struct KernelOptions {
    /// Tolerances to use.
    pub tolerances: Tolerances,
    /// Seed of the generators the kernel's sampling calls make ([`Kernel::seeded_rng`]).
    pub seed: u64,
}

impl Default for KernelOptions {
    fn default() -> Self {
        Self {
            tolerances: Tolerances::default(),
            seed: Rng::DEFAULT_SEED,
        }
    }
}

/// The error of a token found stopped in `operation`: out of fuel, unless it was cancelled.
#[cold]
#[inline(never)]
fn stopped_error(token: &CancelToken, operation: &'static str) -> SolidError {
    match token.out_of_fuel() {
        Some((spent, limit)) if !token.is_explicitly_cancelled() => SolidError::OutOfFuel {
            operation,
            spent,
            limit,
        },
        _ => SolidError::cancelled(operation),
    }
}

/// Shared cooperative cancellation flag for cancelling a [`Kernel`] operation from
/// another thread.
///
/// Cloning a `CancelToken` shares the underlying `AtomicBool`: calling [`Self::cancel`]
/// on any clone signals every [`Kernel`] configured with [`Kernel::set_cancel_token`], so
/// one token can also cancel a group of jobs. [`Self::either`] makes a token that also fires
/// with another one, for work started under two (a dialog's job of a design that may close).
///
/// Not upstream: a token made by [`Self::after_polls`] counts the times it is polled
/// ([`Self::is_cancelled`], [`Self::check`], and so [`Kernel::is_cancelled`] and
/// [`Kernel::check_cancelled`]) and turns cancelled at a given poll. That stops an operation
/// at a point fixed by its own work, not by a clock: for deterministic tests that an
/// operation stops where it is cancelled, and for an application's progress or abort UI
/// (SolidCraft's), which can read how far an operation got ([`Self::polls`]) or stop it after
/// a budget of work. A token made by [`Self::new`] counts nothing and pays nothing for it.
///
/// Not upstream: a token made by [`Self::with_fuel`] is a *fuel* budget. It counts its polls
/// as [`Self::after_polls`] does and stops the operation after `limit` of them, but the stop
/// is [`SolidError::OutOfFuel`] (the operation spent the work it was given), not
/// [`SolidError::Cancelled`] (someone asked it to stop). A poll is one unit of work: the
/// checks sit at the kernel's outer loops (intersection marching and tracing, the fillet
/// solver and its corners, the boolean's classification and merge, offset, stitch and heal,
/// integration), so the count is a function of the input and never of the clock: the same
/// call spends the same fuel on every machine. Polling changes nothing an operation computes.
#[derive(Clone, Debug, Default)]
pub struct CancelToken {
    pub flag: Arc<AtomicBool>,
    /// Not upstream: the token this one also fires with ([`Self::either`]).
    pub also: Option<Arc<CancelToken>>,
    /// Not upstream: the polls counted, and the one it turns cancelled at
    /// ([`Self::after_polls`]); `None` for a token that counts nothing.
    pub polls: Option<Arc<PollCount>>,
    /// Optional work observes the caller's stop without advancing its poll count.
    pub observer: Option<CancelObserver>,
}

#[derive(Clone, Debug)]
pub enum CancelObserver {
    Diagnostic,
    Proof(crate::geom::context::ProofWork),
}

/// The polls a [`CancelToken::after_polls`] or [`CancelToken::with_fuel`] token counts.
#[derive(Debug)]
pub struct PollCount {
    /// The poll the token is cancelled from (1: the first).
    from: u64,
    /// The polls made so far.
    made: AtomicU64,
    /// Whether the count is a fuel budget ([`CancelToken::with_fuel`]): its stop is
    /// [`SolidError::OutOfFuel`].
    fuel: bool,
}

impl PollCount {
    /// Counts one poll: whether the token is cancelled from it on.
    fn poll(&self) -> bool {
        let made = self.made.fetch_add(1, Ordering::Relaxed).saturating_add(1);
        made >= self.from
    }
}

impl CancelToken {
    /// Creates an uncancelled token (`false`).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Signals cancellation (`true`) to every clone of this token.
    pub fn cancel(&self) {
        self.flag.store(true, Ordering::Relaxed);
    }

    /// Clears the cancellation signal (`false`) so the token can be reused. A token made by
    /// [`Self::after_polls`] starts counting its polls again from 0.
    pub fn reset(&self) {
        self.flag.store(false, Ordering::Relaxed);
        if let Some(p) = &self.polls {
            p.made.store(0, Ordering::Relaxed);
        }
    }

    /// Not upstream: an uncancelled token that counts its polls and is cancelled from its
    /// `n`-th on (`n` = 0 or 1: from the first). [`Self::cancel`] cancels it at once as any
    /// token's; `after_polls(u64::MAX)` only counts. Clones share the count.
    #[must_use]
    pub fn after_polls(n: u64) -> Self {
        Self {
            polls: Some(Arc::new(PollCount {
                from: n,
                made: AtomicU64::new(0),
                fuel: false,
            })),
            ..Self::default()
        }
    }

    /// Not upstream: an uncancelled token with `limit` units of fuel. Each poll spends one;
    /// the poll after the `limit`-th finds it empty, and from then on the token is cancelled
    /// and [`Self::check`] returns [`SolidError::OutOfFuel`]. [`Self::cancel`] still stops it
    /// at once, as [`SolidError::Cancelled`]. Clones share the tank; [`Self::reset`] fills it.
    #[must_use]
    pub fn with_fuel(limit: u64) -> Self {
        Self {
            polls: Some(Arc::new(PollCount {
                from: limit.saturating_add(1),
                made: AtomicU64::new(0),
                fuel: true,
            })),
            ..Self::default()
        }
    }

    /// Not upstream: `(spent, limit)` when the fuel of this token, or of a token it was
    /// joined with ([`Self::either`]), has run out ([`Self::with_fuel`]); `None` while every
    /// tank in the chain has fuel left, or none is one. Reading it spends nothing.
    #[must_use]
    pub fn out_of_fuel(&self) -> Option<(u64, u64)> {
        let own = self.polls.as_deref().and_then(|p| {
            let made = p.made.load(Ordering::Relaxed);
            (p.fuel && made >= p.from).then(|| (made, p.from.saturating_sub(1)))
        });
        own.or_else(|| self.also.as_deref().and_then(CancelToken::out_of_fuel))
    }

    /// Whether a poll of this token is counted or observed (a poll count or a fuel tank,
    /// [`Self::after_polls`], [`Self::with_fuel`], or a proof observer), here or in a token
    /// it was joined with: work polled on several threads at once would count its polls in
    /// another order, so such work runs on one thread.
    #[must_use]
    pub fn counts_polls(&self) -> bool {
        self.polls.is_some()
            || self.observer.is_some()
            || self.also.as_deref().is_some_and(CancelToken::counts_polls)
    }

    /// Not upstream: how many times this token has been polled since it was made or last
    /// [`Self::reset`], for a token made by [`Self::after_polls`]; `None` for one made by
    /// [`Self::new`], which counts nothing. A token made by [`Self::either`] counts as the
    /// token it was made from (`self`): a poll of it is a poll of `self` and of the token it
    /// was joined with, and is counted by each of them that counts.
    #[must_use]
    pub fn polls(&self) -> Option<u64> {
        self.polls
            .as_deref()
            .map(|p| p.made.load(Ordering::Relaxed))
    }

    /// Whether a skipped geometric query could conceal a pending stop or
    /// change a counted work budget, including either component of a token.
    pub fn requires_work_polls(&self) -> bool {
        std::iter::successors(Some(self), |token| token.also.as_deref()).any(|token| {
            token.flag.load(Ordering::Relaxed) || token.polls.is_some() || token.observer.is_some()
        })
    }

    /// Not upstream: a token that is cancelled when `self` or `other` is. Cancelling it
    /// cancels `self` and not `other`.
    #[must_use]
    pub fn either(&self, other: &CancelToken) -> CancelToken {
        CancelToken {
            flag: Arc::clone(&self.flag),
            also: Some(Arc::new(match &self.also {
                // keep the chain flat in the token's own flag order: self's others, then other
                Some(more) => more.either(other),
                None => other.clone(),
            })),
            // a poll of the joined token is a poll of self: counted, and cancelling, as self's
            polls: self.polls.clone(),
            observer: self.observer.clone(),
        }
    }

    /// A query-only view of the same real cancellation signals, without polls.
    /// Its optional allowance is independent of actual geometry's fuel counter.
    pub fn observation_only(&self, work: &crate::geom::context::ProofWork) -> Option<Self> {
        if !work.charge(Some(64)) {
            return None;
        }
        Some(Self {
            flag: Arc::clone(&self.flag),
            also: self.also.clone(),
            polls: self.polls.clone(),
            observer: Some(CancelObserver::Proof(work.clone())),
        })
    }

    // Visit the original flat chain without incrementing any PollCount. Real
    // cancellation dominates already-spent fuel, as stopped_error does normally.
    fn observed_stop(&self, operation: &'static str) -> Option<SolidError> {
        let work = match self.observer.as_ref()? {
            CancelObserver::Diagnostic => None,
            CancelObserver::Proof(work) => Some(work),
        };
        let mut token = Some(self);
        let mut fuel = None;
        let mut counted_stop = false;
        while let Some(current) = token {
            if current.flag.load(Ordering::Relaxed) {
                return Some(SolidError::Cancelled { operation });
            }
            if let Some(work) = work.filter(|work| !work.charge(Some(1))) {
                // Real stop signals remain observable after optional analysis stops.
                return Some(if current.is_explicitly_cancelled() {
                    SolidError::Cancelled { operation }
                } else {
                    work.stopped(operation)
                });
            }
            if let Some(polls) = &current.polls {
                let made = polls.made.load(Ordering::Relaxed);
                if made >= polls.from {
                    if polls.fuel && fuel.is_none() {
                        fuel = Some((made, polls.from.saturating_sub(1)));
                    } else if !polls.fuel {
                        counted_stop = true;
                    }
                }
            }
            token = current.also.as_deref();
        }
        match fuel {
            Some((spent, limit)) => Some(SolidError::OutOfFuel {
                operation,
                spent,
                limit,
            }),
            None if counted_stop => Some(SolidError::Cancelled { operation }),
            None => None,
        }
    }

    /// Whether [`Self::cancel`] was signalled on this token or one it was joined with.
    /// Reading the flag does not spend fuel or advance a poll count.
    #[must_use]
    pub fn is_explicitly_cancelled(&self) -> bool {
        self.flag.load(Ordering::Relaxed)
            || self
                .also
                .as_deref()
                .is_some_and(CancelToken::is_explicitly_cancelled)
    }

    /// Whether [`Self::cancel`] has been called since construction or the last
    /// [`Self::reset`] (on this token, or on a token it was joined with by [`Self::either`]),
    /// or, for a token made by [`Self::after_polls`], this is its `n`-th poll or a later one
    /// (for one made by [`Self::with_fuel`], a poll past its `limit`).
    /// Every call is one poll of each counting token in the chain: none is skipped because
    /// an earlier one is already cancelled.
    #[must_use]
    #[inline]
    pub fn is_cancelled(&self) -> bool {
        if self.observer.is_some() {
            return self.observed_stop("kernel::optional_proof_poll").is_some();
        }
        let counted = self.polls.as_deref().is_some_and(PollCount::poll);
        let also = self.also.as_deref().is_some_and(CancelToken::is_cancelled);
        counted || also || self.flag.load(Ordering::Relaxed)
    }

    /// Returns `Err(SolidError::Cancelled { operation })` when [`Self::is_cancelled`] is
    /// `true`, else `Ok(())`; `Err(SolidError::OutOfFuel { .. })` instead when what stopped it
    /// is a fuel budget that ran out ([`Self::with_fuel`]) and no [`Self::cancel`].
    ///
    /// # Errors
    ///
    /// [`SolidError::Cancelled`] when [`Self::cancel`] has been signalled;
    /// [`SolidError::OutOfFuel`] when the token's fuel ran out.
    #[inline]
    pub fn check(&self, operation: &'static str) -> crate::Result<()> {
        if self.observer.is_some() {
            return self.observed_stop(operation).map_or(Ok(()), Err);
        }
        if self.is_cancelled() {
            return Err(stopped_error(self, operation));
        }
        Ok(())
    }
}

/// Not upstream: legacy holder retained for public [`Kernel::memo_key_text`] compatibility;
/// curve memo keys now hash their fields directly in structured binary form.
#[derive(Debug, Default)]
pub struct MemoKeyText(
    #[allow(dead_code)] pub(crate) RefCell<Option<(Box<dyn core::any::Any + Send>, String)>>,
);

/// Work running beside the caller ([`Kernel::spawn_beside`]).
#[derive(Debug)]
pub struct Beside<T> {
    pub worker: Option<std::thread::JoinHandle<T>>,
    pub stop: CancelToken,
}

impl<T> Beside<T> {
    /// The work's answer; `None` where its thread did not start or did not finish.
    #[must_use]
    pub fn join(mut self) -> Option<T> {
        self.worker.take().and_then(|w| w.join().ok())
    }
}

impl<T> Drop for Beside<T> {
    /// Unjoined: the work is not wanted; it stops at its next poll.
    fn drop(&mut self) {
        if self.worker.is_some() {
            self.stop.cancel();
        }
    }
}
