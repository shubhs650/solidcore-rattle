// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `kernel` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::kernel::*;

use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::{Arc, Mutex};

use crate::error::SolidError;
use crate::geom::context::Context;

/// Memoisation caches owned by a [`Kernel`] (upstream `SmCacheMgr*`).
///
/// Clearing must never change results, only speed.
#[derive(Debug)]
pub struct Caches {
    /// Not upstream (#2568): the results of `SmBSplineCurve::AssertValid`'s global
    /// property analyses by the exact content of their inputs, so a curve checked again
    /// is not solved again. Behind a [`Mutex`] so the check can fill it through the
    /// `&Kernel` it takes, and in an [`Arc`] so kernels may share it ([`SharedMemos`]): a
    /// hit is what the analysis computes, on any kernel.
    pub curve_analysis: Arc<Mutex<crate::nurbs::b_spline_curve::analysis::AnalysisMemo>>,
    /// Not upstream (#20158): content-keyed memo of [`crate::topology::edgeuse::p3::fit_tolerance`]'s
    /// uncached edge/face gap measurements (`topology::edgeuse::p3::FitGapMemo`). Shared through
    /// an [`Arc`] so boolean worker cache kernels reuse gaps already measured by their parent
    /// (a hit returns the exact same gap, so sharing changes no result). Off when
    /// [`Kernel::memoize_curve_caches`] is false; clearing it changes no result, only speed.
    pub fit_gap_memo: Arc<Mutex<crate::topology::edgeuse::p3::FitGapMemo>>,
    /// Not upstream: content-keyed memo of the UV trims `CreateUVTrimCurve` drops in one
    /// piece (`topology::edgeuse::p3::UvDropMemo`), so a trim the import dropped is not
    /// fitted again for every feature. Shared as [`Self::fit_gap_memo`] is. Off when
    /// [`Kernel::memoize_curve_caches`] is false; clearing it changes no result, only speed.
    pub uv_drop_memo: Arc<Mutex<crate::topology::edgeuse::p3::UvDropMemo>>,
    /// Not upstream (#25037): content-keyed memo of per-face tight bounding boxes
    /// (`query::face::bounds_memo::FaceBoxMemo`), so unchanged faces after a local boolean reuse
    /// their exact tight box instead of re-measuring every face from scratch. Shared as
    /// [`Self::uv_drop_memo`] is. Off when [`Kernel::memoize_curve_caches`] is false; clearing it
    /// changes no result, only speed.
    pub face_box_memo: Arc<Mutex<crate::query::face::bounds_memo::FaceBoxMemo>>,
    /// Not upstream (#33805): a memo a higher layer keeps through the kernel, typed by that
    /// layer (the offset's sampled nets, `offset::construction::sheets::SampledNetMemo`, which
    /// this base layer cannot name). Clearing it changes no result, only speed.
    pub layer_memo: Arc<Mutex<Option<Box<dyn std::any::Any + Send>>>>,
    /// Not upstream (#18166): whether a lazily built UV trim raises its edge's tolerance by
    /// the trim's proved distance from the edge (`topology::edgeuse::p3::trim_raise_distance`),
    /// as it does by default, or by upstream's sampled distance, as a file's translation asks
    /// through [`Kernel::with_sampled_trim_raise`]. Crate-private: this is not a kernel
    /// option, only the import's narrow seam. (tangency-labs/solidcore#3368 makes the proved
    /// raise fast enough for import and removes the sampled path.)
    pub prove_lazy_trim_raise: bool,
    /// Not upstream (#21105): whether a UV trim built now leaves its edge's tolerance as
    /// it is, as `SetUVTrimCurve` does on a B-rep marked `m_bValidateOnly`. Set only for
    /// the duration of a validate-only tolerance pass ([`Kernel::with_held_trim_raise`]),
    /// which so takes `bValidateOnly` as its argument instead of setting and restoring the
    /// flag on the body it checks. Crate-private: not a kernel option.
    pub hold_trim_raise: Cell<bool>,
    /// Magnitude of the temporary world-coordinate origin shift currently active during a
    /// boolean (`TemporaryBrepTransform::shift_scale`), or `0.0` when operands were not
    /// shifted. Coordinates shifted from distance `S` back to the origin still carry
    /// quantization rounding proportional to `S`; parallel-cylinder tangent membership
    /// accounts for that rounding rather than testing solely against shifted magnitude.
    pub origin_shift_scale: Cell<f64>,
    /// Not upstream (tangency-labs/solidcore#3399): whether a UV trim built now that would
    /// raise its edge's tolerance is fitted again, tighter, before it does
    /// (`topology::edgeuse::p3::refit_raising_trim`). Set only while a boolean's cleanup tests
    /// whether two faces cover each other without growing a tolerance
    /// (`topology::edge::is_topological_without_growth`), and builds their trims to measure
    /// their domains. A [`Cell`] so that test can set it through the `&Kernel` it takes.
    /// Crate-private: not a kernel option.
    pub refit_raising_trims: Cell<bool>,
    /// Not upstream (tangency-labs/solidcraft#26422): whether a UV trim built now on an edge
    /// looser than `topology::edgeuse::p3`'s `LOOSE_EDGE` that would raise the edge is fitted
    /// again, tighter, as in a cover test ([`Self::refit_raising_trims`]). Set while a boolean
    /// runs ([`Kernel::with_loose_trim_refit`]), which refits the trims of the edges it splits:
    /// each refit of a loose edge's trim at the edge's own tolerance raised it again. Elsewhere
    /// a trim is fitted once, as before. A [`Cell`] as [`Self::refit_raising_trims`].
    pub refit_loose_trims: Cell<bool>,
    /// Not upstream (#23441): whether two faces on one cone, torus or surface of revolution
    /// with a planar generator cover each other past their own sweeps
    /// (`surface::surface::p3::sweep_turn_window`): a face of the same surface beyond the
    /// covering face's part of the turn, as two halves of a split cone are. Set only while
    /// [`crate::topology::brep::p5::remove_splits_of_one_sweep`] takes such splits out; every
    /// other cover keeps upstream's, within the covering surface's own sweep. A [`Cell`] as
    /// [`Self::refit_raising_trims`]. Crate-private: not a kernel option.
    pub cover_across_sweeps: Cell<bool>,
    /// Not upstream (tangency-labs/solidcraft#23831): whether a face whose surface is not
    /// analytic (a cove refitted as a B-spline) may be taken out by an analytic face it lies
    /// on, the analytic surface covering it (`topology::edge::is_topological`); the analytic
    /// face is then the only one that may cover. Set only while
    /// [`crate::topology::brep::p5::remove_splits_of_one_surface`] takes out the splits a blend
    /// asks for; every other removal keeps upstream's, both faces analytic. A [`Cell`] as
    /// [`Self::refit_raising_trims`]. Crate-private: not a kernel option.
    pub cover_spline_by_analytic: Cell<bool>,
    /// Not upstream (T349): whether the proof of a new UV trim's distance from its edge
    /// (`topology::edgeuse::p3::trim_raise_distance`) closes every bisection piece whose bound
    /// is at most the largest gap it has evaluated, instead of cutting each piece along the
    /// whole trim until its second-order term is a thousandth of the fit tolerance. Both are
    /// proved bounds; they differ in their last digits, so the raised tolerance can too. Set
    /// only while a fillet bead's own faces are stitched into its body
    /// ([`Kernel::with_trim_proofs_closed_at_largest_gap`]), where each proof took about a
    /// second; every other trim keeps the bound it had. A [`Cell`] as
    /// [`Self::refit_raising_trims`]. Crate-private: not a kernel option.
    pub close_trim_proofs_at_largest_gap: Cell<bool>,
    /// Not upstream (tangency-labs/solidcraft#24694): whether a curve meets a loose vertex
    /// (one whose edges end more than a quarter of its tolerance from its point) only
    /// within half its tolerance of those ends as well
    /// (`intersect::curve_class::p5::loose_vertex_end_gap`). Set only for a boolean's second
    /// try after the first was refused with
    /// [`crate::error::boolean::BooleanFailure::MergedVertexReaches`]
    /// ([`Kernel::with_loose_vertex_reach`]); every boolean that builds today keeps
    /// upstream's contact. A [`Cell`] as [`Self::refit_raising_trims`]. Crate-private: not a
    /// kernel option.
    pub loose_vertex_reach: Cell<bool>,
    /// Not upstream (tangency-labs/solidcraft#36480): how the intersections read a contact that
    /// could be a touching line or a narrow coincident strip, and what they read
    /// ([`Kernel::set_contact_readings`]).
    pub contacts: ContactReadings,
}

impl Default for Caches {
    fn default() -> Self {
        Self {
            curve_analysis: Arc::default(),
            fit_gap_memo: Arc::default(),
            uv_drop_memo: Arc::default(),
            face_box_memo: Arc::default(),
            layer_memo: Arc::default(),
            prove_lazy_trim_raise: true,
            hold_trim_raise: Cell::new(false),
            origin_shift_scale: Cell::new(0.0),
            refit_raising_trims: Cell::new(false),
            refit_loose_trims: Cell::new(false),
            cover_across_sweeps: Cell::new(false),
            cover_spline_by_analytic: Cell::new(false),
            close_trim_proofs_at_largest_gap: Cell::new(false),
            loose_vertex_reach: Cell::new(false),
            contacts: ContactReadings::default(),
        }
    }
}

impl Caches {
    /// Drops all cached data. The trim raise's modes stay: clearing a kernel's caches must
    /// change no result.
    pub fn clear(&mut self) {
        *self = Self {
            prove_lazy_trim_raise: self.prove_lazy_trim_raise,
            hold_trim_raise: Cell::new(self.hold_trim_raise.get()),
            origin_shift_scale: Cell::new(self.origin_shift_scale.get()),
            refit_raising_trims: Cell::new(self.refit_raising_trims.get()),
            refit_loose_trims: Cell::new(self.refit_loose_trims.get()),
            cover_across_sweeps: Cell::new(self.cover_across_sweeps.get()),
            cover_spline_by_analytic: Cell::new(self.cover_spline_by_analytic.get()),
            close_trim_proofs_at_largest_gap: Cell::new(
                self.close_trim_proofs_at_largest_gap.get(),
            ),
            loose_vertex_reach: Cell::new(self.loose_vertex_reach.get()),
            contacts: self.contacts.clone(),
            ..Self::default()
        };
    }
}

/// Per-session kernel state passed to operations (upstream `SmContext`).
///
/// A `Kernel` is `Send` (it can move between threads) and holds no global state, so
/// independent kernels never interfere.
#[derive(Debug)]
pub struct Kernel {
    /// Geometric tolerances.
    pub tolerances: Tolerances,
    /// The seed of every generator a call makes for its random draws
    /// ([`Kernel::seeded_rng`]; from [`KernelOptions::seed`]). Configuration only: no call
    /// changes it, so the kernel holds no position in a random sequence.
    pub seed: u64,
    /// Memoisation caches.
    pub caches: Caches,
    /// The session's modeling context (marks, Boolean flag, callbacks, its own
    /// model size estimate); created with the defaults, as `SmApiGetOrCreateContext`.
    pub context: Context,
    /// The upstream undefined-behaviour conditions (their record
    /// ids, e.g. `"UB-175"`) that operations on this kernel met and went past with the
    /// port's defined semantics, each listed once in the order first met. Upstream's
    /// result for such an input is undefined, so a comparison against the C++ (the
    /// difftest) reads this to classify the case; no operation reads it.
    pub upstream_ub_passed: Vec<&'static str>,
    /// Not upstream: whether `make_curve_cache` keeps a memo of each curve cache in the
    /// curve value, and `CoincidenceCheck` a memo of each surface's boundary curves in
    /// the surface value (`true` by default; a caller sets it), and whether
    /// the check's other result-invariant shortcuts are taken (the B-spline curve
    /// analyses' bounds and memo, #2568; face test 37's winding hulls), and whether a
    /// line solve takes the certified pass's search its operation kept on the same inputs
    /// (`surface::surface::certified_line::LinePasses`). The memos and
    /// shortcuts never change a result, only the time; `false` builds and runs
    /// everything in full, to check that.
    pub memoize_curve_caches: bool,
    /// Not upstream: "Certify geometry" (`true` by default, every proof as before). Off, the
    /// operations that build approximations of a definition (a blend's net, a corner patch, an
    /// offset sheet) decide their refinement by sampling the definition instead of proving the
    /// bound, mark what they build uncertified, and a record's stated bound is taken as it is
    /// when it is read back (docs/definitions-and-certificates.md §4.7). A caller sets it per
    /// call; the kernel never changes it.
    pub certify_geometry: bool,
    /// Opt-in fixes of upstream defects (all off: upstream behaviour).
    pub fixes: UpstreamFixes,
    /// Optional cooperative cancellation token polled at outer solver, trace, cache,
    /// stitch, heal, integration, fillet, and boolean loops (`None` by default).
    ///
    /// When cancellation fires, operations unwind through normal `Result` paths with
    /// [`SolidError::Cancelled`]; never a partial or altered `Ok` result. Values borrowed
    /// mutably by the cancelled call (such as mutable `Brep` operands or `Kernel` caches
    /// and RNG state) may have been partly modified, as on any other error return.
    pub cancel: Option<CancelToken>,
    /// Not upstream: the default-record map of the last `kernel_named_edit`
    /// (`topology::brep::p3`), kept only to reuse its allocation; every edit resets it
    /// to the records of a fresh seeding, so it never carries state between edits.
    #[doc(hidden)]
    pub notify_records: crate::topology::topology::NotifyRecords,
    /// Not upstream: the tolerance the innermost
    /// [`crate::surface::procedural_blend::NetScope`] asks for (the fork's
    /// `SmBlendNetScope` depth, a `thread_local` there, with the caller's tolerance,
    /// #2510): a procedural blend whose net's certified bound is at most it evaluates as
    /// its net. 0 outside every scope (every blend is its definition), infinite in a scope
    /// that takes every net. A [`Cell`]: the scope is entered and read on paths that hold
    /// `&Kernel` (every surface evaluation).
    pub blend_net_tolerance: Cell<f64>,
    /// Not upstream: the fork's process-wide `SmBlendCounts` (diagnostics only, no
    /// result reads them). A [`Cell`]: the definition's evaluators count through `&Kernel`.
    pub blend_counts: Cell<crate::surface::procedural_blend::BlendCounts>,
    /// Not upstream: the fork's `thread_local` station memo (`t_asMemo`), the stations
    /// the definitions of procedural blends solved last
    /// ([`crate::blend::fillet_section::definition::StationMemo`]). A [`RefCell`]: the
    /// definition is evaluated through `&Kernel`; it is never borrowed across a solve, and
    /// a hit returns what a fresh solve from the same seeds gives.
    pub blend_station_memo: RefCell<crate::blend::fillet_section::definition::StationMemo>,
    /// Not upstream: the NURBS data of the B-spline surfaces the station solves read last
    /// ([`crate::blend::fillet_section::station::NurbsMemo`]), so that a support's knots and
    /// net are gathered once, not at every Newton step of every station. A hit is the data the
    /// surface's NURB holds now (each is kept with the NURB's own cell, which an edit never
    /// changes in place while it is shared), so it changes no answer, only the work.
    pub station_nurbs: RefCell<crate::blend::fillet_section::station::NurbsMemo>,
    /// Not upstream: the arena-identity record map of the last stitch glue or split
    /// (`heal::stitch::p1`) and the B-rep value it was kept for (its progress tag, held
    /// weakly), kept only to reuse its allocation. An edit of another B-rep value starts
    /// on an empty map instead, and every edit resets it to a default record for every
    /// object of its B-rep, so it never carries state between edits.
    #[doc(hidden)]
    pub arena_notify_records: (
        std::sync::Weak<()>,
        crate::topology::topology::NotifyRecords,
    ),
    /// Not upstream: the fork's `thread_local` memo of equal area thumbweights
    /// (`t_sWMemo`, b8ec238, smlib#109;
    /// [`crate::blend::fillet_section::section::ThumbweightMemo`]). A [`RefCell`]: the
    /// stations and the definition solve through `&Kernel`; it is never borrowed across a
    /// solve, and a hit returns what a fresh solve of the same order and u gives.
    pub blend_w_memo: RefCell<crate::blend::fillet_section::section::ThumbweightMemo>,
    /// Not upstream: the memo of the loop area signs this kernel certified, or the kernels
    /// it shares it with ([`SharedMemos`]; [`crate::mass::loop_area::LoopAreaMemo`]), on
    /// with [`Kernel::memoize_curve_caches`].
    /// A [`RefCell`]: the certificate runs through `&Kernel`; it is never borrowed across a
    /// certificate, and a hit returns what certifying the loop again returns.
    pub loop_area_memo: RefCell<crate::mass::loop_area::LoopAreaMemo>,
    /// Not upstream: the memo of the neighbourhoods a check found clean (its own, or a set
    /// it shares: [`SharedMemos`]) and of the body its check is running on
    /// ([`crate::geom::check_memo::CheckMemo`]), on with [`Kernel::memoize_curve_caches`]. A [`RefCell`]: it is never borrowed across a
    /// computation, and a hit returns what working it out again returns.
    pub check_memo: RefCell<crate::geom::check_memo::CheckMemo>,
    /// Not upstream: the derived (`Debug`) text of the last curve memo key a memo digest
    /// wrote, with that key ([`crate::curve::curve::p5::CurveMemoKey::write_debug`]): the
    /// model check digests the same key for every edge. A [`RefCell`]: it is never borrowed
    /// across a computation, and the text is reused only for a key equal to it bit for bit,
    /// so a digest is the same bytes as formatting the key again.
    pub memo_key_text: MemoKeyText,
    /// Not upstream (check-once): the kernel's certificates, one store for every proof whose
    /// answer is a fact about content ([`crate::geom::certificates`]): a blend or offset face's
    /// record recertified, an offset net's distance from its offset. Each answer is kept by the
    /// digest of everything its proof reads, so the proof runs once and the record's writer, its
    /// reader and the next operation read the answer. On with [`Kernel::memoize_curve_caches`].
    /// Shared through an [`Arc`] (a kernel a boolean copies for its workers keeps the
    /// certificates the parent finished: a hit returns what proving the same numbers again
    /// returns, so sharing it changes no answer), and a [`Mutex`], as the copies run on their
    /// own threads.
    pub certificates: crate::geom::certificates::SharedCertificates,
    /// Not upstream: the fork's `thread_local` count of open blend operation scopes
    /// (`t_lOperationScopes`; [`crate::blend::fillet_section::section::OperationScope`]).
    /// Shared, so that a scope can outlive a borrow of the kernel (a fillet session holds
    /// one while it takes `&mut Kernel`); an atomic keeps the kernel `Send`. Its updates are
    /// `Relaxed`: a kernel runs on one thread at a time (it is `Send`, not shared), so the
    /// count orders nothing between threads; a copy of the kernel (`cache_kernel`) takes its
    /// own count, never this one.
    pub blend_operation_scopes: Arc<core::sync::atomic::AtomicU32>,
    /// Not upstream (the SolidCraft fork's `SmWorkCounters`): counts of the work done by
    /// the steps of a boolean or a blend whose cost once grew with the square of the body's
    /// size, for tests and profiling. They change no result.
    pub work_counters: WorkCounters,
    /// Not upstream (tangency-labs/solidcore#2489): while `Some`, each fillet session that
    /// finishes filleting appends the faces it made in its target, each with what made it
    /// ([`crate::blend::definition_check`]), for the check that every blend face is a
    /// definition. `None` (the default) marks and keeps nothing; it changes no result.
    pub blend_face_log: Option<crate::blend::definition_check::BlendFaceLog>,
    /// Not upstream; diagnostic, tests only: while `Some`, each Coons corner patch made
    /// tangent to its sides appends the record of its refinement (every candidate, its
    /// stations and side angles, and the one kept), for tests that replay the choice.
    /// No library code reads it. `None` (the default)
    /// keeps nothing; it changes no result. A [`RefCell`] so the corner blend can append
    /// through the `&Kernel` it takes (the kernel stays `Send`).
    pub coons_tangency_log:
        RefCell<Option<Vec<crate::nurbs::b_spline_surface_n_lib::p2::CoonsTangencyLog>>>,
    /// Not upstream: the profiler of the operations run on this kernel (feature
    /// `profile`; [`crate::profile`]). It only observes: no result reads it. Shared with
    /// the kernel copies an operation makes for its caches, which record into the same
    /// tree.
    #[cfg(feature = "profile")]
    pub profiler: crate::profile::Profiler,
    /// Test-only seam of the curved coincident strip's drop ([`StripProbe`]); shared with
    /// the kernel copies an operation makes.
    #[cfg(feature = "test-support")]
    pub strip_probe: Arc<Mutex<StripProbe>>,
}

/// Test-only seam of `boolean::topology_intersector::curved_strip`
/// (tangency-labs/solidcraft#18166): where an operation's topology intersector drops the
/// curves over curved coincident strips, each run in `runs` is made first on a copy of the
/// operation's real intersection list, and the number of intervals it drops appended to
/// `dropped`. `active` is the run being made; its perturbations are read by the drop's
/// checks.
#[cfg(feature = "test-support")]
#[derive(Debug, Default)]
pub struct StripProbe {
    /// The runs still to make (taken by the first drop reached).
    pub runs: Vec<StripProbeRun>,
    /// The intervals each run dropped, in order.
    pub dropped: Vec<usize>,
    /// The run being made.
    pub active: Option<StripProbeRun>,
}

/// One run of [`StripProbe`]: the drop at tolerance `tol`, with `extra` added to the
/// strip's enclosure, the dropped curve's gap and N's piece's gap (in that order), and,
/// with `event_on_n`, a synthetic interval end on N at the middle of its piece.
#[cfg(feature = "test-support")]
#[derive(Clone, Copy, Debug, Default)]
pub struct StripProbeRun {
    /// The tolerance the drop is called with.
    pub tol: f64,
    /// Added to the strip's bound, the curve's gap and N's piece's gap.
    pub extra: [f64; 3],
    /// A synthetic interval end on N inside its piece.
    pub event_on_n: bool,
}

impl Default for Kernel {
    fn default() -> Self {
        Self::new(&KernelOptions::default())
    }
}

/// Not upstream: the memos whose entries are facts about content, true on any kernel, so
/// that kernels may share them: the certificates ([`Kernel::certificates`]: the records
/// recertified, the offset nets proved and the trim gap bounds), the loop area signs certified
/// ([`crate::mass::loop_area::LoopAreaMemo`]), the neighbourhoods a check found clean
/// ([`crate::geom::check_memo`]), and of [`Caches`] the curves' property analyses and the
/// edge/face fit gaps. Each entry is keyed by every bit of what its answer reads: the content it
/// answers for, and the kernel inputs where it reads any (the trim gap bounds evaluate their pure
/// NURBS pair only, and so carry none). A hit on a kernel that did
/// not make it so returns what working it out again there returns. An application whose work moves between the kernels
/// of a pool (an operation on one, the check of its result on another) gives each kernel
/// the same [`SharedMemos`] ([`Kernel::share_memos`]); otherwise each kernel meets only what
/// it happened to work out itself. A kernel's per-call state (the body its check is on, the
/// stations a blend solved last) stays its own.
#[derive(Debug, Default)]
pub struct SharedMemos {
    certificates: crate::geom::certificates::SharedCertificates,
    loop_area: crate::mass::loop_area::LoopAreaMemo,
    check_clean: crate::geom::check_memo::CleanDigests,
    curve_analysis: Arc<Mutex<crate::nurbs::b_spline_curve::analysis::AnalysisMemo>>,
    fit_gap_memo: Arc<Mutex<crate::topology::edgeuse::p3::FitGapMemo>>,
    uv_drop_memo: Arc<Mutex<crate::topology::edgeuse::p3::UvDropMemo>>,
    face_box_memo: Arc<Mutex<crate::query::face::bounds_memo::FaceBoxMemo>>,
}

impl Clone for SharedMemos {
    /// The same memos: what a kernel holding either works out, both answer.
    fn clone(&self) -> Self {
        SharedMemos {
            certificates: Arc::clone(&self.certificates),
            loop_area: self.loop_area.shared(),
            check_clean: Arc::clone(&self.check_clean),
            curve_analysis: Arc::clone(&self.curve_analysis),
            fit_gap_memo: Arc::clone(&self.fit_gap_memo),
            uv_drop_memo: Arc::clone(&self.uv_drop_memo),
            face_box_memo: Arc::clone(&self.face_box_memo),
        }
    }
}

impl Kernel {
    /// The memos this kernel shares or could share ([`SharedMemos`]): handing them to
    /// another kernel ([`Kernel::share_memos`]) makes the two answer from the same entries.
    #[must_use]
    pub fn shared_memos(&self) -> SharedMemos {
        SharedMemos {
            certificates: Arc::clone(&self.certificates),
            loop_area: self.loop_area_memo.borrow().shared(),
            check_clean: self.check_memo.borrow().clean_digests(),
            curve_analysis: Arc::clone(&self.caches.curve_analysis),
            fit_gap_memo: Arc::clone(&self.caches.fit_gap_memo),
            uv_drop_memo: Arc::clone(&self.caches.uv_drop_memo),
            face_box_memo: Arc::clone(&self.caches.face_box_memo),
        }
    }

    /// Reads and keeps the entries of `memos` from now on, in place of this kernel's own
    /// ([`SharedMemos`]). Its per-call state is untouched.
    pub fn share_memos(&mut self, memos: &SharedMemos) {
        self.certificates = Arc::clone(&memos.certificates);
        *self.loop_area_memo.get_mut() = memos.loop_area.shared();
        self.check_memo.get_mut().share_clean(&memos.check_clean);
        self.caches.curve_analysis = Arc::clone(&memos.curve_analysis);
        self.caches.fit_gap_memo = Arc::clone(&memos.fit_gap_memo);
        self.caches.uv_drop_memo = Arc::clone(&memos.uv_drop_memo);
        self.caches.face_box_memo = Arc::clone(&memos.face_box_memo);
    }

    /// Diagnostic `(entries, hits, misses)` of the per-face tight bounding-box memo (#25037).
    #[must_use]
    pub fn face_box_memo_stats(&self) -> (usize, u64, u64) {
        crate::query::face::bounds_memo::stats(self)
    }

    /// Diagnostic `(entries, hits, misses)` of the per-curve tight bounding-box memo (#25037).
    #[must_use]
    pub fn curve_box_memo_stats(&self) -> (usize, u64, u64) {
        crate::query::face::bounds_memo::curve_stats(self)
    }
}

impl Kernel {
    /// The existing read-only cache snapshot, preserving caller settings/seed.
    /// Notification records, traversal identities and owned caches are local.
    pub fn metadata_view(&self, context: &Context) -> Self {
        let k = self;
        Kernel {
            tolerances: k.tolerances,
            seed: k.seed,
            caches: Caches {
                fit_gap_memo: Arc::clone(&k.caches.fit_gap_memo),
                uv_drop_memo: Arc::clone(&k.caches.uv_drop_memo),
                face_box_memo: Arc::clone(&k.caches.face_box_memo),
                // (shared with the parent, as the fit gaps: a hit is what working it out gives)
                curve_analysis: Arc::clone(&k.caches.curve_analysis),
                prove_lazy_trim_raise: k.caches.prove_lazy_trim_raise,
                // (a boolean's workers build trims as the boolean does)
                refit_loose_trims: Cell::new(k.caches.refit_loose_trims.get()),
                close_trim_proofs_at_largest_gap: Cell::new(
                    k.caches.close_trim_proofs_at_largest_gap.get(),
                ),
                // (a boolean's workers classify as the boolean does)
                loose_vertex_reach: Cell::new(k.caches.loose_vertex_reach.get()),
                // (a boolean's workers read contacts as the boolean does, into its record)
                contacts: k.caches.contacts.clone(),
                ..Caches::default()
            },
            context: context.metadata_copy(),
            upstream_ub_passed: Vec::new(),
            memoize_curve_caches: k.memoize_curve_caches,
            certify_geometry: k.certify_geometry,
            fixes: k.fixes,
            cancel: k.cancel.clone(),
            notify_records: crate::topology::topology::NotifyRecords::new(),
            blend_net_tolerance: Cell::new(k.blend_net_tolerance.get()),
            blend_counts: Cell::new(k.blend_counts.get()),
            // (the memo is the kernel's own: a copy starts empty and solves afresh)
            blend_station_memo: RefCell::default(),
            // (a cache of the surfaces' own data: a copy starts empty)
            station_nurbs: RefCell::default(),
            arena_notify_records: (
                std::sync::Weak::new(),
                crate::topology::topology::NotifyRecords::new(),
            ),
            blend_w_memo: RefCell::default(),
            // (shared with the parent, as the recertify memo below: a hit returns what
            // certifying the loop again, or testing the clean neighbourhood again, returns)
            loop_area_memo: RefCell::new(k.loop_area_memo.borrow().shared()),
            check_memo: RefCell::new(crate::geom::check_memo::CheckMemo::sharing(
                &k.check_memo.borrow().clean_digests(),
            )),
            memo_key_text: MemoKeyText::default(),
            // (shared with the parent: a hit returns what recertifying the same blend again
            // returns, so the certificates the parent finished serve the copy's workers too)
            certificates: Arc::clone(&k.certificates),
            // (inside the caller's operation: a scope opened on the copy keeps its memo)
            blend_operation_scopes: Arc::new(core::sync::atomic::AtomicU32::new(
                k.blend_operation_scopes.load(Ordering::Relaxed),
            )),
            // (building cache trees does none of the counted work)
            work_counters: WorkCounters::default(),
            // (building cache trees makes no blend faces)
            blend_face_log: None,
            // (building cache trees makes no corner patches)
            coons_tangency_log: RefCell::new(None),
            // (the caller's profiler: the copy's scopes record into its tree)
            #[cfg(feature = "profile")]
            profiler: k.profiler.clone(),
            // (the test seam is shared: the copy's drops are the operation's)
            #[cfg(feature = "test-support")]
            strip_probe: k.strip_probe.clone(),
        }
    }

    /// A metered query snapshot observes cancellation without spending geometry fuel.
    pub fn optional_proof_view(
        &self,
        work: &crate::geom::context::ProofWork,
    ) -> Option<Self> {
        // A fixed canonical envelope for this existing snapshot's initialized
        // records and local Arc allocations; no input-sized cache is copied.
        if !work.charge(Some(4096)) {
            return None;
        }
        let cancel = match &self.cancel {
            Some(token) => Some(token.observation_only(work)?),
            None => None,
        };
        let mut view = self.metadata_view(&self.context);
        view.cancel = cancel;
        view.context.set_proof_work(Some(work.clone()));
        Some(view)
    }

    /// Runs a bounded diagnostic query with the caller's cancellation signals and spent
    /// budget visible. Polls inside the diagnostic do not spend the operation's fuel.
    pub fn with_diagnostic_query<T>(&self, query: impl FnOnce(&Self) -> T) -> T {
        let Some(token) = self
            .cancel
            .as_ref()
            .filter(|token| token.observer.is_none() && token.counts_polls())
        else {
            return query(self);
        };
        let mut view = self.metadata_view(&self.context);
        let mut observer = token.clone();
        observer.observer = Some(CancelObserver::Diagnostic);
        view.cancel = Some(observer);
        query(&view)
    }
}

impl Kernel {
    /// `work` started on a worker thread with its own view of this kernel
    /// ([`Kernel::metadata_view`]: the shared memos, whose hits are what working them out
    /// gives, and local records), as the setback search's attempts run
    /// (`blend_setback::scale`). Its polls are this kernel's token's polls; dropping the
    /// [`Beside`] unjoined also stops it at its next poll, and it finishes unread. Callers
    /// keep their results the same whichever thread runs what, and run the work themselves
    /// where [`Beside::join`] has none.
    pub fn spawn_beside<T: Send + 'static>(
        &self,
        work: impl FnOnce(&Kernel) -> T + Send + 'static,
    ) -> Beside<T> {
        /// The worker's stack, as the setback search's.
        const STACK: usize = 16 << 20;
        let stop = CancelToken::new();
        let mut view = self.metadata_view(&self.context);
        view.cancel = Some(match &self.cancel {
            Some(token) => token.either(&stop),
            None => stop.clone(),
        });
        let worker = std::thread::Builder::new()
            .stack_size(STACK)
            .spawn(move || work(&view))
            .ok();
        Beside { worker, stop }
    }
}

impl Kernel {
    /// Whether this kernel skips the build-time proofs ("Certify geometry" off): the negation of
    /// [`Kernel::certify_geometry`].
    #[must_use]
    pub const fn uncertified(&self) -> bool {
        !self.certify_geometry
    }

    /// Creates a kernel from options.
    #[must_use]
    pub fn new(options: &KernelOptions) -> Self {
        Self {
            tolerances: options.tolerances,
            seed: options.seed,
            caches: Caches::default(),
            context: Context::default(),
            upstream_ub_passed: Vec::new(),
            memoize_curve_caches: true,
            certify_geometry: true,
            fixes: UpstreamFixes::default(),
            cancel: None,
            notify_records: crate::topology::topology::NotifyRecords::new(),
            blend_net_tolerance: Cell::new(0.0),
            blend_counts: Cell::new(crate::surface::procedural_blend::BlendCounts::default()),
            blend_station_memo: RefCell::new(
                crate::blend::fillet_section::definition::StationMemo::default(),
            ),
            station_nurbs: RefCell::default(),
            arena_notify_records: (
                std::sync::Weak::new(),
                crate::topology::topology::NotifyRecords::new(),
            ),
            blend_w_memo: RefCell::default(),
            loop_area_memo: RefCell::default(),
            check_memo: RefCell::default(),
            memo_key_text: MemoKeyText::default(),
            certificates: Arc::default(),
            blend_operation_scopes: Arc::default(),
            work_counters: WorkCounters::default(),
            blend_face_log: None,
            coons_tangency_log: RefCell::new(None),
            #[cfg(feature = "profile")]
            profiler: crate::profile::Profiler::default(),
            #[cfg(feature = "test-support")]
            strip_probe: Arc::default(),
        }
    }

    /// Internal to file import, not a kernel option: runs `f` with lazily built UV trims
    /// raised by upstream's sampled distance instead of #18166's proved one, then restores
    /// the proved raise, whether `f` returns a value or an error.
    ///
    /// A file's translation builds every trim of every face it reads, and proving each one
    /// cost many times the translation (a 561-part assembly opened in 126 s instead of
    /// 20 s). Its trims are then raised as before #18166. A panic instead drops the kernel
    /// (solidcraft-smlib's `call_on` never reuses a kernel a panic interrupted), so no
    /// kernel keeps sampled trims past the import.
    ///
    /// Do not call this outside file import: https://github.com/tangency-labs/solidcore/issues/3368
    /// makes the proved raise fast enough for import and then removes this path, so one
    /// implementation remains.
    #[doc(hidden)]
    pub fn with_sampled_trim_raise<T>(&mut self, f: impl FnOnce(&mut Kernel) -> T) -> T {
        let proved = self.caches.prove_lazy_trim_raise;
        self.caches.prove_lazy_trim_raise = false;
        let out = f(self);
        self.caches.prove_lazy_trim_raise = proved;
        out
    }

    /// Runs `f` as a boolean runs, with a UV trim built on an edge looser than
    /// `topology::edgeuse::p3`'s `LOOSE_EDGE` that would raise the edge fitted again, tighter
    /// ([`Caches::refit_loose_trims`]), then restores the previous mode, whether `f` returns a
    /// value or an error (tangency-labs/solidcraft#26422).
    pub fn with_loose_trim_refit<T>(&mut self, f: impl FnOnce(&mut Kernel) -> T) -> T {
        let held = self.caches.refit_loose_trims.replace(true);
        let out = f(self);
        self.caches.refit_loose_trims.set(held);
        out
    }

    /// Runs `f` with a curve meeting a loose vertex only within half its tolerance of its
    /// edges' ends as well ([`Caches::loose_vertex_reach`]), then restores the previous mode,
    /// whether `f` returns a value or an error (tangency-labs/solidcraft#24694).
    pub fn with_loose_vertex_reach<T>(&mut self, f: impl FnOnce(&mut Kernel) -> T) -> T {
        let held = self.caches.loose_vertex_reach.replace(true);
        let out = f(self);
        self.caches.loose_vertex_reach.set(held);
        out
    }

    /// How this kernel's intersections read a contact that could be a touching line or a
    /// narrow coincident strip, and where they note what they read ([`ContactReadings`]).
    #[must_use]
    pub const fn contact_readings(&self) -> &ContactReadings {
        &self.caches.contacts
    }

    /// Reads such contacts by `readings` from now on ([`Kernel::contact_readings`]).
    pub fn set_contact_readings(&mut self, readings: ContactReadings) {
        self.caches.contacts = readings;
    }

    /// Runs `f` with each new UV trim's distance proof closing its pieces at the largest gap
    /// it has evaluated ([`Caches::close_trim_proofs_at_largest_gap`]), then restores the
    /// previous mode, whether `f` returns a value or an error (T349).
    pub fn with_trim_proofs_closed_at_largest_gap<T>(
        &mut self,
        f: impl FnOnce(&mut Kernel) -> T,
    ) -> T {
        let held = self.caches.close_trim_proofs_at_largest_gap.replace(true);
        let out = f(self);
        self.caches.close_trim_proofs_at_largest_gap.set(held);
        out
    }

    /// Runs `f` with every UV trim it builds leaving its edge's tolerance as it is (see
    /// [`Caches::hold_trim_raise`]), then restores the previous mode, whether `f` returns a
    /// value or an error: the validate-only tolerance pass's `bValidateOnly`, carried for the
    /// pass instead of written to the B-rep it checks (#21105).
    pub fn with_held_trim_raise<T>(&mut self, f: impl FnOnce(&mut Kernel) -> T) -> T {
        let held = self.caches.hold_trim_raise.replace(true);
        let out = f(self);
        self.caches.hold_trim_raise.set(held);
        out
    }

    /// Runs `f` with [`Caches::hold_trim_raise`] set through `&Kernel`, restoring the
    /// previous mode on return or unwind (#21105).
    pub fn with_held_trim_raise_ref<T>(&self, f: impl FnOnce(&Kernel) -> T) -> T {
        struct Guard<'a>(&'a Cell<bool>, bool);
        impl Drop for Guard<'_> {
            fn drop(&mut self) {
                self.0.set(self.1);
            }
        }
        let held = self.caches.hold_trim_raise.replace(true);
        let _guard = Guard(&self.caches.hold_trim_raise, held);
        f(self)
    }

    /// Magnitude of the temporary origin shift currently active on this kernel (`0.0` when
    /// none).
    #[must_use]
    pub(crate) fn origin_shift_scale(&self) -> f64 {
        self.caches.origin_shift_scale.get()
    }

    /// What the profiler recorded since the last call (feature `profile`;
    /// [`crate::profile::Profiler::take`]); the records then start afresh.
    #[cfg(feature = "profile")]
    #[must_use]
    pub fn take_profile(&self) -> crate::profile::Profile {
        self.profiler.take()
    }

    /// Installs `token` as this kernel's cooperative cancellation token.
    ///
    /// Inputs borrowed mutably by an operation when `token.cancel()` is observed may be
    /// left partially modified, as on any other error return.
    pub fn set_cancel_token(&mut self, token: CancelToken) {
        self.cancel = Some(token);
    }

    /// Removes any configured cooperative cancellation token (`None`).
    pub fn clear_cancel_token(&mut self) {
        self.cancel = None;
    }

    /// The configured [`CancelToken`], if any.
    #[must_use]
    #[inline]
    pub const fn cancel_token(&self) -> Option<&CancelToken> {
        self.cancel.as_ref()
    }

    /// Polls [`Self::cancel`] (`false` when unset).
    #[must_use]
    #[inline]
    pub fn is_cancelled(&self) -> bool {
        match &self.cancel {
            Some(token) => token.is_cancelled(),
            None => false,
        }
    }

    /// Polls [`Self::cancel`] and returns `Err(SolidError::Cancelled { operation })` when
    /// cancellation has been signalled.
    ///
    /// # Errors
    ///
    /// [`SolidError::Cancelled`] when [`Self::cancel`] is `Some` and cancelled.
    #[inline]
    pub fn check_cancelled(&self, operation: &'static str) -> crate::Result<()> {
        if let Some(token) = &self.cancel {
            return token.check(operation);
        }
        Ok(())
    }

    /// Observes real cancellation flags without spending geometry fuel or optional work.
    ///
    /// # Errors
    /// [`SolidError::Cancelled`] when a real cancellation flag has been set.
    pub fn check_real_cancelled(&self, operation: &'static str) -> crate::Result<()> {
        if self
            .cancel
            .as_ref()
            .is_some_and(CancelToken::is_explicitly_cancelled)
        {
            return Err(SolidError::Cancelled { operation });
        }
        Ok(())
    }

    /// A generator at the start of the sequence of the kernel's [seed](Self::seed).
    ///
    /// A call that draws random numbers makes one for itself and draws from it, so what it
    /// draws is a function of the seed and of its own inputs, never of what ran on the
    /// kernel before: the same call on the same input draws the same numbers.
    #[must_use]
    pub const fn seeded_rng(&self) -> Rng {
        Rng::new(self.seed)
    }

    /// Records that an operation went past upstream undefined behaviour `id` (see
    /// [`Kernel::upstream_ub_passed`]).
    pub fn note_upstream_ub(&mut self, id: &'static str) {
        if !self.upstream_ub_passed.contains(&id) {
            self.upstream_ub_passed.push(id);
        }
    }
}
