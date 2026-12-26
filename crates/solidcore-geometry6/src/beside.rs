// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Work items worked out on worker threads beside each other (not upstream).
//!
//! A query that does the same work for each of many entities (a face's tight box, a trim
//! piece's integral) can work the items out on worker threads and then take their answers
//! one after another, in item order, as it would have worked them out itself. Each worker
//! has a kernel of its own ([`Kernel::metadata_view`]: the caller's tolerances, options,
//! cancel token and shared memos), and each item's work is counted apart
//! ([`Kernel::work_counters`]), so the caller adds to its own counts the work of exactly
//! the items it takes ([`crate::kernel::WorkCounters::add_counted`]).
//!
//! The workers are started once and kept for the process ([`pool`]): the items are often
//! small (a trim piece is tens of microseconds), and starting threads for each call cost
//! more than the work it shared out.
pub(crate) use ::solidcore_base::beside::*;

use crate::kernel::{Counted, Kernel};

/// Whether [`work_beside`] works nothing out beside each other for `k`, whatever the items:
/// with fewer than 2 threads (the browser build without its worker pool); for a cancel token whose polls are counted
/// or observed ([`crate::kernel::CancelToken::counts_polls`]: polls on several threads would
/// count in another order); or on one of its own workers (their items already beside each
/// other: a face's trim pieces within the faces). A caller asks first, before listing its
/// items, so that listing is not done for nothing.
pub fn declines(k: &Kernel) -> bool {
    cores() < 2
        || A_WORKER.with(core::cell::Cell::get)
        || k.cancel
            .as_ref()
            .is_some_and(crate::kernel::CancelToken::counts_polls)
}

/// One worker's share of a call: the next item not yet taken, until none is left, each
/// answer kept with the work it counted on `wk`.
fn take_items<T>(
    wk: &Kernel,
    next: &std::sync::atomic::AtomicUsize,
    made: &[std::sync::Mutex<Option<(T, Counted)>>],
    work: &(impl Fn(&Kernel, usize) -> T + Sync),
) {
    while take_item(wk, next, made, work) {}
}

/// [`take_items`] by the caller alone, until the rest is worth some helpers: how many, or 0 if none is left.
/// It takes the items to be as long as those before them.
fn take_items_alone<T>(
    wk: &Kernel,
    next: &std::sync::atomic::AtomicUsize,
    made: &[std::sync::Mutex<Option<(T, Counted)>>],
    work: &(impl Fn(&Kernel, usize) -> T + Sync),
) -> usize {
    let start = std::time::Instant::now();
    while take_item(wk, next, made, work) {
        let taken = next.load(std::sync::atomic::Ordering::Relaxed).min(made.len());
        let left = made.len() - taken;
        let rest = start.elapsed().as_nanos() * left as u128 / taken.max(1) as u128;
        let worth = usize::try_from(rest / WORTH_A_START.as_nanos()).unwrap_or(usize::MAX);
        // (the caller goes on with one of the items itself)
        let helpers = worth.min(left.saturating_sub(1));
        if helpers > 0 {
            return helpers;
        }
    }
    0
}

/// One item of a worker's share, unless none is left.
fn take_item<T>(
    wk: &Kernel,
    next: &std::sync::atomic::AtomicUsize,
    made: &[std::sync::Mutex<Option<(T, Counted)>>],
    work: &(impl Fn(&Kernel, usize) -> T + Sync),
) -> bool {
    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let Some(slot) = made.get(i) else { return false };
    let answer = work(wk, i);
    let counted = wk.work_counters.take_counted();
    *slot
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner) = Some((answer, counted));
    true
}

/// `work(kernel, i)` for every `i` in `0..n`, on threads beside each other: each item's
/// answer with the work it counted, in item order. The caller and up to
/// `cores() - 1` of the kept workers ([`pool`]) each take the next item not yet taken
/// until none is left, each on a kernel of its own made from `k` ([`Kernel::metadata_view`])
/// whose counts start empty for each item. Called on a thread of another Rayon pool (the
/// mesher's), the items go to at most [`MOST_STARTED`] threads started for this call as before, so that thread never
/// waits inside the kept pool, where Rayon would have it take up its own pool's other work.
///
/// `None` where the items are not worked out beside each other, and the caller works them
/// out itself: where it [`declines`], for fewer than 2 items, where the workers cannot
/// start, while another thread's call holds the pool, or where an item panics (the pool
/// keeps its workers).
pub fn work_beside<T: Send>(
    k: &Kernel,
    n: usize,
    work: impl Fn(&Kernel, usize) -> T + Sync,
) -> Option<Vec<(T, Counted)>> {
    share(k, n, &work, false)
}

/// [`work_beside`] whose items may share items of their own over the kept pool once more
/// ([`work_beside_within`]: a body's faces, each with its trim pieces), taken by the workers
/// that have no item of this call left. Answers and counts as [`work_beside`]'s.
pub fn work_beside_nesting<T: Send>(
    k: &Kernel,
    n: usize,
    work: impl Fn(&Kernel, usize) -> T + Sync,
) -> Option<Vec<(T, Counted)>> {
    share(k, n, &work, true)
}

/// [`declines`] for a call made by an item that may be one of a [`work_beside_nesting`]
/// call's: such an item's items are not declined for its being on a worker.
pub fn declines_within(k: &Kernel) -> bool {
    if nesting_item() {
        cores() < 2
            || k.cancel
                .as_ref()
                .is_some_and(crate::kernel::CancelToken::counts_polls)
    } else {
        declines(k)
    }
}

/// [`work_beside`] for a call made by an item that may be one of a [`work_beside_nesting`]
/// call's (a face's trim pieces): for such an item, its items are shared over the kept pool,
/// which the outer call holds ([`nested`]); else as [`work_beside`].
pub fn work_beside_within<T: Send>(
    k: &Kernel,
    n: usize,
    work: impl Fn(&Kernel, usize) -> T + Sync,
) -> Option<Vec<(T, Counted)>> {
    #[cfg(not(target_arch = "wasm32"))]
    if nesting_item() {
        use std::sync::atomic::AtomicUsize;
        use std::sync::{Mutex, PoisonError};
        if declines_within(k) {
            return None;
        }
        let workers = cores().min(n);
        if workers < 2 {
            return None;
        }
        let next = AtomicUsize::new(0);
        let made: Vec<Mutex<Option<(T, Counted)>>> = (0..n).map(|_| Mutex::new(None)).collect();
        if !nested(k, workers, &next, &made, &work)? {
            return None;
        }
        return made
            .iter()
            .map(|slot| slot.lock().unwrap_or_else(PoisonError::into_inner).take())
            .collect();
    }
    work_beside(k, n, work)
}

/// [`work_beside`]'s items, where `nesting` marks each as one of a [`work_beside_nesting`]
/// call's ([`NESTING_ITEM`]) while the kept pool works it out.
fn share<T: Send>(
    k: &Kernel,
    n: usize,
    work: &(impl Fn(&Kernel, usize) -> T + Sync),
    nesting: bool,
) -> Option<Vec<(T, Counted)>> {
    use std::sync::atomic::AtomicUsize;
    use std::sync::{Mutex, PoisonError};
    #[cfg(target_arch = "wasm32")]
    let _ = nesting;
    if declines(k) {
        return None;
    }
    let workers = cores().min(n);
    if workers < 2 {
        return None;
    }
    let next = AtomicUsize::new(0);
    let made: Vec<Mutex<Option<(T, Counted)>>> = (0..n).map(|_| Mutex::new(None)).collect();
    let (next, made) = (&next, &made[..]);
    // (the browser build shares its items over its worker pool, through solidcore_par)
    #[cfg(target_arch = "wasm32")]
    let all_done = on_threads_started_now(k, workers, next, made, work);
    #[cfg(not(target_arch = "wasm32"))]
    let all_done = if rayon::current_thread_index().is_some() {
        on_threads_started_now(k, workers, next, made, work)
    } else {
        let pool = pool()?;
        // (one call at a time: a call from another thread while the pool is busy works its
        // items itself, as its calls are already beside each other, rather than wait for
        // the pool's workers behind the other call's items)
        let _held = PoolHeld::take()?;
        let helpers = (workers - 1).min(pool.current_num_threads());
        let caller = k.metadata_view(&k.context);
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            pool.in_place_scope(|scope| {
                // (the caller takes items too, as one of the workers: an item it works
                // out that asks for items of its own works them out itself, unless this
                // call is nesting and it asks through `work_beside_within`)
                let _marked = MarkedWorker(A_WORKER.with(|w| w.replace(true)));
                let _nesting = NestingItem::enter(nesting);
                for _ in 0..helpers.min(take_items_alone(&caller, next, made, work)) {
                    let wk = k.metadata_view(&k.context);
                    scope.spawn(move |_| {
                        let _nesting = NestingItem::enter(nesting);
                        take_items(&wk, next, made, work);
                    });
                }
                take_items(&caller, next, made, work);
            });
        }))
        .is_ok()
    };
    if !all_done {
        return None;
    }
    made.iter()
        .map(|slot| slot.lock().unwrap_or_else(PoisonError::into_inner).take())
        .collect()
}

/// The items of a [`work_beside_within`] call made by an item of a [`work_beside_nesting`]
/// call (a face's trim pieces, the faces beside each other), on the kept pool, which the
/// outer call holds: the calling thread takes items, and up to `workers - 1` more takers wait
/// in the pool for whichever of its threads has no item of the outer call left, each on a
/// kernel of its own made here from `k`. The calling thread, its items taken, waits only for
/// the items others took (on a pool worker taking up meanwhile, as a Rayon scope's owner
/// does, any taker still waiting: another face's pieces, or the outer call's faces). Their
/// items are no nesting call's items: theirs they work out themselves. Whether every item
/// finished without a panic; `None` where the pool cannot start.
#[cfg(not(target_arch = "wasm32"))]
fn nested<T: Send>(
    k: &Kernel,
    workers: usize,
    next: &std::sync::atomic::AtomicUsize,
    made: &[std::sync::Mutex<Option<(T, Counted)>>],
    work: &(impl Fn(&Kernel, usize) -> T + Sync),
) -> Option<bool> {
    let pool = pool()?;
    let helpers = (workers - 1).min(pool.current_num_threads());
    let caller = k.metadata_view(&k.context);
    Some(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            pool.in_place_scope(|scope| {
                let _nesting = NestingItem::enter(false);
                for _ in 0..helpers.min(take_items_alone(&caller, next, made, work)) {
                    let wk = k.metadata_view(&k.context);
                    scope.spawn(move |_| {
                        let _nesting = NestingItem::enter(false);
                        take_items(&wk, next, made, work);
                    });
                }
                take_items(&caller, next, made, work);
            });
        }))
        .is_ok(),
    )
}

/// An answer [`work_out_beside`] worked out on a worker, with the work it counted there.
#[derive(Debug)]
pub struct Beside<T> {
    answer: T,
    counted: Counted,
}

impl<T> Beside<T> {
    /// The answer, its counts not yet added to any kernel.
    pub fn answer(&self) -> &T {
        &self.answer
    }

    /// The answer, its counts added to `k`'s, as if `k` had worked it out itself. A caller
    /// takes exactly the answers it would have worked out itself.
    pub fn take(self, k: &Kernel) -> T {
        k.work_counters.add_counted(&self.counted);
        self.answer
    }

    /// The answer changed by `f`, its counts kept with it.
    pub fn map<U>(self, f: impl FnOnce(T) -> U) -> Beside<U> {
        Beside {
            answer: f(self.answer),
            counted: self.counted,
        }
    }

    /// The answer, its counts dropped: for an item whose caller does the work it counted
    /// again itself, and which keeps the answers it may take with their own counts
    /// ([`count_apart`]).
    pub fn uncounted(self) -> T {
        self.answer
    }
}

/// `work_beside` for the kernel's other crates: each item's [`Beside`] answer, in item
/// order; `None` where the caller works the items out itself (as `work_beside`).
pub fn work_out_beside<T: Send>(
    k: &Kernel,
    n: usize,
    work: impl Fn(&Kernel, usize) -> T + Sync,
) -> Option<Vec<Beside<T>>> {
    Some(
        work_beside(k, n, work)?
            .into_iter()
            .map(|(answer, counted)| Beside { answer, counted })
            .collect(),
    )
}

/// Whether [`work_out_beside`] works nothing out beside each other for `k`
/// (as `declines`): a caller asks first, before it lists its items.
pub fn works_alone(k: &Kernel) -> bool {
    declines(k)
}

/// `work(k)` with the work it counts on `k` kept apart, as a [`Beside`] answer: an item
/// of [`work_out_beside`] that works out several answers, of which its caller may take
/// some and not others, keeps each one's counts with it. The counts `k` held before are
/// left on it.
pub fn count_apart<R>(k: &Kernel, work: impl FnOnce(&Kernel) -> R) -> Beside<R> {
    let before = k.work_counters.take_counted();
    let answer = work(k);
    let counted = k.work_counters.take_counted();
    k.work_counters.add_counted(&before);
    Beside { answer, counted }
}

/// The items on `workers` threads started for this call ([`solidcore_par::run_beside`]: std
/// threads with [`solidcore_par::STACK`] on the desktop, the worker pool in the browser build),
/// all finished before it returns: whether every one finished without a panic. The calling
/// thread only waits: it may be a mesher's Rayon thread, whose 8 MiB stack is half a worker's,
/// and a stack overflow ends the process rather than failing the item. Each worker's kernel is
/// made here, on the calling thread, from `k`. At most [`MOST_STARTED`] threads, whatever
/// `workers` asks.
pub fn on_threads_started_now<T: Send>(
    k: &Kernel,
    workers: usize,
    next: &std::sync::atomic::AtomicUsize,
    made: &[std::sync::Mutex<Option<(T, Counted)>>],
    work: &(impl Fn(&Kernel, usize) -> T + Sync),
) -> bool {
    use std::sync::{Mutex, PoisonError};
    let workers = workers.min(MOST_STARTED);
    let kernels: Vec<Mutex<Option<Kernel>>> = (0..workers)
        .map(|_| Mutex::new(Some(k.metadata_view(&k.context))))
        .collect();
    let one = |copy: usize| {
        let wk = kernels
            .get(copy)
            .and_then(|slot| slot.lock().unwrap_or_else(PoisonError::into_inner).take());
        if let Some(wk) = wk {
            let _marked = MarkedWorker(A_WORKER.with(|w| w.replace(true)));
            take_items(&wk, next, made, work);
        }
    };
    solidcore_par::run_beside("solidcore-beside", workers, &one, || ())
        .1
        .into_iter()
        .all(|done| done)
}
