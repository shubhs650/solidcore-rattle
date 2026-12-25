// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `beside` has in this crate, besides all that the crates below have under this name.


use crate::kernel::Counted;

/// The most threads one call shares its items over (the caller and the kept workers):
/// keeps desktop cores busy up to 32 threads while avoiding the Rayon steal-loop spin and
/// cross-socket contention that slow down calls and multiply CPU time on many-core servers
/// (64-152+ threads).
pub const MOST_WORKERS: usize = 32;

/// The most threads [`on_threads_started_now`] starts for one call (the cap the kept pool had
/// before it took up to [`MOST_WORKERS`] cores): a call from a mesher's Rayon thread starts its
/// threads anew, and each of that pool's threads (one per core) may make such a call at once,
/// so a cap per call keeps the threads in flight to a few per core, where every core per call
/// would start cores x cores short-lived threads for items of tens of microseconds.
pub const MOST_STARTED: usize = 8;

/// A kept worker's stack, as `solidcore_par`'s threads take.
#[cfg(not(target_arch = "wasm32"))]
const WORKER_STACK: usize = 16 << 20;

std::thread_local! {
    /// Whether this thread is one of [`work_beside`]'s workers.
    pub static A_WORKER: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
    /// Whether the item this thread works out is one of a [`work_beside_nesting`] call's,
    /// whose own items [`work_beside_within`] shares over the kept pool once more.
    pub static NESTING_ITEM: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
}

/// The calling thread's [`NESTING_ITEM`] set while it works out items, and put back as it
/// was (`.0`) when dropped, also by a panic.
pub struct NestingItem(bool);

impl NestingItem {
    /// The calling thread's mark set to `nesting` until dropped.
    pub fn enter(nesting: bool) -> Self {
        Self(NESTING_ITEM.with(|n| n.replace(nesting)))
    }
}

impl Drop for NestingItem {
    fn drop(&mut self) {
        NESTING_ITEM.with(|n| n.set(self.0));
    }
}

/// Whether the calling thread works out an item of a [`work_beside_nesting`] call on the kept
/// pool (a body's face), whose own items (its trim pieces) may be shared over that pool.
pub fn nesting_item() -> bool {
    cfg!(not(target_arch = "wasm32")) && NESTING_ITEM.with(core::cell::Cell::get)
}

/// How many threads a call shares its items over when the machine offers `available`: every
/// core up to [`MOST_WORKERS`].
pub const fn workers_for(available: usize) -> usize {
    if available < MOST_WORKERS {
        available
    } else {
        MOST_WORKERS
    }
}

/// The items a round-at-a-time caller hands over at once when the machine offers `available`:
/// one for each thread a call shares them over, at least 8 and at most [`MOST_WORKERS`].
pub const fn one_round_for(available: usize) -> usize {
    let workers = workers_for(available);
    if workers < 8 {
        8
    } else {
        workers
    }
}

/// The threads a call may share its items over ([`solidcore_par::threads`] capped at
/// [`MOST_WORKERS`]: the cores on the desktop, the worker pool's in the browser build with
/// threads, else 1): the caller and the pool's workers. A call's answers are taken in item
/// order whatever the threads, so how many work them out changes only how soon they are ready
/// (a G^n section certificate's spans worked out ahead, a body's trim pieces' integrals).
pub fn cores() -> usize {
    workers_for(solidcore_par::threads())
}

/// The items a caller that works its items out a round at a time hands over at once: one for
/// each thread a call shares them over (the caller and the kept workers), at least 8 and at
/// most [`MOST_WORKERS`].
pub fn one_round() -> usize {
    one_round_for(solidcore_par::threads())
}

/// The kept workers (one fewer than the [`cores`], the caller being the other), started on
/// the first call that shares items out; `None` when they cannot start (the items are then
/// worked out one after another). Their threads are marked as [`work_beside`]'s workers, so
/// an item that asks for items of its own works them out itself and never waits on the pool.
#[cfg(not(target_arch = "wasm32"))]
pub fn pool() -> Option<&'static rayon::ThreadPool> {
    static POOL: std::sync::OnceLock<Option<rayon::ThreadPool>> = std::sync::OnceLock::new();
    POOL.get_or_init(|| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(cores().saturating_sub(1).max(1))
            .thread_name(|i| format!("solidcore-beside-{i}"))
            .stack_size(WORKER_STACK)
            .start_handler(|_| A_WORKER.with(|w| w.set(true)))
            .build()
            .ok()
    })
    .as_ref()
}

/// The pool taken by one call ([`PoolHeld::take`]) until dropped, also by a panic.
#[cfg(not(target_arch = "wasm32"))]
pub struct PoolHeld;

#[cfg(not(target_arch = "wasm32"))]
static POOL_BUSY: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

#[cfg(not(target_arch = "wasm32"))]
impl PoolHeld {
    /// The pool, where no other call holds it.
    pub fn take() -> Option<Self> {
        use std::sync::atomic::Ordering;
        POOL_BUSY
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .ok()
            .map(|_| PoolHeld)
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl Drop for PoolHeld {
    fn drop(&mut self) {
        POOL_BUSY.store(false, std::sync::atomic::Ordering::Release);
    }
}

/// How much work a helper has to save to be started (the port's, not solidcore's).
///
/// rayon's pool keeps its threads, and wakes one in a few microseconds. The port's starts a thread for each helper,
/// which takes about 60, and most calls end sooner than that. The answers don't depend on who works them out.
pub const WORTH_A_START: std::time::Duration = std::time::Duration::from_micros(200);

/// The calling thread marked as one of [`work_beside`]'s workers while it takes items, and
/// put back as it was (`.0`) when dropped, also by a panic.
pub struct MarkedWorker(pub bool);

impl Drop for MarkedWorker {
    fn drop(&mut self) {
        A_WORKER.with(|w| w.set(self.0));
    }
}
