// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `beside` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::beside::*;
pub use ::solidcore_geometry6::beside::*;

use crate::kernel::{Counted, Kernel};

#[cfg(all(test, not(target_arch = "wasm32")))]
pub mod tests {

    use super::*;

    /// `work_beside`, asked again while another test's call holds the pool.
    fn beside_when_free<T: Send>(
        k: &Kernel,
        n: usize,
        work: impl Fn(&Kernel, usize) -> T + Sync,
    ) -> Vec<(T, Counted)> {
        loop {
            if let Some(made) = work_beside(k, n, &work) {
                return made;
            }
            std::thread::yield_now();
        }
    }

    /// Items started for a call work on threads of their own, with a worker's stack, never on
    /// the calling thread (a mesher's Rayon thread has half that stack).
    #[test]
    fn items_started_now_never_run_on_the_calling_thread() {
        let k = Kernel::default();
        if solidcore_par::threads() < 2 {
            return;
        }
        let caller = std::thread::current().id();
        let n = 16;
        let next = std::sync::atomic::AtomicUsize::new(0);
        let made: Vec<std::sync::Mutex<Option<(bool, Counted)>>> =
            (0..n).map(|_| std::sync::Mutex::new(None)).collect();
        let work = |_: &Kernel, _: usize| std::thread::current().id() != caller;
        assert!(on_threads_started_now(&k, 4, &next, &made, &work));
        for slot in &made {
            let elsewhere = slot.lock().unwrap().as_ref().map(|(away, _)| *away);
            assert_eq!(elsewhere, Some(true));
        }
    }

    /// Items started for a call go to at most [`MOST_STARTED`] threads, however many workers
    /// the call asks for (a mesher's Rayon thread asks for every core).
    #[test]
    fn items_started_now_go_to_at_most_the_capped_threads() {
        let k = Kernel::default();
        if solidcore_par::threads() < 2 {
            return;
        }
        let n = 256;
        let next = std::sync::atomic::AtomicUsize::new(0);
        let made: Vec<std::sync::Mutex<Option<(std::thread::ThreadId, Counted)>>> =
            (0..n).map(|_| std::sync::Mutex::new(None)).collect();
        let work = |_: &Kernel, _: usize| {
            // (long enough that every started thread takes items)
            std::thread::sleep(std::time::Duration::from_millis(1));
            std::thread::current().id()
        };
        let asked = 4 * MOST_STARTED;
        assert!(on_threads_started_now(&k, asked, &next, &made, &work));
        let threads: std::collections::BTreeSet<String> = made
            .iter()
            .map(|slot| format!("{:?}", slot.lock().unwrap().as_ref().unwrap().0))
            .collect();
        assert!(threads.len() <= MOST_STARTED, "{} threads", threads.len());
        assert!(threads.len() > 1, "{} threads", threads.len());
    }

    /// The kept pool and the work-ahead batch stay within [`MOST_WORKERS`] even on many-core
    /// machines, so short calls do not spin up a server-wide Rayon pool.
    #[test]
    fn the_pool_and_round_stay_within_32_threads() {
        assert_eq!(workers_for(1), 1);
        assert_eq!(workers_for(8), 8);
        assert_eq!(workers_for(MOST_WORKERS), MOST_WORKERS);
        assert_eq!(workers_for(64), MOST_WORKERS);
        assert_eq!(workers_for(152), MOST_WORKERS);
        assert_eq!(one_round_for(1), 8);
        assert_eq!(one_round_for(8), 8);
        assert_eq!(one_round_for(MOST_WORKERS), MOST_WORKERS);
        assert_eq!(one_round_for(152), MOST_WORKERS);
        if cores() < 2 {
            return;
        }
        let threads = pool().map(rayon::ThreadPool::current_num_threads);
        assert!(
            threads.is_some_and(|n| n < MOST_WORKERS),
            "kept pool has {threads:?} workers, expected at most {}",
            MOST_WORKERS - 1
        );
        let round = one_round();
        assert!(
            round <= MOST_WORKERS,
            "one_round() is {round}, expected at most {MOST_WORKERS}"
        );
    }

    /// The kept workers and the caller are every core up to [`MOST_WORKERS`].
    #[test]
    fn the_pool_keeps_a_worker_for_every_core_but_the_callers() {
        if cores() < 2 {
            return;
        }
        let threads = pool().map(rayon::ThreadPool::current_num_threads);
        assert_eq!(threads, Some(cores() - 1));
    }

    #[test]
    fn answers_come_in_item_order_and_a_panic_leaves_the_pool_working() {
        let k = Kernel::default();
        if declines(&k) {
            return;
        }
        for _ in 0..3 {
            let made = beside_when_free(&k, 200, |_, i| i * 3);
            let answers: Vec<usize> = made.into_iter().map(|(a, _)| a).collect();
            assert_eq!(answers, (0..200).map(|i| i * 3).collect::<Vec<_>>());
            // (an item that panics: the call gives none, and the next call works as before)
            let panicked = work_beside(&k, 50, |_, i| {
                assert!(i != 17, "item 17 panics");
                i
            });
            assert!(panicked.is_none());
        }
        assert!(!A_WORKER.with(core::cell::Cell::get));
    }

    /// A nesting call's items (a body's faces) share their own items (a face's pieces) over
    /// the pool once more, answered in item order with each item's work; those items' own,
    /// and an item asking through plain `work_beside`, are worked out where asked.
    #[test]
    fn a_nesting_calls_items_share_their_own_items_once() {
        let k = Kernel::default();
        if declines(&k) {
            return;
        }
        let made = loop {
            let made = work_beside_nesting(&k, 16, |wk, i| {
                let inner = work_beside_within(wk, 8, |wk, j| {
                    wk.work_counters.add_mass_iso_evaluation();
                    let deeper = work_beside_within(wk, 4, |_, x| x).is_none();
                    (i * 100 + j, declines_within(wk), deeper)
                });
                (declines_within(wk), declines(wk), inner)
            });
            if let Some(made) = made {
                break made;
            }
            std::thread::yield_now();
        };
        assert_eq!(made.len(), 16);
        for (i, ((within, plain, inner), _)) in made.into_iter().enumerate() {
            assert!(!within && plain, "face {i}: {within} {plain}");
            let inner = inner.expect("a nesting item's items are shared");
            let answers: Vec<_> = inner.iter().map(|(a, _)| *a).collect();
            let want: Vec<_> = (0..8).map(|j| (i * 100 + j, true, true)).collect();
            assert_eq!(answers, want);
            for (_, counted) in &inner {
                assert_eq!(
                    format!("{counted:?}"),
                    format!("{:?}", one_iso_evaluation())
                );
            }
        }
        assert!(!nesting_item() && !declines(&k));
    }

    /// The counts of one iso evaluation, as an item counts it.
    fn one_iso_evaluation() -> Counted {
        let k = Kernel::default();
        k.work_counters.add_mass_iso_evaluation();
        k.work_counters.take_counted()
    }

    #[test]
    fn an_item_asking_for_items_of_its_own_works_them_out_itself() {
        let k = Kernel::default();
        if declines(&k) {
            return;
        }
        let made = beside_when_free(&k, 64, |wk, i| {
            (declines(wk), work_beside(wk, 8, |_, j| i + j).is_none())
        });
        assert!(made
            .iter()
            .all(|((declined, serial), _)| *declined && *serial));
        assert!(!declines(&k));
    }
}
