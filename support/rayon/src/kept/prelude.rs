// SPDX-License-Identifier: Apache-2.0
//! `items.par_iter().map(f).collect()`, which is all that solidcore uses of rayon's iterators.

use super::{ThreadPool, ThreadPoolBuilder, current, lock};
use std::lang::rust::native::thread as native;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

pub trait IntoParallelRefIterator<T> {
    fn par_iter(&self) -> ParIter<'_, T>;
}

impl<T: Sync> IntoParallelRefIterator<T> for [T] {
    fn par_iter(&self) -> ParIter<'_, T> {
        ParIter { items: self }
    }
}

pub struct ParIter<'t, T> {
    items: &'t [T],
}

impl<'t, T: Sync> ParIter<'t, T> {
    pub fn map<F: Fn(&'t T) -> R + Sync, R: Send>(self, f: F) -> Map<'t, T, F> {
        Map { items: self.items, f }
    }
}

pub struct Map<'t, T, F> {
    items: &'t [T],
    f: F,
}

/// The pool for calls outside of any.
fn everyones() -> Option<&'static ThreadPool> {
    static POOL: OnceLock<Option<ThreadPool>> = OnceLock::new();
    POOL.get_or_init(|| ThreadPoolBuilder::new().build().ok()).as_ref()
}

impl<'t, T: Sync, F: Sync> Map<'t, T, F> {
    /// The results in the order of the items. This thread and the free ones of its pool each take the
    /// next item, until none is left.
    pub fn collect<C: FromIterator<R>, R: Send>(self) -> C
    where
        F: Fn(&'t T) -> R,
    {
        let Map { items, f } = self;
        let next = AtomicUsize::new(0);
        let made: Vec<Mutex<Option<R>>> = items.iter().map(|_| Mutex::new(None)).collect();
        let take = || {
            loop {
                let at = next.fetch_add(1, Ordering::Relaxed);
                let (Some(item), Some(slot)) = (items.get(at), made.get(at)) else { break };
                let result = f(item);
                *lock(slot) = Some(result);
            }
        };
        let shared = current().or_else(|| everyones().map(|pool| Arc::clone(&pool.shared)));
        native::scope(|threads| {
            let mut given = Vec::new();
            if let Some(shared) = &shared {
                for _ in 1..shared.threads.min(items.len()) {
                    if let Ok(task) = threads.defer(take) {
                        given.push(shared.give(task));
                    }
                }
            }
            take();
            if let Some(shared) = &shared {
                for number in given {
                    // It has nothing left to do, but the scope waits for it.
                    if let Some(task) = shared.take_back(number) {
                        task.run();
                    }
                }
            }
        });
        made.into_iter().filter_map(|slot| slot.into_inner().ok().flatten()).collect()
    }
}
