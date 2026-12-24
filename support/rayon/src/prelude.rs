// SPDX-License-Identifier: Apache-2.0
//! `items.par_iter().map(f).collect()`, which is all that solidcore uses of rayon's iterators.

use crate::{Member, current, current_num_threads, lock};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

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
        std::thread::scope(|threads| {
            let shared = current();
            for _ in 1..current_num_threads().min(items.len()) {
                let Some(shared) = &shared else {
                    let _handle = threads.spawn(take);
                    continue;
                };
                let Some(index) = shared.enter() else { break };
                let mine = std::sync::Arc::clone(shared);
                let started = shared.builder(index).spawn_scoped(threads, move || {
                    let _member = Member::join(mine, index);
                    take();
                });
                if started.is_err() {
                    shared.running.fetch_sub(1, Ordering::AcqRel);
                    break;
                }
            }
            take();
        });
        // A thread that panicked has ended the scope with a panic, so every slot is full.
        made.into_iter().filter_map(|slot| slot.into_inner().ok().flatten()).collect()
    }
}
