// SPDX-License-Identifier: Apache-2.0
//! What solidcore relies on in a thread pool. These use only what the real rayon has too.

use rayon::prelude::*;
use rayon::{ThreadPoolBuilder, current_num_threads, current_thread_index};
use std::cell::Cell;
use std::sync::atomic::{AtomicUsize, Ordering};

std::thread_local! {
    static MARKED: Cell<bool> = const { Cell::new(false) };
}

#[test]
fn a_map_keeps_the_order_of_its_items() {
    let pool = ThreadPoolBuilder::new().num_threads(3).stack_size(1 << 20).build().unwrap();
    let items: Vec<u64> = (0..5000).collect();
    let squares: Vec<u64> = pool.install(|| items.par_iter().map(|x| x * x).collect());
    assert!(squares.iter().zip(&items).all(|(square, x)| *square == x * x));
    assert_eq!(squares.len(), items.len());
    let nothing: Vec<u64> = pool.install(|| items[..0].par_iter().map(|x| x + 1).collect());
    assert!(nothing.is_empty());
}

#[test]
fn a_scope_waits_for_its_tasks() {
    let pool = ThreadPoolBuilder::new()
        .num_threads(2)
        .thread_name(|at| format!("worker-{at}"))
        .start_handler(|_| MARKED.with(|marked| marked.set(true)))
        .build()
        .unwrap();
    assert_eq!(pool.current_num_threads(), 2);
    let done = AtomicUsize::new(0);
    let texts = vec![String::from("a"), String::from("bc")];
    let result = pool.in_place_scope(|scope| {
        for _ in 0..20 {
            scope.spawn(|inner| {
                done.fetch_add(texts.len(), Ordering::Relaxed);
                inner.spawn(|_| {
                    done.fetch_add(1, Ordering::Relaxed);
                });
            });
        }
        "result"
    });
    assert_eq!(result, "result");
    assert_eq!(done.load(Ordering::Relaxed), 60);
}

#[test]
fn a_thread_knows_its_pool() {
    assert!(current_thread_index().is_none());
    let pool = ThreadPoolBuilder::new()
        .num_threads(3)
        .start_handler(|_| MARKED.with(|marked| marked.set(true)))
        .build()
        .unwrap();
    pool.install(|| {
        assert!(current_thread_index().is_some());
        assert_eq!(current_num_threads(), 3);
        assert!(MARKED.with(Cell::get));
    });
    assert!(current_thread_index().is_none());
    assert!(!MARKED.with(Cell::get));
}

#[test]
fn scopes_and_maps_nest() {
    let pool = ThreadPoolBuilder::new().num_threads(4).build().unwrap();
    let sum = AtomicUsize::new(0);
    pool.in_place_scope(|scope| {
        for _ in 0..8 {
            scope.spawn(|_| {
                let items = [1usize, 2, 3, 4];
                let doubled: Vec<usize> = items.par_iter().map(|x| x * 2).collect();
                assert_eq!(doubled, [2, 4, 6, 8]);
                pool.in_place_scope(|inner| {
                    for x in doubled {
                        let sum = &sum;
                        inner.spawn(move |_| {
                            sum.fetch_add(x, Ordering::Relaxed);
                        });
                    }
                });
            });
        }
    });
    assert_eq!(sum.load(Ordering::Relaxed), 160);
}
