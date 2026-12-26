// SPDX-License-Identifier: Apache-2.0
//! What solidcore relies on in a thread pool. These use only what the real rayon has too.

use rayon::prelude::*;
use rayon::{ThreadPool, ThreadPoolBuilder, current_num_threads, current_thread_index};
use std::cell::Cell;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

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

fn pool(threads: usize) -> ThreadPool {
    ThreadPoolBuilder::new().num_threads(threads).build().unwrap()
}

#[test]
fn a_scope_waits_for_each_task_and_runs_it_once() {
    let pool = pool(3);
    for round in 0..200u32 {
        let counts: Vec<AtomicU32> = (0..20).map(|_| AtomicU32::new(0)).collect();
        let answer = pool.in_place_scope(|scope| {
            for count in &counts {
                scope.spawn(move |_| {
                    count.fetch_add(1, Ordering::Relaxed);
                });
            }
            round
        });
        assert_eq!(answer, round);
        assert!(counts.iter().all(|count| count.load(Ordering::Relaxed) == 1));
    }
}

#[test]
fn a_task_may_write_what_the_caller_lends_it() {
    let pool = pool(2);
    let mut squares = [0u64; 50];
    pool.in_place_scope(|scope| {
        for (n, square) in (0u64..).zip(&mut squares) {
            scope.spawn(move |_| *square = n * n);
        }
    });
    assert!((0u64..).zip(squares).all(|(n, square)| square == n * n));
}

#[test]
fn scopes_within_tasks_end_though_every_thread_is_busy() {
    let pool = pool(2);
    let total = AtomicUsize::new(0);
    let (pool, total) = (&pool, &total);
    pool.in_place_scope(|outer| {
        for _ in 0..8 {
            outer.spawn(move |_| {
                pool.in_place_scope(|inner| {
                    for _ in 0..8 {
                        inner.spawn(move |_| {
                            pool.in_place_scope(|last| {
                                last.spawn(move |_| {
                                    total.fetch_add(1, Ordering::Relaxed);
                                });
                            });
                        });
                    }
                });
            });
        }
    });
    assert_eq!(total.load(Ordering::Relaxed), 64);
}

#[test]
fn install_runs_on_a_thread_of_the_pool() {
    let pool = pool(3);
    assert_eq!(current_thread_index(), None);
    let text = String::from("borrowed");
    let (index, threads, length) =
        pool.install(|| (current_thread_index(), current_num_threads(), text.len()));
    assert!(index.is_some_and(|index| index < 3));
    assert_eq!((threads, length), (3, 8));
    // Within itself it goes on, on the same thread.
    let same = pool.install(|| current_thread_index() == pool.install(current_thread_index));
    assert!(same);
}

#[test]
fn a_map_keeps_the_order_and_may_hold_another() {
    let items: Vec<u32> = (0..500).collect();
    let expected: Vec<u32> = items.iter().map(|it| it * 3).collect();
    let one = |it: &u32| {
        let parts: Vec<u32> = [*it; 3].par_iter().map(|part| *part).collect();
        parts.iter().sum()
    };
    let within: Vec<u32> = pool(4).install(|| items.par_iter().map(one).collect());
    assert_eq!(within, expected);
    let outside: Vec<u32> = items.par_iter().map(one).collect();
    assert_eq!(outside, expected);
}

#[test]
fn callers_on_several_threads_share_a_pool() {
    let pool = pool(2);
    let sums = Mutex::new(Vec::new());
    std::thread::scope(|threads| {
        for start in 0..4u32 {
            let (pool, sums) = (&pool, &sums);
            threads.spawn(move || {
                for _ in 0..50 {
                    let items: Vec<u32> = (start..start + 40).collect();
                    let doubled: Vec<u32> = pool.install(|| items.par_iter().map(|it| it * 2).collect());
                    sums.lock().unwrap().push((start, doubled.iter().sum::<u32>()));
                }
            });
        }
    });
    let sums = sums.into_inner().unwrap();
    assert_eq!(sums.len(), 200);
    assert!(sums.iter().all(|(start, sum)| *sum == 80 * start + 1560));
}

#[test]
fn each_thread_starts_with_the_handler_and_has_its_name() {
    std::thread_local! {
        static STARTED: std::cell::Cell<usize> = const { std::cell::Cell::new(usize::MAX) };
    }
    let pool = ThreadPoolBuilder::new()
        .num_threads(2)
        .stack_size(1 << 20)
        .thread_name(|index| format!("worker-{index}"))
        .start_handler(|index| STARTED.with(|started| started.set(index)))
        .build()
        .unwrap();
    for _ in 0..20 {
        let (index, started, name) = pool.install(|| {
            (current_thread_index(), STARTED.with(std::cell::Cell::get), std::thread::current().name().map(str::to_owned))
        });
        assert_eq!(index, Some(started));
        assert_eq!(name, Some(format!("worker-{started}")));
    }
    assert_eq!(STARTED.with(std::cell::Cell::get), usize::MAX);
}
