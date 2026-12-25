// SPDX-License-Identifier: Apache-2.0
//! The part of the crate rayon's interface that solidcore uses, on the standard library's scoped threads.
//!
//! rayon keeps its threads for the life of the process, and hands them closures that borrow from the
//! caller. That takes unsafe code, and this crate has none: a pool is a limit on how many threads its scopes
//! and maps run at a time, and each of them starts its own. A task that finds the pool full runs on the
//! thread that opened the scope, once that thread has done its own part, as in rayon.
//!
//! The answers are the same, since solidcore takes them in the order of the items. A start takes tens
//! of microseconds, which rayon doesn't spend. A panic inside `install` goes on with a text of this crate's.

use std::cell::RefCell;
use std::fmt;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError, Weak};

pub mod prelude;

type Name = Box<dyn Fn(usize) -> String + Send + Sync>;
type Start = Box<dyn Fn(usize) + Send + Sync>;

struct Shared {
    threads: usize,
    stack: Option<usize>,
    name: Option<Name>,
    start: Option<Start>,
    /// How many threads run now.
    running: AtomicUsize,
}

std::thread_local! {
    /// The pool that this thread belongs to, and its number there. The thread's `Member` keeps the pool. This
    /// doesn't, since a thread local's drop has to be proved to end, and a pool holds closures.
    static CURRENT: RefCell<Option<(Weak<Shared>, usize)>> = const { RefCell::new(None) };
}

/// The number of this thread in its pool, or `None` outside of any.
pub fn current_thread_index() -> Option<usize> {
    CURRENT.with(|current| current.borrow().as_ref().map(|(_, index)| *index))
}

/// How many threads this thread's pool has. Outside of any it is as many as the machine offers.
pub fn current_num_threads() -> usize {
    match current() {
        Some(shared) => shared.threads,
        None => available(),
    }
}

fn current() -> Option<Arc<Shared>> {
    CURRENT.with(|current| current.borrow().as_ref().and_then(|(shared, _)| shared.upgrade()))
}

fn available() -> usize {
    std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get)
}

impl Shared {
    /// Counts one more running thread, unless the pool is full, and gives its number.
    fn enter(&self) -> Option<usize> {
        self.running
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |running| {
                (running < self.threads).then_some(running + 1)
            })
            .ok()
    }

    fn builder(&self, index: usize) -> std::thread::Builder {
        let mut builder = std::thread::Builder::new();
        if let Some(stack) = self.stack {
            builder = builder.stack_size(stack);
        }
        if let Some(name) = &self.name {
            builder = builder.name(name(index));
        }
        builder
    }
}

/// A thread's place in its pool, which it leaves when this is dropped.
struct Member(Arc<Shared>);

impl Member {
    fn join(shared: Arc<Shared>, index: usize) -> Member {
        CURRENT.with(|current| *current.borrow_mut() = Some((Arc::downgrade(&shared), index)));
        if let Some(start) = &shared.start {
            start(index);
        }
        Member(shared)
    }
}

impl Drop for Member {
    fn drop(&mut self) {
        self.0.running.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Why a pool can't be built. It never happens here.
#[derive(Debug)]
pub struct ThreadPoolBuildError(());

impl fmt::Display for ThreadPoolBuildError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("the thread pool could not be built")
    }
}

impl std::error::Error for ThreadPoolBuildError {}

#[derive(Default)]
pub struct ThreadPoolBuilder {
    threads: usize,
    stack: Option<usize>,
    name: Option<Name>,
    start: Option<Start>,
}

impl ThreadPoolBuilder {
    pub fn new() -> ThreadPoolBuilder {
        ThreadPoolBuilder::default()
    }

    /// How many threads the pool has. 0 stands for as many as the machine offers.
    pub fn num_threads(self, threads: usize) -> ThreadPoolBuilder {
        ThreadPoolBuilder { threads, ..self }
    }

    pub fn stack_size(self, bytes: usize) -> ThreadPoolBuilder {
        ThreadPoolBuilder { stack: Some(bytes), ..self }
    }

    pub fn thread_name<F: Fn(usize) -> String + Send + Sync + 'static>(self, name: F) -> ThreadPoolBuilder {
        ThreadPoolBuilder { name: Some(Box::new(name)), ..self }
    }

    /// What each thread runs first.
    pub fn start_handler<F: Fn(usize) + Send + Sync + 'static>(self, start: F) -> ThreadPoolBuilder {
        ThreadPoolBuilder { start: Some(Box::new(start)), ..self }
    }

    pub fn build(self) -> Result<ThreadPool, ThreadPoolBuildError> {
        let ThreadPoolBuilder { threads, stack, name, start } = self;
        let threads = if threads == 0 { available() } else { threads };
        let shared = Shared { threads, stack, name, start, running: AtomicUsize::new(0) };
        Ok(ThreadPool { shared: Arc::new(shared) })
    }
}

pub struct ThreadPool {
    shared: Arc<Shared>,
}

impl fmt::Debug for ThreadPool {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ThreadPool").field("num_threads", &self.shared.threads).finish()
    }
}

type Task<'scope, 'env> = Box<dyn FnOnce(&Scope<'scope, 'env>) + Send + 'scope>;

/// Where tasks are spawned that may borrow what outlives the scope.
pub struct Scope<'scope, 'env: 'scope> {
    threads: &'scope std::thread::Scope<'scope, 'env>,
    shared: Arc<Shared>,
    /// Tasks that found the pool full.
    waiting: Arc<Mutex<Vec<Task<'scope, 'env>>>>,
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

impl<'scope, 'env> Scope<'scope, 'env> {
    fn another(&self) -> Scope<'scope, 'env> {
        Scope { threads: self.threads, shared: Arc::clone(&self.shared), waiting: Arc::clone(&self.waiting) }
    }

    pub fn spawn<F: FnOnce(&Scope<'scope, 'env>) + Send + 'scope>(&self, task: F) {
        let task: Task<'scope, 'env> = Box::new(task);
        let Some(index) = self.shared.enter() else {
            lock(&self.waiting).push(task);
            return;
        };
        // The task is taken out by the thread. If none can start, it is still here.
        let slot = Arc::new(Mutex::new(Some(task)));
        let scope = self.another();
        let taken = Arc::clone(&slot);
        let started = self.shared.builder(index).spawn_scoped(self.threads, move || {
            let member = Member::join(Arc::clone(&scope.shared), index);
            let task = lock(&taken).take();
            if let Some(task) = task {
                task(&scope);
            }
            // The task may have spawned others that found the pool full, after the thread that opened the
            // scope last looked. Whoever leaves a task waiting looks again before it ends.
            scope.run_waiting();
            drop(member);
        });
        if started.is_err() {
            self.shared.running.fetch_sub(1, Ordering::AcqRel);
            if let Some(task) = lock(&slot).take() {
                lock(&self.waiting).push(task);
            }
        }
    }

    fn run_waiting(&self) {
        loop {
            let task = lock(&self.waiting).pop();
            match task {
                Some(task) => task(self),
                None => break,
            }
        }
    }
}

impl ThreadPool {
    pub fn current_num_threads(&self) -> usize {
        self.shared.threads
    }

    /// Runs `body` on this thread, and waits for the tasks that it spawns.
    pub fn in_place_scope<'env, F, R>(&self, body: F) -> R
    where
        F: for<'scope> FnOnce(&Scope<'scope, 'env>) -> R,
    {
        std::thread::scope(|threads| {
            let shared = Arc::clone(&self.shared);
            let scope = Scope { threads, shared, waiting: Arc::new(Mutex::new(Vec::new())) };
            let result = body(&scope);
            scope.run_waiting();
            result
        })
    }

    /// Runs `body` on a thread of the pool.
    pub fn install<F: FnOnce() -> R + Send, R: Send>(&self, body: F) -> R {
        // It counts as a thread of the pool, even beyond the limit: rayon would wait for one.
        let index = self.shared.running.fetch_add(1, Ordering::AcqRel);
        let shared = Arc::clone(&self.shared);
        std::thread::scope(|threads| {
            let started = self.shared.builder(index).spawn_scoped(threads, move || {
                let _member = Member::join(shared, index);
                body()
            });
            match started.map(std::thread::ScopedJoinHandle::join) {
                Ok(Ok(result)) => result,
                Ok(Err(_)) => panic!("a thread of the pool panicked"),
                Err(error) => panic!("no thread could be started: {error}"),
            }
        })
    }
}
