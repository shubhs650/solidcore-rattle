// SPDX-License-Identifier: Apache-2.0
//! The pool in Rattle, whose threads stay for as long as it does.
//!
//! Tasks wait in one queue for a free thread. Whoever gave a task takes it back if no thread has come for it by the time that it has done
//! its own part, and runs it itself. So nobody waits for a task that hasn't begun, and calls within calls can't lock each other out.
//! Only `install` waits for a free thread, since its caller's stack may be too small for the work.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::fmt;
use std::lang::rust::native::thread::{self as native, Deferred};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError, Weak};

pub mod prelude;

type Name = Box<dyn Fn(usize) -> String + Send + Sync>;
type Start = Box<dyn Fn(usize) + Send + Sync>;

struct Queue {
    tasks: VecDeque<(u64, Deferred)>,
    /// The number of the next task.
    next: u64,
    /// The threads end once this is set and no task is left.
    closed: bool,
}

struct Shared {
    threads: usize,
    queue: Mutex<Queue>,
    /// Tells of a new task, and of the end.
    changed: Condvar,
}

std::thread_local! {
    /// The pool that this thread belongs to, and its number there. The thread itself keeps the pool. This doesn't, since a
    /// thread local's drop has to be proved to end, and a pool holds closures.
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

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

impl Shared {
    fn new(threads: usize) -> Shared {
        let queue = Queue { tasks: VecDeque::new(), next: 0, closed: false };
        Shared { threads, queue: Mutex::new(queue), changed: Condvar::new() }
    }

    /// Queues a task and wakes a thread for it. The number is for [`Shared::take_back`].
    fn give(&self, task: Deferred) -> u64 {
        let mut queue = lock(&self.queue);
        let number = queue.next;
        queue.next = number.wrapping_add(1);
        queue.tasks.push_back((number, task));
        drop(queue);
        self.changed.notify_one();
        number
    }

    /// The task with this number, if no thread has come for it.
    fn take_back(&self, number: u64) -> Option<Deferred> {
        let mut queue = lock(&self.queue);
        let at = queue.tasks.iter().position(|(it, _)| *it == number)?;
        queue.tasks.remove(at).map(|(_, task)| task)
    }

    /// The next task, for which it waits, or `None` at the pool's end.
    fn next(&self) -> Option<Deferred> {
        let mut queue = lock(&self.queue);
        loop {
            if let Some((_, task)) = queue.tasks.pop_front() {
                return Some(task);
            }
            if queue.closed {
                return None;
            }
            queue = self.changed.wait(queue).unwrap_or_else(PoisonError::into_inner);
        }
    }

    fn close(&self) {
        lock(&self.queue).closed = true;
        self.changed.notify_all();
    }

    /// All that a thread of the pool does.
    fn serve(self: &Arc<Shared>, index: usize, start: Option<&Start>) {
        CURRENT.with(|current| *current.borrow_mut() = Some((Arc::downgrade(self), index)));
        if let Some(start) = start {
            start(index);
        }
        while let Some(task) = self.next() {
            task.run();
        }
    }
}

/// Why a pool can't be built: Linux refuses a thread.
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
        // Dropping it on the way out ends the threads that have started.
        let pool = ThreadPool { shared: Arc::new(Shared::new(threads)) };
        let start = Arc::new(start);
        for index in 0..threads {
            let mut builder = std::thread::Builder::new();
            if let Some(stack) = stack {
                builder = builder.stack_size(stack);
            }
            if let Some(name) = &name {
                builder = builder.name(name(index));
            }
            let (shared, start) = (Arc::clone(&pool.shared), Arc::clone(&start));
            let started = builder.spawn(move || shared.serve(index, (*start).as_ref()));
            if started.is_err() {
                return Err(ThreadPoolBuildError(()));
            }
        }
        Ok(pool)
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

/// The threads end in their own time.
impl Drop for ThreadPool {
    fn drop(&mut self) {
        self.shared.close();
    }
}

/// Where tasks are spawned that may borrow what outlives the scope.
pub struct Scope<'scope, 'env> {
    threads: &'scope native::Scope<'env>,
    shared: &'scope Shared,
    /// The numbers of the tasks given.
    given: RefCell<Vec<u64>>,
}

type Later<'env> = Box<dyn FnOnce(&Task<'env>) + Send + 'env>;

/// What a task gets, which may spawn others. They run after it on its own thread, as the library's scope is
/// closed to them. rayon would share them out, but solidcore's tasks spawn none.
pub struct Task<'env> {
    later: RefCell<Vec<Later<'env>>>,
}

impl<'env> Task<'env> {
    pub fn spawn<F: FnOnce(&Task<'env>) + Send + 'env>(&self, task: F) {
        self.later.borrow_mut().push(Box::new(task));
    }

    fn run<F: FnOnce(&Task<'env>)>(first: F) {
        let task = Task { later: RefCell::new(Vec::new()) };
        first(&task);
        loop {
            let next = task.later.borrow_mut().pop();
            match next {
                Some(next) => next(&task),
                None => break,
            }
        }
    }
}

impl<'env> Scope<'_, 'env> {
    pub fn spawn<F: FnOnce(&Task<'env>) + Send + 'env>(&self, task: F) {
        // It is always `Ok`, since running out of memory ends the process.
        if let Ok(task) = self.threads.defer(move || Task::run(task)) {
            let number = self.shared.give(task);
            self.given.borrow_mut().push(number);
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
        native::scope(|threads| {
            let scope = Scope { threads, shared: &self.shared, given: RefCell::new(Vec::new()) };
            let result = body(&scope);
            for number in scope.given.into_inner() {
                if let Some(task) = self.shared.take_back(number) {
                    task.run();
                }
            }
            result
        })
    }

    /// Runs `body` on a thread of the pool.
    pub fn install<F: FnOnce() -> R + Send, R: Send>(&self, body: F) -> R {
        if current().is_some_and(|mine| Arc::ptr_eq(&mine, &self.shared)) {
            return body();
        }
        let mut result = None;
        native::scope(|threads| {
            let slot = &mut result;
            if let Ok(task) = threads.defer(move || *slot = Some(body())) {
                self.shared.give(task);
            }
        });
        result.expect("the scope waits for its task")
    }
}
