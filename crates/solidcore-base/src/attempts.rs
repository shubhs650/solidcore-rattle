// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Opt-in log of the construction paths an operation tries (feature `attempts`, off by default).
//!
//! Not upstream. An operation that tries one way of building a result and, when it fails, goes
//! on to another (a fillet's exact build before its traced sessions, the Auto-to-Mitre turn
//! ladder, the overflow retries, a chamfer's past-rim fill) marks each try with [`begin`] and
//! closes it with its outcome. With the feature on, every try is recorded: its path name, the
//! try that encloses it, how long it took, whether it built and, when it did not, why. With the
//! feature off, [`Attempt`] is an empty value and every function here compiles to nothing.
//!
//! The log only observes: nothing reads it back into an operation. It is process-wide (the
//! tries of one operation can run in several crates, above and below the kernel's own calls);
//! each thread keeps its own stack of open tries, so nesting is per thread. [`take_jsonl`]
//! returns the records as JSON Lines and starts afresh. Times come from `std::time::Instant`,
//! never on `wasm32` (where `Instant::now` panics): there the records carry no times.
//!
//! # Record format (one JSON object per line)
//!
//! ```text
//! {"id":4,"parent":2,"depth":1,"path":"ops.blend.auto_to_mitre","ms":41.2,"outcome":"failed",
//!  "reason":"TooLarge { .. }","notes":{"cutoff":"1"}}
//! ```
//!
//! `outcome` is `built` (the try gave the result), `failed` (it gave an error, `reason` its
//! debug form), `none` (it found nothing to build; `reason` says why when the caller knows) or
//! `dropped` (it was never closed: a panic or an early return past it).

/// One open try of a construction path. Close it with [`Attempt::built`], [`Attempt::failed`],
/// [`Attempt::none`] or [`Attempt::end`]; dropped open, it records `dropped`.
#[derive(Debug)]
#[must_use = "an attempt records its outcome when it is closed"]
pub struct Attempt {
    #[cfg(feature = "attempts")]
    open: Option<enabled::Open>,
}

/// Opens a try of the path `path` (by convention `<crate>.<operation>.<path>`, e.g.
/// `"ops.blend.exact_round"`), nested in the thread's innermost open try.
#[inline]
pub fn begin(path: &'static str) -> Attempt {
    #[cfg(feature = "attempts")]
    {
        Attempt {
            open: Some(enabled::open(path)),
        }
    }
    #[cfg(not(feature = "attempts"))]
    {
        let _ = path;
        Attempt {}
    }
}

/// Whether tries are recorded (the `attempts` feature is on). A caller that would compute
/// something only to note it asks this first.
#[inline]
#[must_use]
pub const fn enabled() -> bool {
    cfg!(feature = "attempts")
}

impl Attempt {
    /// Notes `key = value` on the try (a parameter of the path, a feature of the geometry).
    #[inline]
    pub fn note(&mut self, key: &'static str, value: &dyn core::fmt::Display) {
        #[cfg(feature = "attempts")]
        if let Some(o) = self.open.as_mut() {
            o.notes.push((key, value.to_string()));
        }
        #[cfg(not(feature = "attempts"))]
        let _ = (key, value);
    }

    /// The try built its result.
    #[inline]
    pub fn built(mut self) {
        #[cfg(feature = "attempts")]
        if let Some(o) = self.open.take() {
            enabled::close(o, "built", None);
        }
        #[cfg(not(feature = "attempts"))]
        let _ = &mut self;
    }

    /// The try failed with `reason`.
    #[inline]
    pub fn failed(mut self, reason: &dyn core::fmt::Debug) {
        #[cfg(feature = "attempts")]
        if let Some(o) = self.open.take() {
            enabled::close(o, "failed", Some(format!("{reason:?}")));
        }
        #[cfg(not(feature = "attempts"))]
        let _ = (&mut self, reason);
    }

    /// The try found nothing to build, for `why`.
    #[inline]
    pub fn none(mut self, why: &str) {
        #[cfg(feature = "attempts")]
        if let Some(o) = self.open.take() {
            enabled::close(o, "none", (!why.is_empty()).then(|| why.to_owned()));
        }
        #[cfg(not(feature = "attempts"))]
        let _ = (&mut self, why);
    }

    /// Closes the try by `r`: `built` on `Ok`, `failed` with the error on `Err`.
    #[inline]
    pub fn end<T, E: core::fmt::Debug>(self, r: &Result<T, E>) {
        match r {
            Ok(_) => self.built(),
            Err(e) => self.failed(e),
        }
    }

    /// Closes the try by `r`: `built` on `Ok(Some)`, `none` on `Ok(None)`, `failed` on `Err`.
    #[inline]
    pub fn end_opt<T, E: core::fmt::Debug>(self, r: &Result<Option<T>, E>) {
        match r {
            Ok(Some(_)) => self.built(),
            Ok(None) => self.none(""),
            Err(e) => self.failed(e),
        }
    }

    /// Closes the try by `r`, an outcome inside a fault: `built` on `Ok(Ok)`, `failed` with the
    /// refusal or the fault otherwise.
    #[inline]
    pub fn end_nested<T, R: core::fmt::Debug, E: core::fmt::Debug>(
        self,
        r: &Result<Result<T, R>, E>,
    ) {
        match r {
            Ok(Ok(_)) => self.built(),
            Ok(Err(refused)) => self.failed(refused),
            Err(e) => self.failed(e),
        }
    }

    /// Closes the try by `r`: `built` on `Some`, `none` on `None`.
    #[inline]
    pub fn end_some<T>(self, r: &Option<T>) {
        match r {
            Some(_) => self.built(),
            None => self.none(""),
        }
    }
}

#[cfg(feature = "attempts")]
impl Drop for Attempt {
    fn drop(&mut self) {
        if let Some(o) = self.open.take() {
            enabled::close(o, "dropped", None);
        }
    }
}

/// `f`, recorded as a try of `path`: `built` on `Ok`, `failed` on `Err`.
#[inline]
pub fn run<T, E: core::fmt::Debug>(
    path: &'static str,
    f: impl FnOnce() -> Result<T, E>,
) -> Result<T, E> {
    let a = begin(path);
    let r = f();
    a.end(&r);
    r
}

/// `f`, recorded as a try of `path`: `built` on `Ok(Some)`, `none` on `Ok(None)`, `failed` on
/// `Err`.
#[inline]
pub fn run_opt<T, E: core::fmt::Debug>(
    path: &'static str,
    f: impl FnOnce() -> Result<Option<T>, E>,
) -> Result<Option<T>, E> {
    let a = begin(path);
    let r = f();
    a.end_opt(&r);
    r
}

/// `f`, recorded as a try of `path`: `built` on `Some`, `none` on `None`.
#[inline]
pub fn run_some<T>(path: &'static str, f: impl FnOnce() -> Option<T>) -> Option<T> {
    let a = begin(path);
    let r = f();
    a.end_some(&r);
    r
}

/// `f`, recorded as a try of `path` by [`Attempt::end_nested`].
#[inline]
pub fn run_nested<T, R: core::fmt::Debug, E: core::fmt::Debug>(
    path: &'static str,
    f: impl FnOnce() -> Result<Result<T, R>, E>,
) -> Result<Result<T, R>, E> {
    let a = begin(path);
    let r = f();
    a.end_nested(&r);
    r
}

/// The tries recorded since the last call, as JSON Lines (empty without the feature), and a
/// fresh log.
#[must_use]
pub fn take_jsonl() -> String {
    #[cfg(feature = "attempts")]
    {
        enabled::take_jsonl()
    }
    #[cfg(not(feature = "attempts"))]
    {
        String::new()
    }
}
