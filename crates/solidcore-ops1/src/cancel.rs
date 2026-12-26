// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Cooperative cancellation of ops calls (solidcore#3247).
//!
//! An application runs its work [`within`] a [`CancelToken`]; every ops call that work makes on
//! this thread runs with the token on the session's kernel, whose long loops poll it. Once the
//! token is cancelled ([`CancelToken::cancel`], from any thread), the call running stops at the
//! kernel's next check and every call after it is refused before it starts, each with
//! [`crate::Error::Cancelled`].
//!
//! What a cancelled call leaves:
//! - **Bodies as they came in.** A call that edits a body puts it back as it was
//!   ([`crate::session`]'s rollback), a call that reads one changes nothing, and a call that
//!   consumes its operands (a boolean) consumed what the application handed it, as on any error.
//! - **No result.** A call during which the token was cancelled returns `Cancelled`, even if the
//!   kernel finished first: an application never has to ask whether a result arrived in time.
//! - **A fresh kernel.** The kernel the call ran on may hold half-built caches; the session
//!   replaces it, as after a panic.
//!
//! Work that starts threads hands them [`current`] and runs each [`within`] it. Scopes nest: work
//! within one token entered within another stops when either is cancelled.
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::cell::RefCell;
use std::sync::{Arc, Weak};

pub(crate) use solidcore::kernel::CancelToken;

thread_local! {
    /// Weak, unlike upstream's: [`scoped`] keeps the token, so a thread that ends drops none.
    static CURRENT: RefCell<Option<Weak<CancelToken>>> = const { RefCell::new(None) };
}

/// The token over this thread's ops calls, as [`scoped`] keeps it.
fn over() -> Option<Arc<CancelToken>> {
    CURRENT.with(|c| c.borrow().as_ref().and_then(Weak::upgrade))
}

/// Runs `f` with `token` over the ops calls it makes on this thread. Within another token
/// already, `f` runs under one that is cancelled when either is.
pub fn within<R>(token: &CancelToken, f: impl FnOnce() -> R) -> R {
    let next = match current() {
        Some(over) => token.either(&over),
        None => token.clone(),
    };
    scoped(Some(next), f)
}

/// The token over this thread's ops calls, to hand to the threads its work starts.
#[must_use]
pub fn current() -> Option<CancelToken> {
    over().map(|c| CancelToken::clone(&c))
}

/// Whether the token over this thread's ops calls is cancelled (`false` with none).
#[must_use]
pub fn is_cancelled() -> bool {
    over().is_some_and(|c| c.is_cancelled())
}

/// Runs `f` with exactly `token` over this thread's ops calls (`None`: none), putting back the
/// one before after it, also on a panic.
fn scoped<R>(token: Option<CancelToken>, f: impl FnOnce() -> R) -> R {
    /// The token before, put back on drop.
    struct Restore(Option<Weak<CancelToken>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let previous = self.0.take();
            CURRENT.with(|c| *c.borrow_mut() = previous);
        }
    }
    let token = token.map(Arc::new);
    let _restore = Restore(CURRENT.with(|c| c.replace(token.as_ref().map(Arc::downgrade))));
    f()
}
