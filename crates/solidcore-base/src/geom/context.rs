// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::context` has in this crate, besides all that the crates below have under this name.


use std::sync::{
    atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    Arc, Mutex,
};

use crate::error::{Result, SolidError};
use crate::geom::tol;

/// One operation-owned optional metadata allowance. All query copies share it.
/// Canonical units are architecture-independent; exhaustion is permanently unknown.
#[derive(Clone, Debug)]
pub struct ProofWork {
    state: Arc<ProofWorkState>,
}

#[derive(Debug)]
pub struct ProofWorkState {
    remaining: AtomicUsize,
    disabled: AtomicBool,
    limit: usize,
}

impl ProofWork {
    /// Creates the existing observer allowance, including its fixed owner storage.
    pub fn new(limit: usize) -> Self {
        const OWNER_WORK: usize = 64;
        Self {
            state: Arc::new(ProofWorkState {
                remaining: AtomicUsize::new(limit.saturating_sub(OWNER_WORK)),
                disabled: AtomicBool::new(limit < OWNER_WORK),
                limit,
            }),
        }
    }

    /// Debits checked canonical work before optional computation or allocation.
    pub fn charge(&self, amount: Option<u64>) -> bool {
        let Some(amount) = amount.and_then(|n| usize::try_from(n).ok()) else {
            self.disable();
            return false;
        };
        if self.is_disabled() {
            return false;
        }
        // As in geometry_key: preserve MSRV 1.85 while 1.99 renames this API.
        #[allow(deprecated, reason = "try_update is newer than 1.85 (#14360)")]
        let charged =
            self.state
                .remaining
                .fetch_update(Ordering::Relaxed, Ordering::Relaxed, |left| {
                    left.checked_sub(amount)
                });
        if charged.is_ok() {
            return !self.is_disabled();
        }
        self.disable();
        false
    }

    /// Stops only the optional proof; it never changes a geometry operation.
    pub fn disable(&self) {
        self.state.disabled.store(true, Ordering::Relaxed);
        self.state.remaining.store(0, Ordering::Relaxed);
    }

    /// Whether a prior decline permanently discarded this operation's evidence.
    pub fn is_disabled(&self) -> bool {
        self.state.disabled.load(Ordering::Relaxed)
    }

    /// Retains the existing opaque certificate-owner equality.
    pub fn same_operation(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.state, &other.state)
    }

    /// The real optional allowance is spent; caught only at its query boundary.
    pub fn stopped(&self, operation: &'static str) -> SolidError {
        let remaining = self.state.remaining.load(Ordering::Relaxed);
        SolidError::OutOfFuel {
            operation,
            spent: self.state.limit.saturating_sub(remaining) as u64,
            limit: self.state.limit as u64,
        }
    }
}
