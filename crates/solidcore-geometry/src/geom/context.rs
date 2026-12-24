// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::context` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::context::*;
use crate::methods::*;

use std::sync::{
    atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    Arc, Mutex,
};

use crate::error::{Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::object;
use crate::geom::tol;
use crate::kernel::Kernel;

/// Restores only the optional relay after all inner notification leases restore.
pub struct MetadataRelayScope<'a> {
    kernel: &'a mut Kernel,
    previous: Option<MetadataRelay>,
    relay: MetadataRelay,
    committed: bool,
}

impl Drop for MetadataRelayScope<'_> {
    fn drop(&mut self) {
        if !self.committed {
            self.relay.disable();
        }
        self.kernel.context.metadata_relay = self.previous.take();
    }
}

/// Return the callbacks and identity domain even when the caller unwinds.
pub struct NotificationScope<'a> {
    kernel: &'a mut Kernel,
    notifications: Context,
}
impl Drop for NotificationScope<'_> {
    fn drop(&mut self) {
        self.kernel
            .context
            .install_lease(self.notifications.take_lease());
    }
}

/// Lend the callbacks back to the stand-in even when the caller unwinds
/// ([`Context::with_lease_returned`]).
pub struct ReturnedLease<'a> {
    kernel: &'a mut Kernel,
    lent: &'a mut Context,
}
impl Drop for ReturnedLease<'_> {
    fn drop(&mut self) {
        let lease = self.kernel.context.take_lease();
        self.kernel.context.identities.lent = true;
        self.lent.install_lease(lease);
    }
}

/// Methods of [`Context`] that need more than its own crate has.
pub trait ContextInGeometry: Sized {
    fn with_notification_context<T>(
        k: &mut Kernel,
        action: impl FnOnce(&mut Kernel, &mut Context) -> T,
    ) -> Result<T>;
    fn with_lent_notifications<T>(
        k: &mut Kernel,
        notifications: Self,
        action: impl FnOnce(&mut Kernel, &mut Self) -> T,
    ) -> Result<T>;
    fn with_lease_returned<T>(
        k: &mut Kernel,
        lent: Option<&mut Self>,
        action: impl FnOnce(&mut Kernel) -> T,
    ) -> T;
    fn with_metadata_relay<T>(
        k: &mut Kernel,
        relay: Option<MetadataRelay>,
        edit: impl FnOnce(&mut Kernel) -> Result<T>,
    ) -> Result<T>;
    fn with_committed_notifications<T>(
        k: &mut Kernel,
        edit: impl FnOnce(&mut Kernel) -> Result<T>,
    ) -> Result<T>;
    #[must_use]
    fn this_model_size_estimate(&self, k: &Kernel) -> f64;
}

impl ContextInGeometry for Context {
    /// Borrow notification callbacks alongside the live kernel without moving
    /// the kernel's traversal marks or tolerances. Notification APIs use mutable
    /// Context while geometry APIs borrow Kernel; both refer to one upstream
    /// context. The callbacks travel with their identity domain
    /// ([`Context::lend_notify`]), and are restored on returned errors and unwinding callbacks as well.
    /// The snapshot `Context` is read-only apart from its callbacks: mark, mark-lock
    /// and doing-Boolean changes the action makes to it are dropped on return.
    ///
    /// # Errors
    ///
    /// `InvalidInput`, before anything moves, when they are already lent (a nested
    /// lend would notify nobody, in another domain).
    fn with_notification_context<T>(
        k: &mut Kernel,
        action: impl FnOnce(&mut Kernel, &mut Context) -> T,
    ) -> Result<T> {
        Self::with_lent_notifications(k, k.context.metadata_copy(), action)
    }

    /// Lend the callbacks to the given stand-in, returning them on unwind as well.
    fn with_lent_notifications<T>(
        k: &mut Kernel,
        mut notifications: Self,
        action: impl FnOnce(&mut Kernel, &mut Self) -> T,
    ) -> Result<T> {
        notifications.install_lease(k.context.lend_notify()?);
        let mut scope = NotificationScope {
            kernel: k,
            notifications,
        };
        Ok(action(scope.kernel, &mut scope.notifications))
    }

    /// Gives the callbacks and identity domain `lent` holds (the stand-in of
    /// [`Context::with_notification_context`]) back to the kernel context for
    /// `action`, and lends them to `lent` again afterwards, also when `action`
    /// unwinds: upstream has one context, so an edit nested in the lend notifies
    /// and names through it like any other. With no stand-in, or a kernel context
    /// that is not lent, `action` runs as is.
    fn with_lease_returned<T>(
        k: &mut Kernel,
        lent: Option<&mut Self>,
        action: impl FnOnce(&mut Kernel) -> T,
    ) -> T {
        let Some(lent) = lent.filter(|_| k.context.identities.lent) else {
            return action(k);
        };
        k.context.install_lease(lent.take_lease());
        let scope = ReturnedLease { kernel: k, lent };
        action(scope.kernel)
    }

    /// The actual planar operation borrows this metadata stream, not callbacks.
    fn with_metadata_relay<T>(
        k: &mut Kernel,
        relay: Option<MetadataRelay>,
        edit: impl FnOnce(&mut Kernel) -> Result<T>,
    ) -> Result<T> {
        let Some(relay) = relay else {
            return edit(k);
        };
        if k.context
            .metadata_relay
            .as_ref()
            .is_some_and(|old| !old.same_stream(&relay))
        {
            // A different nested observer cannot replace the outer operation.
            if k.context
                .metadata_relay
                .as_ref()
                .is_some_and(|old| old.work.same_operation(&relay.work))
            {
                // Reject only this stream: the outer stream owns the same fuel.
                relay.reject();
            } else {
                relay.disable();
            }
            return edit(k);
        }
        let previous = k.context.metadata_relay.replace(relay.clone());
        let mut scope = MetadataRelayScope {
            kernel: k,
            previous,
            relay,
            committed: false,
        };
        let result = edit(scope.kernel);
        scope.committed = result.is_ok();
        result
    }

    /// Run an atomic edit with its usual identity domain, topology records and attributes.
    /// Publish its observer calls in order only after it commits. A refused or unwound
    /// edit discards its calls and returns the enclosing notification scope, if any.
    fn with_committed_notifications<T>(
        k: &mut Kernel,
        edit: impl FnOnce(&mut Kernel) -> Result<T>,
    ) -> Result<T> {
        use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
        let checkpoint = k
            .context
            .metadata_relay
            .clone()
            .map(MetadataCheckpoint::new);
        if k.context.user_notify_callback.is_none() && k.context.sys_notify_callback.is_none() {
            let result = edit(k);
            if result.is_ok() {
                if let Some(checkpoint) = checkpoint {
                    checkpoint.commit();
                }
            }
            return result;
        }
        let outer = k.context.pending_notifications.replace(Vec::new());
        let outcome = catch_unwind(AssertUnwindSafe(|| edit(k)));
        let events = std::mem::replace(&mut k.context.pending_notifications, outer);
        let value = match outcome {
            Ok(result) => result?,
            Err(panic) => resume_unwind(panic),
        };
        for event in events.into_iter().flatten() {
            k.context.deliver_observers(event);
        }
        if let Some(checkpoint) = checkpoint {
            checkpoint.commit();
        }
        Ok(value)
    }

    /// The context's model size estimate, or the system one when it is
    /// [`tol::USE_DEFAULT`] (`GetThisModelSizeEstimate`).
    #[must_use]
    fn this_model_size_estimate(&self, k: &Kernel) -> f64 {
        if self.model_size_estimate == tol::USE_DEFAULT {
            tol::model_size_estimate(k)
        } else {
            self.model_size_estimate
        }
    }
}

/// Runs `f` with a mark of the kernel's context claimed and locked, then releases it:
/// the scoped `{ SmNewMarkAndLock sMarkLock(pContext, mask); ... }` idiom.
pub fn with_mark_lock<R>(
    k: &mut Kernel,
    mask: i32,
    f: impl FnOnce(&mut Kernel, MarkType) -> R,
) -> Result<R> {
    let mut lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, mask)?;
    let r = f(k, lock.mark_type());
    lock.release(std::slice::from_mut(&mut k.context))?;
    Ok(r)
}
