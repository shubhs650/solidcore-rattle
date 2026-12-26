// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::context` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::context::*;
pub(crate) use ::solidcore_geom::geom::context::*;

use std::sync::{
    atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    Arc, Mutex,
};

use crate::error::{Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::object;
use crate::geom::tol;
use crate::kernel::Kernel;

/// Methods of [`Context`] that need more than its own crate has.
pub trait ContextInGeometry6: Sized {
    #[must_use]
    fn this_model_size_estimate(&self, k: &Kernel) -> f64;
}

impl ContextInGeometry6 for Context {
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
