// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `error` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::error::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::error::blend::BlendFailure;
pub(crate) use solidcore::error::dome::{DomeRefusal, DomeShape};
use solidcore::surface::extend::ExtendRefusal;
use solidcore::SolidError;
use std::borrow::Cow;

pub(crate) use solidcore::error::{ErrorClass, FailureCode};
pub(crate) use solidcore::topology::brep::SolidTest;
pub(crate) use solidcore_failure::{Bound, FitMeasure};

/// The status a caller whose own error still has a status variant passes on for the kernel
/// error `e`, or `None` when it types `e` itself. This is the mapping SolidCraft's
/// `smlib::core::blend::status` does with the kernel error in hand, so the caller reads it here
/// instead of naming `SolidError::Upstream`, `sm_status` and `is_status_answer` (RFC 0024 §7.2
/// item 3, §7.3 item 4):
///
/// - an [`SolidError::Upstream`]: its code;
/// - a failure of a family that replaced a status its routine returned (a B-spline method's;
///   an intersection, primitive, mass-property, healing, geometry-utility, query, topology or
///   surface routine's; a sweep, curve or offset routine's that replaced one): its status;
/// - a failure of the Boolean engine (a `boolean::` stage) that is a status answer
///   ([`SolidError::is_status_answer`]): its status. A stage that failed because a call is not
///   ported, or because it was cancelled, is not one.
///
/// A blend failure that [`crate::blend::failure`] types gives `None`, because the caller takes
/// that first. This function goes when the status variant goes (RFC 0024 §7.4).
#[must_use]
pub fn passed_status(e: &SolidError) -> Option<i32> {
    use solidcore::error::{
        curve::CurveFailure, nurbs::NurbsFailure, offset::OffsetFailure, sweep::SweepFailure,
        SM_ERR,
    };
    if crate::blend::failure(e).is_some() {
        return None;
    }
    if let SolidError::Upstream { code, .. } = e {
        return Some(*code);
    }
    let stands_for_status = matches!(e.nurbs_failure(), Some(NurbsFailure::BSpline(_)))
        || e.intersect_failure().is_some()
        || e.primitive_failure().is_some()
        || e.mass_failure().is_some()
        || e.heal_failure().is_some()
        || e.geom_failure().is_some()
        || e.sweep_failure()
            .is_some_and(SweepFailure::replaces_upstream_status)
        || e.query_failure().is_some()
        || e.topology_failure().is_some()
        || e.curve_failure()
            .is_some_and(CurveFailure::replaces_upstream_status)
        || e.surface_failure().is_some()
        || e.offset_failure()
            .is_some_and(OffsetFailure::replaces_upstream_status);
    if stands_for_status {
        return Some(e.sm_status().unwrap_or(SM_ERR));
    }
    let boolean = matches!(e, SolidError::Failed(f) if f.operation.starts_with("boolean::"));
    if boolean && e.is_status_answer() {
        return e.sm_status();
    }
    None
}
