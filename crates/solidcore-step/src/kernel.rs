// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `kernel` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_step1::kernel::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::blend::fillet_section::interval::Ivl;
use solidcore::eval as k;
use solidcore_convert as c;
use solidcore_record::Vec3;
use solidcore_record::brep::{Curve, Curve2, Frame, Surface};

pub(crate) use solidcore::eval::uv::{Starts, unwrap};

/// Counts the shells whose sign the certified enclosure decides, in test builds, so a test can
/// hold an import to the estimate alone. A count, not state: it changes no result.
#[cfg(test)]
pub mod counts {
pub use ::solidcore_step1::kernel::counts::*;

#[allow(unused_imports)]
use ::solidcore::methods::*;

    pub(crate) fn shell_signs_certified() -> usize {
        SHELL_SIGNS_CERTIFIED.with(std::cell::Cell::get)
    }
}

#[cfg(test)]
pub(crate) use counts::{count_shell_sign, shell_signs_certified};

pub mod form {
    pub use ::solidcore_step1::kernel::form::*;
    pub(crate) use solidcore::eval::form::MAX_WOUND_QUARTERS;
    pub(crate) use solidcore::eval::form::angle;
    pub(crate) use solidcore::eval::form::param;
}
