// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `form_pipe` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::form_pipe::*;
pub use ::solidcore_ops6::form_pipe::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::form_cage::{record_cage, CageGeometry};
use solidcore::form_pipe as kernel;
use solidcore_convert::{record_vec3, vec3};
use solidcore_record::Vec3;

pub use kernel::{JOIN_TOLERANCE, MAX_PATHS, MAX_PATH_SAMPLES};

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn junction_branch_limit_has_its_own_refusal_reason() {
        assert!(matches!(
            clearance(&[([Vec3::ZERO, Vec3::X], 1.0); 7]),
            Err(solidcore::SolidError::InvalidInput {
                reason: "pipe junction supports at most six branches",
                ..
            })
        ));
    }
}
