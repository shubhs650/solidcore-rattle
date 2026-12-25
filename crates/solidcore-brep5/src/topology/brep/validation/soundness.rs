// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::soundness` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeMap;

use crate::error::{EntityRef, Result};
use crate::geom::attribute::ObjectKey;
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::topology::Brep;

use super::assert_valid::BrepCheck;
use super::assert_valid::CheckLevel;
use crate::mass::enclosure::VolumeSign;

/// What [`soundness`] measured of one body.
#[derive(Debug, Clone)]
pub struct Soundness {
    /// The check at [`CheckLevel::Level2`], its geometry's owners taken as the geometry
    /// records them.
    pub check: BrepCheck,
    /// Whether the body is a manifold solid ([`crate::topology::brep::is_manifold_solid`]).
    pub manifold: bool,
    /// Its volume's sign, when it is a manifold solid ([`volume_sign`]).
    pub volume: Option<VolumeSign>,
    /// Whether the body has no face: a solid offset to nothing (#2092), which is an
    /// answer, not a defect.
    pub empty: bool,
}

impl Soundness {
    /// Whether the body is sound as the result of an operation on an input that was a
    /// manifold solid (`input_solid`) or not: the check is clean, and the body is a manifold
    /// solid whose volume is proved positive (an undecided sign is not), as it must be where
    /// the input was one; where the input was not, a body that is no manifold solid passes on
    /// its check alone (a sheet's offset is a sheet). A solid's offset that comes back as
    /// loose sheets is not sound (#13685); one that comes back with no face at all is: the
    /// solid offset to nothing (#2092), returned as an empty body by design.
    #[must_use]
    pub fn sound(&self, input_solid: bool) -> bool {
        let positive = matches!(self.volume, Some(VolumeSign::Positive(_)));
        self.check.is_valid()
            && if input_solid {
                self.empty || (self.manifold && positive)
            } else {
                !self.manifold || positive
            }
    }
}

/// What [`standing`] measured of one body: its check and whether it is a manifold solid,
/// not its volume.
#[derive(Debug, Clone)]
pub struct Standing {
    /// The check at [`CheckLevel::Level2`], its geometry's owners the identities the
    /// body's naming scheme names its entities by.
    pub check: BrepCheck,
    /// Whether the body is a manifold solid ([`crate::topology::brep::is_manifold_solid`]).
    pub manifold: bool,
}

/// Whether an operation that held a manifold solid lost it: `Some(NotManifoldSolid)` when
/// the result is no manifold solid and the input was one. An input that was no solid is not
/// blamed on the operation. The one rule of the local operation's final gate
/// (`topology::brep::local_operation`, `refuse_unsound`) and of the finished offset's and
/// shell's (`offset::offset_executive::p2`, `offset_brep` and `shell_brep`).
///
/// The input is asked only when the result is no solid, so a sound result costs no second
/// scan of the input and an input that cannot be queried does not fail a sound result.
///
/// # Errors
///
/// Those of `input`.
pub fn lost_manifold(
    result_manifold: bool,
    input: impl FnOnce() -> Result<bool>,
) -> Result<Option<crate::error::offset::Unsoundness>> {
    if result_manifold || !input()? {
        return Ok(None);
    }
    Ok(Some(crate::error::offset::Unsoundness::NotManifoldSolid))
}
