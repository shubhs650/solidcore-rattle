// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid::seams` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::seams::*;
pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::seams::*;

use crate::curve::curve::Curve;
use crate::error::Result;
use crate::geom::assert_array::{AssertArray, ObjectKey};
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::query::brep::BrepFaceServices;
use crate::topology::brep_cache::CacheObject;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopuseId, ShellId, VertexId};

/// `pInnerShell->IsInnerShellOf(pOuterShell)` (`== TRUE`). Brep test 12, evaluated only
/// for the inner shells of a region other than the infinite one.
pub fn is_inner_shell_of(
    k: &mut Kernel,
    b: &mut Brep,
    inner: ShellId,
    outer: ShellId,
) -> Result<bool> {
    use crate::topology::shell;
    shell::is_inner_shell_of(k, b, inner, Some(outer)).map(|r| r == shell::SM_TRUE)
}
