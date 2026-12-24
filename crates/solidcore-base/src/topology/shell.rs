// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::shell` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceuseId;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

// ---- SmShell::IsInnerShellOf ------------------------------------------------------------

/// `FALSE` of an `SmBoolean`.
pub use crate::error::SM_FALSE;
/// `TRUE` of an `SmBoolean`.
pub use crate::error::SM_TRUE;
/// `UNSURE` (`2`) of an `SmBoolean`.
pub use crate::error::SM_UNSURE;
