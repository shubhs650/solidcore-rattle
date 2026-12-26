// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mesh_fit` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::mesh_reconstruction::{
    reconstruct_with_diagnostics, ReconstructionError, MAX_TRIANGLES,
};
pub(crate) use solidcore::mesh_reconstruction::{ReconstructionKind, FACE_ORDER_VERSION};
use solidcore::SolidError;
use solidcore_convert::vec3;
use solidcore_record::{brep::Brep, Vec3};
pub use crate::faceted_exchange::repair::RepairReport;
use crate::faceted_exchange::repair::{self, RepairError};
use crate::{Error, Result};
