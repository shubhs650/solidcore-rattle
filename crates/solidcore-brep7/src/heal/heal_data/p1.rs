// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::heal_data::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::heal::heal_data::p1::*;
pub(crate) use ::solidcore_brep6::heal::heal_data::p1::*;
use crate::methods::*;

use crate::error::heal::HealFailure;
use crate::error::{Result, SolidError};
use crate::geom::context::{MarkLock, ALL_MARKS};
use crate::heal::face_props::{HealerOpType, LoopObject, MixedLinkType, PropStage, SS_NONE};
use crate::kernel::Kernel;
use crate::math::BIG_DOUBLE;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2;
use crate::topology::face::p3 as face_p3;
use crate::topology::topology_traverser::{closure_traversal, Entity, Marks};
use crate::topology::{Brep, EdgeId, FaceId, FaceuseId, RegionId, VertexId};

use super::p2::{FacePropsId, HealData, PropsStore, EDGELEN_BUCKET_CNT, GAPSIZE_BUCKET_CNT};

/// `pBrep->HealBrep(SM_HO_ALL)` (default targets: every vertex, edge and face; no UV
/// trim curves).
fn brep_heal_brep(k: &mut Kernel, b: &mut Brep, healer_op: HealerOpType) -> Result<()> {
    crate::topology::brep::p1::heal_brep(k, b, healer_op, None, None, None, false)
}

/// `SmApiHealBrep`: runs the whole heal sequence (`SM_HO_ALL`) on `b`.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`) without a B-rep; otherwise
/// those of [`HealData::heal_brep`] (`SmBrep::HealBrep` ignores every status but `Unported`).
pub fn api_heal_brep(k: &mut Kernel, b: Option<&mut Brep>) -> Result<()> {
    let Some(b) = b else {
        return Err(SolidError::invalid_input(
            "heal::heal_data::p1::api_heal_brep",
            "no B-rep",
        ));
    };
    brep_heal_brep(k, b, HealerOpType::All)?;
    // (not upstream: the port's cached topology fields, true for the caller)
    b.refresh_cached_topology();
    Ok(())
}
