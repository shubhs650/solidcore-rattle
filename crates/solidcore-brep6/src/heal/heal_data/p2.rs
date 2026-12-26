// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::heal_data::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::heal::heal_data::p2::*;
pub(crate) use ::solidcore_brep5::heal::heal_data::p2::*;
use crate::methods::*;

use crate::error::heal::HealFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::hash_table::{
    gap_histogram_index, FindPairsOptions, ObjsInVoxels, GAP_HISTOGRAM_BUCKETS,
};
use crate::geom::tol::{
    brep_calc_face_zone_tol_3d, brep_calc_vertex_zone_tol_3d, brep_model_size_estimate,
    brep_size_calc_gap_zone_tol_3d, brep_size_zone_tol_3d, calc_gap_zone_tol,
    context_model_size_estimate, gap_gain, set_brep_model_size_estimate,
    size_estimate_to_zone_tol_3d, zone_tol3d, LARGE_SMALL_SIZE_RATIO, USE_DEFAULT,
};
use crate::heal::face_props::{
    FaceProps, HealerOpType, LoopObject, MixedLinkType, PropStage, Tri, TriedLinkType,
};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{BIG_DOUBLE, EFF_ZERO, UNDEF_DOUBLE};
use crate::topology::brep::validation::{vertex_ball_reaches, GROWTH_PAST_RATIO};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2;
use crate::topology::trimming_tools::edge_uv_extremes;
use crate::topology::{
    edge, loopuse, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, LoopId, RegionId, ShellId,
    VertexId, VertexuseId,
};
use crate::EntityRef;

/// Methods of [`HealData`] that need more than its own crate has.
pub trait HealDataInBrep6Part2<O: LoopObject + 'static>: Sized {
    fn cache_face_props_gaps(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        this_healer_op: HealerOpType,
    ) -> Result<bool>;
}

impl<O: LoopObject + 'static> HealDataInBrep6Part2<O> for HealData<O> {
    /// `Cache_FaceProps_Gaps`: sets the gap stage of the (new) target face props that
    /// do not have it and lists their tolerance problems. Returns whether new problems
    /// were found.
    ///
    /// # Errors
    ///
    /// As [`HealData::cache_edge_props`].
    fn cache_face_props_gaps(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        this_healer_op: HealerOpType,
    ) -> Result<bool> {
        let _ = this_healer_op;
        let mut new_probs = false;

        // no work - no Faces or no new Faces
        if self.tgt_face_props.is_empty() || self.tgt_face_props.len() == self.old_face_cnt {
            return Ok(new_probs);
        }

        // for every FaceProp obj
        let mut ii = self.old_face_cnt;
        while ii < self.tgt_face_props.len() {
            let id = tgt(&self.tgt_face_props, ii)?;

            // set FaceProps_Stage1
            let e = self.face_props.props(id)?;
            if !e.props.has_props(PropStage::Gaps, e.props.face) {
                let face = tgt(&self.tgt_faces, ii)?;
                let done = self.done_heal_op;
                let e = self.face_props.props_mut(id)?;
                ignore_status(
                    e.props
                        .set_props(k, b, PropStage::Gaps, face, ii as u64, done),
                )?;
            }
            let p = &self.face_props.props(id)?.props;
            let (small, large) = (p.bad_small_zone_tol_3d, p.bad_large_zone_tol_3d);

            // m_sBadFaceProps_SmallZoneTol3d
            if small == Tri::True {
                self.bad_face_props_small_zone_tol_3d
                    .add(&mut self.face_props, id, true)?;
                new_probs = true;
            }

            // m_sBadFaceProps_LargeZoneTol3d
            if large == Tri::True {
                self.bad_face_props_large_zone_tol_3d
                    .add(&mut self.face_props, id, true)?;
                new_probs = true;
            }
            ii += 1;
        }
        Ok(new_probs)
    }
}
