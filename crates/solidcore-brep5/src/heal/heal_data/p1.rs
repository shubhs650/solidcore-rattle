// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::heal_data::p1` has in this crate, besides all that the crates below have under this name.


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

pub const OP: &str = "heal::heal_data::p1";

/// Drops a failed routine ([`SolidError::is_failed_routine`]) or an NLib failure, which the
/// caller ignores; every other error propagates, among them [`SolidError::Unported`],
/// [`SolidError::InvalidInput`] (null pointers upstream dereferences) and
/// [`SolidError::NotFound`].
pub fn ignore_status(r: Result<()>) -> Result<()> {
    match r {
        Ok(()) => Ok(()),
        Err(e) if e.is_failed_routine() || e.is_nurbs_failure() => Ok(()),
        Err(e) => Err(e),
    }
}

/// `pBrep->GetVertices(sTgtVertices)`.
pub fn brep_vertices(b: &Brep) -> Result<Vec<VertexId>> {
    crate::topology::brep::p1::vertices(b, None)
}

/// `pBrep->GetEdges(sTgtEdges)`.
pub fn brep_edges(b: &Brep) -> Result<Vec<EdgeId>> {
    crate::topology::brep::p1::edges(b, None)
}

/// `pBrep->GetFaces(sTgtFaces)`.
pub fn brep_faces(b: &Brep) -> Result<Vec<FaceId>> {
    crate::topology::brep::p1::faces(b, None)
}

/// The B-rep's regions in list order from the infinite region
/// (`pBrep->GetInfiniteRegion()`, then `GetNext()` until the list wraps around):
/// the region list rotated to start at the infinite region; empty without one
/// (upstream dereferences the null pointer there).
pub fn brep_regions_from_infinite(b: &Brep) -> Result<Vec<RegionId>> {
    let Some(infinite) = b.infinite_region() else {
        return Ok(Vec::new());
    };
    let mut regions = crate::topology::brep::p1::regions(b, None)?;
    match regions.iter().position(|&r| r == infinite) {
        Some(at) => {
            regions.rotate_left(at);
            Ok(regions)
        }
        // an infinite region that is not on the region list: nothing to walk
        None => Ok(Vec::new()),
    }
}

/// `pRegion->IsVoid()` as a C++ condition (`UNSURE` is non-zero, so true).
pub fn region_is_void(b: &Brep, r: RegionId) -> Result<bool> {
    Ok(b.region(r)?.is_void() != 0)
}

/// `pRegion->SetIsVoid(bIsVoid)` (`TRUE` = 1, `FALSE` = 0).
pub fn set_region_is_void(b: &mut Brep, r: RegionId, is_void: bool) -> Result<()> {
    b.region_mut(r)?.set_is_void(i32::from(is_void));
    Ok(())
}

/// `pFace->CreateUVTrimCurves(TRUE, NULL, NULL, ..)`: makes the face's UV trim curves
/// and adjusts the edge and vertex tolerances to the measured gaps.
fn face_create_uv_trim_curves(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<()> {
    // `CreateUVTrimCurves(TRUE, NULL, NULL, ..)`: the gap statistics are not read.
    face_p3::create_uv_trim_curves(k, b, f, true, None).map(|_| ())
}

/// The optional target lists of [`HealData::heal_brep`] (`pOptVertices`,
/// `pOptEdges`, `pOptFaces`): `None` targets every vertex, edge or face of the B-rep.
#[derive(Debug, Clone, Copy, Default)]
pub struct HealBrepTargets<'a> {
    /// `pOptVertices`.
    pub vertices: Option<&'a [VertexId]>,
    /// `pOptEdges`.
    pub edges: Option<&'a [EdgeId]>,
    /// `pOptFaces`.
    pub faces: Option<&'a [FaceId]>,
}

impl<O: LoopObject + 'static> HealData<O> {
    /// `ReSet(bReSetNewObjArrays)`: frees the target props, empties the target and
    /// problem lists, zeroes the step statistics and histograms and empties the voxel
    /// model; with `reset_new_obj_arrays` (upstream's default) also empties the lists
    /// of objects the fix steps made. The voxel counts and the vertex box are kept.
    ///
    /// # Errors
    ///
    /// Those of emptying the voxel model (none for zero voxels).
    pub fn reset(&mut self, reset_new_obj_arrays: bool) -> Result<()> {
        // Free any existing *Props before clearing arrays to prevent leaks.
        self.free_targets();

        // clear all SmProbArray<SmObjType> lists: refresh prob array links, labels,
        // and sizes
        self.setup_empty_prob_arrays();

        // m_pBrep: leave pointer alone

        // largest HealerOp value passed to HealBrep for this HealData obj
        self.stop_heal_op = HealerOpType::None;
        self.done_heal_op = HealerOpType::None;
        self.recursion_count = 0;

        // TgtObjects and TgtProps
        self.tgt_vertices.clear();
        self.tgt_edges.clear();
        self.tgt_faces.clear();

        self.tgt_vertex_props.clear();
        self.tgt_edge_props.clear();
        self.tgt_face_props.clear();

        self.old_vertex_cnt = 0;
        self.old_edge_cnt = 0;
        self.old_face_cnt = 0;

        // Step: SmHealData::Cache_EdgeProps()
        reset_histogram(&mut self.loop_gap_3d_histogram, GAPSIZE_BUCKET_CNT);
        reset_histogram(&mut self.edge_face_gap_3d_histogram, GAPSIZE_BUCKET_CNT);
        reset_histogram(&mut self.edge_len_3d_histogram, EDGELEN_BUCKET_CNT);
        self.max_edge_length = 0.0;
        self.avg_edge_length = 0.0;
        self.non_degen_min_edge_length = BIG_DOUBLE;
        self.non_degen_edge_cnt = 0;

        // Step: SmHealData::Cache_VertexProps()
        reset_histogram(&mut self.vert_edge_gap_3d_histogram, GAPSIZE_BUCKET_CNT);
        reset_histogram(&mut self.vert_face_gap_3d_histogram, GAPSIZE_BUCKET_CNT);

        // Step: Cache_CoinVertices()
        self.vertices_in_voxels.set_size(0, 0, 0, None, 0)?;

        // Step: SmHealData::Cache_CoinEdges()
        reset_histogram(&mut self.vert_vert_gap_3d_histogram, GAPSIZE_BUCKET_CNT);

        // Step: SmHealData::Fix_BadSheets()
        self.ran_region_test_closure_cnt = 0;
        self.fix_region_split_region_cnt = 0;

        // When asked - clear NewObjArray lists
        if reset_new_obj_arrays {
            self.new_faces_from_fix_degen_faces.clear();
            self.new_edges_from_split_edges_at_seams.clear();
            self.new_vertices_from_split_edges_at_seams.clear();
            self.new_vertices_on_poles_from_fix_bad_loops.clear();
            self.new_loops_on_poles_from_fix_bad_loops.clear();
            self.new_faces_from_extra_loops.clear();
            self.new_faces_from_split_face_at_seams.clear();
            self.new_edges_on_seams_from_split_face_at_seams.clear();
            self.new_vertices_from_split_face_at_seams.clear();
            self.new_regions_from_closed_sheets.clear();
            self.new_shells_from_closed_sheets.clear();
        }
        Ok(())
    }

    /// `MoveToNotYetProblems`: takes `props` (and its face) off the target and
    /// problem lists and onto the not-yet list, which then owns it.
    ///
    /// # Errors
    ///
    /// Those of [`HealData::remove_face_props_from_lists`] and of the not-yet list's
    /// `Add` (a dangling id).
    pub fn move_to_not_yet_problems(&mut self, props: FacePropsId) -> Result<()> {
        // remove Tgt FaceProps Ptr from all the various Heal FaceProps Ptr lists
        // (includes m_sNotYetFaceProps)
        self.remove_face_props_from_lists(props)?;

        // Add FaceProps to NotYetFaceProps List - memory ownership moves with this
        // pointer
        self.not_yet_face_props
            .add(&mut self.face_props, props, true)?;
        Ok(())
    }

    /// `Make_UVTrimCurves`: with `make_uv_trim_curves`, makes the UV trim curves of
    /// every (new) target face and adjusts the edge and vertex tolerances to the
    /// measured gaps (a failure on one face is only a warning upstream).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a target props without a face (upstream
    /// dereferences null); those of `SmFace::CreateUVTrimCurves`
    /// (`topology::face::p3::create_uv_trim_curves`) except `SmStatus` failures, which are ignored.
    pub fn make_uv_trim_curves(
        &self,
        k: &Kernel,
        b: &mut Brep,
        make_uv_trim_curves: bool,
        _this_healer_op: HealerOpType,
    ) -> Result<()> {
        // no work - no Faces or no new Faces
        let n = self.tgt_face_props.len();
        if n == 0 || n == self.old_face_cnt {
            return Ok(());
        }

        // When asked - Create UVTrimCurves and set tolerances
        if make_uv_trim_curves {
            // for every face
            for ii in self.old_face_cnt..n {
                let id = tgt(&self.tgt_face_props, ii)?;
                let Some(loop_face) = self.face_props.props(id)?.props.face else {
                    return Err(no_face());
                };

                // given previous healing, expect all CreateUVTrimCurve calls to
                // succeed (a failure is a WARN upstream)
                ignore_status(face_create_uv_trim_curves(k, b, loop_face))?;
            }
        }

        // all done
        Ok(())
    }
}

/// `pUpFaceuse->GetRegion() == pDownFaceuse->GetRegion() ? SM_MP_OKAY : SM_MP_FIXED`.
pub fn sheet_value(b: &Brep, up: FaceuseId, down: FaceuseId) -> Result<MixedLinkType> {
    Ok(
        if eu1::faceuse_region(b, up)? == eu1::faceuse_region(b, down)? {
            MixedLinkType::Okay
        } else {
            MixedLinkType::Fixed
        },
    )
}

/// Resizes a histogram to `n` buckets and zeroes it (`SetSize(n)`, `SetAll(0)`).
fn reset_histogram(h: &mut Vec<u64>, n: usize) {
    h.clear();
    h.resize(n, 0);
}

/// The element `i` of a list, or [`SolidError::InvalidInput`] (upstream reads an
/// `SmTArray` past its end).
pub fn tgt<T: Copy>(v: &[T], i: usize) -> Result<T> {
    v.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(OP, "list read past its end"))
}

/// The error for face props without a face where upstream would use it.
pub fn no_face() -> SolidError {
    SolidError::invalid_input(OP, "face props without a face")
}
