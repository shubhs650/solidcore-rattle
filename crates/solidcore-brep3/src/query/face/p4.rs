// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::query::face::p4::*;

use std::collections::BTreeSet;

use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::heal::face_props::{
    ClassifyLoopIo, ClassifyLoopsOut, ContainmentType, FaceProps, HealNotYetFaceType, HealerOpType,
    ItemId, LoopObject, Looptree, LooptreeItem, LoopuseType, PropStage, Tri, SS_UMAX, SS_UMIN,
    SS_VMAX, SS_VMIN, UNDEF_ULONG,
};
use crate::intersect::curve_class::p1::{
    get_connected_touches, remove_non_crossings, CrvDirOnFaceType, CurveClassification, TouchData,
};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p2::CurveOnClassifyCache;
use crate::query::face::p3 as qf3;
use crate::topology::face::p2 as face_p2;
use crate::topology::{loopuse, vertex, Brep, FaceId, LoopId, LoopuseStart, VertexId};

pub const OP: &str = "query::face::p4::classify_loops";

/// The reason of the `SM_ERR_INVALID_INPUT` return for a first loop that is not on the
/// face ("Given Loop not attached to this face").
pub const NOT_THIS_FACE: &str = "given loop not attached to this face";

/// The reason of the `SM_ERR_INVALID_INPUT` return for a face without surface ("Given
/// Loop->Face not attached to Surface").
pub const NO_SURFACE: &str = "given loop's face not attached to a surface";

/// The magic loop index upstream pushes for a pole without vertex (`999`).
pub const NO_VERTEX_POLE: u64 = 999;

/// The `SmClassifyLoopIO` record `SmTArray::SetSize` adds: zero bytes, not the
/// constructor's values (`m_tLoopuseType` 0, every `SmBoolean` `FALSE`).
pub const ZEROED_CLASSIFY_LOOP_IO: ClassifyLoopIo = ClassifyLoopIo {
    loop_: None,
    loopuse_type: LoopuseType::Zero,
    orient: OrientType::Unknown,
    degen_loop: Tri::False,
    area_loop: Tri::False,
    containment: ContainmentType::Unknown,
};

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// `SmBoolean` used as a condition: anything but `FALSE` (so `UNSURE` too).
pub const fn truthy(t: Tri) -> bool {
    !matches!(t, Tri::False)
}

pub const fn is_odd(n: u64) -> bool {
    n % 2 == 1
}

pub fn index(i: u64) -> Result<usize> {
    usize::try_from(i).map_err(|_| invalid("index out of range"))
}

/// `SmTArray::SetSize`'s smallest allocation (`MIN_ARRAY_SIZE`).
const MIN_ARRAY_SIZE: usize = 16;

/// `rClassifyLoopIOs.SetSize(size)` on the records `ios` and the zero-filled slots
/// `slack` that `SmTArray` holds past them (`m_lMaxSize - m_lSize`): growing from
/// nothing allocates `max(16, next power of two)` zeroed records, growing within the
/// allocation zeroes the records it adds, growing past it allocates anew (zeroed, the
/// old records copied, the old slack gone), shrinking keeps the records past the new
/// size as slack and size 0 frees everything.
pub fn set_classify_loop_ios_size(
    ios: &mut Vec<ClassifyLoopIo>,
    slack: &mut Vec<ClassifyLoopIo>,
    size: usize,
) {
    let old = ios.len();
    let capacity = old + slack.len();
    if size == 0 {
        ios.clear();
        slack.clear();
    } else if capacity == 0 || size > capacity {
        let allocated = size
            .checked_next_power_of_two()
            .unwrap_or(size)
            .max(MIN_ARRAY_SIZE);
        ios.resize(size, ZEROED_CLASSIFY_LOOP_IO);
        *slack = vec![ZEROED_CLASSIFY_LOOP_IO; allocated.saturating_sub(size)];
    } else {
        let mut all = core::mem::take(ios);
        all.append(slack);
        for io in all.iter_mut().skip(old).take(size.saturating_sub(old)) {
            *io = ZEROED_CLASSIFY_LOOP_IO;
        }
        *slack = all.split_off(size);
        *ios = all;
    }
}

/// `rClassifyLoopIOs[i]`, unchecked upstream: a record of `ios`, or past them one of
/// the zeroed slots of the same allocation (`slack`, see
/// [`set_classify_loop_ios_size`]); `None` past the allocation.
pub fn classify_loop_io<'a>(
    ios: &'a [ClassifyLoopIo],
    slack: &'a [ClassifyLoopIo],
    i: usize,
) -> Option<&'a ClassifyLoopIo> {
    match i.checked_sub(ios.len()) {
        None => ios.get(i),
        Some(j) => slack.get(j),
    }
}

/// [`classify_loop_io`] for writing.
fn classify_loop_io_mut<'a>(
    ios: &'a mut [ClassifyLoopIo],
    slack: &'a mut [ClassifyLoopIo],
    i: usize,
) -> Option<&'a mut ClassifyLoopIo> {
    match i.checked_sub(ios.len()) {
        None => ios.get_mut(i),
        Some(j) => slack.get_mut(j),
    }
}

pub fn io_at(out: &ClassifyLoopsOut, i: u64) -> Result<&ClassifyLoopIo> {
    classify_loop_io(
        &out.classify_loop_ios,
        &out.classify_loop_io_slack,
        index(i)?,
    )
    .ok_or_else(|| invalid("classify loop record index out of range"))
}

pub fn io_at_mut(out: &mut ClassifyLoopsOut, i: u64) -> Result<&mut ClassifyLoopIo> {
    classify_loop_io_mut(
        &mut out.classify_loop_ios,
        &mut out.classify_loop_io_slack,
        index(i)?,
    )
    .ok_or_else(|| invalid("classify loop record index out of range"))
}

pub fn touch_at<O: Copy>(list: &[TouchData<O>], i: usize) -> Result<TouchData<O>> {
    list.get(i)
        .copied()
        .ok_or_else(|| invalid("touch list index out of range"))
}

/// `pLoop->GetLoopuse()->GetLoopuseType()`.
pub fn loop_loopuse_type(b: &Brep, l: LoopId) -> Result<LoopuseType> {
    let Some(lu) = b.loop_(l)?.loopuse else {
        return Err(invalid("loop without loop use"));
    };
    Ok(match b.loopuse(lu)?.start {
        LoopuseStart::Unknown => LoopuseType::Unknown,
        LoopuseStart::Edgeuse(_) => LoopuseType::Edgeuse,
        LoopuseStart::Vertexuse(_) => LoopuseType::Vertexuse,
    })
}

/// `pLoop->GetLoopuse()->IsVertexLoopuse()`.
pub fn loop_is_vertex_loopuse(b: &Brep, l: LoopId) -> Result<bool> {
    let Some(lu) = b.loop_(l)?.loopuse else {
        return Err(invalid("loop without loop use"));
    };
    loopuse::is_vertex_loopuse(b, lu)
}

/// The loop a touch's `m_pConnectedTo` names (`(SmLoop*)` cast; `None` for `NULL`).
pub fn touch_loop<O: LoopObject + 'static>(t: &TouchData<O>) -> Result<Option<LoopId>> {
    match t.connected_to {
        None => Ok(None),
        Some(o) => o
            .as_loop()
            .map(Some)
            .ok_or_else(|| invalid("touch not connected to a loop")),
    }
}

/// The pole type at one end of the classification curve: `SM_CD_POLE` when the end is
/// classified to a vertex (`IsLoopVertex` is evaluated, both of its outcomes give
/// `SM_CD_POLE`), else `SM_CD_POLE_NO_VERTEX`.
pub fn pole_end_type<O: LoopObject + 'static>(b: &Brep, pc: &PointClassification<O>) -> Result<CrvDirOnFaceType> {
    if pc.point_class() == PointClassType::Vertex {
        let v = pc
            .vertex_object()
            .and_then(|o| o.as_vertex())
            .ok_or_else(|| invalid("vertex classification without vertex"))?;
        // SM_CD_POLE_LOOP_VERTEX / SM_CD_POLE_EDGE_VERTEX: upstream stopped
        // distinguishing these two cases
        let _loop_vertex = vertex::is_loop_vertex(b, v)?;
        Ok(CrvDirOnFaceType::Pole)
    } else {
        Ok(CrvDirOnFaceType::PoleNoVertex)
    }
}

/// Which classification curve and done-touch list classify the current target loop.
#[derive(Clone, Copy)]
pub enum ClassifyCrv {
    /// The face props' U seam classification (`m_pCrvClassU`, `m_sDoneTouchListU`).
    SeamU,
    /// The face props' V seam classification.
    SeamV,
    /// The caller's scratch classification of a bisector (`rCrvClassification`).
    Bisector,
}

/// Crossings found by [`get_loop_crossings`]: the touch lists for the two crossing
/// directions, in the order upstream returns them.
pub type LoopCrossings<O> = (Vec<TouchData<O>>, Vec<TouchData<O>>);

/// The UV containment view of a raw touch list: a copy whose seam ends take the
/// opposite of their inward neighbour's direction, reduced to transverse crossings
/// (`SmTouchData::RemoveNonCrossings`). `None` when an inward neighbour is neither in
/// nor out (coincidence establishes no outside starting state).
pub fn uv_containment_touches<O: Copy>(raw: &[TouchData<O>]) -> Result<Option<Vec<TouchData<O>>>> {
    let mut done = raw.to_vec();
    let touch_count = done.len();
    if touch_count > 0 {
        for end in 0..2 {
            let (outside, inside) = if end == 0 {
                (0, 1)
            } else {
                (touch_count - 1, touch_count.wrapping_sub(2))
            };
            if touch_at(&done, outside)?.loop_dir != CrvDirOnFaceType::Seam {
                continue;
            }
            let inside_dir = touch_at(&done, inside)?.loop_dir;
            // Coincidence does not establish an outside starting state.
            if inside_dir != CrvDirOnFaceType::In && inside_dir != CrvDirOnFaceType::Out {
                return Ok(None);
            }
            done.get_mut(outside)
                .ok_or_else(|| invalid("touch list index out of range"))?
                .loop_dir = if inside_dir == CrvDirOnFaceType::In {
                CrvDirOnFaceType::Out
            } else {
                CrvDirOnFaceType::In
            };
        }
    }
    remove_non_crossings(&mut done)?;
    Ok(Some(done))
}

/// The orientation of an entering or pairing touch: `SM_OT_SAME` for an arrive-out /
/// depart-in touch, else `SM_OT_OPPOSITE`.
pub fn touch_orient<O: Copy>(done: &[TouchData<O>], j1: usize) -> Result<OrientType> {
    let arrive = touch_at(done, j1)?;
    let depart = touch_at(done, j1 + 1)?;
    Ok(
        if arrive.loop_dir == CrvDirOnFaceType::Out && depart.loop_dir == CrvDirOnFaceType::In {
            OrientType::Same
        } else {
            OrientType::Opposite
        },
    )
}
