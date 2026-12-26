// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Face and loop properties of the healer: the cached per-face values `SmHealData` and
//! the healing steps read (`SmFaceProps`), the per-loop values (`SmLoopProps`), the loop
//! containment tree (`SmLooptreeItem`) and the loop classification record
//! (`SmClassifyLoopIO`).
//!
//! Upstream: `source/SMLib/src/SmFaceProps.cpp`, `source/SMLib/inc/SmFaceProps.h`,
//! `source/SMLib/src/SmLoopProps.cpp`, `source/SMLib/inc/SmLoopProps.h`.
//!
//! | Rust                                              | Upstream                                      |
//! |---------------------------------------------------|-----------------------------------------------|
//! | [`FaceProps`], [`FaceProps::new`], [`FaceProps::for_face`] | `SmFaceProps`, `SmFaceProps()`, `SmFaceProps(face, index)` |
//! | `Drop` (implicit)                                 | `~SmFaceProps`, `~SmLooptreeItem`             |
//! | [`FaceProps::reset`]                              | `SmFaceProps::ReSet`                          |
//! | [`FaceProps::set_props`]                          | `SmFaceProps::SetProps`                       |
//! | [`FaceProps::set_props_gaps`]                     | `SmFaceProps::SetProps_Gaps`                  |
//! | [`FaceProps::set_props_stage2`]                   | `SmFaceProps::SetProps_Stage2`                |
//! | [`FaceProps::set_props_stage3`]                   | `SmFaceProps::SetProps_Stage3`                |
//! | [`FaceProps::is_point3d_on_pole`]                 | `SmFaceProps::IsPoint3dOnPole`                |
//! | [`FaceProps::has_problems`]                       | `SmFaceProps::HasProblems`                    |
//! | [`FaceProps::has_props`], [`FaceProps::has_props_stage1`], [`FaceProps::has_props_stage2`], [`FaceProps::has_props_stage3`] | `HasProps`, `HasProps_Stage1`, `HasProps_Stage2`, `HasProps_Stage3` |
//! | [`PropStage`], [`HealNotYetFaceType`]             | `SmPropStageType`, `SmHealNotYetFaceType`     |
//! | [`MixedLinkType`], [`TriedLinkType`], [`HealerOpType`] | `SmMixedLinkType`, `SmTriedLinkType`, `SmHealerOpType` (`SmHealProbArray.h`; CO-PORTED here) |
//! | [`ContainmentType`]                               | `SmContainmentType` (`SmTypes.h`)             |
//! | [`LoopProps`], [`LoopProps::new`]                 | `SmLoopProps`, its constructors               |
//! | [`LoopProps::reset`], [`LoopProps::set_props`]    | `SmLoopProps::ReSet`, `SmLoopProps::SetProps` |
//! | [`ClassifyLoopIo`]                                | `SmClassifyLoopIO`                            |
//! | [`Looptree`], [`LooptreeItem`], [`ItemId`]        | the `SmLooptreeItem` tree and its nodes       |
//! | [`LooptreeItem::new`], [`LooptreeItem::with_loop`], [`LooptreeItem::with_partner`] | `SmLooptreeItem` constructors |
//! | [`LooptreeItem::reset_no_recursion`]              | `SmLooptreeItem::ReSetNoRecursion`            |
//! | [`LooptreeItem::is_no_area_pair`], [`LooptreeItem::add_partner`] | `IsNoArea_Pair`, `AddPartner`  |
//! | [`Looptree::add_child`], [`Looptree::add_sibling`] | `SmLooptreeItem::AddChild`, `AddSibling`     |
//! | [`Looptree::find_item`]                           | `SmLooptreeItem::FindItem`                    |
//!
//! Deviations:
//! - **Object model.** There are no `SmContext` pointers: the context is
//!   `Kernel::context`, so `SetContext` of the face and loop props (and the context
//!   argument of the constructors) have no counterpart; every method that reads
//!   tolerances takes the [`Kernel`]. Pointers to topology are ids; the `SmFace`,
//!   `SmLoop` and surface methods are free functions of the topology units taking the
//!   [`Brep`]. `m_cpSurface` is the face's own surface (a flag, [`FaceProps::has_surface`]).
//!   Where upstream dereferences a null pointer the port returns
//!   [`SolidError::InvalidInput`].
//! - **`SmBoolean` tri-states** (`TRUE`, `FALSE`, `UNSURE`) are [`Tri`]; `SM_UNDEF_ULONG`
//!   counters keep their sentinel ([`UNDEF_ULONG`]) because `HasProblems` and the flag
//!   tests read them before they are set. `SM_OT_UPPERDOMAIN` / `SM_OT_LOWERDOMAIN` are
//!   [`OrientType::Same`] / [`OrientType::Opposite`] (equal values upstream).
//! - **`SmCurveClassification`** of the seam curves is [`CurveClassification`] over a
//!   caller-chosen object handle `O` ([`LoopObject`]: a handle that can name a loop, for
//!   the `GetConnectedTouches` of `SmLoopProps::SetProps`).
//! - **Looptree.** The tree of `SmLooptreeItem` pointers is an arena ([`Looptree`]) of
//!   items addressed by [`ItemId`]; `m_pLoopProps` / `m_pClassifyLoopIO` are indices into
//!   [`FaceProps::loop_props`] and the classification records of `ClassifyLoops`. Items
//!   are dropped with the arena (no recursive destructor). `FindItem` walks sibling
//!   chains iteratively in upstream's visit order and recurses only through children,
//!   with depth [`MAX_LOOPTREE_DEPTH`]; deeper trees are [`SolidError::InvalidInput`].
//! - **Statuses.** `SetProps` keeps upstream's "last status wins" over the three stage
//!   calls; [`SolidError::Unported`] returns at once. `SM_ERR_NOTYET_HEAL_FACE` is
//!   [`HealFailure::NotYetHealable`] (status [`SM_ERR_NOTYET_HEAL_FACE`]), and the face props
//!   keep the not-yet type it recorded. The optional label argument (debug dumps only)
//!   and the `SM_DEBUG_CODE` graphics and asserts are dropped (asserts are compiled out
//!   of the reference build). The unreachable `SmCurveClassification::ReSet` branch of
//!   `SetProps_Stage2` (the classifications are deleted by `ReSet(SM_PROPSTAGE_2)`
//!   first) is kept and calls [`CurveClassification::reset`].
//! - **Callees.** `SmFace::HasSeamProblem` of [`FaceProps::set_props_stage2`] runs
//!   [`crate::topology::face::p4::has_seam_problem_in_brep`] on the face's own B-rep
//!   objects, so the handle type must name them
//!   ([`crate::topology::face::p4::BrepSeamObjects`]; otherwise
//!   [`SolidError::InvalidInput`]). The `SmLoop` queries (`topology.loopuse`),
//!   `SmCurveClassification::ReSet` (`intersect.curve_class_p2`) and
//!   `SmFace::ClassifyLoops` ([`crate::query::face::p4::classify_loops`], whose status
//!   `SetProps_Stage3` ignores upstream) are wired. `SetProps_Stage3` propagates
//!   classification failures before reading the classification records, and an error
//!   clears its in-progress stage marker, keeping partial diagnostics without
//!   certifying the properties or skipping a retry (WR-268, WR-266, #521).
//! - **Query caches.** The mutable healer explicitly applies the vertex/face and
//!   edge/face gap caches produced by seam queries, even on errors. Read-only props
//!   queries still leave the B-rep unchanged; no geometry or topology is copied back.
pub(crate) use ::solidcore_base::heal::face_props::*;
pub(crate) use ::solidcore_brep1::heal::face_props::*;
use crate::methods::*;

use crate::error::heal::HealFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{brep_size_zone_tol_3d, xsect_tol_3d_from_zones, zone_tol3d};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::curve_class::p1::{
    get_connected_touches, get_winding_count, CrvDirOnFaceType, CurveClassification, TouchData,
};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p2::CurveOnClassifyCache;
use crate::topology::edge as edge_mod;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2;
use crate::topology::face::p4 as face_p4;
use crate::topology::loopuse;
use crate::topology::vertex as vertex_mod;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseStart, VertexId, VertexuseId,
};

pub const OP_STAGE2: &str = "heal::face_props::FaceProps::set_props_stage2";
pub const OP_STAGE3: &str = "heal::face_props::FaceProps::set_props_stage3";
const OP_LOOP: &str = "heal::face_props::LoopProps::set_props";
const OP_TREE: &str = "heal::face_props::Looptree::find_item";

/// `SM_UNDEF_ULONG`: the value of an unset counter or bit mask.
pub const UNDEF_ULONG: u64 = 123_456_789;

/// `SM_ERR_NOTYET_HEAL_FACE` (`SmMessages.h`): a face with a problem the healer does
/// not support yet.
pub(crate) use crate::error::SM_ERR_NOTYET_HEAL_FACE;

/// The deepest child nesting [`Looptree::find_item`] follows.
pub const MAX_LOOPTREE_DEPTH: usize = 1_000;

/// `SM_SS_NONE`: no singular side.
pub const SS_NONE: u64 = 0;
/// `SM_SS_UMIN`.
pub const SS_UMIN: u64 = 1;
/// `SM_SS_VMIN`.
pub const SS_VMIN: u64 = 2;
/// `SM_SS_UMAX`.
pub const SS_UMAX: u64 = 4;
/// `SM_SS_VMAX`.
pub const SS_VMAX: u64 = 8;
/// `SM_FC_UMIN_VMIN`.
pub const FC_UMIN_VMIN: u64 = 1;
/// `SM_FC_UMIN_VMAX`.
pub const FC_UMIN_VMAX: u64 = 2;
/// `SM_FC_UMAX_VMIN`.
pub const FC_UMAX_VMIN: u64 = 4;
/// `SM_FC_UMAX_VMAX`.
pub const FC_UMAX_VMAX: u64 = 8;

pub fn null(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::invalid_input(operation, reason)
}

/// The element `i` of `v`, or [`SolidError::InvalidInput`] (upstream reads past the
/// end of an `SmTArray`).
pub fn at<T: Copy>(v: &[T], i: usize, operation: &'static str) -> Result<T> {
    v.get(i)
        .copied()
        .ok_or_else(|| null(operation, "index out of range"))
}

/// `sClassifyLoopIOs[i]` of `SetProps_Stage3`, unchecked upstream: past the records it
/// reads the zeroed slots of their allocation
/// ([`crate::query::face::p4::classify_loop_io`]).
pub fn classify_io_at(
    ios: &[ClassifyLoopIo],
    slack: &[ClassifyLoopIo],
    i: usize,
) -> Result<ClassifyLoopIo> {
    crate::query::face::p4::classify_loop_io(ios, slack, i)
        .copied()
        .ok_or_else(|| null(OP_STAGE3, "index out of range"))
}

// ---- enumerations ---------------------------------------------------------------------

/// An `SmBoolean` that can also be `UNSURE` (`TRUE` 1, `FALSE` 0, `UNSURE` 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Tri {
    /// `FALSE`.
    False,
    /// `TRUE`.
    True,
    /// `UNSURE`: not yet known.
    #[default]
    Unsure,
}

impl Tri {
    /// The upstream value (`FALSE` 0, `TRUE` 1, `UNSURE` 2).
    #[must_use]
    pub const fn code(self) -> i64 {
        match self {
            Self::False => 0,
            Self::True => 1,
            Self::Unsure => 2,
        }
    }

    /// `value == TRUE`.
    #[must_use]
    pub const fn is_true(self) -> bool {
        matches!(self, Self::True)
    }

    /// `value == FALSE`.
    #[must_use]
    pub const fn is_false(self) -> bool {
        matches!(self, Self::False)
    }
}

impl From<bool> for Tri {
    fn from(b: bool) -> Self {
        if b {
            Self::True
        } else {
            Self::False
        }
    }
}

impl TryFrom<i32> for Tri {
    type Error = SolidError;

    /// Preserve all three native boolean values; reject other integers.
    fn try_from(value: i32) -> Result<Self> {
        match value {
            crate::error::SM_FALSE => Ok(Self::False),
            crate::error::SM_TRUE => Ok(Self::True),
            crate::error::SM_UNSURE => Ok(Self::Unsure),
            _ => Err(SolidError::invalid_input(
                "Tri::try_from",
                "invalid three-valued boolean",
            )),
        }
    }
}

/// `SmPropStageType`: how far the face properties have been computed; ordered as
/// upstream (`SM_PROPSTAGE_0` .. `SM_PROPSTAGE_3`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum PropStage {
    /// `SM_PROPSTAGE_0`: immediately after construction.
    #[default]
    Stage0 = 0,
    /// `SM_PROPSTAGE_GAPSa`: during `SetProps_Gaps`.
    GapsA = 1,
    /// `SM_PROPSTAGE_GAPS`: after `SetProps_Gaps`.
    Gaps = 2,
    /// `SM_PROPSTAGE_2a`: during `SetProps_Stage2`.
    Stage2A = 3,
    /// `SM_PROPSTAGE_2`: after `SetProps_Stage2`.
    Stage2 = 4,
    /// `SM_PROPSTAGE_3a`: during `SetProps_Stage3`.
    Stage3A = 5,
    /// `SM_PROPSTAGE_3`: after `SetProps_Stage3`.
    Stage3 = 6,
}

impl PropStage {
    /// The upstream value.
    #[must_use]
    pub const fn code(self) -> i64 {
        self as i64
    }

    /// The stage with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i64) -> Option<Self> {
        Some(match code {
            0 => Self::Stage0,
            1 => Self::GapsA,
            2 => Self::Gaps,
            3 => Self::Stage2A,
            4 => Self::Stage2,
            5 => Self::Stage3A,
            6 => Self::Stage3,
            _ => return None,
        })
    }
}

/// `SmHealNotYetFaceType`: the first `ClassifyLoops` failure of a face.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum HealNotYetFaceType {
    /// `SM_HNF_NO_PROBS`.
    #[default]
    NoProbs = 0,
    /// `SM_HNF_NO_CLASSIFY_ZERO_CROSSCNT`.
    NoClassifyZeroCrosscnt = 1,
    /// `SM_HNF_NO_CLASSIFY_ODD_CROSSCNT`.
    NoClassifyOddCrosscnt = 2,
    /// `SM_HNF_NO_LOOP_TREE_ROOT`.
    NoLoopTreeRoot = 3,
}

impl HealNotYetFaceType {
    /// The upstream value.
    #[must_use]
    pub const fn code(self) -> i64 {
        self as i64
    }

    /// The type with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i64) -> Option<Self> {
        Some(match code {
            0 => Self::NoProbs,
            1 => Self::NoClassifyZeroCrosscnt,
            2 => Self::NoClassifyOddCrosscnt,
            3 => Self::NoLoopTreeRoot,
            _ => return None,
        })
    }
}

/// `SmMixedLinkType` (`SmHealProbArray.h`, CO-PORTED by `heal.face_props`): whether an
/// object property is a problem.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum MixedLinkType {
    /// `SM_MP_UNDEF`: not yet known.
    #[default]
    Undef = 0,
    /// `SM_MP_NOPROP`: the object does not have the property.
    NoProp = 1,
    /// `SM_MP_HASPROP`: it has the property, not yet known if a problem.
    HasProp = 2,
    /// `SM_MP_OKAY`.
    Okay = 3,
    /// `SM_MP_PROB`: a problem needing a fix.
    Prob = 4,
    /// `SM_MP_FIXED`: a problem that is fixed now.
    Fixed = 5,
}

impl MixedLinkType {
    /// The upstream value.
    #[must_use]
    pub const fn code(self) -> i64 {
        self as i64
    }

    /// The type with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i64) -> Option<Self> {
        Some(match code {
            0 => Self::Undef,
            1 => Self::NoProp,
            2 => Self::HasProp,
            3 => Self::Okay,
            4 => Self::Prob,
            5 => Self::Fixed,
            _ => return None,
        })
    }
}

/// `SmTriedLinkType` (`SmHealProbArray.h`, CO-PORTED by `heal.face_props`): whether an
/// object has been through a fix function.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum TriedLinkType {
    /// `SM_TRY_NONE`.
    #[default]
    None = 0,
    /// `SM_TRY_RAN`.
    Ran = 1,
    /// `SM_TRY_FIXED`.
    Fixed = 2,
    /// `SM_TRY_NOFIX`.
    NoFix = 3,
}

impl TriedLinkType {
    /// The upstream value.
    #[must_use]
    pub const fn code(self) -> i64 {
        self as i64
    }
}

/// `SmHealerOpType` (`SmHealProbArray.h`, CO-PORTED by `heal.face_props`): the last
/// healer step that ran, ordered as the healer runs them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum HealerOpType {
    /// `SM_HO_NONE`.
    #[default]
    None = 0,
    /// `SM_HO_FIX_BACKPOINTERS`.
    FixBackpointers = 1,
    /// `SM_HO_CACHE_EDGEPROPS`.
    CacheEdgeprops = 2,
    /// `SM_HO_CACHE_VERTEXPROPS`.
    CacheVertexprops = 3,
    /// `SM_HO_CACHE_FACEPROPS_GAPS`.
    CacheFacepropsGaps = 4,
    /// `SM_HO_FIX_TOLSIZES`.
    FixTolsizes = 5,
    /// `SM_HO_CACHE_COIN_VERTICES`.
    CacheCoinVertices = 6,
    /// `SM_HO_FIX_COIN_VERTICES`.
    FixCoinVertices = 7,
    /// `SM_HO_CACHE_DEGEN_FACES`.
    CacheDegenFaces = 8,
    /// `SM_HO_FIX_DEGEN_FACES`.
    FixDegenFaces = 9,
    /// `SM_HO_FIX_DEGEN_EDGES`.
    FixDegenEdges = 10,
    /// `SM_HO_CACHE_COIN_EDGES`.
    CacheCoinEdges = 11,
    /// `SM_HO_FIX_COIN_EDGES`.
    FixCoinEdges = 12,
    /// `SM_HO_CACHE_MISSED_EDGEXSECTS`.
    CacheMissedEdgexsects = 13,
    /// `SM_HO_FIX_MISSED_EDGEXSECTS`.
    FixMissedEdgexsects = 14,
    /// `SM_HO_FIX_UNCONTAINED_EDGES`.
    FixUncontainedEdges = 15,
    /// `SM_HO_FIX_BADGAPS`.
    FixBadgaps = 16,
    /// `SM_HO_CACHE_FACEPROPS_2`.
    CacheFaceprops2 = 17,
    /// `SM_HO_FIX_MOVESEAM`.
    FixMoveseam = 18,
    /// `SM_HO_FIX_SPLITEDGE_ATSEAM`.
    FixSplitedgeAtseam = 19,
    /// `SM_HO_FIX_BADSHEETS`.
    FixBadsheets = 20,
    /// `SM_HO_CACHE_FACEPROPS_3`.
    CacheFaceprops3 = 21,
    /// `SM_HO_FIX_SPLITFACE_ATSEAMS`.
    FixSplitfaceAtseams = 22,
    /// `SM_HO_FIX_BADLOOPS`.
    FixBadloops = 23,
    /// `SM_HO_MAKE_UVTRIMCURVES`.
    MakeUvtrimcurves = 24,
    /// `SM_HO_FIX_INFINITE_REGIONS`.
    FixInfiniteRegions = 25,
    /// `SM_HO_ALL`.
    All = 26,
}

impl HealerOpType {
    /// The upstream value.
    #[must_use]
    pub const fn code(self) -> i64 {
        self as i64
    }

    /// The step with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i64) -> Option<Self> {
        Some(match code {
            0 => Self::None,
            1 => Self::FixBackpointers,
            2 => Self::CacheEdgeprops,
            3 => Self::CacheVertexprops,
            4 => Self::CacheFacepropsGaps,
            5 => Self::FixTolsizes,
            6 => Self::CacheCoinVertices,
            7 => Self::FixCoinVertices,
            8 => Self::CacheDegenFaces,
            9 => Self::FixDegenFaces,
            10 => Self::FixDegenEdges,
            11 => Self::CacheCoinEdges,
            12 => Self::FixCoinEdges,
            13 => Self::CacheMissedEdgexsects,
            14 => Self::FixMissedEdgexsects,
            15 => Self::FixUncontainedEdges,
            16 => Self::FixBadgaps,
            17 => Self::CacheFaceprops2,
            18 => Self::FixMoveseam,
            19 => Self::FixSplitedgeAtseam,
            20 => Self::FixBadsheets,
            21 => Self::CacheFaceprops3,
            22 => Self::FixSplitfaceAtseams,
            23 => Self::FixBadloops,
            24 => Self::MakeUvtrimcurves,
            25 => Self::FixInfiniteRegions,
            26 => Self::All,
            _ => return None,
        })
    }
}

/// `SmContainmentType` (`SmTypes.h`): how a loop is contained in the other loops of its
/// face.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum ContainmentType {
    /// `SM_CMT_UNKNOWN`: not set.
    #[default]
    Unknown = 0,
    /// `SM_CMT_OUTERLOOP`.
    OuterLoop = 1,
    /// `SM_CMT_INNERLOOP`.
    InnerLoop = 2,
    /// `SM_CMT_NESTEDLOOP_EVEN`.
    NestedLoopEven = 3,
    /// `SM_CMT_NESTEDLOOP_ODD`.
    NestedLoopOdd = 4,
    /// `SM_CMT_BOTLOOP`.
    BotLoop = 5,
    /// `SM_CMT_TOPLOOP`.
    TopLoop = 6,
    /// `SM_CMT_WIRELOOP`.
    WireLoop = 7,
    /// `SM_CMT_ERROR`.
    Error = 8,
}

impl ContainmentType {
    /// The upstream value.
    #[must_use]
    pub const fn code(self) -> i64 {
        self as i64
    }

    /// The type with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i64) -> Option<Self> {
        Some(match code {
            0 => Self::Unknown,
            1 => Self::OuterLoop,
            2 => Self::InnerLoop,
            3 => Self::NestedLoopEven,
            4 => Self::NestedLoopOdd,
            5 => Self::BotLoop,
            6 => Self::TopLoop,
            7 => Self::WireLoop,
            8 => Self::Error,
            _ => return None,
        })
    }
}

/// The type of a loop (`m_tLoopuseType`: `SmVertexuse_TYPE`, `SmEdgeuse_TYPE` or
/// `SmUnknown_TYPE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum LoopuseType {
    /// `SmUnknown_TYPE` (16999).
    #[default]
    Unknown,
    /// `SmVertexuse_TYPE` (16006): a vertex loop.
    Vertexuse,
    /// `SmEdgeuse_TYPE` (16005): an edge loop.
    Edgeuse,
    /// `0`: the zero bytes of a record `SmTArray::SetSize` adds without running the
    /// constructor (an unclassified record of `SmFace::ClassifyLoops`).
    Zero,
}

impl LoopuseType {
    /// The upstream `SM_TYPE` value.
    #[must_use]
    pub const fn code(self) -> i64 {
        match self {
            Self::Unknown => 16999,
            Self::Vertexuse => 16006,
            Self::Edgeuse => 16005,
            Self::Zero => 0,
        }
    }
}

/// The orientation value of an `SmOrientType` as an integer (`SM_OT_UNKNOWN` 0,
/// `SM_OT_SAME` 1, `SM_OT_OPPOSITE` 2).
#[must_use]
pub const fn orient_code(o: OrientType) -> i64 {
    match o {
        OrientType::Unknown => 0,
        OrientType::Same => 1,
        OrientType::Opposite => 2,
    }
}

// ---- SmClassifyLoopIO -----------------------------------------------------------------

/// The `SmFace::ClassifyLoops` result of one loop (`SmClassifyLoopIO`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ClassifyLoopIo {
    /// `m_pLoop`: the classified loop.
    pub loop_: Option<LoopId>,
    /// `m_tLoopuseType`.
    pub loopuse_type: LoopuseType,
    /// `m_eOrient`: [`OrientType::Same`] is counter-clockwise (the outer loop
    /// direction; upper domain for no-area loops), [`OrientType::Opposite`] clockwise.
    pub orient: OrientType,
    /// `m_bDegen_Loop`.
    pub degen_loop: Tri,
    /// `m_bArea_Loop`: a loop with area (not a no-area loop of a missing seam).
    pub area_loop: Tri,
    /// `m_eContainmentType`.
    pub containment: ContainmentType,
}

// ---- SmLoopProps ----------------------------------------------------------------------

/// The properties of one face loop (`SmLoopProps`).
#[derive(Debug, Clone, Copy, PartialEq)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean members, as tri-states
pub struct LoopProps {
    /// `m_cpLoop`.
    pub loop_: Option<LoopId>,
    /// `m_tLoopuseType`.
    pub loopuse_type: LoopuseType,
    /// `m_bVertexLoopOnPole`: for a vertex loop, whether its vertex is on a pole.
    pub vertex_loop_on_pole: Tri,
    /// `m_lEdgeCnt`.
    pub edge_cnt: u64,
    /// `m_lEdgeuseCnt`.
    pub edgeuse_cnt: u64,
    /// `m_bClosed3d`.
    pub closed_3d: Tri,
    /// `m_bClosedPtrs`.
    pub closed_ptrs: Tri,
    /// `m_bGoodClosed`: `closed_3d == closed_ptrs`.
    pub good_closed: Tri,
    /// `m_lSeamCrossingCntU`.
    pub seam_crossing_cnt_u: u64,
    /// `m_lSeamWindingCntU`.
    pub seam_winding_cnt_u: u64,
    /// `m_eWindingOrientU`.
    pub winding_orient_u: OrientType,
    /// `m_lSeamCrossingCntV`.
    pub seam_crossing_cnt_v: u64,
    /// `m_lSeamWindingCntV`.
    pub seam_winding_cnt_v: u64,
    /// `m_eWindingOrientV`.
    pub winding_orient_v: OrientType,
    /// `m_bDegen_Loop` (not set yet upstream).
    pub degen_loop: Tri,
    /// `m_bArea_Loop`.
    pub area_loop: Tri,
    /// `m_eContainmentType`.
    pub containment: ContainmentType,
    /// `m_eLoopOrient`.
    pub loop_orient: OrientType,
    /// `m_eDesiredLoopOrient`.
    pub desired_loop_orient: OrientType,
    /// `m_bGoodOrient`.
    pub good_orient: Tri,
}

impl Default for LoopProps {
    /// `SmLoopProps(ctx)`: [`LoopProps::reset`].
    fn default() -> Self {
        Self::new()
    }
}

impl LoopProps {
    /// `SmLoopProps(cpContext)`: every value unset.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            loop_: None,
            loopuse_type: LoopuseType::Unknown,
            vertex_loop_on_pole: Tri::Unsure,
            edge_cnt: UNDEF_ULONG,
            edgeuse_cnt: UNDEF_ULONG,
            closed_3d: Tri::Unsure,
            closed_ptrs: Tri::Unsure,
            good_closed: Tri::Unsure,
            seam_crossing_cnt_u: UNDEF_ULONG,
            seam_winding_cnt_u: UNDEF_ULONG,
            winding_orient_u: OrientType::Unknown,
            seam_crossing_cnt_v: UNDEF_ULONG,
            seam_winding_cnt_v: UNDEF_ULONG,
            winding_orient_v: OrientType::Unknown,
            degen_loop: Tri::Unsure,
            area_loop: Tri::Unsure,
            containment: ContainmentType::Unknown,
            loop_orient: OrientType::Unknown,
            desired_loop_orient: OrientType::Unknown,
            good_orient: Tri::Unsure,
        }
    }

    /// `SmLoopProps(cpLoop, cpContext)`: unset values for `loop_`.
    #[must_use]
    pub const fn for_loop(loop_: LoopId) -> Self {
        let mut p = Self::new();
        p.loop_ = Some(loop_);
        p
    }

    /// `ReSet`: every value unset.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// `SmLoopProps::SetProps`: sets the values of loop `loop_` marked `*` upstream (the
    /// type, edge and edge use counts, the closed flags, the seam crossing and winding
    /// counts and the area flag); the containment and orientation values are set later
    /// by `SetProps_Stage3`. `face_props` is the owner face's props after
    /// `SetProps_Stage2`.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a
    /// loop without loop use, a vertex loop without vertex, or an odd touch list;
    /// [`SolidError::Unported`] for `SmLoop::GetEdges`, `GetEdgeuses`, `IsClosed3d` and
    /// `IsClosedPtrs` (`topology.loopuse`).
    pub fn set_props<O: LoopObject + 'static>(
        &mut self,
        k: &Kernel,
        b: &Brep,
        loop_: LoopId,
        face_props: &FaceProps<O>,
    ) -> Result<()> {
        // init all values
        self.reset();

        // gather data (statuses ignored upstream: the callees return void)
        let edges = loop_edges(k, b, loop_)?;
        let edgeuses = loop_edgeuses(k, b, loop_)?;

        // set member values
        self.loop_ = Some(loop_);
        self.loopuse_type = loop_loopuse_type(b, loop_)?;

        // Get Loop Properties
        if self.loopuse_type == LoopuseType::Vertexuse {
            let point = loop_vertex_point(b, loop_)?;
            self.vertex_loop_on_pole = Tri::from(face_props.is_point3d_on_pole(point));
        }
        self.edge_cnt = edges.len() as u64;
        self.edgeuse_cnt = edgeuses.len() as u64;
        self.closed_3d = Tri::from(loop_is_closed_3d(k, b, loop_)?);
        self.closed_ptrs = Tri::from(loop_is_closed_ptrs(k, b, loop_)?);
        self.good_closed = Tri::from(self.closed_3d == self.closed_ptrs);

        // valid loops don't cross seams - they use them as part of the naturally
        // trimmed outer-loop boundary; an invalid loop crossing a surface seam is
        // missing a seam edge. How many times does the loop cross a U seam?
        let this = O::from_loop(loop_);
        if face_props.closed_u.is_true() {
            // get this loop's touch list for the U Seam classify crv
            let this_touches = get_connected_touches(Some(this), &face_props.done_touch_list_u);
            self.seam_crossing_cnt_u = (this_touches.len() as u64) / 2;
            let (cnt, orient) = get_winding_count(&this_touches)?;
            self.seam_winding_cnt_u = cnt;
            self.winding_orient_u = orient;
        } else {
            self.seam_crossing_cnt_u = 0;
            self.seam_winding_cnt_u = 0;
            self.winding_orient_u = OrientType::Unknown;
        }

        // How many times does the loop cross a V seam?
        if face_props.closed_v.is_true() {
            let this_touches = get_connected_touches(Some(this), &face_props.done_touch_list_v);
            self.seam_crossing_cnt_v = (this_touches.len() as u64) / 2;
            let (cnt, orient) = get_winding_count(&this_touches)?;
            self.seam_winding_cnt_v = cnt;
            self.winding_orient_v = orient;
        } else {
            self.seam_crossing_cnt_v = 0;
            self.seam_winding_cnt_v = 0;
            self.winding_orient_v = OrientType::Unknown;
        }

        // Is the loop an area or a no-area loop? (zero-area loops cross a seam an odd
        // number of times)
        self.area_loop =
            Tri::from(self.seam_crossing_cnt_u % 2 == 0 && self.seam_crossing_cnt_v % 2 == 0);
        Ok(())
    }

    /// `SmLoopProps::HasProblems`: whether the loop has any problem.
    #[must_use]
    pub fn has_problems(&self) -> bool {
        let mut b = false;
        b |= self.good_closed == Tri::False;
        b |= self.degen_loop == Tri::True;
        b |= self.area_loop == Tri::False;
        b |= self.seam_crossing_cnt_u > 0 || self.seam_crossing_cnt_v > 0;
        b |= self.containment == ContainmentType::NestedLoopEven
            || self.containment == ContainmentType::NestedLoopOdd;
        b |= self.good_orient == Tri::False;
        b
    }
}

// ---- SmLooptreeItem -------------------------------------------------------------------

/// Identifies a [`LooptreeItem`] within its [`Looptree`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ItemId(pub usize);

/// One node of the loop containment tree (`SmLooptreeItem`): an area loop, or a pair of
/// no-area loops (a loop and its partner), with the first child and next sibling.
/// `loop_props` index [`FaceProps::loop_props`]; `classify_loop_io` index the records of
/// `SmFace::ClassifyLoops`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LooptreeItem {
    /// `m_bPoleVertex`: the item is a pole vertex (no loop).
    pub pole_vertex: bool,
    /// `m_pLoop`.
    pub loop_: Option<LoopId>,
    /// `m_pLoopProps`.
    pub loop_props: Option<usize>,
    /// `m_pClassifyLoopIO`.
    pub classify_loop_io: Option<usize>,
    /// `m_bPartnerPoleVertex`.
    pub partner_pole_vertex: bool,
    /// `m_pPartnerLoop`.
    pub partner_loop: Option<LoopId>,
    /// `m_pPartnerLoopProps`.
    pub partner_loop_props: Option<usize>,
    /// `m_pPartnerClassifyLoopIO`.
    pub partner_classify_loop_io: Option<usize>,
    /// `m_pSibling`.
    pub sibling: Option<ItemId>,
    /// `m_pChild`.
    pub child: Option<ItemId>,
}

impl LooptreeItem {
    /// `SmLooptreeItem()` (`ReSetNoRecursion`): every value unset.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            pole_vertex: false,
            loop_: None,
            loop_props: None,
            classify_loop_io: None,
            partner_pole_vertex: false,
            partner_loop: None,
            partner_loop_props: None,
            partner_classify_loop_io: None,
            sibling: None,
            child: None,
        }
    }

    /// `SmLooptreeItem(pLoop, pLoopProps, pClassifyLoopIO)`: an area loop or the first
    /// of a no-area pair (`None` loop: a pole vertex); no child and no sibling.
    #[must_use]
    pub const fn with_loop(
        loop_: Option<LoopId>,
        loop_props: Option<usize>,
        classify_loop_io: Option<usize>,
    ) -> Self {
        let mut i = Self::new();
        i.pole_vertex = loop_.is_none();
        i.loop_ = loop_;
        i.loop_props = loop_props;
        i.classify_loop_io = classify_loop_io;
        i
    }

    /// The no-area pair constructor of `SmLooptreeItem`: the lower parameter loop and
    /// its upper parameter partner (`None`: a pole vertex).
    #[must_use]
    pub const fn with_partner(
        loop_: Option<LoopId>,
        loop_props: Option<usize>,
        classify_loop_io: Option<usize>,
        partner_loop: Option<LoopId>,
        partner_loop_props: Option<usize>,
        partner_classify_loop_io: Option<usize>,
    ) -> Self {
        let mut i = Self::with_loop(loop_, loop_props, classify_loop_io);
        i.partner_pole_vertex = partner_loop.is_none();
        i.partner_loop = partner_loop;
        i.partner_loop_props = partner_loop_props;
        i.partner_classify_loop_io = partner_classify_loop_io;
        i
    }

    /// `ReSetNoRecursion`: every value of this item unset.
    pub fn reset_no_recursion(&mut self) {
        *self = Self::new();
    }

    /// `IsNoArea_Pair`: the item holds a partner loop (or partner pole vertex).
    #[must_use]
    pub const fn is_no_area_pair(&self) -> bool {
        self.partner_loop.is_some() || self.partner_pole_vertex
    }

    /// `AddPartner`: adds the partner data (`None` loop: a pole vertex).
    pub fn add_partner(
        &mut self,
        partner_loop: Option<LoopId>,
        partner_props: Option<usize>,
        partner_io: Option<usize>,
    ) {
        self.partner_pole_vertex = partner_loop.is_none();
        self.partner_loop = partner_loop;
        self.partner_loop_props = partner_props;
        self.partner_classify_loop_io = partner_io;
    }

    /// The match test of `FindItem`: a pole vertex for a `None` loop, or the loop (or
    /// its partner).
    fn matches(&self, loop_: Option<LoopId>) -> bool {
        (self.pole_vertex && loop_.is_none())
            || self.loop_ == loop_
            || (self.partner_pole_vertex && loop_.is_none())
            || self.partner_loop == loop_
    }
}

/// What [`Looptree::find_item`] found: the item and its parent (`None`: the item is in
/// the top sibling list of the tree, parent is the root level).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FoundItem {
    /// The item found.
    pub item: ItemId,
    /// `rpParent`: the parent of the item, `None` when the search started at its
    /// level.
    pub parent: Option<ItemId>,
}

/// The loop containment tree (`m_pLooptreeRoot` and the items it reaches): an arena of
/// [`LooptreeItem`] linked by child and sibling ids.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Looptree {
    items: Vec<LooptreeItem>,
    root: Option<ItemId>,
}

impl Looptree {
    /// An empty tree.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            items: Vec::new(),
            root: None,
        }
    }

    /// Adds `item` to the arena (the first one becomes the root) and returns its id.
    pub fn push(&mut self, item: LooptreeItem) -> ItemId {
        let id = ItemId(self.items.len());
        self.items.push(item);
        if self.root.is_none() {
            self.root = Some(id);
        }
        id
    }

    /// `m_pLooptreeRoot`.
    #[must_use]
    pub const fn root(&self) -> Option<ItemId> {
        self.root
    }

    /// The item `id`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an id outside the tree.
    pub fn item(&self, id: ItemId) -> Result<&LooptreeItem> {
        self.items
            .get(id.0)
            .ok_or_else(|| null(OP_TREE, "item out of range"))
    }

    /// The item `id`, mutable.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an id outside the tree.
    pub fn item_mut(&mut self, id: ItemId) -> Result<&mut LooptreeItem> {
        self.items
            .get_mut(id.0)
            .ok_or_else(|| null(OP_TREE, "item out of range"))
    }

    /// The number of items.
    #[must_use]
    pub fn len(&self) -> usize {
        self.items.len()
    }

    /// Whether the tree has no item.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    /// `AddChild`: makes `new_child` the first child of `parent` (its sibling the old
    /// first child).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an id outside the tree.
    pub fn add_child(&mut self, parent: ItemId, new_child: ItemId) -> Result<()> {
        let old_child = self.item(parent)?.child;
        self.item_mut(new_child)?.sibling = old_child;
        self.item_mut(parent)?.child = Some(new_child);
        Ok(())
    }

    /// `AddSibling`: inserts `new_sibling` after `this` in its sibling list.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an id outside the tree.
    pub fn add_sibling(&mut self, this: ItemId, new_sibling: ItemId) -> Result<()> {
        let old_sibling = self.item(this)?.sibling;
        self.item_mut(new_sibling)?.sibling = old_sibling;
        self.item_mut(this)?.sibling = Some(new_sibling);
        Ok(())
    }

    /// `FindItem`: the item of `start`'s sibling list and descendants that holds `loop_`
    /// (or its partner; `None` finds a pole vertex), and its parent. Visits `start`,
    /// then its siblings in order, then the children of the last sibling back to
    /// `start`'s, as the recursion upstream does.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an id outside the tree, a sibling list that
    /// loops, or children nested deeper than [`MAX_LOOPTREE_DEPTH`].
    pub fn find_item(&self, start: ItemId, loop_: Option<LoopId>) -> Result<Option<FoundItem>> {
        self.find_item_at(start, loop_, 0)
    }

    fn find_item_at(
        &self,
        start: ItemId,
        loop_: Option<LoopId>,
        depth: usize,
    ) -> Result<Option<FoundItem>> {
        if depth > MAX_LOOPTREE_DEPTH {
            return Err(null(OP_TREE, "loop tree nested too deeply"));
        }

        // the sibling list from `start`: each item is tested before its siblings
        let mut chain: Vec<ItemId> = Vec::new();
        let mut at = Some(start);
        while let Some(id) = at {
            if chain.len() > self.items.len() {
                return Err(null(OP_TREE, "sibling list loops"));
            }
            let item = self.item(id)?;
            chain.push(id);
            if item.matches(loop_) {
                // found the item: parent unset (NULL) at this level
                return Ok(Some(FoundItem {
                    item: id,
                    parent: None,
                }));
            }
            at = item.sibling;
        }

        // then the children, from the last sibling back to `start`
        for &id in chain.iter().rev() {
            if let Some(child) = self.item(id)?.child {
                if let Some(found) = self.find_item_at(child, loop_, depth + 1)? {
                    // found the item in the child subtree
                    return Ok(Some(FoundItem {
                        item: found.item,
                        parent: found.parent.or(Some(id)),
                    }));
                }
            }
        }

        // not found here or in the child and sibling subtrees
        Ok(None)
    }
}

// ---- unported callees -----------------------------------------------------------------

/// `SmLoop::GetEdges(sEdges)`.
fn loop_edges(_k: &Kernel, b: &Brep, l: LoopId) -> Result<Vec<Option<EdgeId>>> {
    loopuse::loop_edges(b, l)
}

/// `SmLoop::GetEdgeuses(sEdgeuses)`.
fn loop_edgeuses(_k: &Kernel, b: &Brep, l: LoopId) -> Result<Vec<EdgeuseId>> {
    loopuse::loop_edgeuses(b, l)
}

/// `SmLoop::IsClosed3d()` (upstream's default arguments: `bCheckAllGaps` `TRUE`, no
/// outputs); a loop without loop use is closed.
pub fn loop_is_closed_3d(k: &Kernel, b: &Brep, l: LoopId) -> Result<bool> {
    Ok(loopuse::loop_is_closed_3d(k, b, l, true)?.is_none_or(|c| c.closed))
}

/// `SmLoop::IsClosedPtrs()`.
fn loop_is_closed_ptrs(_k: &Kernel, b: &Brep, l: LoopId) -> Result<bool> {
    loopuse::loop_is_closed_ptrs(b, l)
}

/// `m_pFace->GetVertices(sVertices)` (default arguments: no attribute filter, all
/// loops; co-ported in `query.face_p2`).
pub fn face_vertices(b: &Brep, f: FaceId) -> Result<Vec<VertexId>> {
    crate::query::face::p2::face_vertices(b, f, false, None)
}

/// The outputs of `SmFace::HasSeamProblem` that `SetProps_Stage2` stores.
#[derive(Debug, Clone, PartialEq)]
pub struct SeamProblem {
    /// `reCrossedSeam`.
    pub crossed: SurfParamType,
    /// `reMissingSeam`.
    pub missing: SurfParamType,
    /// `reNearMissSeam`.
    pub near_miss: SurfParamType,
}

/// `SmFace::HasSeamProblem` as `SetProps_Stage2` calls it (see
/// [`FaceProps::set_props_stage2_with`]): the face's seam classifications into `cu`,
/// `cv`, its raw and done touch lists into `props`, and the seam problem.
///
/// `C` is the caller's view of the face's B-rep ([`FaceBrep`]): `&Brep`, the B-rep
/// itself (`&mut Brep`) or classification objects over it.
pub type SeamProblemFn<'f, C, O> = dyn FnMut(
        &Kernel,
        &mut C,
        FaceId,
        &mut CurveClassification<O>,
        &mut CurveClassification<O>,
        &mut FaceProps<O>,
    ) -> Result<SeamProblem>
    + 'f;

/// The B-rep [`FaceProps::set_props_with_seam`] runs on: a private copy of it
/// (`Copy`, the temporary deviation of `query::face::p2`) or the B-rep itself.
pub enum PropsBrep<'a> {
    Copy(&'a Brep),
    InPlace(&'a mut Brep),
}

impl PropsBrep<'_> {
    pub fn brep(&self) -> &Brep {
        match self {
            Self::Copy(b) => b,
            Self::InPlace(b) => b,
        }
    }
}

/// `SmCurveClassification::ReSet()` of an existing seam classification.
pub fn curve_classification_reset<O: LoopObject + 'static>(
    k: &Kernel,
    c: &mut CurveClassification<O>,
) -> Result<()> {
    c.reset(k, &ResetOptions::default())
}

/// The out-params of `SmFace::ClassifyLoops` ([`crate::query::face::p4::classify_loops`]).
#[derive(Debug, Clone, PartialEq)]
pub struct ClassifyLoopsOut {
    /// `reClassifiable`.
    pub classifiable: HealNotYetFaceType,
    /// `rClassifyLoopIOs`: one record per target loop.
    pub classify_loop_ios: Vec<ClassifyLoopIo>,
    /// The zero-filled records `SmTArray` allocates past `rClassifyLoopIOs`' size (at
    /// least 16, in powers of two), which upstream's unchecked `rClassifyLoopIOs[i]`
    /// reads and writes for a touch's loop index past the target loops.
    pub classify_loop_io_slack: Vec<ClassifyLoopIo>,
    /// `reClassifyCrv_StartType`.
    pub start_type: CrvDirOnFaceType,
    /// `reClassifyCrv_StopType`.
    pub stop_type: CrvDirOnFaceType,
    /// `rOrderedNoAreaIndices`: the no-area loops, lowest domain to highest.
    pub ordered_no_area_indices: Vec<usize>,
    /// `rpLooptreeRoot`.
    pub looptree: Option<Looptree>,
}

impl Default for ClassifyLoopsOut {
    /// The values `SetProps_Stage3` initialises them with: no problem, no records,
    /// `SM_CD_UNINIT` types, no tree.
    fn default() -> Self {
        Self {
            classifiable: HealNotYetFaceType::NoProbs,
            classify_loop_ios: Vec::new(),
            classify_loop_io_slack: Vec::new(),
            start_type: CrvDirOnFaceType::Uninit,
            stop_type: CrvDirOnFaceType::Uninit,
            ordered_no_area_indices: Vec::new(),
            looptree: None,
        }
    }
}

/// `pLoop->GetLoopuse()->GetLoopuseType()`.
fn loop_loopuse_type(b: &Brep, l: LoopId) -> Result<LoopuseType> {
    let Some(lu) = b.loop_(l)?.loopuse else {
        return Err(null(OP_LOOP, "loop without loop use"));
    };
    Ok(match b.loopuse(lu)?.start {
        LoopuseStart::Unknown => LoopuseType::Unknown,
        LoopuseStart::Edgeuse(_) => LoopuseType::Edgeuse,
        LoopuseStart::Vertexuse(_) => LoopuseType::Vertexuse,
    })
}

/// `pLoop->GetLoopuse()->GetVertexuse()->GetVertex()->GetPoint()`.
fn loop_vertex_point(b: &Brep, l: LoopId) -> Result<Point3> {
    let Some(lu) = b.loop_(l)?.loopuse else {
        return Err(null(OP_LOOP, "loop without loop use"));
    };
    let LoopuseStart::Vertexuse(Some(vu)) = b.loopuse(lu)?.start else {
        return Err(null(OP_LOOP, "loop use without vertex use"));
    };
    let vu: VertexuseId = vu;
    let Some(v) = b.vertexuse(vu)?.vertex else {
        return Err(null(OP_LOOP, "vertex use without vertex"));
    };
    vertex_mod::point(b, v)
}

// ---- SmFaceProps ----------------------------------------------------------------------

/// The cached properties of one face (`SmFaceProps`), built in three stages
/// ([`PropStage`]) as the healer runs: the gap dependent values
/// ([`FaceProps::set_props_gaps`]), the values independent of edge use data
/// ([`FaceProps::set_props_stage2`]) and the loop values
/// ([`FaceProps::set_props_stage3`]).
#[derive(Debug, Clone)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean members, as tri-states
pub struct FaceProps<O: LoopObject + 'static> {
    /// `m_ePropStage`.
    pub prop_stage: PropStage,
    /// `m_bBadHasNotYetProb`.
    pub bad_has_not_yet_prob: Tri,
    /// `m_eNotYetFaceType`: the first unsupported problem found, if any.
    pub not_yet_face_type: HealNotYetFaceType,
    /// `m_bBadDegenFace`: the face is degenerate and will be squeezed.
    pub bad_degen_face: Tri,

    // SetProps(SM_PROPSTAGE_GAPS)
    /// `m_pFace`: the target face.
    pub face: Option<FaceId>,
    /// `m_lFaceIndx`: the face's index in the managing healer's face list.
    pub face_index: u64,
    /// `m_sZoneTol3d`: the tolerance as changed by the healer.
    pub zone_tol_3d: f64,
    /// `m_sOrigZoneTol3d`: the tolerance as given to the healer.
    pub orig_zone_tol_3d: f64,
    /// `m_bBadSmallZoneTol3d`: the original tolerance is below the desired one.
    pub bad_small_zone_tol_3d: Tri,
    /// `m_bBadLargeZoneTol3d`: the original tolerance is above the desired one.
    pub bad_large_zone_tol_3d: Tri,

    // SetProps(SM_PROPSTAGE_2)
    /// `m_cpSurface != NULL`: the face's surface has been read.
    pub has_surface: bool,
    /// `m_sNaturalUVDomain`: the natural domain of the face's surface.
    pub natural_uv_domain: crate::geom::extent2d::Extent2d,
    /// `m_eSheet`.
    pub sheet: MixedLinkType,
    /// `m_bClosedU`.
    pub closed_u: Tri,
    /// `m_bClosedV`.
    pub closed_v: Tri,
    /// `m_bClosedSurf`: a torus or a sphere.
    pub closed_surf: Tri,
    /// `m_eClosedValU`.
    pub closed_val_u: crate::geom::geom_utility::p2::ContinuityType,
    /// `m_eClosedValV`.
    pub closed_val_v: crate::geom::geom_utility::p2::ContinuityType,
    /// `m_ePoles`.
    pub poles_link: MixedLinkType,
    /// `m_lPoles`: `SM_SS_NONE` or an or-of the singular sides.
    pub poles: u64,
    /// `m_lApproxPoles`.
    pub approx_poles: u64,
    /// `m_lNoVertexPoles`: the poles no vertex marks.
    pub no_vertex_poles: u64,
    /// `m_sPolePoints`: `[UMinPole, VMinPole, UMaxPole, VMaxPole]`.
    pub pole_points: Vec<Point3>,
    /// `m_sPoleNormals`: the pole normals in the same order.
    pub pole_normals: Vec<Vec3>,
    /// `m_lBadFlatCorners`: `SM_FC_NONE` or an or-of the flat corners.
    pub bad_flat_corners: u64,
    /// `m_sFlatCornerPoints`: `[UMinVMin, UMinVMax, UMaxVMin, UMaxVMax]`.
    pub flat_corner_points: Vec<Point3>,
    /// `m_pCrvClassU`: the U seam classification (set when the surface is closed in U).
    pub crv_class_u: Option<CurveClassification<O>>,
    /// `m_sRawTouchListU`.
    pub raw_touch_list_u: Vec<TouchData<O>>,
    /// `m_sDoneTouchListU`.
    pub done_touch_list_u: Vec<TouchData<O>>,
    /// `m_pCrvClassV`.
    pub crv_class_v: Option<CurveClassification<O>>,
    /// `m_sRawTouchListV`.
    pub raw_touch_list_v: Vec<TouchData<O>>,
    /// `m_sDoneTouchListV`.
    pub done_touch_list_v: Vec<TouchData<O>>,
    /// Not upstream: whether anything reads the seams' touch lists after
    /// [`crate::topology::face::p4::has_seam_problem_mut`] fills them (`true`, as
    /// upstream always fills them). `false` only on the properties `HasSeamProblem` makes
    /// for itself and drops, whose lists only its doubly periodic cases read: the seam
    /// classifications then skip `GetLoopCrossings` on a surface periodic in one direction.
    pub touch_lists_read: bool,
    /// `m_bBadCrossedPole`: one interior pole crossing is cached (after splitting,
    /// Stage 2 finds the next crossing).
    pub bad_crossed_pole: Tri,
    /// `m_pCrossedPoleEdge`: the boundary edge of the cached crossing.
    pub crossed_pole_edge: Option<EdgeId>,
    /// `m_dCrossedPoleParameter`: the split parameter on [`FaceProps::crossed_pole_edge`].
    pub crossed_pole_parameter: f64,
    /// `m_bBadCrossedSeam`.
    pub bad_crossed_seam: Tri,
    /// `m_eBadCrossedSeam`.
    pub bad_crossed_seam_dir: SurfParamType,
    /// `m_bBadMissingSeam`.
    pub bad_missing_seam: Tri,
    /// `m_eBadMissingSeam`.
    pub bad_missing_seam_dir: SurfParamType,
    /// `m_bBadNearMissSeam`.
    pub bad_near_miss_seam: Tri,
    /// `m_eBadNearMissSeam`.
    pub bad_near_miss_seam_dir: SurfParamType,

    /// `m_eBeenThroughMoveSeam`.
    pub been_through_move_seam: TriedLinkType,
    /// `m_eBeenThroughSplitEdgesAtSeam`.
    pub been_through_split_edges_at_seam: TriedLinkType,
    /// `m_eBeenThroughSplitFacesAtSeam`.
    pub been_through_split_faces_at_seam: TriedLinkType,

    // SetProps(SM_PROPSTAGE_3)
    /// `m_pLooptreeRoot`: the loop containment tree.
    pub looptree: Option<Looptree>,
    /// `m_sLoopProps`: one per face loop.
    pub loop_props: Vec<LoopProps>,
    /// `m_lClosedLoopCnt`.
    pub closed_loop_cnt: u64,
    /// `m_lOuterLoopCnt`: one is required, more are bad.
    pub outer_loop_cnt: u64,
    /// `m_bBadLoopProblems`: the face has at least one loop problem.
    pub bad_loop_problems: Tri,
    /// `m_bBadOuterLoopOrder`: the first loop is not an outer loop.
    pub bad_outer_loop_order: Tri,
    /// `m_lBadOrient_LoopCnt`.
    pub bad_orient_loop_cnt: u64,
    /// `m_lBadNoArea_LoopCnt`.
    pub bad_no_area_loop_cnt: u64,
    /// `m_lBadNested_LoopCnt`.
    pub bad_nested_loop_cnt: u64,
    /// `m_bBadUnpairedNoArea_Loop`.
    pub bad_unpaired_no_area_loop: Tri,
    /// `m_lBadClosed3d_LoopCnt`.
    pub bad_closed_3d_loop_cnt: u64,
    /// `m_lBadClosedPtr_LoopCnt`.
    pub bad_closed_ptr_loop_cnt: u64,
    /// `m_lBadMissingPoles`.
    pub bad_missing_poles: u64,
}

impl<O: LoopObject + 'static> Default for FaceProps<O> {
    fn default() -> Self {
        Self::new()
    }
}

impl<O: LoopObject + 'static> FaceProps<O> {
    /// `SmFaceProps(cpContext)`: `ReSet(SM_PROPSTAGE_0)` of a props object with no
    /// face.
    #[must_use]
    pub fn new() -> Self {
        let mut p = Self {
            prop_stage: PropStage::Stage0,
            bad_has_not_yet_prob: Tri::False,
            not_yet_face_type: HealNotYetFaceType::NoProbs,
            bad_degen_face: Tri::Unsure,
            face: None,
            face_index: UNDEF_ULONG,
            zone_tol_3d: crate::math::UNDEF_DOUBLE,
            orig_zone_tol_3d: crate::math::UNDEF_DOUBLE,
            bad_small_zone_tol_3d: Tri::Unsure,
            bad_large_zone_tol_3d: Tri::Unsure,
            has_surface: false,
            natural_uv_domain: crate::geom::extent2d::Extent2d::new(),
            sheet: MixedLinkType::Undef,
            closed_u: Tri::Unsure,
            closed_v: Tri::Unsure,
            closed_surf: Tri::Unsure,
            closed_val_u: crate::geom::geom_utility::p2::ContinuityType::Undefined,
            closed_val_v: crate::geom::geom_utility::p2::ContinuityType::Undefined,
            poles_link: MixedLinkType::Undef,
            poles: UNDEF_ULONG,
            approx_poles: UNDEF_ULONG,
            no_vertex_poles: UNDEF_ULONG,
            pole_points: Vec::new(),
            pole_normals: Vec::new(),
            bad_flat_corners: UNDEF_ULONG,
            flat_corner_points: Vec::new(),
            crv_class_u: None,
            raw_touch_list_u: Vec::new(),
            done_touch_list_u: Vec::new(),
            crv_class_v: None,
            raw_touch_list_v: Vec::new(),
            done_touch_list_v: Vec::new(),
            touch_lists_read: true,
            bad_crossed_pole: Tri::False,
            crossed_pole_edge: None,
            crossed_pole_parameter: 0.0,
            bad_crossed_seam: Tri::False,
            bad_crossed_seam_dir: SurfParamType::Unknown,
            bad_missing_seam: Tri::False,
            bad_missing_seam_dir: SurfParamType::Unknown,
            bad_near_miss_seam: Tri::False,
            bad_near_miss_seam_dir: SurfParamType::Unknown,
            been_through_move_seam: TriedLinkType::None,
            been_through_split_edges_at_seam: TriedLinkType::None,
            been_through_split_faces_at_seam: TriedLinkType::None,
            looptree: None,
            loop_props: Vec::new(),
            closed_loop_cnt: UNDEF_ULONG,
            outer_loop_cnt: UNDEF_ULONG,
            bad_loop_problems: Tri::Unsure,
            bad_outer_loop_order: Tri::Unsure,
            bad_orient_loop_cnt: UNDEF_ULONG,
            bad_no_area_loop_cnt: UNDEF_ULONG,
            bad_nested_loop_cnt: UNDEF_ULONG,
            bad_unpaired_no_area_loop: Tri::Unsure,
            bad_closed_3d_loop_cnt: UNDEF_ULONG,
            bad_closed_ptr_loop_cnt: UNDEF_ULONG,
            bad_missing_poles: UNDEF_ULONG,
        };
        // init all member values to uninit values
        p.reset(PropStage::Stage0);
        p
    }

    /// `SmFaceProps(pFace, lFaceIndx, cpContext)`: [`FaceProps::new`] with the face and
    /// its index set.
    #[must_use]
    pub fn for_face(face: FaceId, face_index: u64) -> Self {
        let mut p = Self::new();
        p.face = Some(face);
        p.face_index = face_index;
        p
    }

    /// `IsPeriodicU`: closed in U with at least C0 continuity across the seam.
    #[must_use]
    pub fn is_periodic_u(&self) -> bool {
        self.closed_u.is_true() && (self.closed_val_u as i32) >= 2
    }

    /// `IsPeriodicV`.
    #[must_use]
    pub fn is_periodic_v(&self) -> bool {
        self.closed_v.is_true() && (self.closed_val_v as i32) >= 2
    }

    /// `HasNotYetProblems`.
    #[must_use]
    pub fn has_not_yet_problems(&self) -> bool {
        self.not_yet_face_type != HealNotYetFaceType::NoProbs
    }

    /// `ReSet`: clears all values from stage `clear` on (`SM_PROPSTAGE_0` everything,
    /// `SM_PROPSTAGE_GAPS` the gap values and later, `SM_PROPSTAGE_2` the stage 2
    /// values and later, `SM_PROPSTAGE_3` the stage 3 values).
    pub fn reset(&mut self, clear: PropStage) {
        use crate::geom::geom_utility::p2::ContinuityType;

        // Clear General Properties
        self.prop_stage = if clear <= PropStage::Stage0 || clear <= PropStage::Gaps {
            PropStage::Stage0
        } else if clear <= PropStage::Stage2 {
            PropStage::Gaps
        } else if clear <= PropStage::Stage3 {
            PropStage::Stage2
        } else {
            self.prop_stage
        };
        self.bad_has_not_yet_prob = Tri::False;
        self.not_yet_face_type = HealNotYetFaceType::NoProbs;
        self.bad_degen_face = Tri::Unsure;

        // when asked - clear SetState1 _Props values
        if clear <= PropStage::Gaps {
            self.face = None;
            self.face_index = UNDEF_ULONG;
            self.zone_tol_3d = crate::math::UNDEF_DOUBLE;
            self.orig_zone_tol_3d = crate::math::UNDEF_DOUBLE;
            self.bad_small_zone_tol_3d = Tri::Unsure;
            self.bad_large_zone_tol_3d = Tri::Unsure;
        }

        // when asked - clear SetProps_BeforeSplitEdge values
        if clear <= PropStage::Stage2 {
            self.has_surface = false;
            self.natural_uv_domain.init();
            self.sheet = MixedLinkType::Undef;
            self.closed_u = Tri::Unsure;
            self.closed_v = Tri::Unsure;
            self.closed_surf = Tri::Unsure;
            self.closed_val_u = ContinuityType::Undefined;
            self.closed_val_v = ContinuityType::Undefined;

            // Singular pFace->Surface classification
            self.poles_link = MixedLinkType::Undef;
            self.poles = UNDEF_ULONG;
            self.approx_poles = UNDEF_ULONG;
            self.no_vertex_poles = UNDEF_ULONG;
            self.pole_points = vec![Vec3::UNDEF; 4];
            self.pole_normals = vec![Vec3::UNDEF; 4];
            self.bad_flat_corners = UNDEF_ULONG;
            self.flat_corner_points = vec![Vec3::UNDEF; 4];

            // when pFace->Surface is closed the seam classifications are set by
            // SetProps_Stage2
            if self.crv_class_u.take().is_some() {
                self.raw_touch_list_u.clear();
                self.done_touch_list_u.clear();
            }
            if self.crv_class_v.take().is_some() {
                self.raw_touch_list_v.clear();
                self.done_touch_list_v.clear();
            }
            self.bad_crossed_pole = Tri::False;
            self.crossed_pole_edge = None;
            self.crossed_pole_parameter = 0.0;
            self.bad_crossed_seam = Tri::False;
            self.bad_crossed_seam_dir = SurfParamType::Unknown;
            self.bad_missing_seam = Tri::False;
            self.bad_missing_seam_dir = SurfParamType::Unknown;
            self.bad_near_miss_seam = Tri::False;
            self.bad_near_miss_seam_dir = SurfParamType::Unknown;

            // Stage 3 loop classification must retain the earlier crossing-repair result.
            self.been_through_split_edges_at_seam = TriedLinkType::None;
        }

        self.been_through_move_seam = TriedLinkType::None;
        self.been_through_split_faces_at_seam = TriedLinkType::None;

        // when asked - clear SetProps_AfterSplitEdge values
        if clear <= PropStage::Stage3 {
            self.looptree = None;
            self.loop_props.clear();
            self.closed_loop_cnt = UNDEF_ULONG;
            self.outer_loop_cnt = UNDEF_ULONG;
            self.bad_outer_loop_order = Tri::Unsure;
            self.bad_orient_loop_cnt = UNDEF_ULONG;
            self.bad_no_area_loop_cnt = UNDEF_ULONG;
            self.bad_nested_loop_cnt = UNDEF_ULONG;
            self.bad_unpaired_no_area_loop = Tri::Unsure;
            self.bad_closed_3d_loop_cnt = UNDEF_ULONG;
            self.bad_closed_ptr_loop_cnt = UNDEF_ULONG;
            self.bad_missing_poles = UNDEF_ULONG;
            self.bad_loop_problems = Tri::Unsure;
        }
    }

    /// `HasProps_Stage1` (the asserts are compiled out): the gap values have been set.
    #[must_use]
    pub fn has_props_stage1(&self, _face: Option<FaceId>) -> bool {
        self.prop_stage >= PropStage::Gaps
    }

    /// `HasProps_Stage2`: the stage 2 values have been set for `face`.
    #[must_use]
    pub fn has_props_stage2(&self, face: Option<FaceId>) -> bool {
        self.prop_stage >= PropStage::Stage2 && self.face == face
    }

    /// `HasProps_Stage3`: the stage 3 values have been set for `face`.
    #[must_use]
    pub fn has_props_stage3(&self, face: Option<FaceId>) -> bool {
        self.prop_stage >= PropStage::Stage3 && self.face == face
    }

    /// `HasProps(ePropStage, cpFace)`.
    #[must_use]
    pub fn has_props(&self, stage: PropStage, face: Option<FaceId>) -> bool {
        match stage {
            PropStage::Gaps => self.has_props_stage1(face),
            PropStage::Stage2 => self.has_props_stage2(face),
            PropStage::Stage3 => self.has_props_stage3(face),
            _ => self.face == face,
        }
    }

    /// `SetProps_Gaps`: sets the face, its index, the zone tolerances and the bad
    /// tolerance flags (after `Fix_CoinEdges`).
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling face id.
    pub fn set_props_gaps(
        &mut self,
        k: &Kernel,
        b: &Brep,
        face: FaceId,
        face_index: u64,
        _exe_heal_op: HealerOpType,
    ) -> Result<()> {
        // no work - already done or being done
        if self.prop_stage >= PropStage::GapsA {
            return Ok(());
        }

        // Init props about to be computed - also resets SM_PROPSTAGE_2 and 3 values
        self.reset(PropStage::Gaps);

        // increment PropState here - prevent possible infinite loops
        self.prop_stage = PropStage::GapsA;

        // locals and queries
        self.face = Some(face); // forward ptr: FaceProps->Face
        self.face_index = face_index;

        // SmTol::GetZoneTol3d(m_pFace): the face's tolerance (SM_USE_OLDTOL)
        self.zone_tol_3d = face_p2::tolerance(b, face)?;
        if self.orig_zone_tol_3d == crate::math::UNDEF_DOUBLE {
            self.orig_zone_tol_3d = self.zone_tol_3d;
        }

        // CalcZone is the desired tolerance for an object with the current gaps
        // (upstream asks the B-rep's context, there this model's: the zone tolerance
        // of this B-rep's own model size estimate)
        let calc_zone_tol_3d = brep_size_zone_tol_3d(k, b);

        // ZoneTol3d for current Gap3d sizes
        self.bad_small_zone_tol_3d = Tri::from(self.zone_tol_3d <= calc_zone_tol_3d - EFF_ZERO);
        self.bad_large_zone_tol_3d = Tri::from(self.zone_tol_3d >= calc_zone_tol_3d + EFF_ZERO);

        // all done
        self.prop_stage = PropStage::Gaps;
        Ok(())
    }

    /// `SetProps_Stage2`'s pole-crossing search: the first boundary edge of `face` whose
    /// interior passes through a pole no vertex marks, cached with its split parameter.
    pub fn find_crossed_pole(&mut self, k: &Kernel, b: &Brep, face: FaceId) -> Result<()> {
        let edges = face_p4::edges(b, face, None, false, None)?;
        let face_tol = zone_tol3d(k, face_p2::tolerance(b, face)?);
        let sides = [SS_UMIN, SS_VMIN, SS_UMAX, SS_VMAX];

        // for every pole
        for (pole_index, &pole) in self.pole_points.iter().enumerate() {
            if self.bad_crossed_pole.is_true() {
                break;
            }

            // no work unless pole is not marked with a vertex
            if sides
                .get(pole_index)
                .is_some_and(|&side| (self.no_vertex_poles & side) == 0)
            {
                continue;
            }

            // for every edge on this face
            for &edge in &edges {
                // loop locals
                let tol = xsect_tol_3d_from_zones(
                    k,
                    zone_tol3d(k, edge_mod::tolerance(b, edge)?),
                    face_tol,
                );
                let interval = edge_mod::interval(b, edge)?;

                let (start_vertex, end_vertex) = edge_mod::start_end_vertices(b, edge)?;
                let start_vertex =
                    start_vertex.ok_or_else(|| null(OP_STAGE2, "edge without start vertex"))?;
                let end_vertex =
                    end_vertex.ok_or_else(|| null(OP_STAGE2, "edge without end vertex"))?;
                let start_tol = xsect_tol_3d_from_zones(
                    k,
                    zone_tol3d(k, vertex_mod::tolerance(b, start_vertex)?),
                    face_tol,
                );
                let end_tol = xsect_tol_3d_from_zones(
                    k,
                    zone_tol3d(k, vertex_mod::tolerance(b, end_vertex)?),
                    face_tol,
                );

                if vertex_mod::point(b, start_vertex)?.distance(pole) <= start_tol
                    || vertex_mod::point(b, end_vertex)?.distance(pole) <= end_tol
                {
                    continue;
                }

                // Drop the pole to the edge curve. INTERSECT will be faster than MINIMIZE
                // by culling out points that are too far away. (`SE`: a failing status
                // is ignored, read as no drop point.)
                let curve = edge_mod::curve(b, edge)?
                    .ok_or_else(|| null(OP_STAGE2, "edge without curve"))?;
                let drop = ignored(curve.drop_point(
                    k,
                    &interval,
                    pole,
                    None,
                    tol,
                    None,
                    SolverOperation::Intersect,
                ))?
                .unwrap_or_default();

                if drop.success
                    && drop.distance <= tol
                    && drop.parameter > interval.min()
                    && drop.parameter < interval.max()
                {
                    self.bad_crossed_pole = Tri::True;
                    self.crossed_pole_edge = Some(edge);
                    self.crossed_pole_parameter = drop.parameter;
                    break;
                }
            }
        }
        Ok(())
    }

    /// Refresh closure-dependent properties when the healer has changed the
    /// edge or vertex tolerances. Reuse the classification only if the same
    /// loops still participate in it.
    pub fn refresh_cached_loop_closure(&mut self, k: &Kernel, b: &Brep, face: FaceId) -> Result<bool> {
        if self.prop_stage != PropStage::Stage3 || self.face != Some(face) {
            return Ok(false);
        }
        let loops = face_p2::loops(b, face, false, None)?;
        if loops.len() != self.loop_props.len() {
            return Ok(false);
        }
        let mut closure = Vec::new();
        for (&id, lp) in loops.iter().zip(&self.loop_props) {
            if lp.loop_ != Some(id) {
                return Ok(false);
            }
            let closed_3d = Tri::from(loop_is_closed_3d(k, b, id)?);
            let closed_ptrs = Tri::from(loop_is_closed_ptrs(k, b, id)?);
            if lp.loopuse_type != LoopuseType::Vertexuse
                && (lp.closed_3d.is_true() || lp.closed_ptrs.is_true())
                    != (closed_3d.is_true() || closed_ptrs.is_true())
            {
                return Ok(false);
            }
            closure.push((closed_3d, closed_ptrs));
        }
        let mut changed = false;
        let (mut bad_3d, mut bad_ptrs) = (0u64, 0u64);
        for (lp, (closed_3d, closed_ptrs)) in self.loop_props.iter_mut().zip(closure) {
            changed |= lp.closed_3d != closed_3d || lp.closed_ptrs != closed_ptrs;
            lp.closed_3d = closed_3d;
            lp.closed_ptrs = closed_ptrs;
            lp.good_closed = Tri::from(closed_3d == closed_ptrs);
            if lp.containment != ContainmentType::WireLoop && lp.good_closed == Tri::False {
                if closed_3d == Tri::False {
                    bad_3d += 1;
                } else {
                    bad_ptrs += 1;
                }
            }
        }
        if changed {
            self.bad_closed_3d_loop_cnt = bad_3d;
            self.bad_closed_ptr_loop_cnt = bad_ptrs;
            self.bad_loop_problems = Tri::from(self.has_problems(4));
        }
        Ok(true)
    }

    /// The loop-props loop of `SetProps_Stage3`: sets every loop's props and collects
    /// the closed loops; marks open loops as wire loops.
    pub fn build_loop_props(
        &self,
        k: &Kernel,
        b: &Brep,
        loops: &[LoopId],
        loop_props: &mut [LoopProps],
        closed_loops: &mut Vec<LoopId>,
    ) -> Result<()> {
        for (ii, &p_loop) in loops.iter().enumerate() {
            let lp = loop_props
                .get_mut(ii)
                .ok_or_else(|| null(OP_STAGE3, "loop props out of range"))?;

            // Set Loop props (the status is ignored upstream: it always succeeds)
            lp.set_props(k, b, p_loop, self)?;

            // accumulate closed loops and mark open loops as wires
            if lp.loopuse_type == LoopuseType::Vertexuse {
                // include vertex loops when the vertex is on a pole and the pole is on
                // a missing seam edge
                if (lp.seam_crossing_cnt_u > 0 || lp.seam_crossing_cnt_v > 0)
                    && lp.vertex_loop_on_pole.is_true()
                {
                    closed_loops.push(p_loop);
                }
            } else if lp.closed_3d.is_true() || lp.closed_ptrs.is_true() {
                closed_loops.push(p_loop);
            } else {
                lp.containment = ContainmentType::WireLoop;
            }
        }
        Ok(())
    }

    /// `m_sLoopProps[ii]` is a wire loop or a vertex loop (skipped when matching the
    /// classification records).
    pub fn loop_skipped_in_classify(&self, ii: usize) -> Result<bool> {
        let lp = at(&self.loop_props, ii, OP_STAGE3)?;
        Ok(
            lp.containment == ContainmentType::WireLoop
                || lp.loopuse_type == LoopuseType::Vertexuse,
        )
    }

    /// `m_sLoopProps[ii]` is a wire loop.
    pub fn loop_wire(&self, ii: usize) -> Result<bool> {
        Ok(at(&self.loop_props, ii, OP_STAGE3)?.containment == ContainmentType::WireLoop)
    }

    /// `IsPoint3dOnPole`: whether `point` is within the face's zone tolerance of a
    /// surface pole. Uses `m_sZoneTol3d`, `m_lPoles` and `m_sPolePoints`.
    #[must_use]
    pub fn is_point3d_on_pole(&self, point: Point3) -> bool {
        // init output
        let mut rtn = false;

        // Points within ZoneTol3d of a pole location are on the pole
        if self.poles != 0 {
            let zone_tol_3d_sq = self.zone_tol_3d * self.zone_tol_3d;
            let sides = [SS_UMIN, SS_VMIN, SS_UMAX, SS_VMAX];
            for (i, &side) in sides.iter().enumerate() {
                let hit = (self.poles & side) != 0
                    && self
                        .pole_points
                        .get(i)
                        .is_some_and(|p| (*p - point).length_squared() < zone_tol_3d_sq);
                rtn |= hit;
            }
        }
        rtn
    }

    /// `HasProblems(lBitArray)`: whether the props show a problem. `bits` is an or-of
    /// `1` post `SetProps_Gaps`, `2` post `SetProps_Stage2` and `4` post
    /// `SetProps_Stage3` problems (upstream default `7`).
    #[must_use]
    pub fn has_problems(&self, bits: u64) -> bool {
        // return val
        let mut prob = false;

        // NotYet supported Face problem
        prob |= self.not_yet_face_type != HealNotYetFaceType::NoProbs;

        // SetProps(SM_PROPSTAGE_GAPS) problem list
        if self.prop_stage >= PropStage::Gaps && (bits & 1) != 0 {
            prob |= self.bad_small_zone_tol_3d.is_true();
            prob |= self.bad_large_zone_tol_3d.is_true();
        }

        // SetProps(SM_PROPSTAGE_2) problem list
        if self.prop_stage >= PropStage::Stage2 && (bits & 2) != 0 {
            prob |= self.sheet == MixedLinkType::Prob;
            prob |= self.poles_link == MixedLinkType::Prob;
            prob |= (self.bad_flat_corners & FC_UMIN_VMIN) != 0
                || (self.bad_flat_corners & FC_UMIN_VMAX) != 0
                || (self.bad_flat_corners & FC_UMAX_VMIN) != 0
                || (self.bad_flat_corners & FC_UMAX_VMAX) != 0;
            prob |= self.bad_crossed_pole.is_true();
            prob |= self.bad_crossed_seam.is_true();
            prob |= self.bad_missing_seam.is_true();
            // NOT yet - needed later when Fix_BadGaps() gets built: bad_near_miss_seam
        }

        // SetProps(SM_PROPSTAGE_3) problem list
        if self.prop_stage >= PropStage::Stage3 && (bits & 4) != 0 {
            prob |= self.outer_loop_cnt != 1;

            // don't check m_bBadLoopProblems - it's just the union of these problems
            prob |= self.bad_outer_loop_order.is_true();
            prob |= self.bad_orient_loop_cnt > 0;
            prob |= self.bad_no_area_loop_cnt > 0;
            prob |= self.bad_nested_loop_cnt > 0;
            prob |= self.bad_unpaired_no_area_loop.is_true();
            prob |= self.bad_closed_3d_loop_cnt > 0;
            prob |= self.bad_closed_ptr_loop_cnt > 0;
            prob |= self.bad_missing_poles > 0;
        }

        // all done
        prob
    }
}

/// `SM_ERR_NOTYET_HEAL_FACE` as an error ([`HealFailure::NotYetHealable`]).
pub fn not_yet_heal_face(operation: &'static str) -> SolidError {
    SolidError::heal(operation, HealFailure::NotYetHealable)
}

/// Returns `r`'s error when it is [`SolidError::Unported`] (a status upstream
/// overwrites with the next stage's otherwise).
pub fn keep_unported(r: &Result<()>) -> Result<()> {
    match r {
        Err(e) if e.is_unported_or_cancelled() => Err(e.clone()),
        _ => Ok(()),
    }
}
