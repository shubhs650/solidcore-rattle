// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::ids` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::blend::ids::*;

/// `SmFilletErrorType`: where a fillet failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FilletErrorType {
    /// `SM_FILERR_OK`.
    #[default]
    Ok = 0,
    /// `SM_FILERR_EXEC_UNINITIALIZED`.
    ExecUninitialized = 1,
    /// `SM_FILERR_INVALID_INPUT`.
    InvalidInput = 2,
    /// `SM_FILERR_VERTEX_PROBLEM`.
    VertexProblem = 3,
    /// `SM_FILERR_EDGE_PROBLEM`.
    EdgeProblem = 4,
    /// `SM_FILERR_BAD_INT`.
    BadInt = 5,
    /// `SM_FILERR_BAD_TRIM`.
    BadTrim = 6,
    /// `SM_FILERR_BAD_MERGE`.
    BadMerge = 7,
    /// Not an upstream code (the pin's enum ends at `SM_FILERR_BAD_MERGE`). The "blend does not
    /// fit its faces" refusal of the SolidCraft opt-ins (the `fixes.fillet_refuse_*` flags that
    /// refuse a blend larger than its faces). Only those opt-ins record it; with them off the port
    /// reports pin codes only.
    NoRoom = 8,
    /// `SM_FILERR_CORNER_UNSUPPORTED` (SolidCraft change, tangency-labs/smlib@a73cf5e): a
    /// filleted vertex no `SmFilletCorner` type handles. This port keeps its existing codes
    /// 0..=8 (pinned 0..=7 plus `NoRoom` = 8) and gives the new code 9; the fork's enum has
    /// `SM_FILERR_NOT_EXACT` = 9 and its
    /// `SM_FILERR_CORNER_UNSUPPORTED` = 10, but this port defines no `NOT_EXACT` code. It is
    /// not the C API's `SMLIB_ERR_CORNER_UNSUPPORTED` (-1111), which is a capi status and has
    /// no mapping here. `CreateFilletCorners` records it for a vertex no corner type
    /// handles (WR-513, #1469).
    CornerUnsupported = 9,
    /// `SM_FILERR_NOT_EXACT` (SolidCraft change, tangency-labs/smlib@8ba4667, WR-631): a cliff
    /// overflow whose removal region cannot be closed exactly (a boundary edge on no single
    /// face's surface, a side edge that is not a line). The fork numbers it 9 (and
    /// `SM_FILERR_CORNER_UNSUPPORTED` 10); this port, whose code 9 is already
    /// [`FilletErrorType::CornerUnsupported`], gives it 10. Only the cliff
    /// overflow records it.
    NotExact = 10,
    /// `SM_FILERR_OVERFLOW_FIRST` (SolidCraft change, tangency-labs/smlib@241f7ba, WR-634):
    /// `CreateFilletBrep` stopped after classifying the rails, building nothing
    /// (`SetClassifyOnly`, or `SetOverflowFirst` when blends of several edges overflow
    /// across cliffs); `GetOverflowEdges` holds the edges whose blends overflow. The fork
    /// numbers it one past its `SM_FILERR_CORNER_UNSUPPORTED` (11); this port gives it 11,
    /// after its own [`FilletErrorType::NotExact`]. Only the session's
    /// `set_overflow_first`/`set_classify_only` record it.
    OverflowFirst = 11,
}
