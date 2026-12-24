// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::definition_check` has in this crate, besides all that the crates below have under this name.


use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeValue, Behavior, TagData};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::{Brep, FaceId};

/// The corner events of [`crate::blend::blend_corner`], as the kind of the faces a corner
/// makes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CornerKind {
    /// The corner ball's patch (`SM_BCE_BALL`).
    Ball,
    /// The setback fill (`SM_BCE_SETBACK`).
    Setback,
    /// An End's faces (`SM_BCE_END`).
    End,
    /// A Join's faces (`SM_BCE_JOIN`).
    Join,
    /// A Mitred Turn's faces (`SM_BCE_TURN`, `SM_BT_MITRE`).
    Mitre,
    /// A Swept Turn's faces (`SM_BCE_TURN`, `SM_BT_SWEPT`).
    Swept,
    /// A Mixed corner's faces (`SM_BCE_MIXED`).
    Mixed,
    /// The chamfer event's faces (not the fork's; WR-716, #2345): a Facet's plane, or a
    /// corner patch's bilinear quadrilaterals round the crossings' centroid.
    Chamfer,
    /// A corner the blend corner does not build: the pinned corner hierarchy
    /// (`SmFilletCorner` and its subclasses, #2400), or a blend corner of no event.
    Pinned,
}

impl CornerKind {

    /// The kind's name, as the ledger writes it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Ball => "ball",
            Self::Setback => "setback",
            Self::End => "end",
            Self::Join => "join",
            Self::Mitre => "mitre",
            Self::Swept => "swept",
            Self::Mixed => "mixed",
            Self::Chamfer => "chamfer",
            Self::Pinned => "pinned",
        }
    }
}

/// What made a blend face.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum BlendFaceKind {
    /// A traced round: a circular, blend-curve or Gⁿ section along its trace.
    Round,
    /// A round built by its exact class (`fillet_exact_round_classes`, WR-669).
    ExactRound,
    /// A chamfer: a linear section, traced or by its exact class.
    Chamfer,
    /// A face of a corner.
    Corner(CornerKind),
    /// The offset of a blend face.
    Offset,
}

impl BlendFaceKind {
    /// The kind's name, as the ledger writes it: `round`, `exact-round`, `chamfer`,
    /// `corner/<event>` or `offset`.
    #[must_use]
    pub fn name(self) -> String {
        match self {
            Self::Round => "round".into(),
            Self::ExactRound => "exact-round".into(),
            Self::Chamfer => "chamfer".into(),
            Self::Corner(corner) => format!("corner/{}", corner.name()),
            Self::Offset => "offset".into(),
        }
    }

    /// The code a fillet session's face mark carries (its tag's primary id).
    pub const fn code(self) -> i64 {
        match self {
            Self::Round => 1,
            Self::ExactRound => 2,
            Self::Chamfer => 3,
            Self::Offset => 4,
            Self::Corner(corner) => match corner {
                CornerKind::Ball => 10,
                CornerKind::Setback => 11,
                CornerKind::End => 12,
                CornerKind::Join => 13,
                CornerKind::Mitre => 14,
                CornerKind::Swept => 15,
                CornerKind::Mixed => 16,
                CornerKind::Pinned => 17,
                CornerKind::Chamfer => 18,
            },
        }
    }

    /// The kind whose [`Self::code`] is `code`.
    pub const fn from_code(code: i64) -> Option<Self> {
        Some(match code {
            1 => Self::Round,
            2 => Self::ExactRound,
            3 => Self::Chamfer,
            4 => Self::Offset,
            10 => Self::Corner(CornerKind::Ball),
            11 => Self::Corner(CornerKind::Setback),
            12 => Self::Corner(CornerKind::End),
            13 => Self::Corner(CornerKind::Join),
            14 => Self::Corner(CornerKind::Mitre),
            15 => Self::Corner(CornerKind::Swept),
            16 => Self::Corner(CornerKind::Mixed),
            17 => Self::Corner(CornerKind::Pinned),
            18 => Self::Corner(CornerKind::Chamfer),
            _ => return None,
        })
    }
}

/// A face an operation made, with what made it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MadeBlendFace {
    /// The face, in the operation's result.
    pub face: FaceId,
    /// What made it.
    pub kind: BlendFaceKind,
}

/// The blend faces the fillet sessions on one kernel made, in the order they were made:
/// one entry per session that finished filleting, its faces in the target's face order.
/// Kept only while [`crate::kernel::Kernel::blend_face_log`] is `Some`; it changes no
/// result.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BlendFaceLog {
    /// Per finished session, the faces it made in its target.
    pub sessions: Vec<Vec<MadeBlendFace>>,
}

impl BlendFaceLog {
    /// The faces the last finished session made (empty when none finished).
    #[must_use]
    pub fn last(&self) -> &[MadeBlendFace] {
        self.sessions.last().map_or(&[], Vec::as_slice)
    }
}
