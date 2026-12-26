// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::definition_check` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::blend::definition_check::*;
pub use ::solidcore_brep4::blend::definition_check::*;

use crate::blend::blend_corner::event::{BlendCorner, BlendCornerEvent, BlendTurn};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeValue, Behavior, TagData};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::{Brep, FaceId};

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn every_kind_s_code_reads_back() {
        let corners = [
            CornerKind::Ball,
            CornerKind::Setback,
            CornerKind::End,
            CornerKind::Join,
            CornerKind::Mitre,
            CornerKind::Swept,
            CornerKind::Mixed,
            CornerKind::Chamfer,
            CornerKind::Pinned,
        ];
        let mut kinds = vec![
            BlendFaceKind::Round,
            BlendFaceKind::ExactRound,
            BlendFaceKind::Chamfer,
            BlendFaceKind::Offset,
        ];
        kinds.extend(corners.map(BlendFaceKind::Corner));
        for kind in kinds {
            assert_eq!(BlendFaceKind::from_code(kind.code()), Some(kind));
        }
        assert_eq!(BlendFaceKind::from_code(0), None);
    }
}
