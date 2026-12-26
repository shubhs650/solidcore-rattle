// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::*;
pub(crate) use ::solidcore_blend2::blend::*;
pub(crate) use ::solidcore_blend3::blend::*;

pub mod blend_corner;
pub(crate) mod blend_refusal {
    pub(crate) use ::solidcore_blend1::blend::blend_refusal::*;
    pub(crate) use crate::error::blend::BlendRefusal;
    pub(crate) use crate::error::blend::SetbackTooLongWhy;
    pub(crate) use crate::error::blend::SetbackTooShortWhy;
    pub(crate) use crate::error::blend::SetbackUncertifiedWhy;
    pub(crate) use crate::topology::edge::NotBlendable;
}
pub(crate) use solidcore_kernel::blend::blend_setback;
pub(crate) use solidcore_kernel::blend::definition_check;
pub mod feature_executive;
pub(crate) use solidcore_kernel::blend::fillet_classification;
pub(crate) use solidcore_kernel::blend::fillet_cliff_overflow;
pub mod fillet_corner;
pub(crate) mod fillet_custom_solver {
    pub(crate) use ::solidcore_blend1::blend::fillet_custom_solver::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_custom_solver::*;
}
pub mod fillet_exact;
pub mod fillet_executive;
pub mod fillet_geom;
pub(crate) mod fillet_intersector {
    pub(crate) use ::solidcore_blend1::blend::fillet_intersector::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_intersector::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_intersector::*;
    pub(crate) use crate::blend::fillet_geom::p1::FilStatus;
}
pub(crate) use solidcore_kernel::blend::fillet_law;
pub(crate) use solidcore_kernel::blend::fillet_overflow;
pub(crate) use solidcore_kernel::blend::fillet_section;
pub mod fillet_solver;
pub(crate) mod fillet_standard_solver {
    pub(crate) use ::solidcore_blend1::blend::fillet_standard_solver::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_standard_solver::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_blend1::blend::fillet_standard_solver::p1::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_standard_solver::p1::*;
        pub(crate) use crate::blend::fillet_solver::p1::FilletSolverType;
        pub(crate) use crate::blend::fillet_law::FilletLaw;
        pub(crate) use crate::blend::fillet_law::FilletLawKind;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_blend1::blend::fillet_standard_solver::p2::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_standard_solver::p2::*;
    }
    pub(crate) mod surface_surface {
        pub(crate) use ::solidcore_blend1::blend::fillet_standard_solver::surface_surface::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_standard_solver::surface_surface::*;
    }
}
pub(crate) mod fillet_tangent_rollover {
    pub(crate) use ::solidcore_blend1::blend::fillet_tangent_rollover::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_tangent_rollover::*;
}
pub(crate) use solidcore_kernel::blend::foot_blend;
pub(crate) use solidcore_kernel::blend::hcr;
pub(crate) use solidcore_kernel::blend::ids;
pub(crate) use solidcore_kernel::blend::round_room;
pub(crate) mod weld_bead {
    pub(crate) use ::solidcore_blend1::blend::weld_bead::*;
    pub(crate) use crate::blend::foot_blend::bead_end::BeadEnd;
    pub(crate) use crate::surface::procedural_blend::bead::BeadSpan;
}
