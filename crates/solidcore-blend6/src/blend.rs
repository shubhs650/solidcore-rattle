// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::*;
pub(crate) use ::solidcore_blend2::blend::*;
pub(crate) use ::solidcore_blend3::blend::*;
pub(crate) use ::solidcore_blend4::blend::*;
pub(crate) use ::solidcore_blend5::blend::*;

pub(crate) mod blend_corner {
    pub(crate) use ::solidcore_blend1::blend::blend_corner::*;
    pub(crate) use ::solidcore_blend2::blend::blend_corner::*;
    pub(crate) use ::solidcore_blend3::blend::blend_corner::*;
    pub(crate) use ::solidcore_blend4::blend::blend_corner::*;
    pub(crate) use ::solidcore_blend5::blend::blend_corner::*;
    pub(crate) use crate::blend::blend_corner::event::BlendCorner;
    pub(crate) use crate::blend::blend_corner::event::BlendCornerEvent;
    pub(crate) use crate::blend::blend_corner::event::BlendEnd;
    pub(crate) use crate::blend::blend_corner::event::BlendTurn;
    pub(crate) use crate::blend::blend_corner::patch::bernstein_product_21;
    pub(crate) use crate::blend::blend_corner::patch::foot_on_surface;
    pub(crate) use crate::blend::blend_corner::patch::foot_step;
    pub(crate) use crate::blend::blend_corner::patch::missing_defect;
    pub(crate) use crate::blend::blend_corner::patch::rational_span;
    pub(crate) mod ball {
        pub(crate) use ::solidcore_blend1::blend::blend_corner::ball::*;
        pub(crate) use ::solidcore_blend2::blend::blend_corner::ball::*;
        pub(crate) use ::solidcore_blend3::blend::blend_corner::ball::*;
    }
    pub(crate) mod chamfer {
        pub(crate) use ::solidcore_blend2::blend::blend_corner::chamfer::*;
        pub(crate) use ::solidcore_blend3::blend::blend_corner::chamfer::*;
        pub(crate) use ::solidcore_blend4::blend::blend_corner::chamfer::*;
    }
    pub(crate) mod end {
        pub(crate) use ::solidcore_blend1::blend::blend_corner::end::*;
        pub(crate) use ::solidcore_blend2::blend::blend_corner::end::*;
        pub(crate) use ::solidcore_blend3::blend::blend_corner::end::*;
        pub(crate) use ::solidcore_blend4::blend::blend_corner::end::*;
    }
    pub(crate) mod end_face_mitre {
        pub(crate) use ::solidcore_blend2::blend::blend_corner::end_face_mitre::*;
        pub(crate) use ::solidcore_blend3::blend::blend_corner::end_face_mitre::*;
        pub(crate) use ::solidcore_blend4::blend::blend_corner::end_face_mitre::*;
    }
    pub(crate) mod mixed {
        pub(crate) use ::solidcore_blend1::blend::blend_corner::mixed::*;
        pub(crate) use ::solidcore_blend2::blend::blend_corner::mixed::*;
        pub(crate) use ::solidcore_blend4::blend::blend_corner::mixed::*;
    }
    pub(crate) mod rollover {
        pub(crate) use ::solidcore_blend1::blend::blend_corner::rollover::*;
        pub(crate) use ::solidcore_blend4::blend::blend_corner::rollover::*;
    }
    pub(crate) mod section_mitre {
        pub(crate) use ::solidcore_blend2::blend::blend_corner::section_mitre::*;
        pub(crate) use ::solidcore_blend3::blend::blend_corner::section_mitre::*;
    }
    pub(crate) mod separate_ends {
        pub(crate) use ::solidcore_blend1::blend::blend_corner::separate_ends::*;
        pub(crate) use ::solidcore_blend5::blend::blend_corner::separate_ends::*;
    }
    pub(crate) mod setback {
        pub(crate) use ::solidcore_blend2::blend::blend_corner::setback::*;
        pub(crate) use ::solidcore_blend3::blend::blend_corner::setback::*;
        pub(crate) use ::solidcore_blend4::blend::blend_corner::setback::*;
    }
    pub(crate) mod support_ball {
        pub(crate) use ::solidcore_blend2::blend::blend_corner::support_ball::*;
        pub(crate) use ::solidcore_blend3::blend::blend_corner::support_ball::*;
        pub(crate) use ::solidcore_blend4::blend::blend_corner::support_ball::*;
    }
    pub(crate) mod swept {
        pub(crate) use ::solidcore_blend2::blend::blend_corner::swept::*;
        pub(crate) use ::solidcore_blend3::blend::blend_corner::swept::*;
    }
    pub(crate) mod tight_corner {
        pub(crate) use ::solidcore_blend1::blend::blend_corner::tight_corner::*;
        pub(crate) use ::solidcore_blend2::blend::blend_corner::tight_corner::*;
        pub(crate) use ::solidcore_blend4::blend::blend_corner::tight_corner::*;
        pub(crate) use crate::blend::blend_corner::tight_spec::TightCornerSpec;
    }
}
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
pub(crate) mod feature_executive {
    pub(crate) use ::solidcore_blend1::blend::feature_executive::*;
    pub(crate) use ::solidcore_blend2::blend::feature_executive::*;
    pub(crate) use ::solidcore_blend3::blend::feature_executive::*;
    pub(crate) use ::solidcore_blend4::blend::feature_executive::*;
}
pub(crate) use solidcore_kernel::blend::fillet_classification;
pub(crate) use solidcore_kernel::blend::fillet_cliff_overflow;
pub(crate) mod fillet_corner {
    pub(crate) use ::solidcore_blend1::blend::fillet_corner::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_corner::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_corner::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_corner::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_blend1::blend::fillet_corner::p1::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_corner::p1::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_corner::p1::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_corner::p1::*;
        pub(crate) use crate::blend::fillet_corner::g1::test_g1_continuity;
        pub(crate) use crate::blend::fillet_corner::g1::NULL_DEREF;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_blend2::blend::fillet_corner::p2::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_corner::p2::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_corner::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_blend1::blend::fillet_corner::p3::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_corner::p3::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_corner::p3::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_corner::p3::*;
        pub(crate) use crate::blend::ids::FilletCornerKind;
    }
    pub(crate) mod topology {
        pub(crate) use ::solidcore_blend1::blend::fillet_corner::topology::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_corner::topology::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_corner::topology::*;
        pub(crate) mod ball {
            pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::ball::*;
            pub(crate) use ::solidcore_blend4::blend::fillet_corner::topology::ball::*;
        }
        pub(crate) mod closed_turn {
            pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::closed_turn::*;
            pub(crate) use ::solidcore_blend3::blend::fillet_corner::topology::closed_turn::*;
            pub(crate) use ::solidcore_blend4::blend::fillet_corner::topology::closed_turn::*;
        }
        pub(crate) mod concave_4x2 {
            pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::concave_4x2::*;
            pub(crate) use ::solidcore_blend4::blend::fillet_corner::topology::concave_4x2::*;
        }
        pub(crate) mod end_corners {
            pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::end_corners::*;
            pub(crate) use ::solidcore_blend3::blend::fillet_corner::topology::end_corners::*;
            pub(crate) use ::solidcore_blend4::blend::fillet_corner::topology::end_corners::*;
        }
        pub(crate) mod end_smooth {
            pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::end_smooth::*;
            pub(crate) use ::solidcore_blend3::blend::fillet_corner::topology::end_smooth::*;
        }
        pub(crate) mod mixed {
            pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::mixed::*;
            pub(crate) use ::solidcore_blend4::blend::fillet_corner::topology::mixed::*;
        }
        pub(crate) mod swept_turn {
            pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::swept_turn::*;
            pub(crate) use ::solidcore_blend4::blend::fillet_corner::topology::swept_turn::*;
        }
        pub(crate) mod nx1_end {
            pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::nx1_end::*;
            pub(crate) use ::solidcore_blend3::blend::fillet_corner::topology::nx1_end::*;
            pub(crate) use ::solidcore_blend4::blend::fillet_corner::topology::nx1_end::*;
            pub(crate) mod reach {
                pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::nx1_end::reach::*;
                pub(crate) use ::solidcore_blend3::blend::fillet_corner::topology::nx1_end::reach::*;
            }
        }
    }
}
pub(crate) mod fillet_custom_solver {
    pub(crate) use ::solidcore_blend1::blend::fillet_custom_solver::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_custom_solver::*;
}
pub(crate) mod fillet_exact {
    pub(crate) use ::solidcore_blend1::blend::fillet_exact::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_exact::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_exact::*;
    pub(crate) use crate::blend::fillet_exact::class::arc_section_implicit;
    pub(crate) use crate::blend::fillet_exact::class::chord_implicit;
    pub(crate) use crate::blend::fillet_exact::class::circle_chord_feet;
    pub(crate) use crate::blend::fillet_exact::class::circle_chord_implicit;
    pub(crate) use crate::blend::fillet_exact::class::class_surface;
    pub(crate) use crate::blend::fillet_exact::class::classify_ball_on_collapsed_offset;
    pub(crate) use crate::blend::fillet_exact::class::classify_blend_spine;
    pub(crate) use crate::blend::fillet_exact::class::classify_supports;
    pub(crate) use crate::blend::fillet_exact::class::BlendQuadric;
    pub(crate) use crate::blend::fillet_exact::class::BlendSpine;
    pub(crate) use crate::blend::fillet_exact::class::ClassInputs;
    pub(crate) use crate::blend::fillet_exact::class::ExactBlend;
    pub(crate) use crate::blend::fillet_exact::class::QuadricKind;
}
pub mod fillet_executive;
pub(crate) mod fillet_geom {
    pub(crate) use ::solidcore_blend1::blend::fillet_geom::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_geom::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_geom::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_geom::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_blend1::blend::fillet_geom::p1::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_geom::p1::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_geom::p1::*;
        pub(crate) use crate::blend::ids::FilStatus;
        pub(crate) use crate::blend::ids::FilletCornerType;
        pub(crate) use crate::blend::ids::FilletErrorType;
        pub(crate) use crate::blend::ids::FilletGeomId;
        pub(crate) use crate::blend::ids::FilletVertexType;
        pub(crate) use crate::error::SM_ERR_BAD_INTERSECTIONS;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_blend2::blend::fillet_geom::p2::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_geom::p2::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_geom::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_blend2::blend::fillet_geom::p3::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_geom::p3::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_geom::p3::*;
    }
    pub(crate) mod p4 {
        pub(crate) use ::solidcore_blend1::blend::fillet_geom::p4::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_geom::p4::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_geom::p4::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_geom::p4::*;
    }
    pub(crate) mod p5 {
        pub(crate) use ::solidcore_blend2::blend::fillet_geom::p5::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_geom::p5::*;
    }
    pub(crate) mod p6 {
        pub(crate) use ::solidcore_blend2::blend::fillet_geom::p6::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_geom::p6::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_geom::p6::*;
    }
    pub(crate) mod tangent_end_rib {
        pub(crate) use ::solidcore_blend1::blend::fillet_geom::tangent_end_rib::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_geom::tangent_end_rib::*;
    }
    pub(crate) use p1::FilletCornerType;
    pub(crate) use p1::FilletErrorType;
}
pub(crate) mod fillet_intersector {
    pub(crate) use ::solidcore_blend1::blend::fillet_intersector::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_intersector::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_intersector::*;
    pub(crate) use crate::blend::fillet_geom::p1::FilStatus;
}
pub(crate) use solidcore_kernel::blend::fillet_law;
pub(crate) use solidcore_kernel::blend::fillet_overflow;
pub(crate) mod fillet_removal {
    pub(crate) use ::solidcore_blend1::blend::fillet_removal::*;
    pub(crate) use ::solidcore_blend5::blend::fillet_removal::*;
}
pub(crate) use solidcore_kernel::blend::fillet_section;
pub(crate) mod fillet_solver {
    pub(crate) use ::solidcore_blend1::blend::fillet_solver::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_solver::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_solver::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_solver::*;
    pub(crate) mod curve_blend_sih {
        pub(crate) use ::solidcore_blend1::blend::fillet_solver::curve_blend_sih::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_solver::curve_blend_sih::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_solver::curve_blend_sih::*;
    }
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_blend1::blend::fillet_solver::p1::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_solver::p1::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_solver::p1::*;
        pub(crate) use crate::blend::fillet_geom::p1::FilStatus;
        pub(crate) use crate::blend::ids::FilletSolverType;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_blend1::blend::fillet_solver::p2::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_solver::p2::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_solver::p2::*;
        pub(crate) use crate::blend::fillet_exact::rational::FilletGeomParts;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_blend1::blend::fillet_solver::p3::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_solver::p3::*;
    }
    pub(crate) mod p4 {
        pub(crate) use ::solidcore_blend1::blend::fillet_solver::p4::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_solver::p4::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_solver::p4::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_solver::p4::*;
    }
    pub(crate) mod p5 {
        pub(crate) use ::solidcore_blend1::blend::fillet_solver::p5::*;
        pub(crate) use ::solidcore_blend2::blend::fillet_solver::p5::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_solver::p5::*;
        pub(crate) use ::solidcore_blend4::blend::fillet_solver::p5::*;
        pub(crate) mod recovery {
            pub(crate) use ::solidcore_blend2::blend::fillet_solver::p5::recovery::*;
            pub(crate) use ::solidcore_blend4::blend::fillet_solver::p5::recovery::*;
        }
        pub(crate) mod rails_fit {
            pub(crate) use ::solidcore_blend1::blend::fillet_solver::p5::rails_fit::*;
            pub(crate) use ::solidcore_blend2::blend::fillet_solver::p5::rails_fit::*;
            pub(crate) use ::solidcore_blend3::blend::fillet_solver::p5::rails_fit::*;
        }
    }
    pub(crate) mod surfaces {
        pub(crate) use ::solidcore_blend1::blend::fillet_solver::surfaces::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_solver::surfaces::*;
    }
    pub(crate) mod trace_reach {
        pub(crate) use ::solidcore_blend1::blend::fillet_solver::trace_reach::*;
        pub(crate) use ::solidcore_blend3::blend::fillet_solver::trace_reach::*;
    }
}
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
