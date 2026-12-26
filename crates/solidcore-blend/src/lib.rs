// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! # solidcore-blend
//!
//! Fillets, chamfers, rounds, their corners and setbacks, and fillet removal
//! (docs/generic-blend.md). A layer of the kernel: it builds on `solidcore-kernel` and
//! nothing below it names it.
//!
//! The modules keep their paths: the kernel's modules are re-exported under their own names,
//! so `crate::<module>::…` resolves as it did, and `blend` joins the kernel's parts of it with
//! this crate's.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_blend1::*;
pub use ::solidcore_blend2::*;
pub use ::solidcore_blend3::*;
pub use ::solidcore_blend4::*;
pub use ::solidcore_blend5::*;
pub use ::solidcore_blend6::*;
pub use ::solidcore_blend7::*;
pub use ::solidcore_blend8::*;

#[cfg(any(test, feature = "test-support"))]
pub mod blend;
#[cfg(not(any(test, feature = "test-support")))]
pub mod blend {
    pub use ::solidcore_blend1::blend::*;
    pub use ::solidcore_blend2::blend::*;
    pub use ::solidcore_blend3::blend::*;
    pub use ::solidcore_blend4::blend::*;
    pub use ::solidcore_blend5::blend::*;
    pub use ::solidcore_blend6::blend::*;
    pub use ::solidcore_blend7::blend::*;
    pub use ::solidcore_blend8::blend::*;
    pub mod blend_corner {
        pub use ::solidcore_blend1::blend::blend_corner::*;
        pub use ::solidcore_blend2::blend::blend_corner::*;
        pub use ::solidcore_blend3::blend::blend_corner::*;
        pub use ::solidcore_blend4::blend::blend_corner::*;
        pub use ::solidcore_blend5::blend::blend_corner::*;
        pub use ::solidcore_blend7::blend::blend_corner::*;
        pub use crate::blend::blend_corner::event::BlendCorner;
        pub use crate::blend::blend_corner::event::BlendCornerEvent;
        pub use crate::blend::blend_corner::event::BlendEnd;
        pub use crate::blend::blend_corner::event::BlendTurn;
        pub(crate) use crate::blend::blend_corner::patch::bernstein_product_21;
        pub(crate) use crate::blend::blend_corner::patch::foot_on_surface;
        pub(crate) use crate::blend::blend_corner::patch::foot_step;
        pub(crate) use crate::blend::blend_corner::patch::missing_defect;
        pub(crate) use crate::blend::blend_corner::patch::rational_span;
        pub mod ball {
            pub use ::solidcore_blend1::blend::blend_corner::ball::*;
            pub use ::solidcore_blend2::blend::blend_corner::ball::*;
            pub use ::solidcore_blend3::blend::blend_corner::ball::*;
        }
        pub mod chamfer {
            pub use ::solidcore_blend2::blend::blend_corner::chamfer::*;
            pub use ::solidcore_blend3::blend::blend_corner::chamfer::*;
            pub use ::solidcore_blend4::blend::blend_corner::chamfer::*;
        }
        pub mod end {
            pub use ::solidcore_blend1::blend::blend_corner::end::*;
            pub use ::solidcore_blend2::blend::blend_corner::end::*;
            pub use ::solidcore_blend3::blend::blend_corner::end::*;
            pub use ::solidcore_blend4::blend::blend_corner::end::*;
        }
        pub mod end_face_mitre {
            pub use ::solidcore_blend2::blend::blend_corner::end_face_mitre::*;
            pub use ::solidcore_blend3::blend::blend_corner::end_face_mitre::*;
            pub use ::solidcore_blend4::blend::blend_corner::end_face_mitre::*;
        }
        pub mod mixed {
            pub use ::solidcore_blend1::blend::blend_corner::mixed::*;
            pub use ::solidcore_blend2::blend::blend_corner::mixed::*;
            pub use ::solidcore_blend4::blend::blend_corner::mixed::*;
        }
        pub mod rollover {
            pub use ::solidcore_blend1::blend::blend_corner::rollover::*;
            pub use ::solidcore_blend4::blend::blend_corner::rollover::*;
        }
        pub mod section_mitre {
            pub use ::solidcore_blend2::blend::blend_corner::section_mitre::*;
            pub use ::solidcore_blend3::blend::blend_corner::section_mitre::*;
        }
        pub mod separate_ends {
            pub use ::solidcore_blend1::blend::blend_corner::separate_ends::*;
            pub use ::solidcore_blend5::blend::blend_corner::separate_ends::*;
        }
        pub mod setback {
            pub use ::solidcore_blend2::blend::blend_corner::setback::*;
            pub use ::solidcore_blend3::blend::blend_corner::setback::*;
            pub use ::solidcore_blend4::blend::blend_corner::setback::*;
        }
        pub mod support_ball {
            pub use ::solidcore_blend2::blend::blend_corner::support_ball::*;
            pub use ::solidcore_blend3::blend::blend_corner::support_ball::*;
            pub use ::solidcore_blend4::blend::blend_corner::support_ball::*;
        }
        pub mod swept {
            pub use ::solidcore_blend2::blend::blend_corner::swept::*;
            pub use ::solidcore_blend3::blend::blend_corner::swept::*;
        }
        pub mod tight_corner {
            pub use ::solidcore_blend1::blend::blend_corner::tight_corner::*;
            pub use ::solidcore_blend2::blend::blend_corner::tight_corner::*;
            pub use ::solidcore_blend4::blend::blend_corner::tight_corner::*;
            pub use crate::blend::blend_corner::tight_spec::TightCornerSpec;
        }
    }
    pub mod blend_refusal {
        pub use ::solidcore_blend1::blend::blend_refusal::*;
        pub use crate::error::blend::BlendRefusal;
        pub use crate::error::blend::SetbackTooLongWhy;
        pub use crate::error::blend::SetbackTooShortWhy;
        pub use crate::error::blend::SetbackUncertifiedWhy;
        pub use crate::topology::edge::NotBlendable;
    }
    pub mod exact_round {
        pub use ::solidcore_blend5::blend::exact_round::*;
        pub use ::solidcore_blend8::blend::exact_round::*;
    }
    pub mod feature_executive {
        pub use ::solidcore_blend1::blend::feature_executive::*;
        pub use ::solidcore_blend2::blend::feature_executive::*;
        pub use ::solidcore_blend3::blend::feature_executive::*;
        pub use ::solidcore_blend4::blend::feature_executive::*;
    }
    pub mod fillet_corner {
        pub use ::solidcore_blend1::blend::fillet_corner::*;
        pub use ::solidcore_blend2::blend::fillet_corner::*;
        pub use ::solidcore_blend3::blend::fillet_corner::*;
        pub use ::solidcore_blend4::blend::fillet_corner::*;
        pub mod p1 {
            pub use ::solidcore_blend1::blend::fillet_corner::p1::*;
            pub use ::solidcore_blend2::blend::fillet_corner::p1::*;
            pub use ::solidcore_blend3::blend::fillet_corner::p1::*;
            pub use ::solidcore_blend4::blend::fillet_corner::p1::*;
            pub use crate::blend::fillet_corner::g1::test_g1_continuity;
            pub(crate) use crate::blend::fillet_corner::g1::NULL_DEREF;
        }
        pub mod p2 {
            pub use ::solidcore_blend2::blend::fillet_corner::p2::*;
            pub use ::solidcore_blend3::blend::fillet_corner::p2::*;
            pub use ::solidcore_blend4::blend::fillet_corner::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_blend1::blend::fillet_corner::p3::*;
            pub use ::solidcore_blend2::blend::fillet_corner::p3::*;
            pub use ::solidcore_blend3::blend::fillet_corner::p3::*;
            pub use ::solidcore_blend4::blend::fillet_corner::p3::*;
            pub use crate::blend::ids::FilletCornerKind;
        }
        pub mod topology {
            pub use ::solidcore_blend1::blend::fillet_corner::topology::*;
            pub use ::solidcore_blend2::blend::fillet_corner::topology::*;
            pub use ::solidcore_blend3::blend::fillet_corner::topology::*;
            pub use ::solidcore_blend4::blend::fillet_corner::topology::*;
            pub mod ball {
                pub use ::solidcore_blend2::blend::fillet_corner::topology::ball::*;
                pub use ::solidcore_blend4::blend::fillet_corner::topology::ball::*;
            }
            pub mod closed_turn {
                pub use ::solidcore_blend2::blend::fillet_corner::topology::closed_turn::*;
                pub use ::solidcore_blend3::blend::fillet_corner::topology::closed_turn::*;
                pub use ::solidcore_blend4::blend::fillet_corner::topology::closed_turn::*;
            }
            pub mod concave_4x2 {
                pub use ::solidcore_blend2::blend::fillet_corner::topology::concave_4x2::*;
                pub use ::solidcore_blend4::blend::fillet_corner::topology::concave_4x2::*;
            }
            pub mod end_corners {
                pub use ::solidcore_blend2::blend::fillet_corner::topology::end_corners::*;
                pub use ::solidcore_blend3::blend::fillet_corner::topology::end_corners::*;
                pub use ::solidcore_blend4::blend::fillet_corner::topology::end_corners::*;
            }
            pub mod end_smooth {
                pub use ::solidcore_blend2::blend::fillet_corner::topology::end_smooth::*;
                pub use ::solidcore_blend3::blend::fillet_corner::topology::end_smooth::*;
            }
            pub mod mixed {
                pub use ::solidcore_blend2::blend::fillet_corner::topology::mixed::*;
                pub use ::solidcore_blend4::blend::fillet_corner::topology::mixed::*;
            }
            pub mod swept_turn {
                pub use ::solidcore_blend2::blend::fillet_corner::topology::swept_turn::*;
                pub use ::solidcore_blend4::blend::fillet_corner::topology::swept_turn::*;
            }
            pub mod nx1_end {
                pub use ::solidcore_blend2::blend::fillet_corner::topology::nx1_end::*;
                pub use ::solidcore_blend3::blend::fillet_corner::topology::nx1_end::*;
                pub use ::solidcore_blend4::blend::fillet_corner::topology::nx1_end::*;
                pub mod reach {
                    pub use ::solidcore_blend2::blend::fillet_corner::topology::nx1_end::reach::*;
                    pub use ::solidcore_blend3::blend::fillet_corner::topology::nx1_end::reach::*;
                }
            }
        }
    }
    pub mod fillet_custom_solver {
        pub use ::solidcore_blend1::blend::fillet_custom_solver::*;
        pub use ::solidcore_blend3::blend::fillet_custom_solver::*;
    }
    pub mod fillet_exact {
        pub use ::solidcore_blend1::blend::fillet_exact::*;
        pub use ::solidcore_blend2::blend::fillet_exact::*;
        pub use ::solidcore_blend4::blend::fillet_exact::*;
        pub use crate::blend::fillet_exact::class::arc_section_implicit;
        pub use crate::blend::fillet_exact::class::chord_implicit;
        pub use crate::blend::fillet_exact::class::circle_chord_feet;
        pub use crate::blend::fillet_exact::class::circle_chord_implicit;
        pub use crate::blend::fillet_exact::class::class_surface;
        pub use crate::blend::fillet_exact::class::classify_ball_on_collapsed_offset;
        pub use crate::blend::fillet_exact::class::classify_blend_spine;
        pub use crate::blend::fillet_exact::class::classify_supports;
        pub use crate::blend::fillet_exact::class::BlendQuadric;
        pub use crate::blend::fillet_exact::class::BlendSpine;
        pub use crate::blend::fillet_exact::class::ClassInputs;
        pub use crate::blend::fillet_exact::class::ExactBlend;
        pub use crate::blend::fillet_exact::class::QuadricKind;
    }
    pub mod fillet_executive {
        pub use ::solidcore_blend1::blend::fillet_executive::*;
        pub use ::solidcore_blend2::blend::fillet_executive::*;
        pub use ::solidcore_blend3::blend::fillet_executive::*;
        pub use ::solidcore_blend4::blend::fillet_executive::*;
        pub use ::solidcore_blend5::blend::fillet_executive::*;
        pub use ::solidcore_blend6::blend::fillet_executive::*;
        pub use ::solidcore_blend7::blend::fillet_executive::*;
        pub mod api {
            pub use ::solidcore_blend4::blend::fillet_executive::api::*;
            pub use ::solidcore_blend7::blend::fillet_executive::api::*;
        }
        pub mod p1 {
            pub use ::solidcore_blend1::blend::fillet_executive::p1::*;
            pub use ::solidcore_blend2::blend::fillet_executive::p1::*;
            pub use ::solidcore_blend3::blend::fillet_executive::p1::*;
            pub use ::solidcore_blend6::blend::fillet_executive::p1::*;
            pub use crate::blend::fillet_executive::supported::is_radius_supported;
            pub(crate) use crate::blend::fillet_executive::supported::SUPPORTED_TOLERANCES;
            pub use crate::blend::fillet_law::BSPLINE_FILLET_LAW_TYPE;
            pub use crate::blend::fillet_law::FILLET_LAW_TYPE;
            pub use crate::blend::fillet_law::LINEAR_FILLET_LAW_TYPE;
            pub use crate::blend::fillet_standard_solver::p1::FilletLaw;
            pub use crate::blend::fillet_standard_solver::p1::FilletLawKind;
        }
        pub mod p2 {
            pub use ::solidcore_blend2::blend::fillet_executive::p2::*;
            pub use ::solidcore_blend3::blend::fillet_executive::p2::*;
            pub use ::solidcore_blend5::blend::fillet_executive::p2::*;
            pub use ::solidcore_blend6::blend::fillet_executive::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_blend1::blend::fillet_executive::p3::*;
            pub use ::solidcore_blend2::blend::fillet_executive::p3::*;
            pub use ::solidcore_blend3::blend::fillet_executive::p3::*;
            pub use ::solidcore_blend6::blend::fillet_executive::p3::*;
            pub use crate::error::blend::FitKind;
            pub use crate::error::blend::FitSize;
            pub use crate::error::blend::NoRoomReason;
        }
        pub mod session {
            pub use ::solidcore_blend1::blend::fillet_executive::session::*;
            pub use ::solidcore_blend2::blend::fillet_executive::session::*;
            pub use ::solidcore_blend3::blend::fillet_executive::session::*;
            pub use ::solidcore_blend4::blend::fillet_executive::session::*;
            pub use ::solidcore_blend5::blend::fillet_executive::session::*;
            pub use ::solidcore_blend6::blend::fillet_executive::session::*;
            pub use ::solidcore_blend7::blend::fillet_executive::session::*;
            pub mod insertion {
                pub use ::solidcore_blend1::blend::fillet_executive::session::insertion::*;
                pub use ::solidcore_blend2::blend::fillet_executive::session::insertion::*;
                pub use ::solidcore_blend4::blend::fillet_executive::session::insertion::*;
                pub use ::solidcore_blend6::blend::fillet_executive::session::insertion::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::insertion::*;
                pub mod corner {
                    pub use ::solidcore_blend2::blend::fillet_executive::session::insertion::corner::*;
                    pub use ::solidcore_blend4::blend::fillet_executive::session::insertion::corner::*;
                }
                pub mod geometry {
                    pub use ::solidcore_blend1::blend::fillet_executive::session::insertion::geometry::*;
                    pub use ::solidcore_blend2::blend::fillet_executive::session::insertion::geometry::*;
                }
                pub mod live {
                    pub use ::solidcore_blend2::blend::fillet_executive::session::insertion::live::*;
                    pub use ::solidcore_blend4::blend::fillet_executive::session::insertion::live::*;
                    pub use ::solidcore_blend6::blend::fillet_executive::session::insertion::live::*;
                    pub use ::solidcore_blend7::blend::fillet_executive::session::insertion::live::*;
                }
            }
            pub mod ball_regular {
                pub use ::solidcore_blend2::blend::fillet_executive::session::ball_regular::*;
                pub use ::solidcore_blend3::blend::fillet_executive::session::ball_regular::*;
                pub use ::solidcore_blend4::blend::fillet_executive::session::ball_regular::*;
            }
            pub mod classification {
                pub use ::solidcore_blend1::blend::fillet_executive::session::classification::*;
                pub use ::solidcore_blend3::blend::fillet_executive::session::classification::*;
            }
            pub mod cliff_overflow {
                pub use ::solidcore_blend2::blend::fillet_executive::session::cliff_overflow::*;
                pub use ::solidcore_blend3::blend::fillet_executive::session::cliff_overflow::*;
                pub use ::solidcore_blend6::blend::fillet_executive::session::cliff_overflow::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::cliff_overflow::*;
            }
            pub mod corner_marks {
                pub use ::solidcore_blend5::blend::fillet_executive::session::corner_marks::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::corner_marks::*;
            }
            pub mod ease {
                pub use ::solidcore_blend2::blend::fillet_executive::session::ease::*;
                pub use ::solidcore_blend6::blend::fillet_executive::session::ease::*;
            }
            pub mod edge_refusals {
                pub use ::solidcore_blend5::blend::fillet_executive::session::edge_refusals::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::edge_refusals::*;
            }
            pub mod end_rib_knees {
                pub use ::solidcore_blend5::blend::fillet_executive::session::end_rib_knees::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::end_rib_knees::*;
            }
            pub mod finish {
                pub use ::solidcore_blend5::blend::fillet_executive::session::finish::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::finish::*;
                pub mod separate_ends {
                    pub use ::solidcore_blend5::blend::fillet_executive::session::finish::separate_ends::*;
                    pub use ::solidcore_blend7::blend::fillet_executive::session::finish::separate_ends::*;
                }
            }
            pub mod keep_features {
                pub use ::solidcore_blend5::blend::fillet_executive::session::keep_features::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::keep_features::*;
            }
            pub mod law_corners {
                pub use ::solidcore_blend5::blend::fillet_executive::session::law_corners::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::law_corners::*;
            }
            pub mod original_merge {
                pub use ::solidcore_blend5::blend::fillet_executive::session::original_merge::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::original_merge::*;
            }
            pub mod original_trim {
                pub use ::solidcore_blend2::blend::fillet_executive::session::original_trim::*;
                pub use ::solidcore_blend6::blend::fillet_executive::session::original_trim::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::original_trim::*;
            }
            pub mod outline_rims {
                pub use ::solidcore_blend5::blend::fillet_executive::session::outline_rims::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::outline_rims::*;
            }
            pub mod piecewise {
                pub use ::solidcore_blend5::blend::fillet_executive::session::piecewise::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::piecewise::*;
            }
            pub mod planar_bands {
                pub use ::solidcore_blend1::blend::fillet_executive::session::planar_bands::*;
                pub use ::solidcore_blend5::blend::fillet_executive::session::planar_bands::*;
            }
            pub mod support_plan {
                pub use ::solidcore_blend2::blend::fillet_executive::session::support_plan::*;
                pub use ::solidcore_blend3::blend::fillet_executive::session::support_plan::*;
                pub use ::solidcore_blend4::blend::fillet_executive::session::support_plan::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::support_plan::*;
            }
            pub mod surface {
                pub use ::solidcore_blend5::blend::fillet_executive::session::surface::*;
                pub use ::solidcore_blend6::blend::fillet_executive::session::surface::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::surface::*;
            }
            pub mod tangent_rollover {
                pub use ::solidcore_blend2::blend::fillet_executive::session::tangent_rollover::*;
                pub use ::solidcore_blend4::blend::fillet_executive::session::tangent_rollover::*;
                pub use ::solidcore_blend6::blend::fillet_executive::session::tangent_rollover::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::tangent_rollover::*;
            }
            pub mod touching_rails {
                pub use ::solidcore_blend2::blend::fillet_executive::session::touching_rails::*;
                pub use ::solidcore_blend6::blend::fillet_executive::session::touching_rails::*;
            }
            pub mod trace_reach {
                pub use ::solidcore_blend2::blend::fillet_executive::session::trace_reach::*;
                pub use ::solidcore_blend4::blend::fillet_executive::session::trace_reach::*;
            }
            pub mod trim_at_creases {
                pub use ::solidcore_blend2::blend::fillet_executive::session::trim_at_creases::*;
                pub use ::solidcore_blend6::blend::fillet_executive::session::trim_at_creases::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::trim_at_creases::*;
            }
            pub mod two_offsets {
                pub use ::solidcore_blend5::blend::fillet_executive::session::two_offsets::*;
                pub use ::solidcore_blend7::blend::fillet_executive::session::two_offsets::*;
            }
            pub use crate::blend::fillet_classification::FilletBody;
        }
        pub use p1::FilletLaw;
        pub use p1::FilletLawKind;
        pub use p3::FitKind;
        pub use p3::FitSize;
        pub use p3::NoRoomReason;
    }
    pub mod fillet_geom {
        pub use ::solidcore_blend1::blend::fillet_geom::*;
        pub use ::solidcore_blend2::blend::fillet_geom::*;
        pub use ::solidcore_blend3::blend::fillet_geom::*;
        pub use ::solidcore_blend4::blend::fillet_geom::*;
        pub mod p1 {
            pub use ::solidcore_blend1::blend::fillet_geom::p1::*;
            pub use ::solidcore_blend2::blend::fillet_geom::p1::*;
            pub use ::solidcore_blend3::blend::fillet_geom::p1::*;
            pub use crate::blend::ids::FilStatus;
            pub use crate::blend::ids::FilletCornerType;
            pub use crate::blend::ids::FilletErrorType;
            pub use crate::blend::ids::FilletGeomId;
            pub use crate::blend::ids::FilletVertexType;
            pub use crate::error::SM_ERR_BAD_INTERSECTIONS;
        }
        pub mod p2 {
            pub use ::solidcore_blend2::blend::fillet_geom::p2::*;
            pub use ::solidcore_blend3::blend::fillet_geom::p2::*;
            pub use ::solidcore_blend4::blend::fillet_geom::p2::*;
        }
        pub mod p3 {
            pub use ::solidcore_blend2::blend::fillet_geom::p3::*;
            pub use ::solidcore_blend3::blend::fillet_geom::p3::*;
            pub use ::solidcore_blend4::blend::fillet_geom::p3::*;
        }
        pub mod p4 {
            pub use ::solidcore_blend1::blend::fillet_geom::p4::*;
            pub use ::solidcore_blend2::blend::fillet_geom::p4::*;
            pub use ::solidcore_blend3::blend::fillet_geom::p4::*;
            pub use ::solidcore_blend4::blend::fillet_geom::p4::*;
        }
        pub mod p5 {
            pub use ::solidcore_blend2::blend::fillet_geom::p5::*;
            pub use ::solidcore_blend3::blend::fillet_geom::p5::*;
        }
        pub mod p6 {
            pub use ::solidcore_blend2::blend::fillet_geom::p6::*;
            pub use ::solidcore_blend3::blend::fillet_geom::p6::*;
            pub use ::solidcore_blend4::blend::fillet_geom::p6::*;
        }
        pub mod tangent_end_rib {
            pub use ::solidcore_blend1::blend::fillet_geom::tangent_end_rib::*;
            pub use ::solidcore_blend3::blend::fillet_geom::tangent_end_rib::*;
        }
        pub use p1::FilletCornerType;
        pub use p1::FilletErrorType;
    }
    pub mod fillet_intersector {
        pub use ::solidcore_blend1::blend::fillet_intersector::*;
        pub use ::solidcore_blend2::blend::fillet_intersector::*;
        pub use ::solidcore_blend3::blend::fillet_intersector::*;
        pub use crate::blend::fillet_geom::p1::FilStatus;
    }
    pub mod fillet_removal {
        pub use ::solidcore_blend1::blend::fillet_removal::*;
        pub use ::solidcore_blend5::blend::fillet_removal::*;
        pub use ::solidcore_blend7::blend::fillet_removal::*;
        pub use ::solidcore_blend8::blend::fillet_removal::*;
        pub mod ring {
            pub use ::solidcore_blend5::blend::fillet_removal::ring::*;
            pub use ::solidcore_blend7::blend::fillet_removal::ring::*;
        }
    }
    pub mod fillet_solver {
        pub use ::solidcore_blend1::blend::fillet_solver::*;
        pub use ::solidcore_blend2::blend::fillet_solver::*;
        pub use ::solidcore_blend3::blend::fillet_solver::*;
        pub use ::solidcore_blend4::blend::fillet_solver::*;
        pub mod curve_blend_sih {
            pub use ::solidcore_blend1::blend::fillet_solver::curve_blend_sih::*;
            pub use ::solidcore_blend2::blend::fillet_solver::curve_blend_sih::*;
            pub use ::solidcore_blend3::blend::fillet_solver::curve_blend_sih::*;
        }
        pub mod p1 {
            pub use ::solidcore_blend1::blend::fillet_solver::p1::*;
            pub use ::solidcore_blend2::blend::fillet_solver::p1::*;
            pub use ::solidcore_blend3::blend::fillet_solver::p1::*;
            pub use crate::blend::fillet_geom::p1::FilStatus;
            pub use crate::blend::ids::FilletSolverType;
        }
        pub mod p2 {
            pub use ::solidcore_blend1::blend::fillet_solver::p2::*;
            pub use ::solidcore_blend2::blend::fillet_solver::p2::*;
            pub use ::solidcore_blend3::blend::fillet_solver::p2::*;
            pub use crate::blend::fillet_exact::rational::FilletGeomParts;
        }
        pub mod p3 {
            pub use ::solidcore_blend1::blend::fillet_solver::p3::*;
            pub use ::solidcore_blend3::blend::fillet_solver::p3::*;
        }
        pub mod p4 {
            pub use ::solidcore_blend1::blend::fillet_solver::p4::*;
            pub use ::solidcore_blend2::blend::fillet_solver::p4::*;
            pub use ::solidcore_blend3::blend::fillet_solver::p4::*;
            pub use ::solidcore_blend4::blend::fillet_solver::p4::*;
        }
        pub mod p5 {
            pub use ::solidcore_blend1::blend::fillet_solver::p5::*;
            pub use ::solidcore_blend2::blend::fillet_solver::p5::*;
            pub use ::solidcore_blend3::blend::fillet_solver::p5::*;
            pub use ::solidcore_blend4::blend::fillet_solver::p5::*;
            pub mod recovery {
                pub use ::solidcore_blend2::blend::fillet_solver::p5::recovery::*;
                pub use ::solidcore_blend4::blend::fillet_solver::p5::recovery::*;
            }
            pub mod rails_fit {
                pub use ::solidcore_blend1::blend::fillet_solver::p5::rails_fit::*;
                pub use ::solidcore_blend2::blend::fillet_solver::p5::rails_fit::*;
                pub use ::solidcore_blend3::blend::fillet_solver::p5::rails_fit::*;
            }
        }
        pub mod surfaces {
            pub use ::solidcore_blend1::blend::fillet_solver::surfaces::*;
            pub use ::solidcore_blend3::blend::fillet_solver::surfaces::*;
        }
        pub mod trace_reach {
            pub use ::solidcore_blend1::blend::fillet_solver::trace_reach::*;
            pub use ::solidcore_blend3::blend::fillet_solver::trace_reach::*;
        }
    }
    pub mod fillet_standard_solver {
        pub use ::solidcore_blend1::blend::fillet_standard_solver::*;
        pub use ::solidcore_blend3::blend::fillet_standard_solver::*;
        pub mod p1 {
            pub use ::solidcore_blend1::blend::fillet_standard_solver::p1::*;
            pub use ::solidcore_blend3::blend::fillet_standard_solver::p1::*;
            pub use crate::blend::fillet_solver::p1::FilletSolverType;
            pub use crate::blend::fillet_law::FilletLaw;
            pub use crate::blend::fillet_law::FilletLawKind;
        }
        pub mod p2 {
            pub use ::solidcore_blend1::blend::fillet_standard_solver::p2::*;
            pub use ::solidcore_blend3::blend::fillet_standard_solver::p2::*;
        }
        pub mod surface_surface {
            pub use ::solidcore_blend1::blend::fillet_standard_solver::surface_surface::*;
            pub use ::solidcore_blend3::blend::fillet_standard_solver::surface_surface::*;
        }
    }
    pub mod fillet_tangent_rollover {
        pub use ::solidcore_blend1::blend::fillet_tangent_rollover::*;
        pub use ::solidcore_blend3::blend::fillet_tangent_rollover::*;
    }
    pub mod weld_bead {
        pub use ::solidcore_blend1::blend::weld_bead::*;
        pub use ::solidcore_blend8::blend::weld_bead::*;
        pub use crate::blend::foot_blend::bead_end::BeadEnd;
        pub use crate::surface::procedural_blend::bead::BeadSpan;
    }
}
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
pub mod kernel_tests;

pub(crate) use solidcore_kernel::{
    boolean, curve, error, eval, geom, heal, intersect, kernel, mass, math, nurbs, offset,
    primitive, profile, query, surface, topology,
};
pub(crate) use solidcore_kernel::{Brep, EntityRef, Kernel, Point3, Result, SolidError, Vec3};
pub(crate) use solidcore_sweep::{prism, sweep};

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_blend1::methods::*;
    pub use ::solidcore_blend2::methods::*;
    pub use ::solidcore_blend3::methods::*;
    pub use ::solidcore_blend4::methods::*;
    pub use ::solidcore_blend5::methods::*;
    pub use ::solidcore_blend6::methods::*;
    pub use ::solidcore_blend7::methods::*;
    pub use ::solidcore_blend8::methods::*;
}
