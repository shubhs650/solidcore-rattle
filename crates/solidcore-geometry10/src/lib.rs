// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curves, surfaces and volumes, their evaluation, projection and intersection. Part 10 of 10, mostly `surface` and `blend`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub(crate) use ::solidcore_base::*;
pub(crate) use ::solidcore_geom::*;
pub(crate) use ::solidcore_geometry1::*;
pub(crate) use ::solidcore_geometry2::*;
pub(crate) use ::solidcore_geometry3::*;
pub(crate) use ::solidcore_geometry4::*;
pub(crate) use ::solidcore_geometry5::*;
pub(crate) use ::solidcore_geometry6::*;
pub(crate) use ::solidcore_geometry7::*;
pub(crate) use ::solidcore_geometry8::*;
pub(crate) use ::solidcore_geometry9::*;

pub(crate) mod error {
    pub(crate) use ::solidcore_base::error::*;
    pub(crate) mod blend {
        pub(crate) use ::solidcore_base::error::blend::*;
        pub(crate) use no_room::FitKind;
    }
}
pub(crate) mod kernel {
    pub(crate) use ::solidcore_base::kernel::*;
    pub(crate) use ::solidcore_geometry4::kernel::*;
    pub(crate) use ::solidcore_geometry6::kernel::*;
}
pub(crate) mod math {
    pub(crate) use ::solidcore_base::math::*;
    pub(crate) use ::solidcore_geom::math::*;
}
pub mod topology;
pub(crate) mod beside {
    pub(crate) use ::solidcore_base::beside::*;
    pub(crate) use ::solidcore_geometry6::beside::*;
}
pub mod blend;
pub mod curve;
pub mod eval;
pub mod geom;
pub(crate) mod heal {
    pub(crate) use ::solidcore_base::heal::*;
    pub(crate) use ::solidcore_geometry1::heal::*;
    pub(crate) use ::solidcore_geometry4::heal::*;
    pub(crate) use ::solidcore_geometry6::heal::*;
    pub(crate) use ::solidcore_geometry7::heal::*;
    pub(crate) use ::solidcore_geometry8::heal::*;
    pub(crate) mod gap {
        pub(crate) use ::solidcore_geometry1::heal::gap::*;
        pub(crate) use ::solidcore_geometry4::heal::gap::*;
        pub(crate) use ::solidcore_geometry6::heal::gap::*;
        pub(crate) use ::solidcore_geometry7::heal::gap::*;
        pub(crate) use ::solidcore_geometry8::heal::gap::*;
    }
}
pub mod intersect;
pub(crate) mod mass {
    pub(crate) use ::solidcore_geometry2::mass::*;
    pub(crate) use ::solidcore_geometry3::mass::*;
    pub(crate) use ::solidcore_geometry6::mass::*;
    pub(crate) mod integrator {
        pub(crate) use ::solidcore_geometry2::mass::integrator::*;
        pub(crate) use ::solidcore_geometry6::mass::integrator::*;
    }
    pub(crate) mod loop_area {
        pub(crate) use ::solidcore_geometry2::mass::loop_area::*;
        pub(crate) use ::solidcore_geometry6::mass::loop_area::*;
    }
    pub(crate) mod loop_moments {
        pub(crate) use ::solidcore_geometry3::mass::loop_moments::*;
        pub(crate) use ::solidcore_geometry6::mass::loop_moments::*;
    }
}
pub mod nurbs;
pub mod offset;
pub mod primitive;
pub mod prism;
pub(crate) mod profile {
    pub(crate) use ::solidcore_base::profile::*;
    pub(crate) use crate::profile_count;
    pub(crate) use crate::profile_scope;
}
pub(crate) mod query {
    pub(crate) use ::solidcore_geom::query::*;
    pub(crate) use ::solidcore_geometry1::query::*;
    pub(crate) use ::solidcore_geometry3::query::*;
    pub(crate) use ::solidcore_geometry4::query::*;
    pub(crate) use ::solidcore_geometry5::query::*;
    pub(crate) use ::solidcore_geometry6::query::*;
    pub(crate) use ::solidcore_geometry7::query::*;
    pub(crate) use ::solidcore_geometry8::query::*;
    pub(crate) use ::solidcore_geometry9::query::*;
    pub(crate) mod api_queries {
        pub(crate) use ::solidcore_geometry3::query::api_queries::*;
        pub(crate) use ::solidcore_geometry8::query::api_queries::*;
    }
    pub(crate) mod brep {
        pub(crate) use ::solidcore_geom::query::brep::*;
        pub(crate) use ::solidcore_geometry4::query::brep::*;
        pub(crate) use ::solidcore_geometry6::query::brep::*;
        pub(crate) mod ray {
            pub(crate) use ::solidcore_geometry4::query::brep::ray::*;
            pub(crate) use ::solidcore_geometry6::query::brep::ray::*;
        }
    }
    pub(crate) mod curve_surface_gap {
        pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::*;
        pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::*;
        pub(crate) use ::solidcore_geometry6::query::curve_surface_gap::*;
        pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::*;
        pub(crate) use ::solidcore_geometry8::query::curve_surface_gap::*;
        pub(crate) mod cone_residual {
            pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::cone_residual::*;
            pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::cone_residual::*;
        }
        pub(crate) mod polynomial_pieces {
            pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::polynomial_pieces::*;
            pub(crate) use ::solidcore_geometry8::query::curve_surface_gap::polynomial_pieces::*;
        }
    }
    pub(crate) mod distance_bound {
        pub(crate) use ::solidcore_geometry4::query::distance_bound::*;
        pub(crate) use ::solidcore_geometry5::query::distance_bound::*;
        pub(crate) use ::solidcore_geometry8::query::distance_bound::*;
        pub(crate) use ::solidcore_geometry9::query::distance_bound::*;
    }
    pub(crate) mod edge {
        pub(crate) use ::solidcore_geometry4::query::edge::*;
        pub(crate) use ::solidcore_geometry6::query::edge::*;
        pub(crate) use ::solidcore_geometry8::query::edge::*;
    }
    pub(crate) mod face {
        pub(crate) use ::solidcore_geometry3::query::face::*;
        pub(crate) use ::solidcore_geometry4::query::face::*;
        pub(crate) use ::solidcore_geometry6::query::face::*;
        pub(crate) use ::solidcore_geometry8::query::face::*;
        pub(crate) mod bounds_memo {
            pub(crate) use ::solidcore_geometry4::query::face::bounds_memo::*;
            pub(crate) use ::solidcore_geometry6::query::face::bounds_memo::*;
        }
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::query::face::p1::*;
            pub(crate) use ::solidcore_geometry6::query::face::p1::*;
            pub(crate) use ::solidcore_geometry8::query::face::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry3::query::face::p2::*;
            pub(crate) use ::solidcore_geometry4::query::face::p2::*;
            pub(crate) use ::solidcore_geometry6::query::face::p2::*;
            pub(crate) use ::solidcore_geometry8::query::face::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::query::face::p3::*;
            pub(crate) use ::solidcore_geometry6::query::face::p3::*;
            pub(crate) use ::solidcore_geometry8::query::face::p3::*;
        }
    }
    pub(crate) mod r#loop {
        pub(crate) use ::solidcore_geometry4::query::r#loop::*;
        pub(crate) use ::solidcore_geometry5::query::r#loop::*;
        pub(crate) use ::solidcore_geometry6::query::r#loop::*;
        pub(crate) use ::solidcore_geometry8::query::r#loop::*;
    }
}
pub mod surface;
pub mod sweep;

pub(crate) use beside::{count_apart, work_out_beside, works_alone, Beside};
pub(crate) use error::EntityRef;
pub(crate) use error::Result;
pub(crate) use error::SolidError;
pub(crate) use kernel::Caches;
pub(crate) use kernel::CancelToken;
pub(crate) use kernel::Kernel;
pub(crate) use kernel::KernelOptions;
pub(crate) use kernel::Rng;
pub(crate) use kernel::Tolerances;
pub(crate) use math::Point2;
pub(crate) use math::Point3;
pub(crate) use math::Transform;
pub(crate) use math::Vec2;
pub(crate) use math::Vec3;
pub(crate) use topology::Brep;
pub(crate) use topology::BrepId;
pub(crate) use topology::EdgeId;
pub(crate) use topology::FaceId;
pub(crate) use topology::LoopId;
pub(crate) use topology::ShellId;
pub(crate) use topology::VertexId;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub(crate) use ::solidcore_base::methods::*;
    pub(crate) use ::solidcore_geom::methods::*;
    pub(crate) use ::solidcore_geometry1::methods::*;
    pub(crate) use ::solidcore_geometry2::methods::*;
    pub(crate) use ::solidcore_geometry3::methods::*;
    pub(crate) use ::solidcore_geometry4::methods::*;
    pub(crate) use ::solidcore_geometry5::methods::*;
    pub(crate) use ::solidcore_geometry6::methods::*;
    pub(crate) use ::solidcore_geometry7::methods::*;
    pub(crate) use ::solidcore_geometry8::methods::*;
    pub(crate) use ::solidcore_geometry9::methods::*;
    pub use crate::blend::fillet_law::arc_length::ArcLengthMapInGeometry10;
    pub use crate::blend::fillet_law::arc_length::FilletLawInGeometry10;
    pub use crate::blend::fillet_section::section::GnSectionFsgInGeometry10;
    pub use crate::geom::grid::SurfaceGridElementInGeometry10;
    pub use crate::geom::grid::SurfaceGridElementInGeometry10Part2;
    pub use crate::geom::grid::GridInGeometry10;
    pub use crate::offset::draft::definition::ConeInGeometry10;
    pub use crate::surface::cone::continued::ConeInGeometry10Part2;
    pub use crate::surface::cone::p2::ConeInGeometry10Part3;
    pub use crate::surface::cone::p3::ConeInGeometry10Part4;
    pub use crate::surface::cone::p3::ConeInGeometry10Part5;
    pub use crate::surface::continued::SurfaceInGeometry10;
    pub use crate::surface::extend::SurfaceInGeometry10Part2;
    pub use crate::surface::extend::sides::SurfaceInGeometry10Part3;
    pub use crate::surface::extend::uniform::SurfaceInGeometry10Part4;
    pub use crate::surface::offset_surface::OffsetSurfaceInGeometry10;
    pub use crate::surface::procedural_blend::ProceduralBlendInGeometry10;
    pub use crate::surface::procedural_blend::corner::SetbackFillInGeometry10;
    pub use crate::surface::procedural_blend::corner::SetbackDefinitionInGeometry10;
    pub use crate::surface::srf_in_volume::SrfInVolumeInGeometry10;
    pub use crate::surface::surf_of_extrusion::p2::SurfOfExtrusionInGeometry10;
    pub use crate::surface::surf_of_revolution::p2::SurfOfRevolutionInGeometry10;
    pub use crate::surface::surface::p1::SurfaceInGeometry10Part5;
    pub use crate::surface::surface::p2::SurfaceInGeometry10Part6;
    pub use crate::surface::surface::p3::SurfaceInGeometry10Part7;
    pub use crate::surface::surface::p5::SurfaceInGeometry10Part8;
}
