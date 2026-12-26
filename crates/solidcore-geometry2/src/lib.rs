// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curves, surfaces and volumes, their evaluation, projection and intersection. Part 2 of 10, mostly `nurbs` and `surface`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub(crate) use ::solidcore_base::*;
pub(crate) use ::solidcore_geom::*;
pub(crate) use ::solidcore_geometry1::*;

pub(crate) mod error {
    pub(crate) use ::solidcore_base::error::*;
    pub(crate) mod blend {
        pub(crate) use ::solidcore_base::error::blend::*;
        pub(crate) use no_room::FitKind;
    }
}
pub(crate) mod math {
    pub(crate) use ::solidcore_base::math::*;
    pub(crate) use ::solidcore_geom::math::*;
}
pub(crate) mod topology {
    pub(crate) use ::solidcore_base::topology::*;
    pub(crate) use ::solidcore_geom::topology::*;
    pub(crate) use ::solidcore_geometry1::topology::*;
    pub(crate) mod brep {
        pub(crate) use ::solidcore_base::topology::brep::*;
        pub(crate) use ::solidcore_geom::topology::brep::*;
        pub(crate) use ::solidcore_geometry1::topology::brep::*;
        pub(crate) mod dome {
            pub(crate) use ::solidcore_base::topology::brep::dome::*;
            pub(crate) use crate::error::dome::DomeRefusal;
            pub(crate) use crate::error::dome::DomeShape;
        }
        pub(crate) mod validation {
            pub(crate) use ::solidcore_geom::topology::brep::validation::*;
            pub(crate) use ::solidcore_geometry1::topology::brep::validation::*;
        }
    }
    pub(crate) mod face {
        pub(crate) use ::solidcore_base::topology::face::*;
        pub(crate) use ::solidcore_geometry1::topology::face::*;
    }
}
pub mod blend;
pub mod curve;
pub mod eval;
pub mod geom;
pub(crate) mod heal {
    pub(crate) use ::solidcore_base::heal::*;
    pub(crate) use ::solidcore_geometry1::heal::*;
}
pub mod mass;
pub mod nurbs;
pub mod offset;
pub mod prism;
pub(crate) mod profile {
    pub(crate) use ::solidcore_base::profile::*;
    pub(crate) use crate::profile_count;
    pub(crate) use crate::profile_scope;
}
pub(crate) mod query {
    pub(crate) use ::solidcore_geom::query::*;
    pub(crate) use ::solidcore_geometry1::query::*;
}
pub mod surface;
pub(crate) use error::EntityRef;
pub(crate) use error::Result;
pub(crate) use error::SolidError;
pub(crate) use kernel::CancelToken;
pub(crate) use kernel::KernelOptions;
pub(crate) use kernel::Rng;
pub(crate) use kernel::Tolerances;
pub(crate) use math::Point2;
pub(crate) use math::Point3;
pub(crate) use math::Transform;
pub(crate) use math::Vec2;
pub(crate) use math::Vec3;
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
    pub use crate::nurbs::srf_offset::SurfaceInGeometry2;
}
