// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! # solidcore-offset
//!
//! Offsetting, shelling and thickening of solids, and the local operation that drives them
//! (docs/offset-and-shell.md). A layer of the kernel: it builds on `solidcore-kernel`, and
//! nothing below it names it.
//!
//! The modules keep their paths: the kernel's modules are re-exported under their own names,
//! so `crate::<module>::…` resolves as it did, and `offset` and `topology` join the kernel's
//! parts of them with this crate's.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_offset1::*;
pub use ::solidcore_offset2::*;
pub use ::solidcore_offset3::*;

#[cfg(any(test, feature = "test-support"))]
pub mod offset;
#[cfg(not(any(test, feature = "test-support")))]
pub mod offset {
    pub use ::solidcore_offset1::offset::*;
    pub use ::solidcore_offset2::offset::*;
    pub use ::solidcore_offset3::offset::*;
    pub mod construction {
        pub use ::solidcore_offset1::offset::construction::*;
        pub use ::solidcore_offset2::offset::construction::*;
        pub use ::solidcore_offset3::offset::construction::*;
        pub mod mitres {
            pub use ::solidcore_offset1::offset::construction::mitres::*;
            pub use ::solidcore_offset2::offset::construction::mitres::*;
            pub use ::solidcore_offset3::offset::construction::mitres::*;
        }
    }
    pub mod offset_executive {
        pub use ::solidcore_offset1::offset::offset_executive::*;
        pub use ::solidcore_offset2::offset::offset_executive::*;
        pub use ::solidcore_offset3::offset::offset_executive::*;
        pub mod attributes {
            pub use ::solidcore_offset1::offset::offset_executive::attributes::*;
            pub use ::solidcore_offset2::offset::offset_executive::attributes::*;
        }
        pub mod cancel {
            pub use ::solidcore_offset1::offset::offset_executive::cancel::*;
            pub use ::solidcore_offset2::offset::offset_executive::cancel::*;
            pub use ::solidcore_offset3::offset::offset_executive::cancel::*;
        }
        pub mod eliminated_strip {
            pub use ::solidcore_offset1::offset::offset_executive::eliminated_strip::*;
            pub use ::solidcore_offset2::offset::offset_executive::eliminated_strip::*;
        }
        pub mod extinct_branches {
            pub use ::solidcore_offset1::offset::offset_executive::extinct_branches::*;
            pub use ::solidcore_offset2::offset::offset_executive::extinct_branches::*;
        }
        pub mod p1 {
            pub use ::solidcore_offset1::offset::offset_executive::p1::*;
            pub use ::solidcore_offset2::offset::offset_executive::p1::*;
            pub use ::solidcore_offset3::offset::offset_executive::p1::*;
        }
        pub mod p2 {
            pub use ::solidcore_offset2::offset::offset_executive::p2::*;
            pub use ::solidcore_offset3::offset::offset_executive::p2::*;
        }
    }
    pub mod offset_faces {
        pub use ::solidcore_offset1::offset::offset_faces::*;
        pub use ::solidcore_offset2::offset::offset_faces::*;
        pub use ::solidcore_offset3::offset::offset_faces::*;
        pub mod holes {
            pub use ::solidcore_offset2::offset::offset_faces::holes::*;
            pub use ::solidcore_offset3::offset::offset_faces::holes::*;
        }
        pub use crate::error::offset::OffsetFacesRefusal;
    }
    pub mod offset_geometry_creation {
        pub use ::solidcore_offset1::offset::offset_geometry_creation::*;
        pub(crate) use crate::curve::joint_copies::remove_joint_copies;
    }
    pub mod thin_features {
        pub use ::solidcore_offset1::offset::thin_features::*;
        pub use ::solidcore_offset3::offset::thin_features::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod topology;
#[cfg(not(any(test, feature = "test-support")))]
pub mod topology {
    pub use ::solidcore_offset1::topology::*;
    pub use ::solidcore_offset2::topology::*;
    pub use ::solidcore_offset3::topology::*;
    pub mod brep {
        pub use ::solidcore_offset1::topology::brep::*;
        pub use ::solidcore_offset2::topology::brep::*;
        pub use ::solidcore_offset3::topology::brep::*;
        pub mod local_operation {
            pub use ::solidcore_offset2::topology::brep::local_operation::*;
            pub use ::solidcore_offset3::topology::brep::local_operation::*;
        }
    }
}

pub(crate) use solidcore_blend::blend;
pub(crate) use solidcore_kernel::{
    boolean, curve, error, geom, heal, intersect, kernel, mass, math, nurbs, primitive, profile,
    query, surface, Result, SolidError,
};
pub(crate) use solidcore_sweep::sweep;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_offset1::methods::*;
    pub use ::solidcore_offset2::methods::*;
    pub use ::solidcore_offset3::methods::*;
}
