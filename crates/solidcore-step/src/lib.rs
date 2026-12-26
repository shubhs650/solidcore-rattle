// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! STEP (ISO 10303) for solidcore. [`p21`] (`solidcore-record`'s) reads the exchange structure,
//! [`read`] turns its geometry entities into the plain curves and surfaces of [`geom`], and
//! [`write`] writes them back, with [`write::product`] writing whole AP242 files of products,
//! assemblies and solidcore bodies. Written from the public ISO 10303-21 and -42 specifications.
//! [`topology`] reads solids (vertices to shells) into the kernel-neutral B-rep, schema 4, and
//! [`units`] the units of a representation context. [`validation`] reads the volume, area and
//! centre a file states for its parts and checks them against the bodies an importer built, and
//! [`material`] the physical material (name and density) a file states for them. [`tessellated`]
//! reads the parts a file gives as triangles.
//! Nothing here names an application: a file's header says what its caller gives.
//!
//! Origin: SolidCraft's `crates/step` (MIT OR Apache-2.0), moved here with its history (RFC 0003,
//! 1.5). Curves and surfaces of the record are evaluated, and their exact forms made, by the
//! kernel's `solidcore::eval`, converting through `solidcore-convert` (the private `kernel`
//! module).
#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable)]
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_step1::*;
pub use ::solidcore_step2::*;
pub use ::solidcore_step3::*;

#[cfg(any(test, feature = "test-support"))]
pub mod assembly;
#[cfg(not(any(test, feature = "test-support")))]
pub mod assembly {
    pub use ::solidcore_step1::assembly::*;
    pub use ::solidcore_step2::assembly::*;
    pub use ::solidcore_step3::assembly::*;
}
#[cfg(any(test, feature = "test-support"))]
pub mod kernel;
#[cfg(not(any(test, feature = "test-support")))]
pub mod kernel {
    pub use ::solidcore_step1::kernel::*;
    pub(crate) use solidcore::eval::uv::Starts;
    pub(crate) use solidcore::eval::uv::unwrap;
    #[cfg(test)]
    pub(crate) use counts::shell_signs_certified;
    pub mod form {
        pub use ::solidcore_step1::kernel::form::*;
        pub(crate) use solidcore::eval::form::MAX_WOUND_QUARTERS;
        pub(crate) use solidcore::eval::form::angle;
        pub(crate) use solidcore::eval::form::param;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod material;
pub use solidcore_record::step::p21;
#[cfg(any(test, feature = "test-support"))]
pub mod tessellated;
#[cfg(any(test, feature = "test-support"))]
pub mod topology;
#[cfg(not(any(test, feature = "test-support")))]
pub mod topology {
    pub use ::solidcore_step1::topology::*;
    pub use ::solidcore_step2::topology::*;
    pub use ::solidcore_step3::topology::*;
    pub mod swept {
        pub use ::solidcore_step1::topology::swept::*;
        pub use ::solidcore_step2::topology::swept::*;
    }
}
#[cfg(any(test, feature = "test-support"))]
pub mod units;
#[cfg(any(test, feature = "test-support"))]
pub mod validation;
#[cfg(any(test, feature = "test-support"))]
pub mod write;
#[cfg(not(any(test, feature = "test-support")))]
pub mod write {
    pub use ::solidcore_step1::write::*;
    pub use ::solidcore_step3::write::*;
}

#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
pub mod geom_tests;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_step1::methods::*;
    pub use ::solidcore_step2::methods::*;
    pub use ::solidcore_step3::methods::*;
}
