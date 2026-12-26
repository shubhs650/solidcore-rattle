// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! STEP (ISO 10303) import and export: Part 42 geometry and topology read from the Part 21 exchange structure into B-rep records, and written back. Part 3 of 3, mostly `topology` and `write`.
//!
//! A part of `solidcore-step`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_step2::*;

pub mod assembly;
pub mod material;
pub use solidcore_record::step::p21;
pub mod tessellated;
pub mod topology;
pub mod validation;
pub mod write;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_step2::methods::*;
    pub use crate::assembly::AssemblyInStep3;
}
