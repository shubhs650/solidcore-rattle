// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Unit tests of kernel modules that build blends to test them: the kernel's own tests
//! cannot name the blend crate above it.

pub mod blend_fillet_classification;
pub mod blend_fillet_section_definition_box;
pub mod error_blend;
pub mod mass_enclosure;
pub mod query_tangent_edge;
pub mod surface_extend;
pub mod surface_extend_local_iso;
pub mod topology_brep_mirror;
