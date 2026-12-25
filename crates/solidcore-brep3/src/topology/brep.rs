// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep2::topology::brep::*;

pub mod p1;
pub mod p10;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;
pub mod p7;
pub mod p9;
pub mod planar_section;
pub mod validation;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::edges;
pub use p1::faces;
pub use p1::regions;
pub use p1::ParallelProjectionOptions;
pub use p10::MakeTopologyOptions;
pub use p10::TopologyEnv;
pub use p10::HEALER_VERSION;
pub use p2::{
    create_missing_uv_trim_curves, is_manifold_solid, is_sheet, shell_vertices, ArenaNotifyState,
};
pub use p3::new_brep;
pub use p3::topology_ref;
pub use p3::with_kernel_callbacks;
pub use p3::DeleteFaceOptions;
pub use p5::EdgeInFace;
pub use p5::StitchAndOrientOptions;
pub use p9::{make_vertex_loop, orient_sheet_surfaces, OrientSheetNote};
