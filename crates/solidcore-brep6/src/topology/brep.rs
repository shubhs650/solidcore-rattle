// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::brep::*;
pub(crate) use ::solidcore_geom::topology::brep::*;
pub(crate) use ::solidcore_geometry1::topology::brep::*;
pub(crate) use ::solidcore_geometry4::topology::brep::*;
pub(crate) use ::solidcore_geometry6::topology::brep::*;
pub(crate) use ::solidcore_geometry10::topology::brep::*;
pub(crate) use ::solidcore_brep1::topology::brep::*;
pub(crate) use ::solidcore_brep2::topology::brep::*;
pub(crate) use ::solidcore_brep3::topology::brep::*;
pub(crate) use ::solidcore_brep4::topology::brep::*;
pub(crate) use ::solidcore_brep5::topology::brep::*;

pub mod cutting;
pub(crate) mod dome {
    pub(crate) use ::solidcore_base::topology::brep::dome::*;
    pub(crate) use ::solidcore_brep5::topology::brep::dome::*;
    pub(crate) use crate::error::dome::DomeRefusal;
    pub(crate) use crate::error::dome::DomeShape;
}
pub mod p1;
pub mod p10;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;
pub mod p7;
pub(crate) mod p8 {
    pub(crate) use ::solidcore_brep4::topology::brep::p8::*;
    pub(crate) use ::solidcore_brep5::topology::brep::p8::*;
}
pub mod p9;
pub mod planar_section;
pub mod trim_extend;
pub mod validation;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::create_parallel_projection_curves;
pub(crate) use p1::edges;
pub(crate) use p1::faces;
pub(crate) use p1::regions;
pub(crate) use p1::ParallelProjectionOptions;
pub use p10::merge_curves_on_surface_through_surface;
pub(crate) use p10::MakeTopologyOptions;
pub(crate) use p10::TopologyEnv;
pub(crate) use p10::HEALER_VERSION;
pub(crate) use p2::{
    create_missing_uv_trim_curves, is_manifold_solid, is_sheet, shell_vertices, ArenaNotifyState,
};
pub(crate) use p3::api_brep_copy;
pub(crate) use p3::delete_face;
pub(crate) use p3::new_brep;
pub use p3::orient_trimmed_surfaces;
pub(crate) use p3::topology_ref;
pub(crate) use p3::with_kernel_callbacks;
pub(crate) use p3::DeleteFaceOptions;
pub use p4::stitch_faces;
pub use p5::make_edge_in_face;
pub use p5::remove_topological_edges_and_vertices;
pub use p5::stitch_and_orient;
pub(crate) use p5::EdgeInFace;
pub(crate) use p5::StitchAndOrientOptions;
pub(crate) use p8::FaceBuildEnv;
pub(crate) use p9::{make_vertex_loop, orient_sheet_surfaces, OrientSheetNote};
