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

pub(crate) mod dome {
    pub(crate) use ::solidcore_base::topology::brep::dome::*;
    pub(crate) use crate::error::dome::DomeRefusal;
    pub(crate) use crate::error::dome::DomeShape;
}
pub mod flat_corners_off;
pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::topology::brep::p1::*;
    pub(crate) use ::solidcore_geometry6::topology::brep::p1::*;
    pub(crate) use ::solidcore_brep1::topology::brep::p1::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p1::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p1::*;
}
pub mod p10;
pub(crate) mod p2 {
    pub(crate) use ::solidcore_brep1::topology::brep::p2::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p2::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p2::*;
}
pub mod p3;
pub mod p5;
pub(crate) mod p6 {
    pub(crate) use ::solidcore_brep2::topology::brep::p6::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p6::*;
}
pub mod p8;
pub mod p9;
pub mod primitive_outward;
pub mod trim_extend;
pub mod validation;
pub mod vertex_fans;

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::edges;
pub(crate) use p1::faces;
pub(crate) use p1::regions;
pub(crate) use p1::ParallelProjectionOptions;
pub(crate) use p10::MakeTopologyOptions;
pub(crate) use p10::TopologyEnv;
pub(crate) use p10::HEALER_VERSION;
pub(crate) use p2::{
    create_missing_uv_trim_curves, is_manifold_solid, is_sheet, shell_vertices, ArenaNotifyState,
};
pub use p3::api_brep_copy;
pub use p3::delete_face;
pub(crate) use p3::new_brep;
pub(crate) use p3::topology_ref;
pub(crate) use p3::with_kernel_callbacks;
pub(crate) use p3::DeleteFaceOptions;
pub(crate) use p5::EdgeInFace;
pub(crate) use p5::StitchAndOrientOptions;
pub use p8::FaceBuildEnv;
pub(crate) use p9::{make_vertex_loop, orient_sheet_surfaces, OrientSheetNote};
