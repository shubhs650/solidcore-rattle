// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep7::topology::brep::*;

pub mod trim_extend;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::{create_parallel_projection_curves, edges, faces, regions, ParallelProjectionOptions};
pub use p10::{
    make_topology_from_data, merge_curves_on_surface_through_surface, MakeTopologyOptions,
    TopologyEnv, HEALER_VERSION,
};
pub use p2::{
    create_missing_uv_trim_curves, is_manifold_solid, is_sheet, shell_vertices, ArenaNotifyState,
};
pub use p3::{
    api_brep_copy, delete_face, new_brep, orient_trimmed_surfaces, topology_ref,
    with_kernel_callbacks, DeleteFaceOptions,
};
pub use p4::stitch_faces;
pub use p5::{
    make_edge_in_face, remove_topological_edges_and_vertices, stitch_and_orient, EdgeInFace,
    StitchAndOrientOptions,
};
pub use p7::copy_faces;
pub use p8::{
    create_face_from_surface, create_faces_with_curves, create_planar_face_with_3d_curves,
    create_planar_faces_with_3d_curves, FaceBuildEnv,
};
pub use p9::{make_vertex_loop, orient_sheet_surfaces, OrientSheetNote};
