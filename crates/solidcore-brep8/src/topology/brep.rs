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
pub(crate) use ::solidcore_brep6::topology::brep::*;
pub(crate) use ::solidcore_brep7::topology::brep::*;

pub(crate) mod cutting {
    pub(crate) use ::solidcore_brep5::topology::brep::cutting::*;
    pub(crate) use ::solidcore_brep6::topology::brep::cutting::*;
    pub(crate) use ::solidcore_brep7::topology::brep::cutting::*;
}
pub(crate) mod dome {
    pub(crate) use ::solidcore_base::topology::brep::dome::*;
    pub(crate) use ::solidcore_brep5::topology::brep::dome::*;
    pub(crate) use ::solidcore_brep7::topology::brep::dome::*;
    pub(crate) use crate::error::dome::DomeRefusal;
    pub(crate) use crate::error::dome::DomeShape;
}
pub(crate) mod enclosing {
    pub(crate) use ::solidcore_brep5::topology::brep::enclosing::*;
    pub(crate) use ::solidcore_brep7::topology::brep::enclosing::*;
}
pub(crate) mod mirror {
    pub(crate) use ::solidcore_brep5::topology::brep::mirror::*;
    pub(crate) use ::solidcore_brep7::topology::brep::mirror::*;
}
pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::topology::brep::p1::*;
    pub(crate) use ::solidcore_geometry6::topology::brep::p1::*;
    pub(crate) use ::solidcore_brep1::topology::brep::p1::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p1::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p1::*;
    pub(crate) use ::solidcore_brep5::topology::brep::p1::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p1::*;
    pub(crate) use ::solidcore_brep7::topology::brep::p1::*;
}
pub(crate) mod p10 {
    pub(crate) use ::solidcore_brep2::topology::brep::p10::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p10::*;
    pub(crate) use ::solidcore_brep4::topology::brep::p10::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p10::*;
    pub(crate) use ::solidcore_brep7::topology::brep::p10::*;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_brep1::topology::brep::p2::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p2::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p2::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p2::*;
}
pub(crate) mod p3 {
    pub(crate) use ::solidcore_geometry6::topology::brep::p3::*;
    pub(crate) use ::solidcore_geometry10::topology::brep::p3::*;
    pub(crate) use ::solidcore_brep1::topology::brep::p3::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p3::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p3::*;
    pub(crate) use ::solidcore_brep4::topology::brep::p3::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p3::*;
    pub(crate) use ::solidcore_brep7::topology::brep::p3::*;
}
pub(crate) mod p4 {
    pub(crate) use ::solidcore_brep3::topology::brep::p4::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p4::*;
}
pub(crate) mod p5 {
    pub(crate) use ::solidcore_geometry4::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep2::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep4::topology::brep::p5::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p5::*;
}
pub(crate) mod p6 {
    pub(crate) use ::solidcore_brep2::topology::brep::p6::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p6::*;
    pub(crate) use ::solidcore_brep5::topology::brep::p6::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p6::*;
}
pub(crate) mod p7 {
    pub(crate) use ::solidcore_brep3::topology::brep::p7::*;
    pub(crate) use ::solidcore_brep5::topology::brep::p7::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p7::*;
    pub(crate) use ::solidcore_brep7::topology::brep::p7::*;
}
pub(crate) mod p8 {
    pub(crate) use ::solidcore_brep4::topology::brep::p8::*;
    pub(crate) use ::solidcore_brep5::topology::brep::p8::*;
    pub(crate) use ::solidcore_brep7::topology::brep::p8::*;
}
pub(crate) mod p9 {
    pub(crate) use ::solidcore_brep2::topology::brep::p9::*;
    pub(crate) use ::solidcore_brep3::topology::brep::p9::*;
    pub(crate) use ::solidcore_brep4::topology::brep::p9::*;
    pub(crate) use ::solidcore_brep6::topology::brep::p9::*;
}
pub(crate) mod planar_section {
    pub(crate) use ::solidcore_brep3::topology::brep::planar_section::*;
    pub(crate) use ::solidcore_brep6::topology::brep::planar_section::*;
}
pub(crate) mod primitive_outward {
    pub(crate) use ::solidcore_brep4::topology::brep::primitive_outward::*;
    pub(crate) use ::solidcore_brep7::topology::brep::primitive_outward::*;
}
pub(crate) mod seam_turn {
    pub(crate) use ::solidcore_brep5::topology::brep::seam_turn::*;
    pub(crate) use ::solidcore_brep7::topology::brep::seam_turn::*;
}
pub(crate) mod sheet {
    pub(crate) use ::solidcore_brep5::topology::brep::sheet::*;
    pub(crate) use ::solidcore_brep7::topology::brep::sheet::*;
}
pub(crate) mod side_extend {
    pub(crate) use ::solidcore_brep5::topology::brep::side_extend::*;
    pub(crate) use ::solidcore_brep7::topology::brep::side_extend::*;
}
pub mod trim_extend;
pub(crate) mod validation {
    pub(crate) use ::solidcore_geom::topology::brep::validation::*;
    pub(crate) use ::solidcore_geometry1::topology::brep::validation::*;
    pub(crate) use ::solidcore_brep1::topology::brep::validation::*;
    pub(crate) use ::solidcore_brep2::topology::brep::validation::*;
    pub(crate) use ::solidcore_brep3::topology::brep::validation::*;
    pub(crate) use ::solidcore_brep4::topology::brep::validation::*;
    pub(crate) use ::solidcore_brep5::topology::brep::validation::*;
    pub(crate) use ::solidcore_brep6::topology::brep::validation::*;
    pub(crate) use ::solidcore_brep7::topology::brep::validation::*;
    pub(crate) mod assert_valid {
        pub(crate) use ::solidcore_geom::topology::brep::validation::assert_valid::*;
        pub(crate) use ::solidcore_brep1::topology::brep::validation::assert_valid::*;
        pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::*;
        pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::*;
        pub(crate) use ::solidcore_brep4::topology::brep::validation::assert_valid::*;
        pub(crate) use ::solidcore_brep6::topology::brep::validation::assert_valid::*;
        pub(crate) use ::solidcore_brep7::topology::brep::validation::assert_valid::*;
        pub(crate) mod brep {
            pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::brep::*;
            pub(crate) use ::solidcore_brep4::topology::brep::validation::assert_valid::brep::*;
            pub(crate) use ::solidcore_brep7::topology::brep::validation::assert_valid::brep::*;
        }
        pub(crate) mod edge {
            pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::edge::*;
            pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::edge::*;
        }
        pub(crate) mod face {
            pub(crate) use ::solidcore_brep4::topology::brep::validation::assert_valid::face::*;
            pub(crate) use ::solidcore_brep6::topology::brep::validation::assert_valid::face::*;
        }
        pub(crate) mod seams {
            pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::seams::*;
            pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::seams::*;
            pub(crate) use ::solidcore_brep6::topology::brep::validation::assert_valid::seams::*;
        }
    }
    pub(crate) mod pointers {
        pub(crate) use ::solidcore_brep1::topology::brep::validation::pointers::*;
        pub(crate) use ::solidcore_brep2::topology::brep::validation::pointers::*;
    }
    pub(crate) mod soundness {
        pub(crate) use ::solidcore_brep5::topology::brep::validation::soundness::*;
        pub(crate) use ::solidcore_brep7::topology::brep::validation::soundness::*;
    }
    pub(crate) mod spatial {
        pub(crate) use ::solidcore_geometry1::topology::brep::validation::spatial::*;
        pub(crate) use ::solidcore_brep1::topology::brep::validation::spatial::*;
    }
    pub(crate) mod wide_vertices {
        pub(crate) use ::solidcore_brep3::topology::brep::validation::wide_vertices::*;
        pub(crate) use ::solidcore_brep4::topology::brep::validation::wide_vertices::*;
    }
}

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::{create_parallel_projection_curves, edges, faces, regions, ParallelProjectionOptions};
pub(crate) use p10::{
    make_topology_from_data, merge_curves_on_surface_through_surface, MakeTopologyOptions,
    TopologyEnv, HEALER_VERSION,
};
pub(crate) use p2::{
    create_missing_uv_trim_curves, is_manifold_solid, is_sheet, shell_vertices, ArenaNotifyState,
};
pub(crate) use p3::{
    api_brep_copy, delete_face, new_brep, orient_trimmed_surfaces, topology_ref,
    with_kernel_callbacks, DeleteFaceOptions,
};
pub(crate) use p4::stitch_faces;
pub(crate) use p5::{
    make_edge_in_face, remove_topological_edges_and_vertices, stitch_and_orient, EdgeInFace,
    StitchAndOrientOptions,
};
pub(crate) use p7::copy_faces;
pub(crate) use p8::{
    create_face_from_surface, create_faces_with_curves, create_planar_face_with_3d_curves,
    create_planar_faces_with_3d_curves, FaceBuildEnv,
};
pub(crate) use p9::{make_vertex_loop, orient_sheet_surfaces, OrientSheetNote};
