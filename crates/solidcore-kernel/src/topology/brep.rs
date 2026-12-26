// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::topology::brep::*;
pub use ::solidcore_geom::topology::brep::*;
pub use ::solidcore_geometry1::topology::brep::*;
pub use ::solidcore_geometry4::topology::brep::*;
pub use ::solidcore_geometry6::topology::brep::*;
pub use ::solidcore_geometry10::topology::brep::*;
pub use ::solidcore_brep1::topology::brep::*;
pub use ::solidcore_brep2::topology::brep::*;
pub use ::solidcore_brep3::topology::brep::*;
pub use ::solidcore_brep4::topology::brep::*;
pub use ::solidcore_brep5::topology::brep::*;
pub use ::solidcore_brep6::topology::brep::*;
pub use ::solidcore_brep7::topology::brep::*;
pub use ::solidcore_brep8::topology::brep::*;

pub mod cutting;
pub mod dome;
pub mod enclosing;
pub mod mirror;
pub mod outer_shells;
pub mod p1;
pub mod p10;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;
pub mod p7;
pub mod p8;
pub mod p9;
pub mod planar_section;
pub mod primitive_outward;
pub mod seam_turn;
pub mod sheet;
pub mod side_extend {
    pub use ::solidcore_brep5::topology::brep::side_extend::*;
    pub use ::solidcore_brep7::topology::brep::side_extend::*;
}
pub mod trim_extend;
pub mod validation;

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

#[cfg(test)]
pub mod tests {

    use super::is_outward_solid;
    use crate::kernel::{Kernel, KernelOptions};
    use crate::math::Vec3;
    use crate::primitive::api_primitives::{create_box, create_plane};
    use crate::topology::face::p1::flip_face_orientation;

    /// The kink codes are the kink checks' labels, and no other check is one: a surface's
    /// internal pole (`SmBSplineSurface` test 2) or a curve that kinks back on itself
    /// (`SmBSplineCurve` tests 9 and 10, a cusp) still fails [`super::solid_allowing_kinks_failure`].
    #[test]
    fn the_kink_codes_are_the_kink_checks_and_no_others() {
        use crate::geom::assert_array::labels::{
            is_kink, label_list, B_SPLINE_CURVE_TYPE, B_SPLINE_SURFACE_TYPE, KINKS, SURFACE_TYPE,
        };
        for &(t, list, test) in KINKS {
            let label = &label_list(t, list)[usize::try_from(test).unwrap()];
            assert!(
                matches!(label.name, "Bad CurveKink" | "Bad Surf Discontinuity"),
                "{t} {list} {test}: {}",
                label.name
            );
        }
        assert_eq!(
            label_list(B_SPLINE_SURFACE_TYPE, 0)[2].name,
            "Bad Internal Pole"
        );
        assert!(!is_kink(B_SPLINE_SURFACE_TYPE, 0, 2));
        assert_eq!(label_list(B_SPLINE_CURVE_TYPE, 0)[9].name, "Bad CurveCusp");
        assert!(!is_kink(B_SPLINE_CURVE_TYPE, 0, 9) && !is_kink(B_SPLINE_CURVE_TYPE, 0, 10));
        assert!(is_kink(SURFACE_TYPE, 0, 4));
    }

    /// A box faces out; the same box with every face flipped (still manifold, its volume still
    /// positive) does not, nor does a sheet.
    #[test]
    fn a_box_faces_out_and_its_flip_does_not() {
        let mut k = Kernel::new(&KernelOptions::default());
        let mut b = create_box(&mut k, Vec3::ZERO, 20.0, 20.0, 20.0).unwrap();
        assert!(is_outward_solid(&mut k, &mut b).unwrap());
        for f in b.face_list().to_vec() {
            flip_face_orientation(&mut b, f).unwrap();
        }
        assert!(crate::topology::brep::p2::is_manifold_solid(&b).unwrap());
        assert!(!is_outward_solid(&mut k, &mut b).unwrap());
        let mut sheet = create_plane(&mut k, Vec3::ZERO, 1.0, 1.0).unwrap();
        assert!(!is_outward_solid(&mut k, &mut sheet).unwrap());
        // and so for the solid test that allows kinks: a box has none, its flip is no solid
        let mut b = create_box(&mut k, Vec3::ZERO, 20.0, 20.0, 20.0).unwrap();
        assert_eq!(
            super::solid_allowing_kinks_failure(&mut k, &mut b).unwrap(),
            None
        );
        for f in b.face_list().to_vec() {
            flip_face_orientation(&mut b, f).unwrap();
        }
        assert!(super::solid_allowing_kinks_failure(&mut k, &mut b)
            .unwrap()
            .is_some());
    }
}
