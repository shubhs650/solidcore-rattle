// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mesh_fit` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::mesh_fit::*;
pub use ::solidcore_ops3::mesh_fit::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::mesh_reconstruction::{
    reconstruct_with_diagnostics, ReconstructionError, MAX_TRIANGLES,
};
pub use solidcore::mesh_reconstruction::{ReconstructionKind, FACE_ORDER_VERSION};
use solidcore::SolidError;
use solidcore_convert::vec3;
use solidcore_record::{brep::Brep, Vec3};

use crate::body::Body;
pub use crate::faceted_exchange::repair::RepairReport;
use crate::faceted_exchange::repair::{self, RepairError};
use crate::session::run;
use crate::{Error, Result};

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore::methods::*;

    use super::*;

    #[test]
    fn source_meshes_export_analytic_and_faceted_records() {
        let positions = [
            [0., 0., 0.],
            [2., 0., 0.],
            [2., 3., 0.],
            [0., 3., 0.],
            [0., 0., 4.],
            [2., 0., 4.],
            [2., 3., 4.],
            [0., 3., 4.],
        ]
        .map(|[x, y, z]| Vec3::new(x, y, z));
        let triangles = [
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        let analytic = reconstruct_mesh(&positions, &triangles, 0.05).unwrap();
        assert_eq!(analytic.kind, ReconstructionKind::Analytic);
        assert_eq!(analytic.body.faces.len(), 6);
        analytic.body.validate_built().unwrap();
        let (body, _) = Body::from_record(&analytic.body, true).unwrap();
        assert!((body.mass_properties(1e-7).unwrap().volume - 24.).abs() < 1e-7);
        let points = [
            [1., 0., 0.],
            [0., 1., 0.],
            [-1., 0., 0.],
            [0., -1., 0.],
            [0., 0., 1.],
            [0., 0., -1.],
        ]
        .map(|[x, y, z]| Vec3::new(x, y, z));
        let triangles = [
            [4, 0, 1],
            [4, 1, 2],
            [4, 2, 3],
            [4, 3, 0],
            [5, 1, 0],
            [5, 2, 1],
            [5, 3, 2],
            [5, 0, 3],
        ];
        let faceted = reconstruct_mesh(&points, &triangles, 0.05).unwrap();
        assert_eq!(faceted.kind, ReconstructionKind::Faceted);
        assert_eq!(faceted.body.faces.len(), 8);
        faceted.body.validate_built().unwrap();
        assert!(
            (crate::faceted::faceted_volume(&faceted.body)
                .unwrap()
                .unwrap()
                - 4. / 3.)
                .abs()
                < 1e-10
        );
        let (body, _) = Body::from_record(&faceted.body, true).unwrap();
        assert!((body.mass_properties(1e-7).unwrap().volume - 4. / 3.).abs() < 1e-7);
    }

    #[test]
    fn oversized_mesh_refusal_names_the_reduction_target() {
        let error = reconstruct_mesh(&[], &vec![[0, 0, 0]; MAX_TRIANGLES + 1], 0.05)
            .unwrap_err()
            .to_string();
        assert!(
            error.contains(&format!("{} triangles", MAX_TRIANGLES + 1)),
            "{error}"
        );
        assert!(
            error.contains(&format!(
                "reduce the mesh to {MAX_TRIANGLES} triangles or fewer before converting"
            )),
            "{error}"
        );
    }

    #[test]
    fn a_folded_sliver_refusal_names_the_failed_check() {
        // A closed pyramid with a base folded over a narrow triangle on the base plane.
        let positions = [
            [0., 0., 0.],
            [5., 8., 0.],
            [10., 0., 0.],
            [5., 1e-5, 0.],
            [5., 4., 6.],
        ]
        .map(|[x, y, z]| Vec3::new(x, y, z));
        let triangles = [
            [0, 2, 3],
            [0, 1, 2],
            [1, 0, 4],
            [2, 1, 4],
            [3, 2, 4],
            [0, 3, 4],
        ];
        let Err(Error::Mesh(reason)) = reconstruct_mesh(&positions, &triangles, 0.05) else {
            panic!("the sliver must be refused by the faceted validity check");
        };
        assert!(
            reason.starts_with("faceted solid failed geometry validation: "),
            "{reason}"
        );
        assert!(
            reason.contains("Open surface has partially coincident boundaries"),
            "{reason}"
        );
        assert!(!reason.contains("rebuilt face"), "{reason}");
    }

    #[test]
    fn public_mesh_conversion_preserves_malformed_and_current_budget_refusals() {
        let positions = [Vec3::ZERO, Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.)];
        assert!(matches!(
            reconstruct_mesh(&positions, &[[0, 1, 2]], 0.05),
            Err(Error::Mesh(_))
        ));
        assert!(matches!(
            reconstruct_mesh(&positions, &[[0, 1, u32::MAX]], 0.05),
            Err(Error::Mesh(_))
        ));
        let triangles = reconstruct_mesh(&[], &vec![[0, 0, 0]; MAX_TRIANGLES + 1], 0.05)
            .unwrap_err()
            .to_string();
        assert!(
            triangles.contains(&format!("{} triangles", MAX_TRIANGLES + 1)),
            "{triangles}"
        );
        assert!(
            triangles.contains(&format!(
                "reduce the mesh to {MAX_TRIANGLES} triangles or fewer"
            )),
            "{triangles}"
        );
        let vertices = reconstruct_mesh(&vec![Vec3::ZERO; MAX_TRIANGLES * 3 + 1], &[], 0.05)
            .unwrap_err()
            .to_string();
        let max_vertices = MAX_TRIANGLES * 3;
        assert!(
            vertices.contains(&format!("{} vertices", max_vertices + 1)),
            "{vertices}"
        );
        assert!(
            vertices.contains(&format!("more than the {max_vertices} conversion can take")),
            "{vertices}"
        );
        for tolerance in [f64::NAN, f64::INFINITY, 0., -1., 2.] {
            assert!(matches!(
                reconstruct_mesh(&positions, &[[0, 1, 2]], tolerance),
                Err(Error::Mesh(_))
            ));
        }
    }

    /// #36058: a mesh past the repair's size is refused with its count, the repair's limit and
    /// the size to reduce it under (conversion's, the smaller), not "the mesh is too large to
    /// repair". Conversion counts the repaired mesh, which gains triangles where holes are
    /// filled, so the words ask for fewer than that size and say why (#36110 review): a source
    /// of exactly that size could still be refused after the repair.
    #[test]
    fn a_mesh_too_large_to_repair_is_refused_with_its_size_the_limit_and_the_route() {
        let most = repair::MOST_TRIANGLES;
        let corners = [
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];
        let refused = match repair_mesh(&corners, &vec![[0, 1, 2]; most + 1], &|| false) {
            Err(Error::Mesh(why)) => why.to_string(),
            other => panic!("expected a mesh refusal, got {other:?}"),
        };
        for words in [
            format!("{} triangles", most + 1),
            format!("more than the {most} the repair can take"),
            format!("reduce the mesh to fewer than {MAX_TRIANGLES} triangles"),
            format!("conversion takes at most {MAX_TRIANGLES} after the repair"),
            "adds triangles where it fills holes".to_string(),
        ] {
            assert!(refused.contains(&words), "{refused}");
        }
    }

    /// #36058 review: under the size limit, the repair's work limit is not only the holes': it is
    /// shared by splitting edges, pairing the triangles of crowded edges, filling holes and turning
    /// closed shells by their nesting, so the refusal names the work and the four stages, never
    /// only the holes; and, since the repair ends a failed memory reservation the same way, it
    /// names the memory and the advice to free some too. 25,000 closed
    /// tetrahedra share one edge, each with one triangle running along it each way and no other
    /// defect, so pairing that edge weighs 25,000 x 25,000 pairs, past the limit, before any hole
    /// is looked at (there is none).
    #[test]
    fn a_work_limit_reached_before_any_hole_is_filled_names_the_work_not_the_holes() {
        let mut points = vec![Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0)];
        let mut triangles: Vec<[u32; 3]> = Vec::new();
        for i in 0..25_000_u32 {
            let z = 0.5 + f64::from(i) * 0.1;
            let (a, b) = (2 + 2 * i, 3 + 2 * i);
            points.push(Vec3::new(5.0, 1.0, z));
            points.push(Vec3::new(5.0, -1.0, z));
            // a tetrahedron on the shared edge 0-1, every other edge shared by two of its faces
            triangles.extend([[0, 1, a], [1, 0, b], [0, a, b], [1, b, a]]);
        }
        let refused = match repair_mesh(&points, &triangles, &|| false) {
            Err(Error::Mesh(why)) => why.to_string(),
            other => panic!("expected a mesh refusal, got {other:?}"),
        };
        for words in [
            "100000 triangles",
            "needs more repair work than the repair's limit allows",
            "more points than the repair can number (4294967296)",
            "to sort out edges that more than two triangles share",
            "to turn each closed shell by the shells it lies inside",
            "or more memory than the repair could get",
            "or free some memory",
        ] {
            assert!(refused.contains(words), "{refused}");
        }
        assert!(!refused.contains("holes too large"), "{refused}");
    }
}
