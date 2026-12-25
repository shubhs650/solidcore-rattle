// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_removal::chain` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend6::blend::fillet_removal::chain::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use super::chain_edit::{remove_chain, Junction, Section};
use super::{
    bspline_part_with_nurb, defect, delete_fillet_face, edge_curve, editing_disabled, face_surface,
    null, own, refused,
};
use crate::blend::fillet_exact::{
    circle_spine_station, classify_blend_spine, BlendQuadric, BlendSpine, ExactBlend, QuadricKind,
};
use crate::curve::curve::Curve;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::Line;
use crate::error::blend::{BlendFailure, RemovalRefusal as R};
use crate::error::{Result, SolidError};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::{intersect_two_planes, PlanesIntersection};
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::implicit::{curve_lies_on, curve_off_bound, AnalyticSupport};
use crate::topology::brep::validation;
use crate::topology::{edge, face, vertex, Brep, EdgeId, FaceId, VertexId};

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::geom::assert_array::{labels::SURFACE_TYPE, AssertArray, AssertReport, ReportSpec};

    #[test]
    fn a_conic_support_intersection_names_the_unsupported_sharp_curve() {
        let spine = ExactBlend {
            spine: BlendSpine::Conic,
            ..Default::default()
        };
        let err = sharp_corner(&spine, Point3::ZERO, Point3::ZERO, Vec3::Z).unwrap_err();
        assert_eq!(
            err.blend_failure(),
            Some(&BlendFailure::RemovalRefused(R::UnsupportedSharpSpine(
                BlendSpine::Conic
            )))
        );
    }

    #[test]
    fn chain_validation_identifies_the_check_that_refused_the_edit() {
        let input = validation::Standing {
            check: validation::BrepCheck {
                pointers: validation::PointerCheck::Passed,
                pointer_reports: AssertArray::new(),
                assert_valid: Some(true),
                reports: AssertArray::new(),
            },
            manifold: true,
        };
        let check_reason = |found: &validation::Standing, why| {
            let err = validate_chain(&input, found).unwrap_err();
            assert_eq!(err.blend_failure(), Some(&BlendFailure::Defect { why }));
        };
        let mut found = input.clone();
        found.manifold = false;
        check_reason(&found, "the chain edit made a manifold solid non-manifold");
        found.check.assert_valid = None;
        check_reason(&found, "the edited body's geometry could not be checked");
        let report = AssertReport::new(ReportSpec {
            test_class: SURFACE_TYPE,
            test_index: 4,
            ..Default::default()
        })
        .unwrap();
        let name = report.name;
        found.check.assert_valid = Some(false);
        assert!(found.check.reports.add_unique_delete_duplicate(report));
        check_reason(&found, name);
        assert!(validate_chain(&found, &found).is_ok());
    }
}
