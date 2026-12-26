// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p4::arena_pair` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep3::boolean::merge::p4::arena_pair::*;
pub use ::solidcore_brep5::boolean::merge::p4::arena_pair::*;
pub use ::solidcore_brep6::boolean::merge::p4::arena_pair::*;

use super::notification_keys::NotificationKeys;
use crate::boolean::topology_intersector::p1 as ti;
use crate::boolean::topology_intersector::p1::IntersectorBrep;
use crate::boolean::topology_intersector::p2::IntersectorBrepP2;
use crate::boolean::topology_intersector::p3::IntersectorBrepP3;
use crate::curve::curve::Curve as SmCurve;
use crate::error::boolean::BooleanFailure;
use crate::error::geom::GeomFailure;
use crate::geom::a_object::BREP_TYPE;
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{ObjectRef, ShapeMember};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{update_object_tolerance_within, TopologyToUpdate};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::curve_class::p6::{MergeContext, MergeIntervalBrep};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, MergeOutputs, PointClassType, PointClassification,
};
use crate::intersect::topology_solver::p1::TopologyObjects;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::BrepQuery;
use crate::query::face::p2::{
    curve_on_classify, curve_on_classify_mut, point_classify, CurveOnClassifyBrep,
    CurveOnClassifyObjects, FaceBrep, PointClassifyOptions,
};
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p7;
use crate::topology::brep_cache::{arena_identity, BrepCache, CacheObject, CacheSource};
use crate::topology::edge as ed;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3 as fp3;
use crate::topology::face::p3::{FaceIntersectCaches, FaceIntersectOptions, IntersectObject};
use crate::topology::loopuse as lu;
use crate::topology::proto_topology::p1::ProtoTopology;
use crate::topology::proto_topology::{ProtoBrep, ProtoGeometry};
use crate::topology::vertex as vx;
use crate::topology::{
    Brep, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, RegionId, VertexId,
    VertexuseId,
};
use crate::{EntityRef, SolidError};
use std::cell::Cell;
use std::rc::Rc;

#[cfg(test)]
pub mod tests {

    use super::*;
    use std::error::Error as _;

    #[test]
    fn a_bounded_update_refusal_keeps_the_geometry_cause() {
        let geom = SolidError::geom(
            "geom::tol",
            GeomFailure::ToleranceGrowthPastBound {
                needed: 6.0,
                bound: 5.0,
            },
        );
        let refusal = growth_past_bound(geom.clone());
        assert!(refusal.is_edge_merge_overreach(), "{refusal:?}");
        assert_eq!(
            refusal.boolean_failure(),
            Some(&BooleanFailure::EdgeMergeOverreaches {
                needed: 6.0,
                limit: 5.0,
            })
        );
        assert_eq!(
            refusal
                .failure()
                .and_then(|failure| failure.source())
                .map(ToString::to_string),
            Some(geom.to_string()),
            "the typed geometry failure is the cause"
        );
        // the class is the geometry failure's, so the hard refusal is unchanged
        assert_eq!(refusal.kind(), geom.kind());
        assert_eq!(refusal.is_defect(), geom.is_defect());
        assert_eq!(refusal.is_refusal(), geom.is_refusal());

        // a failure that is not the bound passes through unchanged
        let other = invalid("not the bound");
        assert_eq!(growth_past_bound(other.clone()), other);
    }
}
