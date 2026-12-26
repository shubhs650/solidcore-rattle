// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::duplicate_edge_run` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::boolean::topology_intersector::duplicate_edge_run::*;
pub use ::solidcore_brep7::boolean::topology_intersector::duplicate_edge_run::*;

use crate::curve::curve::Curve;
use crate::error::boolean::BooleanStage;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::intersect::curve_class::p1::{CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::math::gamma;
use crate::query::api_queries::curve_closest_point;
use crate::surface::surface::p2::SurfaceKind;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, VertexId};
use crate::EntityRef;

use super::coincident_strip::FacePairIntersection;
use super::p1::can_imprint;
use super::p2::IntersectorBrepP2;

#[cfg(test)]
pub mod tests {

    use super::optional_check;
    use crate::error::SolidError;

    #[test]
    fn optional_check_maps_non_cancel_errors_and_propagates_cancellation() {
        assert_eq!(optional_check(Ok(42)).unwrap(), Some(42));
        let non_cancel = SolidError::invalid_input("test", "failed check");
        assert_eq!(optional_check::<i32>(Err(non_cancel)).unwrap(), None);

        let cancelled = SolidError::cancelled("test");
        assert!(optional_check::<i32>(Err(cancelled))
            .unwrap_err()
            .is_cancelled());

        let out_of_fuel = SolidError::OutOfFuel {
            operation: "test",
            spent: 1,
            limit: 1,
        };
        assert!(optional_check::<i32>(Err(out_of_fuel))
            .unwrap_err()
            .is_cancelled());
    }
}
