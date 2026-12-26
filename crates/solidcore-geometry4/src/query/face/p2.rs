// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::face::p2::*;

use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::point_set::PointContainment;
use crate::geom::tree::{NodeClass, NodeData};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::query::r#loop::UvContainment;
use crate::surface::surface_cache::p1::FaceContainment;
use crate::surface::surface_cache::p1::SurfaceCacheState;
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::loopuse;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::LoopId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

pub const OP_CLASSIFY: &str = "query::face::p2::point_classify";

pub fn null(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::invalid_input(operation, reason)
}

// ---- the face of a face surface's trimmed cache ------------------------------------------

pub const OP_CACHE_FACE: &str = "query::face::p2::BrepCacheFace";

pub fn cache_face_entity(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP_CACHE_FACE, reason)
}

/// The vertices of a face in [`face_vertices`] order (all loops) with a box search
/// over their points, for a run of [`point_classify_indexed`] calls on a face whose
/// topology does not change between them (the fork's `SmFaceVertexIndex`, #431).
pub struct FaceVertexIndex {
    pub face: FaceId,
    pub vertices: Vec<VertexId>,
    pub search: SpatialIndex,
    pub max_vertex_tol: f64,
}

impl FaceVertexIndex {

    /// The vertices a box search finds within `pad` of `p`, in [`face_vertices`]
    /// order (all of them when `p` or `pad` is not finite).
    pub fn near(&self, p: Point3, pad: f64) -> Vec<VertexId> {
        self.search
            .near_point(p, pad)
            .into_iter()
            .filter_map(|i| self.vertices.get(i).copied())
            .collect()
    }
}

/// The failure of [`point_classify`] when no loop of the face `this` classifies the point
/// (upstream `SM_ERR`, about the face).
pub fn no_loop_classifies(this: EntityRef) -> SolidError {
    crate::error::Failure::new(OP_CLASSIFY, QueryFailure::NoLoopClassifies)
        .at(this)
        .into_error()
}
