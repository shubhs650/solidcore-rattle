// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::face_context` has in this crate, besides all that the crates below have under this name.


use core::fmt::{self, Debug};

use crate::error::surface::SurfaceFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::intersect::point_class::PointClassification;
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::query::face::p2::BrepCacheFace;
use crate::query::face::p2::PointClassifyOptions;
use crate::surface::surface_cache::p1::{FaceContainment, SurfaceCache};
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::{Brep, FaceId};

/// Face operations needed by a trimmed surface cache.
pub trait FaceQueries<O>: Debug {
    /// Returns the face's 3D zone tolerance.
    fn face_zone_tol_3d(&self, face: O) -> Result<f64>;

    /// Whether the face has loop uses ([`crate::topology::face::p4::has_loopuses`]):
    /// a trimmed cache's point test classifies only on such a face, and keeps every
    /// point on a face without loop uses.
    fn face_has_loopuses(&self, face: O) -> Result<bool>;

    /// Classifies a UV point against a face, returning its class and optional object.
    fn face_point_classify(
        &self,
        k: &Kernel,
        face: O,
        uv: Point2,
        src_tol: f64,
    ) -> Result<(i32, Option<O>)>;

    /// `GlobalPointSolve`'s fast-drop classification uses boundary intersections
    /// on and forced UV classification off, unlike the trim-cache override.
    /// Adapters must explicitly support these flags rather than dropping them.
    fn face_point_classify_fast_drop(
        &self,
        k: &Kernel,
        face: O,
        uv: Point2,
        src_tol: f64,
    ) -> Result<(i32, Option<O>)>;

    /// `SmEdge::GetTolerance` of the edge owning the curve behind `curve` (upstream's
    /// `crCurve.GetOwner()`), for the curve/surface solves of a face's surface.
    /// `None` (the default) when the adapter cannot resolve the curve's edge.
    fn curve_edge_tolerance(&self, curve: O) -> Option<Result<f64>> {
        let _ = curve;
        None
    }
}

/// A face's trimmed cache built with its tree ([`prepare_face_trim_cache`]).
#[derive(Debug)]
pub struct PreparedTrimCache<O> {
    /// The cache: its base and the edge-use and polygon-edge geometry implanted in its tree.
    pub cache: TrimSrfCache<O>,
    /// The cache's UV domain as the lookup made it, before the tree build (which can
    /// change it): what a new cache of the same face state has.
    pub uv_domain_before_tree: Extent2d,
    /// The tolerances the tree build read ([`face_build_tolerances`]), when they could be
    /// read.
    pub build_tolerances: Option<Vec<f64>>,
}
