// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::boolean::topology_intersector::p3::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::{BooleanFailure, BooleanStage, ClassificationStep};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::{xsect_tol_3d_from_zones, zone_tol3d};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::curve_class::p6::{merge_into_object_mut, MergeIntervalBrep};
use crate::intersect::point_class::{
    ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::intersect::surface_drop_lib::boundary_moves::refused_projection;
use crate::kernel::Kernel;
use crate::math::{max2, BIG_DOUBLE};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::SurfaceKind;

use super::p1::add_unique;
use super::p1::contains;
use super::p1::dangling;
use super::p1::ignore_soft;
use super::p1::split_soft;
use super::p1::IntersectorBrep;
use super::p2::{IntersectorBrepP2, SqueezeVertices};

// ---- what part 3 needs from the B-reps beyond part 1 -----------------------------------

/// The B-rep walks of this part, on top of [`IntersectorBrep`], and the mutable B-rep
/// context `MergeClassifications` imprints the classifications through
/// ([`MergeIntervalBrep`]).
pub trait IntersectorBrepP3<O>: IntersectorBrepP2<O> + MergeIntervalBrep<O> {
    /// `SmSurface::GetFace` (`surface::surface::p1`, `Surface::face`): the face that
    /// owns a surface, `None` for none.
    ///
    /// # Errors
    ///
    /// Those of the lookup.
    fn surface_face(&self, surface: O) -> Result<Option<O>>;
    /// `smsurf_GetSurfaceCache(pSurface)` of a face's surface, the cache
    /// `SmSurfaceDropCurve::DoTrace` traces on: the face's trimmed cache, made on its
    /// B-rep (`query::face::p2::face_surface_cache`). `None` (the default) is an
    /// adapter that cannot reach the face's B-rep mutably; the trace then builds the
    /// surface's cache itself.
    ///
    /// # Errors
    ///
    /// Those of the cache lookup.
    fn face_surface_trace_cache(
        &mut self,
        k: &Kernel,
        surface: O,
    ) -> Result<Option<crate::surface::surface_cache::SurfaceCache<O>>>
    where
        O: Copy + PartialEq,
    {
        let _ = (k, surface);
        Ok(None)
    }
    /// `SmEdge::IsManifold` (`topology::edge::is_manifold`).
    ///
    /// # Errors
    ///
    /// Those of the query.
    fn edge_is_manifold(&self, edge: O) -> Result<bool>;
    /// `SmLoopuse::IsVertexLoopuse` (`topology::loopuse::is_vertex_loopuse`).
    ///
    /// # Errors
    ///
    /// Those of the query.
    fn loopuse_is_vertex_loopuse(&self, loopuse: O) -> Result<bool>;
    /// `SmLoopuse::GetEdgeuses` (`topology::loopuse::edgeuses`).
    ///
    /// # Errors
    ///
    /// Those of the walk.
    fn loopuse_edgeuses(&self, loopuse: O) -> Result<Vec<O>>;
    /// `SmEdgeuse::GetEdge`.
    ///
    /// # Errors
    ///
    /// Those of the lookup.
    fn edgeuse_edge(&self, edgeuse: O) -> Result<Option<O>>;
    /// `SmEdgeuse::GetFace`.
    ///
    /// # Errors
    ///
    /// Those of the lookup.
    fn edgeuse_face(&self, edgeuse: O) -> Result<Option<O>>;
    /// `SmFaceuse::GetFace`.
    ///
    /// # Errors
    ///
    /// Those of the lookup.
    fn faceuse_face(&self, faceuse: O) -> Result<Option<O>>;
    /// `SmEdge::FindRadialSector(pClassifyEU, NULL, eRequiredOrientation, rpRadialEU,
    /// rpCoincidentFU)` (`topology::edge::find_radial_sector_between`): the radial edge
    /// use and the coincident face use found, over all regions. Mutable: the
    /// classification may build missing UV trim curves.
    ///
    /// # Errors
    ///
    /// Those of `find_radial_sector` (`SM_ERR` when no sector is unique).
    fn edge_find_radial_sector(
        &mut self,
        k: &Kernel,
        edge: O,
        classify_edgeuse: O,
        required_orientation: OrientType,
    ) -> Result<(Option<O>, Option<O>)>;
    /// `SmFace::CalculateBoundingBox(rBox)` (`bTight = FALSE`; unit `query.face_p1`:
    /// `query::face::p1::calculate_bounding_box`).
    ///
    /// # Errors
    ///
    /// Those of `calculate_bounding_box`; [`SolidError::InvalidInput`] for a handle
    /// that is not a face of a known B-rep.
    fn face_bounding_box(&self, k: &Kernel, face: O) -> Result<Extent3d>;
    /// `SmFace::GetUpwardLoopuses(rLoopuses)` (all loops; unit `topology.face_p4`:
    /// `topology::face::p4::upward_loopuses`).
    ///
    /// # Errors
    ///
    /// Those of `upward_loopuses`; [`SolidError::InvalidInput`] for a handle that is
    /// not a face of a known B-rep.
    fn face_upward_loopuses(&self, face: O) -> Result<Vec<O>>;
}
