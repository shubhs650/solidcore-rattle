// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p5::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p5::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p5::*;
pub(crate) use ::solidcore_brep1::intersect::curve_class::p5::*;
pub(crate) use ::solidcore_brep2::intersect::curve_class::p5::*;
use crate::methods::*;

use super::p1::{
    missing_defect, out_of_bounds, set_xsect_curve_through_point, EDGE_NO_VERTEX, EVAL_1ST,
};
use super::p2::{refine_cci_to_surfaces_in, refine_cci_to_surfaces_mut, RefineCci};
use super::p6::{
    FilletPeer, Imprint, MergeIntervalBrep, Mutable as MutableImprint, ReadOnly as ReadOnlyImprint,
};
use super::{
    make_consistent_classifications, src_zone_tol_3d_of, CurveClassification, CurveInterval,
};
use crate::curve::contact::NativeSupport;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{
    map_to_1d_on_curve, xsect_tol3d, xsect_tol_3d_from_zones, ANG_TOL_DEG, USE_DEFAULT,
};
use crate::intersect::point_class::{
    object_zone_tol_3d, periodic_trim_witness, ClassGeometry, ClassObject, ClassObjectKind,
    PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max3, Point2, Point3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::math::NOW;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::Brep;
use crate::EntityRef;

/// Mutable access to what classification handles name, for the edits upstream makes
/// through them (see the module docs): the classification curve, and the B-reps of
/// vertices and edge uses.
pub trait ClassGeometryMut<O>: ClassGeometry<O> {
    /// The curve of a [`ClassObjectKind::Curve`] handle, mutably; `None` for a handle
    /// the adapter cannot resolve (an invalid-input error for the caller).
    fn curve_mut(&mut self, o: O) -> Option<&mut Curve>;
    /// The B-rep and entity behind a topology handle, mutably (as
    /// [`ClassGeometry::topology_entity`]); `None` for a handle the adapter cannot
    /// resolve (an invalid-input error for the caller).
    fn topology_entity_mut(&mut self, o: O) -> Option<(&mut Brep, EntityRef)>;
    /// `sm_SetDoFilletingGeometry` replaces an edge's curve at its native setter
    /// position. The default preserves the older direct arena assignment;
    /// retained adapters override it to perform `SetCurve` invalidation and notify.
    ///
    /// # Errors
    /// Missing mutable edge context or the retained setter's original error.
    fn set_filleting_edge_curve(&mut self, edge: O, curve: Curve) -> Result<()> {
        match self.topology_entity_mut(edge) {
            Some((b, EntityRef::Edge(e))) => {
                b.edge_mut(e)?.curve = Some(curve);
                Ok(())
            }
            // UNPORTED(topology.edge): SmEdge::SetCurve
            // Proof (unreachable): the library ClassGeometry impls resolve the edge handle
            // (topology_entity/_mut); 0 hits in the green difftest sweep.
            _ => Err(SolidError::unported("SmEdge::SetCurve", "topology.edge")),
        }
    }
    /// [`ClassGeometryMut::topology_entity_mut`] for a query (a classification or a
    /// point solve on a face) that only makes caches and UV trim curves on the B-rep,
    /// as upstream's queries of a face make them without editing it. An adapter that
    /// keeps caches of the B-rep's faces keeps them over such a lend.
    fn topology_entity_for_query(&mut self, o: O) -> Option<(&mut Brep, EntityRef)> {
        self.topology_entity_mut(o)
    }
}

/// A mutable adapter: the edits are made.
pub struct Mutable<'g, G>(&'g mut G);

impl<O: ClassObject + 'static, G: ClassGeometryMut<O>> Access<O> for Mutable<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn set_vertex_tolerance(&mut self, vertex: O, tol: f64) -> Result<()> {
        match self.0.topology_entity_mut(vertex) {
            Some((b, EntityRef::Vertex(v))) => {
                crate::topology::vertex::set_tolerance(b, v, tol, true, true)
            }
            _ => Err(SolidError::invalid_input(OP, "unresolved mutable vertex")),
        }
    }
    fn curve_mut(&mut self, curve: O) -> Result<&mut Curve> {
        self.0
            .curve_mut(curve)
            .ok_or(SolidError::invalid_input(OP, "unresolved mutable curve"))
    }
    fn delete_uv_trim_curve(&mut self, edgeuse: O) -> Result<()> {
        match self.0.topology_entity_mut(edgeuse) {
            Some((b, EntityRef::Edgeuse(eu))) => {
                crate::topology::edgeuse::p1::delete_uv_trim_curve(b, eu)
            }
            _ => Err(SolidError::invalid_input(OP, "unresolved mutable edge use")),
        }
    }
    fn refine_cci_to_surfaces(
        &mut self,
        k: &Kernel,
        classification: &mut CurveClassification<O>,
        solution: &mut Solution<O>,
        edge: O,
    ) -> Result<RefineCci> {
        refine_cci_to_surfaces_mut(k, self.0, classification, solution, edge, Point3::UNDEF, 0)
    }
}

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep6Part4<O: ClassObject + 'static>: Sized {
    fn extract_geometry_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        other: &mut Self,
        options: ExtractOptions,
    ) -> Result<ExtractedGeometry>;
    fn intersect_vertices_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        vertices: &[O],
        surface: &Surface,
        has_big_gaps: bool,
        uv_space_okay: bool,
    ) -> Result<()>;
    fn merge_classifications_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        other: &mut Self,
        merge_singularities: bool,
    ) -> Result<(MergedTopology<O>, MergedTopology<O>)>;
    fn merge_classifications_linked_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        other: &mut Self,
        merge_singularities: bool,
    ) -> Result<(MergedTopology<O>, MergedTopology<O>)>;
    fn merge_intervals_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        vertices_only: bool,
    ) -> Result<MergedTopology<O>>;
    fn merge_intervals_mut_with_partial(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        vertices_only: bool,
    ) -> Result<MergedTopology<O>, PartialMergeError<O>>;
}

impl<O: ClassObject + 'static> CurveClassificationInBrep6Part4<O> for CurveClassification<O> {
    /// [`CurveClassification::extract_geometry`] over topology the homogenization's
    /// point drops may change ([`CurveClassification::homogenize_mut`]): a drop onto a
    /// face makes and keeps the face's trimmed surface cache on its B-rep, as upstream.
    ///
    /// # Errors
    /// Those of [`CurveClassification::extract_geometry`].
    fn extract_geometry_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        other: &mut Self,
        options: ExtractOptions,
    ) -> Result<ExtractedGeometry> {
        self.homogenize_mut(k, geometry, other)?;
        self.extract_homogenized(k, &*geometry, other, options)
    }

    /// `IntersectVertices` with the edits of its surf/surf/surf block: the
    /// classification curve is made to pass through a vertex on both classification
    /// surfaces, and the UV trim curves of the edge uses of that vertex's edges (and of
    /// their Boolean mates) are deleted.
    ///
    /// # Errors
    /// As [`CurveClassification::intersect_vertices`], without the deferral of the
    /// edit; handles the adapter cannot resolve mutably are invalid input.
    fn intersect_vertices_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        vertices: &[O],
        surface: &Surface,
        has_big_gaps: bool,
        uv_space_okay: bool,
    ) -> Result<()> {
        self.intersect_vertices_in(
            k,
            &mut Mutable(geometry),
            vertices,
            surface,
            has_big_gaps,
            uv_space_okay,
            true,
        )
    }

    /// [`CurveClassification::merge_classifications`] editing the B-reps behind the
    /// classifications' topology handles ([`CurveClassification::merge_interval_mut`],
    /// [`CurveClassification::merge_point_class_mut`]).
    ///
    /// # Errors
    /// Those of [`CurveClassification::merge_classifications`] and of the B-rep edits.
    fn merge_classifications_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        other: &mut Self,
        merge_singularities: bool,
    ) -> Result<(MergedTopology<O>, MergedTopology<O>)> {
        self.merge_classifications_in(
            &mut MutableImprint { k, g: geometry },
            other,
            merge_singularities,
            PairLink::Metadata,
        )
    }

    /// Merge an actual local pair whose native peer pointers are linked for this
    /// call. No opaque handle is assigned; each peer is borrowed directly. Existing
    /// metadata-based entrypoints retain their original absence semantics.
    ///
    /// # Errors
    /// Those of [`Self::merge_classifications_mut`].
    fn merge_classifications_linked_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        other: &mut Self,
        merge_singularities: bool,
    ) -> Result<(MergedTopology<O>, MergedTopology<O>)> {
        self.merge_classifications_in(
            &mut MutableImprint { k, g: geometry },
            other,
            merge_singularities,
            PairLink::Linked,
        )
    }

    /// [`CurveClassification::merge_intervals`] editing the B-reps behind the
    /// classification's topology handles ([`CurveClassification::merge_interval_mut`]).
    ///
    /// # Errors
    /// Those of [`CurveClassification::merge_intervals`] and of the B-rep edits.
    fn merge_intervals_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        vertices_only: bool,
    ) -> Result<MergedTopology<O>> {
        self.merge_intervals_mut_with_partial(k, geometry, vertices_only)
            .map_err(|e| e.error)
    }

    /// [`CurveClassification::merge_intervals_mut`] with the completed-interval output
    /// also on failure (upstream fills its output lists as the intervals merge).
    fn merge_intervals_mut_with_partial(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        vertices_only: bool,
    ) -> Result<MergedTopology<O>, PartialMergeError<O>> {
        let mut a = MutableImprint { k, g: geometry };
        self.merge_intervals_using(vertices_only, |c, j, v| {
            Self::p5_merge_interval_in(c, &mut a, j, v, FilletPeer::Metadata(None))
        })
    }
}

/// [`insert_solutions`] raising an edge-end vertex's tolerance to the edge's when the
/// classification allows it (`GetOKToSetTolerance`), as upstream.
///
/// # Errors
/// As [`insert_solutions`], without the deferral of the edit; a vertex the adapter
/// cannot resolve mutably is invalid input.
pub fn insert_solutions_mut<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &mut impl ClassGeometryMut<O>,
    classification: &mut CurveClassification<O>,
    solutions: &mut [Solution<O>],
    object: O,
    xsect_tolerance: Option<f64>,
) -> Result<()> {
    insert_solutions_in(
        k,
        &mut Mutable(geometry),
        classification,
        solutions,
        object,
        xsect_tolerance,
    )
}
