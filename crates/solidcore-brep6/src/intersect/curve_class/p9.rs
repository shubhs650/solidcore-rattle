// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p9` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry8::intersect::curve_class::p9::*;
pub(crate) use ::solidcore_brep1::intersect::curve_class::p9::*;
use crate::methods::*;

use super::p1::{cull_or_refine_cci_in_3d, in_reach_region, src_zone_tol_3d_of, SourceReach};
use super::p5::{insert_solutions, insert_solutions_mut, ClassGeometryMut};
use super::CurveClassification;
use crate::curve::contact::NativeSupport;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p5::make_curve_cache;
use crate::curve::curve::p6::DroppedPoint;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::curve_cache::CurveCache;
use crate::error::{ignored, Result, SolidError};
use crate::geom::context::ALL_MARKS;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{
    coincidence_tol_3d, contact_tol_3d, within_coincidence_tol, xsect_tol3d,
    xsect_tol_3d_from_zones,
};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::surface::surface::p1::{map_to_2d, map_to_2d_on_curve};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::p1::FaceContainment;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::{Brep, BrepId};
use crate::EntityRef;
use std::cell::OnceCell;

use super::p1::missing_defect;
use crate::error::intersect::IntersectFailure;
use crate::error::Failure;

/// (not upstream) A [`ClassGeometryMut`] that hands every call on to `geometry` and records
/// in `wrote` whether any call could have written a curve: every mutable curve, every
/// mutable B-rep entity but a vertex, and every edge curve set. A mutable vertex is not
/// counted: the insertion writes a vertex only to raise its tolerance
/// (`Mutable::set_vertex_tolerance` in `p5`), which no curve depends on. `wrote` is set
/// when the access is handed out, written to or not, so it never misses a write.
pub struct WriteWatch<'g, G> {
    pub geometry: &'g mut G,
    pub wrote: bool,
}

impl<O, G: ClassGeometry<O>> ClassGeometry<O> for WriteWatch<'_, G> {
    fn curve(&self, o: O) -> Option<&Curve> {
        self.geometry.curve(o)
    }
    fn intersect_curve(&self, o: O) -> Option<&Curve> {
        self.geometry.intersect_curve(o)
    }
    fn surface(&self, o: O) -> Option<&Surface> {
        self.geometry.surface(o)
    }
    fn volume(&self, o: O) -> Option<&Volume> {
        self.geometry.volume(o)
    }
    fn point(&self, o: O) -> Option<Point3> {
        self.geometry.point(o)
    }
    fn classification_vertex_point(&self, vertex: O) -> Option<Point3> {
        self.geometry.classification_vertex_point(vertex)
    }
    fn topology_zone_tol_3d(&self, object: O) -> Option<f64> {
        self.geometry.topology_zone_tol_3d(object)
    }
    fn vertex_face_gap(&self, vertex: O, surface: &Surface, face: Option<O>) -> Option<f64> {
        self.geometry.vertex_face_gap(vertex, surface, face)
    }
    fn topology_entity(&self, object: O) -> Option<(&Brep, EntityRef)> {
        self.geometry.topology_entity(object)
    }
    fn topology_handle(&self, entity: EntityRef) -> Option<O> {
        self.geometry.topology_handle(entity)
    }
    fn topology_handle_in(&self, brep: &Brep, entity: EntityRef) -> Option<O> {
        self.geometry.topology_handle_in(brep, entity)
    }
    fn topology_intersector_mate(&self, ti: O, entity: O) -> Option<Option<O>> {
        self.geometry.topology_intersector_mate(ti, entity)
    }
    fn brep_id(&self, brep: &Brep) -> Option<BrepId> {
        self.geometry.brep_id(brep)
    }
    fn owner_entity(&self, owner: ObjectRef) -> Option<(&Brep, EntityRef)> {
        self.geometry.owner_entity(owner)
    }
    fn owner_of(&self, owner: ObjectRef) -> Option<ObjectRef> {
        self.geometry.owner_of(owner)
    }
}

impl<O, G: ClassGeometryMut<O>> ClassGeometryMut<O> for WriteWatch<'_, G> {
    fn curve_mut(&mut self, o: O) -> Option<&mut Curve> {
        self.wrote = true;
        self.geometry.curve_mut(o)
    }
    fn topology_entity_mut(&mut self, o: O) -> Option<(&mut Brep, EntityRef)> {
        let r = self.geometry.topology_entity_mut(o);
        if !matches!(r, Some((_, EntityRef::Vertex(_)))) {
            self.wrote = true;
        }
        r
    }
    fn set_filleting_edge_curve(&mut self, edge: O, curve: Curve) -> Result<()> {
        self.wrote = true;
        self.geometry.set_filleting_edge_curve(edge, curve)
    }
    fn topology_entity_for_query(&mut self, o: O) -> Option<(&mut Brep, EntityRef)> {
        let r = self.geometry.topology_entity_for_query(o);
        if !matches!(r, Some((_, EntityRef::Vertex(_)))) {
            self.wrote = true;
        }
        r
    }
}

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep6Part7<O: ClassObject + 'static>: Sized {
    fn intersect_edges_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        edges: &[BoundaryEdge<O>],
        surface: Option<&Surface>,
        options: IntersectEdgesOptions,
    ) -> Result<()>;
    fn insert_edgeuse_hits_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        hits: EdgeuseHits<O>,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> CurveClassificationInBrep6Part7<O> for CurveClassification<O> {
    /// [`CurveClassification::intersect_edges`] over a mutable adapter: the solutions
    /// are inserted with [`insert_solutions_mut`], whose surface/surface/surface
    /// refinement may edit the classification curve and the edges in place; each edge
    /// is intersected with the curve as it is then (upstream's `m_cpCurve` pointer).
    /// `surface` (the face's surface) is needed only to lift a 2D source when
    /// `options.uv_space_okay` is off.
    ///
    /// # Errors
    /// As [`CurveClassification::intersect_edges`]; [`SolidError::InvalidInput`] for a 2D
    /// source to lift without `surface`.
    fn intersect_edges_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        edges: &[BoundaryEdge<O>],
        surface: Option<&Surface>,
        options: IntersectEdgesOptions,
    ) -> Result<()> {
        let source_handle = self
            .curve()
            .ok_or_else(|| SolidError::intersect(OP, IntersectFailure::NoSourceCurve))?;
        let lift = {
            let source = curve(&*geometry, source_handle)?;
            if !options.uv_space_okay && source.dim() == 2 {
                let surface = surface.ok_or(SolidError::invalid_input(
                    OP,
                    "a 2D source to lift without the face's surface",
                ))?;
                let mut unowned = surface.clone_for_evaluation()?;
                let _ = unowned.set_owner(None);
                Some(lifted(k, source, &unowned)?)
            } else {
                None
            }
        };
        let source_zone = src_zone_tol_3d_of(k, Some(self));
        // the source curve's cache and native support, kept across the edges (see
        // `edge_solutions`)
        let mut source_cache = None;
        let mut source_support = OnceCell::new();
        let mut source_hull = OnceCell::new();
        for edge in edges {
            let (mut solutions, tolerance) = {
                let working = match &lift {
                    Some(l) => l,
                    // (not upstream: a seam's ruling in the seam's place, the same
                    // curve, `ClassGeometry::intersect_curve`)
                    None => match geometry.intersect_curve(source_handle) {
                        Some(c) => c,
                        None => curve(&*geometry, source_handle)?,
                    },
                };
                if edge.seam.is_some() && self.source_reach().is_none() {
                    // read once, for the first seam
                    let reach = self.source_reach_in(k, &*geometry, working)?;
                    self.set_source_reach(reach);
                }
                let had_cache = source_cache.is_some();
                let (mut solutions, tolerance) = self.edge_solutions(
                    k,
                    &*geometry,
                    working,
                    source_handle,
                    source_zone,
                    edge,
                    options,
                    &mut source_cache,
                    &mut source_support,
                    &mut source_hull,
                )?;
                if !had_cache && source_cache.is_some() {
                    k.work_counters.add_edge_source_cache_built();
                }
                // not upstream (WR-647, #18064): a face/face curve's tangency range at an
                // end vertex of the edge is the one contact at that vertex
                if self.tangency_partner().is_some() {
                    for solution in &mut solutions {
                        // the witness only ever adds evidence: where it cannot run, the
                        // classifier's own range stands; a cancellation stops the work
                        match super::witness::tangency_point(
                            k,
                            &*geometry,
                            self,
                            working,
                            source_handle,
                            edge,
                            solution,
                            tolerance,
                        ) {
                            Ok(Some(point)) => *solution = point,
                            Err(err) if err.is_cancelled() => return Err(err),
                            Ok(None) | Err(_) => {}
                        }
                    }
                }
                // not upstream (#15417): a run of the face's own edge along a neighbour
                // edge to the vertex the two share is the contact they have at that vertex
                if self.own_edge().is_some() {
                    for solution in &mut solutions {
                        if let Some(point) = super::shared_vertex_run::contact_at_shared_vertex(
                            k,
                            &*geometry,
                            self,
                            working,
                            source_handle,
                            edge,
                            solution,
                            tolerance,
                        )? {
                            *solution = point;
                        }
                    }
                }
                // not upstream (#32350): a blend's rail along an edge whose vertex it was
                // too far off to meet either meets that vertex or does not run along it
                super::refused_vertex_run::settle_runs(
                    k,
                    &*geometry,
                    self,
                    working,
                    edge,
                    &mut solutions,
                )?;
                (solutions, tolerance)
            };
            if !solutions.is_empty() {
                // the insertion's surf/surf/surf refinement may edit the source curve,
                // so the cache built on it goes when the insertion wrote to the
                // geometry; when it only read it, the next edge reuses the cache (on a
                // swept STEP seam, rebuilding it was most of the import check, #25640)
                // the native support borrows the curve from the geometry the insertion
                // writes to, so it goes here whatever the insertion does
                source_support = OnceCell::new();
                let mut watched = WriteWatch {
                    geometry: &mut *geometry,
                    wrote: false,
                };
                insert_solutions_mut(
                    k,
                    &mut watched,
                    self,
                    &mut solutions,
                    edge.edge,
                    Some(tolerance),
                )?;
                if watched.wrote {
                    source_cache = None;
                    source_hull = OnceCell::new();
                }
            }
        }
        Ok(())
    }

    /// `sm_InsertSolutions` of [`Self::ts_bound_edgeuse_hits`] through a mutable adapter
    /// ([`insert_solutions_mut`]), with upstream's edits that the read-only adapter
    /// defers: an edge-end vertex whose tolerance is below its edge's is raised to the
    /// edge's (`SmVertex::SetTolerance`, when [`Self::ok_to_set_tolerance`]), and a hit
    /// with large gaps is refined onto the surfaces, rewriting the curves through it
    /// (`sm_RefineCCIToSurfaces`), as upstream's `IntersectTSBound` does.
    ///
    /// # Errors
    /// As [`insert_solutions_mut`].
    fn insert_edgeuse_hits_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        hits: EdgeuseHits<O>,
    ) -> Result<()> {
        let Some(mut solutions) = hits.solutions else {
            return Ok(());
        };
        insert_solutions_mut(
            k,
            geometry,
            self,
            &mut solutions,
            hits.edge,
            Some(hits.tol2d),
        )
    }
}
