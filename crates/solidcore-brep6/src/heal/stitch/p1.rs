// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::stitch::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::heal::stitch::p1::*;
pub(crate) use ::solidcore_brep3::heal::stitch::p1::*;
pub(crate) use ::solidcore_brep4::heal::stitch::p1::*;
pub(crate) use ::solidcore_brep5::heal::stitch::p1::*;
use crate::methods::*;

use crate::boolean::merge::p2::MergeOperand;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::heal::HealFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::{with_mark_lock, Context, ALL_MARKS};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{self, TopologyToUpdate};
use crate::geom::tree::{NodeGeomType, Tree};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p6::InfiniteHalf;
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as fp1;
use crate::topology::face::p2 as fp2;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{
    edge, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, VertexId,
};
use crate::{Result, SolidError};

use super::p2::{ClosedGap, ClosedGapKind};

/// A stitch edit service borrowing the real notification environment.
/// New split-curve identities must be registered by the owner or refused explicitly.
pub struct BorrowedStitchEdits<'a, 'e> {
    /// The notification environment the edits report to.
    pub env: &'a mut edge::NotifyEnv<'e>,
    /// How a curve made by a split is given its identity.
    pub curve_identity: crate::topology::brep::p9::CurveIdentity<'a>,
}

impl StitchEditContext for BorrowedStitchEdits<'_, '_> {
    fn set_point(
        &mut self,
        _k: &mut Kernel,
        b: &mut Brep,
        v: VertexId,
        point: Point3,
    ) -> Result<()> {
        let this = (self.env.key_of)(EntityRef::Vertex(v));
        let key_of = self.env.key_of;
        vertex::set_point(
            b,
            v,
            point,
            self.env.records,
            self.env.attributes,
            self.env.context.as_deref_mut(),
            this,
            &|vu| key_of(EntityRef::Vertexuse(vu)),
        )
    }
    fn glue_vertices(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        keep: VertexId,
        delete: VertexId,
        wire: Option<&[EdgeId]>,
    ) -> Result<()> {
        crate::topology::brep::p5::glue_with_notifications(
            k,
            b,
            Some(keep),
            Some(delete),
            wire,
            Some(self.env),
        )
    }
    fn remove_faces(&mut self, k: &mut Kernel, b: &mut Brep, faces: &[FaceId]) -> Result<()> {
        crate::topology::brep::p5::remove_faces_notified(k, b, b.editing_enabled(), faces, self.env)
    }
    fn glue_edges(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        keep: EdgeId,
        orientation: OrientType,
        dist: f64,
        nest: bool,
        delete: EdgeId,
        inside: Option<&[FaceuseId]>,
    ) -> Result<()> {
        crate::topology::brep::p7::glue_edges_general(
            k,
            b,
            Some(keep),
            orientation,
            dist,
            nest,
            Some(delete),
            inside,
            self.env,
        )
    }
    fn squeeze_edge(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        e: Option<EdgeId>,
        keep: VertexId,
    ) -> Result<()> {
        let e = e.ok_or_else(|| null_defect(SQUEEZE_OP, NO_SQUEEZE_EDGE))?;
        crate::topology::brep::p3::squeeze_edge(k, b, self.env, e, keep)
    }
    fn split_edge(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        e: EdgeId,
        t: f64,
    ) -> Result<(Option<EdgeId>, Option<EdgeId>, Option<VertexId>)> {
        let out = crate::topology::brep::p9::make_vertex_split_edge_with_curve_identity(
            k,
            b,
            e,
            t,
            self.env,
            self.curve_identity,
        )?;
        if !out.split {
            return Err(named(HealFailure::EdgeNotSplit));
        }
        let [e1, e2] = out.edges.ok_or_else(|| null_defect(OP, NO_SPLIT_EDGES))?;
        Ok((Some(e1), Some(e2), out.vertex))
    }
    fn brep_pre_edit(&mut self, _k: &mut Kernel, b: &mut Brep) -> Result<()> {
        use crate::topology::brep::p2;
        let this = Some(p2::NotifyArg::Object(p2::brep_ref(b)));
        p2::notify(
            b,
            self.env,
            None,
            NotifyOperation::PreEdit,
            [this, None, None],
        )
    }
    fn delete_face(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        f: FaceId,
        delete_ev: bool,
        nest: bool,
        out: Option<&mut Vec<EntityRef>>,
        region: Option<RegionId>,
    ) -> Result<()> {
        let mut out = out;
        if let Some(out) = out.as_deref_mut() {
            out.clear();
        }
        let deleted = crate::topology::brep::p3::delete_face(
            k,
            b,
            self.env,
            &mut Marks::default(),
            f,
            crate::topology::brep::p3::DeleteFaceOptions {
                delete_edges_vertices: delete_ev,
                do_region_nesting: nest,
                region_to_keep: region,
            },
        )?;
        if let Some(out) = out {
            *out = deleted;
        }
        Ok(())
    }
    fn face_notify(
        &mut self,
        b: &mut Brep,
        f: FaceId,
        operation: NotifyOperation,
        data1: Option<EntityRef>,
        data3: Option<EntityRef>,
    ) -> Result<()> {
        let key_of = self.env.key_of;
        crate::topology::face::p3::notify(
            b,
            f,
            self.env,
            None,
            operation,
            [data1.map(key_of), None, data3.map(key_of)],
        )
    }
}

/// Methods of [`Stitch`] that need more than its own crate has.
pub trait StitchInBrep6<'c>: Sized {
    #[allow(clippy::too_many_arguments)]
    fn edit_glue_edges(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        keep: EdgeId,
        orientation: OrientType,
        dist: f64,
        nest: bool,
        half: InfiniteHalf,
        delete: EdgeId,
        inside: Option<&[FaceuseId]>,
    ) -> Result<()>;
    fn stitch_edges_of_vertices(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        verts: &[Option<VertexId>],
    ) -> Result<EdgesOfVertices>;
    #[allow(clippy::too_many_lines)]
    fn stitch_edges_of_vertices_body(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        verts: &[Option<VertexId>],
    ) -> Result<EdgesOfVertices>;
}

impl<'c> StitchInBrep6<'c> for Stitch<'c> {
    #[allow(clippy::too_many_arguments)]
    fn edit_glue_edges(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        keep: EdgeId,
        orientation: OrientType,
        dist: f64,
        nest: bool,
        half: InfiniteHalf,
        delete: EdgeId,
        inside: Option<&[FaceuseId]>,
    ) -> Result<()> {
        // (not upstream, #18166: the join's pending cover, taken before the glue deletes
        // `delete`; see `JoinCover`)
        let pending = if keep == delete {
            None
        } else {
            Some(Self::join_cover(b, keep, delete)?)
        };
        // (an edit context's glue searches at each closed shell, as upstream)
        if let Some(edits) = self.edits.as_deref_mut() {
            edits.glue_edges(k, b, keep, orientation, dist, nest, delete, inside)?;
        } else {
            glue_edges_searching(k, b, keep, orientation, dist, nest, half, delete, inside)?;
        }
        self.pending_covers.extend(pending);
        Ok(())
    }

    /// `StitchEdgesOfVertices`: for each vertex, glues each pair of its edges that join
    /// the same two vertices and lie within `max(stitch tol, summed edge tolerances)`
    /// (midpoint drop, then a 5 point and, unless [`Stitch::fast_edge_compare`], a
    /// precise curve distance; lines skip both), keeping the first. Making a manifold
    /// solid skips edges with four or more edge uses and finishes an edge after one
    /// glue.
    ///
    /// # Errors
    ///
    /// Those of the curve evaluations and distances (`SER`); a failing glue, or an edge
    /// without B-rep, unless [`Stitch::ignore_problems`].
    fn stitch_edges_of_vertices(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        verts: &[Option<VertexId>],
    ) -> Result<EdgesOfVertices> {
        let outcome = self.stitch_edges_of_vertices_body(k, b, verts);
        self.finish_joins(k, b, outcome)
    }

    /// [`Stitch::stitch_edges_of_vertices`] before its joins' covers run.
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn stitch_edges_of_vertices_body(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        verts: &[Option<VertexId>],
    ) -> Result<EdgesOfVertices> {
        // Init outputs.
        let mut out = EdgesOfVertices {
            glued: Vec::new(),
            deleted: Vec::new(),
            max_edge_gap: 0.0,
            min_unstitched_edge_gap: BIG_DOUBLE,
        };

        for &v in verts {
            k.check_cancelled("heal::stitch::p1::Stitch::stitch_edges_of_vertices")?;
            let Some(v) = v else {
                continue; // Can this happen? Don't really care.
            };

            let mut v_edges: Vec<Option<EdgeId>> =
                vertex::edges(b, v, None)?.into_iter().map(Some).collect();
            let n_v_edges = v_edges.len();

            // Outer loop on all of this vertex's Edges:
            let mut jj = 0usize;
            while jj + 1 < n_v_edges {
                let Some(e) = v_edges.get(jj).copied().flatten() else {
                    jj += 1;
                    continue;
                };

                // If we are making a manifold solid only stitch lamina edges. Note,
                // don't check IsLamina, just avoid making spine edges. [100216]
                if self.making_manifold_solid && edge::edgeuses(b, e, None, None)?.len() >= 4 {
                    jj += 1;
                    continue;
                }

                // Inner loop on all of this vertex's other Edges:
                for kk in jj + 1..n_v_edges {
                    let Some(test_e) = v_edges.get(kk).copied().flatten() else {
                        continue;
                    };
                    if self.making_manifold_solid
                        && edge::edgeuses(b, test_e, None, None)?.len() >= 4
                    {
                        continue;
                    }

                    // skip edges that don't share common vertices on both ends
                    if edge::other_vertex(b, e, Some(v))? != edge::other_vertex(b, test_e, Some(v))?
                    {
                        continue;
                    }

                    // Found a pair of edges with the same two vertices. Check for
                    // coincidence; first check midpoints.
                    let e_ivl = edge::interval(b, e)?;
                    let te_ivl = edge::interval(b, test_e)?;
                    let e_curve = curve_of(b, e)?;
                    let te_curve = curve_of(b, test_e)?;
                    let mid_pnt = e_curve.evaluate_point(k, e_ivl.evaluate(0.5))?;

                    // select new tolerance
                    let this_tol = smos_max(
                        self.tol_3d,
                        edge::tolerance(b, test_e)? + edge::tolerance(b, e)?,
                    );

                    // To find rdMinUnstitchedEdgeGap, collect every solution.
                    let guess = te_ivl.mid();
                    let dropped = te_curve.drop_point(
                        k,
                        &te_ivl,
                        mid_pnt,
                        None,
                        BIG_DOUBLE,
                        Some(guess),
                        SolverOperation::Minimize,
                    )?;
                    if !dropped.success {
                        continue;
                    }
                    if dropped.distance > this_tol {
                        out.min_unstitched_edge_gap =
                            smos_min(dropped.distance, out.min_unstitched_edge_gap);
                        continue;
                    }

                    // Ok, the midpoints are close. Figure out the relative orientation.
                    let pv = e_curve.evaluate(k, e_ivl.evaluate(0.5), 1, true, true)?;
                    let pv_test = te_curve.evaluate(k, dropped.parameter, 1, true, true)?;
                    let mut orientation = OrientType::Same;
                    let (mut t_start, mut t_end) = (te_ivl.min(), te_ivl.max());
                    if tangent(&pv)?.dot(tangent(&pv_test)?) < 0.0 {
                        orientation = OrientType::Opposite;
                        core::mem::swap(&mut t_start, &mut t_end);
                    }

                    // Skip edge pairs not within tolerance of one another.
                    let mut dist_to_curve = 0.0;

                    // If both edges are lines then we don't have to do the harder test.
                    let edges_are_lines = (e_curve.degree()? == 1
                        && e_curve.number_natural_knots(k)? == 4)
                        && (te_curve.degree()? == 1 && te_curve.number_natural_knots(k)? == 4);
                    if !edges_are_lines {
                        // do a quick 5 point distance check
                        dist_to_curve = e_curve
                            .curve_max_distance_between(
                                k,
                                &e_ivl,
                                te_curve,
                                t_start,
                                t_end,
                                5,
                                Some(this_tol),
                            )?
                            .distance;
                        if dist_to_curve > this_tol {
                            out.min_unstitched_edge_gap =
                                smos_min(dist_to_curve, out.min_unstitched_edge_gap);
                            continue;
                        }

                        // do a precise distance check
                        if !self.fast_edge_compare {
                            dist_to_curve = e_curve
                                .curve_max_distance_between(
                                    k,
                                    &e_ivl,
                                    te_curve,
                                    t_start,
                                    t_end,
                                    0,
                                    Some(this_tol),
                                )?
                                .distance;
                            if dist_to_curve > this_tol {
                                out.min_unstitched_edge_gap =
                                    smos_min(dist_to_curve, out.min_unstitched_edge_gap);
                                continue;
                            }
                        }
                    }

                    // If make it here then we need to glue edges; save the maxEdgeGap
                    if dist_to_curve > out.max_edge_gap {
                        out.max_edge_gap = dist_to_curve;
                    }

                    // We just keep pE, delete pTestE.
                    if edge::brep(b, e)?.is_none() {
                        if self.ignore_problems {
                            continue;
                        }
                        return Err(named(HealFailure::NotInBrep));
                    }

                    // glue pE/pTestE edge pair - keep pE
                    let old_tol = edge::tolerance(b, test_e)?;
                    match self.edit_glue_edges(
                        k,
                        b,
                        e,
                        orientation,
                        dist_to_curve,
                        self.do_region_nesting,
                        InfiniteHalf::Searched,
                        test_e,
                        None,
                    ) {
                        Ok(()) => {
                            out.glued.push(e);
                            out.deleted.push(test_e);
                            update_object_tolerance(
                                k,
                                b,
                                EntityRef::Edge(e),
                                dist_to_curve,
                                old_tol,
                                false,
                            )?;
                            set_none(&mut v_edges, kk)?; // per notes above
                            if !self.making_manifold_solid {
                                // spine edges are allowed: just go on to the next [kk]
                                continue;
                            }
                            // spine edges not allowed, so we're done with both of these
                            // edges. go on to the next outer-loop [jj]
                            set_none(&mut v_edges, jj)?;
                            break;
                        }
                        Err(err) if err.is_unported_or_cancelled() => return Err(err),
                        Err(err) if !self.ignore_problems => {
                            return Err(Failure::new(OP, HealFailure::EdgesNotGlued)
                                .caused_by(err)
                                .into_error())
                        }
                        Err(_) => {}
                    }
                }
                jj += 1;
            }
        }
        Ok(out)
    }
}

/// `SmBrep::StitchAndOrient(dStitchTol3d, bAllowSpineEdges, pOptFacesToSwap,
/// pbJustUnify)` (unit `topology.brep_p5`; header defaults -0.1, FALSE, NULL, NULL).
fn stitch_and_orient(
    k: &mut Kernel,
    b: &mut Brep,
    stitch_tol_3d: f64,
    allow_spine_edges: bool,
    faces_to_swap: Option<&[FaceId]>,
    just_unify: Option<bool>,
) -> Result<()> {
    crate::topology::brep::p5::stitch_and_orient(
        k,
        b,
        &crate::topology::brep::p5::StitchAndOrientOptions {
            stitch_tolerance: stitch_tol_3d,
            allow_spine_edges,
            faces_to_swap: faces_to_swap.map(<[FaceId]>::to_vec),
            just_unify,
        },
    )
}

/// [`glue_edges_general`] with the caller's word on how a split of the infinite region
/// tells its infinite half
/// ([`crate::topology::brep::p7::glue_edges_general_searching`]).
#[allow(clippy::too_many_arguments)] // upstream's argument list and the half
pub fn glue_edges_searching(
    k: &mut Kernel,
    b: &mut Brep,
    keep: EdgeId,
    orientation: OrientType,
    dist: f64,
    do_region_nesting: bool,
    half: InfiniteHalf,
    delete: EdgeId,
    inside_faceuses: Option<&[FaceuseId]>,
) -> Result<()> {
    // (not upstream) with `b`'s own attributes, given back afterwards, and the kernel's
    // reused record map (the same records a fresh state has)
    let (tag, records) = take_arena_records(k, b);
    let serial = k.context.issued_brep_serial(b.notify_identity());
    let mut state =
        crate::topology::brep::p2::ArenaNotifyState::with_attributes_of_reusing(records, b, serial);
    let r = Context::with_notification_context(k, |k, context| {
        let mut env = state.env(Some(context));
        crate::topology::brep::p7::glue_edges_general_searching(
            k,
            b,
            Some(keep),
            orientation,
            dist,
            do_region_nesting,
            half,
            Some(delete),
            inside_faceuses,
            &mut env,
        )
    });
    let restored = state.restore_attributes(b);
    k.arena_notify_records = (tag, state.into_records());
    r??;
    restored
}

// ---- SM_API entry points ---------------------------------------------------------------

/// `SmApiStitch(SmBrep*)`: `StitchAndOrient`, then success. Upstream ignores the
/// stitch's status; it is passed on here (WR-658).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a null B-rep; any error of `StitchAndOrient`.
pub fn api_stitch(k: &mut Kernel, b: Option<&mut Brep>) -> Result<()> {
    let b = b.ok_or_else(|| SolidError::invalid_input(API_OP, "no B-rep to stitch"))?;
    // StitchAndOrient() with its header defaults
    stitch_and_orient(k, b, -0.1, false, None, None)?;
    // Check manifold?
    Ok(())
}

/// `SmApiStitchIntoSolid`: `SmStitch::StitchIntoSolid`.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a null B-rep; those of the stitch.
pub fn api_stitch_into_solid(k: &mut Kernel, b: Option<&mut Brep>) -> Result<AdvancedStitch> {
    let b =
        b.ok_or_else(|| SolidError::invalid_input(API_OP, "no B-rep to stitch into a solid"))?;
    super::p2::stitch_into_solid(k, b)
}

/// `SmApiStitchIntoShell`: `SmStitch::StitchIntoShell`.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a null B-rep; those of the stitch.
pub fn api_stitch_into_shell(
    k: &mut Kernel,
    b: Option<&mut Brep>,
    shell_is_well_formed: bool,
    max_stitching_ratio: f64,
) -> Result<AdvancedStitch> {
    let b =
        b.ok_or_else(|| SolidError::invalid_input(API_OP, "no B-rep to stitch into a shell"))?;
    super::p2::stitch_into_shell(k, b, shell_is_well_formed, max_stitching_ratio)
}

/// `SmApiStitchAdvanced`: `SmStitch::DoStitching` over every vertex and edge with the
/// given tolerance and options.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a null B-rep; those of the stitch.
pub fn api_stitch_advanced(
    k: &mut Kernel,
    b: Option<&mut Brep>,
    stitch_tol_3d: f64,
    options: AdvancedStitchOptions,
) -> Result<AdvancedStitch> {
    let b =
        b.ok_or_else(|| SolidError::invalid_input(API_OP, "no B-rep for the advanced stitch"))?;
    let mut callback = DefaultStitchCallback::new();
    let mut stitch = Stitch::new(&mut callback, stitch_tol_3d, true, true);
    stitch.squeeze_small_edges = options.squeeze_small_edges;
    stitch.split_edges_with_vertices = options.split_edges_with_vertices;
    stitch.making_manifold_solid = options.making_manifold_solid;
    stitch.remove_laminar_slivers = options.remove_laminar_slivers;
    let r = stitch.do_stitching(k, b, None, None, super::p2::MinGapRequest::default())?;
    Ok(AdvancedStitch {
        produces_a_solid: false,
        stitched_edges: r.stitched_edges,
        lamina_edges: r.lamina_edges,
        max_vertex_gap: r.max_vertex_gap,
        max_edge_gap: r.max_edge_gap,
    })
}
