// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Stitching coincident topology, part 2: the general stitch driver (`DoStitching`),
//! the goal-directed solid and shell stitches, the one-list vertex pairing and the
//! splitting of edges at nearby vertices.
//!
//! Upstream: `source/SMLib/src/SmStitch.cpp`, `source/SMLib/inc/SmStitch.h`.
//!
//! | Rust                                          | Upstream                                      |
//! |-----------------------------------------------|-----------------------------------------------|
//! | [`Stitch::do_stitching`], [`Stitching`], [`MinGapRequest`] | `SmStitch::DoStitching`          |
//! | [`stitch_into_solid`]                         | `SmStitch::StitchIntoSolid` (static)          |
//! | [`solid_stitch_start`]                        | `SmStitch::StitchIntoSolid` (its first lines) |
//! | [`stitch_into_shell`]                         | `SmStitch::StitchIntoShell` (static)          |
//! | [`Stitch::stitch_vertex_list`], [`VertexList`] | `SmStitch::StitchVertexPairs` (one-list overload) |
//! | [`Stitch::split_edges_with_vertices`], [`SplitEdges`] | `SmStitch::SplitEdgesWithVertices`    |
//!
//! Deviations:
//! - Out-params become return values. `DoStitching`'s optional `pdMinUnstitched*Gap`
//!   pointers are the [`MinGapRequest`] flags (a requested edge gap also widens the
//!   drop tolerance, as upstream); the gaps come back as `Some` when requested.
//!   Vertex and edge lists hold `Option` ids (upstream null entries). The one-list
//!   `StitchVertexPairs` is [`Stitch::stitch_vertex_list`] (Rust has no overloads; the
//!   two-list one is [`Stitch::stitch_vertex_pairs`]); its "added to, not reset"
//!   deleted-vertex and deleted-edge lists are returned fresh.
//! - `SmTemporaryChangeValue` on the B-rep's editing flag and the context's
//!   doing-Boolean flag is a save/restore around the body that also runs on errors.
//! - Bounds on input-driven loops (upstream has none): `DoStitching`'s per-vertex edge
//!   gluing rescans a vertex at most `edges + 2` times (each successful glue removes an
//!   edge); `StitchIntoSolid` / `StitchIntoShell` double the tolerance at most
//!   [`MAX_TOL_DOUBLINGS`] times (upstream never terminates from a zero tolerance,
//!   HANG-33/HANG-24);
//!   `SplitEdgesWithVertices` splits at most as many edges per vertex as the edge list
//!   held when that vertex started (a split puts the vertex at both new edge ends).
//!   Past a bound the port returns [`SolidError::InvalidInput`].
//! - `DoStitching`'s edge gluing skips a lamina pair that crosses another lamina edge on
//!   the same curve round it, where each face there meets that curve once (`RadialGlue`;
//!   #2506, not upstream).
//! - `DoStitching`'s region nesting sets the void flags by nesting
//!   (`SM_VS_NESTEDSOLID`) where the faces came in loose (no region but the infinite
//!   one), no lamina edge is left, every shell is closed and there are more than two
//!   regions, so a cavity sewn from loose faces is a void; upstream only swaps the
//!   infinite region's flag (`SM_VS_INFINITEREGION_SWAP`) and leaves it solid (not
//!   upstream, WR-21540, as WR-569 for `StitchIntoSolid`).
//! - `DoStitching` collects the modified faces (`sModifiedFaces`) as upstream, though
//!   only commented-out code reads them; its `dMinEdgeLength` is dropped for the same
//!   reason (the lengths are still computed).
//! - `SmBrep::Notify(SM_NO_PRE_EDIT)` is `super::p1::brep_notify_pre_edit`
//!   (`topology::brep::p2::notify`), which still defers inside `topology.brep_p2`.
//!   This file's own stub returns [`SolidError::Unported`]: `CalculateBoundingBox`
//!   (`query.brep`). `FindAndSetInfiniteRegion` is `topology.brep_p5`'s.
//!   `DeleteFace` and `SqueezeEdge` are `topology.brep_p3`'s, notifying through the
//!   kernel context's callbacks; `GlueVertices`, `GlueEdgesGeneral` and
//!   `MakeVertexSplitEdge` (through [`super::p1::test_and_split_edge`]) defer only where their own
//!   units still do.
pub(crate) use ::solidcore_brep4::heal::stitch::p2::*;
pub(crate) use ::solidcore_brep5::heal::stitch::p2::*;
use crate::methods::*;

use super::p1::{sort_by_param, AdvancedStitch, DefaultStitchCallback, SplitReason, Stitch};
use crate::curve::curve::Curve;
use crate::error::heal::HealFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::NotifyOperation;
use crate::geom::tol::{update_object_tolerance, within_contact_tol, zone_tol3d, TopologyToUpdate};
use crate::geom::tree::{NodeGeomType, Tree};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Vec3, BIG_DOUBLE, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::topology::brep::p1::{self as bp1, SetRegionVoidType};
use crate::topology::brep::p6::{every_shell_closed, InfiniteHalf};
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, RegionId, ShellId, VertexId};
use crate::{Result, SolidError};

/// Methods of [`Stitch`] that need more than its own crate has.
pub trait StitchInBrep6Part2: Sized {
    fn do_stitching(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        candidate_vertices: Option<&[VertexId]>,
        candidate_edges: Option<&[EdgeId]>,
        min_gaps: MinGapRequest,
    ) -> Result<Stitching>;
    #[allow(clippy::too_many_lines)]
    fn do_stitching_body(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        candidate_vertices: Option<&[VertexId]>,
        candidate_edges: Option<&[EdgeId]>,
        out: &mut Stitching,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn glue_edges_at_vertex(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        v: VertexId,
        restricted: bool,
        cand_edges: &mut Vec<EdgeId>,
        modified_faces: &mut Vec<FaceId>,
        out: &mut Stitching,
    ) -> Result<()>;
}

impl StitchInBrep6Part2 for Stitch<'_> {
    /// `DoStitching`: glues coincident vertex and edge pairs of the B-rep. Optionally
    /// first removes lamina sliver faces and squeezes out open edges shorter than the
    /// stitch tolerance; then, up to ten times while edges were split, splits edges at
    /// nearby vertices (when asked), glues (or squeezes) coincident vertices found
    /// along the unit `(1,1,1)` direction, and glues coincident edge pairs sharing both
    /// vertices. Candidate lists restrict which vertices and edges may be glued. Then
    /// counts the lamina edges and, with region nesting, sets the infinite region.
    ///
    /// # Errors
    ///
    /// Those of the callees upstream checks (`SER`); `SM_ERR` for a failing edge glue
    /// unless [`Stitch::ignore_problems`]; [`SolidError::InvalidInput`] past the
    /// per-vertex rescan bound.
    fn do_stitching(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        candidate_vertices: Option<&[VertexId]>,
        candidate_edges: Option<&[EdgeId]>,
        min_gaps: MinGapRequest,
    ) -> Result<Stitching> {
        // init output
        let mut out = Stitching {
            stitched_edges: 0,
            lamina_edges: 0,
            max_vertex_gap: 0.0,
            max_edge_gap: 0.0,
            min_unstitched_vert_gap: min_gaps.vertex.then_some(BIG_DOUBLE),
            min_unstitched_edge_gap: min_gaps.edge.then_some(BIG_DOUBLE),
        };

        // set Brep to allow modifications (SmTemporaryChangeValue x2)
        let old_editing = b.editing_enabled();
        b.set_editing_enabled(true);
        let old_doing_boolean = k.context.doing_boolean();
        k.context.set_doing_boolean(true);
        let r = self.do_stitching_body(k, b, candidate_vertices, candidate_edges, &mut out);
        // (not upstream, #18166: the joins' covers, on the final trims and faces, while
        // editing is still enabled)
        let r = self.finish_joins(k, b, r);
        k.context.set_doing_boolean(old_doing_boolean);
        b.set_editing_enabled(old_editing);
        r.map(|()| out)
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    fn do_stitching_body(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        candidate_vertices: Option<&[VertexId]>,
        candidate_edges: Option<&[EdgeId]>,
        out: &mut Stitching,
    ) -> Result<()> {
        let tol_3d = self.stitch_tol_3d();
        k.check_cancelled("heal::stitch::p2::Stitch::do_stitching")?;
        // (not upstream, WR-21540) loose faces: no region but the infinite one, so every
        // region after the gluing is one the gluing made
        let loose = bp1::regions(b, None)?.len() <= 1;
        // (status not checked)
        ignore_status(self.edit_brep_pre_edit(k, b))?;

        // when asked find and remove sliver laminar faces
        if self.remove_laminar_slivers {
            let zone_tol = zone_tol3d(k, tol_3d / 2.0);
            for f in bp1::faces(b, None)? {
                // when face is a lamina sliver
                if face_is_lamina(b, f)? && face_is_degenerate(k, b, f, true, Some(zone_tol))? {
                    // delete Face and its boundary edges and vertices from the Brep
                    self.edit_delete_face(k, b, f, true, true, None, None)?;
                }
            }
        }

        // (the candidate marking upstream is commented out)
        let mut cand_edges: Vec<EdgeId> =
            candidate_edges.map(<[EdgeId]>::to_vec).unwrap_or_default();
        let mut cand_vertices: Vec<VertexId> = candidate_vertices
            .map(<[VertexId]>::to_vec)
            .unwrap_or_default();
        let mut modified_faces: Vec<FaceId> = Vec::new();
        let mut has_wire_vertex = false;

        // when asked - squeeze out edges shorter than m_dStitchTol3d
        if self.squeeze_small_edges {
            for e in bp1::edges(b, None)? {
                // only check lamina edges when making a ManifoldSolid
                if self.making_manifold_solid && !edge::is_lamina(b, e)? {
                    continue;
                }

                // get edge->curve approximate length
                let length = edge_length(k, b, e, 5)?;

                // when edge is shorter than stitching tolerance and open (else upstream
                // only tightens dMinEdgeLength, which nothing reads)
                if length < tol_3d && !edge::is_closed(b, e)? {
                    // add every face connected to this edge to the sModifiedFaces list
                    for f in edge::faces(b, e, None)? {
                        add_unique(&mut modified_faces, f);
                    }

                    // get edge's vertices
                    let surv_v = edge::vertex(b, e)?;
                    let del_v = edge::other_vertex(b, e, surv_v)?;

                    // skip vertices if neither is on the optCandidateVertex list
                    if candidate_vertices.is_some()
                        && !surv_v.is_some_and(|v| cand_vertices.contains(&v))
                        && !del_v.is_some_and(|v| cand_vertices.contains(&v))
                    {
                        continue;
                    }

                    let surv_v = surv_v.ok_or_else(|| deref("edge without vertex"))?;
                    let deleted_report = del_v.unwrap_or(surv_v);
                    // Bound all the removed geometry, not its sampled length or
                    // merely the distance between its endpoints.
                    let squeeze_report = if self.report_gaps.is_some() {
                        Some((
                            vertex::tolerance(b, surv_v)?,
                            super::bounds::curve_to_point(
                                curve_of(b, e)?,
                                &edge::interval(b, e)?,
                                vertex::point(b, surv_v)?,
                            )?,
                        ))
                    } else {
                        None
                    };
                    // remove and delete edge from topology graph by squeezing
                    // [vertex-edge-vertex] into [vertex]
                    self.edit_squeeze_edge(k, b, Some(e), surv_v)?;
                    if let Some((pre, gap)) = squeeze_report {
                        let after = vertex::tolerance(b, surv_v)?;
                        self.record_gap(
                            ClosedGapKind::Squeezed {
                                kept: surv_v,
                                deleted: deleted_report,
                            },
                            gap,
                            pre,
                            after,
                        )?;
                    }

                    if candidate_vertices.is_some() {
                        add_unique(&mut cand_vertices, surv_v); // This becomes a candidate.
                    }
                }
            }
        }

        // for 10 iterations or until all work is done
        let mut count = 0u32;
        let mut more_work_needed = true;
        while more_work_needed && count < 10 {
            k.check_cancelled("heal::stitch::p2::Stitch::do_stitching")?;
            count += 1;
            more_work_needed = false;

            // Check for Vertices coincident with Edges if asked.
            if self.split_edges_with_vertices {
                // get modified Brep Bounding box (status not checked upstream; passed on
                // here, WR-658)
                let brep_bbox =
                    qbrep::calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?;

                // build modified Brep Edge spatial tree (lNumPerNode only sizes the
                // memory blocks)
                let edges = bp1::edges(b, None)?;
                let mut edge_tree: Tree<EdgeId> = Tree::new_spatial(&brep_bbox);
                for &e in &edges {
                    let mut ebox = edge_box(k, b, e)?;
                    if self.per_entity_candidate_split {
                        ebox.expand_absolute(edge::tolerance(b, e)?);
                    }
                    edge_tree.add_to_spatial_tree(&ebox, Some(e), NodeGeomType::default())?;
                }

                let vertices = bp1::vertices(b, None)?;

                // Check only if either vertex or edge is on candidate list (upstream
                // never resets these two flags; callers that opt into
                // `per_entity_candidate_split` evaluate them per vertex and per edge).
                let mut candidate_vtx = true;
                let mut candidate_edge = true;

                for &v in &vertices {
                    // If we are making a manifold solid only stitch lamina and wire
                    // topology. [B311]
                    if self.making_manifold_solid
                        && !(vertex::is_lamina_vertex(b, v)? || vertex::is_wire_vertex(b, v)?)
                    {
                        continue;
                    }

                    if self.per_entity_candidate_split {
                        candidate_vtx = candidate_vertices.is_none() || cand_vertices.contains(&v);
                    } else if candidate_vertices.is_some() && !cand_vertices.contains(&v) {
                        candidate_vtx = false;
                    }

                    // for every edge near this vertex
                    let mut vbox = Extent3d::from_point(vertex::point(b, v)?);
                    let query_tol = if self.per_entity_candidate_split {
                        smos_max(tol_3d, vertex::tolerance(b, v)?)
                    } else {
                        tol_3d
                    };
                    vbox.expand_absolute(query_tol);
                    for object in edge_tree.objects_in_box(&vbox)? {
                        let e = object.ok_or_else(|| deref("tree object"))?;

                        // If we are making a manifold solid only stitch lamina and wire
                        // topology. [B311]
                        if self.making_manifold_solid
                            && !(edge::is_lamina(b, e)? || edge::is_wire(b, e)?)
                        {
                            continue;
                        }

                        if self.per_entity_candidate_split {
                            candidate_edge = candidate_edges.is_none() || cand_edges.contains(&e);
                        } else if candidate_edges.is_some() && !cand_edges.contains(&e) {
                            candidate_edge = false;
                        }

                        if !candidate_vtx && !candidate_edge {
                            continue;
                        }

                        // split edges when vertex is within tolerance
                        let this_tol = if self.strict_tolerance {
                            tol_3d
                        } else {
                            smos_max(tol_3d, vertex::tolerance(b, v)? + edge::tolerance(b, e)?)
                        };
                        let split =
                            self.edit_test_and_split_edge(k, b, e, vertex::point(b, v)?, this_tol)?;

                        // when split created a new vertex
                        if let Some(new_v) = split.new_vertex {
                            // set new vertex tolerance (SM_USE_OLDTOL) and add it to the
                            // candidates
                            let new_tol =
                                smos_max(vertex::tolerance(b, v)?, vertex::tolerance(b, new_v)?);
                            let split_report = if self.report_gaps.is_some() {
                                let range = edge::interval(b, e)?;
                                let parameter = if edge::start_vertex(b, e)? == Some(new_v) {
                                    range.min()
                                } else if edge::end_vertex(b, e)? == Some(new_v) {
                                    range.max()
                                } else {
                                    return Err(SolidError::invalid_input(
                                        "heal::stitch::bounds",
                                        "split vertex is not on either resulting edge end",
                                    ));
                                };
                                Some((
                                    vertex::tolerance(b, new_v)?,
                                    super::bounds::point_at_curve(
                                        vertex::point(b, v)?,
                                        curve_of(b, e)?,
                                        parameter,
                                    )?,
                                ))
                            } else {
                                None
                            };
                            vertex::set_tolerance(b, new_v, zone_tol3d(k, new_tol), true, true)?;
                            if let Some((pre, bound)) = split_report {
                                let after = vertex::tolerance(b, new_v)?;
                                self.record_gap(
                                    ClosedGapKind::Split {
                                        edge: e,
                                        created: new_v,
                                    },
                                    bound,
                                    pre,
                                    after,
                                )?;
                            }
                            more_work_needed = true;

                            cand_vertices.push(new_v);
                            if !candidate_vtx {
                                cand_vertices.push(v);
                                if self.per_entity_candidate_split {
                                    candidate_vtx = true;
                                }
                            }
                        }

                        // when split created a new edge
                        if let Some(new_e) = split.new_edge {
                            // add new edge->curve to edge spatial tree
                            let mut ebox = edge_box(k, b, new_e)?;
                            if self.per_entity_candidate_split {
                                ebox.expand_absolute(edge::tolerance(b, new_e)?);
                            }
                            edge_tree.add_to_spatial_tree(
                                &ebox,
                                Some(new_e),
                                NodeGeomType::default(),
                            )?;

                            cand_edges.push(new_e);
                            if !candidate_edge {
                                cand_edges.push(e);
                            }
                        }
                    }
                }
            }

            // Now glue coincident vertices, including those created in the Vertex/Edge
            // intersections, sorted along the unit (1,1,1) vector so that the parameter
            // corresponds to 3d distance.
            let s_vec = Vec3::new(1.0, 1.0, 1.0).unitize()?;

            let wire_edges = bp1::wire_edges(b, None)?;

            // for every vertex - label lamina vertices and store common line
            // projection parameter for later sorting
            let mut vertices: Vec<Option<VertexId>> =
                bp1::vertices(b, None)?.into_iter().map(Some).collect();
            let mut is_lamina_vertex: Vec<bool> = Vec::new();
            let mut sort_param: Vec<f64> = Vec::new();
            for &v in vertices.iter().flatten() {
                // lamina vertex := a vertex with one or more lamina edges
                is_lamina_vertex.push(vertex::is_lamina_vertex(b, v)?);
                // wire vertex := a vertex with only wire edges
                if vertex::is_wire_vertex(b, v)? {
                    has_wire_vertex = true;
                }
                sort_param.push(s_vec.dot(vertex::point(b, v)?));
            }

            // sorted index of the vertices by projection parameter; sort only lamina
            // vertices when making manifold solids, unless there's a wire vertex
            let skip_non_lamina = !has_wire_vertex && self.making_manifold_solid;
            let sorted = sort_by_param(
                vertices.len(),
                |ii| skip_non_lamina && !is_lamina_vertex.get(ii).copied().unwrap_or(false),
                &sort_param,
            )?;

            // for every vertex - build list of coincident vertices, then stitch (glue
            // or squeeze) them
            let mut coin_vertices: Vec<VertexId> = Vec::new();
            for ii in 0..sorted.len() {
                let s_ii = at(&sorted, ii)?;
                // skip vertices already processed
                let Some(mut v) = at(&vertices, s_ii)? else {
                    continue;
                };
                // mark this vertex
                set_none(&mut vertices, s_ii)?;

                let v_param = at(&sort_param, s_ii)?;

                // load sCoinVertices with all vertices coincident with pV
                coin_vertices.clear();
                let mut near: Vec<(usize, VertexId, f64)> = Vec::new();
                for jj in ii + 1..sorted.len() {
                    let s_jj = at(&sorted, jj)?;
                    let tv_param = at(&sort_param, s_jj)?;
                    // skip vertices already tested
                    let Some(test_v) = at(&vertices, s_jj)? else {
                        continue;
                    };

                    let test_tol = if self.strict_tolerance {
                        tol_3d
                    } else {
                        smos_max(
                            tol_3d,
                            vertex::tolerance(b, test_v)? + vertex::tolerance(b, v)?,
                        )
                    };

                    // done looking when pTestV is too far along the vector
                    if tv_param - v_param > test_tol {
                        break;
                    }

                    let dist = vertex::point(b, v)?.distance(vertex::point(b, test_v)?);

                    // when vertices are within tolerance
                    if dist < test_tol {
                        near.push((s_jj, test_v, dist));
                    } else if let Some(min_gap) = out.min_unstitched_vert_gap.as_mut() {
                        if dist < *min_gap {
                            *min_gap = dist;
                        }
                    }
                }
                for &(s_jj, test_v, dist) in &near {
                    // Not upstream: a vertex an edge of the body joins pV to, nearer than the two
                    // vertices' tolerances added but not within the stitch's own, is not glued to it
                    // ([`edge_joins`]); it is left for its own turn
                    if self.keep_edge_ends
                        && !self.squeeze_small_edges
                        && dist >= tol_3d
                        && edge_joins(b, v, test_v, dist, &near)?
                    {
                        if let Some(min_gap) = out.min_unstitched_vert_gap.as_mut() {
                            if dist < *min_gap {
                                *min_gap = dist;
                            }
                        }
                        continue;
                    }
                    coin_vertices.push(test_v);
                    set_none(&mut vertices, s_jj)?;
                    if dist > out.max_vertex_gap {
                        out.max_vertex_gap = dist;
                    }
                }

                // when stitching is restricted to a candidate list and pV is not on it,
                // keep only the coincident vertices on the list
                if candidate_vertices.is_some()
                    && !coin_vertices.is_empty()
                    && !cand_vertices.contains(&v)
                {
                    coin_vertices.retain(|cv| cand_vertices.contains(cv));
                }

                // Now glue (or squeeze) every vertex that is coincident with pV.
                for jj in 0..coin_vertices.len() {
                    let cv = at(&coin_vertices, jj)?;

                    // when m_bMakingManifoldSolid - only glue pairs of Lamina vertices or
                    // wire vertices; else glue all pairs of coincident vertices
                    if self.making_manifold_solid
                        && !((vertex::is_lamina_vertex(b, v)? && vertex::is_lamina_vertex(b, cv)?)
                            || (vertex::is_wire_vertex(b, v)? || vertex::is_wire_vertex(b, cv)?))
                    {
                        continue;
                    }

                    let dist_to_v = vertex::point(b, v)?.distance(vertex::point(b, cv)?);

                    // select the vertex to keep
                    let choice = self.callback().select_topology_to_keep(
                        k,
                        b,
                        EntityRef::Vertex(v),
                        EntityRef::Vertex(cv),
                        dist_to_v,
                    )?;

                    // skip vertices farther apart than allowed stitching tolerance +
                    // vertex tolerances
                    let this_tol = if self.strict_tolerance {
                        tol_3d
                    } else {
                        smos_max(tol_3d, vertex::tolerance(b, v)? + vertex::tolerance(b, cv)?)
                    };
                    if choice.max_distance > this_tol {
                        if let Some(min_gap) = out.min_unstitched_vert_gap.as_mut() {
                            if dist_to_v < *min_gap {
                                *min_gap = dist_to_v;
                            }
                        }
                        continue; // Don't stitch it if distance gets too big.
                    }

                    let (do_glue, do_squeeze, squeeze_edge) =
                        glue_or_squeeze(k, b, v, cv, dist_to_v)?;

                    // skip squeezing vertices when m_bSqueezeSmallEdges is FALSE
                    if do_squeeze && !self.squeeze_small_edges {
                        continue;
                    }

                    // (not upstream, #2975) capture the closure record's operands
                    // before nothing else deflects them, and read the surviving
                    // entity's tolerance after.
                    let kept = if choice.keep_first { v } else { cv };
                    let deleted = if choice.keep_first { cv } else { v };
                    let pair_report = if self.report_gaps.is_some() && (do_glue || do_squeeze) {
                        Some((
                            vertex::tolerance(b, kept)?,
                            if do_squeeze {
                                if let Some(e) = squeeze_edge {
                                    super::bounds::curve_to_point(
                                        curve_of(b, e)?,
                                        &edge::interval(b, e)?,
                                        vertex::point(b, kept)?,
                                    )?
                                } else {
                                    super::bounds::points(
                                        vertex::point(b, kept)?,
                                        vertex::point(b, deleted)?,
                                    )?
                                }
                            } else {
                                super::bounds::points(
                                    vertex::point(b, kept)?,
                                    vertex::point(b, deleted)?,
                                )?
                            },
                            if do_glue {
                                ClosedGapKind::Vertex { kept, deleted }
                            } else {
                                ClosedGapKind::Squeezed { kept, deleted }
                            },
                        ))
                    } else {
                        None
                    };

                    // squeeze or glue vertices together (make pV the retained vertex)
                    if choice.keep_first {
                        if do_squeeze {
                            self.edit_squeeze_edge(k, b, squeeze_edge, v)?;
                        } else if do_glue {
                            self.edit_glue_vertices(k, b, v, cv, Some(&wire_edges))?;
                        }
                    } else {
                        if do_squeeze {
                            self.edit_squeeze_edge(k, b, squeeze_edge, cv)?;
                        } else if do_glue {
                            self.edit_glue_vertices(k, b, cv, v, Some(&wire_edges))?;
                        }
                        v = cv;
                    }
                    if let Some((pre, bound, kind)) = pair_report {
                        let after = vertex::tolerance(b, v)?;
                        self.record_gap(kind, bound, pre, after)?;
                    }

                    // The surviving vertex (which is pV) should be a candidate.
                    if candidate_vertices.is_some() {
                        add_unique(&mut cand_vertices, v);
                    }
                }
            }

            // next: glue edges; because vertices have been glued, all edge pairs to be
            // glued are connected to common vertices at both their ends.
            for v in bp1::vertices(b, None)? {
                self.glue_edges_at_vertex(
                    k,
                    b,
                    v,
                    candidate_edges.is_some(),
                    &mut cand_edges,
                    &mut modified_faces,
                    out,
                )?;
            }
        }

        // count the number of lamina edges in modified Brep
        for e in bp1::edges(b, None)? {
            if edge::is_lamina(b, e)? {
                out.lamina_edges += 1;
            }
        }

        // if edges were stitched - notify all modified Brep faces of impending change
        if out.stitched_edges > 0 {
            ignore_status(self.edit_brep_pre_edit(k, b))?;
            for f in bp1::faces(b, None)? {
                ignore_status(self.edit_face_notify(
                    b,
                    f,
                    NotifyOperation::PreEdit,
                    Some(EntityRef::Face(f)),
                    None,
                ))?;
            }
        }

        // when asked - find and set the infinite region by classifying a ray from a
        // point outside the Brep
        let regions = bp1::regions(b, None)?.len();
        if self.do_region_nesting && regions > 1 {
            // Not upstream (WR-21540, as WR-569 for `stitch_into_solid`): each closed shell
            // the glue closed split off a new region, solid, and upstream only finds the
            // infinite region, so the region inside a shell nested in another (a cavity)
            // stays solid. When the faces came in loose and no lamina edge is left and
            // every shell is closed, the regions are a nested solid model: material inside
            // the outer shell, a void inside a shell within it, and so on. The flags are
            // set once the gluing is done, from the nesting alone: a split cannot tell
            // them, as a cavity's shell may close before the shell around it. A B-rep that
            // came in with regions keeps their flags (a solid enclosed in material stays a
            // solid, which a defeature then refuses). With two regions both settings give
            // the same flags.
            let nested = loose && regions > 2 && out.lamina_edges == 0 && every_shell_closed(b)?;
            let void_setting = if nested {
                SetRegionVoidType::NestedSolid
            } else {
                SetRegionVoidType::InfiniteRegionSwap
            };
            let old = b.editing_enabled();
            b.set_editing_enabled(false);
            // (not upstream) one closed solid whose maker named a face use on its outside
            // (`outside`): the region that face use bounds is the infinite one, and no ray
            // is fired to find it again
            let known = if regions == 2 && out.lamina_edges == 0 {
                self.known_outside_region(b)
            } else {
                Ok(None)
            };
            let r = known.and_then(|known| match known {
                Some(region) => {
                    bp1::reset_infinite_region(k, b, Some(region), void_setting)?;
                    seam_trims(k, b)
                }
                None => find_and_set_infinite_region_with_identity(
                    k,
                    b,
                    self.query_identity,
                    None,
                    void_setting,
                    None,
                ),
            });
            b.set_editing_enabled(old);
            r?;
        }

        // (removing the modified faces' UV trim curves is commented out upstream)
        let _ = modified_faces;
        Ok(())
    }

    /// `DoStitching`'s edge gluing at one vertex: while a glue succeeded, rescans the
    /// vertex's edges for pairs sharing the other vertex too, within
    /// `max(stitch tol, summed edge tolerances)`.
    #[allow(clippy::too_many_lines)] // one upstream loop
    fn glue_edges_at_vertex(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        v: VertexId,
        restricted: bool,
        cand_edges: &mut Vec<EdgeId>,
        modified_faces: &mut Vec<FaceId>,
        out: &mut Stitching,
    ) -> Result<()> {
        let tol_3d = self.stitch_tol_3d();
        let bound = b.edge_list().len().saturating_add(2);
        let mut passes = 0usize;
        let mut done_with_vertex = false;

        // while using this vertex to find glueable edge pairs
        while !done_with_vertex {
            passes += 1;
            if passes > bound {
                return Err(SolidError::invalid_input(
                    OP,
                    "edge glue rescan bound exceeded",
                ));
            }
            done_with_vertex = true;

            // get all edges connected to this vertex
            let mut v_edges: Vec<Option<EdgeId>> =
                vertex::edges(b, v, None)?.into_iter().map(Some).collect();

            // for every vertex->edge[jj]
            for jj in 0..v_edges.len() {
                // skip edges already processed
                let Some(mut e) = at(&v_edges, jj)? else {
                    continue;
                };

                // If we are making a manifold solid only stitch lamina and wire edges
                if self.making_manifold_solid && !(edge::is_lamina(b, e)? || edge::is_wire(b, e)?) {
                    continue;
                }

                // iter every other vertex->edge[kk]
                for kk in jj + 1..v_edges.len() {
                    // skip edges already processed
                    let Some(test_e) = at(&v_edges, kk)? else {
                        continue;
                    };

                    if self.making_manifold_solid
                        && !(edge::is_lamina(b, test_e)? || edge::is_wire(b, test_e)?)
                    {
                        continue;
                    }

                    // skip edges that don't share common vertices on both ends
                    if edge::other_vertex(b, e, Some(v))? != edge::other_vertex(b, test_e, Some(v))?
                    {
                        continue;
                    }

                    // Skip this one if there is a Candidate list and neither the edge
                    // nor its mate is on it.
                    if restricted && !cand_edges.contains(&test_e) && !cand_edges.contains(&e) {
                        continue;
                    }

                    let e_ivl = edge::interval(b, e)?;
                    let te_ivl = edge::interval(b, test_e)?;
                    let e_curve = curve_of(b, e)?;
                    let te_curve = curve_of(b, test_e)?;

                    // select new tolerance
                    let this_tol = if self.strict_tolerance {
                        tol_3d
                    } else {
                        smos_max(tol_3d, edge::tolerance(b, test_e)? + edge::tolerance(b, e)?)
                    };

                    let mid_pnt = e_curve.evaluate_point(k, e_ivl.evaluate(0.5))?;

                    // If we're finding pdMinUnstitchedEdgeGap, collect every solution.
                    let guess = te_ivl.mid();
                    let drop_tol = if out.min_unstitched_edge_gap.is_none() {
                        this_tol
                    } else {
                        BIG_DOUBLE
                    };

                    // skip edge pair if pE->midPoint is not within tolerance of pTestE
                    let dropped = match te_curve.drop_point(
                        k,
                        &te_ivl,
                        mid_pnt,
                        None,
                        drop_tol,
                        Some(guess),
                        SolverOperation::Minimize,
                    ) {
                        Ok(d) if d.success => d,
                        Err(err) if err.is_unported_or_cancelled() => return Err(err),
                        // no drop point, or a failing status
                        Ok(_) | Err(_) => continue,
                    };
                    let mut dist_to_curve = dropped.distance;

                    if dist_to_curve > this_tol {
                        if let Some(min_gap) = out.min_unstitched_edge_gap.as_mut() {
                            if dist_to_curve < *min_gap {
                                *min_gap = dist_to_curve;
                            }
                        }
                        continue;
                    }

                    // Check relative orientation of the edge curves.
                    let pv = e_curve.evaluate(k, e_ivl.evaluate(0.5), 1, true, true)?;
                    let pv_test = te_curve.evaluate(k, dropped.parameter, 1, true, true)?;

                    let mut orientation = OrientType::Same;
                    let mut t_start = te_ivl.min();
                    let mut t_end = te_ivl.max();
                    if tangent(&pv)?.dot(tangent(&pv_test)?) < 0.0 {
                        orientation = OrientType::Opposite;
                        core::mem::swap(&mut t_start, &mut t_end);
                    }

                    // skip edge pairs not within tolerance of one another
                    let edges_are_lines = (e_curve.degree()? == 1
                        && e_curve.number_natural_knots(k)? == 4)
                        && (te_curve.degree()? == 1 && te_curve.number_natural_knots(k)? == 4);
                    dist_to_curve = 0.0;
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
                            if let Some(min_gap) = out.min_unstitched_edge_gap.as_mut() {
                                if dist_to_curve < *min_gap {
                                    *min_gap = dist_to_curve;
                                }
                            }
                            continue;
                        }

                        // when asked - do a precise distance check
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
                                if let Some(min_gap) = out.min_unstitched_edge_gap.as_mut() {
                                    if dist_to_curve < *min_gap {
                                        *min_gap = dist_to_curve;
                                    }
                                }
                                continue;
                            }
                        }
                    }

                    // (not upstream) skip a pair that another lamina edge on the same
                    // curve lies between on both sides round it
                    if edge::is_lamina(b, e)? && edge::is_lamina(b, test_e)? {
                        let mut others = Vec::new();
                        for o in v_edges.iter().flatten().copied() {
                            if o != e
                                && o != test_e
                                && edge::is_lamina(b, o)?
                                && edge::other_vertex(b, o, Some(v))?
                                    == edge::other_vertex(b, e, Some(v))?
                            {
                                others.push(o);
                            }
                        }
                        let glue = RadialGlue {
                            point: mid_pnt,
                            axis: tangent(&pv)?,
                            tolerance: tol_3d,
                            fast: self.fast_edge_compare,
                        };
                        if glue.crosses(
                            k,
                            b,
                            (e, e_ivl.evaluate(0.5)),
                            (test_e, dropped.parameter),
                            &others,
                        )? {
                            continue;
                        }
                    }

                    // If make it here then we need to glue edges; save the maxEdgeGap
                    if dist_to_curve > out.max_edge_gap {
                        out.max_edge_gap = dist_to_curve;
                    }

                    // skip edges farther apart than the dMaxDistance
                    let choice = self.callback().select_topology_to_keep(
                        k,
                        b,
                        EntityRef::Edge(e),
                        EntityRef::Edge(test_e),
                        this_tol,
                    )?;
                    if choice.max_distance > this_tol {
                        if let Some(min_gap) = out.min_unstitched_edge_gap.as_mut() {
                            if choice.max_distance < *min_gap {
                                *min_gap = choice.max_distance;
                            }
                        }
                        continue;
                    }

                    // branch on which edge to keep
                    let (keep, delete, deleted_slot) = if choice.keep_first {
                        (e, test_e, kk)
                    } else {
                        (test_e, e, jj)
                    };
                    // place every deleted edge's face on ModifiedFaces list
                    for f in edge::faces(b, delete, None)? {
                        add_unique(modified_faces, f);
                    }
                    // (not upstream, #2975) capture the closure's operands before the
                    // glue, and the kept edge's tolerance after.
                    let edge_report = if self.report_gaps.is_some() {
                        Some((
                            edge::tolerance(b, keep)?,
                            super::bounds::curves(
                                curve_of(b, e)?,
                                [e_ivl.min(), e_ivl.max()],
                                curve_of(b, test_e)?,
                                [t_start, t_end],
                            )?,
                        ))
                    } else {
                        None
                    };
                    match self.edit_glue_edges(
                        k,
                        b,
                        keep,
                        orientation,
                        dist_to_curve,
                        self.do_region_nesting,
                        // (one solid with a known outside: no ray at its closing glue)
                        self.outside
                            .map_or(InfiniteHalf::Searched, InfiniteHalf::Of),
                        delete,
                        None, // header default pInsideFaceuses = NULL
                    ) {
                        Ok(()) => {
                            if !choice.keep_first {
                                *v_edges
                                    .get_mut(jj)
                                    .ok_or_else(|| deref("index outside the list"))? = Some(test_e);
                                e = test_e;
                            }
                            set_none(&mut v_edges, kk)?;
                            done_with_vertex = false;
                            if let Some((pre, bound)) = edge_report {
                                let after = edge::tolerance(b, e)?;
                                self.record_gap(
                                    ClosedGapKind::Edge {
                                        kept: e,
                                        deleted: delete,
                                    },
                                    bound,
                                    pre,
                                    after,
                                )?;
                            }
                        }
                        Err(err) if err.is_unported_or_cancelled() => return Err(err),
                        Err(err) if !self.ignore_problems => {
                            return Err(Failure::new(OP, HealFailure::EdgesNotGlued)
                                .caused_by(err)
                                .into_error())
                        }
                        Err(_) => {
                            // forget the deleted edge when the failed glue removed it
                            if let Some(slot) = at(&v_edges, deleted_slot)? {
                                if !bp1::edges(b, None)?.contains(&slot) {
                                    set_none(&mut v_edges, deleted_slot)?;
                                }
                            }
                        }
                    }

                    // add the surviving edge, pE, to list of candidate edges
                    if restricted {
                        cand_edges.push(e);
                    }

                    // increment the number of glue edge attempts
                    out.stitched_edges += 1;

                    if !done_with_vertex {
                        break;
                    }
                }

                if !done_with_vertex {
                    break;
                }
            }
        }
        Ok(())
    }
}

/// The start of `StitchIntoSolid`: its first stitch tolerance (a tenth of the B-rep
/// tolerance) and the bounding-box diagonal the doubling runs up to (`1/200` of it).
/// The doubling never ends when the tolerance starts at or below zero under that
/// bound (HANG-24).
///
/// # Errors
///
/// Those of `CalculateBoundingBox`.
pub fn solid_stitch_start(k: &Kernel, b: &Brep) -> Result<(f64, f64)> {
    let bbox = qbrep::calculate_bounding_box(
        k,
        b,
        BoundingBoxOptions {
            approx: true,
            ..BoundingBoxOptions::default()
        },
    )?; // TRUE: Approx is fine [B259]
    let dist = bbox.size().length();
    // This tol will be iteratively increased:
    Ok((b.tolerance() / 10.0, dist))
}

/// `SmStitch::StitchIntoSolid`: stitches with the default callback, a fast edge
/// compare, no edge splitting and manifold gluing, from a tenth of the B-rep tolerance,
/// doubling it while lamina edges remain and it is below 1/200 of the bounding box
/// diagonal. The result is a solid when no lamina edge is left and the B-rep has more
/// than one region. Such a solid is then made a nested solid model, so a closed shell
/// inside another bounds a void (WR-569; upstream leaves it solid).
///
/// # Errors
///
/// Those of `CalculateBoundingBox` and [`Stitch::do_stitching`];
/// [`SolidError::InvalidInput`] past [`MAX_TOL_DOUBLINGS`]; those of
/// `FindAndSetInfiniteRegion`.
pub fn stitch_into_solid(k: &mut Kernel, b: &mut Brep) -> Result<AdvancedStitch> {
    stitch_into_solid_with(k, b, None, false)
}

/// [`stitch_into_solid`] whose edits notify through `edits` (the caller's stores and
/// identities of `b`'s objects, as upstream's notify the objects themselves) instead
/// of the default call-local records. Not upstream: `keep_edge_ends` keeps two vertices an
/// edge joins apart where only their own tolerances put them together (`Stitch::keep_edge_ends`).
///
/// # Errors
///
/// Those of [`stitch_into_solid`].
pub fn stitch_into_solid_with(
    k: &mut Kernel,
    b: &mut Brep,
    mut edits: Option<&mut dyn super::p1::StitchEditContext>,
    keep_edge_ends: bool,
) -> Result<AdvancedStitch> {
    let mut out = AdvancedStitch {
        produces_a_solid: false,
        stitched_edges: 0,
        lamina_edges: 0,
        max_vertex_gap: 0.0,
        max_edge_gap: 0.0,
    };

    let (mut stitch_tol_3d, dist) = solid_stitch_start(k, b)?;

    // First try stitching down to 1/10000 of the size of the part.
    let mut num_lamina = 0u64;
    let mut doublings = 0u32;
    while stitch_tol_3d < dist / 200.0 {
        doublings += 1;
        if doublings > MAX_TOL_DOUBLINGS {
            return Err(SolidError::invalid_input(
                OP,
                "stitch tolerance doubling bound exceeded",
            ));
        }
        let mut callback = DefaultStitchCallback::new();
        let mut stitch = Stitch::new(&mut callback, stitch_tol_3d, true, false);
        stitch.fast_edge_compare = true;
        stitch.split_edges_with_vertices = false;
        stitch.making_manifold_solid = true;
        stitch.keep_edge_ends = keep_edge_ends;
        stitch.edits = edits
            .as_mut()
            .map(|e| &mut **e as &mut dyn super::p1::StitchEditContext);
        let r = stitch.do_stitching(k, b, None, None, MinGapRequest::default())?;
        if r.max_vertex_gap > out.max_vertex_gap {
            out.max_vertex_gap = r.max_vertex_gap;
        }
        if r.max_edge_gap > out.max_edge_gap {
            out.max_edge_gap = r.max_edge_gap;
        }
        out.stitched_edges += r.stitched_edges;
        num_lamina = r.lamina_edges;
        if num_lamina == 0 {
            break;
        }
        stitch_tol_3d *= 2.0;
    }

    if num_lamina == 0 && bp1::regions(b, None)?.len() > 1 {
        // Not upstream (WR-569; the fork's tangency-labs/smlib@351c57c): the stitching
        // found the infinite region but left the regions inside nested closed shells
        // solid, each shell where the glue put it. A solid is a nested solid model: inside
        // the outer shell is material, inside a shell within it a void, and so on, each
        // region's outer shell first.
        let old = b.editing_enabled();
        b.set_editing_enabled(false);
        let r = finalize_stitched_regions(k, b);
        b.set_editing_enabled(old);
        r?;
        out.produces_a_solid = true;
    }
    Ok(out)
}

/// The stitch's last pass classifies the outside before covering the joined edges.
/// On the two sides of one closed shell, continue with the same classified region:
/// covering the edges establishes their tolerances, which cannot change the outside.
fn finalize_stitched_regions(k: &mut Kernel, b: &mut Brep) -> Result<()> {
    k.check_cancelled(OP)?;
    let regions = bp1::regions(b, None)?;
    if regions.len() == 2 && b.infinite_region() == regions.first().copied() {
        let shells = bp1::shells(k, b, None)?;
        match shells.as_slice() {
            [a, c]
                if b.shell(*a)?.is_faceuse_shell()
                    && b.shell(*c)?.is_faceuse_shell()
                    && b.shell(*a)?.is_closed(b, *a)?
                    && b.shell(*c)?.is_closed(b, *c)? =>
            {
                return bp1::set_region_is_void_flags_for_nested_solids(k, b);
            }
            _ => {}
        }
    }
    find_and_set_infinite_region(k, b, None, SetRegionVoidType::NestedSolid, None)
}

/// `SmStitch::StitchIntoShell`: stitches with the default callback, no region nesting,
/// a fast edge compare and small-edge squeezing (ignoring glue problems unless
/// `shell_is_well_formed`), from 1/100 of `max_stitch_tol_3d`, doubling it while
/// lamina edges remain (the last pass uses `max_stitch_tol_3d` itself).
///
/// # Errors
///
/// Those of [`Stitch::do_stitching`]; [`SolidError::InvalidInput`] past
/// [`MAX_TOL_DOUBLINGS`].
pub fn stitch_into_shell(
    k: &mut Kernel,
    b: &mut Brep,
    shell_is_well_formed: bool,
    max_stitch_tol_3d: f64,
) -> Result<AdvancedStitch> {
    stitch_into_shell_with(k, b, shell_is_well_formed, max_stitch_tol_3d, None)
}

/// [`stitch_into_shell`] whose edits notify through `edits`, as
/// [`stitch_into_solid_with`].
///
/// # Errors
///
/// Those of [`stitch_into_shell`].
pub fn stitch_into_shell_with(
    k: &mut Kernel,
    b: &mut Brep,
    shell_is_well_formed: bool,
    max_stitch_tol_3d: f64,
    mut edits: Option<&mut dyn super::p1::StitchEditContext>,
) -> Result<AdvancedStitch> {
    // init output
    let mut out = AdvancedStitch {
        produces_a_solid: false,
        stitched_edges: 0,
        lamina_edges: 0,
        max_vertex_gap: 0.0,
        max_edge_gap: 0.0,
    };

    // First stitch with tighter tolerances: start with 1/100 and double each time.
    let mut stitch_tol_3d = max_stitch_tol_3d / 100.0;

    let mut callback = DefaultStitchCallback::new();
    let mut stitch = Stitch::new(&mut callback, stitch_tol_3d, true, false);
    stitch.do_region_nesting = false;
    stitch.fast_edge_compare = true;
    stitch.ignore_problems = !shell_is_well_formed;
    stitch.validate_result = false;
    stitch.squeeze_small_edges = true;
    stitch.edits = edits
        .as_mut()
        .map(|e| &mut **e as &mut dyn super::p1::StitchEditContext);

    let mut doublings = 0u32;
    while stitch_tol_3d < max_stitch_tol_3d {
        doublings += 1;
        if doublings > MAX_TOL_DOUBLINGS {
            return Err(SolidError::invalid_input(
                OP,
                "stitch tolerance doubling bound exceeded",
            ));
        }
        if stitch_tol_3d > max_stitch_tol_3d / 2.0 {
            stitch_tol_3d = max_stitch_tol_3d;
        }

        let r = stitch.do_stitching(k, b, None, None, MinGapRequest::default())?;

        if r.max_vertex_gap > out.max_vertex_gap {
            out.max_vertex_gap = r.max_vertex_gap;
        }
        if r.max_edge_gap > out.max_edge_gap {
            out.max_edge_gap = r.max_edge_gap;
        }
        out.stitched_edges += r.stitched_edges;

        if r.lamina_edges == 0 {
            break;
        }

        stitch_tol_3d *= 2.0;
        stitch.set_stitch_tol_3d(stitch_tol_3d);
    }
    Ok(out)
}

/// `SmBrep::FindAndSetInfiniteRegion(pOptShellToTest, eVoidSettingFlag, pOptBrepBBox)`
/// (upstream defaults `NULL`, `SM_VS_INFINITEREGION_SWAP`, `NULL`), on a fresh
/// [`crate::query::brep::BrepQuery`] of the B-rep.
pub fn find_and_set_infinite_region(
    k: &mut Kernel,
    b: &mut Brep,
    shell_to_test: Option<ShellId>,
    void_setting: SetRegionVoidType,
    brep_bbox: Option<&Extent3d>,
) -> Result<()> {
    find_and_set_infinite_region_with_identity(k, b, None, shell_to_test, void_setting, brep_bbox)
}

fn find_and_set_infinite_region_with_identity(
    k: &mut Kernel,
    b: &mut Brep,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
    shell_to_test: Option<ShellId>,
    void_setting: SetRegionVoidType,
    brep_bbox: Option<&Extent3d>,
) -> Result<()> {
    let query = match identity {
        Some(identity) => crate::query::brep::BrepQuery::with_proven_owners(identity, b),
        None => crate::query::brep::BrepQuery::of_brep(b),
    };
    crate::topology::brep::p5::find_and_set_infinite_region(
        k,
        b,
        &query,
        shell_to_test,
        void_setting,
        brep_bbox,
    )
}
