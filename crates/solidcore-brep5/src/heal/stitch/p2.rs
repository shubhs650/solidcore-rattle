// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::stitch::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::heal::stitch::p2::*;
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

/// How often `StitchIntoSolid` / `StitchIntoShell` may double the stitch tolerance
/// (doubling the smallest positive double reaches the largest in about 2100 steps).
pub const MAX_TOL_DOUBLINGS: u32 = 2200;

/// `smos_Max` of two doubles (`a > b ? a : b`).
pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `smos_Min` of two doubles (`a < b ? a : b`).
fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// The tangent of an `Evaluate(t, 1, ..)` result.
pub fn tangent(pv: &[Vec3]) -> Result<Vec3> {
    pv.get(1).copied().ok_or_else(|| {
        defect(
            "the curve's evaluation returned no first derivative, though an evaluation \
             that succeeds returns the point and each derivative asked for",
        )
    })
}

pub fn set_none<T>(list: &mut [Option<T>], i: usize) -> Result<()> {
    *list
        .get_mut(i)
        .ok_or_else(|| SolidError::invalid_input(OP, "index outside the list"))? = None;
    Ok(())
}

pub fn at<T: Copy>(list: &[T], i: usize) -> Result<T> {
    list.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(OP, "index outside the list"))
}

/// (not upstream, #2506) A lamina edge pair the edge gluing is about to glue, seen round
/// the curve they share: more than two lamina edges lie on one curve where several faces
/// end on a common line, such as the side faces of a sweep at a corner its profile passes
/// twice. Upstream glues the first pair that matches in the vertex's edge order, so the
/// input order decided whether the glued edges cross. Each face leaves the line
/// in its own direction (its binormal into the face), so the faces have an order round
/// the line. Gluing two faces with another face between them on both sides makes the
/// glued edge cross the edge the others are glued into: each face's outer side then
/// carries on into the next face's inner side, and the closed shell bounds no region.
/// Gluing faces next to each other round the line never crosses. The order holds only
/// for faces that each meet the line once: a face meeting it twice (a periodic face's
/// seam, or a sliver whose two sides lie within the tolerance) leaves it in two
/// directions, and gluing its two edges closes or collapses that face rather than
/// joining two faces across the line. Where any face there meets it twice, the radial
/// order says nothing about the pairing, and the gluing is upstream's.
pub struct RadialGlue {
    /// The point of the first edge where the pair was compared (its mid point).
    pub point: crate::math::Point3,
    /// The first edge's tangent there.
    pub axis: Vec3,
    /// The stitch tolerance (`Stitch::stitch_tol_3d`), the floor of every pair's gluing
    /// tolerance.
    pub tolerance: f64,
    /// `Stitch::fast_edge_compare`: whether the coincidence test stops at five samples.
    pub fast: bool,
}

impl RadialGlue {
    /// Whether gluing `first` to `second` (each with its curve parameter at
    /// [`Self::point`]) leaves one of the `others` lamina edges on the same curve
    /// between their faces on each side round the curve. Edges in `others` that are not
    /// coincident with `first` ([`Self::coincident`]) are not on it and are left out;
    /// with none left the pair is the only one there and does not cross. Nor does it
    /// when two of the edges on the curve belong to one face (see [`RadialGlue`]).
    pub fn crosses(
        &self,
        k: &mut Kernel,
        b: &mut Brep,
        first: (EdgeId, f64),
        second: (EdgeId, f64),
        others: &[EdgeId],
    ) -> Result<bool> {
        let mut on_curve = Vec::new();
        for &o in others {
            if let Some(t) = self.coincident(k, b, first, o)? {
                on_curve.push((o, t));
            }
        }
        if on_curve.is_empty() {
            return Ok(false);
        }
        let mut faces = Vec::new();
        for e in [first.0, second.0]
            .into_iter()
            .chain(on_curve.iter().map(|&(o, _)| o))
        {
            for f in edge::faces(b, e, None)? {
                if faces.contains(&f) {
                    return Ok(false);
                }
                faces.push(f);
            }
        }
        let axis = self.axis.unitize()?;
        let start = Self::into_face(k, b, first)?.project_to_plane(axis);
        let side = axis.cross(start);
        // the angle round the axis from the first face to a face
        let angle = |k: &mut Kernel, b: &mut Brep, at: (EdgeId, f64)| -> Result<f64> {
            let w = Self::into_face(k, b, at)?.project_to_plane(axis);
            let a = det::atan2(w.dot(side), w.dot(start));
            Ok(if a < 0.0 { a + 2.0 * PI } else { a })
        };
        let to_second = angle(k, b, second)?;
        let (mut inside, mut outside) = (false, false);
        for at in on_curve {
            let a = angle(k, b, at)?;
            inside |= a > 0.0 && a < to_second;
            outside |= a > to_second;
        }
        Ok(inside && outside)
    }

    /// The parameter of `o`'s curve at [`Self::point`] when `o` is coincident with the
    /// first edge `e` (curve parameter `t` there) by the edge gluing's own test, at the
    /// tolerance the gluing takes for `e` and `o` (the larger of [`Self::tolerance`] and
    /// their edges' summed tolerances): its curve passes the point within that tolerance
    /// and, unless both are lines between the same vertices, stays within it over the
    /// whole edge (five samples, then the precise distance unless [`Self::fast`]). A
    /// curve that only touches `e`'s at the point is not on it.
    fn coincident(
        &self,
        k: &mut Kernel,
        b: &Brep,
        (e, t): (EdgeId, f64),
        o: EdgeId,
    ) -> Result<Option<f64>> {
        let tol = smos_max(
            self.tolerance,
            edge::tolerance(b, o)? + edge::tolerance(b, e)?,
        );
        let o_ivl = edge::interval(b, o)?;
        let o_curve = curve_of(b, o)?;
        let dropped = match o_curve.drop_point(
            k,
            &o_ivl,
            self.point,
            None,
            tol,
            Some(o_ivl.mid()),
            SolverOperation::Minimize,
        ) {
            Ok(d) if d.success && d.distance <= tol => d,
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            // no drop point within the tolerance: not on the curve
            Ok(_) | Err(_) => return Ok(None),
        };
        let e_ivl = edge::interval(b, e)?;
        let e_curve = curve_of(b, e)?;
        if e_curve.degree()? == 1
            && e_curve.number_natural_knots(k)? == 4
            && o_curve.degree()? == 1
            && o_curve.number_natural_knots(k)? == 4
        {
            return Ok(Some(dropped.parameter));
        }
        let (mut o_start, mut o_end) = (o_ivl.min(), o_ivl.max());
        let pv = e_curve.evaluate(k, t, 1, true, true)?;
        let pv_o = o_curve.evaluate(k, dropped.parameter, 1, true, true)?;
        if tangent(&pv)?.dot(tangent(&pv_o)?) < 0.0 {
            core::mem::swap(&mut o_start, &mut o_end);
        }
        let samples: &[u64] = if self.fast { &[5] } else { &[5, 0] };
        for &n in samples {
            let d = e_curve
                .curve_max_distance_between(k, &e_ivl, o_curve, o_start, o_end, n, Some(tol))?
                .distance;
            if d > tol {
                return Ok(None);
            }
        }
        Ok(Some(dropped.parameter))
    }

    /// The direction a lamina edge's face leaves the edge at a curve parameter: the
    /// binormal of the edge's first edge use, which points into the face whichever face
    /// use it is in. Not the direction an edge leaves a vertex in
    /// ([`crate::query::edge_turn::leaving`]): this one is across the edge, into its face.
    fn into_face(k: &Kernel, b: &mut Brep, (e, t): (EdgeId, f64)) -> Result<Vec3> {
        let eu = edge::edgeuses(b, e, None, None)?
            .first()
            .copied()
            .ok_or_else(|| deref("lamina edge without edge use"))?;
        Ok(evaluate_binormal(k, b, eu, t, true, &BinormalOptions::default())?.binormal)
    }
}

/// `SmCurve::CalculateBoundingBox(ivl, &box)` of the edge's curve over its interval.
pub fn edge_box(k: &Kernel, b: &Brep, e: EdgeId) -> Result<Extent3d> {
    curve_of(b, e)?
        .calculate_bounding_box(
            k,
            &edge::interval(b, e)?,
            BoundingBoxRequest {
                normal: true,
                ..BoundingBoxRequest::default()
            },
            true,
        )?
        .normal
        .ok_or_else(|| {
            defect(
                "the edge curve's bounding box came back without the axis-aligned box, \
                 though that box is computed whenever it is asked for",
            )
        })
}

/// `SmCurve::ApproximateLength(edge interval, samples)` of the edge's curve.
pub fn edge_length(k: &Kernel, b: &Brep, e: EdgeId, samples: usize) -> Result<f64> {
    Ok(curve_of(b, e)?
        .approximate_length(k, &edge::interval(b, e)?, samples, false)?
        .0)
}

pub fn add_unique<T: PartialEq>(list: &mut Vec<T>, item: T) {
    if !list.contains(&item) {
        list.push(item);
    }
}

/// The result of [`Stitch::stitch_vertex_list`].
#[derive(Debug, Clone, PartialEq)]
pub struct VertexList {
    /// The surviving vertex of each visited set (`rSurvivingVerts`).
    pub surviving: Vec<VertexId>,
    /// The deleted vertex of each glued pair (`rDeletedVerts`; stale ids).
    pub deleted: Vec<VertexId>,
    /// The squeezed-out edges (`rDeletedEdges`; stale ids).
    pub deleted_edges: Vec<EdgeId>,
    /// Largest gap between paired vertices (`rdMaxVertexGap`).
    pub max_vertex_gap: f64,
    /// Smallest gap between unpaired vertices (`rdMinUnstitchedVertGap`).
    pub min_unstitched_vert_gap: f64,
}

/// The result of [`Stitch::split_edges_with_vertices`].
#[derive(Debug, Clone, PartialEq)]
pub struct SplitEdges {
    /// The vertices that split an edge, once per split (`rProcessedVerts`).
    pub processed: Vec<VertexId>,
    /// The edges that were split (`rSplitEdges`).
    pub split: Vec<EdgeId>,
    /// The edges the splits created (`rNewEdges`).
    pub new_edges: Vec<EdgeId>,
    /// Largest vertex-to-edge gap of a split (`rdMaxVertexGap`).
    pub max_vertex_gap: f64,
    /// Smallest gap of a vertex too far from an edge (`rdMinUnstitchedVertGap`).
    pub min_unstitched_vert_gap: f64,
}

/// Not upstream: whether an edge of the body runs from `v`, or from a vertex standing on it,
/// to `other` or a vertex standing on it, the edge as long as its own tolerance or longer; or two edges
/// meeting at a vertex between the two, at least one of them that long (#32548).
/// Between them is no farther from either than they are from each other. `gap` is the
/// distance from `v` to `other`, and `near` the vertices the stitch found within its tolerance
/// of `v` with their distances from it; a vertex stands on `v` (on `other`) within a quarter of
/// `gap`. A stitch keeping edge ends ([`Stitch::keep_edge_ends`], the offset executive's) asks
/// it of a pair within the two vertices' tolerances added and not within its own tolerance,
/// when it does not squeeze small edges: glued, `v` and `other` would close that edge up to
/// nothing, though nothing but their own tolerances puts them together, and the edge says they
/// are its two ends. Each is glued to the vertices standing on it on its own turn; a pair
/// within the stitch's own tolerance is glued as asked. Glued together, four sides
/// drafted until the top face is two tolerances wide had a corner across the face glued to the
/// one on this side, the face's short edges joining their copies as long as the tolerances
/// added, to rounding (a top face 0.00002 wide). A square top's opposite corners are two edges
/// apart: with its sides past the tolerance and its diagonal within the two corners' added,
/// they were glued and the sides left open. Where one of the two edges is within its
/// tolerance, its ends are one vertex and the other edge still parts that one from the third
/// corner. An edge as long as its tolerance, to rounding ([`within_contact_tol`]), counts as
/// longer: the offset has already dropped a face whose sides are under it, and one that came
/// this far has four sides that rounding alone would read differently.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn edge_joins(
    b: &Brep,
    v: VertexId,
    other: VertexId,
    gap: f64,
    near: &[(usize, VertexId, f64)],
) -> Result<bool> {
    let stands = gap / 4.0;
    let there = vertex::point(b, other)?;
    let ends = std::iter::once(v).chain(
        near.iter()
            .filter(|&&(_, u, d)| u != other && d < stands)
            .map(|&(_, u, _)| u),
    );
    for a in ends {
        let here = vertex::point(b, a)?;
        let size = here.max_dimension().max(there.max_dimension());
        for e in vertex::edges(b, a, None)? {
            let Some(c) = edge::other_vertex(b, e, Some(a))? else {
                continue;
            };
            if c == a {
                continue;
            }
            let p = vertex::point(b, c)?;
            let step = here.distance(p);
            let parts = within_contact_tol(edge::tolerance(b, e)?, step, size);
            if p.distance(there) < stands {
                if parts {
                    return Ok(true);
                }
                continue;
            }
            // the second edge of two, from a vertex between `v` and `other`
            if !within_contact_tol(step, gap, size) {
                continue;
            }
            for next in vertex::edges(b, c, None)? {
                let Some(d) = edge::other_vertex(b, next, Some(c))? else {
                    continue;
                };
                if next == e || d == c {
                    continue;
                }
                let q = vertex::point(b, d)?;
                let step = p.distance(q);
                if q.distance(there) < stands
                    && within_contact_tol(step, gap, size)
                    && (parts || within_contact_tol(edge::tolerance(b, next)?, step, size))
                {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}

impl Stitch<'_> {

    /// Not upstream: the infinite region of a B-rep that is the one closed solid whose
    /// maker named a face use on its outside ([`Stitch::outside`]), read off that face use
    /// instead of found by a ray. It is the region of the face use's shell where:
    /// - every shell of the B-rep is a closed face-use shell (the caller has seen two
    ///   regions and no lamina edge): one closed shell, whose two sides bound the two
    ///   regions, the inside bounded and the outside the infinite one;
    /// - the face use is still in the B-rep, in one of the two regions;
    /// - that region is already the infinite one: the glue that closed the shell made it so
    ///   from the same face use ([`InfiniteHalf::Of`]), and nothing since has moved it.
    ///
    /// `None` otherwise, and the stitch's end searches as upstream's does.
    pub fn known_outside_region(&self, b: &Brep) -> Result<Option<RegionId>> {
        let Some(outside) = self.outside else {
            return Ok(None);
        };
        if !every_shell_closed(b)? {
            return Ok(None);
        }
        let region = b
            .faceuse(outside)
            .ok()
            .and_then(|faceuse| faceuse.shell)
            .and_then(|shell| b.shell(shell).ok())
            .and_then(|shell| shell.region);
        let Some(region) = region else {
            return Ok(None);
        };
        let regions = bp1::regions(b, None)?;
        Ok(
            (regions.len() == 2
                && regions.contains(&region)
                && b.infinite_region() == Some(region))
            .then_some(region),
        )
    }

    /// `StitchVertexPairs` (one-list overload): glues (or, with
    /// [`Stitch::squeeze_small_edges`], squeezes) each vertex of `list` to the later
    /// ones within `max(stitch tol, summed vertex tolerances)` along the unit `(1,2,3)`
    /// direction, as `DoStitching` does; when making a manifold solid only lamina pairs
    /// and pairs with a wire vertex. Glued entries become `None`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `list` holds no vertex with a B-rep; those of the callback and
    /// the gluing (`SER`).
    pub fn stitch_vertex_list(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        list: &mut [Option<VertexId>],
    ) -> Result<VertexList> {
        // Init outputs.
        let mut out = VertexList {
            surviving: Vec::new(),
            deleted: Vec::new(),
            deleted_edges: Vec::new(),
            max_vertex_gap: 0.0,
            min_unstitched_vert_gap: BIG_DOUBLE,
        };
        let tol_3d = self.stitch_tol_3d();

        let n = list.len();
        if n < 1 {
            return Ok(out);
        }

        // Get Brep pointer from the first non-null entry.
        let mut has_brep = false;
        if let Some(&v) = list.iter().flatten().next() {
            has_brep = vertex::brep(b, v)?.is_some();
        }
        if !has_brep {
            return Err(SolidError::heal(OP, HealFailure::NotInBrep)); // we'll flag this as an error.
        }

        // Sort on (1,2,3), unitized so that parameter differences are 3d distances.
        // (upstream ignores Unitize's status here)
        let s_vec =
            ignored(Vec3::new(1.0, 2.0, 3.0).unitize())?.unwrap_or(Vec3::new(1.0, 2.0, 3.0));

        // Precompute lamina flag (read by nothing) and sort value; the min/max
        // parameters upstream keeps for boxing are never read either.
        let mut sort_param: Vec<f64> = Vec::new();
        for v in list.iter() {
            let Some(v) = *v else {
                sort_param.push(0.0);
                continue;
            };
            vertex::is_lamina_vertex(b, v)?;
            sort_param.push(s_vec.dot(vertex::point(b, v)?));
        }

        // Now sort the list by projection param.
        let sorted = sort_by_param(
            n,
            |ii| list.get(ii).copied().flatten().is_none(),
            &sort_param,
        )?;

        let mut coin_vertices: Vec<VertexId> = Vec::new();
        for ii in 0..sorted.len() {
            let s_ii = at(&sorted, ii)?;
            // skip vertices already processed
            let Some(mut v) = at(list, s_ii)? else {
                continue;
            };
            let v_param = at(&sort_param, s_ii)?;

            // load sCoinVertices with all vertices coincident with pV
            coin_vertices.clear();
            let mut near: Vec<(usize, VertexId, f64)> = Vec::new();
            for jj in ii + 1..sorted.len() {
                let s_jj = at(&sorted, jj)?;
                let Some(test_v) = at(list, s_jj)? else {
                    continue;
                };
                let tv_param = at(&sort_param, s_jj)?;

                let test_tol = smos_max(
                    tol_3d,
                    vertex::tolerance(b, test_v)? + vertex::tolerance(b, v)?,
                );

                // done looking when pTestV is too far along the vector; since the
                // params are projected to (1,2,3), need 3x tol to ensure no coincidence
                if tv_param - v_param > test_tol * 3.0 {
                    break;
                }

                let dist = vertex::point(b, v)?.distance(vertex::point(b, test_v)?);

                // when vertices are within tolerance
                if dist < test_tol {
                    near.push((s_jj, test_v, dist));
                } else if dist < out.min_unstitched_vert_gap {
                    out.min_unstitched_vert_gap = dist;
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
                    if dist < out.min_unstitched_vert_gap {
                        out.min_unstitched_vert_gap = dist;
                    }
                    continue;
                }
                coin_vertices.push(test_v);
                set_none(list, s_jj)?;
                if dist > out.max_vertex_gap {
                    out.max_vertex_gap = dist;
                }
            }

            // Now glue (or squeeze) every vertex that is coincident with pV.
            for jj in 0..coin_vertices.len() {
                let cv = at(&coin_vertices, jj)?;

                if v == cv {
                    set_none(list, s_ii)?;
                    continue;
                }

                // when m_bMakingManifoldSolid - only glue pairs of Lamina vertices or
                // wire vertices; else glue all pairs of coincident vertices
                if self.making_manifold_solid
                    && !((vertex::is_lamina_vertex(b, v)? && vertex::is_lamina_vertex(b, cv)?)
                        || (vertex::is_wire_vertex(b, v)? || vertex::is_wire_vertex(b, cv)?))
                {
                    continue;
                }

                // select the vertex to keep
                let dist_to_v = vertex::point(b, v)?.distance(vertex::point(b, cv)?);
                let choice = self.callback().select_topology_to_keep(
                    k,
                    b,
                    EntityRef::Vertex(v),
                    EntityRef::Vertex(cv),
                    dist_to_v,
                )?;

                // skip vertices farther apart than allowed stitching tolerance + vertex
                // tolerances
                let this_tol =
                    smos_max(tol_3d, vertex::tolerance(b, v)? + vertex::tolerance(b, cv)?);
                if choice.max_distance > this_tol {
                    if dist_to_v < out.min_unstitched_vert_gap {
                        out.min_unstitched_vert_gap = dist_to_v;
                    }
                    continue; // Don't stitch it if distance gets too big.
                }

                let (do_glue, do_squeeze, squeeze_edge) = glue_or_squeeze(k, b, v, cv, dist_to_v)?;

                // skip squeezing vertices when m_bSqueezeSmallEdges is set to FALSE
                if do_squeeze && !self.squeeze_small_edges {
                    continue;
                }

                // squeeze or glue vertices together (make pV the retained vertex)
                if choice.keep_first {
                    if do_squeeze {
                        self.edit_squeeze_edge(k, b, squeeze_edge, v)?;
                    } else if do_glue {
                        self.edit_glue_vertices(k, b, v, cv, None)?;
                    }
                    out.deleted.push(cv);
                } else {
                    if do_squeeze {
                        self.edit_squeeze_edge(k, b, squeeze_edge, cv)?;
                    } else if do_glue {
                        self.edit_glue_vertices(k, b, cv, v, None)?;
                    }
                    out.deleted.push(v);
                    v = cv;
                }

                // update output (the first short edge is reported even when a second
                // one cancelled the squeeze)
                if let Some(se) = squeeze_edge {
                    out.deleted_edges.push(se);
                }
                set_none(list, s_ii)?;
            }

            out.surviving.push(v);
        }
        Ok(out)
    }

    /// `SplitEdgesWithVertices`: splits each edge of `edges` that passes within
    /// `max(stitch tol, vertex + edge tolerance)` of a vertex of `verts` in its
    /// interior, moves the vertex to the midpoint of itself and the split vertex and
    /// glues the two, raising the vertex's and edges' tolerances to the gap. New edges
    /// are appended to `edges` (and tested by the later vertices); vertices that split
    /// an edge become `None`. Making a manifold solid only uses lamina or wire vertices
    /// and edges.
    ///
    /// # Errors
    ///
    /// Those of [`super::p1::test_and_split_edge`] unless [`Stitch::ignore_problems`];
    /// [`SolidError::InvalidInput`] past the per-vertex split bound.
    pub fn split_edges_with_vertices(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        verts: &mut [Option<VertexId>],
        edges: &mut Vec<Option<EdgeId>>,
    ) -> Result<SplitEdges> {
        // Init outputs.
        let mut out = SplitEdges {
            processed: Vec::new(),
            split: Vec::new(),
            new_edges: Vec::new(),
            max_vertex_gap: 0.0,
            min_unstitched_vert_gap: BIG_DOUBLE,
        };
        let tol_3d = self.stitch_tol_3d();

        let n_verts = verts.len();
        if n_verts < 1 {
            return Ok(out);
        }
        if edges.is_empty() {
            return Ok(out);
        }

        // For each vertex in the list, look for close edges.
        for ii in 0..n_verts {
            let Some(v) = at(verts, ii)? else {
                continue;
            };

            // Do not do Manifold vertices if indicated. We do allow Wire vertices though.
            if self.making_manifold_solid
                && !vertex::is_lamina_vertex(b, v)?
                && !vertex::is_wire_vertex(b, v)?
            {
                continue;
            }

            let pv_point = vertex::point(b, v)?;
            // (upstream builds a box around the vertex that nothing reads)

            let split_bound = edges.len();
            let mut splits = 0usize;
            let mut jj = 0usize;
            while jj < edges.len() {
                let Some(e) = at(edges, jj)? else {
                    jj += 1;
                    continue;
                };
                jj += 1;

                // Again, do only Lamina edges if indicated.
                if self.making_manifold_solid && !edge::is_lamina(b, e)? && !edge::is_wire(b, e)? {
                    continue;
                }

                let this_tol = smos_max(tol_3d, vertex::tolerance(b, v)? + edge::tolerance(b, e)?);

                let split = match self.edit_test_and_split_edge(k, b, e, pv_point, this_tol) {
                    Ok(s) => s,
                    Err(err) if err.is_unported_or_cancelled() => return Err(err),
                    Err(_) if self.ignore_problems => continue,
                    Err(err) => return Err(err),
                };
                let dist_to_edge = split.dist_to_edge;

                // when split created a new vertex
                if let Some(new_v) = split.new_vertex {
                    splits += 1;
                    if splits > split_bound {
                        return Err(SolidError::invalid_input(OP, "edge split bound exceeded"));
                    }

                    // Glue the new vertex to pV, and switch lists.
                    if vertex::brep(b, v)?.is_none() {
                        if self.ignore_problems {
                            continue;
                        }
                        // upstream SER(SM_SUCCESS) falls through to a null B-rep
                        return Err(deref("vertex without B-rep"));
                    }

                    // First set the position of the surviving vertex to the midpoint
                    // of the two, to keep tolerances from growing excessively — unless
                    // exactly one sits on a closed face's singular pole, in which case
                    // keep the pole position so gluing does not expose an unedged seam stub.
                    let p_v = vertex::point(b, v)?;
                    let p_new = vertex::point(b, new_v)?;
                    let v_pole = !vertex::poles_at(k, b, v, p_v)?.is_empty();
                    let new_pole = !vertex::poles_at(k, b, new_v, p_new)?.is_empty();
                    if new_pole && !v_pole {
                        self.edit_set_point(k, b, v, p_new)?;
                    } else if !v_pole || new_pole {
                        let mid = (p_v + p_new) * 0.5;
                        self.edit_set_point(k, b, v, mid)?;
                    }

                    // (status not checked upstream; passed on here, WR-658)
                    self.edit_glue_vertices(k, b, v, new_v, None)?;
                    out.processed.push(v);
                    set_none(verts, ii)?;

                    // Set max distance.
                    out.max_vertex_gap = smos_max(out.max_vertex_gap, dist_to_edge);

                    // (statuses not checked upstream; passed on here, WR-658)
                    update_object_tolerance(
                        k,
                        b,
                        Some(TopologyToUpdate::Vertex(v)),
                        dist_to_edge,
                        0.0,
                        v_pole != new_pole,
                    )?;
                    update_object_tolerance(
                        k,
                        b,
                        Some(TopologyToUpdate::Edge(e)),
                        dist_to_edge,
                        0.0,
                        false,
                    )?;
                } else if split.reason == SplitReason::FarFromGeom {
                    // Set min distance, if it didn't split due to being too far away
                    // (as opposed to being at a vertex).
                    out.min_unstitched_vert_gap =
                        smos_min(out.min_unstitched_vert_gap, dist_to_edge);
                }

                // Add the split edge and the new edge to the output lists.
                if let Some(new_e) = split.new_edge {
                    out.split.push(e);
                    out.new_edges.push(new_e);

                    let e_tol = edge::tolerance(b, e)?;
                    update_object_tolerance(
                        k,
                        b,
                        Some(TopologyToUpdate::Edge(new_e)),
                        dist_to_edge,
                        e_tol,
                        false,
                    )?;

                    // Also add to main Edges list: might still need processing here.
                    edges.push(Some(new_e));
                }
            }
        }
        Ok(out)
    }
}

/// The squeeze/glue decision of `DoStitching` and `StitchVertexPairs` for two
/// coincident vertices `dist` apart: glue unless they share a short (shorter than
/// `2 * dist`) edge; squeeze that edge when it is the only short one and lamina or
/// wire; neither when it is manifold or a second short edge exists. Returns
/// `(glue, squeeze, first short lamina/wire edge)`.
pub fn glue_or_squeeze(
    k: &Kernel,
    b: &Brep,
    v: VertexId,
    other: VertexId,
    dist: f64,
) -> Result<(bool, bool, Option<EdgeId>)> {
    let mut do_glue = true;
    let mut do_squeeze = false;
    let mut squeeze_edge = None;

    // for every common edge between the vertices
    for e in vertex::common_edges(b, v, Some(other), None)? {
        let edge_length = edge_length(k, b, e, 10)?;

        // if edge is short
        if edge_length < 2.0 * dist {
            // A second short edge connecting the two vertices: don't squeeze or glue.
            if do_squeeze {
                do_squeeze = false;
                do_glue = false;
                break;
            }

            // squeeze lamina and wire edges - don't squeeze manifold edges
            if edge::is_lamina(b, e)? || edge::is_wire(b, e)? {
                do_squeeze = true;
                do_glue = false;
                squeeze_edge = Some(e);
            } else {
                do_squeeze = false;
                do_glue = false;
            }
        }
    }
    Ok((do_glue, do_squeeze, squeeze_edge))
}

// ---- unported callees ----------------------------------------------------------------

/// `SmBrep::DeleteFace(face, bDeleteEdgesVertices, bDoRegionNesting,
/// pOptDeletedEdgesVertices, pOptRegionToKeep)` ([`crate::topology::brep::p3::delete_face`];
/// upstream defaults `FALSE`, `TRUE`, `NULL`, `NULL`), notifying through the kernel
/// context's callbacks ([`crate::topology::brep::p3::with_kernel_callbacks`], as
/// `super::p1::squeeze_edge_to`). `deleted_edges_vertices` is reset first, as upstream,
/// and gets the deleted edges and vertices when the deletion succeeds.
pub(super) fn delete_face(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    delete_edges_vertices: bool,
    do_region_nesting: bool,
    deleted_edges_vertices: Option<&mut Vec<EntityRef>>,
    region_to_keep: Option<RegionId>,
) -> Result<()> {
    use crate::topology::brep::p3 as brep_p3;
    let options = brep_p3::DeleteFaceOptions {
        delete_edges_vertices,
        do_region_nesting,
        region_to_keep,
    };
    let mut out = deleted_edges_vertices;
    if let Some(out) = out.as_deref_mut() {
        out.clear();
    }
    let deleted = brep_p3::with_kernel_callbacks(k, b, |k, b, env| {
        let mut marks = crate::topology::topology_traverser::Marks::default();
        brep_p3::delete_face(k, b, env, &mut marks, f, options)
    })?;
    if let Some(out) = out {
        *out = deleted;
    }
    Ok(())
}

/// Not upstream: the UV trims of the seam edges of `b` (an edge two of whose edge uses,
/// one of each mated pair, lie on one face), each made where it is missing, as the ray
/// search for the infinite region makes them when it asks each edge whether it is a seam
/// (`SmEdge::IsSeam`, which evaluates both uses' trims). A stitch, or the maker of a whole
/// sphere or torus, that takes its infinite region from a known outside face use fires no
/// such search, and its seams keep the trims it would have left: a Boolean takes an
/// operand face's exact trims over whole (tangency-labs/solidcore#488), and a seam check
/// reads them. A trim that cannot be made stays missing, as the search's own failure
/// leaves it.
pub fn seam_trims(k: &mut Kernel, b: &mut Brep) -> Result<()> {
    for e in bp1::edges(b, None)? {
        // (every other edge use, one of each mated pair, as `IsSeam` counts them)
        let uses: Vec<_> = edge::edgeuses(b, e, None, None)?
            .into_iter()
            .step_by(2)
            .collect();
        let mut faces = Vec::new();
        for &eu in &uses {
            faces.push(crate::topology::edgeuse::p1::face(b, eu)?);
        }
        for (i, &eu) in uses.iter().enumerate() {
            let face = faces.get(i).copied().flatten();
            let seam = face.is_some()
                && faces
                    .iter()
                    .enumerate()
                    .any(|(j, other)| j != i && *other == face);
            if !seam {
                continue;
            }
            let made = crate::topology::edgeuse::p3::get_or_create_uv_trim_curve(
                k, b, eu, false, false, true,
            );
            match made {
                Ok(fetch) => match fetch.status {
                    Err(e) if !e.is_failed_routine() => return Err(e),
                    _ => {}
                },
                Err(e) if !e.is_failed_routine() => return Err(e),
                Err(_) => {}
            }
        }
    }
    Ok(())
}

/// `SmFace::IsLamina` (unit `topology.face_p3`).
pub fn face_is_lamina(b: &Brep, f: FaceId) -> Result<bool> {
    crate::topology::face::p3::is_lamina(b, f)
}

/// `SmFace::IsDegenerate(bSkipQuickCheck, pOptZoneTol3d)` (unit `topology.face_p3`;
/// upstream defaults `FALSE`, `NULL`).
pub fn face_is_degenerate(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    skip_quick_check: bool,
    zone_tol_3d: Option<f64>,
) -> Result<bool> {
    crate::topology::face::p3::is_degenerate(k, b, f, skip_quick_check, zone_tol_3d)
}

/// `SmFace::Notify(eNotifyOperation, pData1, pData2, pData3)` (unit
/// `topology.face_p3`) with `pData2 = SM_NO_GET_BREP(pF)` (null), the only form used
/// here.
pub(super) fn face_notify(
    b: &mut Brep,
    f: FaceId,
    operation: NotifyOperation,
    data1: Option<EntityRef>,
    data3: Option<EntityRef>,
) -> Result<()> {
    crate::topology::loopuse::face_notify_data(b, f, operation, [data1, None, data3])
}
