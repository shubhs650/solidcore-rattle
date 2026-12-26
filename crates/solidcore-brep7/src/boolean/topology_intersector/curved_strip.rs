// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Not upstream (tangency-labs/solidcraft#18166, generalising #15718's
//! [`super::coincident_strip`] to a curved face): a surface/surface curve of a face pair
//! that runs, inside a face A, from an end of an edge E of A to A's boundary next to E's
//! other end, over a strip of A that lies within the intersection tolerance of the other
//! face's surface B, is no event: the pair's intersection there is E, which already lies
//! on B, and the curve is dropped from the pair before any edge or vertex definition is
//! made of it ([`drop_strip_crossings`]).
//!
//! A face A that leaves B tangentially along E (a rolling-ball blend leaving the cone it
//! rolls on, whose neighbour across E is B's coincident piece) lies within the tolerance
//! of B over a strip beside E. The surface/surface intersection of A and B is then fixed
//! only to that strip: the marching finds a curve C anywhere in it, from E's end X to the
//! point where it crosses A's boundary edge N next to E's other end V. C cuts a strip off
//! A that is within the tolerance of B (so of A's coincident neighbour) everywhere, and
//! leaves C's end on N and V as two vertices farther apart than any tolerance, which the
//! later merge cannot relate (`make_faceuse`: "the related vertex is not an end of the
//! edge use"). Within the tolerance, E and C are one intersection: E is kept (it is
//! imprinted on B by the coincident pair of B and A's neighbour), C is dropped, and C's
//! end is never made a vertex, so it and V need not be related.
//!
//! C may also run within the tolerance of E from X before it leaves E: its classification
//! on A then reads that stretch as on E and starts C's interval inside A at the point P
//! on E where C leaves it (an end classified on E, not at X). The strip is then the one
//! beside E's piece from P to V, and the same certificate decides it with that piece of
//! E's trim in place of the whole trim. Only C's interval inside A, from P, is dropped;
//! C's stretch along E stays, so P stays an end on E, a kept edge it lies on within the
//! tolerance (no event left far from anything it must be related to, unlike C's end on
//! N, which the event check on N guards).
//!
//! C may also touch A's boundary within the tolerance on its way, at a point J inside the
//! side edge N0 or N: its classification on A then splits it there into two intervals in
//! A, neither of which runs from E's side to the far side, so neither bounds a strip by
//! itself (MEASURED on a G2 round's join at the boss's foot: C leaves N0, dips 4.9e-4 into
//! the band and comes back to N0 within the tolerance after 3.3e-3, then runs 24 mm down
//! the band to N). A run of consecutive intervals of C in A, each running inside A and each
//! meeting the next at one parameter of C where both ends are classified on one edge of A,
//! is then decided as the one interval from the first's start to the last's end (at most
//! [`MAX_RUN`] intervals; each interval alone is tried first, so a strip one interval bounds
//! is decided as before). The certificate below holds for it unchanged: C's UV curve over
//! the run's whole range is one continuous piece of the boundary (one UV curve over one
//! parameter range, boxed and tied to C by the gap over that range), so the boundary is
//! still one closed curve. It touches itself where C meets a side piece at J, which cuts it
//! into lobes: the slab enclosure bounds every point the closed curve encloses, in any
//! lobe (a vertical line through such a point meets the curve on both sides of it), so the
//! proof needs no simple curve. Dropping the run also removes J as an event of the pair,
//! which is safe on the same terms as C's end on N: each junction must lie, at both its
//! parameters, inside the piece of N0 or N that the event check reads, which then finds no
//! interval of the intersection ending there other than the run's own (PROVEN by the
//! checks: a junction on any other edge, or outside its piece, refuses the run).
//!
//! The decision is a certificate over A's strip, not a sample. A's surface `S` is its net
//! (a B-spline face's own surface, or a blend's or sweep's certified net) plus the net's
//! certified distance from its definition, `ε` (0 for a plain B-spline face). The strip is
//! the region of A's parameter plane bounded by E's trim on A, C's UV curve on A over the
//! curve's interval, and the piece of N's trim on A between V and C's end. E's trim and
//! N's are A's own boundary (a face is the region its trims bound), so that region is A's
//! strip beside E whatever the edges' 3D curves are. Two of the pieces are also tied to
//! their 3D curves at the same parameters by [`curve_uv_gap_bound`] (`sup |C(t) −
//! S(W(t))|` enclosed over the whole piece in rounded interval arithmetic, plus `ε`):
//! C's UV curve within the tolerance of C (PROVEN: the curve dropped is the one whose UV
//! image bounds the strip), and N's trim over the piece within the tolerance plus N's
//! tolerance of N's curve (PROVEN: the piece the event check below reads in N's 3D
//! parameters is the strip's side). E needs no such tie and has none: its trim is checked
//! only at its ends against E's vertices (MEASURED on the #18166 join: E's trim lies a
//! certified 3.77e-5 from E's curve, over E's 1e-5 tolerance, a defect of that B-rep the
//! certificate does not rest on). E's trim is assumed to share E's parameter interval:
//! it is cut over that interval, and its two ends are the ones checked against E's
//! vertices, so a trim parametrised otherwise is refused in practice by those checks (the
//! same assumption as for N's trim over N's piece). Each piece is cut into equal
//! parameter pieces, and each of those lies in the box of its certified hull points (`Curve::piece_hull_points`, their coordinates' errors added); where two
//! pieces meet, the segment closing the gap between their ends lies in the box of their
//! end boxes. So the closed boundary lies in the union of those boxes. The span of the
//! boxes in u is cut into equal slabs: a vertical line through the strip meets it between
//! points of its boundary on that line, each in a box meeting the slab, so the strip over
//! a slab lies in the slab times the span in v of the boxes meeting it. Every box must lie
//! in the net's domain (within the extraction's snapping), so no piece of the boundary
//! runs past a seam. A's surface over that box is the restriction of its net: the net's
//! sub-patch over the box (extracted by knot insertion and checked to cover it) is
//! enclosed against B's implicit equation by `implicit::off_surface_bound` (the Bernstein
//! coefficients of the equation, their rounding and the extraction's counted, turned into
//! a distance by the cone's least radius over the patch). When the largest of those bounds
//! plus `ε` is within the tolerance, every point of the strip is within the tolerance of
//! B's surface (PROVEN for the surface, given that the strip is what the three pieces
//! bound).
//!
//! The region is the strip's, not its complement (PROVEN by the checks that refuse
//! otherwise): V's end of N is found by vertex identity, and an N that starts and ends at
//! V is refused ([`end_at`]); the two UV points where two pieces meet (one 3D point) must
//! be less than half the net's domain apart in each direction, so a junction across a
//! periodic seam (where they are a period apart) is refused ([`junction`]); and every box
//! lies in the net's domain. In the parameter plane the three pieces and the junction
//! segments are then one closed curve in the domain, which bounds one region.
//!
//! The drop removes C's end P on N as an event. It is refused while any other interval of
//! any face pair in the intersection ends on N inside the certified piece of N, or at N's
//! end away from V when the piece reaches it ([`event_in_piece`]): such an event would be
//! left on N with nothing from A to relate it to (the class of failure this rule fixes).
//!
//! What is ARGUED, not proven: that the strip lies over B's face, not only its surface: E
//! and C both lie on B's face (E imprinted by the coincident pair, C classified inside
//! it).
//!
//! A crossing past the tolerance is not dropped: where A's points between E and C reach
//! farther from B than the tolerance (A passes to B's other side there, or leaves B before
//! C), the bound exceeds it and the curve stays (the unit test
//! `a_strip_off_b_keeps_its_curve`). A that changes sides of B along C but stays within
//! the tolerance of B between E and C is dropped: at that tolerance A meets B along E and
//! the strip, the case of a face that leaves B tangentially at C, and A past C is off B
//! either way.
//!
//! Nothing is made on the B-rep while deciding: the trims used must already exist (the
//! curve's classification against A makes them), so a refused candidate leaves the
//! B-rep as upstream's path finds it.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`drop_strip_crossings`] (super) | none (own design) |
//!
//! Deviations: not upstream at all; always on. B is a plane or a cone (a cylinder
//! included), A a B-spline face (with or without a kept definition) or a procedural
//! blend; every other pair is intersected as upstream does. No recursion.
pub(crate) use ::solidcore_brep5::boolean::topology_intersector::curved_strip::*;
use crate::methods::*;

use crate::curve::curve::p2::Curve;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::solution_array::SolutionObject;
use crate::intersect::curve_class::p1::CurveInterval;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::nurbs_crv::{is_clamped, nonempty_spans};
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::nurbs::srf_tool::p1::{extract_patch, snap as patch_snap};
use crate::query::curve_surface_gap::curve_uv_gap_bound;
use crate::surface::implicit::{off_surface_bound, AnalyticSupport, Implicit};
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;
use crate::topology::brep::p1::uv_copy_3d;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, VertexId};
use crate::EntityRef;

use super::coincident_strip::FacePairIntersection;
use super::p2::IntersectorBrepP2;

/// Drops from each face pair that is not coincident every curve interval, or run of
/// intervals of one curve joined on an edge of the first face, that runs over a strip of
/// one face within `tol` of the other face's surface, beside an edge of the first face that
/// the coincident pair of its neighbour and the other face imprints (module docs). The
/// intervals are removed from both faces' classifications.
///
/// Returns the number of intervals dropped.
///
/// # Errors
///
/// Those of the curve and surface evaluations, the topology walks and the enclosure;
/// cancellation.
pub fn drop_strip_crossings<O: ClassObject + SolutionObject + Ord + 'static>(
    k: &Kernel,
    brep: &impl IntersectorBrepP2<O>,
    intersections: &mut [FacePairIntersection<O>],
    tol: f64,
) -> Result<usize> {
    let coincident: Vec<(O, O)> = intersections
        .iter()
        .filter(|x| x.2)
        .map(|x| (x.0, x.1))
        .collect();
    if coincident.is_empty() {
        return Ok(0);
    }
    // (decided over the intersection as it stands, then removed: the event check reads
    // every pair)
    // (pair, curve, and the first and last interval of each run dropped)
    let mut dropped: Vec<[usize; 4]> = Vec::new();
    for (pi, (f1, f2, are_coincident, fi, _)) in intersections.iter().enumerate() {
        if *are_coincident {
            continue;
        }
        k.check_cancelled(OP)?;
        for (ci, (c1, c2)) in fi.cc1.iter().zip(&fi.cc2).enumerate() {
            let Some(curve_h) = c1.curve() else {
                continue;
            };
            // the curve's UV curves on the two faces: the surface/surface curve lists
            // hold them beside the 3D curve
            let [cc_3d, cc_uv1, cc_uv2] = &fi.cc_curves;
            let at = cc_3d.iter().position(|&h| Some(h) == c1.curve());
            let uv_on = |list: &[O]| at.and_then(|j| list.get(j).copied());
            let size = c1.size().min(c2.size());
            let mut ll = 0;
            while ll < size {
                // A is the face the curve runs inside; B the other
                let sides = [(*f2, *f1, c2, uv_on(cc_uv2)), (*f1, *f2, c1, uv_on(cc_uv1))];
                let mut last = None;
                // (each side's interval alone first, then the runs)
                for ((fa, fb, ca, uv), runs) in [false, true]
                    .into_iter()
                    .flat_map(|runs| sides.into_iter().map(move |side| (side, runs)))
                {
                    let (Some(curve), Some(uv)) = (
                        ClassGeometry::curve(brep, curve_h),
                        uv.and_then(|c| ClassGeometry::curve(brep, c)),
                    ) else {
                        continue;
                    };
                    // the interval at `ll` alone, then the runs from it of the curve's
                    // stretches inside A that meet at a point on an edge of A (module docs)
                    let mut run = *ca.at(ll)?;
                    let mut junctions = Vec::new();
                    let mut lm = ll;
                    loop {
                        k.check_cancelled(OP)?;
                        if shape_fits(&run) && (lm > ll) == runs {
                            let strip = Strip {
                                fa,
                                fb,
                                interval: &run,
                                curve,
                                uv,
                                coincident: &coincident,
                                all: intersections,
                                own: [pi, ci, ll, lm],
                                junctions: &junctions,
                                tol,
                            };
                            if strip.certified(k, brep)? {
                                last = Some(lm);
                                break;
                            }
                        }
                        if !runs || lm + 1 >= size || lm + 1 - ll >= MAX_RUN {
                            break;
                        }
                        let next = ca.at(lm + 1)?;
                        let Some(j) = run_junction(&run, next) else {
                            break;
                        };
                        junctions.push(j);
                        run.interval =
                            Extent1d::from_min_max(run.interval.min(), next.interval.max());
                        run.end = next.end;
                        lm += 1;
                    }
                    if last.is_some() {
                        break;
                    }
                }
                match last {
                    Some(lm) => {
                        dropped.push([pi, ci, ll, lm]);
                        ll = lm + 1;
                    }
                    None => ll += 1,
                }
            }
        }
    }
    let mut count = 0;
    for &[pi, ci, ll, lm] in dropped.iter().rev() {
        let Some((_, _, _, fi, _)) = intersections.get_mut(pi) else {
            continue;
        };
        for l in (ll..=lm).rev() {
            if let Some(c) = fi.cc1.get_mut(ci) {
                c.remove_at(l)?;
            }
            if let Some(c) = fi.cc2.get_mut(ci) {
                c.remove_at(l)?;
            }
            count += 1;
        }
    }
    Ok(count)
}

/// Test-only seam ([`crate::kernel::StripProbe`]): makes each run the kernel's probe asks
/// for on a copy of the operation's real intersection list `intersections` at the drop's
/// call, and records the number of intervals each drops.
///
/// # Errors
///
/// Those of [`drop_strip_crossings`].
#[cfg(feature = "test-support")]
pub(super) fn probe<O: ClassObject + SolutionObject + Ord + 'static>(
    k: &Kernel,
    brep: &impl IntersectorBrepP2<O>,
    intersections: &[FacePairIntersection<O>],
) -> Result<()> {
    let runs = match k.strip_probe.lock() {
        Ok(mut p) => core::mem::take(&mut p.runs),
        Err(_) => return Ok(()),
    };
    for run in runs {
        if let Ok(mut p) = k.strip_probe.lock() {
            p.active = Some(run);
        }
        let mut copy = intersections.to_vec();
        let got = drop_strip_crossings(k, brep, &mut copy, run.tol);
        if let Ok(mut p) = k.strip_probe.lock() {
            p.active = None;
            if let Ok(n) = got {
                p.dropped.push(n);
            }
        }
        got?;
    }
    Ok(())
}

/// One candidate: the curve interval `interval` of `curve` as face `fa`'s classification
/// reads it, with the curve's UV curve `uv` on `fa`, against face `fb`; `all` the whole
/// intersection and `own` the interval's place in it (pair, curve, and its first and last
/// interval). A run of intervals (module docs) is read as the one interval from the
/// first's start to the last's end, with the points where they meet in `junctions`.
pub struct Strip<'a, O> {
    fa: O,
    fb: O,
    interval: &'a CurveInterval<O>,
    curve: &'a Curve,
    uv: &'a Curve,
    coincident: &'a [(O, O)],
    all: &'a [FacePairIntersection<O>],
    own: [usize; 4],
    junctions: &'a [Junction<O>],
    tol: f64,
}

impl<O: ClassObject + SolutionObject + Ord + 'static> Strip<'_, O> {
    /// Whether the strip the interval cuts off A beside an edge E is certified within
    /// the tolerance of B (module docs): the edges E beside it are found on the B-rep as
    /// it is and each strip enclosed. Nothing is made on the B-rep.
    fn certified(&self, k: &Kernel, brep: &impl IntersectorBrepP2<O>) -> Result<bool> {
        let Some(implicit) = brep
            .face_surface(self.fb)
            .flatten()
            .and_then(|s| ClassGeometry::surface(brep, s))
            .and_then(AnalyticSupport::of)
            .map(|s| s.implicit())
        else {
            return Ok(false);
        };
        // B is a plane or a cone (a cylinder included)
        if !matches!(implicit, Implicit::Plane { .. } | Implicit::Cone { .. }) {
            return Ok(false);
        }
        let Some((b, EntityRef::Face(fa))) = ClassGeometry::topology_entity(brep, self.fa) else {
            return Ok(false);
        };
        let Some(surface) = b.face(fa)?.surface.as_ref() else {
            return Ok(false);
        };
        let Some((net, net_bound)) = net_of(surface) else {
            return Ok(false);
        };
        let a = FaceA {
            b,
            fa,
            surface,
            net,
            net_bound,
        };
        for cand in self.candidates(k, brep, &a)? {
            k.check_cancelled(OP)?;
            if self.strip_beside(k, brep, &a, &implicit, cand)? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// The edges E of A the strip may lie beside: the curve's end X is an end of E (a
    /// vertex) or lies on E (the classification's point on E where the curve leaves it,
    /// [`XOn::Edge`]), E's other face is coincident with B in this intersection, and the
    /// curve's other end is E's end V away from X or lies on an edge N of A at V.
    fn candidates(
        &self,
        k: &Kernel,
        brep: &impl IntersectorBrepP2<O>,
        a: &FaceA<'_>,
    ) -> Result<Vec<Candidate>> {
        let mut out = Vec::new();
        let ivl = self.interval;
        let t = ivl.interval;
        let ends = [
            (&ivl.start, t.min(), &ivl.end, t.max()),
            (&ivl.end, t.max(), &ivl.start, t.min()),
        ];
        for (x_class, tx, n_class, tn) in ends {
            let x_on = match x_class.point_class() {
                PointClassType::Vertex => {
                    match x_class.object().and_then(|o| vertex_of(brep, a.b, o)) {
                        Some(x) => XOn::Vertex(x),
                        None => continue,
                    }
                }
                PointClassType::Edge => {
                    match x_class.object().and_then(|o| edge_of(brep, a.b, o)) {
                        Some(e) => XOn::Edge(e, x_class.t_param()),
                        None => continue,
                    }
                }
                _ => continue,
            };
            let far = match n_class.point_class() {
                PointClassType::Edge => {
                    match n_class.object().and_then(|o| edge_of(brep, a.b, o)) {
                        Some(n) => Far::Edge(n, n_class.t_param()),
                        None => continue,
                    }
                }
                PointClassType::Vertex => {
                    match n_class.object().and_then(|o| vertex_of(brep, a.b, o)) {
                        Some(v) => Far::Vertex(v),
                        None => continue,
                    }
                }
                _ => continue,
            };
            match x_on {
                XOn::Vertex(x) => {
                    for e in vertex::edges(a.b, x, Some(a.fa))? {
                        k.check_cancelled(OP)?;
                        if let Some((chain, v)) = self.beside(k, brep, a, e, x, far)? {
                            out.push(Candidate {
                                chain,
                                x,
                                v,
                                far,
                                t: [tx, tn],
                                e_at_x: None,
                                near: None,
                            });
                        }
                    }
                }
                XOn::Edge(e, te) => {
                    // (V is either end of E, read as the end away from the other one); or,
                    // when the curve's end lies on an edge N0 of A without B's coincident
                    // piece across it, the chain starts at an end X of N0 along another
                    // edge of A there and N0's piece from X to the curve closes the strip
                    let imprinted = self.imprinted(brep, a, e)?;
                    for x in [edge::start_vertex(a.b, e)?, edge::end_vertex(a.b, e)?]
                        .into_iter()
                        .flatten()
                    {
                        k.check_cancelled(OP)?;
                        if imprinted {
                            if let Some((chain, v)) = self.beside(k, brep, a, e, x, far)? {
                                out.push(Candidate {
                                    chain,
                                    x,
                                    v,
                                    far,
                                    t: [tx, tn],
                                    e_at_x: Some(te),
                                    near: None,
                                });
                            }
                            continue;
                        }
                        for g in vertex::edges(a.b, x, Some(a.fa))? {
                            k.check_cancelled(OP)?;
                            if g == e || matches!(far, Far::Edge(n, _) if n == e) {
                                continue;
                            }
                            if let Some((chain, v)) = self.beside(k, brep, a, g, x, far)? {
                                out.push(Candidate {
                                    chain,
                                    x,
                                    v,
                                    far,
                                    t: [tx, tn],
                                    e_at_x: None,
                                    near: Some((e, te)),
                                });
                            }
                        }
                    }
                }
            }
        }
        Ok(out)
    }

    /// The chain E of A's edges from `x` along `e` that the strip may lie beside, and its
    /// end V, when it may bound the strip ([`Strip::candidates`]): each edge of the chain
    /// has B's coincident piece across it ([`Strip::imprinted`]), the chain goes on at each
    /// of its vertices along the one other such edge of A there, and it ends at the first
    /// vertex V the curve's far end reaches (V itself, or an end of the edge N it lies on,
    /// N not in the chain). At most [`MAX_CHAIN`] edges; a chain that comes back to a
    /// vertex it passed, or forks, is none.
    fn beside(
        &self,
        k: &Kernel,
        brep: &impl IntersectorBrepP2<O>,
        a: &FaceA<'_>,
        e: EdgeId,
        x: VertexId,
        far: Far,
    ) -> Result<Option<(Vec<EdgeId>, VertexId)>> {
        let b = a.b;
        let mut chain: Vec<EdgeId> = Vec::new();
        let mut passed: Vec<VertexId> = vec![x];
        let (mut e, mut at) = (e, x);
        loop {
            k.check_cancelled(OP)?;
            if !self.imprinted(brep, a, e)? {
                return Ok(None);
            }
            let Some(v) = edge::other_vertex(b, e, Some(at))? else {
                return Ok(None);
            };
            if passed.contains(&v) || chain.contains(&e) {
                return Ok(None);
            }
            chain.push(e);
            passed.push(v);
            let reaches_v = match far {
                Far::Vertex(w) => w == v,
                Far::Edge(n, _) => {
                    !chain.contains(&n)
                        && (edge::start_vertex(b, n)? == Some(v)
                            || edge::end_vertex(b, n)? == Some(v))
                }
            };
            if reaches_v {
                return Ok(Some((chain, v)));
            }
            if chain.len() >= MAX_CHAIN {
                return Ok(None);
            }
            // the chain goes on along the one other edge of A at V with B's coincident
            // piece across it
            let mut next = None;
            for g in vertex::edges(b, v, Some(a.fa))? {
                if g == e || !self.imprinted(brep, a, g)? {
                    continue;
                }
                if next.replace(g).is_some_and(|h| h != g) {
                    return Ok(None);
                }
            }
            let Some(g) = next else {
                return Ok(None);
            };
            (e, at) = (g, v);
        }
    }

    /// Whether edge `e` of A meets A once and its neighbour across it is a face coincident
    /// with B in this intersection (E's coincident pair imprints it on B).
    fn imprinted(
        &self,
        brep: &impl IntersectorBrepP2<O>,
        a: &FaceA<'_>,
        e: EdgeId,
    ) -> Result<bool> {
        let b = a.b;
        let faces = edge::faces(b, e, None)?;
        let Some(&neighbour) = faces.iter().find(|&&f| f != a.fa) else {
            return Ok(false);
        };
        if faces.iter().filter(|&&f| f == a.fa).count() != 1 {
            return Ok(false);
        }
        Ok(self.coincident.iter().any(|&(g1, g2)| {
            let other = if g1 == self.fb {
                g2
            } else if g2 == self.fb {
                g1
            } else {
                return false;
            };
            // (compared as a whole: in a closure, a proof doesn't know the variant that a pattern in another found)
            match ClassGeometry::topology_entity(brep, other) {
                Some((ob, entity)) => core::ptr::eq(core::ptr::from_ref(ob), core::ptr::from_ref(b)) && entity == EntityRef::Face(neighbour),
                None => false,
            }
        }))
    }

    /// Whether the strip beside the candidate's edge E is certified (module docs): the
    /// boxes of the pieces of the curve's UV curve, E's trim and N's trim between V and
    /// the curve's end, and of the junctions where they meet; no other event on N's
    /// piece; the net's bound over each slab of the boxes; and each piece's certified gap
    /// to its 3D curve.
    fn strip_beside(
        &self,
        k: &Kernel,
        brep: &impl IntersectorBrepP2<O>,
        a: &FaceA<'_>,
        implicit: &Implicit,
        cand: Candidate,
    ) -> Result<bool> {
        let Candidate {
            chain,
            x,
            v,
            far,
            t: [tx, tn],
            e_at_x: x_inside_e,
            near,
        } = cand;
        let b = a.b;
        let domain = a.net.natural_uv_domain();
        let c_range = [tx.min(tn), tx.max(tn)];

        // the curve's UV curve over its interval (its ends checked first: a cheap filter,
        // the gap below is the certificate)
        for t in [tx, tn] {
            let p = self.curve.evaluate_point(k, t)?;
            if !uv_meets(k, a.surface, self.uv, t, p, self.tol)? {
                return Ok(false);
            }
        }
        let Some(c_boxes) = piece_boxes(
            self.uv,
            Extent1d::from_min_max(c_range[0], c_range[1]),
            &domain,
        )?
        else {
            return Ok(false);
        };
        // (the box at the curve's end at X, and at its far end)
        let (c_at_x, c_far) = ends(&c_boxes, tx <= tn);
        let c_x_uv = uv_at(k, self.uv, tx)?;
        let c_far_uv = uv_at(k, self.uv, tn)?;

        // E's trims on A between the curve's end at E and V (A's own boundary there), edge
        // by edge along the chain from X: each whole edge, but the first from the curve's
        // point on it when that end lies on E rather than at X; each piece checked at its
        // ends (against the edge's vertex at an end, against its curve inside it), and
        // the junction where two edges of the chain meet (one vertex) closed by a box
        let mut e_boxes: Vec<Extent2d> = Vec::new();
        // (the box and UV point at X, and at the end of the chain so far)
        let mut at_x: Option<(Extent2d, Point2)> = None;
        let mut at_end: Option<(Extent2d, Point2)> = None;
        let mut at = x;
        for (i, &e) in chain.iter().enumerate() {
            let e_ivl = b.edge(e)?.interval;
            let Some(e_trim) = trim_on(b, e, a.fa)? else {
                return Ok(false);
            };
            // (the edge's end at the chain so far by identity: `beside` refuses a closed
            // edge, as it comes back to the vertex it left)
            let (start, end) = (edge::start_vertex(b, e)?, edge::end_vertex(b, e)?);
            let Some(at_start) = end_at(start, end, at) else {
                return Ok(false);
            };
            let (at_param, next_param, next) = if at_start {
                (e_ivl.min(), e_ivl.max(), end)
            } else {
                (e_ivl.max(), e_ivl.min(), start)
            };
            let from_param = match (i, x_inside_e) {
                (0, Some(te)) => te,
                _ => at_param,
            };
            if !(e_ivl.min() <= from_param && from_param <= e_ivl.max()) {
                return Ok(false);
            }
            for t in [next_param, from_param] {
                if !trim_meets(k, b, e, a.surface, e_trim, t, self.tol)? {
                    return Ok(false);
                }
            }
            let piece =
                Extent1d::from_min_max(from_param.min(next_param), from_param.max(next_param));
            let Some(pieces) = piece_boxes(e_trim, piece, &domain)? else {
                return Ok(false);
            };
            let (at_from, at_next) = ends(&pieces, from_param <= next_param);
            let from_uv = uv_at(k, e_trim, from_param)?;
            match at_end {
                None => at_x = Some((at_from, from_uv)),
                Some((end_box, end_uv)) => {
                    let Some(j) = junction(end_box, at_from, end_uv, from_uv, &domain) else {
                        return Ok(false);
                    };
                    e_boxes.push(j);
                }
            }
            e_boxes.extend(pieces);
            at_end = Some((at_next, uv_at(k, e_trim, next_param)?));
            let Some(next) = next else {
                return Ok(false);
            };
            at = next;
        }
        // (the chain ends at V, as `beside` found it)
        let (Some((e_at_x, e_x_uv)), Some((e_at_v, e_v_uv)), true) = (at_x, at_end, at == v) else {
            return Ok(false);
        };

        let mut boxes: Vec<Extent2d> = Vec::new();
        // (the junctions of a run each lie on N0's or N's piece: counted as the sides find them)
        let mut met = 0;
        // the pieces of N's trim between V and the curve's far end, and of N0's between X
        // and the curve's end on N0 (their 3D curves, trims, ranges and tolerances, for the
        // gaps below)
        let mut n_pieces: Vec<(&Curve, &Curve, [f64; 2], f64)> = Vec::new();
        // the junction where the curve meets E at X, or N0's piece between them
        match near {
            None => {
                let Some(jx) = junction(c_at_x, e_at_x, c_x_uv, e_x_uv, &domain) else {
                    return Ok(false);
                };
                boxes.push(jx);
            }
            Some((n0, t0)) => {
                let Some(side) = self.side_piece(k, brep, a, n0, x, t0, &domain)? else {
                    return Ok(false);
                };
                met += side.junctions;
                let (Some(jx), Some(jc)) = (
                    junction(side.at_end.0, e_at_x, side.at_end.1, e_x_uv, &domain),
                    junction(side.at_curve.0, c_at_x, side.at_curve.1, c_x_uv, &domain),
                ) else {
                    return Ok(false);
                };
                boxes.extend([jx, jc]);
                boxes.extend(side.boxes);
                n_pieces.push(side.gap);
            }
        }
        // the junction where the curve meets E at V, or N's piece between them
        match far {
            Far::Vertex(_) => {
                let Some(jv) = junction(c_far, e_at_v, c_far_uv, e_v_uv, &domain) else {
                    return Ok(false);
                };
                boxes.push(jv);
            }
            Far::Edge(n, tc) => {
                let Some(side) = self.side_piece(k, brep, a, n, v, tc, &domain)? else {
                    return Ok(false);
                };
                met += side.junctions;
                let (Some(jv), Some(jc)) = (
                    junction(side.at_end.0, e_at_v, side.at_end.1, e_v_uv, &domain),
                    junction(side.at_curve.0, c_far, side.at_curve.1, c_far_uv, &domain),
                ) else {
                    return Ok(false);
                };
                boxes.extend([jv, jc]);
                boxes.extend(side.boxes);
                n_pieces.push(side.gap);
            }
        }
        if met != self.junctions.len() {
            return Ok(false);
        }
        boxes.extend(c_boxes);
        boxes.extend(e_boxes);

        // the strip over each slab of the boxes' span in u, enclosed
        // (`extra` is the test seam's perturbation, 0 outside the unit tests)
        let (extra, _) = perturbed(k);
        if !strip_within(
            k,
            &a.net,
            a.net_bound + extra[0],
            &boxes,
            implicit,
            self.tol,
        )? {
            return Ok(false);
        }

        // the dropped curve and N's piece are their 3D curves' images on S at the same
        // parameters (module docs): the curve within the tolerance, N's piece within it
        // plus N's tolerance
        let floor = 0.01 * self.tol;
        if !gap_within(
            k,
            a,
            self.curve,
            self.uv,
            c_range,
            self.tol - extra[1],
            floor,
        )? {
            return Ok(false);
        }
        for (n_curve, n_trim, range, n_tol) in n_pieces {
            if !gap_within(
                k,
                a,
                n_curve,
                n_trim,
                range,
                self.tol + n_tol - extra[2],
                floor,
            )? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// The piece of A's edge `n` (a side of the strip, not in the chain) between its end
    /// `v` at the chain and the curve's end on it at parameter `tc`: `n`'s trim checked at
    /// the piece's two ends, no other event on the piece, and its boxes; none when any of
    /// those fails. `v`'s parameter on `n` is read by identity: an `n` that starts and ends
    /// at `v` (closed) has two, and either piece may be the strip's: none.
    #[allow(clippy::too_many_arguments)]
    fn side_piece<'b>(
        &self,
        k: &Kernel,
        brep: &impl IntersectorBrepP2<O>,
        a: &FaceA<'b>,
        n: EdgeId,
        v: VertexId,
        tc: f64,
        domain: &Extent2d,
    ) -> Result<Option<Side<'b>>> {
        let b = a.b;
        let rec = b.edge(n)?;
        let (Some(n_curve), n_ivl, n_tol) = (rec.curve.as_ref(), rec.interval, rec.tolerance)
        else {
            return Ok(None);
        };
        let Some(n_trim) = trim_on(b, n, a.fa)? else {
            return Ok(None);
        };
        let (start, end) = (edge::start_vertex(b, n)?, edge::end_vertex(b, n)?);
        let Some(v_at_start) = end_at(start, end, v) else {
            return Ok(None);
        };
        let (tv, tw, w) = if v_at_start {
            (n_ivl.min(), n_ivl.max(), end)
        } else {
            (n_ivl.max(), n_ivl.min(), start)
        };
        if !(n_ivl.min() <= tc && tc <= n_ivl.max()) {
            return Ok(None);
        }
        for t in [tv, tc] {
            if !trim_meets(k, b, n, a.surface, n_trim, t, self.tol)? {
                return Ok(None);
            }
        }
        let piece = Extent1d::from_min_max(tv.min(tc), tv.max(tc));
        // the run's junctions on `n`, each inside the piece (module docs)
        let mut junctions = 0;
        for j in self.junctions {
            if edge_of(brep, b, j.edge) != Some(n) {
                continue;
            }
            if !j.t.iter().all(|&t| piece.min() <= t && t <= piece.max()) {
                return Ok(None);
            }
            junctions += 1;
        }
        // no other event on the piece (module docs)
        if self.other_event_on(k, brep, b, n, v, w, tw, piece)? {
            return Ok(None);
        }
        let Some(boxes) = piece_boxes(n_trim, piece, domain)? else {
            return Ok(None);
        };
        let (at_v, at_c) = ends(&boxes, tv <= tc);
        Ok(Some(Side {
            at_end: (at_v, uv_at(k, n_trim, tv)?),
            at_curve: (at_c, uv_at(k, n_trim, tc)?),
            boxes,
            gap: (n_curve, n_trim, [piece.min(), piece.max()], n_tol),
            junctions,
        }))
    }

    /// Whether any interval of the intersection other than this one ends on edge `n` of
    /// A's B-rep `b` inside `piece`, or at `n`'s end `w` away from `v` (at parameter `tw`)
    /// when `piece` reaches it ([`event_in_piece`]).
    #[allow(clippy::too_many_arguments)]
    fn other_event_on(
        &self,
        k: &Kernel,
        brep: &impl IntersectorBrepP2<O>,
        b: &Brep,
        n: EdgeId,
        v: VertexId,
        w: Option<VertexId>,
        tw: f64,
        piece: Extent1d,
    ) -> Result<bool> {
        for (pi, (_, _, _, fi, _)) in self.all.iter().enumerate() {
            for (ci, (c1, c2)) in fi.cc1.iter().zip(&fi.cc2).enumerate() {
                for cc in [c1, c2] {
                    for ll in 0..cc.size() {
                        let [opi, oci, first, last] = self.own;
                        if [pi, ci] == [opi, oci] && (first..=last).contains(&ll) {
                            continue;
                        }
                        let ivl = cc.at(ll)?;
                        for end in [&ivl.start, &ivl.end] {
                            let at = end_on(brep, b, end);
                            if event_in_piece(at, n, v, w, tw, piece) {
                                return Ok(true);
                            }
                        }
                    }
                }
            }
        }
        // (the test seam's synthetic end on N, at its piece's middle: none otherwise, where
        // `perturbed` is identically zero and this is `Ok(false)`)
        let synthetic = EndOn::Edge(n, 0.5 * (piece.min() + piece.max()));
        Ok(perturbed(k).1 && event_in_piece(synthetic, n, v, w, tw, piece))
    }
}
