// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::foot_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::blend::foot_blend::*;
pub(crate) use ::solidcore_geometry4::blend::foot_blend::*;
pub(crate) use ::solidcore_geometry6::blend::foot_blend::*;
pub(crate) use ::solidcore_brep2::blend::foot_blend::*;
pub(crate) use ::solidcore_brep3::blend::foot_blend::*;
pub(crate) use ::solidcore_brep4::blend::foot_blend::*;
use crate::methods::*;

pub(crate) mod bead_end {
    pub(crate) use ::solidcore_geometry1::blend::foot_blend::bead_end::*;
    pub(crate) use ::solidcore_brep3::blend::foot_blend::bead_end::*;
    pub(crate) use ::solidcore_brep4::blend::foot_blend::bead_end::*;
}
pub(crate) use bead_end::{
    bead_pair, face_holds, face_holds_except, face_holds_over_holes, hole_loops, read_edge_use,
    BeadEnd,
};
use bead_end::{
    continuing_faces, held_on_any, reach_box, reaching_support, with_holes, FacesWithHoles,
};

use crate::blend::fillet_executive::supported::is_radius_supported;
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{Bound, Failure, Fit, FitMeasure, Result, Site, SolidError, TargetEdge};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO_RAD;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::surface::procedural_blend::bead::{
    half_bound, half_sagitta_bound, overhang_bound, planar_half_bound, sagitta_bound, BeadFace,
    BeadFaceExt, HALF_WEIGHT_ROUNDING, MIN_HALF_WEIGHT,
};
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::sweep::section_blend::Motion;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, EdgeId, FaceId, LoopId};

/// Methods of [`FootBlend`] that need more than its own crate has.
pub trait FootBlendInBrep6: Sized {
    fn toe_normals_clear(
        &self,
        k: &Kernel,
        target: &mut Brep,
        legs: [f64; 2],
        within: &[[f64; 2]],
    ) -> Result<()>;
    fn toe_normals_clear_except(
        &self,
        k: &Kernel,
        target: &mut Brep,
        legs: [f64; 2],
        within: &[[f64; 2]],
        excused: &dyn Fn(Point3) -> bool,
    ) -> Result<()>;
}

impl FootBlendInBrep6 for FootBlend {
    /// Refuses a convex arc where another face of `target` stands over the bead beyond a toe
    /// (an undercut lip, a dovetail, a hem): what the supports' own surfaces do not answer
    /// ([`FootBlend::arc_unproved`]). Below the overhang bound the arc lies on the root's side
    /// of each toe's normal in the station's plane, and on the bead's side of each support's
    /// tangent there. So in that plane a face reaches the arc only across one of the two
    /// toes' normals, between the toe and the point where the two normals meet: beyond that
    /// point a toe's normal runs on the far side of the other's. It is taken no longer than
    /// the chord (the arc, less than a half turn, stays within the chord of either toe), and
    /// as long as the chord where the normals do not meet on the bead's side.
    ///
    /// At [`FootBlend::check_stations`] of `within` (sampled, as the toes on their faces are:
    /// [`FootBlend::toes_on_faces`]; stations not made are skipped, the build refuses them)
    /// each of those two segments is solved against every face of the part
    /// ([`crate::query::brep::face_hits`]). The first face it meets past the toe has to be
    /// the other support's (beyond it is the part's material, not the bead), or it meets
    /// none. Past the toe: farther than the smallest size the body builds (eight times its
    /// tolerance), and not the support the segment starts on, which a plane's or a convex
    /// support's normal does not meet again. The solve may make trim curves in the part it
    /// runs on, so it runs on an exact copy of the part, which is dropped
    /// ([`Brep::with_rollback_untouched`]): one copy per segment, so each answer is the same
    /// whatever was solved before it. `target` is left as it came in.
    ///
    /// For an arc on supports where its bound is proved ([`FootBlend::convex_gate`]).
    /// Nothing is checked on a straight edge between two planes, where the bead is the
    /// planar bead's.
    ///
    /// # Errors
    ///
    /// [`crate::error::blend::WeldGap::FaceBeyondToe`] naming the edge, the face met and the
    /// point; a defect where a support has no normal at its foot or its normal lies along
    /// the joint; those of the stations, the copy and the solves.
    fn toe_normals_clear(
        &self,
        k: &Kernel,
        target: &mut Brep,
        legs: [f64; 2],
        within: &[[f64; 2]],
    ) -> Result<()> {
        self.toe_normals_clear_except(k, target, legs, within, &|_| false)
    }

    /// [`FootBlend::toe_normals_clear`], a face met where `excused` holds not counted: where
    /// the bead is cut afterwards (a neighbour's wall at an inside corner below 90 degrees,
    /// whose face stands over this bead near the corner). Only that hit is passed over: a
    /// face met farther along the same toe's normal, outside the cut, still refuses.
    ///
    /// # Errors
    ///
    /// Those of [`FootBlend::toe_normals_clear`].
    fn toe_normals_clear_except(
        &self,
        k: &Kernel,
        target: &mut Brep,
        legs: [f64; 2],
        within: &[[f64; 2]],
        excused: &dyn Fn(Point3) -> bool,
    ) -> Result<()> {
        use crate::query::brep::{face_hits, Ray};
        check_legs(legs)?;
        if self.planar.is_some() {
            return Ok(());
        }
        let past = 8.0 * target.tolerance();
        let ts = self.check_stations(within)?;
        let mut near: Option<FootStation> = None;
        for &t in &ts {
            let Ok(s) = self.try_station(k, t, legs, near.as_ref())? else {
                continue;
            };
            near = Some(s);
            let [a, b] = s.feet;
            let chord = a.distance(b);
            let along = s.tangent.unitize()?;
            // each toe's normal in the station's plane, towards the side the other toe is on
            let mut normals = [along; 2];
            for (i, (normal, other)) in normals.iter_mut().zip([b, a]).enumerate() {
                let (Some(side), Some(&uv), Some(&foot)) =
                    (self.sides.get(i), s.uv.get(i), s.feet.get(i))
                else {
                    return Err(defect("a station whose toes' normals are read lacked a side, a foot or a foot's parameters, though every station is built with both of each"));
                };
                let n = normal_at(k, &side.surface, uv)?.ok_or_else(|| {
                    defect("a support's surface had no normal at a toe whose normal is read")
                })?;
                let Ok(mut m) = (n - along * n.dot(along)).unitize() else {
                    return Err(defect(
                        "a support's normal at a foot lay along the joint's tangent",
                    ));
                };
                if m.dot(other - foot) < 0.0 {
                    m *= -1.0;
                }
                *normal = m;
            }
            let [m1, m2] = normals;
            // where the two normals meet, a + s1 m1 = b + s2 m2: each segment's length
            let (across, turn) = (b - a, m1.cross(m2).dot(along));
            let reach = |product: Vec3| {
                let to_meet = product.dot(along) / turn;
                if to_meet.is_finite() && to_meet > 0.0 {
                    to_meet.min(chord)
                } else {
                    chord
                }
            };
            let segments = [
                (a, m1, reach(across.cross(m2))),
                (b, m2, reach(across.cross(m1))),
            ];
            for (i, (toe, normal, length)) in segments.into_iter().enumerate() {
                let own = self.sides.get(i).and_then(|side| side.face);
                let other = self.sides.get(1 - i).and_then(|side| side.face);
                let ray = Ray::new(toe, normal)?;
                let hits =
                    target.with_rollback_untouched(|copy| face_hits(k, copy, ray), |_| false)?;
                // the faces met where the bead is kept: a face where it is cut afterwards is
                // passed over, and the next face along the ray still counts
                let mut met = hits.iter().filter(|hit| {
                    hit.distance > past && Some(hit.face) != own && !excused(hit.point)
                });
                let Some(first) = met.next() else {
                    continue;
                };
                // (an edge or a vertex is a hit of each face there, at one distance)
                let at_support = Some(first.face) == other
                    || met
                        .take_while(|hit| hit.distance <= first.distance + past)
                        .any(|hit| Some(hit.face) == other);
                if first.distance > length || at_support {
                    continue;
                }
                let gap = crate::error::blend::WeldGap::FaceBeyondToe;
                return Err(Failure::new(OP, BlendFailure::WeldNotBuilt(gap))
                    .or_at(Site {
                        edge: self.edge.map(TargetEdge::of_target),
                        face: Some(crate::error::TargetFace::of_target(first.face)),
                        at: Some(first.point),
                        ..Site::default()
                    })
                    .into_error());
            }
        }
        Ok(())
    }
}

/// Methods of [`FootBlend`] that need more than its own crate has.
pub trait FootBlendInBrep6Part2: Sized {
    fn body(
        &self,
        k: &mut Kernel,
        legs: [f64; 2],
        face: impl Into<BeadFace>,
        tol: f64,
    ) -> Result<Brep>;
    #[allow(clippy::too_many_arguments)]
    fn add_span(
        &self,
        k: &mut Kernel,
        body: &mut Brep,
        legs: [f64; 2],
        face: impl Into<BeadFace>,
        tol: f64,
        span: [f64; 2],
        ends: [BeadEnd; 2],
    ) -> Result<Vec<SectionFace>>;
    #[allow(clippy::too_many_arguments)]
    fn add_span_capped(
        &self,
        k: &mut Kernel,
        body: &mut Brep,
        legs: [f64; 2],
        face: impl Into<BeadFace>,
        tol: f64,
        span: [f64; 2],
        ends: [BeadEnd; 2],
        caps: [bool; 2],
    ) -> Result<Vec<SectionFace>>;
}

impl FootBlendInBrep6Part2 for FootBlend {
    /// The weld bead's body (#15129) over the whole joint: the section face, a strip on each
    /// support between the root and its foot, and, where the joint edge is open, a planar end
    /// cap at each end in the station's plane, stitched into a solid of its own, each section
    /// face keeping its definition ([`FootBlendDefinition`]). A closed joint (a branch round a
    /// tube) is built in four (`CLOSED_SEGMENTS`) segments, each face less than a turn. No part is
    /// read or changed. `face` is one arc (a plain `f64` sagitta) or two halves.
    ///
    /// # Errors
    ///
    /// Those of [`Self::add_span`] and of the closing ([`close_bead_body`]).
    fn body(
        &self,
        k: &mut Kernel,
        legs: [f64; 2],
        face: impl Into<BeadFace>,
        tol: f64,
    ) -> Result<Brep> {
        let face = face.into();
        let mut body = Brep::new_with_infinite_region()?;
        body.set_editing_enabled(true);
        let (lo, hi) = (self.interval.min(), self.interval.max());
        let ends = [BeadEnd::Square; 2];
        let made = match self.add_span(k, &mut body, legs, face, tol, [lo, hi], ends) {
            Ok(made) => made,
            // a refusal's size over all of the joint, not the failed segment's alone
            Err(refused) => return Err(self.fit_over(k, legs, face, &[], refused)?),
        };
        close_bead_body(k, &mut body, tol)?;
        let weld = BeadWeld {
            legs,
            face,
            spans: vec![[lo, hi]],
            ends,
            tol,
        };
        self.define_faces(&mut body, &made, &weld)?;
        Ok(body)
    }

    /// The faces of one span `span` of the leader (inside its interval) added to `body`
    /// unstitched (several beads and spans go into one body before it is closed with
    /// [`close_bead_body`]): the section face and the two strips per segment, and at the
    /// span's start and end the shape `ends`: a square end's planar cap in the station's
    /// plane, or a shaped end's zone ([`FootRamp`]), its own segment, whose section shrinks to
    /// the root at the tip (no cap: the faces close on the tip's point). A span that is the
    /// whole of a closed joint has no ends (built in four (`CLOSED_SEGMENTS`) segments). The
    /// section faces added, with their pieces of the leader and their leg laws. A face of two
    /// halves ([`BeadFace::Halves`]) is two section faces per segment, one per half
    /// ([`SectionFace::half`]), each smooth, sharing an edge along the chord's middle (the
    /// ridge, where the halves meet with a kink); its square caps' sections are two edges, a
    /// vertex at the middle.
    ///
    /// # Errors
    ///
    /// Native invalid input for a span not inside the interval, or too short for its shaped
    /// ends (a taper's zone is the bead's height, a rounded end's its reach); those of
    /// [`Self::section_face`] and of the curves and faces.
    #[allow(clippy::too_many_arguments)]
    fn add_span(
        &self,
        k: &mut Kernel,
        body: &mut Brep,
        legs: [f64; 2],
        face: impl Into<BeadFace>,
        tol: f64,
        span: [f64; 2],
        ends: [BeadEnd; 2],
    ) -> Result<Vec<SectionFace>> {
        self.add_span_capped(k, body, legs, face, tol, span, ends, [true; 2])
    }

    /// [`FootBlend::add_span`] with the square end cap at the span's start (`caps[0]`) and at
    /// its end (`caps[1]`) made only where asked. An end without its cap is left open for the
    /// faces of the span that meets it there, which the closing stitches to it: the two spans
    /// of a weld that meet across a closed joint's seam ([`FootBlend::meets_across_seam`]).
    /// The whole of a closed joint has no caps whatever `caps` says.
    ///
    /// # Errors
    ///
    /// Those of [`FootBlend::add_span`].
    #[allow(clippy::too_many_arguments)]
    fn add_span_capped(
        &self,
        k: &mut Kernel,
        body: &mut Brep,
        legs: [f64; 2],
        face: impl Into<BeadFace>,
        tol: f64,
        span: [f64; 2],
        ends: [BeadEnd; 2],
        caps: [bool; 2],
    ) -> Result<Vec<SectionFace>> {
        use crate::blend::fillet_cliff_overflow::{face_of_loop, LoopCurve};
        use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
        use crate::surface::plane::Plane;
        let bead = face.into();
        bead.check()?;
        let [lo, hi] = span;
        let (a, b) = (self.interval.min(), self.interval.max());
        let gap = 1e-12 * (1.0 + a.abs().max(b.abs()));
        if !(lo >= a - gap && hi <= b + gap && lo < hi) {
            return Err(SolidError::invalid_input(
                OP,
                "a span not inside its joint edge",
            ));
        }
        // the arc below its bound at every parameter of the span, before a station is made
        self.sagitta_within(k, legs, bead, span)?;
        let (cuts, ring) = self.cuts(span);
        // the segments: (from, to, leg law), in order along the span: a closed joint's
        // quarters, or an open span's shaped ends' zones and the rest between
        let segments: Vec<(f64, f64, Option<FootRamp>)> = if ring {
            cuts.iter()
                .zip(cuts.iter().skip(1))
                .map(|(&a, &b)| (a, b, None))
                .collect()
        } else {
            self.span_segments(k, legs, bead, [lo, hi], ends)?
        };
        let within: Vec<[f64; 2]> = segments.iter().map(|&(a, b, _)| [a, b]).collect();
        // each segment's net first: its feet are proved before anything of it is made
        // ([`FootBlend::segment`]), so a leg too large is refused by the proof
        let mut nets = Vec::new();
        for &(a, b, ramp) in &segments {
            nets.push(self.segment(k, legs, bead, tol, a, b, ramp)?);
        }
        let same = |curve: &BSplineCurve| LoopCurve {
            curve: Curve::from(curve.clone()),
            orient: OrientType::Same,
        };
        let opposite = |curve: &BSplineCurve| LoopCurve {
            curve: Curve::from(curve.clone()),
            orient: OrientType::Opposite,
        };
        // the cuts between and at the ends of the segments: their rungs (one per support) and
        // sections, shared by the faces either side; none at a tip
        let mut stops: Vec<(f64, bool)> = Vec::new();
        for (j, &(from, to, ramp)) in segments.iter().enumerate() {
            let tip = |t: f64| ramp.is_some_and(|r| r.tip == t);
            if j == 0 {
                stops.push((from, tip(from)));
            }
            stops.push((to, tip(to)));
        }
        let mut rungs: Vec<Option<[BSplineCurve; 2]>> = Vec::new();
        let mut sections: Vec<Option<Vec<BSplineCurve>>> = Vec::new();
        let forms = self.proof_forms(k)?;
        let plain = |j: usize| segments.get(j).is_some_and(|s| s.2.is_none());
        for (j, &(t, tip)) in stops.iter().enumerate() {
            if tip {
                rungs.push(None);
                sections.push(None);
                continue;
            }
            // a cut's feet from the pieces of the segment that starts there (the last cut's
            // from the segment that ends there); beside a shaped end's zone from the segment
            // that is not the zone, where there is one (a zone's pieces are proved without
            // their chains)
            let pick = match j.checked_sub(1) {
                Some(before) if j >= nets.len() || (!plain(j) && plain(before)) => before,
                _ => j,
            };
            let Some(net) = nets.get(pick) else {
                return Err(defect(
                    "a span had no segment, though at least one is built for every span",
                ));
            };
            let proved = (&forms, &net.proof.sides);
            let (r1, r2, section) = self.cut_curves(k, t, legs, bead, &within, proved)?;
            rungs.push(Some([r1, r2]));
            sections.push(Some(section));
        }
        let mut made = Vec::new();
        for (j, &(a, b, ramp)) in segments.iter().enumerate() {
            let (Some(seg), Some(ra), Some(rb), Some(sa), Some(sb)) = (
                nets.get(j),
                rungs.get(j),
                rungs.get(j + 1),
                sections.get(j),
                sections.get(j + 1),
            ) else {
                return Err(defect(
                    "a cut of the span had no net, no rung or no section, though one is built at every cut",
                ));
            };
            let [f1, f2] = &seg.feet;
            // the section's faces: the whole net from foot 1 to foot 2, or a face per half,
            // split on the middle column (the ridge, their shared edge), each with its own
            // (net, first side, other side, half)
            let middle;
            let pieces = if let BeadFace::Halves(_) = bead {
                let ([n1, n2], ridge) = split_halves(&seg.face)?;
                middle = ridge;
                vec![(n1, f1, &middle, Some(0)), (n2, &middle, f2, Some(1))]
            } else {
                vec![(seg.face.clone(), f1, f2, None)]
            };
            for (net, from, to, half) in pieces {
                // a section's curves on this face: all of them, or the half's own
                let on = |s: &Option<Vec<BSplineCurve>>| -> Vec<BSplineCurve> {
                    let curves = s.iter().flatten();
                    match half {
                        Some(i) => curves.skip(i).take(1).cloned().collect(),
                        None => curves.cloned().collect(),
                    }
                };
                // its first side along, the far section, its other side back, the near section
                // (a tip's section is its point: left out)
                let mut lp = vec![same(from)];
                lp.extend(on(sb).iter().map(same));
                lp.push(opposite(to));
                lp.extend(on(sa).iter().rev().map(opposite));
                let face = face_of_loop(k, body, Surface::from(net), lp)?;
                made.push(SectionFace {
                    face,
                    interval: [a, b],
                    ramp,
                    half,
                });
            }
            // the strips: the root along, the far rung out, the foot back, the near rung in
            for (i, (side, foot)) in self.sides.iter().zip([f1, f2]).enumerate() {
                let Some(&start) = seg.start_uv.get(i) else {
                    continue;
                };
                let near = ra.as_ref().and_then(|r| r.get(i));
                let far = rb.as_ref().and_then(|r| r.get(i));
                let mut lp = vec![same(&seg.root)];
                lp.extend(far.map(same));
                lp.push(opposite(foot));
                lp.extend(near.map(opposite));
                strip_face(k, body, side.surface.clone(), lp, start)?;
            }
        }
        // the square end caps of an open span, in the stations' planes, where asked
        if !ring {
            for ((end, t), capped) in [(0_usize, lo), (stops.len() - 1, hi)].into_iter().zip(caps) {
                if !capped {
                    continue;
                }
                let (Some(Some([r1, r2])), Some(Some(section))) =
                    (rungs.get(end), sections.get(end))
                else {
                    continue;
                };
                let (root, tangent) = self.root_at(k, t)?;
                let plane = Surface::from(Plane::from_normal(root, tangent));
                // (a face of two halves' section is two curves, the cap a vertex at the middle)
                let mut lp = vec![same(r1)];
                lp.extend(section.iter().map(same));
                lp.push(opposite(r2));
                face_of_loop(k, body, plane, lp)?;
            }
        }
        Ok(made)
    }
}

/// A strip's face on its support `surface` (a face of the part's, continued): the loop `lp`
/// as [`crate::blend::fillet_cliff_overflow::face_of_loop`] makes it, but over the strip's own
/// parameter domain. The loop's samples are dropped each near the one before, from `start`
/// (the root's parameters at the loop's start), with the jumps of a periodic support's
/// period taken out, so a strip whose edge lies on the support's seam (a joint's vertex on a
/// tube's seam) has its parameters on one side of it: the face's domain is the samples' box
/// in a periodic direction (the natural domain otherwise, or where the box spans a period).
///
/// A strip that crosses the support's seam (its box does not fit in the natural domain
/// however it is moved by whole periods: a strip whose end runs across the seam at a slant)
/// is built on the support turned about its own axis so that its seam lies in the middle of
/// the strip's gap ([`seam_into_widest_gap`]): the same surface, its parameter starting
/// elsewhere, and the strip's samples taken again on it (#24180 W80). A support of a kind that
/// cannot be turned so keeps the natural domain, as before.
///
/// # Errors
///
/// A defect where a sample does not drop onto the support; those of the samples, of the
/// turn and of the face construction.
///
/// [`seam_into_widest_gap`]: crate::surface::step_seam::seam_into_widest_gap
fn strip_face(
    k: &mut Kernel,
    body: &mut Brep,
    surface: Surface,
    lp: Vec<crate::blend::fillet_cliff_overflow::LoopCurve>,
    start: Point2,
) -> Result<FaceId> {
    let (mut uvs, mut domain, across) = strip_samples(k, &surface, &lp, Some(start))?;
    let mut surface = surface;
    if across {
        if let Some(turned) = seam_away(k, &surface, &lp)? {
            let (again, over, still) = strip_samples(k, &turned, &lp, None)?;
            if !still {
                (uvs, domain, surface) = (again, over, turned);
            }
        }
    }
    // the turn by the samples' winding and the face construction: `face_of_loop`'s
    crate::blend::fillet_cliff_overflow::face_over_uv_loop(k, body, surface, lp, &uvs, &domain)?
        .ok_or_else(|| defect("making a bead face from its boundary curves returned no face, though the call succeeded"))
}

/// Closes the weld bead faces added to `body` ([`FootBlend::add_span`]): stitched within
/// `tol` (or the body's own tolerance, if larger) into closed shells, oriented as a solid, and
/// its geometry named by its own topology, a body of its own.
///
/// # Errors
///
/// A defect ([`BlendFailure::Defect`]) where the faces do not close into a manifold
/// solid; those of the stitching and the orientation.
pub fn close_bead_body(k: &mut Kernel, body: &mut Brep, tol: f64) -> Result<()> {
    use crate::topology::brep::p3::{orient_trimmed_surfaces, with_kernel_callbacks};
    use crate::topology::topology_traverser::Marks;
    let tolerance = body.tolerance().max(tol);
    // (T349: the bead's new trims are proved closing at the largest gap, about a second each
    // otherwise: `Caches::close_trim_proofs_at_largest_gap`)
    let stitched = k.with_trim_proofs_closed_at_largest_gap(|k| {
        crate::topology::brep::p4::stitch_faces(k, body, tolerance, None, false)
    })?;
    let mut open = stitched.lamina_edges != 0;
    if !open {
        let oriented = with_kernel_callbacks(k, body, |k, b, env| {
            let mut marks = Marks::default();
            orient_trimmed_surfaces(k, b, env, &mut marks, true, false, None)
        })?;
        open = oriented.maybe_not_closed_solid;
    }
    if open || !crate::topology::brep::p2::is_manifold_solid(body)? {
        // the faces are the bead's own, made to meet: their not closing is the kernel's fault
        return Err(defect(
            "the bead's own faces, made to meet, did not close into a manifold solid",
        ));
    }
    // The section face is fitted to `tol` at samples, so its edges carry about `tol` (a little
    // past it between the samples); a body's edge must stay below 1000 times the body's
    // tolerance (check_brep, test 59). The body's tolerance is raised to a thousandth of its
    // widest edge's, with 1 % room (and every smaller face, edge and vertex tolerance with
    // it), so each of its edges is an edge of a valid body.
    let mut widest = tolerance;
    for &e in body.edge_list() {
        widest = widest.max(body.edge(e)?.tolerance);
    }
    crate::topology::brep::p2::set_tolerance(k, body, widest * 1.01 / 1000.0, true, true)?;
    body.use_arena_naming()
}
