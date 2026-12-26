// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_overflow` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::blend::fillet_overflow::*;
use crate::methods::*;


use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CliffInput, OverflowDrop, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, BrepQuery, SideObject, SidedFaceServices};
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep::planar_section::face_planar_section_curves;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2::classify_free_curve_on_face;
use crate::topology::{edge, face, vertex, Brep, BrepId, EdgeId, EdgeuseId, FaceId, VertexId};

/// `sm_PiecesInFace`: the pieces of `curve` that lie inside face `f` of `b` (its runs
/// classified in the face, `CurveOnClassify(TRUE, .., TRUE)`), as trimmed copies appended
/// to `pieces`. Runs along the face's boundary, or outside it, are left out, and so is a
/// run whose ends meet unless the curve is closed.
///
/// # Errors
/// Those of the classification, the evaluations and the trims.
pub fn pieces_in_face(
    k: &Kernel,
    curve: &Curve,
    b: &mut Brep,
    f: FaceId,
    tol: f64,
    pieces: &mut Vec<Curve>,
) -> Result<()> {
    pieces_classed(k, curve, b, f, tol, PointClassType::Face, pieces)
}

/// Not the fork's (WR-717, #2385): the pieces of `curve` that run along the boundary of
/// face `f` of `b`, within `tol` of its edges (its runs classified on an edge), as trimmed
/// copies appended to `pieces`; [`pieces_in_face`] leaves them out. A crease that runs
/// along an edge of the face it crosses is that edge.
///
/// # Errors
/// Those of the classification, the evaluations and the trims.
pub fn pieces_along_edges(
    k: &Kernel,
    curve: &Curve,
    b: &mut Brep,
    f: FaceId,
    tol: f64,
    pieces: &mut Vec<Curve>,
) -> Result<()> {
    pieces_classed(k, curve, b, f, tol, PointClassType::Edge, pieces)
}

/// The pieces of `curve` whose runs on face `f` of `b` classify as `class` (a run whose
/// ends meet is left out unless the curve is closed).
fn pieces_classed(
    k: &Kernel,
    curve: &Curve,
    b: &mut Brep,
    f: FaceId,
    tol: f64,
    class: PointClassType,
    pieces: &mut Vec<Curve>,
) -> Result<()> {
    let natural = curve.natural_interval();
    let runs = classify_free_curve_on_face(k, b, f, curve, natural, tol, true)?;
    for run in runs {
        if run.mid != class {
            continue;
        }
        let ivl = run.interval;
        let a = curve.evaluate_point(k, ivl.min())?;
        let bb = curve.evaluate_point(k, ivl.max())?;
        if a.distance(bb) <= tol && !curve.is_closed(k, &natural, tol)? {
            continue;
        }
        let mut piece = curve.copy(k)?;
        if ivl != piece.natural_interval() {
            let mut trim = ivl;
            piece.trim(k, &mut trim, TrimMode::Notify)?;
        }
        pieces.push(piece);
    }
    Ok(())
}

/// `sm_InMaterial`: whether `point` lies in the material of `b` (a solid region, not the
/// infinite one or a void), and whether it lies on its boundary
/// (`Point3DClassify(point, GetZoneTol3d(b), TRUE)`). Returns `(in, on_boundary)`.
///
/// The classification resolves `b`'s records under the B-rep's issued identity when it
/// has one (as the fillet session classifies against its bodies), else at id `0`.
///
/// # Errors
/// Those of the classification.
pub fn in_material(k: &Kernel, b: &mut Brep, point: Point3) -> Result<(bool, bool)> {
    Ok(match material_location(k, b, point)? {
        MaterialLocation::Inside => (true, false),
        MaterialLocation::Boundary => (false, true),
        MaterialLocation::Outside | MaterialLocation::Unknown => (false, false),
    })
}

/// Keep a proved void distinct from a boundary hit or an unclassified probe.
pub fn material_location(k: &Kernel, b: &mut Brep, point: Point3) -> Result<MaterialLocation> {
    let zone = brep_zone_tol_3d(k, b, SmallTopoType::NormalSize);
    let id = match b.notify_serial() {
        Some(serial) => BrepId::from_index(u32::try_from(serial).map_err(|_| {
            defect(
                "a B-rep's notification serial does not fit an id: a context issues serials \
                 up to `MAX_BREP_SERIAL` (2^26 - 1)",
            )
        })?),
        None => BrepId::from_index(0),
    };
    let class = BrepQuery::of_brep_with_id(id, b).point_3d_classify(k, b, point, zone, true)?;
    Ok(match (class.point_class(), class.object()) {
        (PointClassType::Region, Some(EntityRef::Region(region))) => {
            match crate::mass::integrator::properties::region_material(b, region) {
                Ok(true) => MaterialLocation::Inside,
                Ok(false) => MaterialLocation::Outside,
                Err(SolidError::UnsureRegion { .. }) => MaterialLocation::Unknown,
                Err(error) => return Err(error),
            }
        }
        (PointClassType::Region | PointClassType::Unknown, _) => MaterialLocation::Unknown,
        _ => MaterialLocation::Boundary,
    })
}

/// `sm_Extend`: the extension of the planar support face `f` of `target` to the kept
/// rails on its plane that run off it into the material: a chamfer's leg past its wall's
/// foot (the wall carries on down to the leg), an end rib under a lip standing on the end
/// face (the end face carries on under the lip). Each chain of such runs ends where it
/// crosses the face's boundary, or at a vertex of the sheet on the line of a side edge of
/// the face (the walls beside it meet it there), joined to that edge's end along its line.
/// The loop runs along the chain and back along the face's boundary, off the blended and
/// side edges, the way round whose inside, beside the chain, lies in the material.
///
/// # Errors
/// [`BlendFailure::ExtensionEndOnTwoSideLines`] for two side lines through a chain's end,
/// [`BlendFailure::NoBlendedEdgeNearExtension`] for a chain that no blended edge drops onto,
/// [`BlendFailure::OverflowPointDoesNotDrop`] for a piece of an edge its end is not on and
/// [`BlendFailure::OverflowInputMissing`] for a face without surface or an edge without
/// curve or vertex (all `SM_ERR`, the last `SM_ERR_NULL_POINTER`); a
/// [`BlendFailure::Defect`] for a zero axis or tangent; those of the classifications, drops,
/// copies and trims.
///
/// Crate-private: its rails come only from the trim at creases, which keeps the sheet's
/// rails that lie on the face (`edge_on_surface`), so no caller hands it the rail off the
/// plane its tangent Defect names.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one fork routine
pub fn extend(
    k: &Kernel,
    target: &mut Brep,
    f: FaceId,
    rails: &[Rail],
    blended: &[EdgeId],
    tol: f64,
    continued_rim: Option<&std::collections::BTreeSet<EdgeId>>,
    allow_curved: bool,
) -> Result<ExtendOutcome> {
    let fills_void = continued_rim.is_some();
    // the runs of the rails off the face, in the material
    let mut runs: Vec<OffRun> = Vec::new();
    for rail in rails {
        let curve = &rail.curve;
        let all = curve.natural_interval();
        let classes = classify_free_curve_on_face(k, target, f, curve, all, tol, true)?;
        let n_classes = classes.len();
        for (ci, class) in classes.iter().enumerate() {
            if class.mid != PointClassType::Unknown {
                continue;
            }
            let mut run = class.interval;
            let mut start_class = class.start;
            let mut end_class = class.end;
            // A crease on a continued cliff that meets the rim tangentially (such as a torus
            // round tangent to the top face) stays within `tol` of the rim edge for a short
            // tip before the exact rail endpoint, so `classify_free_curve_on_face` marks that
            // tip as `Edge` on the rim. Absorb leading/trailing rim-edge tips back to the
            // curve's exact ends so the extension meets the imprinted rim edge without a gap.
            if let Some(rim) = continued_rim {
                let on_rim_edge = |(pc, id): (PointClassType, Option<EdgeId>)| match pc {
                    PointClassType::Edge => id.is_some_and(|edge_id| rim.contains(&edge_id)),
                    PointClassType::Vertex => true,
                    _ => false,
                };
                if let (PointClassType::Edge, Some(e)) = start_class {
                    if rim.contains(&e) && ci > 0 {
                        let mut k0 = ci;
                        while k0 > 0 {
                            let Some(prev) = classes.get(k0 - 1) else {
                                break;
                            };
                            if prev.mid == PointClassType::Edge
                                && on_rim_edge(prev.start)
                                && on_rim_edge(prev.end)
                            {
                                k0 -= 1;
                            } else {
                                break;
                            }
                        }
                        if k0 == 0 {
                            if let Some(first) = classes.first() {
                                run = Extent1d::from_min_max(first.interval.min(), run.max());
                                start_class = match first.start {
                                    (PointClassType::Edge, Some(e0)) if rim.contains(&e0) => {
                                        (PointClassType::Edge, Some(e0))
                                    }
                                    _ => (PointClassType::Edge, Some(e)),
                                };
                            }
                        }
                    }
                }
                if let (PointClassType::Edge, Some(e)) = end_class {
                    if rim.contains(&e) && ci + 1 < n_classes {
                        let mut k1 = ci + 1;
                        while k1 < n_classes {
                            let Some(next) = classes.get(k1) else {
                                break;
                            };
                            if next.mid == PointClassType::Edge
                                && on_rim_edge(next.start)
                                && on_rim_edge(next.end)
                            {
                                k1 += 1;
                            } else {
                                break;
                            }
                        }
                        if k1 == n_classes {
                            if let Some(last) = classes.last() {
                                run = Extent1d::from_min_max(run.min(), last.interval.max());
                                end_class = match last.end {
                                    (PointClassType::Edge, Some(e1)) if rim.contains(&e1) => {
                                        (PointClassType::Edge, Some(e1))
                                    }
                                    _ => (PointClassType::Edge, Some(e)),
                                };
                            }
                        }
                    }
                }
            }
            let a = curve.evaluate_point(k, run.min())?;
            let bb = curve.evaluate_point(k, run.max())?;
            if a.distance(bb) <= tol {
                continue;
            }
            let mid = curve.evaluate_point(k, run.evaluate(0.5))?;
            let (inside, _) = in_material(k, target, mid)?;
            if inside == fills_void {
                continue;
            }
            let mut off = curve.copy(k)?;
            if run != off.natural_interval() {
                let mut trim = run;
                off.trim(k, &mut trim, TrimMode::Notify)?;
            }
            let mut piece = OffRun {
                curve: off,
                ends: [a, bb],
                vertices: [None, None],
                crosses: [None, None],
            };
            let classes_at = [start_class, end_class];
            let params = [run.min(), run.max()];
            for (slot, (&t, &(pc, cross))) in params.iter().zip(classes_at.iter()).enumerate() {
                let near = EFF_ZERO_SQRT * smos_max(1.0, all.length());
                let rail_end = if (t - all.min()).abs() <= near {
                    Some((rail.start, rail.start_point))
                } else if (t - all.max()).abs() <= near {
                    Some((rail.end, rail.end_point))
                } else {
                    None
                };
                let end = piece.ends.get(slot).copied().unwrap_or(Vec3::UNDEF);
                if pc == PointClassType::Edge
                    && cross.is_some_and(|e| {
                        allow_curved || continued_rim.is_some_and(|rim| rim.contains(&e))
                    })
                {
                    if let Some(crossing) = piece.crosses.get_mut(slot) {
                        *crossing = cross;
                    }
                    continue;
                }
                match rail_end {
                    Some((v, p)) if p.distance(end) <= 10.0 * tol => {
                        if let Some(s) = piece.vertices.get_mut(slot) {
                            *s = Some(v);
                        }
                    }
                    _ => {
                        if pc == PointClassType::Edge {
                            if let Some(s) = piece.crosses.get_mut(slot) {
                                *s = cross;
                            }
                        }
                    }
                }
                if piece.vertices.get(slot).copied().flatten().is_none()
                    && piece.crosses.get(slot).copied().flatten().is_none()
                {
                    return Ok(ExtendOutcome::Refused(
                        "Fillet Error: a blend's rail runs off a face into the material across a vertex of the face",
                    ));
                }
            }
            runs.push(piece);
        }
    }
    if runs.is_empty() {
        return Ok(ExtendOutcome::Extended(Vec::new()));
    }

    let surface =
        face::p2::surface(target, f)?.ok_or_else(|| input_missing(OverflowInput::FaceSurface))?;
    let ext_surf = match plane_of(k, surface)? {
        Some((at, normal)) => {
            let (x, y) = plane_axes(normal)?;
            ExtendSurface::Planar { at, normal, x, y }
        }
        None if allow_curved => {
            let cloned = if fills_void {
                if let Some(ContinuedWall::Cone {
                    origin,
                    axis,
                    radius,
                    tan_angle,
                    ..
                }) = ContinuedWall::of(k, target, f)?
                {
                    let mut pts = Vec::new();
                    for r in &runs {
                        pts.push(r.ends[0]);
                        pts.push(r.ends[1]);
                        let ivl = r.curve.natural_interval();
                        pts.push(r.curve.evaluate_point(k, ivl.evaluate(0.5))?);
                    }
                    continued_cone_covering(
                        k, target, f, origin, axis, radius, tan_angle, &pts, tol,
                    )?
                } else {
                    surface.clone_for_evaluation()?
                }
            } else {
                surface.clone_for_evaluation()?
            };
            let natural = cloned.natural_uv_domain_with_nurb(k)?;
            let (fu0, fu1) = face::p2::faceuses(target, f)?;
            let same_fu = [fu0, fu1].into_iter().flatten().find(|&fu| {
                target
                    .faceuse(fu)
                    .is_ok_and(|rec| rec.orientation == OrientType::Same)
            });
            let Some(same_fu) = same_fu else {
                return Ok(ExtendOutcome::Refused(
                    "Fillet Error: a curved face to extend has no naturally oriented faceuse",
                ));
            };
            let same_fu_eus = eu1::faceuse_edgeuses(target, same_fu, false, None)?;
            ExtendSurface::Curved {
                surface: Box::new(cloned),
                natural,
                same_fu_eus,
            }
        }
        None => {
            return Ok(ExtendOutcome::Refused(
                "Fillet Error: a blend's rail runs past the boundary of a face that is not planar into the material",
            ));
        }
    };
    let make_ext = |ext_surf: &ExtendSurface| -> Result<Extension> {
        match ext_surf {
            ExtendSurface::Planar { at, normal, .. } => Ok(Extension::new(*at, *normal)),
            ExtendSurface::Curved { surface, .. } => {
                Ok(Extension::on_surface(surface.clone_for_evaluation()?))
            }
        }
    };
    let face_edges = face::p4::edges(target, f, None, false, None)?;

    let run = |i: usize| -> Result<&OffRun> { runs.get(i).ok_or_else(|| null_defect(CHAIN_RUNS)) };
    let mut extensions = Vec::new();
    // the chains of runs, joined at the sheet's vertices; each run once
    let mut used = vec![false; runs.len()];
    for r0 in 0..runs.len() {
        if used.get(r0).copied().unwrap_or(true) {
            continue;
        }
        // the chain as (run, reversed) pairs, its ends the first run's start and the last
        // run's end
        let mut chain: Vec<(usize, bool)> = vec![(r0, false)];
        if let Some(u) = used.get_mut(r0) {
            *u = true;
        }
        for side in 0..2 {
            loop {
                let (at_run, at_rev) = if side == 0 {
                    chain.last().copied()
                } else {
                    chain.first().copied()
                }
                .ok_or_else(|| null_defect(CHAIN_RUNS))?;
                let end = if side == 0 {
                    usize::from(!at_rev)
                } else {
                    usize::from(at_rev)
                };
                let Some(v) = run(at_run)?.vertices.get(end).copied().flatten() else {
                    break;
                };
                let mut next = None;
                for (q, other) in runs.iter().enumerate() {
                    if used.get(q).copied().unwrap_or(true) {
                        continue;
                    }
                    if other.vertices[0] == Some(v) {
                        next = Some((q, side != 0));
                        break;
                    }
                    if other.vertices[1] == Some(v) {
                        next = Some((q, side == 0));
                        break;
                    }
                }
                let Some((q, rev)) = next else {
                    break;
                };
                if let Some(u) = used.get_mut(q) {
                    *u = true;
                }
                if side == 0 {
                    chain.push((q, rev));
                } else {
                    chain.insert(0, (q, rev));
                }
            }
        }
        // the chain's two ends: [0] its start, [1] its end
        let &(first, first_rev) = chain.first().ok_or_else(|| null_defect(CHAIN_RUNS))?;
        let &(last, last_rev) = chain.last().ok_or_else(|| null_defect(CHAIN_RUNS))?;
        let (rf, rl) = (run(first)?, run(last)?);
        let ends = [pick(&rf.ends, first_rev), pick(&rl.ends, !last_rev)];
        let verts = [pick(&rf.vertices, first_rev), pick(&rl.vertices, !last_rev)];
        let crosses = [pick(&rf.crosses, first_rev), pick(&rl.crosses, !last_rev)];
        if verts[0].is_some() && verts[0] == verts[1] {
            return Ok(ExtendOutcome::Refused(
                "Fillet Error: a blend's rail runs all round past a face's boundary into the material",
            ));
        }
        // where each end meets the face's boundary: its crossing, or its side line's end on
        // the face
        let mut sides: [Option<EdgeId>; 2] = [None, None];
        let mut feet: [Option<VertexId>; 2] = [None, None];
        for ((cross, &end), (side, foot_slot)) in crosses
            .iter()
            .zip(ends.iter())
            .zip(sides.iter_mut().zip(feet.iter_mut()))
        {
            if cross.is_some() {
                continue;
            }
            match side_line_through(k, target, f, end, blended, 10.0 * tol)? {
                Some((s, foot)) => {
                    *side = Some(s);
                    *foot_slot = Some(foot);
                }
                None => {
                    return Ok(ExtendOutcome::Refused(
                        "Fillet Error: a blend's rail past a face's boundary ends off the lines of the face's side edges",
                    ));
                }
            }
        }
        // The ways round the face's boundary from the chain's end to its start: from a foot
        // vertex, or from a crossing to either end of the edge crossed, on along edges that
        // are neither blended nor side edges, to the start's foot or crossed edge.
        let mut ways: Vec<Way> = Vec::new();
        let mut starts: Vec<VertexId> = Vec::new();
        match (feet[1], crosses[1]) {
            (Some(foot), _) => starts.push(foot),
            (None, Some(c)) => {
                let (s, t) = ends_of(target, c)?;
                starts.push(s);
                starts.push(t);
            }
            (None, None) => {
                return Err(null_defect(
                    "a chain's end neither crosses the face's boundary nor has a side line's \
                     foot: an end that crosses no edge either finds its side line's foot or \
                     the extension is refused before the ways are walked",
                ))
            }
        }
        let touches = |e: EdgeId, v: VertexId| -> Result<bool> {
            let (s, t) = ends_of(target, e)?;
            Ok(s == v || t == v)
        };
        for &start in &starts {
            // a start edge's own direction, from a foot: each edge at it
            let mut firsts: Vec<Option<EdgeId>> = Vec::new();
            if feet[1].is_some() {
                for &e in &face_edges {
                    if Some(e) != sides[0]
                        && Some(e) != sides[1]
                        && !blended.contains(&e)
                        && touches(e, start)?
                    {
                        firsts.push(Some(e));
                    }
                }
            } else {
                firsts.push(None); // leaving the crossed edge at `start`
            }
            for first_edge in firsts {
                let mut way = Way {
                    edges: Vec::new(),
                    verts: vec![start],
                };
                let mut at_v = start;
                let mut from = if first_edge.is_none() {
                    crosses[1]
                } else {
                    None
                };
                let mut next = first_edge;
                let mut done = false;
                let mut steps = 0;
                while steps <= face_edges.len() && !done {
                    steps += 1;
                    // arrived: at the start's foot, or at an end of the edge the start
                    // crosses
                    if next.is_none() {
                        let at_foot = feet[0] == Some(at_v);
                        let at_cross = match (crosses[0], from) {
                            (Some(c0), Some(fr)) => fr != c0 && touches(c0, at_v)?,
                            _ => false,
                        };
                        if at_foot || at_cross {
                            done = true;
                            break;
                        }
                    }
                    if next.is_none() {
                        for &e in &face_edges {
                            if Some(e) == from
                                || Some(e) == sides[0]
                                || Some(e) == sides[1]
                                || blended.contains(&e)
                                || Some(e) == crosses[1]
                                || !touches(e, at_v)?
                            {
                                continue;
                            }
                            if next.is_some() {
                                next = None; // a branch: no one way
                                break;
                            }
                            next = Some(e);
                        }
                        if next.is_none() {
                            break;
                        }
                    }
                    let Some(e) = next else {
                        break;
                    };
                    if crosses[0] == Some(e) {
                        done = true; // the start's crossing lies on this edge
                        break;
                    }
                    way.edges.push(e);
                    at_v = edge::other_vertex(target, e, Some(at_v))?
                        .ok_or_else(|| input_missing(OverflowInput::EdgeOtherVertex))?;
                    way.verts.push(at_v);
                    from = Some(e);
                    next = None;
                }
                if done {
                    ways.push(way);
                }
            }
        }

        // Not the fork's (SolidCraft #27668): no way round, and one of the two side edges
        // itself runs from one end's foot to the other's (an end rib of a blend left open
        // at an end of mixed convexity, on the end face continued into the material: from
        // its rail's end on the side edge's line continued, to its other rail's end on the
        // line of the end face's edge with the blend's other face; the two edges meet at
        // the blended edge's end): the way is back along that side edge
        if ways.is_empty() {
            if let (Some(f0), Some(f1)) = (feet[0], feet[1]) {
                for side in sides.iter().flatten() {
                    let (s, t) = ends_of(target, *side)?;
                    if f0 != f1 && ((s == f1 && t == f0) || (s == f0 && t == f1)) {
                        ways.push(Way {
                            edges: vec![*side],
                            verts: vec![f1, f0],
                        });
                        break;
                    }
                }
            }
        }

        // the chain's curves, as the loop runs, into a new candidate
        let chain_loop = |ext: &mut Extension| -> Result<()> {
            for &(r, rev) in &chain {
                let piece = run(r)?;
                let copy = piece.curve.copy(k)?;
                add_curve(
                    k,
                    &mut ext.lp,
                    copy,
                    pick(&piece.ends, rev),
                    pick(&piece.ends, !rev),
                )?;
            }
            Ok(())
        };
        let mut candidates: Vec<Extension> = Vec::new();
        // Both ends crossing one edge: back along that edge between them, either way round
        // it when it closes on itself (a pin's rim under a bar's bottom), or the one way
        // along it.
        if let (Some(c0), Some(c1)) = (crosses[0], crosses[1]) {
            if c0 == c1 {
                let arcs = edge_arcs(k, target, c1, ends[1], ends[0], tol)?;
                for arc in arcs {
                    let mut ext = make_ext(&ext_surf)?;
                    chain_loop(&mut ext)?;
                    let mut boundary: Vec<(EdgeId, usize)> = Vec::new();
                    let mut from = ends[1];
                    for piece in arc {
                        let (a, bb) = curve_ends(k, &piece)?;
                        let to = if a.distance(from) <= bb.distance(from) {
                            bb
                        } else {
                            a
                        };
                        let idx = ext.lp.len();
                        add_curve(k, &mut ext.lp, piece, from, to)?;
                        boundary.push((c1, idx));
                        ext.along_pieces.push((from, to));
                        from = to;
                    }
                    let accepted = match &ext_surf {
                        ExtendSurface::Planar { at, normal, x, y } => takes_off(
                            k,
                            target,
                            &ext,
                            &runs,
                            &chain,
                            (*at, *normal, *x, *y),
                            blended,
                            fills_void,
                        )?,
                        ExtendSurface::Curved {
                            surface,
                            natural,
                            same_fu_eus,
                        } => {
                            if let Some(ccw) = takes_off_on_surface(
                                k,
                                target,
                                &ext,
                                &runs,
                                &chain,
                                surface,
                                natural,
                                same_fu_eus,
                                &boundary,
                                blended,
                                fills_void,
                            )? {
                                if !ccw {
                                    reverse_loop(&mut ext.lp);
                                }
                                true
                            } else {
                                false
                            }
                        }
                    };
                    if accepted {
                        candidates.push(ext);
                    }
                }
            }
        }
        // each way's loop; the one whose inside beside the chain lies in the material
        for way in &ways {
            if continued_rim.is_some_and(|rim| way.edges.iter().any(|e| !rim.contains(e))) {
                continue;
            }
            let mut ext = make_ext(&ext_surf)?;
            chain_loop(&mut ext)?;
            let mut boundary: Vec<(EdgeId, usize)> = Vec::new();
            // the end to the way's first vertex
            let here = ends[1];
            let first_v = way.verts.first().ok_or_else(|| null_defect(WAY_VERTS))?;
            let first_p = vertex::point(target, *first_v)?;
            if here.distance(first_p) > tol {
                let piece = if let Some(c) = crosses[1] {
                    edge_piece(k, target, c, here, first_p, tol)?
                } else {
                    let line = Curve::from(BSplineCurve::create_line_segment(3, here, first_p)?);
                    ext.foot_runs.push(line.copy(k)?);
                    Some(line)
                };
                if let Some(piece) = piece {
                    let idx = ext.lp.len();
                    add_curve(k, &mut ext.lp, piece, here, first_p)?;
                    if let Some(c) = crosses[1] {
                        boundary.push((c, idx));
                    }
                }
                if crosses[1].is_some() {
                    ext.along_pieces.push((here, first_p));
                }
            }
            for (i, &e) in way.edges.iter().enumerate() {
                let curve = edge_curve(k, target, e)?;
                let (va, vb) = (
                    way.verts.get(i).ok_or_else(|| null_defect(WAY_VERTS))?,
                    way.verts.get(i + 1).ok_or_else(|| null_defect(WAY_VERTS))?,
                );
                let (pa, pb) = (vertex::point(target, *va)?, vertex::point(target, *vb)?);
                let idx = ext.lp.len();
                add_curve(k, &mut ext.lp, curve, pa, pb)?;
                boundary.push((e, idx));
                ext.along.push(e);
            }
            // the way's last vertex to the start
            let last_v = way.verts.last().ok_or_else(|| null_defect(WAY_VERTS))?;
            let last_p = vertex::point(target, *last_v)?;
            if last_p.distance(ends[0]) > tol {
                let piece = if let Some(c) = crosses[0] {
                    edge_piece(k, target, c, last_p, ends[0], tol)?
                } else {
                    let line = Curve::from(BSplineCurve::create_line_segment(3, last_p, ends[0])?);
                    ext.foot_runs.push(line.copy(k)?);
                    Some(line)
                };
                if let Some(piece) = piece {
                    let idx = ext.lp.len();
                    add_curve(k, &mut ext.lp, piece, last_p, ends[0])?;
                    if let Some(c) = crosses[0] {
                        boundary.push((c, idx));
                    }
                }
                if crosses[0].is_some() {
                    ext.along_pieces.push((last_p, ends[0]));
                }
            }
            let accepted = match &ext_surf {
                ExtendSurface::Planar { at, normal, x, y } => takes_off(
                    k,
                    target,
                    &ext,
                    &runs,
                    &chain,
                    (*at, *normal, *x, *y),
                    blended,
                    fills_void,
                )?,
                ExtendSurface::Curved {
                    surface,
                    natural,
                    same_fu_eus,
                } => {
                    if let Some(ccw) = takes_off_on_surface(
                        k,
                        target,
                        &ext,
                        &runs,
                        &chain,
                        surface,
                        natural,
                        same_fu_eus,
                        &boundary,
                        blended,
                        fills_void,
                    )? {
                        if !ccw {
                            reverse_loop(&mut ext.lp);
                        }
                        true
                    } else {
                        false
                    }
                }
            };
            if accepted {
                candidates.push(ext);
            }
        }
        if candidates.len() != 1 {
            return Ok(ExtendOutcome::Refused(
                "Fillet Error: a blend's rail past a face's boundary does not close on the face in one way",
            ));
        }
        extensions.extend(candidates);
    }
    Ok(ExtendOutcome::Extended(extensions))
}

/// The fork's `fTakesOff` of `sm_Extend`: whether a candidate loop's inside, beside the
/// chain's middle, lies in the material, on the side of the chain the blend takes off
/// (toward the blended edge's nearest point, seen in the plane: the material may lie on
/// both sides, a lip over the end).
#[allow(clippy::too_many_arguments)]
fn takes_off(
    k: &Kernel,
    target: &mut Brep,
    ext: &Extension,
    runs: &[OffRun],
    chain: &[(usize, bool)],
    (at, normal, x, y): (Point3, Vec3, Vec3, Vec3),
    blended: &[EdgeId],
    fills_void: bool,
) -> Result<bool> {
    let mut uv = Vec::new();
    loop_polygon(k, &ext.lp, at, x, y, &mut uv)?;
    let area = twice_area(&uv);
    let &(r, rev) = chain.first().ok_or_else(|| null_defect(CHAIN_RUNS))?;
    let mid_run = runs.get(r).ok_or_else(|| null_defect(CHAIN_RUNS))?;
    let ivl = mid_run.curve.natural_interval();
    let d = mid_run
        .curve
        .evaluate(k, ivl.evaluate(0.5), 1, true, false)?;
    let [p, d1, ..] = *d.as_slice() else {
        return Err(defect(
            "a run's curve evaluated with one derivative gives no derivative: a curve's \
             evaluation returns its point and each derivative asked for",
        ));
    };
    let tan = if rev { -d1 } else { d1 };
    let len = mid_run.ends[0].distance(mid_run.ends[1]);
    let inward = normal.cross(tan).unitize().map_err(|e| {
        Failure::new(
            OP,
            BlendFailure::Defect {
                why: "a run's tangent at its middle is zero or parallel to its face's normal: the \
                      run is a piece of a rail of the executive's sheet, which the fillet trace \
                      builds as a regular curve (its tangent never vanishes), on the face's plane \
                      over more than the tolerance, so its tangent is nonzero and in the plane",
            },
        )
        .caused_by(e)
        .into_error()
    })?; // left of the run in the plane, as the loop runs
    let side = if area > 0.0 { 1.0 } else { -1.0 };
    // the probe a hundredth of the run's length beside it lands on or past the loop's far
    // side when the loop is narrower than that (a rail just past a wall's foot: the strip
    // between them): keep it within half the loop's width across the run, measured on the
    // loop's own points
    let mut step = 0.01 * len;
    let rel = p - at;
    let (pu, pv) = (rel.dot(x), rel.dot(y));
    let (iu, iv) = (inward.dot(x) * side, inward.dot(y) * side);
    let width = uv
        .iter()
        .map(|q| (q.x - pu) * iu + (q.y - pv) * iv)
        .fold(0.0_f64, f64::max);
    if width > 0.0 {
        step = step.min(0.5 * width);
    }
    let probe = p + inward * (side * step);
    let location = material_location(k, target, probe)?;
    let mut belongs = location
        == if fills_void {
            MaterialLocation::Outside
        } else {
            MaterialLocation::Inside
        };
    let mut nearest = BIG_DOUBLE;
    let mut toward = Vec3::UNDEF;
    for &e in blended {
        let curve =
            edge::curve(target, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
        let dropped = curve.drop_point(
            k,
            &edge::interval(target, e)?,
            p,
            None,
            BIG_DOUBLE,
            None,
            SolverOperation::Minimize,
        )?;
        if !dropped.success || dropped.distance >= nearest {
            continue;
        }
        nearest = dropped.distance;
        toward = curve.evaluate_point(k, dropped.parameter)?;
    }
    if nearest == BIG_DOUBLE {
        return Err(SolidError::blend(
            OP,
            BlendFailure::NoBlendedEdgeNearExtension,
        ));
    }
    let mut off = toward - p;
    off = off - normal * off.dot(normal);
    if off.dot(inward) * side <= 0.0 {
        belongs = false;
    }
    Ok(belongs)
}

/// Curved-surface counterpart of [`takes_off`]: establishes loop orientation exactly from the
/// parent face's `OrientType::Same` boundary edgeuses ([`curved_loop_ccw`]), steps onto `surface`
/// beside the chain's middle (rejecting the candidate if the probe does not drop onto `surface`),
/// and checks that the step lies in the material and on the blended edge's side of the chain.
///
/// Returns `Ok(Some(ccw))` when accepted (where `ccw` is `true` if `ext.lp` is already
/// anticlockwise w.r.t. `surface`'s natural normal), or `Ok(None)` when rejected.
#[allow(clippy::too_many_arguments)]
fn takes_off_on_surface(
    k: &Kernel,
    target: &mut Brep,
    ext: &Extension,
    runs: &[OffRun],
    chain: &[(usize, bool)],
    surface: &Surface,
    natural: &Extent2d,
    same_fu_eus: &[EdgeuseId],
    boundary: &[(EdgeId, usize)],
    blended: &[EdgeId],
    fills_void: bool,
) -> Result<Option<bool>> {
    if loop_wraps_periodic(k, surface, natural, &ext.lp, target.tolerance())? {
        return Ok(None);
    }
    let Some(ccw) = curved_loop_ccw(k, target, same_fu_eus, boundary, &ext.lp)? else {
        return Ok(None);
    };
    // Probe the chain's longest run so a short end-cap closing edge does not mask the main
    // fillet crease when judging which side of the chain faces the blended edge (#33398).
    let mut best: Option<(f64, usize, bool)> = None;
    for &(idx, rv) in chain {
        let run = runs.get(idx).ok_or_else(|| null_defect(CHAIN_RUNS))?;
        let chord = run.ends[0].distance(run.ends[1]);
        if best.is_none_or(|(len, _, _)| chord > len) {
            best = Some((chord, idx, rv));
        }
    }
    let Some((_, r, rev)) = best else {
        return Err(null_defect(CHAIN_RUNS));
    };
    let mid_run = runs.get(r).ok_or_else(|| null_defect(CHAIN_RUNS))?;
    let ivl = mid_run.curve.natural_interval();
    let d = mid_run
        .curve
        .evaluate(k, ivl.evaluate(0.5), 1, true, false)?;
    let [p, d1, ..] = *d.as_slice() else {
        return Err(defect(
            "a run's curve evaluated with one derivative gives no derivative: a curve's \
             evaluation returns its point and each derivative asked for",
        ));
    };
    let dropped_p = surface.drop_point::<NoObject>(k, p, natural, &DropPointOptions::default())?;
    if !dropped_p.success {
        return Ok(None);
    }
    let normal = surface
        .evaluate_normal(k, dropped_p.result_uv, Side::Left, Side::Left)?
        .unitize()
        .map_err(|e| {
            Failure::new(
                OP,
                BlendFailure::Defect {
                    why: "curved extension surface normal vanished at run midpoint",
                },
            )
            .caused_by(e)
            .into_error()
        })?;
    let tan = if rev { -d1 } else { d1 };
    let len = mid_run.ends[0].distance(mid_run.ends[1]);
    let Ok(inward) = normal.cross(tan).unitize() else {
        return Ok(None);
    };
    let side = if ccw { 1.0 } else { -1.0 };
    let mut step = 0.01 * len;
    if let Some(rest) = ext.lp.get(chain.len()..) {
        for c in rest {
            let dropped = c.curve.drop_point(
                k,
                &c.curve.natural_interval(),
                p,
                None,
                BIG_DOUBLE,
                None,
                SolverOperation::Minimize,
            )?;
            if dropped.success && dropped.distance > 0.0 {
                step = step.min(0.5 * dropped.distance);
            }
        }
    }
    let raw_probe = p + inward * (side * step);
    let dropped_probe =
        surface.drop_point::<NoObject>(k, raw_probe, natural, &DropPointOptions::default())?;
    if !dropped_probe.success {
        return Ok(None);
    }
    let probe = surface.evaluate_point(k, dropped_probe.result_uv)?;
    let location = material_location(k, target, probe)?;
    let mut belongs = location
        == if fills_void {
            MaterialLocation::Outside
        } else {
            MaterialLocation::Inside
        };
    let mut nearest = BIG_DOUBLE;
    let mut toward = Vec3::UNDEF;
    for &e in blended {
        let curve =
            edge::curve(target, e)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
        let dropped = curve.drop_point(
            k,
            &edge::interval(target, e)?,
            p,
            None,
            BIG_DOUBLE,
            None,
            SolverOperation::Minimize,
        )?;
        if !dropped.success || dropped.distance >= nearest {
            continue;
        }
        nearest = dropped.distance;
        toward = curve.evaluate_point(k, dropped.parameter)?;
    }
    if nearest == BIG_DOUBLE {
        return Err(SolidError::blend(
            OP,
            BlendFailure::NoBlendedEdgeNearExtension,
        ));
    }
    let mut off = toward - p;
    off = off - normal * off.dot(normal);
    if off.dot(inward) * side <= 0.0 {
        belongs = false;
    }
    Ok(belongs.then_some(ccw))
}

/// `sm_MakeExtensionFace`: the face on the plane through `ext.at` square to `ext.normal`
/// (or on `ext.surface` for a curved extension) bounded by `ext`'s loop (whose curves it takes),
/// in `b`'s infinite region: the plane over the loop's box, notified through `env` (a hundredth
/// of its diagonal and ten tolerances more), the loop anticlockwise.
///
/// Crate-private: its extensions come only from [`extend`], whose loops hold their chain's
/// runs and whose normals are unit (from [`plane_of`]), so no caller builds the empty loop or
/// zero normal its Defects name.
///
/// # Errors
/// A [`BlendFailure::Defect`] for an empty loop or a zero axis; those of
/// `MakeFaceWithCurves`.
pub fn make_extension_face(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    mut ext: Extension,
    tol: f64,
) -> Result<FaceId> {
    let (surface, natural) = if let Some(surface) = ext.surface.take() {
        if ext.lp.is_empty() {
            return Err(defect("a curved extension's loop is empty"));
        }
        let natural = surface.natural_uv_domain_with_nurb(k)?;
        (surface, natural)
    } else {
        let (x, y) = plane_axes(ext.normal)?;
        // the loop's points in the plane's coordinates, in its order: its box and signed area
        let mut uv = Vec::new();
        loop_polygon(k, &ext.lp, ext.at, x, y, &mut uv)?;
        let Some(&p0) = uv.first() else {
            return Err(defect(
                "an extension's loop gives no points: only `extend` (crate-private) builds an \
                 extension, its loop starting with its chain's runs (a chain holds at least one), \
                 each sampled at 16 points",
            ));
        };
        let mut bbox = Extent2d::from_points(p0, p0);
        for &p in &uv {
            bbox.add_point(p);
        }
        let area = twice_area(&uv);
        if area < 0.0 {
            reverse_loop(&mut ext.lp);
        }
        let margin = 0.01 * bbox.size().length() + 10.0 * tol;
        let domain = Extent2d::from_bounds(
            bbox.min().x - margin,
            bbox.min().y - margin,
            bbox.max().x + margin,
            bbox.max().y + margin,
        );
        let plane = Plane::new(ext.at, x, y, Vec2::new(1.0, 1.0), &domain);
        let surface = Surface::from(plane);
        let natural = surface.natural_uv_domain_with_nurb(k)?;
        (surface, natural)
    };
    let input = FaceCurvesInput {
        loops: vec![ext.lp.len()],
        curves_3d: Some(ext.lp.iter().map(|c| Some(c.curve.clone())).collect()),
        uv_curves: None,
        orientations: ext.lp.iter().map(|c| c.orient).collect(),
        loop_points: Vec::new(),
    };
    let region_id = b.infinite_region();
    let key_of = env.key_of;
    let face_ref = |f: FaceId| key_of(EntityRef::Face(f));
    let made = make_face_with_curves(
        k,
        b,
        region_id,
        input,
        surface,
        &natural,
        OrientType::Same,
        None,
        &face_ref,
        env,
    )?;
    made.face.ok_or_else(|| {
        null_defect(
            "making the extension face from its loop succeeded without a face: \
             `MakeFaceWithCurves` hands back the face its face construction made, which \
             fails where it makes none",
        )
    })
}
