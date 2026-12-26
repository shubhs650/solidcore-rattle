// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A sheet's side extended across a curved face and the plane faces beside it, so the edges
//! they share stay one edge each ([`extended_side`]): an arch on straight legs, whose legs the
//! skin makes planes (`sweep::skin_flat_walls`) and whose top is a B-spline.
//!
//! Not upstream. The curved face is extended past the side as one face is
//! ([`Surface::extended_by_distance`]); each seam it shares with a plane beside it runs on, as
//! a straight row does under every continuation, to a new corner on the seam's own line; and
//! each plane's trim grows in its plane until its edge on that side passes through that corner
//! ([`crate::topology::brep::trim_extend`], `Move::Through`). The faces are built again in a
//! new body and stitched, so each seam is one edge again.
//!
//! Deviations: none (no upstream counterpart). No recursion.
pub(crate) use ::solidcore_brep5::topology::brep::side_extend::*;
use crate::methods::*;

use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::USE_DEFAULT;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3};
use crate::query::api_queries::edge_closest_point;
use crate::surface::extend::Continuity;
use crate::surface::side::BoxSide;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1::{edges as brep_edges, faces as brep_faces};
use crate::topology::brep::p3::new_brep;
use crate::topology::brep::p4::stitch_faces;
use crate::topology::brep::sheet::face_on;
use crate::topology::brep::trim_extend::{build_into, grown, Built, Move};
use crate::topology::brep::validation::{check_brep_with_keys, CheckLevel};
use crate::topology::face::p2 as fp2;
use crate::topology::face::p4::edges as face_edges;
use crate::topology::loopuse::notify_ref;
use crate::topology::{Brep, EdgeId, FaceId};

/// The sheet `b` with the side its edge `e` (of face `f`) runs along extended `distance` as
/// `how` says, across one curved face and the plane faces beside it, the seams they share kept
/// one edge each (module docs): `None` where the distance is below the side's resolution (no
/// extension), as [`Surface::extended_by_distance`]. `b` is unchanged.
///
/// The edge may be the curved face's (all of one side of its whole box) or a plane's beside it
/// (the edge that meets the seam). Either way the distance is met on the curved face, at the
/// middle of its side, as a one-face extension meets it, and the planes follow: each grows
/// until its edge on that side passes through the corner the curved face's seam has run on to.
/// Where the walls stand square to the section (an arch's walls ruled straight across) every
/// corner moves by exactly the distance. On a tapered wall a leg moves by its seam's own
/// extension, which may differ a little from the distance met at the curved face's middle.
///
/// # Errors
///
/// - `InvalidInput`: a distance not finite and positive; `e` not an edge of `f`;
/// - `Unsupported`: a plane's edge that does not run on into a curved face; a curved face that
///   is not a B-spline on its whole box with one loop; an edge that is not all of one side; a
///   seam beside the curved face shared with another curved face (more than one curved face,
///   not supported yet), or with a plane already met (a ring); faces beyond the curved face and
///   the planes beside it (not supported yet); a plane's edge on the side that is not straight
///   or that its carried neighbour does not take through the corner
///   (`trim_extend::extend_trim_through`'s refusals); a result that is not valid;
/// - those of the extension, the trim, the face constructors and the stitch.
pub fn extended_side(
    k: &mut Kernel,
    b: &Brep,
    f: FaceId,
    e: EdgeId,
    how: Continuity,
    distance: f64,
) -> Result<Option<SideExtension>> {
    if !(distance.is_finite() && distance > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "a distance not finite and positive",
        ));
    }
    if !face_edges(b, f, None, false, None)?.contains(&e) {
        return Err(SolidError::invalid_input(OP, "an edge not of the face"));
    }
    let on = near(b);
    let (c, ce) = curved_of(b, f, e, on)?;

    // the curved face: a B-spline on its whole box, one loop, and the side its edge runs along
    let surf = fp2::surface(b, c)?
        .cloned()
        .ok_or_else(|| SolidError::invalid_input(OP, "a face without a surface"))?;
    if !matches!(surf.kind(), SurfaceKind::BSpline(_)) {
        return Err(unsupported(
            "a curved face that is not a B-spline (not supported yet)",
        ));
    }
    let dom = fp2::uv_domain(b, c)?;
    if !surf.is_whole_box(k, &dom)? || fp2::loops(b, c, false, None)?.len() != 1 {
        return Err(unsupported(
            "a curved face that is not its surface's whole box with one loop",
        ));
    }
    let c_edges = face_edges(b, c, None, false, None)?;
    let mut grow = None;
    for s in BoxSide::ALL {
        let mut all = true;
        for t in [0.0, 0.5, 1.0] {
            let p = surf.evaluate_point(k, s.point(&dom, t))?;
            all = all && on_edge(k, b, ce, p, on);
        }
        if all {
            grow = Some(s);
            break;
        }
    }
    let s = grow.ok_or_else(|| unsupported("an edge that is not all of one side"))?;

    // the planes beside it, across the side's ends: each with its seam and its edge on the side
    let mut legs: Vec<(BoxSide, EdgeId, FaceId, EdgeId)> = Vec::new();
    for t in across(s) {
        let Some(seam) = side_edge(k, b, &surf, &dom, t, &c_edges, on)? else {
            continue;
        };
        let others: Vec<FaceId> = faces_of(b, seam)?.into_iter().filter(|&g| g != c).collect();
        let leg = match others.as_slice() {
            [] => continue,
            [g] => *g,
            _ => return Err(unsupported("an edge of more than two faces")),
        };
        if !is_plane(b, leg)? {
            return Err(unsupported(
                "a seam shared with another curved face (not supported yet)",
            ));
        }
        if legs.iter().any(|&(_, _, l, _)| l == leg) {
            return Err(unsupported("a ring of faces round the side"));
        }
        // its edge on the grown side: the one, besides the seam, at the old corner
        let was = surf.evaluate_point(k, corner(&dom, s, t))?;
        let mut on_side = None;
        for le in face_edges(b, leg, None, false, None)? {
            if le != seam && ends(b, le)?.iter().any(|&x| (x - was).length() <= on) {
                if on_side.is_some() {
                    return Err(unsupported("a plane's corner at the seam with three edges"));
                }
                on_side = Some(le);
            }
        }
        let le = on_side.ok_or_else(|| unsupported("a plane without its edge at the corner"))?;
        legs.push((t, seam, leg, le));
    }
    let all_faces = brep_faces(b, None)?;
    if all_faces.len() != 1 + legs.len()
        || !all_faces
            .iter()
            .all(|&g| g == c || legs.iter().any(|&(_, _, l, _)| l == g))
    {
        return Err(unsupported(
            "faces beyond the curved face and the planes beside it (not supported yet)",
        ));
    }

    // the curved face extended, and each plane's trim grown through its seam's new corner
    let Some(ext) = surf.extended_by_distance(k, &dom, s, how, distance)? else {
        return Ok(None);
    };
    if ext.sides != BoxSide::ALL {
        return Err(unsupported(
            "an extension that turned the face's parameters",
        ));
    }
    let grown_surf = ext.surface;
    let new_dom = grown_surf.natural_uv_domain_with_nurb(k)?;
    let mut grown_legs = Vec::new();
    for &(t, _, leg, le) in &legs {
        let q = grown_surf.evaluate_point(k, corner(&new_dom, s, t))?;
        grown_legs.push((leg, grown(k, b, leg, le, Move::Through(q))?));
    }

    // the new body: the curved face, then the planes
    let mut nb = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    nb.set_tolerance(b.tolerance());
    let grown_eval = grown_surf.copy(k)?;
    let nc = face_on(k, &mut nb, grown_surf, &new_dom)?;
    nb.refresh_cached_topology();
    let nb_on = near(&nb);
    let nc_edges = face_edges(&nb, nc, None, false, None)?;
    // each old edge and its new edge before the stitch: the curved face's side by side
    let mut pre: Vec<(EdgeId, EdgeId)> = Vec::new();
    for t in BoxSide::ALL {
        if let (Some(old), Some(new)) = (
            side_edge(k, b, &surf, &dom, t, &c_edges, on)?,
            side_edge(k, &nb, &grown_eval, &new_dom, t, &nc_edges, nb_on)?,
        ) {
            pre.push((old, new));
        }
    }
    let mut face_map = vec![(c, nc)];
    for (leg, g) in grown_legs {
        let Built {
            face: nf, edges, ..
        } = build_into(k, &mut nb, g)?;
        face_map.push((leg, nf));
        pre.extend(edges);
    }
    // each new edge's middle, before the stitch keeps one edge of each seam
    let mut middles: Vec<(EdgeId, EdgeId, Point3)> = Vec::new();
    for (old, new) in pre {
        if middles.iter().any(|&(o, _, _)| o == old) {
            continue;
        }
        middles.push((old, new, middle(k, &nb, new)?));
    }
    let _stitched = stitch_faces(k, &mut nb, b.tolerance(), None, false)?;
    nb.refresh_cached_topology();
    let check = check_brep_with_keys(k, &mut nb, CheckLevel::Level2, &notify_ref)?;
    if !check.is_valid() {
        return Err(unsupported("the extended sheet is not valid"));
    }

    // each old edge: its new edge where it survived the stitch, else the edge through its middle
    let live = brep_edges(&nb, None)?;
    let mut edge_map = Vec::new();
    for old in brep_edges(b, None)? {
        let now = match middles.iter().find(|&&(o, _, _)| o == old) {
            Some(&(_, new, _)) if live.contains(&new) => Some(new),
            Some(&(_, _, m)) => live.iter().copied().find(|&x| on_edge(k, &nb, x, m, nb_on)),
            None => None,
        };
        edge_map.push((old, now));
    }
    Ok(Some(SideExtension {
        brep: nb,
        faces: face_map,
        edges: edge_map,
    }))
}
