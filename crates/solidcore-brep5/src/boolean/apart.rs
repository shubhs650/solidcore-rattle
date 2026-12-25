// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Solids a union joins without intersecting them: two B-reps proved apart united side by side
//! ([`union_if_apart`]) (not upstream).
//!
//! The union of two solids that lie apart is the two solids as they are: no point of either is
//! inside the other or within a tolerance of it, so no face is cut or dropped and nothing merges.
//! A boolean of them finds nothing in whatever face pairs it tries, imprints nothing, classifies
//! every face outside, and its clean-up, which visits only the intersection's edges and
//! vertices, does nothing. What it gives is the second operand's topology copied into the first,
//! then the union's whole-body tail. [`union_if_apart`] builds that without the intersection
//! work, after the same operand preparation as the boolean: both operands' self-touching edge
//! copies glued, then the manifold test the boolean takes its manifold path by.
//!
//! **The proof.** Each shell of a solid region of a B-rep gets a box that holds every face of the
//! shell within its tolerances ([`proved_face_box`]): for a face on a plane, the vertices and the
//! certified boxes of its edges' curves over intervals inside their curves' natural ones (a plane
//! region lies in the hull of its boundary); for a curved face, [`proved_bounding_box`] (the
//! certified box of its net over the face's stored UV domain, narrowed by its trims, which
//! assumes that domain holds the face, as the boolean's own face pairing does), grown by the
//! certified bound of the definition the net approximates, if it keeps one. Each box is grown by
//! the zone tolerance of twice the largest tolerance of the face, its edges and its vertices. A
//! B-rep with a face that has no such box (a curve on a surface, an offset, a blend patch), or
//! with a face no solid region's shell uses, is proved apart from nothing, and so is one whose
//! walk fails anywhere: a failed proof only sends the pair to the boolean. Two B-reps are proved
//! apart when every shell box of one lies farther than the larger of the two B-reps'
//! intersection tolerances from every shell box of the other. A solid region's material lies
//! within its outer shell's box, so neither solid then holds a point of the other, and the margin
//! is at least four times the intersection tolerance a boolean of the two works at (half the
//! smaller B-rep tolerance at most, `MergeState::with_breps`). The boxes of the shells' vertices
//! lie inside the shell boxes, so where they come within the margin the B-reps are not apart,
//! and no face box is computed.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`union_if_apart`] | `SmBrep::MergeBrep` (as `SmMerge::BooleanLists` merges a list operand), with `SmApiBooleanUnion`'s operand preparation and tail |
//!
//! Deviations: not upstream.

use crate::error::Result;
use crate::geom::extent3d::Extent3d;
use crate::geom::tol::{brep_xsect_tol_3d, SmallTopoType};
use crate::kernel::Kernel;
use crate::query::face::p1::{probe, proved_face_box};
use crate::topology::shell::ShellType;
use crate::topology::{vertex, Brep, FaceId};

pub const OP: &str = "boolean::apart";

/// The union of solids `a` and `b` (consumed), or both handed back (boxed: a B-rep is large).
#[derive(Debug)]
pub enum Apart {
    /// They were proved apart: their union, side by side.
    United(Box<Brep>),
    /// They were not: the operands, their self-touching edge copies glued (as the boolean glues
    /// them first, so the boolean finds nothing more to glue).
    NotProved(Box<Brep>, Box<Brep>),
}

/// Whether solids `a` and `b` are proved apart ([`union_if_apart`]'s conditions after the
/// gluing). Any failure of the proof gives `false`.
///
/// # Errors
/// A cancellation.
pub fn proved_apart(k: &Kernel, a: &Brep, b: &Brep) -> Result<bool> {
    let manifold = |x: &Brep| probe(crate::topology::brep::p2::is_manifold_solid(x));
    if a.tolerance().partial_cmp(&b.tolerance()) != Some(core::cmp::Ordering::Equal)
        || manifold(a)? != Some(true)
        || manifold(b)? != Some(true)
    {
        return Ok(false);
    }
    let (Some(ours), Some(theirs)) = (solid_shell_faces(k, a)?, solid_shell_faces(k, b)?) else {
        return Ok(false);
    };
    let margin = brep_xsect_tol_3d(k, a, SmallTopoType::NormalSize).max(brep_xsect_tol_3d(
        k,
        b,
        SmallTopoType::NormalSize,
    ));
    // every vertex lies in its shell's box: vertex boxes within the margin rule it out cheaply
    let (Some(near), Some(far)) = (vertex_boxes(a, &ours)?, vertex_boxes(b, &theirs)?) else {
        return Ok(false);
    };
    if !all_apart(k, &near, &far, margin)? {
        return Ok(false);
    }
    let (Some(near), Some(far)) = (shell_boxes(k, a, &ours)?, shell_boxes(k, b, &theirs)?) else {
        return Ok(false);
    };
    all_apart(k, &near, &far, margin)
}

/// Whether every box of `ours` lies farther than `margin` from every box of `theirs`: the boxes
/// swept together along x, so only boxes whose x ranges come within `margin` are compared.
///
/// # Errors
/// A cancellation, polled once per box of the sweep.
fn all_apart(k: &Kernel, ours: &[Extent3d], theirs: &[Extent3d], margin: f64) -> Result<bool> {
    // each box with its side (`theirs` or not), by least x
    let mut order: Vec<(bool, &Extent3d)> = ours
        .iter()
        .map(|x| (false, x))
        .chain(theirs.iter().map(|x| (true, x)))
        .collect();
    order.sort_by(|p, q| p.1.min().x.total_cmp(&q.1.min().x));
    for (n, &(side, a)) in order.iter().enumerate() {
        k.check_cancelled(OP)?;
        for &(other, b) in order.iter().skip(n + 1) {
            // sorted by least x: no later box comes within `margin` of `a`
            if b.min().x > a.max().x + margin {
                break;
            }
            if side != other && !a.are_disjoint(b, margin) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// The faces of each face shell of every solid region of `b`, by shell (the infinite region's
/// shells hold the same faces from outside, all lumps at once, so they are left out). `None`
/// when a solid region has a shell of another kind or a face use without face, a shell has no
/// face, some face of `b` is in none of these shells (a closed shell whose inside is no region),
/// or the walk fails.
///
/// # Errors
/// A cancellation.
pub fn solid_shell_faces(k: &Kernel, b: &Brep) -> Result<Option<Vec<Vec<FaceId>>>> {
    let infinite = b.infinite_region();
    let mut shells = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    for (id, region) in b.regions().iter() {
        if Some(id) == infinite {
            continue;
        }
        let Some(ids) = probe(region.get_shells(None, |_, _| Ok(false)))? else {
            return Ok(None);
        };
        for s in ids {
            k.check_cancelled(OP)?;
            let Some(shell) = probe(b.shell(s))? else {
                return Ok(None);
            };
            if !matches!(shell.shell_type, ShellType::Faceuse) {
                return Ok(None);
            }
            let Some(uses) = probe(shell.get_faceuses())? else {
                return Ok(None);
            };
            let mut faces = Vec::new();
            for fu in uses {
                let Some(Some(f)) = probe(b.faceuse(fu))?.map(|u| u.face) else {
                    return Ok(None);
                };
                seen.insert(f);
                faces.push(f);
            }
            if faces.is_empty() {
                return Ok(None);
            }
            shells.push(faces);
        }
    }
    let all = b.faces().iter().count();
    Ok((!shells.is_empty() && seen.len() == all).then_some(shells))
}

/// The box of each of `shells`' vertices (faces of `b`, [`solid_shell_faces`]), grown by the
/// vertices' tolerances, for the shells that have vertices; it lies inside that shell's box
/// ([`shell_boxes`]). `None` when the walk fails.
///
/// # Errors
/// A cancellation.
fn vertex_boxes(b: &Brep, shells: &[Vec<FaceId>]) -> Result<Option<Vec<Extent3d>>> {
    let mut boxes = Vec::new();
    for faces in shells {
        let mut held = Extent3d::new();
        for &f in faces {
            let Some(vertices) = probe(crate::query::face::p2::face_vertices(b, f, false, None))?
            else {
                return Ok(None);
            };
            for v in vertices {
                let (Some(p), Some(t)) =
                    (probe(vertex::point(b, v))?, probe(vertex::tolerance(b, v))?)
                else {
                    return Ok(None);
                };
                let mut at = Extent3d::from_point(p);
                at.expand_absolute(t);
                held = held.union(&at);
            }
        }
        // a shell without vertices (a whole sphere) leaves the box as it began, inside out:
        // it gives no vertex box, and no early answer
        if !held.has_negative_volume() {
            boxes.push(held);
        }
    }
    Ok(Some(boxes))
}

/// The box of each of `shells` (faces of `b`, [`solid_shell_faces`]): the union of its faces'
/// boxes ([`face_box`]). `None` when a face has no box.
///
/// # Errors
/// A cancellation.
pub fn shell_boxes(k: &Kernel, b: &Brep, shells: &[Vec<FaceId>]) -> Result<Option<Vec<Extent3d>>> {
    let mut scratch = None;
    let mut boxes = Vec::new();
    for faces in shells {
        let mut held = Extent3d::new();
        for &f in faces {
            k.check_cancelled(OP)?;
            let Some(x) = proved_face_box(k, b, f, &mut scratch)? else {
                return Ok(None);
            };
            held = held.union(&x);
        }
        boxes.push(held);
    }
    Ok(Some(boxes))
}
