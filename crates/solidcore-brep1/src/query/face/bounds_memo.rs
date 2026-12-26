// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Not upstream (#25037): content-keyed memo of per-face tight bounding boxes across bodies.
//!
//! When a local boolean (such as a hole cut into a plate) builds a new body, most of the new
//! body's faces are unchanged copies of earlier faces. Hashing each face's own neighbourhood
//! (surface, tolerance, UV domain, trim flag, loops, edge uses, trims, edge curves/intervals/
//! tolerances, and vertex points/tolerances/UVs) under the kernel's inputs lets later
//! [`crate::query::brep::calculate_tight_bounding_box`] and
//! [`crate::query::face::p3::calculate_tight_bounding_box`] calls reuse the face's exact box
//! (or certified upper bound when interior to `brep_bbox`) without re-preparing UV trims or
//! re-running surface/classification solves.
//!
//! Gated on [`Kernel::memoize_curve_caches`], shared across kernels via [`crate::kernel::SharedMemos`],
//! and never changes a result (only speed).
pub(crate) use ::solidcore_geometry4::query::face::bounds_memo::*;
pub(crate) use ::solidcore_geometry6::query::face::bounds_memo::*;
use crate::methods::*;

use std::collections::HashMap;
use std::sync::{Mutex, PoisonError};

use crate::curve::curve::Curve;
use crate::geom::certificates;
use crate::geom::content::{Content, ContentId, Digest};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, FaceId};
use crate::Kernel;

/// Cap on cached face boxes; cleared on overflow so memory stays bounded.
const MOST_FACE_BOXES: usize = 1 << 16;

/// Kernel + body salt for face bounding-box digests. `None` when [`Kernel::memoize_curve_caches`]
/// is off.
pub fn salt(k: &Kernel, b: &Brep) -> Option<ContentId> {
    let kernel = crate::curve::curve::p5::CurveMemoKey::of_kernel(k)?;
    let mut d = Digest::new();
    d.tag(0xFB08);
    kernel.write_debug(k, &mut d);
    d.f64(k.blend_net_tolerance.get());
    d.f64(b.tolerance());
    Some(d.finish())
}

/// Content digest of everything a face's tight bounding box reads: its surface, tolerance,
/// UV domain, trim flag, faceuse orientation, loops, edgeuse orientations, UV trims, edge
/// curves/intervals/tolerances, and start vertices (point, tolerance, and this face's UV point).
///
/// Returns `None` if the surface or any curve has no content digest (e.g. a procedural surface
/// holding another surface) or a topology lookup fails; such faces are never memoized.
pub fn face_digest(b: &Brep, f: FaceId, salt: ContentId) -> Option<ContentId> {
    let mut d = Digest::new();
    d.tag(0xF808);
    d.hashed(&salt);

    let face = b.face(f).ok()?;
    face.surface.as_ref()?.content(&mut d)?;
    d.f64(crate::topology::face::p2::tolerance(b, f).ok()?);
    face.uv_domain.content(&mut d)?;
    d.hashed(&face.rectangular_trim);

    let fu = crate::topology::face::p2::upward_faceuse(b, f).ok()??;
    d.hashed(&b.faceuse(fu).ok()?.orientation);
    let loopuses = eu1::faceuse_loopuses(b, fu, false, None).ok()?;
    d.usize(loopuses.len());
    for lu in loopuses {
        d.hashed(&b.loopuse(lu).ok()?.orientation);
        let edgeuses = eu1::loopuse_edgeuses(b, lu).ok()?;
        d.usize(edgeuses.len());
        if edgeuses.is_empty() {
            for vu in crate::topology::loopuse::vertexuses(b, lu, None).ok()? {
                let vu = vu?;
                hash_vertexuse(b, vu, &mut d)?;
            }
            continue;
        }
        for eu in edgeuses {
            d.hashed(&eu1::orientation(b, eu).ok()?);
            let (trim, holder) = eu1::uv_trim_curve(b, eu).ok()?;
            trim.content(&mut d)?;
            d.bool(holder == Some(eu));

            let e = eu1::edge(b, eu).ok()??;
            let edge = b.edge(e).ok()?;
            match edge.curve.as_ref() {
                Some(curve) => {
                    d.bool(true);
                    curve.content(&mut d)?;
                }
                None => d.bool(false),
            }
            edge.interval.content(&mut d)?;
            d.f64(crate::topology::edge::tolerance(b, e).ok()?);

            let vu = eu1::vertexuse(b, eu).ok()??;
            hash_vertexuse(b, vu, &mut d)?;
        }
    }
    Some(d.finish())
}

fn hash_vertexuse(b: &Brep, vu: crate::topology::VertexuseId, d: &mut Digest) -> Option<()> {
    let v = crate::topology::vertexuse::vertex(b, vu).ok()??;
    let vertex = b.vertex(v).ok()?;
    vertex.point.content(d)?;
    d.f64(vertex.tolerance);
    let u = b.vertexuse(vu).ok()?;
    d.f64(u.uv_point.x);
    d.f64(u.uv_point.y);
    Some(())
}

/// Look up a cached box for `digest`, recording a hit or miss.
pub fn lookup(k: &Kernel, digest: ContentId) -> Option<FaceBox> {
    let mut memo = lock(&k.caches.face_box_memo);
    if let Some(&entry) = memo.entries.get(&digest) {
        memo.hits = memo.hits.saturating_add(1);
        Some(entry)
    } else {
        memo.misses = memo.misses.saturating_add(1);
        None
    }
}

/// What the memo keeps under `digest`, without counting a hit or a miss: for work done
/// ahead of the query that looks it up ([`crate::query::brep::calculate_tight_bounding_box`]'s
/// faces worked out beside each other), so the query's own lookups count as before.
pub fn peek(k: &Kernel, digest: ContentId) -> Option<FaceBox> {
    lock(&k.caches.face_box_memo).entries.get(&digest).copied()
}

/// Store `entry` under `digest` (never downgrading an `Exact` entry to `Contained`).
pub fn insert(k: &Kernel, digest: ContentId, entry: FaceBox) {
    let mut memo = lock(&k.caches.face_box_memo);
    if matches!(memo.entries.get(&digest), Some(FaceBox::Exact(_)))
        && matches!(entry, FaceBox::Contained(_))
    {
        return;
    }
    if memo.entries.len() >= MOST_FACE_BOXES && !memo.entries.contains_key(&digest) {
        memo.entries.clear();
    }
    memo.entries.insert(digest, entry);
}

/// The key of `proof` on face `f` of `b` ([`face_digest`]: its surface, tolerance, UV domain,
/// loops, trims, edge curves, intervals and tolerances, and vertices), the surface `surface`
/// (none when it has no digest), the B-rep's tolerance and the numbers `numbers`, with the
/// kernel's tolerances and fixes ([`certificates::key`]). The kernel's context is not in it:
/// for a proof that reads only those. `None` as [`certificates::key`], or when the face has no
/// digest. Here, not in the certificates (a layer below faces), beside the face digest it takes.
pub fn key_of_face(
    k: &Kernel,
    proof: certificates::Proof,
    b: &Brep,
    f: FaceId,
    surface: &crate::surface::surface::Surface,
    numbers: &[f64],
) -> Option<ContentId> {
    certificates::key(k, proof, true, |d| {
        let mut salt = Digest::new();
        salt.f64(b.tolerance());
        d.hashed(&face_digest(b, f, salt.finish())?);
        surface.content(d)?;
        d.f64s(numbers);
        Some(())
    })
}
