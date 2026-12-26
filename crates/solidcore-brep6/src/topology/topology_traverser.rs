// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::topology_traverser` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry7::topology::topology_traverser::*;
pub(crate) use ::solidcore_brep1::topology::topology_traverser::*;
pub(crate) use ::solidcore_brep2::topology::topology_traverser::*;
pub(crate) use ::solidcore_brep3::topology::topology_traverser::*;
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};

use cad_geom::interval::Ivl;

use crate::curve::curve::CurveKind;
use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::axes_are_orthonormal;
use crate::geom::context::{MarkLock, MarkType};
use crate::kernel::Kernel;
use crate::math::{Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_deviation::norm_up;
use crate::nurbs::math::{NOW, NOZ};
use crate::query::edge::edge_faces;
use crate::surface::surface::p8::HeldSolveCache;
use crate::surface::surface::SurfaceKind;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::face::p2 as face;
use crate::topology::topology::Topology;
use crate::topology::{
    shell, vertex, vertexuse, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId,
    LoopuseStart, ShellId, VertexId, VertexuseId, VertexuseOwner,
};

/// `pTargetFace->GlobalLineIntersect(GetUVDomain(), origin, direction, NULL, FALSE,
/// GetTolerance(), sols)`: the line parameter of each solution, with whether it is a limit
/// root (not upstream: [`crate::geom::solution_array::Solution::limit_root`]).
/// `held` is the face surface's cache, kept across the rays as upstream keeps it on the
/// surface.
fn line_parameters(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    held: &mut HeldSolveCache<RaySurface>,
    origin: Vec3,
    direction: Vec3,
) -> Result<Vec<(f64, bool)>> {
    let face = b.face(f)?;
    let (uv_domain, tol) = (face.uv_domain, face.tolerance);
    let surface = RaySurface(
        face.surface
            .as_ref()
            .ok_or_else(|| SolidError::invalid_input(OP, "ray target face without surface"))?
            .natural_uv_domain_with_nurb(k)?,
    );
    let solutions = crate::topology::face::p4::global_line_intersect_held(
        k, b, f, surface, held, &uv_domain, origin, direction, None, false, tol,
    )?;
    Ok(solutions
        .as_slice()
        .iter()
        .map(|s| (s.start.parameters[0], s.limit_root))
        .collect())
}

/// Classify a closed shell by parity of forward and backward ray intersections.
/// Errors propagate from face sampling and the ray/face intersections (whose other
/// failures skip the face, as upstream).
/// An empty or inconclusive set returns the upstream `SM_ERR`.
///
/// (Not upstream) For a single connected, closed 2-manifold shell of planar faces with straight
/// (or degree-1 B-spline) edges, the signed volume is certified first via Gauss's divergence
/// theorem in outward-rounded interval arithmetic ([`certified_planar_is_inner_shell`]); any
/// curved, open, non-manifold, disconnected or near-zero-volume shell falls back to ray casting.
///
/// (Not upstream) A ray with a counted hit that is a limit root
/// ([`crate::geom::solution_array::Solution::limit_root`]: a crossing of a leaf whose
/// certified pass stopped at its limit, whose partner may be unreported, which would turn
/// the ray's parity) is abandoned: its counts decide nothing, and the next sample's ray is
/// fired. The abandoned ray's hits are still solved, so the B-rep's trims are made as
/// before. Every other hit is counted as before, whatever its contact.
///
/// (Not upstream, SolidCraft#36481) A face with both sides in `faceuses` (one that lies inside
/// the shell) adds two for each hit, so it never changes a count's parity, which is all that
/// decides a ray. Each ray is fired at the other faces first, and at the doubled ones only
/// where those counts decide it: there a limit root of a doubled face still abandons it. The
/// answer is the one of firing at them all, but for the counts an undecided shell's error
/// names, which leave the doubled faces out. A shell a Boolean's merge had closed wrongly, 220
/// of its 224 faces with both sides in it, took a minute to come out undecided.
///
/// The rays and face samples run on `b` itself, so the UV trim curves their face
/// classifications create stay on the B-rep, as upstream's `const` queries leave them.
/// The samples' dithers come from one generator the call makes from the kernel's seed
/// ([`Kernel::seeded_rng`]), drawn in the order of `faceuses`, so the answer is a function
/// of the B-rep, the face uses and the seed.
pub fn is_inner_shell(k: &mut Kernel, b: &mut Brep, faceuses: &[FaceuseId]) -> Result<bool> {
    if faceuses.is_empty() {
        return Err(SolidError::topology(OP, TopologyFailure::NoFaceUses));
    }
    if let Some(inner) = certified_planar_is_inner_shell(k, b, faceuses)? {
        return Ok(inner);
    }
    is_inner_shell_rays(k, b, faceuses)
}

pub fn is_inner_shell_rays(k: &mut Kernel, b: &mut Brep, faceuses: &[FaceuseId]) -> Result<bool> {
    let mut samples = 3;
    if faceuses.len() < 6 {
        samples *= 2;
    }
    if faceuses.len() < 3 {
        samples *= 2;
    }
    let mut rays = ShellRays::default();
    // each target face surface's cache, built on its first ray (upstream's
    // smsurf_GetSurfaceCache keeps one per surface; the rays do not change surfaces)
    let mut caches: BTreeMap<FaceId, HeldSolveCache<RaySurface>> = BTreeMap::new();
    // this call's own draws, from the start of the seed's sequence: each face use's sample
    // dithers take the next draws, in the order of `faceuses`
    let mut rng = k.seeded_rng();
    let (single, doubled) = ray_targets(b, faceuses)?;
    for &source in faceuses {
        let source = b.faceuse(source)?;
        let (f, orientation) = (link(source.face, NO_FACE)?, source.orientation);
        let mut points = face::points_in_face_drawing(k, b, f, samples, &mut rng)?.pv;
        if orientation == OrientType::Opposite {
            for pair in points.chunks_exact_mut(2) {
                if let Some(normal) = pair.get_mut(1) {
                    *normal *= -1.0;
                }
            }
        }
        for pair in points.chunks_exact(2) {
            let (Some(&origin), Some(&direction)) = (pair.first(), pair.get(1)) else {
                continue;
            };
            let mut count = ray_count(&ray_hits(k, b, &single, &mut caches, origin, direction)?);
            if count.decides().is_some() && !doubled.is_empty() {
                let twice = ray_hits(k, b, &doubled, &mut caches, origin, direction)?;
                if ray_count(&twice) == RayCount::Abandoned {
                    count = RayCount::Abandoned;
                }
            }
            if let Some(inner) = rays.ray(count) {
                return Ok(inner);
            }
        }
    }
    rays.after_samples()
}

/// Each face's tolerance and the hits on it of the line through `origin` along `direction`
/// ([`line_parameters`]); a face whose intersection fails is skipped, as upstream.
fn ray_hits(
    k: &Kernel,
    b: &mut Brep,
    targets: &[FaceId],
    caches: &mut BTreeMap<FaceId, HeldSolveCache<RaySurface>>,
    origin: Vec3,
    direction: Vec3,
) -> Result<Vec<FaceHits>> {
    let mut faces = Vec::new();
    for &f in targets {
        let tol = b.face(f)?.tolerance;
        let held = caches.entry(f).or_default();
        k.work_counters.add_inner_shell_ray_solve();
        match line_parameters(k, b, f, held, origin, direction) {
            Ok(parameters) => faces.push((tol, parameters)),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => (),
        }
    }
    Ok(faces)
}
