// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::pointers` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::topology::brep::validation::pointers::*;
use crate::methods::*;
use super::spatial::SpatialIndex;
use super::{invalid, required, Object, Reports};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{EntityRef, Result};
use crate::geom::assert_array::{AssertArray, AssertReport, ReportSpec};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3, EFF_ZERO, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::nurbs_crv::points_box;
use crate::query::brep::{BrepFaceServices, FaceCaches};
use crate::surface::surface::{p5::DropPointOptions, Surface, SurfaceKind};
use crate::topology::brep::p1;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge;
use crate::topology::edgeuse::{p1 as eu1, p3 as eu3};
use crate::topology::face::p2 as face2;
use crate::topology::shell::{ShellMembers, ShellType};
use crate::topology::{
    Brep, BrepId, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId, LoopuseStart,
    VertexId, VertexuseId, VertexuseOwner,
};
use std::collections::{BTreeMap, BTreeSet};

/// Runs `SmBrep::ValidatePointers`, appending its failed reports in native order.
/// `walk` skips `CheckFace`'s loop checks, as `SM_WALK` does. Ordinary failed checks
/// are reports, not a failed result; see [`PointerCheck`] for what each result means.
/// Geometric exclusion also returns failure when the caller omits the report array.
/// `keys` supplies the caller's topology identities used by curve-owner checks.
/// `level` is the native `SM_LEVEL_0` through `SM_LEVEL_GIVEN` (0 through 4).
pub fn validate_pointers(
    k: &Kernel,
    b: &mut Brep,
    reports: Option<&mut AssertArray>,
    level: u8,
    walk: bool,
    keys: &dyn Fn(EntityRef) -> crate::geom::object::ObjectRef,
) -> Result<PointerCheck> {
    Ok(validate_pointers_excluding(k, b, reports, level, walk, keys, true, &BTreeSet::new())?.0)
}

/// [`validate_pointers`], also saying whether the geometric vertex exclusion (Test #82 for a
/// vertex at or past the ratio) failed. With a report array that failure is only a report and
/// the status stays success; `AssertValid` needs it to agree with the reports it carries.
///
/// Not upstream (#21105): `repair_ends` straightens an edge curve or UV trim end that turns
/// back on itself, as upstream's `ValidatePointers` does (`N_CrvIsNotReversed` with
/// `Fixit = TRUE`); without it the pass leaves the curve as it is and reports the end as
/// warning 147. [`validate_pointers`], the operation, repairs; a validity check does not.
/// `given` names the faces whose trims a check built before its passes (see the face loop
/// of [`validate_pointers_traced`]).
#[allow(clippy::too_many_arguments)]
pub fn validate_pointers_excluding(
    k: &Kernel,
    b: &mut Brep,
    reports: Option<&mut AssertArray>,
    level: u8,
    walk: bool,
    keys: &dyn Fn(EntityRef) -> crate::geom::object::ObjectRef,
    repair_ends: bool,
    given: &BTreeSet<FaceId>,
) -> Result<(PointerCheck, bool)> {
    validate_pointers_traced(
        k,
        b,
        reports,
        level,
        walk,
        keys,
        &mut true,
        repair_ends,
        given,
    )
}

/// [`validate_pointers_excluding`], also clearing `faces_whole` (not upstream) when a face's
/// `CheckFace` stopped early: then a second pass with `walk` may check a face where this one
/// did not. Otherwise `walk` only drops tests, also for a face checked on the copy standing
/// for the body (see the face loop below).
#[allow(clippy::too_many_arguments)]
pub fn validate_pointers_traced(
    k: &Kernel,
    b: &mut Brep,
    reports: Option<&mut AssertArray>,
    level: u8,
    walk: bool,
    keys: &dyn Fn(EntityRef) -> crate::geom::object::ObjectRef,
    faces_whole: &mut bool,
    repair_ends: bool,
    given: &BTreeSet<FaceId>,
) -> Result<(PointerCheck, bool)> {
    if level > 4 {
        return Err(invalid("invalid assert test level"));
    }
    let mut r = Reports {
        array: reports,
        failed: false,
    };
    let mut cache = Lists::new(b);
    if !preflight(b, &mut r, &mut cache)? {
        return Ok((PointerCheck::Failed, false));
    }
    r.check(
        b,
        0,
        b.tolerance() > EFF_ZERO,
        EntityRef::Brep(BrepId::from_index(0)),
    )?;
    let shell_slots = b
        .shells()
        .ids()
        .next_back()
        .map_or(0, |id| id.index() as usize + 1);
    let lu_slots = b
        .loopuses()
        .ids()
        .next_back()
        .map_or(0, |id| id.index() as usize + 1);
    let mut live_shells = vec![false; shell_slots];
    let mut live_shells_overflow = BTreeSet::new();
    let mut live_loopuses = vec![false; lu_slots];
    let mut live_loopuses_overflow = BTreeSet::new();
    for region in p1::regions(b, None)? {
        for &s in &b.region(region)?.shells {
            if let Some(slot) = live_shells.get_mut(s.index() as usize) {
                *slot = true;
            } else {
                live_shells_overflow.insert(s);
            }
            if let ShellMembers::Faceuses(fus) = &b.shell(s)?.members {
                for &fu in fus {
                    for &lu in &b.faceuse(fu)?.loopuses {
                        if let Some(slot) = live_loopuses.get_mut(lu.index() as usize) {
                            *slot = true;
                        } else {
                            live_loopuses_overflow.insert(lu);
                        }
                    }
                }
            }
        }
    }
    for &e in b.edge_list() {
        for &eu in &b.edge(e)?.edgeuses {
            let ok = match b.edgeuse(eu)?.owner {
                EdgeuseOwner::Shell(Some(s)) => live_shells
                    .get(s.index() as usize)
                    .copied()
                    .unwrap_or_else(|| live_shells_overflow.contains(&s)),
                EdgeuseOwner::Loopuse(Some(lu)) => {
                    live_loopuses
                        .get(lu.index() as usize)
                        .copied()
                        .unwrap_or_else(|| live_loopuses_overflow.contains(&lu))
                        && eu1::shell(b, eu)?.is_some()
                }
                _ => false,
            };
            if !ok {
                r.check(b, 98, false, EntityRef::Edgeuse(eu))?;
                return Ok((PointerCheck::Failed, false));
            }
        }
    }
    for region in p1::regions(b, None)? {
        for &s in &b.region(region)?.shells {
            let sh = b.shell(s)?;
            if sh.shell_type == ShellType::Wire {
                if let Some(e) = sh.wire_edge(b)? {
                    r.check(b, 2, !b.edge(e)?.edgeuses.is_empty(), EntityRef::Shell(s))?;
                } else {
                    r.check(b, 1, true, EntityRef::Shell(s))?;
                }
            }
        }
    }
    let faces = p1::faces(b, None)?;
    // (not upstream) A face without UV trim curves is checked like any other (#15040):
    // `check_face` makes its trims, here on a copy standing for this B-rep (made once, for
    // the first such face), so the check's answer does not depend on whether an earlier
    // operation made them, and checking does not change the body it checks.
    //
    // A face in `given` (#21131) is one whose trims the check built on this B-rep before its
    // passes (`give_face_trims`, the copy standing for the body it was asked about), with the
    // tolerance raise held. It is checked on that copy too, as it would be without its trims:
    // checking a face reads it through its surface cache, whose trims raise the tolerances of
    // their vertices to cover the gaps they find (`BrepCacheFace::create_uv_trim_curves`), and
    // on this B-rep that raise would hide from the edge tests below a vertex off its edge that
    // the check, without the trims built first, reports (Brep test 61). The copy starts with
    // the trims, so none is built twice.
    //
    // A face checked on that copy leaves `faces_whole` set (#21131). A second pass makes its
    // own copy from this B-rep, and its caller runs it only when this pass wrote nothing
    // to the B-rep (its write stamps, `check_with_keys_counted`). So that copy starts as this
    // one did, and the same deterministic `CheckFace` makes the same trims on it, face after
    // face in the same order. With `walk` it then only skips `check_loop`, whose reads
    // (`edge_uv_extremes`, the junction and gap tests) write nothing that a later loop or face
    // reads. So the second pass would find nothing this one missed, as on a face checked on
    // the body itself.
    let mut standing: Option<Brep> = None;
    for &f in &faces {
        // (not upstream) cooperative cancellation once per face: checking a face's trim
        // evaluates its curves and surface (solidcore#3247)
        k.check_cancelled("topology::brep::validation::pointers::validate_pointers")?;
        let tol = b.face(f)?.tolerance;
        // not upstream: a face whose neighbourhood passed this check on a body before
        // passes it again ([`crate::geom::check_memo`])
        let clean = crate::geom::check_memo::face_clean(k, f);
        let on = if clean {
            None
        } else if crate::topology::trimming_tools::face_uv_curves_present(b, f)?
            && !given.contains(&f)
        {
            Some(&mut *b)
        } else {
            Some(match &mut standing {
                Some(copy) => copy,
                none => none.insert(b.clone_standing_for_self()?),
            })
        };
        let checked = match on {
            Some(on) => crate::topology::trimming_tools::check_face(
                k,
                on,
                f,
                tol,
                r.array.as_deref_mut(),
                walk,
            ),
            None => Ok(()),
        };
        if let Err(e) = checked {
            if e.is_unported_or_cancelled() {
                return Err(e);
            }
            *faces_whole = false;
        }
        let face = b.face(f)?;
        for (i, ok) in [
            (4, true),
            (5, face.tolerance < b.tolerance() * 1000.0),
            (6, face.tolerance > b.tolerance() * 0.99),
            (7, face.surface.is_some()),
        ] {
            r.check(b, i, ok, EntityRef::Face(f))?;
        }
        let surface = required(face.surface.as_ref())?;
        r.check(b, 8, true, Object::Surface(f))?;
        r.check(b, 9, surface.owner().is_some(), Object::Surface(f))?;
        if !face
            .uv_domain
            .is_contained_by(&surface.natural_uv_domain_with_nurb(k)?, EFF_ZERO)
        {
            r.check(b, 11, false, Object::Surface(f))?;
        }
        let Some(fu) = face.faceuse else {
            r.check(b, 12, false, EntityRef::Face(f))?;
            return Ok((PointerCheck::StoppedEarly, false));
        };
        r.check(b, 13, true, EntityRef::Faceuse(fu))?;
        r.check(
            b,
            14,
            b.faceuse(fu)?.orientation == OrientType::Same,
            EntityRef::Faceuse(fu),
        )?;
        let Some(fum) = b.faceuse(fu)?.mate else {
            r.check(b, 15, false, EntityRef::Faceuse(fu))?;
            return Ok((PointerCheck::StoppedEarly, false));
        };
        for (i, ok, owner) in [
            (16, true, EntityRef::Faceuse(fum)),
            (
                17,
                b.faceuse(fu)?.orientation != b.faceuse(fum)?.orientation,
                EntityRef::Faceuse(fu),
            ),
            (18, true, EntityRef::Face(f)),
            (19, b.faceuse(fu)?.face == Some(f), EntityRef::Faceuse(fu)),
            (20, b.faceuse(fum)?.face == Some(f), EntityRef::Faceuse(fum)),
            (21, b.faceuse(fu)?.mate == Some(fum), EntityRef::Faceuse(fu)),
            (
                22,
                b.faceuse(fum)?.mate == Some(fu),
                EntityRef::Faceuse(fum),
            ),
        ] {
            r.check(b, i, ok, owner)?;
        }
        let Some(s1) = b.faceuse(fu)?.shell else {
            r.check(b, 23, false, EntityRef::Faceuse(fu))?;
            return Ok((PointerCheck::StoppedEarly, false));
        };
        let Some(s2) = b.faceuse(fum)?.shell else {
            r.check(b, 24, false, EntityRef::Faceuse(fum))?;
            return Ok((PointerCheck::StoppedEarly, false));
        };
        for (i, ok, s) in [
            (25, true, s1),
            (26, true, s2),
            (27, b.shell(s1)?.shell_type == ShellType::Faceuse, s1),
            (28, b.shell(s2)?.shell_type == ShellType::Faceuse, s2),
        ] {
            r.check(b, i, ok, EntityRef::Shell(s))?;
        }
        let loops = face2::loops(b, f, false, None)?;
        for (j, &l) in loops.iter().enumerate() {
            // SmBrep.cpp:31357 `pL->GetFace() == pF`; SmLoop::GetFace is
            // m_pLU->GetFaceuse()->GetFace() (SmLoop.h:61), not the port's Loop::face cache
            let loop_face =
                crate::topology::integrity::derived_loop_face(b, l).unwrap_or(b.loop_(l)?.face);
            r.check(b, 29, loop_face == f, EntityRef::Loop(l))?;
            let Some(lu) = b.loop_(l)?.loopuse else {
                r.check(b, 30, false, EntityRef::Loop(l))?;
                return Ok((PointerCheck::StoppedEarly, false));
            };
            let Some(lum) = b.loopuse(lu)?.mate else {
                r.check(b, 31, false, EntityRef::Loop(l))?;
                return Ok((PointerCheck::StoppedEarly, false));
            };
            for (i, owner) in [
                (32, EntityRef::Loop(l)),
                (33, EntityRef::Loopuse(lu)),
                (34, EntityRef::Loopuse(lum)),
            ] {
                r.check(b, i, true, owner)?;
            }
            if j == 0 {
                r.check(
                    b,
                    35,
                    b.loopuse(lu)?.orientation == OrientType::Same,
                    EntityRef::Loopuse(lu),
                )?;
                r.check(
                    b,
                    36,
                    b.loopuse(lum)?.orientation == OrientType::Same,
                    EntityRef::Loopuse(lum),
                )?;
                r.check(
                    b,
                    37,
                    !matches!(b.loopuse(lu)?.start, LoopuseStart::Vertexuse(_)),
                    EntityRef::Loopuse(lu),
                )?;
                r.check(
                    b,
                    38,
                    !matches!(b.loopuse(lum)?.start, LoopuseStart::Vertexuse(_)),
                    EntityRef::Loopuse(lum),
                )?;
            } else {
                r.check(
                    b,
                    39,
                    b.loopuse(lu)?.orientation == OrientType::Opposite,
                    EntityRef::Loopuse(lu),
                )?;
                r.check(
                    b,
                    40,
                    b.loopuse(lum)?.orientation == OrientType::Opposite,
                    EntityRef::Loopuse(lum),
                )?;
            }
            for (i, ok, owner) in [
                (41, b.loopuse(lu)?.loop_ == Some(l), lu),
                (42, b.loopuse(lum)?.loop_ == Some(l), lum),
                (43, b.loopuse(lu)?.mate == Some(lum), lu),
                (44, b.loopuse(lum)?.mate == Some(lu), lum),
            ] {
                r.check(b, i, ok, EntityRef::Loopuse(owner))?;
            }
            if matches!(b.loopuse(lu)?.start, LoopuseStart::Vertexuse(_)) {
                continue;
            }
            for (this, offset, missing) in [(lu, 46, 45), (lum, 52, 51)] {
                if matches!(b.loopuse(this)?.start, LoopuseStart::Vertexuse(_)) {
                    break;
                }
                if !matches!(b.loopuse(this)?.start, LoopuseStart::Edgeuse(Some(_))) {
                    r.check(b, missing, false, EntityRef::Loopuse(this))?;
                    return Ok((PointerCheck::StoppedEarly, false));
                }
                cache.ensure_walk(b, this)?;
                for &eu in cache.walk_slice(this) {
                    r.check(b, offset, true, EntityRef::Edgeuse(eu))?;
                    let result = check_edgeuse_geometry(k, b, eu);
                    let good = match result {
                        Ok(()) => true,
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        Err(_) => false,
                    };
                    r.check(b, offset + 1, good, EntityRef::Edgeuse(eu))?;
                    r.check(
                        b,
                        offset + 2,
                        matches!(b.edgeuse(eu)?.owner, EdgeuseOwner::Loopuse(_)),
                        EntityRef::Edgeuse(eu),
                    )?;
                    r.check(
                        b,
                        offset + 3,
                        b.edgeuse(eu)?.owner == EdgeuseOwner::Loopuse(Some(this)),
                        EntityRef::Edgeuse(eu),
                    )?;
                    let next = required(b.edgeuse(eu)?.ccw)?;
                    r.check(
                        b,
                        offset + 4,
                        b.edgeuse(next)?.cw == Some(eu),
                        EntityRef::Edgeuse(next),
                    )?;
                }
            }
            cache.ensure_walk(b, lu)?;
            cache.ensure_walk(b, lum)?;
            let uses = cache.walk_slice(lu);
            let mates = cache.walk_slice(lum);
            let mut mated = uses.len() == mates.len();
            if mated {
                for &eu in uses {
                    match cache.mate(b, eu, false)? {
                        Some(m) if b.edgeuse(m)?.owner == EdgeuseOwner::Loopuse(Some(lum)) => {}
                        _ => {
                            mated = false;
                            break;
                        }
                    }
                }
            }
            r.check(b, 111, mated, EntityRef::Loopuse(lu))?;
        }
    }
    check_edges(k, b, &mut r, &cache, keys, repair_ends)?;
    check_vertices(b, &mut r)?;
    for region in p1::regions(b, None)? {
        for &s in &b.region(region)?.shells {
            r.check(
                b,
                94,
                b.shell(s)?.region == Some(region),
                EntityRef::Shell(s),
            )?;
            if b.shell(s)?.shell_type == ShellType::Faceuse {
                for fu in b.shell(s)?.get_faceuses()? {
                    r.check(
                        b,
                        95,
                        b.faceuse(fu)?.shell == Some(s),
                        EntityRef::Faceuse(fu),
                    )?;
                }
            }
        }
    }
    for &e in b.edge_list() {
        let uses = &b.edge(e)?.edgeuses;
        for j in (1..uses.len()).step_by(2) {
            let eu0 = *uses.get(j - 1).ok_or_else(|| invalid("edge list"))?;
            let eu1 = *uses.get(j).ok_or_else(|| invalid("edge list"))?;
            let next = *(j + 1)
                .checked_rem(uses.len())
                .and_then(|k| uses.get(k))
                .ok_or_else(|| invalid("edge list"))?;
            r.check(
                b,
                97,
                cache.mate(b, eu1, true)? == Some(next),
                EntityRef::Edgeuse(eu1),
            )?;
            let s1 = required(eu1::shell(b, eu1)?)?;
            let sn = required(eu1::shell(b, next)?)?;
            if b.shell(s1)?.region != b.shell(sn)?.region {
                r.check(b, 98, false, EntityRef::Edgeuse(eu1))?;
            }
            r.check(
                b,
                99,
                b.edgeuse(eu0)?.orientation != b.edgeuse(eu1)?.orientation,
                EntityRef::Edgeuse(eu0),
            )?;
            r.check(
                b,
                100,
                b.edgeuse(eu0)?.orientation
                    == b.edgeuse(required(uses.first().copied())?)?.orientation,
                EntityRef::Edgeuse(eu0),
            )?;
            r.check(
                b,
                101,
                b.edgeuse(eu1)?.orientation
                    == b.edgeuse(required(uses.get(1).copied())?)?.orientation,
                EntityRef::Edgeuse(eu1),
            )?;
        }
    }
    for f in faces {
        let fu = required(b.face(f)?.faceuse)?;
        let fm = required(b.faceuse(fu)?.mate)?;
        for (this, outer, inner, missing) in [(fu, 102, 103, 109), (fm, 104, 105, 110)] {
            let list = &b.faceuse(this)?.loopuses;
            let Some(&first) = list.first() else {
                r.check(b, missing, false, EntityRef::Faceuse(this))?;
                return Ok((PointerCheck::StoppedEarly, false));
            };
            r.check(
                b,
                outer,
                b.loopuse(first)?.orientation == OrientType::Same,
                EntityRef::Loopuse(first),
            )?;
            for &lu in list.iter().skip(1) {
                r.check(
                    b,
                    inner,
                    b.loopuse(lu)?.orientation == OrientType::Opposite,
                    EntityRef::Loopuse(lu),
                )?;
            }
        }
        for l in face2::loops(b, f, false, None)? {
            let lu = required(b.loop_(l)?.loopuse)?;
            let lm = required(b.loopuse(lu)?.mate)?;
            r.check(
                b,
                106,
                b.loopuse(lu)?.faceuse == Some(fu),
                EntityRef::Loopuse(lu),
            )?;
            r.check(
                b,
                106,
                b.loopuse(lm)?.faceuse == Some(fm),
                EntityRef::Loopuse(lm),
            )?;
        }
        for (this, index) in [(fu, 107), (fm, 108)] {
            let ok = b
                .faceuse(this)?
                .shell
                .is_some_and(|s| cache.has_shell_member(s, this));
            r.check(b, index, ok, EntityRef::Faceuse(this))?;
        }
    }
    // A tolerance past twice the limit is refused from the numbers alone, so on any body,
    // faceless or already failing. The geometric clearance queries need intact topology:
    // without it a vertex from the limit up to twice it cannot prove its clearance, and Test
    // #82 refuses it as on main.
    let topology_intact = !r.failed;
    r.failed = false;
    if topology_intact {
        check_vertex_exclusion(k, b, &mut r)?;
    } else {
        for v in vertices_to_clear(b, &mut r)? {
            let tolerance = b.vertex(v)?.tolerance;
            r.value(
                b,
                82,
                false,
                EntityRef::Vertex(v),
                wide_vertex_limit(b),
                tolerance,
            )?;
        }
    }
    let exclusion_failed = r.failed;
    r.failed |= !topology_intact;
    // Without a report array the status is the caller's only refusal signal.
    if exclusion_failed && r.array.is_none() {
        return Ok((PointerCheck::Failed, true));
    }
    Ok((PointerCheck::Passed, exclusion_failed))
}

/// Whether the ball of vertex `v` (its stored tolerance) may reach topology the vertex does not
/// bound: the clearance half of Test #82 ([`check_vertex_clearance`]) run for this one vertex,
/// whatever its tolerance. A proof by boxes decides it; a query that cannot be proven counts as
/// reaching. Used by the stitch scope of the tolerance pass (`assert_valid::brep`).
///
/// # Errors
///
/// Those of the geometric queries that are not findings (cancelled, unported) and a missing entity.
pub fn vertex_ball_reaches(k: &Kernel, b: &mut Brep, v: VertexId) -> Result<bool> {
    let mut r = Reports {
        array: None,
        failed: false,
    };
    check_vertex_clearance(k, b, &mut r, &[v])?;
    Ok(r.failed)
}

/// Probe the trimmed face, retaining failed solves as uncertainty. The same query
/// decides fixed-endpoint adjacency and contact with a vertex's wider ball.
fn face_contact(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    surface: &Surface,
    point: Vec3,
    limit: f64,
    certify: bool,
    caches: &mut FaceCaches,
) -> Result<FaceContact> {
    let domain = b.face(f)?.uv_domain;
    let mut services = BrepFaceServices::with_caches(b, std::mem::take(caches));
    let drop = surface.drop_point_with_context(
        k,
        point,
        &domain,
        &DropPointOptions::default(),
        Some(CacheObject::Surface(f)),
        &mut services,
    );
    *caches = services.into_caches();
    let Some(drop) = exclusion_probe(drop)?.filter(|drop| {
        drop.success
            && drop.gap.is_finite()
            && drop.result_uv.x.is_finite()
            && drop.result_uv.y.is_finite()
    }) else {
        return Ok(FaceContact::Inconclusive);
    };
    // A drop found no contact only where it is also proven: a closest-point solve reports one
    // minimum, so with `certify` a miss must be backed by box bounds over the whole face.
    let proven = |k: &Kernel, b: &Brep| -> Result<FaceContact> {
        let face = b.face(f)?;
        if !certify || surface_clears(k, surface, &face.uv_domain, face.tolerance, point, limit)? {
            Ok(FaceContact::Clear)
        } else {
            Ok(FaceContact::Inconclusive)
        }
    };
    if drop.gap > limit {
        return proven(k, b);
    }
    let mut classification = PointClassification::<EntityRef>::new(b.face(f)?.tolerance);
    let classified = exclusion_probe(crate::query::face::p2::point_classify(
        k,
        b,
        f,
        drop.result_uv,
        &mut classification,
        crate::query::face::p2::PointClassifyOptions {
            use_uv_classification: true,
            ..Default::default()
        },
    ))?;
    if classified.is_none() {
        return Ok(FaceContact::Inconclusive);
    }
    Ok(match classification.point_class() {
        PointClassType::Face | PointClassType::Edge | PointClassType::Vertex => {
            FaceContact::Contact(drop.gap)
        }
        PointClassType::Nothing => return proven(k, b),
        _ => FaceContact::Inconclusive,
    })
}

/// A local ball may cover incident and adjacent gaps, but not separate topology (rule 7 of
/// `docs/validity-and-tolerances.md`). Applied only to vertices at or past the ratio limit of
/// Test #82; an inconclusive query counts as reaching. Clearance is proven, not sampled: for each
/// non-incident face and edge the distance from the vertex to the entity's bounding box is a lower
/// bound, and the ball is clear when that is at least its radius. Otherwise the global closest-point
/// solve looks for contact, and a miss counts only once cell-by-cell boxes over the whole face or
/// edge ([`surface_clears`], [`curve_clears`]) put every part of it at least that far away. Use the same bounded-curve drop and trimmed-surface drop/classification as the
/// coincidence validator, with each vertex's radius rather than a body-wide ratio.
pub fn check_vertex_exclusion(k: &Kernel, b: &mut Brep, r: &mut Reports<'_>) -> Result<()> {
    let vertices = vertices_to_clear(b, r)?;
    check_vertex_clearance(k, b, r, &vertices)
}

/// The clearance half of [`check_vertex_exclusion`], for `vertices` from the limit up to
/// twice it.
fn check_vertex_clearance(
    k: &Kernel,
    b: &mut Brep,
    r: &mut Reports<'_>,
    vertices: &[VertexId],
) -> Result<()> {
    if vertices.is_empty() {
        return Ok(());
    }
    let mut vertex_balls = Vec::new();
    let mut vertex_boxes = Vec::new();
    for &v in vertices {
        let vertex = b.vertex(v)?;
        let point = vertex.point;
        let radius = vertex.tolerance;
        let bbox = (point.x.is_finite()
            && point.y.is_finite()
            && point.z.is_finite()
            && radius.is_finite()
            && radius >= 0.0)
            .then(|| {
                let bounds = |c: f64| {
                    let margin = radius + 4.0 * f64::EPSILON * (c.abs() + radius);
                    (c - margin, c + margin)
                };
                let (x0, x1) = bounds(point.x);
                let (y0, y1) = bounds(point.y);
                let (z0, z1) = bounds(point.z);
                Extent3d::from_bounds(x0, y0, z0, x1, y1, z1)
            });
        vertex_balls.push((point, radius));
        vertex_boxes.push(bbox);
    }
    let vertex_index = SpatialIndex::new(vertex_boxes);
    let mut caches = FaceCaches::new();
    let mut neighbourhoods = BTreeMap::new();
    let mut excluded = BTreeSet::new();
    for f in b.face_list().to_vec() {
        k.check_cancelled("topology::brep::validation::vertex_exclusion")?;
        if b.face(f)?.surface.is_none() {
            // The missing surface has already been reported by the pointer check.
            continue;
        }
        let bbox = exclusion_probe(crate::query::face::p1::calculate_bounding_box(
            k, &mut *b, f, false,
        ))?
        .filter(Extent3d::is_defined);
        let candidates = match bbox {
            Some(bounds) => vertex_index.boxes_in_box(&bounds, 0.0),
            None => (0..vertices.len()).collect(),
        };
        let active: Vec<usize> = candidates
            .into_iter()
            .filter(|&idx| {
                let (Some(&v), Some(&(point, radius))) = (vertices.get(idx), vertex_balls.get(idx))
                else {
                    return false;
                };
                if excluded.contains(&v) {
                    return false;
                }
                // Proven clear: the face's box is at least the ball's radius away.
                !bbox.is_some_and(|bounds| box_distance(&bounds, point) >= radius)
            })
            .collect();
        if active.is_empty() {
            continue;
        }
        let incident: BTreeSet<_> = crate::topology::face::p4::vertices(b, f, None, false, None)?
            .into_iter()
            .collect();
        if active
            .iter()
            .all(|&idx| vertices.get(idx).is_none_or(|v| incident.contains(v)))
        {
            continue;
        }
        let face_edges = crate::topology::face::p4::edges(b, f, None, false, None)?;
        let mut vertex_loops = Vec::new();
        for lu in crate::topology::face::p4::upward_loopuses(b, f, false, None)? {
            if let LoopuseStart::Vertexuse(Some(vu)) = b.loopuse(lu)?.start {
                if let Some(w) = b.vertexuse(vu)?.vertex {
                    vertex_loops.push(w);
                }
            }
        }
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            continue;
        };
        let surface = exclusion_probe(surface.clone_for_evaluation())?;
        for idx in active {
            k.check_cancelled("topology::brep::validation::vertex_exclusion")?;
            let (Some(&v), Some(&(point, radius))) = (vertices.get(idx), vertex_balls.get(idx))
            else {
                continue;
            };
            if incident.contains(&v) || excluded.contains(&v) {
                continue;
            }
            if let std::collections::btree_map::Entry::Vacant(entry) = neighbourhoods.entry(v) {
                let Some(local) = exclusion_probe(vertex_neighbourhood_edges(k, b, v))? else {
                    report_vertex_exclusion(b, r, v, EntityRef::Face(f), None)?;
                    excluded.insert(v);
                    continue;
                };
                entry.insert(local);
            }
            if let Some(local) = neighbourhoods.get(&v) {
                if face_edges.iter().any(|e| local.edges.contains(e)) {
                    continue;
                }
                // A vertex loop has no boundary edge. Its point uses the
                // face zone, not that other vertex's possibly wide radius.
                let face_zone = tol::zone_tol3d(k, b.face(f)?.tolerance);
                let mut adjacent_vertex = false;
                for &w in &vertex_loops {
                    let point = b.vertex(w)?.point;
                    if local.anchors.iter().any(|&(anchor, zone)| {
                        anchor.distance(point) <= tol::xsect_tol_3d_from_zones(k, zone, face_zone)
                    }) {
                        adjacent_vertex = true;
                        break;
                    }
                }
                if adjacent_vertex {
                    continue;
                }
            }
            let Some(surface) = surface.as_ref() else {
                report_vertex_exclusion(b, r, v, EntityRef::Face(f), None)?;
                excluded.insert(v);
                continue;
            };
            // A singular pole can touch the interior of another face without a
            // shared edge ID. Test only fixed curve ends at edge/face accuracy;
            // the widened vertex radius must never define this adjacency.
            let mut adjacent = false;
            let mut uncertain = false;
            if let Some(local) = neighbourhoods.get(&v) {
                let face_zone = tol::zone_tol3d(k, b.face(f)?.tolerance);
                for &(anchor, zone) in &local.anchors {
                    let limit = tol::xsect_tol_3d_from_zones(k, zone, face_zone);
                    if bbox.is_some_and(|bounds| !bounds.contains_point(anchor, limit)) {
                        continue;
                    }
                    match face_contact(k, b, f, surface, anchor, limit, false, &mut caches)? {
                        FaceContact::Contact(_) => {
                            adjacent = true;
                            break;
                        }
                        FaceContact::Inconclusive => uncertain = true,
                        FaceContact::Clear => {}
                    }
                }
            }
            if adjacent {
                continue;
            }
            let contact = if uncertain {
                FaceContact::Inconclusive
            } else {
                face_contact(k, b, f, surface, point, radius, true, &mut caches)?
            };
            let gap = match contact {
                FaceContact::Clear => continue,
                FaceContact::Contact(gap) => Some(gap),
                FaceContact::Inconclusive => None,
            };
            report_vertex_exclusion(b, r, v, EntityRef::Face(f), gap)?;
            excluded.insert(v);
        }
    }
    for e in b.edge_list().to_vec() {
        k.check_cancelled("topology::brep::validation::vertex_exclusion")?;
        let data = b.edge(e)?;
        let Some(curve) = data.curve.as_ref() else {
            continue;
        };
        // a box that bounds the edge's curve and its zone; none proves nothing here
        let bbox = exclusion_probe(curve.certified_bounding_box(k, &data.interval))?
            .flatten()
            .map(|mut bbox| {
                bbox.expand_absolute(tol::zone_tol3d(k, data.tolerance));
                bbox
            });
        let candidates = match bbox {
            Some(bounds) => vertex_index.boxes_in_box(&bounds, 0.0),
            None => (0..vertices.len()).collect(),
        };
        let active: Vec<usize> = candidates
            .into_iter()
            .filter(|&idx| {
                let (Some(&v), Some(&(point, radius))) = (vertices.get(idx), vertex_balls.get(idx))
                else {
                    return false;
                };
                if excluded.contains(&v) {
                    return false;
                }
                !bbox.is_some_and(|bounds| box_distance(&bounds, point) >= radius)
            })
            .collect();
        if active.is_empty() {
            continue;
        }
        let first = edge::vertex(b, e)?;
        let last = edge::other_vertex(b, e, first)?;
        for idx in active {
            k.check_cancelled("topology::brep::validation::vertex_exclusion")?;
            let (Some(&v), Some(&(point, radius))) = (vertices.get(idx), vertex_balls.get(idx))
            else {
                continue;
            };
            if Some(v) == first || Some(v) == last || excluded.contains(&v) {
                continue;
            }
            let drop = exclusion_probe(curve.drop_point(
                k,
                &data.interval,
                point,
                None,
                b.tolerance(),
                None,
                SolverOperation::Minimize,
            ))?;
            let Some(drop) = drop.filter(|drop| drop.success && drop.distance.is_finite()) else {
                report_vertex_exclusion(b, r, v, EntityRef::Edge(e), None)?;
                excluded.insert(v);
                continue;
            };
            if drop.distance <= radius {
                if let std::collections::btree_map::Entry::Vacant(entry) = neighbourhoods.entry(v) {
                    let Some(local) = exclusion_probe(vertex_neighbourhood_edges(k, b, v))? else {
                        report_vertex_exclusion(b, r, v, EntityRef::Edge(e), None)?;
                        excluded.insert(v);
                        continue;
                    };
                    entry.insert(local);
                }
                if neighbourhoods
                    .get(&v)
                    .is_some_and(|local| local.edges.contains(&e))
                {
                    continue;
                }
                report_vertex_exclusion(b, r, v, EntityRef::Edge(e), Some(drop.distance))?;
                excluded.insert(v);
            } else if !curve_clears(k, curve, &data.interval, data.tolerance, point, radius)? {
                // the solve found no contact but boxes cannot prove there is none
                report_vertex_exclusion(b, r, v, EntityRef::Edge(e), None)?;
                excluded.insert(v);
            }
        }
    }
    Ok(())
}
