// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Cancel overlapping planar offset patches with opposite orientations.
//!
//! The two signed sheets contribute nothing where they overlap. Exact planar
//! differences retain their non-overlapping regions before the solid merge sees
//! coincident edges. Original face pairs are visited once; their evolving sheet
//! remainders stay in private B-reps until every cancellation is constructed.
//! Upstream: none (regularized inner offsets).
//! Deviations: no recursion or retries; each planar boolean runs the existing
//! kernel pipeline.
pub(crate) use ::solidcore_offset1::offset::offset_executive::cancel::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeSet;

use super::attributes;
use super::p1::OffsetExecutive;
use super::p2::OffsetNotifications;
use crate::blend::feature_executive::copy_faces_carrying;
use crate::boolean::api_brep::{boolean_2d, Boolean2d, Boolean2dOutcome};
use crate::error::offset::OffsetFailure;
use crate::error::{EntityRef, Failure, Result, SolidError};
use crate::geom::tol::USE_DEFAULT;
use crate::kernel::Kernel;
use crate::math::{max2, Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::gamma;
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::{p1 as bp1, p3 as bp3, p5 as bp5};
use crate::topology::edge::{NotificationStores, NotifyState};
use crate::topology::face::p2 as face2;
use crate::topology::shell::ShellMembers;
use crate::topology::{loopuse, Brep, FaceId, FaceuseId};

pub const OP: &str = "offset::offset_executive::cancel";

/// A defect of the cancellation, naming the step that failed and, where there is
/// one, the face it failed on.
#[track_caller]
pub fn defect(why: &'static str, face: Option<FaceId>) -> SolidError {
    let failure = Failure::new(OP, OffsetFailure::Defect { why });
    match face {
        Some(face) => failure.at(EntityRef::Face(face)),
        None => failure,
    }
    .into_error()
}

#[derive(Clone, Copy)]
pub struct PlanarFace {
    pub id: FaceId,
    pub origin: Point3,
    pub normal: Vec3,
}

/// The construction-side use of an independent offset sheet. The upward use is
/// always `Same`; the native shell head retains the orientation given to `MakeFace`.
pub fn signed_sheet_faceuse(b: &Brep, f: FaceId) -> Result<Option<FaceuseId>> {
    let Some(up) = face2::upward_faceuse(b, f)? else {
        return Ok(None);
    };
    let Some(shell) = b.faceuse(up)?.shell else {
        return Ok(None);
    };
    let ShellMembers::Faceuses(members) = &b.shell(shell)?.members else {
        return Ok(None);
    };
    let [first, second] = members.as_slice() else {
        return Ok(None);
    };
    let a = b.faceuse(*first)?;
    let c = b.faceuse(*second)?;
    Ok((a.face == Some(f)
        && c.face == Some(f)
        && a.shell == Some(shell)
        && c.shell == Some(shell)
        && a.mate == Some(*second)
        && c.mate == Some(*first)
        && matches!(
            (a.orientation, c.orientation),
            (OrientType::Same, OrientType::Opposite) | (OrientType::Opposite, OrientType::Same)
        ))
    .then_some(*first))
}

pub fn planar_face(b: &Brep, id: FaceId) -> Result<Option<PlanarFace>> {
    let Some(surface) = b.face(id)?.surface.as_ref() else {
        return Ok(None);
    };
    let SurfaceKind::Plane(p) = surface.kind() else {
        return Ok(None);
    };
    let Some(fu) = signed_sheet_faceuse(b, id)? else {
        return Ok(None);
    };
    let sign = if b.faceuse(fu)?.orientation == OrientType::Same {
        1.0
    } else {
        -1.0
    };
    Ok(Some(PlanarFace {
        id,
        origin: p.position().origin(),
        normal: p.evaluate_normal().unitize()? * sign,
    }))
}

/// Opposite planes the planar Boolean accepts as coincident: within roundoff, and
/// closer than twice the sheets' tolerance, the bound `boolean_2d_keyed` applies.
pub fn opposite(a: PlanarFace, b: PlanarFace, tolerance: f64) -> bool {
    let gap = a.normal.dot(b.origin - a.origin).abs();
    let magnitude = a.normal.x.abs() * (a.origin.x.abs() + b.origin.x.abs())
        + a.normal.y.abs() * (a.origin.y.abs() + b.origin.y.abs())
        + a.normal.z.abs() * (a.origin.z.abs() + b.origin.z.abs());
    // Resolve independently computed descriptions of the same support plane
    // within their subtraction/dot-product roundoff, not a geometric distance.
    magnitude.is_finite()
        && a.normal == -b.normal
        && gap <= gamma(32) * magnitude
        && gap < 2.0 * tolerance
}

/// Whether offset faces `a` and `b` stand for a common original face. Such faces are
/// pieces of one source face (a face rebuilt where its loops crossed, with an island
/// of its own), not opposing walls: their opposite construction sides are bookkeeping,
/// and cancelling them would delete the island.
pub fn share_an_original(exec: &OffsetExecutive, a: FaceId, b: FaceId) -> bool {
    let of_a = exec.faceuse_to_faces.firsts(a);
    exec.faceuse_to_faces
        .firsts(b)
        .iter()
        .any(|original| of_a.contains(original))
}

/// The copies, among the offset's faces, of the faces the shell opens. Such a copy is not an
/// inset: it stays on the input's face and keeps that face's side, which points out of the
/// cavity, where every inset's signed side points into it. Beside an inset that closes the
/// cavity on the same plane it therefore reads as opposite, though the two close it from the
/// same side: cancelling them would open the cavity there (solidcraft#32439).
pub fn open_face_copies(exec: &OffsetExecutive, original: &Brep) -> Result<BTreeSet<FaceId>> {
    let open: BTreeSet<FaceId> = exec.shell_faces().iter().copied().collect();
    let mut copies = BTreeSet::new();
    if open.is_empty() {
        return Ok(copies);
    }
    for faceuse in exec.faceuse_to_faces.all_firsts() {
        if original
            .faceuse(faceuse)?
            .face
            .is_some_and(|f| open.contains(&f))
        {
            copies.extend(exec.faceuse_to_faces.seconds(faceuse));
        }
    }
    Ok(copies)
}

pub struct Sheet {
    pub source: PlanarFace,
    pub brep: Brep,
    pub changed: bool,
}

pub fn copy_sheet(k: &mut Kernel, source: &mut Brep, face: PlanarFace) -> Result<Sheet> {
    let mut brep = bp3::new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    brep.set_tolerance(source.tolerance());
    brep.set_editing_enabled(true);
    let (_, copied) = copy_faces_carrying(k, source, &[face.id], &mut brep, true)?;
    if !copied {
        return Err(defect(
            "copying an offset face into its own sheet produced no face, though \
             the face is a live planar sheet of the offset",
            Some(face.id),
        ));
    }
    brep.refresh_cached_topology();
    keep_orientation(&mut brep, face.normal)?;
    Ok(Sheet {
        source: face,
        brep,
        changed: false,
    })
}

fn planar_boolean(k: &mut Kernel, a: Brep, b: Brep, operation: Boolean2d) -> Result<Brep> {
    match privately(k, |k| boolean_2d(k, a, b, operation))? {
        Boolean2dOutcome::Result(result) => Ok(result),
        Boolean2dOutcome::Unassigned { .. } => Err(defect(
            "the planar Boolean of two offset sheets left its result unassigned, though \
             both operands are planar sheets of one plane",
            None,
        )),
    }
}

fn keep_orientation(b: &mut Brep, normal: Vec3) -> Result<()> {
    for f in bp1::faces(b, None)? {
        let Some(p) = planar_face(b, f)? else {
            return Err(defect(
                "a fragment of a planar sheet is not a planar sheet face, though a \
                 planar Boolean keeps the plane of its operands",
                Some(f),
            ));
        };
        if p.normal == -normal {
            // CopyFaces and Boolean2D can choose the other circular-list head.
            // Retain the known construction side of this independent sheet.
            let fu = signed_sheet_faceuse(b, f)?.ok_or_else(|| {
                defect(
                    "a sheet fragment is not a two-sided lamina face, though a planar \
                     Boolean of two sheets leaves laminas",
                    Some(f),
                )
            })?;
            let shell = b
                .faceuse(fu)?
                .shell
                .ok_or_else(|| defect("a sheet fragment's face use has no shell", Some(f)))?;
            let ShellMembers::Faceuses(members) = &mut b.shell_mut(shell)?.members else {
                return Err(defect(
                    "a sheet fragment's shell is not a list of face uses",
                    Some(f),
                ));
            };
            // The first member moves to the end, as `rotate_left(1)` would, without its panic on
            // an empty list.
            let rotated: Vec<_> = members
                .iter()
                .skip(1)
                .chain(members.iter().take(1))
                .copied()
                .collect();
            *members = rotated;
        } else if p.normal != normal {
            return Err(defect(
                "a sheet fragment has a normal that is neither side of its source's \
                 plane, though a planar Boolean keeps the plane of its operands",
                Some(f),
            ));
        }
    }
    Ok(())
}

pub fn cancel_pair(k: &mut Kernel, a: &mut Sheet, b: &mut Sheet) -> Result<()> {
    let tolerance = max2(a.brep.tolerance(), b.brep.tolerance());
    if !opposite(a.source, b.source, tolerance)
        || bp1::faces(&a.brep, None)?.is_empty()
        || bp1::faces(&b.brep, None)?.is_empty()
    {
        return Ok(());
    }
    let intersection = planar_boolean(
        k,
        a.brep.clone_standing_for_self()?,
        b.brep.clone_standing_for_self()?,
        Boolean2d::Intersection,
    )?;
    if bp1::faces(&intersection, None)?.is_empty() {
        return Ok(());
    }
    // Both differences use the same pre-cancellation sheets. Updating A first
    // must not make B retain the very overlap that has just been removed from A.
    let mut new_a = planar_boolean(
        k,
        a.brep.clone_standing_for_self()?,
        b.brep.clone_standing_for_self()?,
        Boolean2d::Difference,
    )?;
    let mut new_b = planar_boolean(
        k,
        b.brep.clone_standing_for_self()?,
        a.brep.clone_standing_for_self()?,
        Boolean2d::Difference,
    )?;
    keep_orientation(&mut new_a, a.source.normal)?;
    keep_orientation(&mut new_b, b.source.normal)?;
    a.brep = new_a;
    b.brep = new_b;
    a.changed = true;
    b.changed = true;
    Ok(())
}

pub fn take_sheet(sheets: &mut [Option<Sheet>], index: usize) -> Result<Sheet> {
    sheets
        .get_mut(index)
        .and_then(Option::take)
        .ok_or_else(|| defect("a sheet of the cancellation list is missing", None))
}

pub fn put_sheet(sheets: &mut [Option<Sheet>], index: usize, sheet: Sheet) -> Result<()> {
    let slot = sheets
        .get_mut(index)
        .ok_or_else(|| defect("a sheet slot of the cancellation list is missing", None))?;
    *slot = Some(sheet);
    Ok(())
}
