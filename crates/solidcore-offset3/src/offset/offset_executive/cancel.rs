// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::cancel` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset1::offset::offset_executive::cancel::*;
pub(crate) use ::solidcore_offset2::offset::offset_executive::cancel::*;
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

/// Remove only the shared regions of coincident, oppositely oriented planes. The copies of
/// the faces the shell opens take no part ([`open_face_copies`]): the merge resolves what an
/// inset shares with one.
/// Copied patch attributes travel through the planar booleans; replacement and
/// deletion notify under the offset result's caller-owned identities.
///
/// The executive's offset correspondence follows each replaced face to the fragments
/// that took its place, so they keep its role and its merge exclusions.
pub(super) fn coincident_opposites(
    exec: &mut OffsetExecutive,
    k: &mut Kernel,
    original: &Brep,
    b: &mut Brep,
    notifications: &mut OffsetNotifications<'_>,
) -> Result<()> {
    super::spurs::repair(exec, k, b, notifications)?;
    super::empty::remove(k, b, notifications)?;
    let open_copies = open_face_copies(exec, original)?;
    let mut planes = Vec::new();
    for f in bp1::faces(b, None)? {
        if open_copies.contains(&f) {
            continue;
        }
        if let Some(p) = planar_face(b, f)? {
            planes.push(p);
        }
    }
    let tolerance = b.tolerance();
    let mut selected = Vec::new();
    for &p in &planes {
        k.check_cancelled(OP)?;
        if planes.iter().any(|&q| {
            p.id != q.id && opposite(p, q, tolerance) && !share_an_original(exec, p.id, q.id)
        }) {
            selected.push(p);
        }
    }
    if selected.is_empty() {
        return Ok(());
    }
    attributes::write_back_attributes(b, notifications.result_key_of, notifications.attributes)?;
    let mut sheets = Vec::new();
    for face in selected {
        k.check_cancelled(OP)?;
        sheets.push(Some(copy_sheet(k, b, face)?));
    }
    // Original source-face pairs form a finite work list. New boolean fragments
    // remain in their source's sheet and never create another pair to revisit.
    let count = sheets.len();
    for i in 0..count {
        let mut a = take_sheet(&mut sheets, i)?;
        for j in i.saturating_add(1)..count {
            k.check_cancelled(OP)?;
            let mut other = take_sheet(&mut sheets, j)?;
            if !share_an_original(exec, a.source.id, other.source.id) {
                cancel_pair(k, &mut a, &mut other)?;
            }
            put_sheet(&mut sheets, j, other)?;
        }
        put_sheet(&mut sheets, i, a)?;
    }
    let replacements: Vec<_> = sheets.into_iter().flatten().filter(|s| s.changed).collect();
    if replacements.is_empty() {
        return Ok(());
    }
    let removed: Vec<_> = replacements.iter().map(|s| s.source.id).collect();
    let mut stores = NotificationStores {
        records: &mut *notifications.records,
        attributes: &mut *notifications.attributes,
        key_of: notifications.result_key_of,
    };
    NotifyState::from_kernel_stores(&mut stores).with_kernel_env(k, |k, env| {
        for sheet in &replacements {
            if bp1::faces(&sheet.brep, None)?.is_empty() {
                exec.replace_face_relations(sheet.source.id, &[])?;
            } else {
                let before: BTreeSet<FaceId> = bp1::faces(b, None)?.into_iter().collect();
                bp3::merge_brep(
                    k,
                    env,
                    b,
                    &sheet.brep,
                    &loopuse::notify_ref,
                    None,
                    None,
                    false,
                )?;
                let fragments: Vec<FaceId> = bp1::faces(b, None)?
                    .into_iter()
                    .filter(|f| !before.contains(f))
                    .collect();
                exec.replace_face_relations(sheet.source.id, &fragments)?;
            }
        }
        let editing = b.editing_enabled();
        bp5::remove_faces_notified(k, b, editing, &removed, env)
    })?;
    b.refresh_cached_topology();
    Ok(())
}
