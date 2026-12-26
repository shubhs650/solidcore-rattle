// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The validity checks of the surfaces that wrap another surface (`SmOffsetSurface`,
//! `SmSrfInVolume`); the volume checks a surface in a volume nests into are
//! [`Volume::assert_valid`](crate::surface::volume::Volume::assert_valid).
//!
//! Upstream: `source/SMLib/src/SmOffsetSurface.cpp`, `source/SMLib/src/SmSrfInVolume.cpp`.
//!
//! | Rust                                     | Upstream                              |
//! |------------------------------------------|---------------------------------------|
//! | `offset_surface_assert_valid` (private)  | `SmOffsetSurface::AssertValid`        |
//! | `srf_in_volume_assert_valid` (private)   | `SmSrfInVolume::AssertValid`          |
//!
//! Deviations:
//! - **Contained identities.** Reports about contained objects name keys derived from
//!   the container's key `key` (wrapping): `8 * key + 1` for a surface in a volume's
//!   base surface, `+ 2` for its volume and `+ 2 + n` for the `n`-th map of the volume's
//!   next-map chain. Upstream compares object addresses; only distinctness matters.
//! - **Context tests** (`SmOffsetSurface` 0, `SmSrfInVolume` 4, 5) compare contexts:
//!   one kernel is the only context, so only their owner-flag part can fail.
//! - **Owner links.** `SmSrfInVolume` 2, 3 read the contained objects' owners, which
//!   upstream sets to this object wherever an owner bit is set (constructors,
//!   `SetOwnerFlag`, the setters, `ReadFromDB`); the port does not model those links,
//!   so the tests are the owner bits. `SmOffsetSurface` 1 is that the offset owns its
//!   base and the base's owner is [`BASE_OWNER`] (a shared base's owner is its caller's).
//! - **Self-intersection** (`SmOffsetSurface` 2): upstream ignores the status of
//!   `GlobalSurfaceIntersect` and counts the curve types it left in the array; the port
//!   counts those of [`Surface::global_surface_intersect_with_partial`] the same way and
//!   propagates only [`SolidError::Unported`]. For a face's surface it runs through
//!   the caller's face-aware cache context
//!   ([`Surface::assert_valid_with_face_context`]), as upstream's cache reaches the
//!   face through the surface.
//! - **Recursion.** Before a surface in a volume checks its base surface, its whole
//!   owned geometry is checked to nest at most `MAX_GEOMETRY_NESTING` deep
//!   ([`check_geometry_nesting`]), which bounds the surface recursion.
pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::wrapped::*;
use crate::methods::*;

use super::{Reporter, UNDEF};
use crate::error::{Result, SolidError};
use crate::geom::assert_array::labels::{OFFSET_SURFACE_TYPE, SRF_IN_VOLUME_TYPE};
use crate::geom::assert_array::ObjectKey;
use crate::kernel::Kernel;
use crate::surface::offset_surface::BASE_OWNER;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry};
use crate::surface::surface::{Surface, SurfaceKind};

// ---- SmOffsetSurface --------------------------------------------------------------------

/// `SmOffsetSurface::AssertValid`.
pub fn offset_surface_assert_valid(
    k: &Kernel,
    s: &Surface,
    r: &mut Reporter<'_>,
) -> Result<bool> {
    let SurfaceKind::OffsetSurface(off) = s.kind() else {
        return Err(invalid("not an offset surface"));
    };
    let mut rtn = true;

    // call the base class AssertValid
    rtn &= if r.bases() {
        super::surface_assert_valid(k, s, r)?
    } else {
        true
    };

    /*  0 */
    // m_pSurface shares the same context (one kernel)
    rtn &= r.report(OFFSET_SURFACE_TYPE, 0, 0, true, UNDEF, UNDEF)?;

    /*  1 */
    // Bad m_pSurface Owner
    let owner_ok = off.owns_surface() && off.base_surface().owner() == Some(BASE_OWNER);
    rtn &= r.report(OFFSET_SURFACE_TYPE, 1, 0, owner_ok, UNDEF, UNDEF)?;

    /*  2 */
    // Self-intersecting surface interior (status ignored: the curve types left count)
    let uv_domain = s.natural_uv_domain_with_nurb(k)?;
    // (a face's surface solves through its face-aware cache context: upstream's
    // smsurf_GetSurfaceCache reaches the face through the surface)
    let (xsect, status) = match r.face.as_mut() {
        Some((context, handle)) => s.global_surface_intersect_with_partial_context(
            k,
            [Some(*handle), Some(*handle)],
            &mut **context,
            &uv_domain,
            s,
            &uv_domain,
            [false, false],
            None,
            None,
        ),
        None => s.global_surface_intersect_with_partial(
            k,
            &uv_domain,
            s,
            &uv_domain,
            [false, false],
            None,
            None,
        ),
    };
    if let Err(e) = status {
        if e.is_unported_or_cancelled() {
            return Err(e);
        }
    }
    // If the surface does not intersect, then pOptCurveTypes is an empty array
    rtn &= r.report(
        OFFSET_SURFACE_TYPE,
        2,
        0,
        xsect.curve_types.is_empty(),
        UNDEF,
        UNDEF,
    )?;

    // all done
    Ok(rtn)
}
