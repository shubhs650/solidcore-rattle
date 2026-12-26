// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::assert_valid::wrapped` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::wrapped::*;
pub(crate) use ::solidcore_intersect::surface::surface::assert_valid::wrapped::*;
use crate::methods::*;

use super::{Reporter, UNDEF};
use crate::error::{Result, SolidError};
use crate::geom::assert_array::labels::{OFFSET_SURFACE_TYPE, SRF_IN_VOLUME_TYPE};
use crate::geom::assert_array::ObjectKey;
use crate::kernel::Kernel;
use crate::surface::offset_surface::BASE_OWNER;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry};
use crate::surface::surface::{Surface, SurfaceKind};

// ---- SmSrfInVolume ----------------------------------------------------------------------

/// `SmSrfInVolume::AssertValid` (no base-class call upstream).
pub(super) fn srf_in_volume_assert_valid(
    k: &Kernel,
    s: &Surface,
    r: &mut Reporter<'_>,
) -> Result<bool> {
    let SurfaceKind::SrfInVolume(siv) = s.kind() else {
        return Err(invalid("not a surface in a volume"));
    };
    // bounds the recursion into the base surface (and its own wrappers)
    check_geometry_nesting(NestedGeometry::Surface(s), 0, OP)?;
    let owner_flag = siv.owner_flag();

    /*  0 */
    // test contained surface
    let surface_ok =
        siv.surface()
            .assert_valid(k, r.list.as_deref_mut(), r.level, contained_key(r.key, 1))?;
    let mut rtn = r.report(SRF_IN_VOLUME_TYPE, 0, 0, surface_ok, UNDEF, UNDEF)?;

    /*  1 */
    // test contained volume
    let volume_key = contained_key(r.key, 2);
    let mut maps = 0_u64;
    let volume_ok =
        siv.volume()
            .assert_valid(r.list.as_deref_mut(), r.level, volume_key, &mut || {
                maps = maps.wrapping_add(1);
                Ok(ObjectKey(volume_key.0.wrapping_add(maps)))
            })?;
    rtn &= r.report(SRF_IN_VOLUME_TYPE, 1, 0, volume_ok, UNDEF, UNDEF)?;

    /*  2 */
    // Bad BaseSurface Owner (the owner is this object whenever bit 1 is set)
    rtn &= r.report(SRF_IN_VOLUME_TYPE, 2, 0, owner_flag & 1 != 0, UNDEF, UNDEF)?;

    /*  3 */
    // Bad BaseVolume Owner (the owner is this object whenever bit 2 is set)
    rtn &= r.report(SRF_IN_VOLUME_TYPE, 3, 0, owner_flag & 2 != 0, UNDEF, UNDEF)?;

    /*  4 */
    // Bad BaseSurface Context (one kernel)
    rtn &= r.report(SRF_IN_VOLUME_TYPE, 4, 0, owner_flag & 1 != 0, UNDEF, UNDEF)?;

    /*  5 */
    // Bad BaseVolume Context (one kernel)
    rtn &= r.report(SRF_IN_VOLUME_TYPE, 5, 0, owner_flag & 2 != 0, UNDEF, UNDEF)?;

    // all done
    Ok(rtn)
}
