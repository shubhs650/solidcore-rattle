// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_faces::holes` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

#[allow(unused_imports)]
use ::solidcore_blend::methods::*;


use super::{
    face_across, face_edges, marked_moved, FollowedBlendMark, OffsetFacesExecutive,
    OffsetFacesRefusal, MARK_MOVED, TANGENCY_TOL_DEG,
};
use crate::blend::feature_executive::{defeature_and_rebuild, remove_patch_rims, RebuildBrepType};
use crate::boolean::api_brep::boolean_difference;
use crate::error::{EntityRef, Result};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::offset::offset_executive::consumed;
use crate::primitive::api_primitives::create_cylinder_on;
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::recognise::analytic_of;
use crate::topology::{edge, Brep, FaceId};

impl OffsetFacesExecutive {

    /// (not in the fork, #24675) Gives each planar cap of a filled hole the exact plane of the
    /// moved face whose mouth it fills: a face of `supports` that is marked moved, lies across one
    /// of the cap's edges, and whose plane the cap's own lies on within `tol`. The mouth's edges
    /// already bounded that face, so they lie on its plane. The cap's own plane is fitted through
    /// the mouth. Where the mouth's curves are not exact (a wall cut through a round that was
    /// taken off), that fit tilts away from the face by more than the join between them allows.
    ///
    /// # Errors
    ///
    /// Those of the topology queries and of the surface's replacement.
    pub fn lay_caps_on_moved_planes(
        k: &mut Kernel,
        b: &mut Brep,
        caps: &[FaceId],
        supports: &[FaceId],
        tol: f64,
    ) -> Result<()> {
        let cos_tol = det::cos(TANGENCY_TOL_DEG * (crate::math::PI / 180.0));
        for &c in caps {
            let Some(cap) = consumed::plane(b, c)? else {
                continue;
            };
            let mut host = None;
            for e in face_edges(b, c)? {
                let Some(g) = face_across(b, e, c)? else {
                    continue;
                };
                if !supports.contains(&g)
                    || !FollowedBlendMark::has(b, Some(EntityRef::Face(g)), MARK_MOVED)
                {
                    continue;
                }
                let Some(plane) = consumed::plane(b, g)? else {
                    continue;
                };
                if cap.normal.dot(plane.normal) >= cos_tol
                    && (cap.origin - plane.origin).dot(plane.normal).abs() <= tol
                {
                    host = Some(g);
                    break;
                }
            }
            let Some(g) = host else {
                continue;
            };
            let Some(surface) = b.face(g)?.surface.clone() else {
                continue;
            };
            crate::topology::brep::p3::with_kernel_callbacks(k, b, |k, b, env| {
                let face_ref = (env.key_of)(EntityRef::Face(c));
                crate::topology::brep::p2::replace_surface(
                    k,
                    b,
                    env,
                    c,
                    surface,
                    face_ref,
                    crate::topology::brep::p2::OldSurface::Delete,
                    true,
                )
                .map(drop)
            })?;
        }
        Ok(())
    }
}
