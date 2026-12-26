// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_removal` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_removal::*;
pub(crate) use ::solidcore_blend5::blend::fillet_removal::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::curve::curve::p6::DroppedPoint;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, RemovalInput, RemovalRefusal as R, RemovalStop};
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::NotifyOperation;
use crate::geom::tol;
use crate::geom::vector2d::{Point2, Vec2};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::plane::Plane;
use crate::surface::surface::p3::set_out_of_bounds_enabled;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p2::{self as brep_p2, NotifyArg};
use crate::topology::brep::p3::{self as brep_p3, with_kernel_callbacks, DeleteFaceOptions};
use crate::topology::brep::p4::{self as brep_p4, DeleteEnv};
use crate::topology::edge::{self, SetCurveOptions};
use crate::topology::edgeuse::p1::{self as eu1, UvTrimCurveArg};
use crate::topology::edgeuse::p3::get_or_create_uv_trim_curve;
use crate::topology::topology_traverser::Marks;
use crate::topology::{vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, LoopuseStart, VertexId};
pub mod chain_edit;
pub mod ring;

/// `SmBrep::DeleteFilletFace(pFilletFace, pd3dTol)`: removes the four-sided fillet face
/// `fillet_face` and closes the hole with the sharp edge where its tangent faces meet
/// ([`FilletRemoval::remove_face`]); `tol_3d` defaults to the face's tolerance. A ring
/// fillet goes to [`ring::RingFilletRemoval`] instead (WR-605, not upstream).
///
/// # Errors
///
/// `SM_ERR` when editing is not enabled, the face is not a removable fillet or an
/// intersection fails; those of [`FilletRemoval::remove_face`].
pub fn delete_fillet_face(
    k: &mut Kernel,
    b: &mut Brep,
    fillet_face: FaceId,
    tol_3d: Option<f64>,
) -> Result<()> {
    // check state - m_bEditingEnabled must be on
    if !b.editing_enabled() {
        return Err(editing_disabled());
    }
    let tol_3d = match tol_3d {
        Some(t) => t,
        None => crate::topology::face::p2::tolerance(b, fillet_face)?,
    };
    // Not upstream (WR-605; SolidCraft change, tangency-labs/smlib 52bfef0): a ring
    // fillet (closed rails, no ends) has its own removal. Not the fork's: the ring test
    // reads the rails' tangency, which may make UV trim curves, on a copy standing for
    // the B-rep, so a face that is no ring reaches the four-sided removal (or its
    // refusal) exactly as it was.
    let mut scratch = b.clone_standing_for_self()?;
    if ring::RingFilletRemoval::is_ring(k, &mut scratch, Some(fillet_face), TANGENCY_TOL_DEG)? {
        let mut removal = ring::RingFilletRemoval::new(fillet_face, tol_3d);
        let r = removal.remove_face(k, b);
        // (not upstream: the port's cached topology fields, true again for the caller)
        b.refresh_cached_topology();
        return r;
    }
    // Not upstream: a ring chamfer too, decided and planned on the copy, so the
    // B-rep is edited only by a planned removal and any other face is left as it was.
    if let Some(planned) =
        ring::RingFilletRemoval::planned_chamfer(k, &mut scratch, fillet_face, tol_3d)?
    {
        let r = planned.remove(k, b);
        // (not upstream: the port's cached topology fields, true again for the caller)
        b.refresh_cached_topology();
        return r;
    }
    let mut removal = FilletRemoval::new(fillet_face, tol_3d);
    let r = removal.remove_face(k, b);
    // (not upstream: the port's cached topology fields, true again for the caller)
    b.refresh_cached_topology();
    r
}
