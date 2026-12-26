// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::offset_surface::*;
pub(crate) use ::solidcore_geometry6::surface::offset_surface::*;
pub(crate) use ::solidcore_geometry8::surface::offset_surface::*;
pub(crate) use ::solidcore_geometry9::surface::offset_surface::*;
pub(crate) use ::solidcore_geometry10::surface::offset_surface::*;
use crate::methods::*;

use crate::math::det;
use core::f64::consts::PI;
use core::ptr;
use core::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, PoisonError};

use crate::curve::curve::Curve;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::{are_same, is_zero};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{min3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, LocationType, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::srf_adv::p1::{eval_pt_derivs_unbounded, UnboundedExtension};
use crate::nurbs::srf_adv::p3::ExtendContinuity;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::SurfaceBoxes;
use crate::surface::surface::p2::{
    check_geometry_nesting, is_kind_of as surface_is_kind_of, NestedGeometry, SurfaceEvaluate,
    B_SPLINE_SURFACE_TYPE, MAX_GEOMETRY_NESTING, OFFSET_SURFACE_TYPE,
};
use crate::surface::surface::p7::base_evaluate_normal;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};
use crate::topology::geometry_write::write_surface_at;

/// Methods of [`OffsetSurface`] that need more than its own crate has.
pub trait OffsetSurfaceInBrep5: Sized {
    fn continue_as_itself(
        k: &Kernel,
        surface: &Surface,
        lo: Point2,
        hi: Point2,
    ) -> Result<Surface>;
    fn closed_round_its_axis(
        k: &Kernel,
        surface: &Surface,
        over: &Extent2d,
    ) -> Result<Option<Surface>>;
}

impl OffsetSurfaceInBrep5 for OffsetSurface {
    /// The fork's `SmOffsetSurface::ContinueAsItself` (tangency-labs/smlib@db4a655):
    /// `surface` ([`Self::continues_as_itself`]) continued as itself over at least `lo` to
    /// `hi`, as the fillet's offset surfaces continue their bases (`sm_ExtendAsItself`):
    /// each end span's rational arc or straight line carried on, the same surface at the
    /// same parameters over its own domain, its analytic kind given back
    /// (`CopyAndAddAnalytics`). Round its axis it reaches no further than closing the
    /// turn: asked for more, it closes it. Within its own domain the result is a copy.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a surface that does not continue as itself; those of the copy, the
    /// turn and the extension.
    fn continue_as_itself(
        k: &Kernel,
        surface: &Surface,
        lo: Point2,
        hi: Point2,
    ) -> Result<Surface> {
        if !Self::continues_as_itself(surface) {
            return Err(SolidError::surface(
                OP_EXTEND,
                SurfaceFailure::DoesNotContinueAsItself,
            ));
        }
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        if domain.contains_point(lo, 0.0) && domain.contains_point(hi, 0.0) {
            return surface.copy(k);
        }
        let turn = rot_turn(revolution_of(k, surface)?.0)?;
        let mut lo = Point2::new(
            smos_min(lo.x, domain.min().x),
            smos_min(lo.y, domain.min().y),
        );
        let mut hi = Point2::new(
            smos_max(hi.x, domain.max().x),
            smos_max(hi.y, domain.max().y),
        );
        let (rot_lo, rot_hi) = if turn.rot == 0 {
            (&mut lo.x, &mut hi.x)
        } else {
            (&mut lo.y, &mut hi.y)
        };
        let close = *rot_hi - *rot_lo >= turn.hi - turn.lo;
        if close {
            *rot_lo = turn.lo;
            *rot_hi = turn.hi;
        }
        // a distance to the continuation needs no orientation: its generator carries on
        // past the axis (`oriented` false)
        let extended = extend_as_itself(k, surface, lo, hi, close, false)?;
        extended.copy_and_add_analytics(k)
    }

    /// `surface` ([`Self::continues_as_itself`]) continued as itself round its axis until it
    /// closes its turn, and along its generator over at least `over`
    /// ([`Self::continue_as_itself`]); `None` for one that closes it already.
    ///
    /// # Errors
    ///
    /// As [`Self::continue_as_itself`].
    fn closed_round_its_axis(
        k: &Kernel,
        surface: &Surface,
        over: &Extent2d,
    ) -> Result<Option<Surface>> {
        if !Self::continues_as_itself(surface) {
            return Err(SolidError::surface(
                OP_EXTEND,
                SurfaceFailure::DoesNotContinueAsItself,
            ));
        }
        let rev = revolution_of(k, surface)?.0;
        if rev.end_angle_deg() - rev.start_angle_deg() >= 360.0 - EFF_ZERO_SQRT {
            return Ok(None);
        }
        let turn = rot_turn(rev)?;
        let (mut lo, mut hi) = (over.min(), over.max());
        if turn.rot == 0 {
            (lo.x, hi.x) = (turn.lo, turn.hi);
        } else {
            (lo.y, hi.y) = (turn.lo, turn.hi);
        }
        Self::continue_as_itself(k, surface, lo, hi).map(Some)
    }
}
