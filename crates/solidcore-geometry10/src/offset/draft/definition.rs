// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::draft::definition` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::offset::draft::definition::*;
pub(crate) use ::solidcore_geometry6::offset::draft::definition::*;
pub(crate) use ::solidcore_geometry8::offset::draft::definition::*;
pub(crate) use ::solidcore_geometry9::offset::draft::definition::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::as_b_spline;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{above, distance, unit, unit_error};
use crate::geom::tol::are_same;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::ControlPointForm;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::nurbs::srf_basic::Surface as Nurb;
use crate::offset::construction::sheets::offset_bound;
use crate::surface::cone::Cone;
use crate::surface::implicit::{lies_on, AnalyticSupport, Implicit};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::{Result, SolidError};

/// Methods of [`Cone`] that need more than its own crate has.
pub trait ConeInGeometry10: Sized {
    fn drafted_about_plane(
        &self,
        k: &Kernel,
        outward: bool,
        draft: &Draft,
    ) -> Result<std::result::Result<Cone, DraftRefusal>>;
}

impl ConeInGeometry10 for Cone {
    /// Not upstream (SolidCraft's `drafted_cone`, tangency-labs/smlib#27, #53): the cone a
    /// face on this cone or cylinder about the pull becomes drafted by `draft`, about its
    /// circle on the neutral plane, so that it leans in going along the pull; `outward`,
    /// whether the face's outer faceuse runs with the surface's normal, says whether the face
    /// looks away from the axis (a pin, its radius shrinking along the pull) or towards it (a
    /// hole, growing). The NURB keeps its parameters, each control point moved radially by
    /// the new radius over the old at its height, so the face's UV trims stay valid: for a
    /// cylinder [`Cone::lean_cylinder`], for a cone the same edit on [`Cone::base_mut`], then
    /// the analytic data rebuilt. The result carries no definition; [`draft_surface`] gives
    /// it one.
    ///
    /// # Errors
    ///
    /// The errors of the evaluations, the edits and the rebuild that are no operation failure
    /// (`SolidError::is_operation_failure`). A pull not along the axis, an axis in the neutral
    /// plane, a sense not proved, or a cone that would close within the face's span is an
    /// `Ok(Err(refusal))`, as is an operation failure of the edits.
    fn drafted_about_plane(
        &self,
        k: &Kernel,
        outward: bool,
        draft: &Draft,
    ) -> Result<std::result::Result<Cone, DraftRefusal>> {
        let d = match cone_draft(self, outward, draft)? {
            Ok(d) => d,
            Err(refusal) => return Ok(Err(refusal)),
        };
        let pull = d.along;
        if self.is_cylinder() {
            return match cone_edit(self.lean_cylinder(k, d.turned * d.sense, d.v0))? {
                Ok(cone) => Ok(Ok(self.drafted_on_source_axis(
                    k,
                    cone.rev.base().copy(),
                    d,
                )?)),
                Err(refusal) => Ok(Err(refusal)),
            };
        }
        let mut cone = self.clone();
        let net = cone.base_mut();
        let (nu, nv) = (
            net.number_control_points(SurfParamType::U),
            net.number_control_points(SurfParamType::V),
        );
        for i in 0..nu {
            for j in 0..nv {
                let (p, w) = match cone_edit(net.control_point(
                    ControlPointForm::EuclideanRational,
                    i,
                    j,
                ))? {
                    Ok(pw) => pw,
                    Err(refusal) => return Ok(Err(refusal)),
                };
                let h = (p - d.centre).dot(pull);
                let (was, now) = (self.radius(d.v0 + h * d.sense), d.r0 + h * d.turned);
                if !(was > 0.0 && now > 0.0) {
                    return Ok(Err(DraftRefusal::ConeCloses));
                }
                let foot = d.centre + pull * h;
                let moved = foot + (p - foot) * (now / was);
                if let Err(refusal) = cone_edit(net.set_control_point(
                    ControlPointForm::EuclideanRational,
                    i,
                    j,
                    moved,
                    w,
                ))? {
                    return Ok(Err(refusal));
                }
            }
        }
        // `CopyAndAddAnalytics`: the cone's analytic data from its edited NURB.
        if let Err(refusal) = cone_edit(cone.rebuild_step_from_nurb_parameters(k))? {
            return Ok(Err(refusal));
        }
        Ok(Ok(self.drafted_on_source_axis(
            k,
            cone.rev.base().copy(),
            d,
        )?))
    }
}
