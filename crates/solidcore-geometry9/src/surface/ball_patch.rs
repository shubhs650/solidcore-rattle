// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::ball_patch` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::ball_patch::*;
pub(crate) use ::solidcore_geometry5::surface::ball_patch::*;
pub(crate) use ::solidcore_geometry8::surface::ball_patch::*;
use crate::methods::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::eval;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::p2::ControlPointForm;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::surface::surface::Surface;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`BallPatch`] that need more than its own crate has.
pub trait BallPatchInGeometry9: Sized {
    fn create_offset_surface(&self, k: &Kernel, signed_offset_distance: f64) -> Result<Self>;
}

impl BallPatchInGeometry9 for BallPatch {
    /// `CreateOffsetSurface`: the exact offset, the patch scaled about its centre onto the
    /// concentric sphere of radius `R + s d`, its weights unchanged (the approximation
    /// tolerance is not used).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] where the offset passes the sphere's centre
    /// ([`Self::offset_collapses`]); a defect for a control net of the wrong size; those
    /// of the evaluations, the control points and [`Self::create`].
    fn create_offset_surface(&self, k: &Kernel, signed_offset_distance: f64) -> Result<Self> {
        let side = self.normal_side(k)?;
        let new_radius = self.radius + side * signed_offset_distance;
        if !positive(new_radius) {
            return Err(SolidError::invalid_input(
                OP_OFFSET,
                "the offset passes the sphere's centre",
            ));
        }
        let scale = new_radius / self.radius;
        // the net's B-spline part, its control points scaled about the centre
        let mut net = self.net.copy();
        let cpn = self.net.control_point_net()?;
        let (u_count, v_count) = (cpn.u_count, cpn.v_count);
        let count = u_count.checked_mul(v_count).ok_or_else(|| {
            SolidError::surface(
                OP_OFFSET,
                SurfaceFailure::Defect {
                    why: "the control point count overflows, though the net holds that many points in memory",
                },
            )
        })?;
        if cpn.points.len() != count || cpn.weights.len() != cpn.points.len() {
            return Err(SolidError::surface(
                    OP_OFFSET,
                    SurfaceFailure::Defect {
                        why: "the control point net does not match its counts, though `control_point_net` gives one point and one weight per control point of the NURB's rows",
                    },
                ));
        }
        let mut edit = net.edit_control_points(Some(&k.work_counters));
        for ii in 0..u_count {
            for jj in 0..v_count {
                let at = ii * v_count + jj;
                let (Some(&p), Some(&w)) = (cpn.points.get(at), cpn.weights.get(at)) else {
                    return Err(SolidError::surface(
                            OP_OFFSET,
                            SurfaceFailure::Defect {
                                why: "a control point is missing from the net, though its index is below the count the net's length was just checked against",
                            },
                        ));
                };
                let scaled = self.centre + (p - self.centre) * scale;
                edit.set_control_point(ControlPointForm::EuclideanRational, ii, jj, scaled, w)?;
            }
        }
        Self::create(&net, self.centre, new_radius)
    }
}
