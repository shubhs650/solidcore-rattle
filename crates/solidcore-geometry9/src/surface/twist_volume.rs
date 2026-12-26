// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::twist_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::twist_volume::*;
pub(crate) use ::solidcore_geometry4::surface::twist_volume::*;
pub(crate) use ::solidcore_geometry5::surface::twist_volume::*;
use crate::methods::*;

use crate::curve::curve::p2::Curve;
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{approx_tol_3d, SmallTopoType};
use crate::geom::tol::{is_zero, ZONE_TOL_3D};
use crate::geom::transform::Transform;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max4, EFF_ZERO_DEG, INFINITE_PARAMETER, PI, UNDEF_DOUBLE};
use crate::surface::surface::p2::Surface;
use crate::surface::volume::p1::{
    concat_evals, is_kind_of as volume_is_kind_of, EvalOptions, Volume, VolumeKind,
};
use crate::surface::volume::p2::ignore_read;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

pub(crate) use crate::surface::volume::p1::TWIST_VOLUME_TYPE;

/// Methods of [`TwistVolume`] that need more than its own crate has.
pub trait TwistVolumeInGeometry9: Sized {
    fn make_exact_b_spline_1st_out_surface(
        &self,
        k: &Kernel,
        volume: &Volume,
        in_space: bool,
        input: &Surface,
    ) -> Result<Option<Surface>>;
    fn make_exact_b_spline_1st_out_curve(
        &self,
        k: &Kernel,
        volume: &Volume,
        in_space: bool,
        input: &Curve,
    ) -> Result<Option<Curve>>;
}

impl TwistVolumeInGeometry9 for TwistVolume {
    /// `MakeExactBSpline1stOutSurface`: the exact first out-space image of `input`
    /// (from in-space when `in_space`, else from parameter space) through the twist
    /// `volume` (whose kind is `self`), or `None` when it is not one of the analytic
    /// cases: a surface in a plane normal to the twist axis maps to a copy rotated
    /// about the axis by the twist angle of its height. The test samples a 6 x 6 grid
    /// of the natural domain; any sample outside the twist's domain gives `None`.
    ///
    /// # Errors
    ///
    /// Those of the surface copy; [`SolidError::Unported`] from the surface or volume
    /// services.
    fn make_exact_b_spline_1st_out_surface(
        &self,
        k: &Kernel,
        volume: &Volume,
        in_space: bool,
        input: &Surface,
    ) -> Result<Option<Surface>> {
        // locals: ParamSpace and InSpace Twist orientations
        let (param_origin, twist_origin) = (Vec3::ZERO, volume.twist_origin());
        let (param_axis, twist_axis) = (Vec3::Z, volume.twist_axis());

        // locals: making InputSpace either ParamSpace or InSpace
        let (input_origin, input_axis) = if in_space {
            (twist_origin, twist_axis)
        } else {
            (param_origin, param_axis)
        };

        // locals
        let mut input_pt = Vec3::UNDEF;

        let approx_tol = approx_tol_3d(k, SmallTopoType::NormalSize);
        let domain = input.natural_uv_domain_with_nurb(k)?;
        let ivl_u = domain.u_interval();
        let ivl_v = domain.v_interval();

        // note: for Twist mapping Twist principle axes happen to be the same in InSpace
        // and OutSpace
        let mut axis_plane_sum = 0.0;
        let mut axis_plane_range = Extent1d::new();

        // See if the InputSurface is perpendicular to the Twist axis
        for ii in 0..=SMP_SIZE {
            let u = ivl_u.evaluate(f64::from(ii) / f64::from(SMP_SIZE));
            for jj in 0..=SMP_SIZE {
                let uv = Point2::new(u, ivl_v.evaluate(f64::from(jj) / f64::from(SMP_SIZE)));

                // Surface sample (status ignored)
                if let Some(p) = ignored(input.evaluate_point(k, uv))? {
                    input_pt = p;
                }
                let input_vec = input_pt - input_origin;

                // no work - sample point not within twist domain
                let is_in = if in_space {
                    volume.is_point_in_in_space_domain(input_pt, true)?.0
                } else {
                    volume.is_point_in_param_domain(input_pt, true)?
                };
                if !is_in {
                    return Ok(None);
                }

                // distance to the plane through the origin perpendicular to the axis
                let axis_plane = twist_axis.dot(input_vec);
                axis_plane_range.add_value(axis_plane);
                axis_plane_sum += axis_plane;

                // remember when the surface is a constant distance from the twist plane
                let const_axis_plane = axis_plane_range.length() < approx_tol;

                // no work - Surface not const distance from the twist plane
                if !const_axis_plane {
                    return Ok(None);
                }
            }
        }

        // compute the rotation
        let samples = f64::from(SMP_SIZE) + 1.0;
        let z = axis_plane_sum / samples / samples;
        let ang_rad = z * 2.0 * PI / self.twist_period_dist();

        let mut rotate = Axis2Placement::IDENTITY;
        rotate.rotate_about_axis_at_point(ang_rad, input_origin + z * input_axis, input_axis);

        // copy the input Surface and rotate it (status ignored)
        let mut new_surface = input.copy(k)?;
        ignored(new_surface.transform(k, &rotate, None))?;

        // all done
        Ok(Some(new_surface))
    }

    /// `MakeExactBSpline1stOutCurve`: the exact first out-space image of `input` (from
    /// in-space when `in_space`, else from parameter space) through the twist `volume`
    /// (whose kind is `self`), or `None` when it is not one of the analytic cases: a
    /// curve in a plane normal to the twist axis maps to a copy rotated about the axis
    /// by the twist angle of its height. The test samples 12 points of the natural
    /// interval; any sample outside the twist's domain gives `None`.
    ///
    /// # Errors
    ///
    /// Those of the curve copy (upstream dereferences the `NULL` a failed `Copy`
    /// leaves); [`SolidError::Unported`] from the curve or volume services.
    fn make_exact_b_spline_1st_out_curve(
        &self,
        k: &Kernel,
        volume: &Volume,
        in_space: bool,
        input: &Curve,
    ) -> Result<Option<Curve>> {
        // locals: ParamSpace and InSpace Twist orientations
        let (param_origin, twist_origin) = (Vec3::ZERO, volume.twist_origin());
        let (param_axis, twist_axis) = (Vec3::Z, volume.twist_axis());

        // locals: making InputSpace either ParamSpace or InSpace
        let (input_origin, input_axis) = if in_space {
            (twist_origin, twist_axis)
        } else {
            (param_origin, param_axis)
        };

        // locals
        let approx_tol = approx_tol_3d(k, SmallTopoType::NormalSize);
        let ivl = input.natural_interval();
        let mut input_pt = Vec3::UNDEF;
        let mut on_axis_pt = Vec3::UNDEF;

        let mut axis_plane_range = Extent1d::new();

        // See if the InputCurve is in a plane perpendicular to the TwistAxis
        for ii in 0..=CRV_SMP_SIZE {
            let smp_u = ivl.evaluate(f64::from(ii) / f64::from(CRV_SMP_SIZE));

            // Curve sample (status ignored)
            if let Some(p) = ignored(input.evaluate_point(k, smp_u))? {
                input_pt = p;
            }

            // no work - sample point not within twist domain
            let is_in = if in_space {
                volume.is_point_in_in_space_domain(input_pt, true)?.0
            } else {
                volume.is_point_in_param_domain(input_pt, true)?
            };
            if !is_in {
                return Ok(None);
            }

            // pick a point on Axis near the curve to keep vector sizes small
            if ii == 0 {
                let to_orig_vec = input_pt - input_origin;
                on_axis_pt = input_origin + input_axis.dot(to_orig_vec) * input_axis;
            }

            // Input vec from SamplePt to OnAxisPt
            let on_axis_vec = input_pt - on_axis_pt;

            // InputSpace distances to planes perp to Twist axes
            let axis_plane = input_axis.dot(on_axis_vec);

            // accumulate the range of Plane distances
            axis_plane_range.add_value(axis_plane);

            // remember when curve is const dist from twist plane
            let const_axis_plane = axis_plane_range.length() < approx_tol;

            // no work - curve not const distance plane perp to TwistAxis
            if !const_axis_plane {
                return Ok(None);
            }
        }

        // compute the rotation
        let to_orig_vec = on_axis_pt - input_origin;
        let z = input_axis.dot(to_orig_vec);
        let ang_rad = z * 2.0 * PI / self.twist_period_dist();

        let mut rotate = Axis2Placement::IDENTITY;
        rotate.rotate_about_axis_at_point(ang_rad, on_axis_pt, input_axis);

        // copy the input curve and rotate it (status ignored)
        let mut new_curve = input.copy(k)?;
        ignored(new_curve.transform(k, &rotate, None))?;

        // all done
        Ok(Some(new_curve))
    }
}
