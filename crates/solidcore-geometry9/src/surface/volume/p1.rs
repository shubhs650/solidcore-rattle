// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::volume::p1::*;
pub(crate) use ::solidcore_geometry4::surface::volume::p1::*;
pub(crate) use ::solidcore_geometry5::surface::volume::p1::*;
pub(crate) use ::solidcore_geometry6::surface::volume::p1::*;
pub(crate) use ::solidcore_geometry8::surface::volume::p1::*;
use crate::methods::*;

use crate::curve::crv_in_volume::CrvInVolume;
use crate::curve::curve::p2::Curve;
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::a_object;
use crate::geom::attribute::AttributeStore;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::Context;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::vol_directional_derivs;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::matrix::Matrix;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::transform::{Transform, MAX_DERIV as GW_MAX_DERIV};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQ};
use crate::surface::b_spline_volume::{BSplineVolume, VolumeParam};
use crate::surface::bend_volume::BendVolume;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry, MAX_GEOMETRY_NESTING};
use crate::surface::twist_volume::TwistVolume;
use crate::surface::unbend_volume::UnbendVolume;

pub(crate) use crate::geom::assert_array::labels::{
    BEND_VOLUME_TYPE, B_SPLINE_VOLUME_TYPE, TRANSFORM_TYPE, TWIST_VOLUME_TYPE, UNBEND_VOLUME_TYPE,
    VOLUME_TYPE,
};

/// Methods of [`Volume`] that need more than its own crate has.
pub trait VolumeInGeometry9: Sized {
    fn is_line_in_param_domain(
        &self,
        k: &Kernel,
        start: Point3,
        end: Point3,
        with_compounding: bool,
    ) -> Result<bool>;
    fn is_curve_in_param_domain(
        &self,
        k: &Kernel,
        curve: &Curve,
        with_compounding: bool,
    ) -> Result<bool>;
    fn is_curve_in_in_space_domain(
        &self,
        k: &Kernel,
        curve: &Curve,
        with_compounding: bool,
    ) -> Result<bool>;
    fn is_curve_in_param_domain_simple(&self, k: &Kernel, curve: &Curve) -> Result<bool>;
    fn calculate_continuities_simple(
        &self,
        k: &Kernel,
        param: VolumeParam,
        out: &mut DirectionDiscontinuities,
        calc_geometric: bool,
    ) -> Result<()>;
}

impl VolumeInGeometry9 for Volume {
    /// Whether the parameter line segment `start`-`end` lies in the parameter domain
    /// and, with `with_compounding`, its image in every next map's domain
    /// (`IsLineInParamDomain`).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from an unported kind.
    fn is_line_in_param_domain(
        &self,
        k: &Kernel,
        start: Point3,
        end: Point3,
        with_compounding: bool,
    ) -> Result<bool> {
        // pass the call along
        let mut is_in = self.is_line_in_param_domain_simple(start, end)?;

        // when asked - check compounded volumes as well
        if let (true, true, Some(next)) = (is_in, with_compounding, self.next_map.as_deref()) {
            // map Param points to InSpace
            let (start_in, end_in) = if self.orient_map.is_some() {
                (
                    ignored(self.orient_point(start))?.unwrap_or(Vec3::UNDEF),
                    ignored(self.orient_point(end))?.unwrap_or(Vec3::UNDEF),
                )
            } else {
                (start, end)
            };

            // build curve in OutSpace = NextInSpace over a copy of the simple map.
            // Upstream copies with `SmVolume sSimpleVolume(*this, TRUE)`, which slices
            // the derived map off: the plain `SmVolume` cannot evaluate, so the check
            // ran on nothing. The copy keeps its kind, as `IsCurveInParamDomain`'s
            // virtual `Copy(TRUE)` does.
            let simple = Self::copy_from(self, true)?;
            let line = Line::from_points(start_in, end_in, 3);
            let next_in_space_curve =
                Curve::from(CrvInVolume::new(Curve::from(line), false, simple, 0, 0)?);

            // Check the NextInSpaceCurve
            is_in &= next.is_curve_in_in_space_domain(k, &next_in_space_curve, true)?;
        }
        Ok(is_in)
    }

    /// Whether the parameter-space curve lies in the parameter domain and, with
    /// `with_compounding`, its image in every next map's domain
    /// (`IsCurveInParamDomain`).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from an unported kind; [`SolidError::InvalidInput`]
    /// when the simple-map copy fails (upstream dereferences the null copy).
    fn is_curve_in_param_domain(
        &self,
        k: &Kernel,
        curve: &Curve,
        with_compounding: bool,
    ) -> Result<bool> {
        // pass the call along
        let mut is_in = self.is_curve_in_param_domain_simple(k, curve)?;

        // when asked - check compounded volumes as well
        if let (true, true, Some(next)) = (is_in, with_compounding, self.next_map.as_deref()) {
            // Copy this Volume omitting any compounding volumes
            let simple = match self.copy(true) {
                Ok(v) => v,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => {
                    return Err(SolidError::invalid_input(
                        "surface::volume::p1::Volume::is_curve_in_param_domain",
                        "simple map copy failed (upstream dereferences a null volume)",
                    ))
                }
            };
            // project Curve to 1st OutSpace = Next InSpace
            let out_space_curve = Curve::from(CrvInVolume::new(curve.clone(), true, simple, 0, 0)?);
            // Check the NextInSpaceCurve
            is_in &= next.is_curve_in_in_space_domain(k, &out_space_curve, true)?;
        }
        Ok(is_in)
    }

    /// Whether the in-space curve maps through the inverse orient map into the
    /// parameter domain, as [`Volume::is_curve_in_param_domain`]
    /// (`IsCurveInInSpaceDomain`).
    ///
    /// # Errors
    ///
    /// Those of [`Volume::is_curve_in_param_domain`].
    fn is_curve_in_in_space_domain(
        &self,
        k: &Kernel,
        curve: &Curve,
        with_compounding: bool,
    ) -> Result<bool> {
        match &self.inv_orient_map {
            // project InSpaceCurve to Param space
            Some(inv) => {
                let param_space_curve = Curve::from(CrvInVolume::new(
                    curve.clone(),
                    true,
                    Self::new(VolumeKind::Transform(*inv)),
                    0,
                    0,
                )?);
                self.is_curve_in_param_domain(k, &param_space_curve, with_compounding)
            }
            // InSpaceCurve == ParamSpaceCurve
            None => self.is_curve_in_param_domain(k, curve, with_compounding),
        }
    }

    /// Whether the parameter curve is in the natural domain
    /// (`IsCurveInParamDomainSimple`, virtual): an error report and `false` for the
    /// base class, `true` for a transform (which ignores the curve), the box and
    /// plane tests of [`BSplineVolume::is_curve_in_param_domain_simple`] for a
    /// B-spline volume (which needs `k` for the curve's boxes).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for the unported kinds and from the B-spline
    /// override's callees.
    fn is_curve_in_param_domain_simple(&self, k: &Kernel, curve: &Curve) -> Result<bool> {
        match &self.kind {
            VolumeKind::Base => Ok(false),
            VolumeKind::Transform(t) => Ok(t.is_curve_in_param_domain_simple()),
            VolumeKind::BSpline(b) => b.is_curve_in_param_domain_simple(k, curve),
            VolumeKind::Twist(t) => Ok(t.is_curve_in_param_domain_simple()),
            VolumeKind::Unbend(u) => u.is_curve_in_param_domain_simple(k, curve),
            VolumeKind::Bend(b) => b.is_curve_in_param_domain_simple(k, curve),
        }
    }

    /// The continuities of the simple map across its parameter planes in direction
    /// `param` into `out` (`CalculateContinuitiesSimple`, virtual): none for every
    /// kind but a B-spline volume ([`BSplineVolume::calculate_continuities_simple`]),
    /// whose outputs are written even when it fails. `calc_geometric` is
    /// `bCalcGeometric` (upstream default `TRUE`).
    ///
    /// # Errors
    ///
    /// Those of [`BSplineVolume::calculate_continuities_simple`].
    fn calculate_continuities_simple(
        &self,
        k: &Kernel,
        param: VolumeParam,
        out: &mut DirectionDiscontinuities,
        calc_geometric: bool,
    ) -> Result<()> {
        if let VolumeKind::BSpline(b) = &self.kind {
            return b.calculate_continuities_simple(k, param, out, calc_geometric);
        }
        out.min_cont = ContinuityType::CInfinity;
        out.params.clear();
        out.conts.clear();
        Ok(())
    }
}
