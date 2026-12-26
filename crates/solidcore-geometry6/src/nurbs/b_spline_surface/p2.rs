// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p2::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface::p2::*;
pub(crate) use ::solidcore_geometry5::nurbs::b_spline_surface::p2::*;
use crate::methods::*;

use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::Curve as SmCurve;
use crate::curve::curve::CurveKind;
use crate::curve::iso_curve::IsoCurve;
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignore_status, ignored, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::object::NotifyOperation;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::{Kernel, WorkCounters};
use crate::math::{EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, ControlPointForm, CurveCanonical, NurbCircleParam,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::crv_point_by_insertion;
use crate::nurbs::nurbs_srf::{is_nsrf_degenerate, split_srf};
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_tool::p1::{extract_iso_crv, extract_patch, ISO_MULT_ABOVE_DEGREE};
use crate::surface::plane::Plane;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::Surface;

use super::p1::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, CanonicalSurfaceData, SurfParamType,
};

/// The result of [`BSplineSurface::create_iso_parametric_curve`].
#[derive(Debug, Clone)]
pub struct IsoParametricCurve {
    /// The 3D iso-parametric curve (`rpNewIsoCurve`).
    pub curve: BSplineCurve,
    /// The achieved maximum gap, always `0` for the exact B-spline extraction
    /// (`pOptMaxGap3d`).
    pub max_gap_3d: f64,
    /// The 2D UV line when asked for and built (`pOptUVIsoCurve`).
    pub uv_iso_curve: Option<SmCurve>,
}

/// The result of [`BSplineSurface::create_trimmed_plane_from_ruled`].
#[derive(Debug, Clone)]
pub struct TrimmedPlane {
    /// The planar surface (`rpPlanarNurb`).
    pub plane: BSplineSurface,
    /// 3D trimming curves (`r3DTrimmingCurves`; empty when the ruled surface is a
    /// rectangle).
    pub trimming_curves: Vec<SmCurve>,
    /// Their orientations (`rTrimOrientations`).
    pub trim_orientations: Vec<OrientType>,
}

/// `pOptSweepCurve->SmBSplineCurve::GetCanonical(..)` and `GetNaturalInterval()` of
/// the `SmCircle` sweep curve.
///
/// # Errors
///
/// `InvalidInput` when the sweep curve is not a circle (upstream's argument is an
/// `SmCircle*`); those of [`BSplineCurve::canonical`].
pub fn sweep_circle(c: &SmCurve) -> Result<(CurveCanonical, Extent1d)> {
    match c.kind() {
        CurveKind::Ellipse(e) if e.is_circle_class() => {
            Ok((e.base().canonical()?, e.base().natural_interval()))
        }
        _ => Err(SolidError::invalid_input(
            OP_REV,
            "the sweep curve is not an SmCircle",
        )),
    }
}

/// Methods of [`BSplineSurface`] that need more than its own crate has.
pub trait BSplineSurfaceInGeometry6: Sized {
    fn create_iso_parametric_curve(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        iso_parameter: f64,
        options: IsoCurveOptions,
    ) -> Result<IsoParametricCurve>;
}

impl BSplineSurfaceInGeometry6 for BSplineSurface {
    /// The 3D iso-parametric curve at `iso_parameter` (`CreateIsoParametricCurve`):
    /// constant u for [`SurfParamType::U`] (a curve in v), constant v otherwise. The
    /// parameter must lie in the (optional or natural) domain within
    /// `SM_EFF_ZERO_SQRT` and is clamped to it; with an optional domain the curve is
    /// trimmed to it. At a knot of multiplicity above the degree the extraction fails
    /// and, as upstream, the curve is the all-zero one (zero control points, weights
    /// and knots) the curve allocation leaves.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a parameter outside the domain or when the extraction fails
    /// otherwise;
    /// `SM_ERR_NULL_POINTER` without NURB; [`SolidError::Unported`] from the UV iso
    /// line or the trim.
    fn create_iso_parametric_curve(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        iso_parameter: f64,
        options: IsoCurveOptions,
    ) -> Result<IsoParametricCurve> {
        let mut iso_parameter = iso_parameter;

        // get natural or optional domain min/max points
        let uv_domain = options.domain.unwrap_or_else(|| self.natural_uv_domain());
        let (min_param, max_param) = if surf_param == SurfParamType::U {
            (uv_domain.min().x, uv_domain.max().x)
        } else {
            (uv_domain.min().y, uv_domain.max().y)
        };

        // Clamp ParamValues within Tolerance to interval boundaries
        if iso_parameter < min_param || iso_parameter > max_param {
            let ivl = Extent1d::from_min_max(min_param, max_param);

            // error - ParamValue out of boundary tolerance
            if !ivl.is_value_on_boundary(iso_parameter, EFF_ZERO_SQRT).0 {
                return Err(SolidError::b_spline(
                    OP_ISO,
                    BSplineFailure::ParameterOutside {
                        parameter: iso_parameter,
                        lo: min_param,
                        hi: max_param,
                    },
                ));
            }
            iso_parameter = ivl.clamp_value(iso_parameter);
        }

        // when asked - build associated 2d UVTrimCurve line (different parameterization)
        let uv_iso_curve = if options.uv_iso_curve {
            // define the isoParameter Curve as an object
            let iso = IsoCurve::new(self.copy(), surf_param, iso_parameter, true, true);
            // build OptUVIsoCurve (status ignored)
            ignored(iso.create_uv_iso_line())?
        } else {
            None
        };

        let surface = self.nurb.as_ref().ok_or_else(|| {
            SolidError::b_spline_with_status(
                OP_ISO,
                BSplineFailure::NoNurbsForm,
                SM_ERR_NULL_POINTER,
            )
        })?;
        // constant U curves go in V direction, constant V curves in U direction
        let dir = if surf_param == SurfParamType::U {
            Direction::V
        } else {
            Direction::U
        };

        // build the isoParameter gw_CURVE: a knot of multiplicity above the degree makes
        // N_SrfExtractIsoCrv return NL_YES without writing; upstream only prints
        // ERR_MSG and goes on with the curve sm_AllocateNurbCurve calloc'd (all control
        // points, weights and knots zero)
        let cur = match extract_iso_crv(surface, iso_parameter, dir) {
            Ok(cur) => cur,
            Err(SolidError::InvalidInput { reason, .. }) if reason == ISO_MULT_ABOVE_DEGREE => {
                let (cpoint_highest, degree, knots_highest) = if surf_param == SurfParamType::U {
                    (surface.m(), surface.q(), surface.s())
                } else {
                    (surface.n(), surface.p(), surface.r())
                };
                let mut pw = Vec::new();
                pw.resize(cpoint_highest + 1, CPoint::ZERO);
                let mut u = Vec::new();
                u.resize(knots_highest + 1, 0.0);
                NlCurve::new(pw, degree, u)?
            }
            Err(e) => return Err(SolidError::nurbs_routine(OP_ISO)(e)),
        };

        // Use it as m_pNurb in a BSplineCurve object
        let mut new_iso_curve = BSplineCurve::from_nurb(cur, 3, false);

        // when asked - trim curve to optional domain limits
        if options.domain.is_some() {
            let mut trim_ivl = if surf_param == SurfParamType::U {
                uv_domain.v_interval()
            } else {
                uv_domain.u_interval()
            };
            if trim_ivl.max() - trim_ivl.min() < EFF_ZERO {
                // not upstream (WR-562; fork tangency-labs/smlib 8088f5e): a domain
                // of no length along the curve leaves of the iso curve only a point, a
                // degenerate curve there (Trim refuses the interval, and upstream returns
                // the whole curve)
                let point = new_iso_curve.evaluate_point(trim_ivl.min())?;
                new_iso_curve = BSplineCurve::create_degenerate_curve(3, point)?;
            } else {
                let whole = new_iso_curve.nurb_ref()?.clone();
                // may snap the interval by tol to existing knots (status ignored)
                ignored(new_iso_curve.trim(k, &mut trim_ivl, TrimMode::Notify))?;
                // not upstream (#17896): the end at the right of the interval is the
                // iso curve's point there by de Boor's triangle on its own control
                // points, as the left end and the neighbouring side (extracted at that
                // parameter) are, so the face's sides meet exactly in the net's
                // coordinate that does not vary along that neighbour; the trim's own
                // right end can come from points its left insertion already rounded
                end_at_insertion_point(&mut new_iso_curve, &whole, trim_ivl.max())?;
            }
        }

        Ok(IsoParametricCurve {
            curve: new_iso_curve,
            max_gap_3d: 0.0,
            uv_iso_curve,
        })
    }
}
