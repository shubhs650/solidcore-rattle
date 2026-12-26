// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::torus` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::torus::*;
use crate::methods::*;

use crate::math::det;
use core::ops::Div;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{circle_from_3_points, point_project_to_plane};
use crate::geom::tol::are_same;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::nurbs_srf::copy_nurb_surface;
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::plane::Plane;
use crate::surface::surf_of_revolution::RevolutionIsoCurve;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::convert_domain_from_nurbs_to_step_with;
use crate::surface::surface::p2::{
    scale_step_angular_derivatives, SurfaceIntersection, TORUS_TYPE,
};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// The optional constructor arguments of [`Torus::new`] and
/// [`Torus::create_canonical`].
#[derive(Debug, Clone, Default)]
pub struct TorusOptions {
    /// `bSwapUV`: the NURB's v is the sweep (major circle) direction.
    pub swap_uv: bool,
    /// `bInsideOut`: the minor circle's NURB runs against its STEP angle.
    pub inside_out: bool,
    /// `pOptCircleNurb`: the generator (minor circle) to use instead of making one;
    /// a curve derived from `SmBSplineCurve`, a circle for the conversions and the
    /// offset.
    pub circle_nurb: Option<Curve>,
}

/// A torus (`SmTorus`): the surface of revolution of a minor circle of radius
/// [`Torus::minor_radius`] centred on the major circle of radius
/// [`Torus::major_radius`] about the Z axis of the placement. STEP parameters are the
/// major angle `u` (from the X axis about Z) and the minor angle `v`, both in degrees.
#[derive(Debug)]
pub struct Torus {
    /// The `SmSurfOfRevolution` base object.
    pub base: SurfOfRevolution,
    /// `m_dMajorRadius`.
    pub major_radius: f64,
    /// `m_dMinorRadius`.
    pub minor_radius: f64,
    /// `m_bInsideOut`.
    pub inside_out: bool,
}

/// The copy constructor: copies the surface of revolution, the radii and the inside-out
/// flag (WR-500: upstream's resets the flag).
impl Clone for Torus {
    fn clone(&self) -> Self {
        Self {
            base: self.base.clone(),
            major_radius: self.major_radius,
            minor_radius: self.minor_radius,
            inside_out: self.inside_out,
        }
    }
}

/// The generator as the `SmCircle` upstream casts it to.
pub fn gen_circle<'a>(gen: Option<&'a Curve>, op: &'static str) -> Result<&'a Ellipse> {
    match gen.map(Curve::kind) {
        Some(CurveKind::Ellipse(e)) => Ok(e),
        Some(_) => Err(SolidError::invalid_input(op, "generator is not a circle")),
        None => Err(SolidError::surface(
            op,
            SurfaceFailure::SurfaceWithoutGenerator,
        )),
    }
}

impl Torus {
    /// `SmTorus_TYPE` (`SURF_BASE_TYPE + 15`).
    pub const TYPE: i64 = TORUS_TYPE;

    // ---- construction ---------------------------------------------------------------

    /// The empty torus `ReadFromDB` fills (`SmTorus()`): the empty surface of
    /// revolution and undefined radii.
    #[must_use]
    pub fn empty() -> Self {
        Self {
            base: SurfOfRevolution::empty(),
            major_radius: UNDEF_DOUBLE,
            minor_radius: UNDEF_DOUBLE,
            inside_out: false,
        }
    }

    /// The `SmSurfOfRevolution` base object, mutable.
    pub fn base_mut(&mut self) -> &mut SurfOfRevolution {
        &mut self.base
    }

    /// Not upstream: what [`Self::of_support`] reads off `form` about a support's axis (the
    /// `placement`'s origin and z) and its tube (of radius `minor`, its centres at `major`
    /// from the axis).
    ///
    /// - **Which way the sweep runs.** Of the net's two directions, the meridians run along
    ///   the one whose columns stay nearer planes through the axis. Every column of a
    ///   revolved net lies in one (the meridians' own and those of the sweep's middle control
    ///   points alike), and a row along the sweep turns about the axis by the sweep's angle.
    ///   Each direction is measured by the column that stands farthest out of the plane
    ///   through the axis and its own farthest point, and the two are compared, with no
    ///   tolerance; a form that is not this torus fails the caller's proof whichever is
    ///   taken. All the columns are read, not the end ones alone: a horn torus's tube can
    ///   start and end on the axis, and then both end rows are points. Equal, the sweep is
    ///   along u, as the recogniser takes it.
    /// - **The sweep's frame and interval**, from the form's end meridians ([`sweep_frame`]),
    ///   both read in one row of the net: at the first meridian's control point farthest from
    ///   the axis, and at the last meridian's point of that row, which is the same point of
    ///   the tube turned by the sweep, so the two are read on the same side of the tube.
    /// - **Which way round the tube runs.** The first meridian turns about its tube's centre
    ///   from its start to 0.45 of its range; the tube is inside out where that turn is
    ///   against the frame. This is the recogniser's test with the support's centre in place
    ///   of the fitted one. The turn is well fixed on any arc: the two points are a tube's
    ///   radius from the centre and at least 0.45 of the arc apart.
    /// - **The side of the axis that centre is on.** A spindle torus's tube crosses the axis,
    ///   and the part of a meridian past the axis lies on the far side from its centre. With
    ///   `ρ` a point's distance from the axis toward the tube's centre and `h` its height,
    ///   `(ρ - R)² + h² = r²` gives `ρ² + h² = r² - R² + 2Rρ`: a point of the torus is on its
    ///   tube centre's side exactly where its distance from the torus's centre, squared, is
    ///   above `r² - R²`. Every point of a ring torus is. It is read at the meridian's point
    ///   farthest from the axis (of its start, its end and its point at 0.45).
    ///
    /// A sphere is read as the torus of `major` 0 ([`super::sphere::Sphere::of_support`]): its
    /// meridian's centre is on the axis, and the meridian never crosses to the far side of it.
    ///
    /// `None` where the form is not rational of degree 2 both ways, has no net, or an end
    /// meridian has no point off the axis.
    ///
    /// # Errors
    ///
    /// Those of the form's control net, its first meridian's extraction and evaluation.
    pub fn conventions_on(
        k: &Kernel,
        placement: &Axis2Placement,
        major: f64,
        minor: f64,
        form: &BSplineSurface,
    ) -> Result<Option<Conventions>> {
        if form.degree(SurfParamType::U) != 2
            || form.degree(SurfParamType::V) != 2
            || !form.is_rational()
        {
            return Ok(None);
        }
        let (origin, z) = (placement.origin(), placement.z_axis());
        let radial = |p: &Point3| {
            let s = *p - origin;
            s - s.dot(z) * z
        };
        let Some(net) = form.gw_nurb() else {
            return Ok(None);
        };
        let (n, m) = (net.n(), net.m());
        // the net's columns across the sweep, their control points Euclidean, were the sweep
        // along u (`swap_uv` false: a column for each i) or along v (one for each j)
        let columns = |swap_uv: bool| -> Result<Vec<Vec<Point3>>> {
            let (across, along) = if swap_uv { (m, n) } else { (n, m) };
            (0..=across)
                .map(|a| {
                    (0..=along)
                        .map(|b| -> Result<Point3> {
                            let (i, j) = if swap_uv { (b, a) } else { (a, b) };
                            Ok(net.cpt(i, j)?.to_euclid())
                        })
                        .collect()
                })
                .collect()
        };
        // a column's side of the axis: the direction of its point farthest from it (none for
        // a column on the axis, a horn torus's row where its tube touches the axis)
        let side = |column: &[Point3]| -> Option<Vec3> {
            column
                .iter()
                .map(radial)
                .max_by(|a, b| a.length().total_cmp(&b.length()))?
                .unitize()
                .ok()
        };
        // how far a column stands out of the plane through the axis and its farthest point
        let out_of_plane = |column: &[Point3]| -> f64 {
            let Some(side) = side(column) else {
                return 0.0;
            };
            let across = z.cross(side);
            column
                .iter()
                .map(|p| radial(p).dot(across).abs())
                .fold(0.0_f64, f64::max)
        };
        let mut read: Option<(f64, bool, Vec<Vec<Point3>>)> = None;
        for swap_uv in [false, true] {
            let all = columns(swap_uv)?;
            let out = all
                .iter()
                .map(|column| out_of_plane(column.as_slice()))
                .fold(0.0_f64, f64::max);
            if read.as_ref().is_none_or(|(least, ..)| out < *least) {
                read = Some((out, swap_uv, all));
            }
        }
        let Some((_, swap_uv, all)) = read else {
            return Ok(None);
        };
        let (Some(first), Some(last)) = (all.first(), all.last()) else {
            return Ok(None);
        };
        // the end meridians' sides, both in the row of the first meridian's farthest point
        let Some((row, _)) = first
            .iter()
            .map(radial)
            .enumerate()
            .max_by(|(_, a), (_, b)| a.length().total_cmp(&b.length()))
        else {
            return Ok(None);
        };
        let side_in_row = |column: &[Point3]| -> Option<Vec3> {
            column
                .get(row)
                .map(radial)
                .and_then(|out| out.unitize().ok())
        };
        let (Some(first_side), Some(last_side)) = (side_in_row(first), side_in_row(last)) else {
            return Ok(None);
        };
        let Some((x, y, sweep)) = sweep_frame(
            origin,
            z,
            [first_side, last_side],
            [first.clone(), last.clone()],
        ) else {
            return Ok(None);
        };
        let domain = form.natural_uv_domain();
        let generator = form
            .create_iso_parametric_curve(
                k,
                if swap_uv {
                    SurfParamType::V
                } else {
                    SurfParamType::U
                },
                if swap_uv {
                    domain.v_min()
                } else {
                    domain.u_min()
                },
                IsoCurveOptions::default(),
            )?
            .curve;
        let interval = generator.natural_interval();
        let start = generator.evaluate_point(interval.min())?;
        let on = generator.evaluate_point(interval.evaluate(0.45))?;
        let end = generator.evaluate_point(interval.max())?;
        // the side of the axis the first meridian's tube centre is on: that of the meridian's
        // point farthest from the axis where that point is on its tube centre's side, the far
        // side where it lies past the axis (a spindle torus)
        let Some(far) = [start, on, end]
            .into_iter()
            .max_by(|a, b| radial(a).length().total_cmp(&radial(b).length()))
        else {
            return Ok(None);
        };
        let Ok(out) = radial(&far).unitize() else {
            return Ok(None);
        };
        let reach = far - origin;
        let toward = if major == 0.0 || reach.dot(reach) + major * major - minor * minor > 0.0 {
            out
        } else {
            out * -1.0
        };
        let centre = origin + toward * major;
        let inside_out = z.dot((start - centre).cross(on - centre).cross(toward)) < 0.0;
        Ok(Some(Conventions {
            swap_uv,
            inside_out,
            x,
            y,
            sweep,
        }))
    }

    pub const fn shape(&self) -> Shape {
        Shape {
            major_radius: self.major_radius,
            minor_radius: self.minor_radius,
            inside_out: self.inside_out,
        }
    }

    /// A copy (`Copy`: the copy constructor, see `Clone`).
    #[must_use]
    pub fn copy(&self) -> Self {
        self.clone()
    }

    // ---- access ---------------------------------------------------------------------

    /// The `SmSurfOfRevolution` base object.
    #[must_use]
    pub const fn base(&self) -> &SurfOfRevolution {
        &self.base
    }

    /// The major radius (`GetMajorRadius`).
    #[must_use]
    pub const fn major_radius(&self) -> f64 {
        self.major_radius
    }

    /// The minor radius (`GetMinorRadius`).
    #[must_use]
    pub const fn minor_radius(&self) -> f64 {
        self.minor_radius
    }

    /// Whether the generator's NURB runs against the minor angle (`GetInsideOut`).
    #[must_use]
    pub const fn inside_out(&self) -> bool {
        self.inside_out
    }

    /// `[0, 360] x [0, 360]` (`GetMaxAnalyticDomain`).
    #[must_use]
    pub const fn max_analytic_domain(&self) -> Extent2d {
        Extent2d::from_bounds(0.0, 0.0, 360.0, 360.0)
    }

    /// `SmTorus_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmTorus"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmTorus"
    }

    /// `"SmTorus"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmTorus"
    }

    /// `SmTorus_TYPE` or a type the surface of revolution is (`IsKindOf`).
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::is_kind_of`].
    pub fn is_kind_of(&self, t: i64) -> Result<bool> {
        if t == Self::TYPE {
            return Ok(true);
        }
        self.base.is_kind_of(t)
    }

    // ---- equality -------------------------------------------------------------------

    /// `operator==`: equal B-spline surfaces (`SmBSplineSurface::operator==`), radii
    /// equal within `SM_EFF_ZERO` and the same inside-out flag.
    #[must_use]
    pub fn approx_eq(&self, other: &Self) -> bool {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return true;
        }

        // first check the base
        if !self.base.base.approx_eq(&other.base.base) {
            return false;
        }

        // check equivalence of these objects
        crate::geom::tol::is_zero(self.major_radius - other.major_radius)
            && crate::geom::tol::is_zero(self.minor_radius - other.minor_radius)
            && self.inside_out == other.inside_out
    }

    // ---- offset ---------------------------------------------------------------------

    /// Not upstream (`SmSurface::OffsetCollapses`, WR-464): whether the offset minor
    /// radius is below `tol`, where [`Self::create_offset_surface`] gives no surface.
    #[must_use]
    pub fn offset_collapses(&self, signed_offset_distance: f64, tol: f64) -> bool {
        self.minor_radius + self.offset_sign() * signed_offset_distance < tol
    }

    /// Each reversal changes the sign of Su × Sv relative to the tube's outward normal.
    pub fn offset_sign(&self) -> f64 {
        if self.base.swap_uv == self.inside_out {
            1.0
        } else {
            -1.0
        }
    }

    // ---- STEP evaluation ------------------------------------------------------------

    /// The point and triangular derivatives at the STEP parameters `uv` (degrees),
    /// clamped to the STEP domain (`EvaluateSTEP`); derivatives are per degree. The
    /// result is laid out `[D, Dv, .., Du, Duv, .., Duu, ..]` (`(hu + 1) * (hv + 1)`
    /// entries, index `i * (hv + 1) + j`); mixed derivatives above the lower order
    /// are `0`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for orders above 3; `InvalidInput` for unequal orders (upstream asserts
    /// and then indexes as if they were equal).
    pub fn evaluate_step(&self, uv: Point2, hu: usize, hv: usize) -> Result<Vec<Vec3>> {
        // (an order above the limit is refused before the array is read)
        let n = if hu <= 5 && hv <= 5 {
            (hu + 1) * (hv + 1)
        } else {
            0
        };
        let mut d = vec![Vec3::ZERO; n];
        self.evaluate_step_into(uv, hu, hv, &mut d)?;
        Ok(d)
    }

    /// [`Self::evaluate_step`] into the caller's array `d` (`(hu + 1) * (hv + 1)` entries):
    /// the entries upstream does not write keep the caller's values, as upstream's
    /// `aDerivatives` does (a fresh `SmVector3d` array holds `SM_UNDEF_DOUBLE`).
    ///
    /// # Errors
    ///
    /// As [`Self::evaluate_step`]; `InvalidInput` when `d` is too short.
    pub fn evaluate_step_into(
        &self,
        uv: Point2,
        hu: usize,
        hv: usize,
        d: &mut [Vec3],
    ) -> Result<()> {
        // check input
        if hu > 3 || hv > 3 {
            return Err(SolidError::surface(
                OP_EVAL_STEP,
                SurfaceFailure::DerivativeOrderTooHigh { max: 3 },
            ));
        }
        if hu != hv {
            return Err(SolidError::invalid_input(
                OP_EVAL_STEP,
                "derivative orders must be equal",
            ));
        }

        // locals
        let mut uv = uv;
        let r_o = self.base.position.origin();
        let r_x = self.base.position.x_axis();
        let r_y = self.base.position.y_axis();
        let s_z = self.base.position.z_axis();
        let maj_r = self.major_radius;
        let min_r = self.minor_radius;
        let min_highest = hu.min(hv);

        // per SMLib practice clamp out of bounds UV points
        if !self.base.anal_uv_domain.contains_point(uv, 0.0) {
            uv = self.base.anal_uv_domain.clamp_point(uv);
        }

        // evaluate expensive trigonometric functions
        let cos_u = det::cos(uv.x * PI / 180.0);
        let sin_u = det::sin(uv.x * PI / 180.0);
        let cos_v = det::cos(uv.y * PI / 180.0);
        let sin_v = det::sin(uv.y * PI / 180.0);

        let n = (hu + 1) * (hv + 1);
        let d = d
            .get_mut(..n)
            .ok_or_else(|| SolidError::invalid_input(OP_EVAL_STEP, "derivative array too short"))?;
        let mut set = |i: usize, v: Vec3| {
            if let Some(slot) = d.get_mut(i) {
                *slot = v;
            }
        };

        // evaluate position
        set(
            0,
            r_o + (maj_r + min_r * cos_v) * (cos_u * r_x + sin_u * r_y) + (min_r * sin_v * s_z),
        );

        // 1st U and V derivatives
        if hu >= 1 {
            set(
                hv + 1,
                (maj_r + min_r * cos_v) * (-sin_u * r_x + cos_u * r_y),
            );
        }
        if hv >= 1 {
            set(
                1,
                (min_r * -sin_v) * (cos_u * r_x + sin_u * r_y) + (min_r * cos_v * s_z),
            );
        }

        // cross derivative dUV
        if hu >= 1 && hv >= 1 && min_highest >= 2 {
            set(hv + 2, (min_r * -sin_v) * (-sin_u * r_x + cos_u * r_y));
        }

        //  cross derivative dUVV
        if hu >= 1 && hv >= 2 && min_highest >= 3 {
            set(hv + 3, (min_r * -cos_v) * (-sin_u * r_x + cos_u * r_y));
        }

        // 2nd U and V derivatives
        if hu >= 2 {
            set(
                2 * hv + 2,
                (maj_r + min_r * cos_v) * (-cos_u * r_x - sin_u * r_y),
            );
        }
        if hv >= 2 {
            set(
                2,
                (min_r * -cos_v) * (cos_u * r_x + sin_u * r_y) - (min_r * sin_v * s_z),
            );
        }

        // cross derivative dUUV
        if hu >= 2 && hv >= 1 && min_highest >= 3 {
            set(2 * hv + 3, (min_r * -sin_v) * (-cos_u * r_x - sin_u * r_y));
        }

        // 3rd U and V derivatives
        if hu >= 3 {
            set(
                3 * hv + 3,
                (maj_r + min_r * cos_v) * (sin_u * r_x - cos_u * r_y),
            );
        }
        if hv >= 3 {
            set(
                3,
                (min_r * sin_v) * (cos_u * r_x + sin_u * r_y) - (min_r * cos_v * s_z),
            );
        }

        // The formulas above are per radian; STEP parameters are in degrees.
        scale_step_angular_derivatives(d, hu, hv, true, true)?;
        Ok(())
    }

    /// The point at the STEP parameters `uv` (`EvaluateSTEPPoint`:
    /// [`Self::evaluate_step`] without derivatives).
    ///
    /// # Errors
    ///
    /// Those of [`Self::evaluate_step`].
    pub fn evaluate_step_point(&self, uv: Point2) -> Result<Point3> {
        self.evaluate_step(uv, 0, 0)?
            .first()
            .copied()
            .ok_or(SolidError::invalid_input(OP_EVAL_STEP, "empty evaluation"))
    }
}

/// Not upstream: the content digest ([`crate::geom::content`]).
impl crate::geom::content::Content for Torus {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            base,
            major_radius,
            minor_radius,
            inside_out,
        } = self;
        d.tag(0x70);
        base.content(d)?;
        d.f64(*major_radius);
        d.f64(*minor_radius);
        d.bool(*inside_out);
        Some(())
    }
}
