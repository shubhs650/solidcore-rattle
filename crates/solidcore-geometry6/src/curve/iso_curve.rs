// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Implicit iso-parametric curves: the constant-`u` or constant-`v` curve of a surface,
//! evaluated as `C(s) = S(C_uv(s))` without building a curve.
//!
//! Upstream: `source/SMLib/src/SmIsoCurve.cpp`, `source/SMLib/inc/SmIsoCurve.h`.
//!
//! | Rust                                   | Upstream                                       |
//! |----------------------------------------|------------------------------------------------|
//! | [`IsoCurve`]                           | `SmIsoCurve`                                   |
//! | [`IsoCurve::new`], [`IsoCurve::from_surface`] | `SmIsoCurve(crSurface, eSurfParam, dIsoParameter, bFromLeft, bClampInput)` |
//! | `Drop` (implicit)                      | `~SmIsoCurve`                                  |
//! | [`IsoCurve::approx_eq`]                | `SmIsoCurve::operator==`                       |
//! | [`IsoCurve::create_uv_iso_line`], [`IsoCurve::create_uv_iso_line_with_nurb`] | `SmIsoCurve::CreateUVIsoLine` |
//! | [`IsoCurve::calculate_continuities`]   | `SmIsoCurve::CalculateContinuities`            |
//! | [`IsoCurve::natural_interval`]         | `SmIsoCurve::GetNaturalInterval`               |
//! | [`IsoCurve::evaluate`]                 | `SmIsoCurve::Evaluate`                         |
//! | [`IsoCurve::evaluate_point`]           | `SmIsoCurve::EvaluatePoint`                    |
//! | [`IsoCurve::knots`]                    | `SmIsoCurve::GetKnots`                         |
//! | [`IsoCurve::read_from_db`]             | `SmIsoCurve::ReadFromDB`                       |
//! | [`IsoCurve::TYPE`], [`IsoCurve::type_code`], [`IsoCurve::type_string`], [`IsoCurve::class_string`] | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`IsoCurve::is_kind_of`]               | `SmIsoCurve::IsKindOf`                         |
//!
//! Deviations:
//! - Continuity is inherited along the varying surface coordinate, matching the
//!   evaluator and knot list, rather than the fixed iso coordinate the C++
//!   passes (WR-761).
//! - **Surface.** The borrowed C++ surface is an owned, boxed [`Surface`] copy.
//!   [`IsoCurve::new`] retains the B-spline constructor; [`IsoCurve::from_surface`]
//!   also supports the other concrete surface kinds through the same virtual dispatch.
//!   This extension is needed by `surface.surface_point_solve_p3` boundary solves.
//!   The general constructor bounds owned geometry nesting to `MAX_GEOMETRY_NESTING` before
//!   any recursive surface dispatch; the B-spline constructor cannot nest.
//! - **Natural domain.** Upstream's `GetNaturalUVDomain` makes a lazy analytic's
//!   missing NURB first. [`IsoCurve::from_surface`] (its clamp) and
//!   [`IsoCurve::create_uv_iso_line_with_nurb`] read the domain so, with the kernel.
//!   [`IsoCurve::new`] holds a B-spline, which is never lazy. The kernel-free
//!   [`IsoCurve::create_uv_iso_line`] and [`IsoCurve::natural_interval`] read the
//!   surface's domain as far as it is built
//!   ([`Surface::natural_uv_domain_if_built`]), which is the same for every surface
//!   but a lazy analytic.
//! - **Equality.** `operator==` accepts identical surface pointers before comparing the
//!   surfaces (`SmBSplineSurface::operator==`); the port always compares the surfaces
//!   ([`Surface::approx_eq`]; comparison failures propagate).
//!   `SmCurve::operator==` (same type and dimension) always holds between two iso
//!   curves (dimension 3).
//! - **Flags.** `m_bFromLeft` is a `bool` (upstream `SmBoolean`, `UNSURE` only in the
//!   empty I/O constructor, whose state is never observable here). `SetContext` and the
//!   allocation-only `SmContext` arguments are omitted. Evaluation and continuity
//!   queries retain the caller's Kernel through the concrete surface dispatch;
//!   `CalculateContinuities`' unused angle tolerance is omitted.
//! - **`CreateUVIsoLine`** builds both directions over the varying coordinate's
//!   interval from a zero varying origin: `UV(t) = (iso, t, 0)` for constant `u`,
//!   `UV(t) = (t, iso, 0)` for constant `v` (WR-30). Upstream gives a constant-`u` curve
//!   a line at `x = iso` along `(0, 1, 0)` over the *u* interval of the domain, from the
//!   domain's minimum v, and its second branch repeats the `SM_SP_U` test, so every other
//!   parameter type is `SM_ERR_INVALID_INPUT`.
//! - **`ReadFromDB`** always builds a new curve (the "fill the curve passed in" branch
//!   and its `IsKindOf` check have no counterpart; the type and dimension arguments are
//!   unused upstream and dropped). It reads the iso data and the surface type, then
//!   needs `SmSurface::ReadFromDB`. An ASCII surface type whose extraction fails
//!   (upstream reads an uninitialised `SM_TYPE`) is [`SolidError::InvalidInput`].
//! - `Dump` (print only) and `GetMemoryUsed` are not ported; `WriteToDB` belongs to
//!   another unit.
pub(crate) use ::solidcore_geometry4::curve::iso_curve::*;

use crate::curve::curve::p2::{self as curve_base, ISO_CURVE_TYPE};
use crate::curve::curve::Curve;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::Surface;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// An iso-parametric curve of a surface (`SmIsoCurve`): `S(iso, s)` for a constant-`u`
/// curve ([`SurfParamType::U`]), `S(s, iso)` otherwise. Image dimension 3.
#[derive(Debug, Clone)]
pub struct IsoCurve {
    /// `m_cpSurface`.
    pub surface: Box<Surface>,
    /// `m_eSurfParam`: constant `u` or `v`.
    pub surf_param: SurfParamType,
    /// `m_dIsoParameter`: the constant `u` or `v` value.
    pub iso_parameter: f64,
    /// `m_bFromLeft`: side of a knot the iso parameter is evaluated on.
    pub from_left: bool,
}

impl IsoCurve {
    /// Exact evaluation copy after the caller validates the geometry depth.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        Self {
            surface: Box::new(self.surface.clone_exact_bounded()),
            surf_param: self.surf_param,
            iso_parameter: self.iso_parameter,
            from_left: self.from_left,
        }
    }

    /// An exact evaluation copy without re-clamping or resetting surface owners.
    /// `depth` is the surface's depth in the shared `MAX_GEOMETRY_NESTING` (32) geometry traversal.
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        Ok(Self {
            surface: Box::new(self.surface.clone_for_evaluation_depth(depth)?),
            surf_param: self.surf_param,
            iso_parameter: self.iso_parameter,
            from_left: self.from_left,
        })
    }

    /// `SmIsoCurve_TYPE` (`CURV_BASE_TYPE + 45`).
    pub const TYPE: i64 = ISO_CURVE_TYPE;

    /// The iso curve of `surface` at `iso_parameter` in direction `surf_param`
    /// (`SM_SP_U` = constant `u`, anything else constant `v`), evaluated from the
    /// left (`from_left`) at a knot of the iso direction. With `clamp_input` the iso
    /// parameter is clamped to the surface's natural domain.
    #[must_use]
    pub fn new(
        surface: BSplineSurface,
        surf_param: SurfParamType,
        iso_parameter: f64,
        from_left: bool,
        clamp_input: bool,
    ) -> Self {
        let surface = Surface::from(surface);
        // (a B-spline is never lazy: its domain is built)
        let clamp_domain = clamp_input.then(|| surface.natural_uv_domain_if_built());
        Self::from_surface_inner(surface, surf_param, iso_parameter, from_left, clamp_domain)
    }

    /// The constructor body; `clamp_domain` is the surface's natural domain when the
    /// input is clamped (`bClampInput`).
    pub fn from_surface_inner(
        surface: Surface,
        surf_param: SurfParamType,
        iso_parameter: f64,
        from_left: bool,
        clamp_domain: Option<Extent2d>,
    ) -> Self {
        let mut c = Self {
            surface: Box::new(surface),
            surf_param,
            iso_parameter,
            from_left,
        };
        let Some(uv_domain) = clamp_domain else {
            return c;
        };

        if surf_param == SurfParamType::U {
            if uv_domain.min().x > iso_parameter {
                c.iso_parameter = uv_domain.min().x;
            }
            if iso_parameter > uv_domain.max().x {
                c.iso_parameter = uv_domain.max().x;
            }
        } else {
            if uv_domain.min().y > iso_parameter {
                c.iso_parameter = uv_domain.min().y;
            }
            if iso_parameter > uv_domain.max().y {
                c.iso_parameter = uv_domain.max().y;
            }
        }
        c
    }

    /// The base surface (`m_cpSurface`).
    #[must_use]
    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// Constant `u` or `v` (`m_eSurfParam`).
    #[must_use]
    pub const fn surf_param(&self) -> SurfParamType {
        self.surf_param
    }

    /// The constant parameter value (`m_dIsoParameter`).
    #[must_use]
    pub const fn iso_parameter(&self) -> f64 {
        self.iso_parameter
    }

    /// Whether the iso parameter is evaluated from the left (`m_bFromLeft`).
    #[must_use]
    pub const fn from_left(&self) -> bool {
        self.from_left
    }

    /// Image-space dimension (`SmCurve(3)`).
    #[must_use]
    pub const fn dim(&self) -> u64 {
        3
    }

    /// `operator==`: equal surfaces, the same direction and flag, and iso parameters
    /// within `SM_IS_ZERO`.
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }
        // first check the base: same type and dimension (always for two iso curves)
        Ok(self.surface.approx_eq(k, &other.surface)?
            && self.surf_param == other.surf_param
            && is_zero(self.iso_parameter - other.iso_parameter)
            && self.from_left == other.from_left)
    }

    /// The UV line of the `C_uv(s)` part of `S(C_uv(s))` (`CreateUVIsoLine`), a 2D
    /// `SmLine`, over the surface's domain as far as it is built
    /// ([`Surface::natural_uv_domain_if_built`]: an iso curve of a lazy analytic uses
    /// [`IsoCurve::create_uv_iso_line_with_nurb`]).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a parameter type other than `u` and `v`.
    pub fn create_uv_iso_line(&self) -> Result<Curve> {
        self.uv_iso_line(self.surface.natural_uv_domain_if_built())
    }

    /// The body of `CreateUVIsoLine` over the surface's natural `domain` (WR-30).
    pub fn uv_iso_line(&self, domain: Extent2d) -> Result<Curve> {
        let (line_point, line_ivl, line_unit_vec) = if self.surf_param == SurfParamType::U {
            // UV(t) = (iso, t, 0): the varying coordinate starts at zero. The line is
            // P + s*V, so the domain minimum must not be added twice.
            (
                Point3::new(self.iso_parameter, 0.0, 0.0),
                domain.v_interval(),
                Vec3::new(0.0, 1.0, 0.0),
            )
        } else if self.surf_param == SurfParamType::V {
            // UV(t) = (t, iso, 0), likewise from a zero varying origin.
            (
                Point3::new(0.0, self.iso_parameter, 0.0),
                domain.u_interval(),
                Vec3::new(1.0, 0.0, 0.0),
            )
        } else {
            return Err(SolidError::InvalidInput {
                operation: OP_UV_ISO_LINE,
                reason: "Bad value for m_eSurfParam",
            });
        };

        // create IsoLine
        Ok(new_line(line_point, line_unit_vec, &line_ivl, 1.0, 2))
    }

    /// The natural interval: the surface domain across the iso direction
    /// (`GetNaturalInterval`).
    #[must_use]
    pub fn natural_interval(&self) -> Extent1d {
        // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
        let uv_domain = self.surface.natural_uv_domain_if_built();
        if self.surf_param == SurfParamType::U {
            return Extent1d::from_min_max(uv_domain.min().y, uv_domain.max().y);
        }
        Extent1d::from_min_max(uv_domain.min().x, uv_domain.max().x)
    }

    /// The surface coordinate varied by the evaluator and indexed by curve knots.
    pub fn varying_direction(&self) -> SurfParamType {
        if self.surf_param == SurfParamType::U {
            SurfParamType::V
        } else {
            SurfParamType::U
        }
    }

    /// The surface parameter of curve parameter `t`.
    pub fn uv(&self, t: f64) -> Point2 {
        if self.surf_param == SurfParamType::U {
            Point2::new(self.iso_parameter, t)
        } else {
            Point2::new(t, self.iso_parameter)
        }
    }

    /// `SmIsoCurve_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmIsoCurve_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmIsoCurve_TYPE"
    }

    /// `"SmIsoCurve"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmIsoCurve"
    }

    /// `IsKindOf`: `SmIsoCurve_TYPE` or a base type of `SmCurve`.
    #[must_use]
    pub fn is_kind_of(t: i64) -> bool {
        t == Self::TYPE || curve_base::is_kind_of(t)
    }
}

/// `new SmLine(point, unit_vec, interval, scale, dim, context)`.
fn new_line(point: Point3, unit_vec: Vec3, interval: &Extent1d, scale: f64, dim: u64) -> Curve {
    Curve::from(Line::bounded(
        point,
        unit_vec,
        interval,
        &BoundedLineOptions {
            scale,
            dim,
            ..BoundedLineOptions::default()
        },
    ))
}
