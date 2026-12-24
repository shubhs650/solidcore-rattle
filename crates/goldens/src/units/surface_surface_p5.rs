// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `surface.surface_p5`: `SmSurface` part 5 (singularity tests, the
//! iso-parametric curve of the base class, `LocalPointSolve`/`LocalPointSolve_0`,
//! `DropPoint`, the image-space three-surface local intersection, `CoverOtherCoincidentSurface`,
//! the file-static `sm_FilterSolution` and `sm_SpLocalSolve`, and the `IdenticalSolutions`
//! overrides of the surface global solvers).
//!
//! Ported from upstream `source/SMLib/src/SmSurface.cpp` (on B-spline surfaces, planes and
//! curve-bounded surfaces); checked against its golden. Rust: `solidcore::surface::surface::p5`.
//!
//! A case is one `op` on a `surface` (`{"bspline": {oob, form, net, p, q, u, v}}`, `{"plane":
//! {o, n}}` or a curve-bounded surface over one of them). The Rust side produces a flat
//! record (status first). A Rust error maps to its `SmStatus` (`1007`
//! for `InvalidInput`, `-1` for one upstream cannot return); `Unported` defers the case.
//!
//! `CoverOtherCoincidentSurface` also runs on planes and on real `SmCylinder` / `SmCone` /
//! `SmSphere` / `SmTorus` surfaces (`{"analytic": {"kind": ..}}`, built as `--ssi-corpus`
//! builds them; the Rust side with [`crate::ssi::kernel::rust_surface`]): the
//! `cover_analytic.json` fixtures pair them with each other, planes and B-splines, so the
//! plane, bilinear, `SM_CAST_PTR(SmBSplineSurface)` and fallback candidates are each
//! reached.
//!
//! Deferred cases: every `LocalPointSolve` of an operation but `SM_SO_INTERSECT`/`MAXIMIZE`
//! (`LocalPointSolve_1`, `surface.surface_point_solve_p3`), the Newton solve of
//! `LocalPointSolve_0` (`SmFindPSNormalENFO`), `IsSingularity` away from a singularity
//! (`GetSingularities`, `surface.surface_p3`), the surface point solves of `sm_SpLocalSolve`,
//! `DropPoint` where the local or global point solve is needed, the three-surface and cover
//! operations (surface caches, `CoverCoincidentSurface`) and the iso curve of a curve-bounded
//! surface (`SmIsoCurve`).

use serde::{Deserialize, Serialize};
use serde_json::Value;

use solidcore::curve::curve::Curve as SmCurve;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::geom_utility::p2::ContinuityType;
use solidcore::geom::global_solver::{
    GlobalSolve, GlobalSolver, PreferredSolution, SolverOperation,
};
use solidcore::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use solidcore::geom::tree::Tree;
use solidcore::geom::vector2d::Point2;
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::srf_basic::Surface as NlSurface;
use solidcore::surface::curve_bounded_surface::CurveBoundedSurface;
use solidcore::surface::plane::Plane;
use solidcore::surface::surface::p2::LsiGlobalSolver;
use solidcore::surface::surface::p5::{
    cs_identical_solutions, csi_identical_solutions, filter_solution, sp_local_solve,
    DropPointOptions,
};
use solidcore::surface::surface::p7::SpGlobalSolver;
use solidcore::surface::surface::Surface;
use solidcore::SolidError;

use crate::ssi::case::SurfaceSpec;

use crate::case::CaseContext;
use crate::cases::contract::{self, Limits};
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 3000;

/// `surface.surface_p5` runner.
pub struct Runner;

// ---- inputs -----------------------------------------------------------------------

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -----------------------------------------------------------------------

#[derive(Debug, Clone)]
struct BssIn {
    oob: bool,
    form: u8,
    net: Vec<Vec<[f64; 4]>>,
    p: usize,
    q: usize,
    u: Vec<f64>,
    v: Vec<f64>,
}

impl ::serde::Serialize for BssIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BssIn", 7)?;
        __state.serialize_field("oob", &self.oob)?;
        __state.serialize_field("form", &self.form)?;
        __state.serialize_field("net", &self.net)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("q", &self.q)?;
        __state.serialize_field("u", &self.u)?;
        __state.serialize_field("v", &self.v)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BssIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["oob", "form", "net", "p", "q", "u", "v"];
        let mut oob = None;
        let mut form = None;
        let mut net = None;
        let mut p = None;
        let mut q = None;
        let mut u = None;
        let mut v = None;
        for __entry in ::serde::de::fields(__content, "struct BssIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "oob" => ::serde::de::set(&mut oob, "oob", __value)?,
                "form" => ::serde::de::set(&mut form, "form", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "q" => ::serde::de::set(&mut q, "q", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                _ => {}
            }
        }
        Ok(BssIn {
            oob: oob.unwrap_or_default(),
            form: form.unwrap_or_else(default_form),
            net: ::serde::de::required(net, "net")?,
            p: ::serde::de::required(p, "p")?,
            q: ::serde::de::required(q, "q")?,
            u: ::serde::de::required(u, "u")?,
            v: ::serde::de::required(v, "v")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["oob", "form", "net", "p", "q", "u", "v"]))
    }
}

fn default_form() -> u8 {
    BSplineSurfaceForm::Unspecified as u8
}

#[derive(Debug, Clone)]
enum SrfIn {
    Bspline(BssIn),
    Plane {
        o: [f64; 3],
        n: [f64; 3],
    },
    /// An upstream `.sms` file (absolute path after fixture expansion), as a B-spline
    /// with the default form.
    Sms(String),
    /// An `SmCurveBoundedSurface` without boundary curves over `basis`.
    Bounded {
        basis: Box<SrfIn>,
        implicit: bool,
    },
    /// An analytic surface (`CoverOtherCoincidentSurface` only).
    Analytic(Box<AnalyticIn>),
}

impl ::serde::Serialize for SrfIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SrfIn::Bspline(__field0) => __serializer.serialize_newtype_variant("SrfIn", 0, "bspline", __field0),
            SrfIn::Plane { o, n } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("SrfIn", 1, "plane", 2)?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            SrfIn::Sms(__field0) => __serializer.serialize_newtype_variant("SrfIn", 2, "sms", __field0),
            SrfIn::Bounded { basis, implicit } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("SrfIn", 3, "bounded", 2)?;
                __state.serialize_field("basis", basis)?;
                __state.serialize_field("implicit", implicit)?;
                __state.end()
            }
            SrfIn::Analytic(__field0) => __serializer.serialize_newtype_variant("SrfIn", 4, "analytic", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SrfIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["bspline", "plane", "sms", "bounded", "analytic"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "bspline" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(SrfIn::Bspline(::serde::Deserialize::from_content(__content)?))
            }
            "plane" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["o", "n"];
                let mut o = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant SrfIn::Plane", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(SrfIn::Plane {
                    o: ::serde::de::required(o, "o")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "sms" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(SrfIn::Sms(::serde::Deserialize::from_content(__content)?))
            }
            "bounded" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["basis", "implicit"];
                let mut basis = None;
                let mut implicit = None;
                for __entry in ::serde::de::fields(__content, "struct variant SrfIn::Bounded", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "basis" => ::serde::de::set(&mut basis, "basis", __value)?,
                        "implicit" => ::serde::de::set(&mut implicit, "implicit", __value)?,
                        _ => {}
                    }
                }
                Ok(SrfIn::Bounded {
                    basis: ::serde::de::required(basis, "basis")?,
                    implicit: ::serde::de::required(implicit, "implicit")?,
                })
            }
            "analytic" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(SrfIn::Analytic(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// A real `SmCylinder` / `SmCone` / `SmSphere` / `SmTorus` (the `--ssi-corpus`
/// construction; angles in degrees).
#[derive(Debug, Clone)]
enum AnalyticIn {
    Cylinder {
        origin: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        radius: f64,
        angle: [f64; 2],
        height: [f64; 2],
    },
    Cone {
        apex: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        half_angle_deg: f64,
        height: [f64; 2],
    },
    Sphere {
        center: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        radius: f64,
        lon: [f64; 2],
        lat: [f64; 2],
    },
    Torus {
        center: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        major_radius: f64,
        minor_radius: f64,
        major: [f64; 2],
        minor: [f64; 2],
    },
}

impl ::serde::Serialize for AnalyticIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            AnalyticIn::Cylinder { origin, x, y, radius, angle, height } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("AnalyticIn", 7)?;
                __state.serialize_field("kind", &"cylinder")?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("angle", angle)?;
                __state.serialize_field("height", height)?;
                __state.end()
            }
            AnalyticIn::Cone { apex, x, y, half_angle_deg, height } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("AnalyticIn", 6)?;
                __state.serialize_field("kind", &"cone")?;
                __state.serialize_field("apex", apex)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.serialize_field("half_angle_deg", half_angle_deg)?;
                __state.serialize_field("height", height)?;
                __state.end()
            }
            AnalyticIn::Sphere { center, x, y, radius, lon, lat } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("AnalyticIn", 7)?;
                __state.serialize_field("kind", &"sphere")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("lon", lon)?;
                __state.serialize_field("lat", lat)?;
                __state.end()
            }
            AnalyticIn::Torus { center, x, y, major_radius, minor_radius, major, minor } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("AnalyticIn", 8)?;
                __state.serialize_field("kind", &"torus")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.serialize_field("major_radius", major_radius)?;
                __state.serialize_field("minor_radius", minor_radius)?;
                __state.serialize_field("major", major)?;
                __state.serialize_field("minor", minor)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for AnalyticIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["cylinder", "cone", "sphere", "torus"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum AnalyticIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "cylinder" => {
                const __FIELDS: &[&str] = &["origin", "x", "y", "radius", "angle", "height"];
                let mut origin = None;
                let mut x = None;
                let mut y = None;
                let mut radius = None;
                let mut angle = None;
                let mut height = None;
                for __entry in ::serde::de::fields(__content, "struct variant AnalyticIn::Cylinder", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "angle" => ::serde::de::set(&mut angle, "angle", __value)?,
                        "height" => ::serde::de::set(&mut height, "height", __value)?,
                        _ => {}
                    }
                }
                Ok(AnalyticIn::Cylinder {
                    origin: ::serde::de::required(origin, "origin")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    angle: ::serde::de::required(angle, "angle")?,
                    height: ::serde::de::required(height, "height")?,
                })
            }
            "cone" => {
                const __FIELDS: &[&str] = &["apex", "x", "y", "half_angle_deg", "height"];
                let mut apex = None;
                let mut x = None;
                let mut y = None;
                let mut half_angle_deg = None;
                let mut height = None;
                for __entry in ::serde::de::fields(__content, "struct variant AnalyticIn::Cone", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "apex" => ::serde::de::set(&mut apex, "apex", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        "half_angle_deg" => ::serde::de::set(&mut half_angle_deg, "half_angle_deg", __value)?,
                        "height" => ::serde::de::set(&mut height, "height", __value)?,
                        _ => {}
                    }
                }
                Ok(AnalyticIn::Cone {
                    apex: ::serde::de::required(apex, "apex")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                    half_angle_deg: ::serde::de::required(half_angle_deg, "half_angle_deg")?,
                    height: ::serde::de::required(height, "height")?,
                })
            }
            "sphere" => {
                const __FIELDS: &[&str] = &["center", "x", "y", "radius", "lon", "lat"];
                let mut center = None;
                let mut x = None;
                let mut y = None;
                let mut radius = None;
                let mut lon = None;
                let mut lat = None;
                for __entry in ::serde::de::fields(__content, "struct variant AnalyticIn::Sphere", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "lon" => ::serde::de::set(&mut lon, "lon", __value)?,
                        "lat" => ::serde::de::set(&mut lat, "lat", __value)?,
                        _ => {}
                    }
                }
                Ok(AnalyticIn::Sphere {
                    center: ::serde::de::required(center, "center")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    lon: ::serde::de::required(lon, "lon")?,
                    lat: ::serde::de::required(lat, "lat")?,
                })
            }
            "torus" => {
                const __FIELDS: &[&str] = &["center", "x", "y", "major_radius", "minor_radius", "major", "minor"];
                let mut center = None;
                let mut x = None;
                let mut y = None;
                let mut major_radius = None;
                let mut minor_radius = None;
                let mut major = None;
                let mut minor = None;
                for __entry in ::serde::de::fields(__content, "struct variant AnalyticIn::Torus", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        "major_radius" => ::serde::de::set(&mut major_radius, "major_radius", __value)?,
                        "minor_radius" => ::serde::de::set(&mut minor_radius, "minor_radius", __value)?,
                        "major" => ::serde::de::set(&mut major, "major", __value)?,
                        "minor" => ::serde::de::set(&mut minor, "minor", __value)?,
                        _ => {}
                    }
                }
                Ok(AnalyticIn::Torus {
                    center: ::serde::de::required(center, "center")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                    major_radius: ::serde::de::required(major_radius, "major_radius")?,
                    minor_radius: ::serde::de::required(minor_radius, "minor_radius")?,
                    major: ::serde::de::required(major, "major")?,
                    minor: ::serde::de::required(minor, "minor")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

impl AnalyticIn {

    /// The `--ssi-corpus` description.
    fn spec(&self) -> SurfaceSpec {
        match self.clone() {
            AnalyticIn::Cylinder {
                origin,
                x,
                y,
                radius,
                angle,
                height,
            } => SurfaceSpec::Cylinder {
                origin,
                xaxis: x,
                yaxis: y,
                radius,
                angle,
                height,
            },
            AnalyticIn::Cone {
                apex,
                x,
                y,
                half_angle_deg,
                height,
            } => SurfaceSpec::Cone {
                apex,
                xaxis: x,
                yaxis: y,
                half_angle_deg,
                height,
            },
            AnalyticIn::Sphere {
                center,
                x,
                y,
                radius,
                lon,
                lat,
            } => SurfaceSpec::Sphere {
                center,
                xaxis: x,
                yaxis: y,
                radius,
                lon,
                lat,
            },
            AnalyticIn::Torus {
                center,
                x,
                y,
                major_radius,
                minor_radius,
                major,
                minor,
            } => SurfaceSpec::Torus {
                center,
                xaxis: x,
                yaxis: y,
                major_radius,
                minor_radius,
                major,
                minor,
            },
        }
    }
}

#[path = "fixtures/surface_surface_p5_sms.rs"]
mod sms;

/// Reads an upstream `.sms` text file (as unit `surface.surface_p2`): `n m`, `p q`,
/// rational flag, `(n+1)(m+1)` points (`x y z`, or `wx wy wz w` when rational, v index
/// fastest), `n+p+2` u knots, `m+q+2` v knots.
fn read_sms(path: &str) -> Result<BssIn, HarnessError> {
    let sms::ParsedSurface { net, p, q, u, v } = sms::read_sms(path)?;
    Ok(BssIn {
        oob: false,
        form: default_form(),
        net,
        p,
        q,
        u,
        v,
    })
}

/// `s` with a file replaced by its inline B-spline.
fn resolve(s: &SrfIn) -> Result<SrfIn, HarnessError> {
    match s {
        SrfIn::Sms(path) => Ok(SrfIn::Bspline(read_sms(path)?)),
        _ => Ok(s.clone()),
    }
}

#[derive(Debug, Clone)]
struct CrvIn {
    dim: u64,
    cpts: Vec<[f64; 4]>,
    p: usize,
    u: Vec<f64>,
}

impl ::serde::Serialize for CrvIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CrvIn", 4)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("u", &self.u)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CrvIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "cpts", "p", "u"];
        let mut dim = None;
        let mut cpts = None;
        let mut p = None;
        let mut u = None;
        for __entry in ::serde::de::fields(__content, "struct CrvIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                _ => {}
            }
        }
        Ok(CrvIn {
            dim: ::serde::de::required(dim, "dim")?,
            cpts: ::serde::de::required(cpts, "cpts")?,
            p: ::serde::de::required(p, "p")?,
            u: ::serde::de::required(u, "u")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "cpts", "p", "u"]))
    }
}

#[derive(Debug, Clone)]
struct SolIn {
    ty: u8,
    nvars: u8,
    value: f64,
    p: [f64; 3],
}

impl ::serde::Serialize for SolIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SolIn", 4)?;
        __state.serialize_field("ty", &self.ty)?;
        __state.serialize_field("nvars", &self.nvars)?;
        __state.serialize_field("value", &self.value)?;
        __state.serialize_field("p", &self.p)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SolIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["ty", "nvars", "value", "p"];
        let mut ty = None;
        let mut nvars = None;
        let mut value = None;
        let mut p = None;
        for __entry in ::serde::de::fields(__content, "struct SolIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "ty" => ::serde::de::set(&mut ty, "ty", __value)?,
                "nvars" => ::serde::de::set(&mut nvars, "nvars", __value)?,
                "value" => ::serde::de::set(&mut value, "value", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                _ => {}
            }
        }
        Ok(SolIn {
            ty: ::serde::de::required(ty, "ty")?,
            nvars: ::serde::de::required(nvars, "nvars")?,
            value: ::serde::de::required(value, "value")?,
            p: ::serde::de::required(p, "p")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["ty", "nvars", "value", "p"]))
    }
}

#[derive(Debug, Clone)]
enum OpIn {
    IsSing {
        uv: [f64; 2],
        tol: f64,
        pt_only: bool,
    },
    NormalSing {
        uv: [f64; 2],
        tol: f64,
    },
    Iso {
        param: u8,
        iso: f64,
        tol: f64,
        dom: Option<[f64; 4]>,
        want_uv: bool,
    },
    Lps {
        dom: [f64; 4],
        sop: u8,
        p: [f64; 3],
        guess: [f64; 2],
    },
    Lps0 {
        dom: [f64; 4],
        sop: u8,
        p: [f64; 3],
        guess: [f64; 2],
    },
    Drop {
        dom: [f64; 4],
        p: [f64; 3],
        guess: Option<[f64; 2]>,
        sop: u8,
        tgt: Option<[f64; 3]>,
        want: bool,
    },
    Lssi {
        dom: [f64; 4],
        s2: SrfIn,
        dom2: [f64; 4],
        s3: SrfIn,
        dom3: [f64; 4],
        p: [f64; 3],
        p2: Option<[f64; 3]>,
    },
    Cover {
        other: SrfIn,
        tol: f64,
        merged: bool,
    },
    Filter {
        dom: [f64; 4],
        curve: CrvIn,
        ivl: [f64; 2],
        uc: [u8; 2],
        vc: [u8; 2],
        tc: [u8; 2],
        value: f64,
        t: f64,
        uv: [f64; 2],
    },
    SpLocal {
        dom: [f64; 4],
        uc: [u8; 2],
        vc: [u8; 2],
        p: [f64; 3],
        tol: f64,
        sop: u8,
        solve_surf: bool,
        proc_bnd: bool,
    },
    Ident {
        kind: u8,
        tol: f64,
        a: SolIn,
        b: SolIn,
    },
    MaxDist {
        dom: [f64; 4],
        curve: CrvIn,
        ivl: [f64; 2],
        n: usize,
        needed: Option<f64>,
    },
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::IsSing { uv, tol, pt_only } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"is_sing")?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("pt_only", pt_only)?;
                __state.end()
            }
            OpIn::NormalSing { uv, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"normal_sing")?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::Iso { param, iso, tol, dom, want_uv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6)?;
                __state.serialize_field("op", &"iso")?;
                __state.serialize_field("param", param)?;
                __state.serialize_field("iso", iso)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("want_uv", want_uv)?;
                __state.end()
            }
            OpIn::Lps { dom, sop, p, guess } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"lps")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("guess", guess)?;
                __state.end()
            }
            OpIn::Lps0 { dom, sop, p, guess } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"lps0")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("guess", guess)?;
                __state.end()
            }
            OpIn::Drop { dom, p, guess, sop, tgt, want } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 7)?;
                __state.serialize_field("op", &"drop")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("guess", guess)?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("tgt", tgt)?;
                __state.serialize_field("want", want)?;
                __state.end()
            }
            OpIn::Lssi { dom, s2, dom2, s3, dom3, p, p2 } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 8)?;
                __state.serialize_field("op", &"lssi")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("s2", s2)?;
                __state.serialize_field("dom2", dom2)?;
                __state.serialize_field("s3", s3)?;
                __state.serialize_field("dom3", dom3)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("p2", p2)?;
                __state.end()
            }
            OpIn::Cover { other, tol, merged } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"cover")?;
                __state.serialize_field("other", other)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("merged", merged)?;
                __state.end()
            }
            OpIn::Filter { dom, curve, ivl, uc, vc, tc, value, t, uv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 10)?;
                __state.serialize_field("op", &"filter")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("uc", uc)?;
                __state.serialize_field("vc", vc)?;
                __state.serialize_field("tc", tc)?;
                __state.serialize_field("value", value)?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("uv", uv)?;
                __state.end()
            }
            OpIn::SpLocal { dom, uc, vc, p, tol, sop, solve_surf, proc_bnd } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 9)?;
                __state.serialize_field("op", &"sp_local")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("uc", uc)?;
                __state.serialize_field("vc", vc)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("solve_surf", solve_surf)?;
                __state.serialize_field("proc_bnd", proc_bnd)?;
                __state.end()
            }
            OpIn::Ident { kind, tol, a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"ident")?;
                __state.serialize_field("kind", kind)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::MaxDist { dom, curve, ivl, n, needed } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6)?;
                __state.serialize_field("op", &"max_dist")?;
                __state.serialize_field("dom", dom)?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("needed", needed)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["is_sing", "normal_sing", "iso", "lps", "lps0", "drop", "lssi", "cover", "filter", "sp_local", "ident", "max_dist"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "is_sing" => {
                const __FIELDS: &[&str] = &["uv", "tol", "pt_only"];
                let mut uv = None;
                let mut tol = None;
                let mut pt_only = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::IsSing", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "pt_only" => ::serde::de::set(&mut pt_only, "pt_only", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::IsSing {
                    uv: ::serde::de::required(uv, "uv")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    pt_only: ::serde::de::required(pt_only, "pt_only")?,
                })
            }
            "normal_sing" => {
                const __FIELDS: &[&str] = &["uv", "tol"];
                let mut uv = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::NormalSing", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::NormalSing {
                    uv: ::serde::de::required(uv, "uv")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "iso" => {
                const __FIELDS: &[&str] = &["param", "iso", "tol", "dom", "want_uv"];
                let mut param = None;
                let mut iso = None;
                let mut tol = None;
                let mut dom = None;
                let mut want_uv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Iso", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "param" => ::serde::de::set(&mut param, "param", __value)?,
                        "iso" => ::serde::de::set(&mut iso, "iso", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "want_uv" => ::serde::de::set(&mut want_uv, "want_uv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Iso {
                    param: ::serde::de::required(param, "param")?,
                    iso: ::serde::de::required(iso, "iso")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    dom: ::serde::de::required(dom, "dom")?,
                    want_uv: ::serde::de::required(want_uv, "want_uv")?,
                })
            }
            "lps" => {
                const __FIELDS: &[&str] = &["dom", "sop", "p", "guess"];
                let mut dom = None;
                let mut sop = None;
                let mut p = None;
                let mut guess = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Lps", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "guess" => ::serde::de::set(&mut guess, "guess", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Lps {
                    dom: ::serde::de::required(dom, "dom")?,
                    sop: ::serde::de::required(sop, "sop")?,
                    p: ::serde::de::required(p, "p")?,
                    guess: ::serde::de::required(guess, "guess")?,
                })
            }
            "lps0" => {
                const __FIELDS: &[&str] = &["dom", "sop", "p", "guess"];
                let mut dom = None;
                let mut sop = None;
                let mut p = None;
                let mut guess = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Lps0", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "guess" => ::serde::de::set(&mut guess, "guess", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Lps0 {
                    dom: ::serde::de::required(dom, "dom")?,
                    sop: ::serde::de::required(sop, "sop")?,
                    p: ::serde::de::required(p, "p")?,
                    guess: ::serde::de::required(guess, "guess")?,
                })
            }
            "drop" => {
                const __FIELDS: &[&str] = &["dom", "p", "guess", "sop", "tgt", "want"];
                let mut dom = None;
                let mut p = None;
                let mut guess = None;
                let mut sop = None;
                let mut tgt = None;
                let mut want = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Drop", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "guess" => ::serde::de::set(&mut guess, "guess", __value)?,
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "tgt" => ::serde::de::set(&mut tgt, "tgt", __value)?,
                        "want" => ::serde::de::set(&mut want, "want", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Drop {
                    dom: ::serde::de::required(dom, "dom")?,
                    p: ::serde::de::required(p, "p")?,
                    guess: ::serde::de::required(guess, "guess")?,
                    sop: ::serde::de::required(sop, "sop")?,
                    tgt: ::serde::de::required(tgt, "tgt")?,
                    want: ::serde::de::required(want, "want")?,
                })
            }
            "lssi" => {
                const __FIELDS: &[&str] = &["dom", "s2", "dom2", "s3", "dom3", "p", "p2"];
                let mut dom = None;
                let mut s2 = None;
                let mut dom2 = None;
                let mut s3 = None;
                let mut dom3 = None;
                let mut p = None;
                let mut p2 = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Lssi", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "s2" => ::serde::de::set(&mut s2, "s2", __value)?,
                        "dom2" => ::serde::de::set(&mut dom2, "dom2", __value)?,
                        "s3" => ::serde::de::set(&mut s3, "s3", __value)?,
                        "dom3" => ::serde::de::set(&mut dom3, "dom3", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "p2" => ::serde::de::set(&mut p2, "p2", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Lssi {
                    dom: ::serde::de::required(dom, "dom")?,
                    s2: ::serde::de::required(s2, "s2")?,
                    dom2: ::serde::de::required(dom2, "dom2")?,
                    s3: ::serde::de::required(s3, "s3")?,
                    dom3: ::serde::de::required(dom3, "dom3")?,
                    p: ::serde::de::required(p, "p")?,
                    p2: ::serde::de::required(p2, "p2")?,
                })
            }
            "cover" => {
                const __FIELDS: &[&str] = &["other", "tol", "merged"];
                let mut other = None;
                let mut tol = None;
                let mut merged = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Cover", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "merged" => ::serde::de::set(&mut merged, "merged", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Cover {
                    other: ::serde::de::required(other, "other")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    merged: ::serde::de::required(merged, "merged")?,
                })
            }
            "filter" => {
                const __FIELDS: &[&str] = &["dom", "curve", "ivl", "uc", "vc", "tc", "value", "t", "uv"];
                let mut dom = None;
                let mut curve = None;
                let mut ivl = None;
                let mut uc = None;
                let mut vc = None;
                let mut tc = None;
                let mut value = None;
                let mut t = None;
                let mut uv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Filter", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "uc" => ::serde::de::set(&mut uc, "uc", __value)?,
                        "vc" => ::serde::de::set(&mut vc, "vc", __value)?,
                        "tc" => ::serde::de::set(&mut tc, "tc", __value)?,
                        "value" => ::serde::de::set(&mut value, "value", __value)?,
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Filter {
                    dom: ::serde::de::required(dom, "dom")?,
                    curve: ::serde::de::required(curve, "curve")?,
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    uc: ::serde::de::required(uc, "uc")?,
                    vc: ::serde::de::required(vc, "vc")?,
                    tc: ::serde::de::required(tc, "tc")?,
                    value: ::serde::de::required(value, "value")?,
                    t: ::serde::de::required(t, "t")?,
                    uv: ::serde::de::required(uv, "uv")?,
                })
            }
            "sp_local" => {
                const __FIELDS: &[&str] = &["dom", "uc", "vc", "p", "tol", "sop", "solve_surf", "proc_bnd"];
                let mut dom = None;
                let mut uc = None;
                let mut vc = None;
                let mut p = None;
                let mut tol = None;
                let mut sop = None;
                let mut solve_surf = None;
                let mut proc_bnd = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::SpLocal", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "uc" => ::serde::de::set(&mut uc, "uc", __value)?,
                        "vc" => ::serde::de::set(&mut vc, "vc", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "solve_surf" => ::serde::de::set(&mut solve_surf, "solve_surf", __value)?,
                        "proc_bnd" => ::serde::de::set(&mut proc_bnd, "proc_bnd", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::SpLocal {
                    dom: ::serde::de::required(dom, "dom")?,
                    uc: ::serde::de::required(uc, "uc")?,
                    vc: ::serde::de::required(vc, "vc")?,
                    p: ::serde::de::required(p, "p")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    sop: ::serde::de::required(sop, "sop")?,
                    solve_surf: ::serde::de::required(solve_surf, "solve_surf")?,
                    proc_bnd: ::serde::de::required(proc_bnd, "proc_bnd")?,
                })
            }
            "ident" => {
                const __FIELDS: &[&str] = &["kind", "tol", "a", "b"];
                let mut kind = None;
                let mut tol = None;
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Ident", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Ident {
                    kind: ::serde::de::required(kind, "kind")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "max_dist" => {
                const __FIELDS: &[&str] = &["dom", "curve", "ivl", "n", "needed"];
                let mut dom = None;
                let mut curve = None;
                let mut ivl = None;
                let mut n = None;
                let mut needed = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::MaxDist", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "needed" => ::serde::de::set(&mut needed, "needed", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::MaxDist {
                    dom: ::serde::de::required(dom, "dom")?,
                    curve: ::serde::de::required(curve, "curve")?,
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    n: ::serde::de::required(n, "n")?,
                    needed: ::serde::de::required(needed, "needed")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    surface: SrfIn,
    op: OpIn,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Inputs", 2)?;
        __state.serialize_field("surface", &self.surface)?;
        __state.serialize_field("op", &self.op)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["surface", "op"];
        let mut surface = None;
        let mut op = None;
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                "op" => ::serde::de::set(&mut op, "op", __value)?,
                _ => {}
            }
        }
        Ok(Inputs {
            surface: ::serde::de::required(surface, "surface")?,
            op: ::serde::de::required(op, "op")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["surface", "op"]))
    }
}

fn b(x: bool) -> f64 {
    f64::from(u8::from(x))
}

// ---- Rust side ----------------------------------------------------------------------

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::from_array(p)
}

fn p2(p: [f64; 2]) -> Point2 {
    Point2::new(p[0], p[1])
}

fn dom_of(d: [f64; 4]) -> Extent2d {
    Extent2d::from_points(Point2::new(d[0], d[1]), Point2::new(d[2], d[3]))
}

fn surface_of(s: &SrfIn) -> Result<Surface, HarnessError> {
    match &resolve(s)? {
        SrfIn::Sms(_) => Err(harness("unresolved surface file")),
        // the `--ssi-corpus` construction, its NURB made as its GetNaturalUVDomain() makes it (a
        // default kernel: the construction reads only the default tolerances)
        SrfIn::Analytic(a) => match crate::ssi::kernel::rust_surface(&Kernel::default(), &a.spec()) {
            Ok(Ok(srf)) => Ok(srf),
            Ok(Err(d)) => Err(harness(format!(
                "analytic surface: unported {} ({})",
                d.symbol, d.unit
            ))),
            Err(e) => Err(harness(format!("analytic surface: {e}"))),
        },
        SrfIn::Bounded { basis, implicit } => Ok(Surface::from(
            CurveBoundedSurface::new(surface_of(basis)?, Vec::new(), Vec::new(), *implicit)
                .map_err(|e| HarnessError::new(e.to_string()))?,
        )),
        SrfIn::Plane { o, n } => Ok(Surface::from(Plane::from_normal(v3(*o), v3(*n)))),
        SrfIn::Bspline(bs) => {
            let net = bs
                .net
                .iter()
                .map(|r| {
                    r.iter()
                        .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
                        .collect()
                })
                .collect();
            let nl = NlSurface::new(net, bs.p, bs.q, bs.u.clone(), bs.v.clone())
                .map_err(|e| harness(format!("surface input: {e}")))?;
            let mut s = BSplineSurface::from_nurb(nl, false);
            *s.out_of_bounds_enabled_mut() = bs.oob;
            let form = BSplineSurfaceForm::from_code(u64::from(bs.form))
                .ok_or_else(|| harness(format!("bad form {}", bs.form)))?;
            s.set_b_spline_surface_form(form);
            Ok(Surface::from(s))
        }
    }
}

fn curve_of(c: &CrvIn) -> Result<SmCurve, HarnessError> {
    let pw = c
        .cpts
        .iter()
        .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
        .collect();
    let cur = Curve::new(pw, c.p, c.u.clone()).map_err(|e| harness(format!("curve input: {e}")))?;
    Ok(SmCurve::from(BSplineCurve::from_nurb(cur, c.dim, false)))
}

fn sop_of(v: u8) -> Result<SolverOperation, HarnessError> {
    SolverOperation::from_code(i32::from(v)).ok_or_else(|| harness(format!("bad solver op {v}")))
}

fn param_of(v: u8) -> Result<SurfParamType, HarnessError> {
    SurfParamType::from_code(u64::from(v)).ok_or_else(|| harness(format!("bad param {v}")))
}

fn cont_of(v: u8) -> Result<ContinuityType, HarnessError> {
    use ContinuityType as C;
    Ok(match v {
        0 => C::Undefined,
        1 => C::Discontinuous,
        2 => C::C0,
        3 => C::G1,
        4 => C::G1R,
        5 => C::G1G2,
        6 => C::G1G2G3,
        7 => C::C1,
        8 => C::C1G2,
        9 => C::C1G2G3,
        10 => C::C1C2,
        _ => return Err(harness(format!("bad continuity {v}"))),
    })
}

/// The `SmStatus` of a Rust error; `1007` for `InvalidInput`, `-1` for one upstream
/// cannot return.
fn status(e: &SolidError) -> f64 {
    if std::env::var("P5_DEBUG").is_ok() {
        eprintln!("rust error: {e:?}");
    }
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        e if solidcore::error::nurbs::upstream_status(e).is_some() => {
            f64::from(solidcore::error::nurbs::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

/// A Rust failure: deferred for `Unported`, else a harness error.
enum Fail {
    Deferred(Box<Output>),
    Harness(HarnessError),
}

impl From<HarnessError> for Fail {
    fn from(e: HarnessError) -> Self {
        Fail::Harness(e)
    }
}

/// `Ok(v)` or the status; `Unported` defers the case.
fn st<T>(r: solidcore::Result<T>) -> Result<Result<T, f64>, Fail> {
    match r {
        Ok(v) => Ok(Ok(v)),
        Err(e) => match Output::unported(&e) {
            Some(o) => Err(Fail::Deferred(Box::new(o))),
            None => Ok(Err(status(&e))),
        },
    }
}

/// `Ok(v)`; any error is a harness failure (upstream returns no status here).
fn must<T>(r: solidcore::Result<T>, what: &str) -> Result<T, Fail> {
    match r {
        Ok(v) => Ok(v),
        Err(e) => match Output::unported(&e) {
            Some(o) => Err(Fail::Deferred(Box::new(o))),
            None => Err(Fail::Harness(harness(format!("{what}: {e}")))),
        },
    }
}

fn pv(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

/// A solution object for the solves (never stored).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Obj;

impl SolutionObject for Obj {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Surface
    }
}

fn sol_of(s: &SolIn) -> Result<Solution<Obj>, HarnessError> {
    let mut sol = Solution::<Obj>::new();
    sol.solution_type = SolutionType::from_code(i32::from(s.ty))
        .ok_or_else(|| harness(format!("bad solution type {}", s.ty)))?;
    sol.num_variables = usize::from(s.nvars);
    sol.start.solution_value = s.value;
    for (i, v) in s.p.iter().enumerate() {
        *sol.start.param_mut(i).map_err(|e| harness(e.to_string()))? = *v;
    }
    Ok(sol)
}

fn put_sol(o: &mut Vec<f64>, s: &Solution<Obj>, n: usize) -> Result<(), Fail> {
    o.push(s.start.solution_value);
    for i in 0..n {
        o.push(must(s.start.param(i), "solution parameter")?);
    }
    Ok(())
}

#[allow(clippy::too_many_lines)] // one arm per op
fn rust_run(i: &Inputs) -> Result<Vec<f64>, Fail> {
    let s = surface_of(&i.surface)?;
    let k = Kernel::default();
    let mut o = Vec::new();
    match &i.op {
        OpIn::IsSing { uv, tol, pt_only } => {
            let r = must(
                s.is_singularity(&k, p2(*uv), *tol, *pt_only),
                "is_singularity",
            )?;
            o.extend([0.0, b(r.singular), f64::from(r.direction as i32)]);
        }
        OpIn::NormalSing { uv, tol } => {
            match st(s.evaluate_normal_at_singularity(&k, p2(*uv), *tol))? {
                Ok(n) => {
                    o.push(0.0);
                    pv(&mut o, n);
                }
                Err(c) => o.push(c),
            }
        }
        OpIn::Iso {
            param,
            iso,
            tol,
            dom,
            want_uv,
        } => {
            let d = dom.map(dom_of);
            match st(s.create_iso_parametric_curve(
                &k,
                param_of(*param)?,
                *iso,
                *tol,
                d.as_ref(),
                *want_uv,
            ))? {
                Ok(r) => {
                    o.extend([0.0, r.max_gap_3d, b(r.uv_iso_curve.is_some())]);
                    let ivl = r.curve.natural_interval();
                    o.extend([ivl.min(), ivl.max()]);
                    for n in 0..=8_u8 {
                        let t = ivl.evaluate(f64::from(n) / 8.0);
                        pv(
                            &mut o,
                            must(r.curve.evaluate_point(&k, t), "iso curve point")?,
                        );
                    }
                }
                Err(c) => o.push(c),
            }
        }
        OpIn::Lps { dom, sop, p, guess } => {
            match st(s.local_point_solve::<Obj>(
                &k,
                &dom_of(*dom),
                sop_of(*sop)?,
                v3(*p),
                p2(*guess),
            ))? {
                Ok(r) => {
                    o.extend([0.0, b(r.found)]);
                    if r.found {
                        put_sol(&mut o, &r.solution, 2)?;
                    }
                }
                Err(c) => o.push(c),
            }
        }
        OpIn::Lps0 { dom, sop, p, guess } => {
            match st(s.local_point_solve_0::<Obj>(
                &k,
                &dom_of(*dom),
                sop_of(*sop)?,
                v3(*p),
                p2(*guess),
            ))? {
                Ok(r) => {
                    o.extend([0.0, b(r.found)]);
                    if r.found {
                        put_sol(&mut o, &r.solution, 2)?;
                    }
                    o.extend([f64::from(r.reason.code()), f64::from(r.iterations)]);
                }
                Err(c) => o.push(c),
            }
        }
        OpIn::Drop {
            dom,
            p,
            guess,
            sop,
            tgt,
            want,
        } => {
            let opts = DropPointOptions {
                guess_uv: guess.map(p2),
                operation: sop_of(*sop)?,
                tgt_seam_side: tgt.map(v3),
                want_solutions: *want,
            };
            match st(s.drop_point::<Obj>(&k, v3(*p), &dom_of(*dom), &opts))? {
                Ok(r) => {
                    o.extend([
                        0.0,
                        b(r.success),
                        r.result_uv.x,
                        r.result_uv.y,
                        r.gap,
                        b(r.is_multivalued),
                    ]);
                    o.push(if *want {
                        r.solutions.len() as f64
                    } else {
                        -1.0
                    });
                }
                Err(c) => o.push(c),
            }
        }
        OpIn::Lssi {
            dom,
            s2,
            dom2,
            s3,
            dom3,
            p,
            p2: g2,
        } => {
            let (s2, s3) = (surface_of(s2)?, surface_of(s3)?);
            match st(s.local_surface_surface_intersect_xyz::<Obj>(
                &k,
                &dom_of(*dom),
                &s2,
                &dom_of(*dom2),
                &s3,
                &dom_of(*dom3),
                v3(*p),
                g2.map(v3),
            ))? {
                Ok((found, sol)) => {
                    o.extend([0.0, b(found)]);
                    if found {
                        put_sol(&mut o, &sol, 6)?;
                    }
                }
                Err(c) => o.push(c),
            }
        }
        OpIn::Cover { other, tol, merged } => {
            let mut this = s.clone();
            let mut other = surface_of(other)?;
            match st(this.cover_other_coincident_surface_deferring_trims(&k, &mut other, *tol, None, None, *merged))?
            {
                Ok(r) => {
                    let which = r.covering_is_other.map_or(-1.0, b);
                    o.extend([0.0, which, r.max_dist]);
                }
                Err(c) => o.push(c),
            }
        }
        OpIn::Filter {
            dom,
            curve,
            ivl,
            uc,
            vc,
            tc,
            value,
            t,
            uv,
        } => {
            let mut sol = Solution::<Obj>::new();
            sol.solution_type = SolutionType::SingleValue;
            sol.num_variables = 3;
            sol.start.solution_value = *value;
            for (n, v) in [*t, uv[0], uv[1]].into_iter().enumerate() {
                *must(sol.start.param_mut(n), "solution parameter")? = v;
            }
            let conts = |c: &[u8; 2]| -> Result<[ContinuityType; 2], HarnessError> {
                Ok([cont_of(c[0])?, cont_of(c[1])?])
            };
            match st(filter_solution(
                &k,
                &s,
                &dom_of(*dom),
                &curve_of(curve)?,
                &Extent1d::from_min_max(ivl[0], ivl[1]),
                conts(uc)?,
                conts(vc)?,
                conts(tc)?,
                &sol,
            ))? {
                Ok(keep) => o.extend([0.0, b(keep)]),
                Err(c) => o.extend([c, 1.0]),
            }
        }
        OpIn::SpLocal {
            dom,
            uc,
            vc,
            p,
            tol,
            sop,
            solve_surf,
            proc_bnd,
        } => {
            let conts = |c: &[u8; 2]| -> Result<[ContinuityType; 2], HarnessError> {
                Ok([cont_of(c[0])?, cont_of(c[1])?])
            };
            match st(sp_local_solve::<Obj>(
                &k,
                &s,
                &dom_of(*dom),
                conts(uc)?,
                conts(vc)?,
                v3(*p),
                *tol,
                sop_of(*sop)?,
                *solve_surf,
                *proc_bnd,
            ))? {
                Ok(sols) => {
                    o.extend([0.0, sols.len() as f64]);
                    for sol in sols.as_slice() {
                        put_sol(&mut o, sol, 2)?;
                    }
                }
                Err(c) => o.extend([c, 0.0]),
            }
        }
        OpIn::MaxDist {
            dom,
            curve,
            ivl,
            n,
            needed,
        } => {
            // the FFI rejects more than 32 samples; upstream (and the port) would loop
            // that many times, so a larger count is not a case for Rust either
            if *n > 32 {
                return Err(HarnessError::new(format!("{n} samples")).into());
            }
            let c = curve_of(curve)?;
            match st(c.surface_max_distance_between(
                &k,
                &Extent1d::from_min_max(ivl[0], ivl[1]),
                &s,
                &dom_of(*dom),
                *n,
                *needed,
            ))? {
                Ok(g) => o.extend([
                    0.0,
                    g.max_distance,
                    g.curve_param,
                    g.surface_param.x,
                    g.surface_param.y,
                ]),
                Err(code) => o.push(code),
            }
        }
        OpIn::Ident {
            kind,
            tol,
            a,
            b: sb,
        } => {
            let (sa, sb) = (sol_of(a)?, sol_of(sb)?);
            let tree: Tree<Obj> = Tree::new_spatial(&Extent3d::from_points(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 1.0, 1.0),
            ));
            let mut base = GlobalSolver::with_tree(&tree, if *kind < 2 { 2 } else { 3 });
            base.tolerance_3d = *tol;
            let dom = s.natural_uv_domain_with_nurb(&k).map_err(|e| HarnessError::new(e.to_string()))?;
            let (pair, pref) = match kind {
                0 => must(
                    SpGlobalSolver {
                        kernel: &k,
                        base,
                        surface: Some(&s),
                        uv_domain: dom,
                        surface_cache: None,
                        modes: None,
                        face_queries: None,
                        leaves_solved: 0,
                    }
                    .identical_solutions(&sa, &sb),
                    "identical_solutions",
                )?,
                1 => must(
                    LsiGlobalSolver {
                        base,
                        surface: Some(&s),
                        uv_domain: dom,
                        line_point: Vec3::new(0.0, 0.0, 0.0),
                        line_vector: Vec3::new(0.0, 0.0, 1.0),
                        line_interval: None,
                        ray_fire: false,
                        distance_tolerance: 0.0,
                        surface_cache: None,
                        modes: None,
                        face_queries: None,
                        face_cache: None,
                        kernel: &k,
                    }
                    .identical_solutions(&sa, &sb),
                    "identical_solutions",
                )?,
                2 => must(
                    cs_identical_solutions(&k, &base, Some(&s), &sa, &sb),
                    "identical_solutions",
                )?,
                _ => must(
                    csi_identical_solutions(&k, &base, Some(&s), &sa, &sb),
                    "identical_solutions",
                )?,
            };
            let which = match pref {
                None => -1.0,
                Some(PreferredSolution::First) => 0.0,
                Some(PreferredSolution::Second) => 1.0,
            };
            o.extend([0.0, f64::from(pair as i32), which]);
        }
    }
    Ok(o)
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    match rust_run(i) {
        Ok(v) => Ok(Output::new().values("out", v)),
        Err(Fail::Deferred(o)) => Ok(*o),
        Err(Fail::Harness(e)) => Err(e),
    }
}

// ---- input contract -----------------------------------------------------------------

/// The size bounds of surface and curve blocks.
const LIMITS: Limits = Limits {
    max_index: 32,
    max_degree: 5,
    max_coord: 1e6,
};
/// `SM_SO_INTERSECT`, `SM_SO_MINIMIZE`, `SM_SO_MAXIMIZE`, `SM_SO_NORMALIZE`: the solver
/// operations the point solvers support.
const POINT_SOPS: [u8; 4] = [0, 3, 4, 5];
/// The solver operations `DropPoint` supports (no maximum).
const DROP_SOPS: [u8; 3] = [0, 3, 5];

fn fin(v: f64) -> bool {
    contract::finite(v, LIMITS.max_coord)
}

fn vec3(v: &[f64; 3]) -> bool {
    contract::vec3(v, LIMITS.max_coord)
}

fn positive(v: f64) -> bool {
    fin(v) && v > 0.0
}

/// The natural domain (`None` for a plane) and whether it is a B-spline, of a resolved
/// surface the wrapper's surface block admits: a B-spline as [`contract::surface_block`]
/// takes it with a form up to 11, a plane with a non-zero normal, or a curve bounded
/// surface over one of those (not nested).
fn surface_kind(s: &SrfIn, nested: bool) -> Option<(Option<[f64; 4]>, bool)> {
    match s {
        SrfIn::Bspline(b) => {
            let blk = contract::surface_block(&b.net, b.p, b.q, &b.u, &b.v, &LIMITS)?;
            (b.form <= 11).then_some((Some(blk.dom), true))
        }
        SrfIn::Plane { o, n } => {
            (vec3(o) && contract::nonzero3(n, LIMITS.max_coord)).then_some((None, false))
        }
        SrfIn::Bounded { basis, .. } if !nested => {
            let (dom, _) = surface_kind(&resolve(basis).ok()?, true)?;
            Some((dom, false))
        }
        SrfIn::Bounded { .. } | SrfIn::Sms(_) | SrfIn::Analytic(_) => None,
    }
}

/// Whether a surface of `cover` keeps the contract: a B-spline or plane as
/// [`surface_kind`] takes them, or an analytic surface of finite values.
fn cover_surface(s: &SrfIn) -> bool {
    match s {
        SrfIn::Bspline(_) | SrfIn::Plane { .. } => surface_kind(s, false).is_some(),
        SrfIn::Analytic(a) => {
            let mut v = Vec::new();
            match a.as_ref() {
                AnalyticIn::Cylinder {
                    origin,
                    x,
                    y,
                    radius,
                    angle,
                    height,
                } => {
                    v.extend(origin.iter().chain(x).chain(y).chain(angle).chain(height));
                    v.push(*radius);
                }
                AnalyticIn::Cone {
                    apex,
                    x,
                    y,
                    half_angle_deg,
                    height,
                } => {
                    v.extend(apex.iter().chain(x).chain(y).chain(height));
                    v.push(*half_angle_deg);
                }
                AnalyticIn::Sphere {
                    center,
                    x,
                    y,
                    radius,
                    lon,
                    lat,
                } => {
                    v.extend(center.iter().chain(x).chain(y).chain(lon).chain(lat));
                    v.push(*radius);
                }
                AnalyticIn::Torus {
                    center,
                    x,
                    y,
                    major_radius,
                    minor_radius,
                    major,
                    minor,
                } => {
                    v.extend(center.iter().chain(x).chain(y).chain(major).chain(minor));
                    v.extend([*major_radius, *minor_radius]);
                }
            }
            v.iter().all(|&c| fin(c))
        }
        SrfIn::Bounded { .. } | SrfIn::Sms(_) => false,
    }
}

/// The knot range of a curve as [`contract::planar_curve_block`] takes it.
fn curve_range(c: &CrvIn) -> Option<(f64, f64)> {
    contract::planar_curve_block(c.dim, &c.cpts, c.p, &c.u, &LIMITS)
}

/// A finite parameter point within one domain length of `dom` (within `1e4` without one).
fn uv_near([u, v]: [f64; 2], dom: Option<[f64; 4]>) -> bool {
    fin(u)
        && fin(v)
        && match dom {
            Some([u0, v0, u1, v1]) => {
                let (du, dv) = (u1 - u0, v1 - v0);
                u >= u0 - du && u <= u1 + du && v >= v0 - dv && v <= v1 + dv
            }
            None => u.abs() <= 1e4 && v.abs() <= 1e4,
        }
}

/// A finite strictly ordered domain inside `dom` (within `1e4` without one).
fn domain_in(d: &[f64; 4], dom: Option<[f64; 4]>) -> bool {
    let [a, b, c, e] = *d;
    d.iter().all(|&x| fin(x))
        && a < c
        && b < e
        && match dom {
            Some([u0, v0, u1, v1]) => a >= u0 && c <= u1 && b >= v0 && e <= v1,
            None => d.iter().all(|x| x.abs() <= 1e4),
        }
}

/// An interval `[x, y]` ordered inside the curve range `(a, b)`.
fn interval_in([x, y]: [f64; 2], (a, b): (f64, f64)) -> bool {
    fin(x) && fin(y) && x >= a && y <= b && x < y
}

/// Whether a case keeps the input contract ported from the reference's wrapper: a
/// [`surface_kind`] (for `cover`, two [`cover_surface`]s) and the op's parameters:
/// parameters near the surface's domain, domains inside it, positive tolerances,
/// enumerators in range, the solver operations each function supports, B-spline surfaces
/// for `lssi`, intervals and curve parameters inside the curve's range, non-negative values
/// and up to 32 samples.
fn keeps_contract(i: &Inputs) -> bool {
    let Ok(this) = resolve(&i.surface) else {
        return false;
    };
    if let OpIn::Cover { other, tol, .. } = &i.op {
        return cover_surface(&this)
            && resolve(other).is_ok_and(|o| cover_surface(&o))
            && positive(*tol);
    }
    let Some((dom, is_bspline)) = surface_kind(&this, false) else {
        return false;
    };
    let cont = |c: &u8| *c <= 10;
    match &i.op {
        OpIn::IsSing { uv, tol, .. } | OpIn::NormalSing { uv, tol } => {
            uv_near(*uv, dom) && positive(*tol)
        }
        OpIn::Iso {
            param,
            iso,
            tol,
            dom: d,
            ..
        } => {
            let near = match dom {
                Some([u0, v0, u1, v1]) => {
                    let (a, b) = if *param == 0 { (u0, u1) } else { (v0, v1) };
                    *iso >= a - (b - a) && *iso <= b + (b - a)
                }
                None => iso.abs() <= 1e4,
            };
            *param <= 1
                && fin(*iso)
                && near
                && fin(*tol)
                && *tol >= 0.0
                && domain_in(&d.unwrap_or_else(|| natural(&i.surface)), dom)
        }
        OpIn::Lps {
            dom: d,
            sop,
            p,
            guess,
        }
        | OpIn::Lps0 {
            dom: d,
            sop,
            p,
            guess,
        } => domain_in(d, dom) && POINT_SOPS.contains(sop) && vec3(p) && uv_near(*guess, dom),
        OpIn::Drop {
            dom: d,
            p,
            guess,
            sop,
            tgt,
            ..
        } => {
            domain_in(d, dom)
                && vec3(p)
                && uv_near(guess.unwrap_or([0.0, 0.0]), dom)
                && DROP_SOPS.contains(sop)
                && vec3(&tgt.unwrap_or([0.0; 3]))
        }
        OpIn::Lssi {
            dom: d,
            s2,
            dom2,
            s3,
            dom3,
            p,
            p2,
        } => {
            let bspline = |s: &SrfIn, d: &[f64; 4]| {
                resolve(s)
                    .ok()
                    .and_then(|s| surface_kind(&s, false))
                    .is_some_and(|(sd, b)| b && sd.is_some() && domain_in(d, sd))
            };
            is_bspline
                && dom.is_some()
                && domain_in(d, dom)
                && bspline(s2, dom2)
                && bspline(s3, dom3)
                && vec3(p)
                && vec3(&p2.unwrap_or([0.0; 3]))
        }
        OpIn::Cover { .. } => false,
        OpIn::Filter {
            dom: d,
            curve,
            ivl,
            uc,
            vc,
            tc,
            value,
            t,
            uv,
        } => {
            let Some((a, b)) = curve_range(curve) else {
                return false;
            };
            domain_in(d, dom)
                && interval_in(*ivl, (a, b))
                && uc.iter().chain(vc).chain(tc).all(cont)
                && fin(*value)
                && *value >= 0.0
                && fin(*t)
                && *t >= a
                && *t <= b
                && uv_near(*uv, dom)
        }
        OpIn::SpLocal {
            dom: d,
            uc,
            vc,
            p,
            tol,
            sop,
            ..
        } => {
            domain_in(d, dom)
                && uc.iter().chain(vc).all(cont)
                && vec3(p)
                && positive(*tol)
                && POINT_SOPS.contains(sop)
        }
        OpIn::MaxDist {
            dom: d,
            curve,
            ivl,
            n,
            needed,
        } => {
            domain_in(d, dom)
                && curve_range(curve).is_some_and(|r| interval_in(*ivl, r))
                && *n <= 32
                && fin(needed.unwrap_or(0.0))
        }
        OpIn::Ident { kind, tol, a, b } => {
            let sol = |s: &SolIn| {
                let [p0, p1, p2] = s.p;
                (1..=2).contains(&s.ty)
                    && s.nvars <= 3
                    && fin(s.value)
                    && if *kind == 0 {
                        uv_near([p0, p1], dom) && fin(p2)
                    } else {
                        fin(p0) && uv_near([p1, p2], dom)
                    }
            };
            *kind <= 3 && positive(*tol) && sol(a) && sol(b)
        }
    }
}

// ---- generator ------------------------------------------------------------

fn gen_knots(rng: &mut Rng, p: usize, n: usize) -> Vec<f64> {
    let interior = n - p;
    let mut inner: Vec<f64> = (0..interior).map(|_| rng.uniform(0.05, 0.95)).collect();
    if rng.chance(0.2) && interior >= 2 && p >= 2 {
        if let Some(&a) = inner.first() {
            if let Some(b) = inner.get_mut(1) {
                *b = a;
            }
        }
    }
    inner.sort_by(f64::total_cmp);
    let (a, b) = if rng.chance(0.5) {
        (0.0, 1.0)
    } else {
        let a = rng.uniform(-2.0, 2.0);
        (a, a + rng.uniform(0.5, 3.0))
    };
    let mut k = vec![a; p + 1];
    k.extend(inner.iter().map(|t| a + t * (b - a)));
    k.extend(vec![b; p + 1]);
    k
}

/// The surface shapes the generator makes.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Shape {
    /// A random bumpy net.
    Bumpy,
    /// A flat net (planar within noise or exactly).
    Flat,
    /// The `u = min` row collapsed to one point (a pole).
    Pole,
    /// The first and last rows equal (closed in u).
    ClosedU,
    /// A net whose rows fold back on themselves (parallel derivatives).
    Folded,
    /// The control points next to the `(u, v) = (min, min)` corner collinear with it
    /// (parallel first derivatives at that corner only).
    Pinched,
}

fn gen_bss(rng: &mut Rng, shape: Shape) -> BssIn {
    let p = 1 + rng.below(3) as usize;
    let q = 1 + rng.below(3) as usize;
    let n = p + rng.below(3) as usize;
    let m = q + rng.below(3) as usize;
    let amp = if shape == Shape::Flat {
        *rng.choose(&[0.0, 0.0, 1e-9, 1e-4]).unwrap_or(&0.0)
    } else {
        rng.uniform(0.0, 1.0)
    };
    let rational = rng.chance(0.2);
    let scale = match rng.below(20) {
        0 => 1e-4,
        1 => 1e4,
        2..=5 => rng.uniform(0.1, 50.0),
        _ => 1.0,
    };
    let mut net: Vec<Vec<[f64; 3]>> = (0..=n)
        .map(|i| {
            (0..=m)
                .map(|j| {
                    let x = i as f64 + rng.uniform(-0.2, 0.2);
                    let y = j as f64 + rng.uniform(-0.2, 0.2);
                    let z = amp * rng.uniform(-1.0, 1.0);
                    [x * scale, y * scale, z * scale]
                })
                .collect()
        })
        .collect();
    match shape {
        Shape::Pole => {
            let apex = [
                -scale,
                m as f64 * scale / 2.0,
                rng.uniform(-0.5, 0.5) * scale,
            ];
            if let Some(row) = net.first_mut() {
                for c in row.iter_mut() {
                    *c = apex;
                }
            }
        }
        Shape::ClosedU => {
            if let Some(first) = net.first().cloned() {
                if let Some(last) = net.last_mut() {
                    *last = first;
                }
            }
        }
        Shape::Folded => {
            // every row along v traces the same line back and forth in u: S_u parallel to S_v
            let noise = *rng.choose(&[0.0, 0.0, 1e-9, 1e-3]).unwrap_or(&0.0);
            for (i, row) in net.iter_mut().enumerate() {
                for (j, c) in row.iter_mut().enumerate() {
                    let t = (i + j) as f64;
                    *c = [
                        t * scale,
                        2.0 * t * scale,
                        rng.uniform(-noise, noise) * scale,
                    ];
                }
            }
        }
        Shape::Pinched => {
            // P[1][0] and P[0][1] on one line through P[0][0]
            let p00 = net
                .first()
                .and_then(|r| r.first())
                .copied()
                .unwrap_or([0.0; 3]);
            let dir = [1.0, 0.5, 0.25];
            let (a, bb) = (rng.uniform(0.5, 1.5), -rng.uniform(0.5, 1.5));
            let at = |k: f64| {
                [
                    p00[0] + k * dir[0] * scale,
                    p00[1] + k * dir[1] * scale,
                    p00[2] + k * dir[2] * scale,
                ]
            };
            if let Some(c) = net.get_mut(1).and_then(|r| r.first_mut()) {
                *c = at(a);
            }
            if let Some(c) = net.first_mut().and_then(|r| r.get_mut(1)) {
                *c = at(if rng.chance(0.5) { bb } else { -bb });
            }
        }
        Shape::Bumpy | Shape::Flat => {}
    }
    let net = net
        .into_iter()
        .map(|row| {
            row.into_iter()
                .map(|[x, y, z]| {
                    if rational {
                        let w = rng.uniform(0.5, 2.0);
                        [x * w, y * w, z * w, w]
                    } else {
                        [x, y, z, NOW]
                    }
                })
                .collect()
        })
        .collect();
    BssIn {
        oob: rng.chance(0.05),
        form: if rng.chance(0.9) {
            11
        } else {
            rng.below(10) as u8
        },
        net,
        p,
        q,
        u: gen_knots(rng, p, n),
        v: gen_knots(rng, q, m),
    }
}

fn gen_plane(rng: &mut Rng) -> SrfIn {
    let mut n = rng.point3(-1.0, 1.0);
    if n.iter().map(|c| c * c).sum::<f64>() < 1e-2 {
        n = [0.0, 0.0, 1.0];
    }
    SrfIn::Plane {
        o: rng.point3(-5.0, 5.0),
        n,
    }
}

fn gen_surface(rng: &mut Rng) -> SrfIn {
    if rng.chance(0.08) {
        let basis = match rng.below(4) {
            0 => gen_plane(rng),
            1 => SrfIn::Bspline(gen_bss(rng, Shape::Pole)),
            _ => SrfIn::Bspline(gen_bss(rng, Shape::Bumpy)),
        };
        return SrfIn::Bounded {
            basis: Box::new(basis),
            implicit: rng.chance(0.5),
        };
    }
    match rng.below(20) {
        0..=1 => gen_plane(rng),
        2..=8 => SrfIn::Bspline(gen_bss(rng, Shape::Bumpy)),
        9..=11 => SrfIn::Bspline(gen_bss(rng, Shape::Pole)),
        12..=13 => SrfIn::Bspline(gen_bss(rng, Shape::Flat)),
        14..=15 => SrfIn::Bspline(gen_bss(rng, Shape::ClosedU)),
        16..=17 => SrfIn::Bspline(gen_bss(rng, Shape::Pinched)),
        _ => SrfIn::Bspline(gen_bss(rng, Shape::Folded)),
    }
}

/// Whether a surface input is a plain B-spline (a B-spline block or an `.sms` file).
fn is_bspline_input(s: &SrfIn) -> bool {
    matches!(s, SrfIn::Bspline(_) | SrfIn::Sms(_))
}

/// The natural domain `[u0, v0, u1, v1]` of a surface input.
fn natural(s: &SrfIn) -> [f64; 4] {
    match s {
        SrfIn::Sms(_) => resolve(s).map_or([0.0, 0.0, 1.0, 1.0], |r| natural(&r)),
        SrfIn::Bounded { basis, .. } => natural(basis),
        SrfIn::Bspline(bs) => [
            bs.u.first().copied().unwrap_or(0.0),
            bs.v.first().copied().unwrap_or(0.0),
            bs.u.last().copied().unwrap_or(1.0),
            bs.v.last().copied().unwrap_or(1.0),
        ],
        // the natural domain of a plane is about +-1.2e6: generated cases use a small window
        SrfIn::Plane { .. } => [-4.0, -4.0, 4.0, 4.0],
        // (Cover only, never generated: no domain is read)
        SrfIn::Analytic(_) => [0.0, 0.0, 1.0, 1.0],
    }
}

/// A parameter in `[a, b]`: interior, at an end, at a knot.
fn gen_param(rng: &mut Rng, a: f64, b: f64, knots: Option<&[f64]>) -> f64 {
    match rng.below(10) {
        0 => a,
        1 => b,
        2 => knots
            .and_then(|k| rng.choose(k).copied())
            .unwrap_or(0.5 * (a + b)),
        3 => a + (b - a) * rng.uniform(0.0, 1e-6),
        _ => a + (b - a) * rng.unit(),
    }
}

fn gen_uv(rng: &mut Rng, s: &SrfIn) -> [f64; 2] {
    let [u0, v0, u1, v1] = natural(s);
    let base = match s {
        SrfIn::Bounded { basis, .. } => basis.as_ref(),
        _ => s,
    };
    let (ku, kv) = match base {
        SrfIn::Bspline(bs) => (Some(bs.u.as_slice()), Some(bs.v.as_slice())),
        SrfIn::Plane { .. } | SrfIn::Sms(_) | SrfIn::Bounded { .. } | SrfIn::Analytic(_) => {
            (None, None)
        }
    };
    [gen_param(rng, u0, u1, ku), gen_param(rng, v0, v1, kv)]
}

/// A `uv` point on a domain boundary or corner half the time.
fn gen_boundary_uv(rng: &mut Rng, s: &SrfIn) -> [f64; 2] {
    let [u0, v0, u1, v1] = natural(s);
    let mut uv = gen_uv(rng, s);
    if rng.chance(0.5) {
        match rng.below(3) {
            0 => uv[0] = if rng.chance(0.7) { u0 } else { u1 },
            1 => uv[1] = if rng.chance(0.7) { v0 } else { v1 },
            _ => {
                uv = [
                    if rng.chance(0.7) { u0 } else { u1 },
                    if rng.chance(0.7) { v0 } else { v1 },
                ];
            }
        }
    }
    uv
}

fn gen_dom(rng: &mut Rng, s: &SrfIn) -> [f64; 4] {
    let [u0, v0, u1, v1] = natural(s);
    if rng.chance(0.6) {
        return [u0, v0, u1, v1];
    }
    let (du, dv) = (u1 - u0, v1 - v0);
    let a = u0 + du * rng.uniform(0.0, 0.4);
    let c = u1 - du * rng.uniform(0.0, 0.4);
    let b = v0 + dv * rng.uniform(0.0, 0.4);
    let e = v1 - dv * rng.uniform(0.0, 0.4);
    [a, b, c, e]
}

fn gen_curve(rng: &mut Rng) -> CrvIn {
    let p = 1 + rng.below(3) as usize;
    let n = p + rng.below(4) as usize;
    let cpts = (0..=n)
        .map(|i| {
            [
                i as f64 + rng.uniform(-0.3, 0.3),
                rng.uniform(-1.0, 2.0),
                rng.uniform(-1.0, 1.0),
                NOW,
            ]
        })
        .collect();
    CrvIn {
        dim: 3,
        cpts,
        p,
        u: gen_knots(rng, p, n),
    }
}

fn gen_point_near(k: &Kernel, rng: &mut Rng, s: &SrfIn) -> [f64; 3] {
    if let Ok(srf) = surface_of(s) {
        let uv = gen_uv(rng, s);
        if let Ok(p) = srf.evaluate_point(k, p2(uv)) {
            let d = *rng
                .choose(&[0.0, 1e-9, 1e-4, 0.1, 1.0, 5.0])
                .unwrap_or(&0.1);
            let e = rng.point3(-d, d);
            return [p.x + e[0], p.y + e[1], p.z + e[2]];
        }
    }
    rng.point3(-5.0, 5.0)
}

/// Whether a surface's control points span roughly unit size (`0.5..=100`).
fn unit_scale(s: &SrfIn) -> bool {
    match s {
        SrfIn::Bspline(bs) => {
            let max = bs
                .net
                .iter()
                .flatten()
                .map(|p| {
                    let w = if p[3] == NOW { 1.0 } else { p[3] };
                    (p[0] / w).abs().max((p[1] / w).abs()).max((p[2] / w).abs())
                })
                .fold(0.0, f64::max);
            (0.5..=100.0).contains(&max)
        }
        // planes drop analytically (and generated ones work in a small window); files are unit sized
        SrfIn::Plane { .. } | SrfIn::Sms(_) | SrfIn::Analytic(_) => true,
        SrfIn::Bounded { basis, .. } => unit_scale(basis),
    }
}

/// A parameter pair near the surface's domain (sometimes on its boundary).
fn gen_uv_any(rng: &mut Rng, s: &SrfIn) -> [f64; 2] {
    if rng.chance(0.3) {
        gen_boundary_uv(rng, s)
    } else {
        gen_uv(rng, s)
    }
}

fn gen_cont(rng: &mut Rng) -> u8 {
    *rng.choose(&[1, 2, 2, 3, 5, 5, 7, 10]).unwrap_or(&2)
}

fn gen_conts(rng: &mut Rng) -> [u8; 2] {
    [gen_cont(rng), gen_cont(rng)]
}

fn gen_sop(rng: &mut Rng, ops: &[u8]) -> u8 {
    *rng.choose(ops).unwrap_or(&3)
}

/// A solution of the solver `kind`: surface parameters `p0 p1` for the point solver, `p1 p2`
/// after the curve or line parameter otherwise.
fn gen_sol(rng: &mut Rng, kind: u8, dom: [f64; 4]) -> SolIn {
    let u = rng.uniform(dom[0], dom[2]);
    let v = rng.uniform(dom[1], dom[3]);
    SolIn {
        ty: if rng.chance(0.9) { 1 } else { 2 },
        nvars: 3,
        value: if rng.chance(0.3) {
            0.0
        } else {
            rng.uniform(0.0, 1e-3)
        },
        p: if kind == 0 {
            [u, v, 0.0]
        } else {
            [rng.uniform(0.0, 1.0), u, v]
        },
    }
}

/// A straight segment as a B-spline curve (`SmLine`-like: degree 1, four natural knots).
fn gen_line(rng: &mut Rng) -> CrvIn {
    let a = rng.point3(-3.0, 3.0);
    let b = rng.point3(-3.0, 3.0);
    CrvIn {
        dim: 3,
        cpts: vec![[a[0], a[1], a[2], NOW], [b[0], b[1], b[2], NOW]],
        p: 1,
        u: vec![0.0, 0.0, 1.0, 1.0],
    }
}

/// A point `offset` above or below a random interior point of the surface along its
/// normal, where a plane's analytic drop stays inside the domain.
fn gen_point_over(k: &Kernel, rng: &mut Rng, s: &SrfIn, offset: f64) -> Option<[f64; 3]> {
    let surface = surface_of(s).ok()?;
    // (runner helper that does not return Result)
    let dom = surface.natural_uv_domain_if_built();
    let uv = dom.evaluate(rng.uniform(0.1, 0.9), rng.uniform(0.1, 0.9));
    let p = surface.evaluate_point(k, uv).ok()?;
    let n = surface
        .evaluate_normal(k, uv, Side::Left, Side::Left)
        .ok()?;
    let q = p + n * offset;
    Some([q.x, q.y, q.z])
}

fn gen_maxdist(rng: &mut Rng, s: &SrfIn) -> OpIn {
    let curve = if rng.chance(0.7) {
        gen_line(rng)
    } else {
        gen_curve(rng)
    };
    let (a, bb) = (
        curve.u.first().copied().unwrap_or(0.0),
        curve.u.last().copied().unwrap_or(1.0),
    );
    let ivl = if rng.chance(0.5) {
        [a, bb]
    } else {
        [a, a + (bb - a) * rng.uniform(0.3, 1.0)]
    };
    OpIn::MaxDist {
        dom: gen_dom(rng, s),
        curve,
        ivl,
        n: rng.below(12) as usize,
        needed: rng.chance(0.3).then(|| rng.uniform(0.0, 5.0)),
    }
}

#[allow(clippy::too_many_lines)] // one arm per op
fn gen_op(k: &Kernel, rng: &mut Rng, s: &SrfIn) -> OpIn {
    let nat = natural(s);
    if rng.chance(0.06) {
        return gen_maxdist(rng, s);
    }
    let uv = gen_uv_any(rng, s);
    match rng.below(100) {
        0..=13 => OpIn::IsSing {
            uv,
            tol: *rng.choose(&[1e-10, 1e-7, 1e-5, 1e-3, 0.1]).unwrap_or(&1e-7),
            pt_only: rng.chance(0.3),
        },
        14..=21 => OpIn::NormalSing {
            uv,
            tol: *rng.choose(&[1e-10, 1e-7, 1e-5, 1e-3]).unwrap_or(&1e-7),
        },
        22..=33 => {
            let param = rng.below(2) as u8;
            let (a, bb) = if param == 0 {
                (nat[0], nat[2])
            } else {
                (nat[1], nat[3])
            };
            let iso = match rng.below(4) {
                0 => a,
                1 => bb,
                _ => rng.uniform(a, bb),
            };
            OpIn::Iso {
                param,
                iso,
                tol: if rng.chance(0.5) {
                    0.0
                } else {
                    *rng.choose(&[1e-6, 1e-4, 1e-2]).unwrap_or(&1e-4)
                },
                dom: match rng.below(3) {
                    0 => None,
                    1 => Some(nat),
                    _ => Some(gen_dom(rng, s)),
                },
                want_uv: rng.chance(0.4),
            }
        }
        34..=39 => OpIn::Lps {
            dom: gen_dom(rng, s),
            sop: gen_sop(rng, &[0, 3, 4, 5]),
            p: gen_point_near(k, rng, s),
            guess: uv,
        },
        40..=53 => OpIn::Lps0 {
            dom: gen_dom(rng, s),
            sop: if rng.chance(0.7) {
                0
            } else {
                gen_sop(rng, &[3, 4, 5])
            },
            p: gen_point_near(k, rng, s),
            guess: uv,
        },
        54..=67 => OpIn::Drop {
            dom: if rng.chance(0.6) {
                nat
            } else {
                gen_dom(rng, s)
            },
            p: {
                let off = rng.uniform(-2.0, 2.0);
                (matches!(s, SrfIn::Plane { .. }) && rng.chance(0.7))
                    .then(|| gen_point_over(k, rng, s, off))
                    .flatten()
                    .unwrap_or_else(|| gen_point_near(k, rng, s))
            },
            guess: rng.chance(0.5).then_some(uv),
            sop: gen_sop(rng, &[0, 3, 5]),
            tgt: rng.chance(0.2).then(|| rng.point3(-1.0, 1.0)),
            want: rng.chance(0.3),
        },
        68..=69 => OpIn::Lssi {
            dom: nat,
            s2: gen_surface(rng),
            dom2: [0.0, 0.0, 1.0, 1.0],
            s3: gen_surface(rng),
            dom3: [0.0, 0.0, 1.0, 1.0],
            p: gen_point_near(k, rng, s),
            p2: rng.chance(0.3).then(|| gen_point_near(k, rng, s)),
        },
        70 => OpIn::Cover {
            other: gen_surface(rng),
            tol: *rng.choose(&[1e-6, 1e-4]).unwrap_or(&1e-6),
            merged: rng.chance(0.3),
        },
        71..=84 => {
            let curve = gen_curve(rng);
            let (a, bb) = (
                curve.u.first().copied().unwrap_or(0.0),
                curve.u.last().copied().unwrap_or(1.0),
            );
            let ivl = if rng.chance(0.5) {
                [a, bb]
            } else {
                [a, a + (bb - a) * rng.uniform(0.3, 1.0)]
            };
            let t = match rng.below(4) {
                0 => ivl[0],
                1 => ivl[1],
                _ => rng.uniform(ivl[0], ivl[1]),
            };
            OpIn::Filter {
                dom: nat,
                curve,
                ivl,
                uc: gen_conts(rng),
                vc: gen_conts(rng),
                tc: gen_conts(rng),
                value: *rng
                    .choose(&[0.0, 1e-12, 1e-9, 1e-6, 1e-3, 0.1])
                    .unwrap_or(&1e-6),
                t,
                uv,
            }
        }
        85..=93 => OpIn::SpLocal {
            dom: if rng.chance(0.6) {
                nat
            } else {
                gen_dom(rng, s)
            },
            uc: gen_conts(rng),
            vc: gen_conts(rng),
            p: gen_point_near(k, rng, s),
            tol: *rng.choose(&[1e-6, 1e-3, 0.1, 1.0]).unwrap_or(&1e-3),
            sop: gen_sop(rng, &[0, 3, 4, 5]),
            solve_surf: rng.chance(0.4),
            proc_bnd: rng.chance(0.8),
        },
        _ => {
            let kind = rng.below(4) as u8;
            let mut a = gen_sol(rng, kind, nat);
            let mut bb = gen_sol(rng, kind, nat);
            if rng.chance(0.4) {
                // nearly the same 3D point from different parameters, or equal parameters
                bb = a.clone();
                if rng.chance(0.5) {
                    let at = usize::from(kind != 0);
                    if let Some(x) = bb.p.get_mut(at) {
                        *x = rng.uniform(nat[0], nat[2]);
                    }
                }
                if rng.chance(0.3) {
                    bb.value = a.value + 1e-3;
                }
            }
            if rng.chance(0.2) {
                a.nvars = 3;
            }
            OpIn::Ident {
                kind,
                tol: *rng.choose(&[1e-9, 1e-6, 1e-3, 1.0]).unwrap_or(&1e-6),
                a,
                b: bb,
            }
        }
    }
}

fn gen_case(k: &Kernel, rng: &mut Rng) -> Inputs {
    let surface = gen_surface(rng);
    let op = gen_op(k, rng, &surface);
    // curve/plane gaps are the ones the harness can compare (planes drop analytically; the
    // other surfaces defer on the point solves, and a curve-bounded surface has no GetKnots here)
    if matches!(op, OpIn::MaxDist { .. }) {
        let surface = gen_plane(rng);
        let op = gen_maxdist(rng, &surface);
        return Inputs { surface, op };
    }
    Inputs { surface, op }
}

/// Ops that build a surface cache decomposition: keep them at modest scales.
fn is_heavy(op: &OpIn) -> bool {
    matches!(
        op,
        OpIn::Lssi { .. }
            | OpIn::Cover { .. }
            | OpIn::Drop { .. }
            | OpIn::Lps { .. }
            | OpIn::SpLocal { .. }
            | OpIn::MaxDist { .. }
    )
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "surface.surface_p5"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        let k = &Kernel::default();
        for _ in 0..64 {
            let i = gen_case(k, rng);
            if !keeps_contract(&i) {
                continue;
            }
            // the generator's acceptance before planes and analytic surfaces reached
            // Cover (fixtures only): B-spline surfaces on both sides
            if let OpIn::Cover { other, .. } = &i.op {
                if !(is_bspline_input(&i.surface) && is_bspline_input(other)) {
                    continue;
                }
            }
            if let Err(Fail::Harness(_)) = rust_run(&i) {
                continue;
            }
            if is_heavy(&i.op) && !unit_scale(&i.surface) {
                continue;
            }
            return serde_json::to_value(i).ok();
        }
        None
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        default_cases(self, &ctx)
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        rust(&case.parse()?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    /// Prints generated case `P5_CASE` as JSON (a debugging aid:
    /// `P5_CASE=6 cargo test -p goldens --lib p5_dump_case -- --ignored --nocapture`).
    #[test]
    #[ignore = "debugging aid; needs P5_CASE"]
    fn p5_dump_case() {
        let i: usize = std::env::var("P5_CASE").unwrap().parse().unwrap();
        let mut rng = Rng::new(CaseContext::seed_for("surface.surface_p5", i));
        let v = Runner.generate(&mut rng).unwrap();
        println!("{}", serde_json::to_string(&v).unwrap());
    }

    /// Runs generated case `P5_CASE` on the Rust side and prints the result and any error.
    #[test]
    #[ignore = "debugging aid; needs P5_CASE"]
    fn p5_run_case() {
        let c: usize = std::env::var("P5_CASE").unwrap().parse().unwrap();
        let mut rng = Rng::new(CaseContext::seed_for("surface.surface_p5", c));
        let v = Runner.generate(&mut rng).unwrap();
        let i: Inputs = serde_json::from_value(v).unwrap();
        #[cfg(panic = "unwind")] // Rattle has no `set_var`: set it outside
        std::env::set_var("P5_DEBUG", "1");
        match rust_run(&i) {
            Ok(o) => println!("rust ok: {o:?}"),
            Err(Fail::Deferred(_)) => println!("deferred"),
            Err(Fail::Harness(e)) => println!("harness: {e}"),
        }
    }

    /// The generated drop case `c`: its surface, point, domain and options.
    fn wr56_drop(c: usize) -> (Surface, Vec3, Extent2d, DropPointOptions) {
        let mut rng = Rng::new(CaseContext::seed_for("surface.surface_p5", c));
        let i: Inputs = serde_json::from_value(Runner.generate(&mut rng).unwrap()).unwrap();
        let OpIn::Drop {
            dom,
            p,
            guess,
            sop,
            tgt,
            want,
        } = &i.op
        else {
            panic!("case {c}: not a drop");
        };
        let opts = DropPointOptions {
            guess_uv: guess.map(p2),
            operation: sop_of(*sop).unwrap(),
            tgt_seam_side: tgt.map(v3),
            want_solutions: *want,
        };
        (surface_of(&i.surface).unwrap(), v3(*p), dom_of(*dom), opts)
    }

    /// WR-56 (#17467, #17773): guessed drops whose local result moved from its guess. The
    /// global solve decides them, and the local result is kept when the global solve finds
    /// nothing or nothing as near.
    /// - `gen0558`: minimization keeps the local foot on the `v = 1` side, 3.2e-5 from
    ///   the point, where the global solve finds nothing. Its nearest-distance enclosure
    ///   ([`crate::certify::nearest`]) proves no intersection within 2e-5 (#17647).
    /// - `gen2872`: the point is on the surface twice, on both sides of a seam; both are
    ///   returned (want solutions), each within the evaluation's rounding of the point,
    ///   where main and the in-order test returned one local foot 3.5e-12 off.
    /// - `gen1398`: the answer is no farther than main's (3.645652443993998e-10); the
    ///   point is that near the surface, so the enclosure bounds it only from above.
    #[test]
    fn wr56_moved_guessed_drops_are_decided_by_the_global_solve() {
        use crate::certify::{evaluation_slack, nearest};
        let k = Kernel::default();

        let (s, p, dom, opts) = wr56_drop(558);
        assert_eq!(opts.operation, SolverOperation::Intersect);
        let minimize = DropPointOptions { operation: SolverOperation::Minimize, ..opts };
        let r = s.drop_point::<Obj>(&k, p, &dom, &minimize).unwrap();
        assert!(r.success, "gen0558: the drop failed");
        let d = p.distance(s.evaluate_point(&k, r.result_uv).unwrap());
        let e = nearest(&k, &s, Some(&dom), p, r.result_uv);
        eprintln!("gen0558: foot {:?} distance {d:e} in {e:?}", r.result_uv);
        assert!(e.holds(d), "gen0558: {d:e} outside {e:?}");
        assert!(d < 3.2e-5, "gen0558: {d:e}");
        // the nearest point to within 1.1e-13 (measured width 1.05e-13)
        assert!(e.width() <= 1.1e-13, "gen0558: {e:?} is not tight");
        // A free surface uses SM_XSECT_TOL_3D = twice the zone tolerance (p5::drop_point_from).
        // The lower bound covers the whole source domain, so a good nearest foot still
        // cannot be reported as an intersection, with or without the original guess.
        let intersection_tolerance = 2.0 * solidcore::geom::tol::ZONE_TOL_3D;
        assert!(e.lo > intersection_tolerance, "gen0558: {e:?} does not prove refusal");
        for guess_uv in [opts.guess_uv, None] {
            let intersection = s.drop_point::<Obj>(&k, p, &dom, &DropPointOptions { guess_uv, ..opts }).unwrap();
            assert!(!intersection.success, "gen0558: intersection from {guess_uv:?}: {intersection:?}");
        }

        let (s, p, dom, opts) = wr56_drop(2872);
        assert!(opts.want_solutions);
        let r = s.drop_point::<Obj>(&k, p, &dom, &opts).unwrap();
        let slack = evaluation_slack(&k, &s);
        assert!(r.success && r.is_multivalued, "gen2872: {r:?}");
        let uvs: Vec<Point2> = r
            .solutions
            .as_slice()
            .iter()
            .map(|x| Point2::new(x.start.param(0).unwrap(), x.start.param(1).unwrap()))
            .collect();
        assert_eq!(uvs.len(), 2, "gen2872: {uvs:?}");
        assert!(uvs[0].distance(uvs[1]) > 1.0, "gen2872: {uvs:?}");
        for uv in &uvs {
            let d = p.distance(s.evaluate_point(&k, *uv).unwrap());
            eprintln!("gen2872: solution {uv:?} distance {d:e} (slack {slack:e})");
            assert!(d <= slack, "gen2872: {uv:?} at {d:e}");
        }
        let before = p.distance(
            s.evaluate_point(&k, Point2::new(1.193_852_141_363_828_8, 1.655_483_801_347_883_9))
                .unwrap(),
        );
        eprintln!("gen2872: the foot before {before:e}");
        assert!(before > slack, "gen2872: {before:e}");

        let (s, p, dom, opts) = wr56_drop(1398);
        let r = s.drop_point::<Obj>(&k, p, &dom, &opts).unwrap();
        assert!(r.success, "gen1398: the drop failed");
        let d = p.distance(s.evaluate_point(&k, r.result_uv).unwrap());
        let e = nearest(&k, &s, Some(&dom), p, r.result_uv);
        eprintln!("gen1398: foot {:?} distance {d:e} gap {:e} in {e:?}", r.result_uv, r.gap);
        assert!(e.holds(d), "gen1398: {d:e} outside {e:?}");
        assert!(r.gap <= 3.645_652_443_993_998e-10, "gen1398: {:e}", r.gap);
    }

    /// Changed Intersect answers are judged against their source surfaces: a rejected
    /// candidate alone does not prove that the whole domain has no intersection.
    #[test]
    fn intersect_drop_golden_changes_have_source_distance_certificates() {
        use crate::certify::{measured, nearest};
        use solidcore::query::distance_bound::surface_distance_lower_bound;

        let k = Kernel::default();
        let tolerance = 2.0 * solidcore::geom::tol::ZONE_TOL_3D;
        let mut proved_refusals = 0;
        let mut proved_replacements = 0;
        for (case, old_foot) in [
            (558, Point2::new(0.9327713223276072, 1.0)),
            (806, Point2::new(0.6794158741442825, 1.4965298865660681)),
            (1172, Point2::new(2.7600218193375856e-05, 0.6965740234534229)),
            (1254, Point2::new(0.0009519510513738703, 0.5596734533522638)),
            (1391, Point2::new(-0.8673944496966531, 1.5466099899539185)),
            (1541, Point2::new(0.9175383510315178, 1.7746642061965376)),
            (1716, Point2::new(1.7013745937546811, 0.41217481751006196)),
            (1938, Point2::new(0.9845778731691152, 0.1566348061264637)),
            (2090, Point2::new(0.12012250324363609, 0.4931017098568113)),
            (2431, Point2::new(0.15937675047902464, 1.2652887429776412)),
            (2678, Point2::new(0.27705569016558657, 0.6210646957296164)),
        ] {
            let (s, p, dom, opts) = wr56_drop(case);
            assert_eq!(opts.operation, SolverOperation::Intersect, "gen{case:04}");
            assert!(opts.guess_uv.is_some(), "gen{case:04}: no local guess");
            let old_gap = p.distance(s.evaluate_point(&k, old_foot).unwrap());
            assert!(old_gap.is_finite() && old_gap > tolerance, "gen{case:04}: old {old_gap:e}");
            let answer = s.drop_point::<Obj>(&k, p, &dom, &opts).unwrap();
            if case == 1716 {
                assert!(answer.success, "gen{case:04}: {answer:?}");
                let actual = p.distance(s.evaluate_point(&k, answer.result_uv).unwrap());
                assert!(actual.is_finite() && actual <= tolerance, "gen{case:04}: actual {actual:e}");
                assert!(answer.gap.is_finite() && answer.gap <= tolerance, "gen{case:04}: {answer:?}");
                let enclosed = nearest(&k, &s, Some(&dom), p, answer.result_uv);
                assert!(enclosed.holds(actual), "gen{case:04}: {actual:e} outside {enclosed:?}");
                eprintln!("gen{case:04}: old candidate {old_foot:?} gap {old_gap:e}; new {:?} gap {actual:e} in {enclosed:?}", answer.result_uv);
                proved_replacements += 1;
            } else {
                // Request a lower bound at the actual intersection tolerance. Success
                // requires a strict certified separation of the whole source domain.
                let lower = surface_distance_lower_bound(&k, measured(&s), Some(&dom), p, tolerance).unwrap();
                eprintln!("gen{case:04}: old candidate {old_foot:?} gap {old_gap:e}; whole-domain lower {lower:e}; success {}", answer.success);
                assert!(lower > tolerance, "gen{case:04}: only the old candidate is proved too far; lower {lower:e}");
                assert!(!answer.success, "gen{case:04}: {answer:?}");
                proved_refusals += 1;
            }
        }
        assert_eq!(proved_refusals, 10);
        assert_eq!(proved_replacements, 1);
    }

    /// Generated cases cover every op, and most of the comparable ones are not deferred.
    #[test]
    fn generated_cases_are_diverse() {
        let mut rng = Rng::new(7);
        let mut stats: BTreeMap<String, [usize; 3]> = BTreeMap::new();
        for _ in 0..1500 {
            let Some(v) = Runner.generate(&mut rng) else {
                continue;
            };
            let i: Inputs = serde_json::from_value(v).unwrap();
            let name = serde_json::to_value(&i.op).unwrap()["op"]
                .as_str()
                .unwrap()
                .to_string();
            let e = stats.entry(name).or_default();
            e[0] += 1;
            match rust_run(&i) {
                Ok(_) => e[1] += 1,
                Err(_) => e[2] += 1,
            }
        }
        for (k, v) in &stats {
            eprintln!("{k}: total {} ran {} deferred {}", v[0], v[1], v[2]);
        }
        assert!(stats.len() >= 10, "{}", stats.len());
    }
}
