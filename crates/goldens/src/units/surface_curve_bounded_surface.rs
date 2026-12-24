// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `surface.curve_bounded_surface`: `SmCurveBoundedSurface` (construction,
//! the evaluation overrides passed along to the basis surface, the `SmSurface` defaults it
//! does not override, type queries, `operator==`, `SetContext` and `ReadFromDB`).
//!
//! Ported from upstream `source/SMLib/src/SmCurveBoundedSurface.cpp`; checked against its
//! golden. Rust: `solidcore::surface::curve_bounded_surface` through
//! `solidcore::surface::surface::p2::Surface`.
//!
//! A case is a curve bounded surface `this` (a B-spline basis, inline or an upstream `.sms`
//! file, the implicit-outer flag, 3D and UV B-spline boundaries, inline or upstream `.smc`
//! files) and an `op` with its parameters, or the static `read_db` op (an ASCII record built
//! by [`cbs_record`] from the same kind of data). The Rust side produces a flat record; the
//! runner reports its first entry as the
//! `status` (`0` = `SM_SUCCESS`, else the `SmStatus`; `1007` for a Rust `InvalidInput`, `-1`
//! for a Rust error upstream cannot produce) and the rest as the `out` values.
//!
//! Deferred cases: the evaluation overrides whose basis-surface call is not in the Rust
//! `Surface` dispatch yet (`EvaluateNormal`, `EvaluateSimple`, `EvaluateNormalAtSingularity`,
//! `EvaluateGeometric`, `EvaluateNormalSection`, `EvaluateSTEP`, `EvaluateSTEPPoint`) and
//! `operator==` between two objects (`SmSurface::operator==`). Every run has at least
//! [`MIN_GENERATED`] generated cases; generated inputs outside the C++ reference wrapper's
//! input contract ([`keeps_contract`]) are redrawn.
//!
//! Deviations: runner-local `.sms`/`.smc` parsers reject unrepresentable counts,
//! check dimension, coordinate-width and knot arithmetic and available numeric
//! tokens before constructing storage, and grow it incrementally. Valid fixture
//! coordinates, weights, point ordering and knots retain their original decoding.
#[allow(unused_imports)]
use ::solidcore::methods::*;


#[path = "fixtures/surface_curve_bounded_surface_fixtures.rs"]
mod fixtures;

use std::fmt::Write as _;

use serde::{Deserialize, Serialize};
use serde_json::Value;

use solidcore::curve::curve::p2::CurveKind;
use solidcore::curve::curve::Curve as SmCurve;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::vector2d::Point2;
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use solidcore::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::srf_basic::Surface as NlSurface;
use solidcore::surface::curve_bounded_surface::{self as cbs, CurveBoundedSurface};
use solidcore::surface::surface::p2::{Surface, SurfaceKind};
use solidcore::topology::database_io::{DatabaseReader, FileType};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::cases::contract::{self, Limits};
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 400;

/// `surface.curve_bounded_surface` runner.
pub struct Runner;

/// `SmBSplineSurface_TYPE`.
const B_SPLINE_SURFACE_TYPE: i64 = 15002;
/// `SmBSplineCurve_TYPE`.
const B_SPLINE_CURVE_TYPE: i64 = 14033;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -----------------------------------------------------------------------

/// An inline surface: control net as stored (`[x, y, z, w]`, rows in u), degrees,
/// knots.
#[derive(Debug, Clone)]
struct InlineSrf {
    net: Vec<Vec<[f64; 4]>>,
    p: usize,
    q: usize,
    u: Vec<f64>,
    v: Vec<f64>,
}

impl ::serde::Serialize for InlineSrf {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("InlineSrf", 5)?;
        __state.serialize_field("net", &self.net)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("q", &self.q)?;
        __state.serialize_field("u", &self.u)?;
        __state.serialize_field("v", &self.v)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for InlineSrf {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["net", "p", "q", "u", "v"];
        let mut net = None;
        let mut p = None;
        let mut q = None;
        let mut u = None;
        let mut v = None;
        for __entry in ::serde::de::fields(__content, "struct InlineSrf", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "q" => ::serde::de::set(&mut q, "q", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                _ => {}
            }
        }
        Ok(InlineSrf {
            net: ::serde::de::required(net, "net")?,
            p: ::serde::de::required(p, "p")?,
            q: ::serde::de::required(q, "q")?,
            u: ::serde::de::required(u, "u")?,
            v: ::serde::de::required(v, "v")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["net", "p", "q", "u", "v"]))
    }
}

/// A surface input.
#[derive(Debug, Clone)]
enum SrfIn {
    /// An upstream `.sms` file (absolute path after fixture expansion).
    File { sms: String },
    /// Inline data.
    Inline(InlineSrf),
}

impl ::serde::Serialize for SrfIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SrfIn::File { sms } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("SrfIn", 1)?;
                __state.serialize_field("sms", sms)?;
                __state.end()
            }
            SrfIn::Inline(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SrfIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __file(__content: ::serde::de::Content) -> ::std::result::Result<SrfIn, ::serde::de::ContentError> {
            const __FIELDS: &[&str] = &["sms"];
            let mut sms = None;
            for __entry in ::serde::de::fields(__content, "struct variant SrfIn::File", __FIELDS)? {
                let (__key, __value) = __entry?;
                match __key.as_str() {
                    "sms" => ::serde::de::set(&mut sms, "sms", __value)?,
                    _ => {}
                }
            }
            Ok(SrfIn::File {
                sms: ::serde::de::required(sms, "sms")?,
            })
        }
        if let Ok(__value) = __file(__content.clone()) {
            return Ok(__value);
        }
        fn __inline(__content: ::serde::de::Content) -> ::std::result::Result<SrfIn, ::serde::de::ContentError> {
            Ok(SrfIn::Inline(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __inline(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("SrfIn"))
    }
}

/// An inline curve: dimension, control points as stored, degree, knots.
#[derive(Debug, Clone)]
struct InlineCrv {
    dim: u64,
    cpts: Vec<[f64; 4]>,
    p: usize,
    u: Vec<f64>,
}

impl ::serde::Serialize for InlineCrv {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("InlineCrv", 4)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("u", &self.u)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for InlineCrv {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "cpts", "p", "u"];
        let mut dim = None;
        let mut cpts = None;
        let mut p = None;
        let mut u = None;
        for __entry in ::serde::de::fields(__content, "struct InlineCrv", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                _ => {}
            }
        }
        Ok(InlineCrv {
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

/// A curve input.
#[derive(Debug, Clone)]
enum CrvIn {
    /// An upstream `.smc` file (absolute path after fixture expansion).
    File { smc: String },
    /// Inline data.
    Inline(InlineCrv),
}

impl ::serde::Serialize for CrvIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CrvIn::File { smc } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 1)?;
                __state.serialize_field("smc", smc)?;
                __state.end()
            }
            CrvIn::Inline(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CrvIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __file(__content: ::serde::de::Content) -> ::std::result::Result<CrvIn, ::serde::de::ContentError> {
            const __FIELDS: &[&str] = &["smc"];
            let mut smc = None;
            for __entry in ::serde::de::fields(__content, "struct variant CrvIn::File", __FIELDS)? {
                let (__key, __value) = __entry?;
                match __key.as_str() {
                    "smc" => ::serde::de::set(&mut smc, "smc", __value)?,
                    _ => {}
                }
            }
            Ok(CrvIn::File {
                smc: ::serde::de::required(smc, "smc")?,
            })
        }
        if let Ok(__value) = __file(__content.clone()) {
            return Ok(__value);
        }
        fn __inline(__content: ::serde::de::Content) -> ::std::result::Result<CrvIn, ::serde::de::ContentError> {
            Ok(CrvIn::Inline(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __inline(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("CrvIn"))
    }
}

/// A curve bounded surface.
#[derive(Debug, Clone)]
struct CbsIn {
    oob: bool,
    form: u8,
    srf: SrfIn,
    implicit: bool,
    c3d: Vec<CrvIn>,
    cuv: Vec<CrvIn>,
}

impl ::serde::Serialize for CbsIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CbsIn", 6)?;
        __state.serialize_field("oob", &self.oob)?;
        __state.serialize_field("form", &self.form)?;
        __state.serialize_field("srf", &self.srf)?;
        __state.serialize_field("implicit", &self.implicit)?;
        __state.serialize_field("c3d", &self.c3d)?;
        __state.serialize_field("cuv", &self.cuv)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CbsIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["oob", "form", "srf", "implicit", "c3d", "cuv"];
        let mut oob = None;
        let mut form = None;
        let mut srf = None;
        let mut implicit = None;
        let mut c3d = None;
        let mut cuv = None;
        for __entry in ::serde::de::fields(__content, "struct CbsIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "oob" => ::serde::de::set(&mut oob, "oob", __value)?,
                "form" => ::serde::de::set(&mut form, "form", __value)?,
                "srf" => ::serde::de::set(&mut srf, "srf", __value)?,
                "implicit" => ::serde::de::set(&mut implicit, "implicit", __value)?,
                "c3d" => ::serde::de::set(&mut c3d, "c3d", __value)?,
                "cuv" => ::serde::de::set(&mut cuv, "cuv", __value)?,
                _ => {}
            }
        }
        Ok(CbsIn {
            oob: oob.unwrap_or_default(),
            form: form.unwrap_or_else(default_form),
            srf: ::serde::de::required(srf, "srf")?,
            implicit: implicit.unwrap_or_default(),
            c3d: c3d.unwrap_or_default(),
            cuv: cuv.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["oob", "form", "srf", "implicit", "c3d", "cuv"]))
    }
}

fn default_form() -> u8 {
    BSplineSurfaceForm::Unspecified as u8
}

fn default_basis_type() -> i64 {
    B_SPLINE_SURFACE_TYPE
}

fn default_uv_header_type() -> i64 {
    B_SPLINE_CURVE_TYPE
}

fn default_version() -> u64 {
    30
}

#[derive(Debug, Clone)]
enum OpIn {
    State,
    Eval {
        uv: [f64; 2],
        hu: usize,
        hv: usize,
        u_left: bool,
        v_left: bool,
        upper: bool,
        nzt: bool,
    },
    EvalPt {
        uv: [f64; 2],
    },
    Queries {
        types: Vec<i64>,
    },
    Defaults {
        v: [f64; 3],
    },
    EqSelf,
    EqOther {
        other: CbsIn,
    },
    Normal {
        uv: [f64; 2],
        u_left: bool,
        v_left: bool,
    },
    Simple {
        uv: [f64; 2],
        hu: usize,
        hv: usize,
        u_left: bool,
        v_left: bool,
        upper: bool,
    },
    Singular {
        uv: [f64; 2],
        tol: f64,
    },
    Geometric {
        uv: [f64; 2],
        u_left: bool,
        v_left: bool,
    },
    NormalSection {
        uv: [f64; 2],
        u_left: bool,
        v_left: bool,
        dir: [f64; 3],
    },
    Step {
        uv: [f64; 2],
        hu: usize,
        hv: usize,
        u_left: bool,
        v_left: bool,
        upper: bool,
    },
    StepPt {
        uv: [f64; 2],
    },
    SetContext,
    /// Static: `SmSurface::ReadFromDB(SmCurveBoundedSurface_TYPE, ..)` of a record.
    ReadDb {
        version: u64,
        implicit: bool,
        basis_type: i64,
        srf: SrfIn,
        c3d: Vec<CrvIn>,
        uv_header_type: i64,
        cuv: Vec<CrvIn>,
    },
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::State => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"state")?;
                __state.end()
            }
            OpIn::Eval { uv, hu, hv, u_left, v_left, upper, nzt } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 8)?;
                __state.serialize_field("op", &"eval")?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("hu", hu)?;
                __state.serialize_field("hv", hv)?;
                __state.serialize_field("u_left", u_left)?;
                __state.serialize_field("v_left", v_left)?;
                __state.serialize_field("upper", upper)?;
                __state.serialize_field("nzt", nzt)?;
                __state.end()
            }
            OpIn::EvalPt { uv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"eval_pt")?;
                __state.serialize_field("uv", uv)?;
                __state.end()
            }
            OpIn::Queries { types } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"queries")?;
                __state.serialize_field("types", types)?;
                __state.end()
            }
            OpIn::Defaults { v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"defaults")?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            OpIn::EqSelf => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"eq_self")?;
                __state.end()
            }
            OpIn::EqOther { other } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"eq_other")?;
                __state.serialize_field("other", other)?;
                __state.end()
            }
            OpIn::Normal { uv, u_left, v_left } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"normal")?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("u_left", u_left)?;
                __state.serialize_field("v_left", v_left)?;
                __state.end()
            }
            OpIn::Simple { uv, hu, hv, u_left, v_left, upper } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 7)?;
                __state.serialize_field("op", &"simple")?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("hu", hu)?;
                __state.serialize_field("hv", hv)?;
                __state.serialize_field("u_left", u_left)?;
                __state.serialize_field("v_left", v_left)?;
                __state.serialize_field("upper", upper)?;
                __state.end()
            }
            OpIn::Singular { uv, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"singular")?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            OpIn::Geometric { uv, u_left, v_left } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"geometric")?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("u_left", u_left)?;
                __state.serialize_field("v_left", v_left)?;
                __state.end()
            }
            OpIn::NormalSection { uv, u_left, v_left, dir } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"normal_section")?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("u_left", u_left)?;
                __state.serialize_field("v_left", v_left)?;
                __state.serialize_field("dir", dir)?;
                __state.end()
            }
            OpIn::Step { uv, hu, hv, u_left, v_left, upper } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 7)?;
                __state.serialize_field("op", &"step")?;
                __state.serialize_field("uv", uv)?;
                __state.serialize_field("hu", hu)?;
                __state.serialize_field("hv", hv)?;
                __state.serialize_field("u_left", u_left)?;
                __state.serialize_field("v_left", v_left)?;
                __state.serialize_field("upper", upper)?;
                __state.end()
            }
            OpIn::StepPt { uv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"step_pt")?;
                __state.serialize_field("uv", uv)?;
                __state.end()
            }
            OpIn::SetContext => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"set_context")?;
                __state.end()
            }
            OpIn::ReadDb { version, implicit, basis_type, srf, c3d, uv_header_type, cuv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 8)?;
                __state.serialize_field("op", &"read_db")?;
                __state.serialize_field("version", version)?;
                __state.serialize_field("implicit", implicit)?;
                __state.serialize_field("basis_type", basis_type)?;
                __state.serialize_field("srf", srf)?;
                __state.serialize_field("c3d", c3d)?;
                __state.serialize_field("uv_header_type", uv_header_type)?;
                __state.serialize_field("cuv", cuv)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["state", "eval", "eval_pt", "queries", "defaults", "eq_self", "eq_other", "normal", "simple", "singular", "geometric", "normal_section", "step", "step_pt", "set_context", "read_db"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "state" => Ok(OpIn::State),
            "eval" => {
                const __FIELDS: &[&str] = &["uv", "hu", "hv", "u_left", "v_left", "upper", "nzt"];
                let mut uv = None;
                let mut hu = None;
                let mut hv = None;
                let mut u_left = None;
                let mut v_left = None;
                let mut upper = None;
                let mut nzt = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Eval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "hu" => ::serde::de::set(&mut hu, "hu", __value)?,
                        "hv" => ::serde::de::set(&mut hv, "hv", __value)?,
                        "u_left" => ::serde::de::set(&mut u_left, "u_left", __value)?,
                        "v_left" => ::serde::de::set(&mut v_left, "v_left", __value)?,
                        "upper" => ::serde::de::set(&mut upper, "upper", __value)?,
                        "nzt" => ::serde::de::set(&mut nzt, "nzt", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Eval {
                    uv: ::serde::de::required(uv, "uv")?,
                    hu: ::serde::de::required(hu, "hu")?,
                    hv: ::serde::de::required(hv, "hv")?,
                    u_left: u_left.unwrap_or_default(),
                    v_left: v_left.unwrap_or_default(),
                    upper: upper.unwrap_or_default(),
                    nzt: nzt.unwrap_or_else(yes),
                })
            }
            "eval_pt" => {
                const __FIELDS: &[&str] = &["uv"];
                let mut uv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EvalPt", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EvalPt {
                    uv: ::serde::de::required(uv, "uv")?,
                })
            }
            "queries" => {
                const __FIELDS: &[&str] = &["types"];
                let mut types = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Queries", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "types" => ::serde::de::set(&mut types, "types", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Queries {
                    types: ::serde::de::required(types, "types")?,
                })
            }
            "defaults" => {
                const __FIELDS: &[&str] = &["v"];
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Defaults", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Defaults {
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "eq_self" => Ok(OpIn::EqSelf),
            "eq_other" => {
                const __FIELDS: &[&str] = &["other"];
                let mut other = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EqOther", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EqOther {
                    other: ::serde::de::required(other, "other")?,
                })
            }
            "normal" => {
                const __FIELDS: &[&str] = &["uv", "u_left", "v_left"];
                let mut uv = None;
                let mut u_left = None;
                let mut v_left = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Normal", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "u_left" => ::serde::de::set(&mut u_left, "u_left", __value)?,
                        "v_left" => ::serde::de::set(&mut v_left, "v_left", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Normal {
                    uv: ::serde::de::required(uv, "uv")?,
                    u_left: u_left.unwrap_or_default(),
                    v_left: v_left.unwrap_or_default(),
                })
            }
            "simple" => {
                const __FIELDS: &[&str] = &["uv", "hu", "hv", "u_left", "v_left", "upper"];
                let mut uv = None;
                let mut hu = None;
                let mut hv = None;
                let mut u_left = None;
                let mut v_left = None;
                let mut upper = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Simple", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "hu" => ::serde::de::set(&mut hu, "hu", __value)?,
                        "hv" => ::serde::de::set(&mut hv, "hv", __value)?,
                        "u_left" => ::serde::de::set(&mut u_left, "u_left", __value)?,
                        "v_left" => ::serde::de::set(&mut v_left, "v_left", __value)?,
                        "upper" => ::serde::de::set(&mut upper, "upper", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Simple {
                    uv: ::serde::de::required(uv, "uv")?,
                    hu: ::serde::de::required(hu, "hu")?,
                    hv: ::serde::de::required(hv, "hv")?,
                    u_left: u_left.unwrap_or_default(),
                    v_left: v_left.unwrap_or_default(),
                    upper: upper.unwrap_or_default(),
                })
            }
            "singular" => {
                const __FIELDS: &[&str] = &["uv", "tol"];
                let mut uv = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Singular", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Singular {
                    uv: ::serde::de::required(uv, "uv")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "geometric" => {
                const __FIELDS: &[&str] = &["uv", "u_left", "v_left"];
                let mut uv = None;
                let mut u_left = None;
                let mut v_left = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Geometric", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "u_left" => ::serde::de::set(&mut u_left, "u_left", __value)?,
                        "v_left" => ::serde::de::set(&mut v_left, "v_left", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Geometric {
                    uv: ::serde::de::required(uv, "uv")?,
                    u_left: u_left.unwrap_or_default(),
                    v_left: v_left.unwrap_or_default(),
                })
            }
            "normal_section" => {
                const __FIELDS: &[&str] = &["uv", "u_left", "v_left", "dir"];
                let mut uv = None;
                let mut u_left = None;
                let mut v_left = None;
                let mut dir = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::NormalSection", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "u_left" => ::serde::de::set(&mut u_left, "u_left", __value)?,
                        "v_left" => ::serde::de::set(&mut v_left, "v_left", __value)?,
                        "dir" => ::serde::de::set(&mut dir, "dir", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::NormalSection {
                    uv: ::serde::de::required(uv, "uv")?,
                    u_left: u_left.unwrap_or_default(),
                    v_left: v_left.unwrap_or_default(),
                    dir: ::serde::de::required(dir, "dir")?,
                })
            }
            "step" => {
                const __FIELDS: &[&str] = &["uv", "hu", "hv", "u_left", "v_left", "upper"];
                let mut uv = None;
                let mut hu = None;
                let mut hv = None;
                let mut u_left = None;
                let mut v_left = None;
                let mut upper = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Step", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        "hu" => ::serde::de::set(&mut hu, "hu", __value)?,
                        "hv" => ::serde::de::set(&mut hv, "hv", __value)?,
                        "u_left" => ::serde::de::set(&mut u_left, "u_left", __value)?,
                        "v_left" => ::serde::de::set(&mut v_left, "v_left", __value)?,
                        "upper" => ::serde::de::set(&mut upper, "upper", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Step {
                    uv: ::serde::de::required(uv, "uv")?,
                    hu: ::serde::de::required(hu, "hu")?,
                    hv: ::serde::de::required(hv, "hv")?,
                    u_left: u_left.unwrap_or_default(),
                    v_left: v_left.unwrap_or_default(),
                    upper: upper.unwrap_or_default(),
                })
            }
            "step_pt" => {
                const __FIELDS: &[&str] = &["uv"];
                let mut uv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::StepPt", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::StepPt {
                    uv: ::serde::de::required(uv, "uv")?,
                })
            }
            "set_context" => Ok(OpIn::SetContext),
            "read_db" => {
                const __FIELDS: &[&str] = &["version", "implicit", "basis_type", "srf", "c3d", "uv_header_type", "cuv"];
                let mut version = None;
                let mut implicit = None;
                let mut basis_type = None;
                let mut srf = None;
                let mut c3d = None;
                let mut uv_header_type = None;
                let mut cuv = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::ReadDb", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "version" => ::serde::de::set(&mut version, "version", __value)?,
                        "implicit" => ::serde::de::set(&mut implicit, "implicit", __value)?,
                        "basis_type" => ::serde::de::set(&mut basis_type, "basis_type", __value)?,
                        "srf" => ::serde::de::set(&mut srf, "srf", __value)?,
                        "c3d" => ::serde::de::set(&mut c3d, "c3d", __value)?,
                        "uv_header_type" => ::serde::de::set(&mut uv_header_type, "uv_header_type", __value)?,
                        "cuv" => ::serde::de::set(&mut cuv, "cuv", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::ReadDb {
                    version: version.unwrap_or_else(default_version),
                    implicit: implicit.unwrap_or_default(),
                    basis_type: basis_type.unwrap_or_else(default_basis_type),
                    srf: ::serde::de::required(srf, "srf")?,
                    c3d: c3d.unwrap_or_default(),
                    uv_header_type: uv_header_type.unwrap_or_else(default_uv_header_type),
                    cuv: cuv.unwrap_or_default(),
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn yes() -> bool {
    true
}

#[derive(Debug, Clone)]
struct Inputs {
    this: Option<CbsIn>,
    op: OpIn,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeMap as _;
        let mut __state = __serializer.serialize_map(None)?;
        if !Option::is_none(&self.this) {
            __state.serialize_entry(&"this", &self.this)?;
        }
        {
            ::serde::Serialize::serialize(&self.op, ::serde::__private::FlatSerializer(&mut __state))?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["this"];
        let mut this = None;
        let mut __rest: Vec<(String, ::serde::de::Content)> = Vec::new();
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "this" => ::serde::de::set(&mut this, "this", __value)?,
                _ => __rest.push((__key, __value.held())),
            }
        }
        let op = ::serde::Deserialize::from_flat(&mut __rest).map_err(::serde::de::ContentError::buffered)?;
        Ok(Inputs {
            this: this.unwrap_or_default(),
            op,
        })
    }
}

// ---- file readers -------------------------------------------------------------------

/// Reads an upstream `.sms` text file: `n m`, `p q`, rational flag, `(n+1)(m+1)`
/// points (`x y z`, or `wx wy wz w` when rational, v index fastest), `n+p+2` u knots,
/// `m+q+2` v knots.
fn read_sms(path: &str) -> Result<InlineSrf, HarnessError> {
    let text = std::fs::read_to_string(path).map_err(|e| harness(format!("{path}: {e}")))?;
    let s = fixtures::parse_sms(&text, path)?;
    Ok(InlineSrf {
        net: s.net,
        p: s.p,
        q: s.q,
        u: s.u,
        v: s.v,
    })
}

/// Reads an upstream `.smc` text file (an `SmBSplineCurve::WriteToDB` record, version <=
/// 32): `n`, `p`, rational flag, dimension, `n+1` points (`x y [z] [w]`), `n+p+2` knots.
fn read_smc(path: &str) -> Result<InlineCrv, HarnessError> {
    let text = std::fs::read_to_string(path).map_err(|e| harness(format!("{path}: {e}")))?;
    let c = fixtures::parse_smc(&text, path)?;
    Ok(InlineCrv {
        dim: c.dim,
        cpts: c.cpts,
        p: c.p,
        u: c.u,
    })
}

fn srf(s: &SrfIn) -> Result<InlineSrf, HarnessError> {
    match s {
        SrfIn::File { sms } => read_sms(sms),
        SrfIn::Inline(i) => Ok(i.clone()),
    }
}

fn crv(c: &CrvIn) -> Result<InlineCrv, HarnessError> {
    match c {
        CrvIn::File { smc } => read_smc(smc),
        CrvIn::Inline(i) => Ok(i.clone()),
    }
}

fn flag(b: bool) -> f64 {
    f64::from(u8::from(b))
}

fn record_of(op: &OpIn) -> Result<CbsRecord, HarnessError> {
    let OpIn::ReadDb {
        implicit,
        basis_type,
        srf: s,
        c3d,
        uv_header_type,
        cuv,
        ..
    } = op
    else {
        return Err(harness("not a read op"));
    };
    let s = srf(s)?;
    let rc = |c: &CrvIn| -> Result<RecordCurve, HarnessError> {
        let c = crv(c)?;
        Ok(RecordCurve {
            dim: c.dim,
            p: c.p,
            cpts: c.cpts,
            knots: c.u,
        })
    };
    Ok(CbsRecord {
        implicit: *implicit,
        basis_type: *basis_type,
        basis: RecordSurface {
            pq: (s.p, s.q),
            net: s.net,
            u: s.u,
            v: s.v,
        },
        curves_3d: c3d.iter().map(rc).collect::<Result<_, _>>()?,
        uv_header_type: *uv_header_type,
        curves_uv: cuv.iter().map(rc).collect::<Result<_, _>>()?,
    })
}

// ---- the read_db record -------------------------------------------------------------

/// An inline B-spline record for [`cbs_record`]: control points `[x, y, z, w]` (`w` =
/// `NL_NOW` when non-rational) and knots.
#[derive(Debug, Clone, PartialEq)]
struct RecordCurve {
    /// Dimension (2 or 3): the header's and the record's.
    dim: u64,
    /// Degree.
    p: usize,
    /// Control points as stored.
    cpts: Vec<[f64; 4]>,
    /// Knots.
    knots: Vec<f64>,
}

/// An inline B-spline surface record for [`cbs_record`].
#[derive(Debug, Clone, PartialEq)]
struct RecordSurface {
    /// Degrees `(p, q)`.
    pq: (usize, usize),
    /// Control net as stored, rows in u.
    net: Vec<Vec<[f64; 4]>>,
    /// u knots.
    u: Vec<f64>,
    /// v knots.
    v: Vec<f64>,
}

/// What [`cbs_record`] writes: an `SmCurveBoundedSurface::WriteToDB` ASCII record (stream
/// version <= 32 layout of the B-spline records).
#[derive(Debug, Clone, PartialEq)]
struct CbsRecord {
    /// The implicit-outer flag written.
    implicit: bool,
    /// The basis surface's type header: `SmBSplineSurface_TYPE` or a type that is not a
    /// surface (upstream fails without reading on).
    basis_type: i64,
    /// The basis surface record.
    basis: RecordSurface,
    /// The 3D boundaries (written with `SmBSplineCurve_TYPE` headers).
    curves_3d: Vec<RecordCurve>,
    /// The type written in the UV boundaries' headers (upstream reads them with the
    /// last 3D type whatever this says).
    uv_header_type: i64,
    /// The UV boundaries.
    curves_uv: Vec<RecordCurve>,
}

fn rational(pts: &[[f64; 4]]) -> bool {
    pts.first().is_some_and(|p| p[3] != NOW)
}

fn push_point(t: &mut String, p: &[f64; 4], dim: u64, rat: bool) {
    let k = if dim == 2 { 2 } else { 3 };
    let mut first = true;
    for c in p
        .iter()
        .take(k)
        .chain(p.iter().skip(3).take(usize::from(rat)))
    {
        if !first {
            t.push(' ');
        }
        first = false;
        t.push_str(&c.to_string());
    }
    t.push('\n');
}

fn push_curve(t: &mut String, ty: i64, c: &RecordCurve) {
    let rat = rational(&c.cpts);
    let _ = write!(t, "Object Type {ty}\nCurve Dim {}\n", c.dim);
    let _ = write!(
        t,
        "{}\n{}\n{}\n{}\n",
        c.cpts.len().saturating_sub(1),
        c.p,
        u8::from(rat),
        c.dim
    );
    for p in &c.cpts {
        push_point(t, p, c.dim, rat);
    }
    for k in &c.knots {
        let _ = writeln!(t, "{k}");
    }
}

/// The ASCII record of `r`, laid out as `SmCurveBoundedSurface::WriteToDB` and the
/// B-spline writers do (version <= 32).
fn cbs_record(r: &CbsRecord) -> String {
    let mut t = String::new();
    let _ = writeln!(
        t,
        "{} SmCurveBoundedSurface Number of 3D Boundaries ",
        r.curves_3d.len()
    );
    let _ = writeln!(
        t,
        "{} SmCurveBoundedSurface Number of UV Boundaries ",
        r.curves_uv.len()
    );
    let _ = writeln!(
        t,
        "{} SmCurveBoundedSurface Implicit Outer Flag ",
        u8::from(r.implicit)
    );
    t.push_str(" SmCurveBoundedSurface->BasisSurface \n");
    let _ = writeln!(t, "Object Type {}", r.basis_type);
    let s = &r.basis;
    let n = s.net.len().saturating_sub(1);
    let m = s.net.first().map_or(0, Vec::len).saturating_sub(1);
    let rat = s.net.first().is_some_and(|row| rational(row));
    let _ = write!(t, "{n} {m}\n{} {}\n{}\n", s.pq.0, s.pq.1, u8::from(rat));
    for row in &s.net {
        for p in row {
            push_point(&mut t, p, 3, rat);
        }
    }
    for k in s.u.iter().chain(&s.v) {
        let _ = writeln!(t, "{k}");
    }
    for c in &r.curves_3d {
        push_curve(&mut t, B_SPLINE_CURVE_TYPE, c);
    }
    for c in &r.curves_uv {
        push_curve(&mut t, r.uv_header_type, c);
    }
    t
}

fn to_output(flat: &[f64]) -> Output {
    let (status, rest) = flat
        .split_first()
        .map_or((f64::NAN, &[][..]), |(s, r)| (*s, r));
    Output::new()
        .values("status", vec![status])
        .values("out", rest.to_vec())
}

// ---- Rust side ----------------------------------------------------------------------

fn surface_of(s: &InlineSrf) -> Result<NlSurface, HarnessError> {
    let net = s
        .net
        .iter()
        .map(|r| {
            r.iter()
                .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
                .collect()
        })
        .collect();
    NlSurface::new(net, s.p, s.q, s.u.clone(), s.v.clone())
        .map_err(|e| harness(format!("surface input: {e}")))
}

fn curve_of(c: &CrvIn) -> Result<SmCurve, HarnessError> {
    let c = crv(c)?;
    let pw = c
        .cpts
        .iter()
        .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
        .collect();
    let cur = Curve::new(pw, c.p, c.u.clone()).map_err(|e| harness(format!("curve input: {e}")))?;
    Ok(SmCurve::from(BSplineCurve::from_nurb(cur, c.dim, false)))
}

fn cbs_of(b: &CbsIn) -> Result<Surface, HarnessError> {
    let mut s = BSplineSurface::from_nurb(surface_of(&srf(&b.srf)?)?, false);
    *s.out_of_bounds_enabled_mut() = b.oob;
    let form = BSplineSurfaceForm::from_code(u64::from(b.form))
        .ok_or_else(|| harness(format!("bad form {}", b.form)))?;
    s.set_b_spline_surface_form(form);
    let c3d = b.c3d.iter().map(curve_of).collect::<Result<_, _>>()?;
    let cuv = b.cuv.iter().map(curve_of).collect::<Result<_, _>>()?;
    Ok(Surface::from(CurveBoundedSurface::new(
        Surface::from(s),
        c3d,
        cuv,
        b.implicit,
    ).map_err(|e| HarnessError::new(e.to_string()))?))
}

fn p2(p: [f64; 2]) -> Point2 {
    Point2::new(p[0], p[1])
}

fn side(left: bool) -> Side {
    if left {
        Side::Left
    } else {
        Side::Right
    }
}

/// The `SmStatus` of a Rust error; `-1` for one upstream cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        e if solidcore::error::upstream_status(e).is_some() => {
            f64::from(solidcore::error::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

fn push3(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn push_dom(o: &mut Vec<f64>, d: &Extent2d) {
    o.extend([d.min().x, d.min().y, d.max().x, d.max().y]);
}

fn push_str(o: &mut Vec<f64>, s: &str) {
    o.push(s.len() as f64);
    o.extend(s.bytes().map(f64::from));
}

fn dump_bss(o: &mut Vec<f64>, s: &Surface) {
    let SurfaceKind::BSpline(s) = s.kind() else {
        o.push(0.0);
        return;
    };
    o.extend([
        1.0,
        flag(s.gw_nurb().is_some()),
        flag(s.is_out_of_bounds_enabled()),
        flag(s.is_nurb_borrowed()),
        f64::from(s.knot_type() as i32),
        f64::from(s.form() as i32),
    ]);
    if let Some(sur) = s.gw_nurb() {
        let ix = sur.indices();
        o.extend([ix.n, ix.m, ix.p, ix.q, ix.r, ix.s].map(|x| x as f64));
        for row in sur.rows() {
            for p in row {
                o.extend([p.x, p.y, p.z, p.w]);
            }
        }
        o.extend_from_slice(sur.u_knots());
        o.extend_from_slice(sur.v_knots());
    }
}

/// `put_curve`: type, dimension, interval, five points, then the B-spline data.
fn dump_curve(k: &Kernel, o: &mut Vec<f64>, c: &SmCurve) {
    o.push(c.type_code() as f64);
    o.push(c.dim() as f64);
    let ivl = c.natural_interval();
    let (a, b) = (ivl.min(), ivl.max());
    o.extend([a, b]);
    for i in 0..=4 {
        let t = a + (b - a) * (f64::from(i) / 4.0);
        match c.evaluate_point(k, t) {
            Ok(p) => {
                o.push(0.0);
                push3(o, p);
            }
            Err(e) => {
                o.push(status(&e));
                o.extend([0.0; 3]);
            }
        }
    }
    let CurveKind::BSpline(bc) = c.kind() else {
        return;
    };
    o.push(flag(bc.gw_nurb().is_some()));
    if let Some(cur) = bc.gw_nurb() {
        o.extend([cur.n() as f64, cur.degree() as f64, cur.m() as f64]);
        for p in cur.cpts() {
            o.extend([p.x, p.y, p.z, p.w]);
        }
        o.extend_from_slice(cur.knots());
    }
}

/// `put_state`: the type, then for a curve bounded surface its members.
fn dump_state(k: &Kernel, o: &mut Vec<f64>, s: &Surface) {
    o.push(s.type_code() as f64);
    let SurfaceKind::CurveBounded(c) = s.kind() else {
        return;
    };
    o.push(flag(c.implicit_outer()));
    dump_bss(o, c.basis());
    for cs in [c.boundaries_3d(), c.boundaries_uv()] {
        o.push(cs.len() as f64);
        for x in cs {
            dump_curve(k, o, x);
        }
    }
}

/// The outcome of a Rust op: the record, or an operation error (its status is the
/// record unless it is unported).
type Run = Result<Vec<f64>, SolidError>;

/// Runs a fallible op whose record on failure is only its status.
fn record(f: impl FnOnce(&mut Vec<f64>) -> solidcore::Result<()>) -> Run {
    let mut o = vec![0.0];
    f(&mut o)?;
    Ok(o)
}

fn push_matrix(
    o: &mut Vec<f64>,
    d: &[Vec<Vec3>],
    hu: usize,
    hv: usize,
    upper: bool,
) -> solidcore::Result<()> {
    for i in 0..=hu {
        for j in 0..=hv {
            if !upper || i + j <= hu {
                let v = d
                    .get(i)
                    .and_then(|r| r.get(j))
                    .copied()
                    .ok_or_else(|| SolidError::sm_err("difftest: short matrix"))?;
                push3(o, v);
            }
        }
    }
    Ok(())
}

/// The status of a call that only reports one (unported errors propagate).
fn st<T>(r: solidcore::Result<T>) -> solidcore::Result<f64> {
    match r {
        Ok(_) => Ok(0.0),
        Err(e) if e.is_unported() => Err(e),
        Err(e) => Ok(status(&e)),
    }
}

fn the_cbs(s: &Surface) -> solidcore::Result<&CurveBoundedSurface> {
    match s.kind() {
        SurfaceKind::CurveBounded(c) => Ok(c),
        SurfaceKind::BSpline(_)
        | SurfaceKind::ProceduralBlend(_)
        | SurfaceKind::BallPatch(_)
        | SurfaceKind::Plane(_)
        | SurfaceKind::Cone(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => {
            Err(SolidError::sm_err("difftest: not a curve bounded surface"))
        }
    }
}

fn rust_surface_op(k: &Kernel, op: &OpIn, this: &CbsIn) -> Result<Run, HarnessError> {
    let mut s = cbs_of(this)?;
    let run = match op {
        OpIn::State => record(|o| {
            dump_state(k, o, &s);
            Ok(())
        }),
        OpIn::Eval {
            uv,
            hu,
            hv,
            u_left,
            v_left,
            upper,
            nzt,
        } => record(|o| {
            let flags = EvaluateFlags {
                u_side: side(*u_left),
                v_side: side(*v_left),
                only_upper_half: *upper,
                non_zero_tangents: *nzt,
            };
            let d = s.evaluate(k, p2(*uv), *hu, *hv, flags)?;
            push_matrix(o, &d, *hu, *hv, *upper)
        }),
        OpIn::EvalPt { uv } => record(|o| {
            push3(o, s.evaluate_point(k, p2(*uv))?);
            Ok(())
        }),
        OpIn::Queries { types } => record(|o| {
            push_dom(o, &s.natural_uv_domain_with_nurb(k)?);
            push_dom(o, &s.step_uv_domain());
            o.push(s.degree(SurfParamType::U) as f64);
            o.push(s.degree(SurfParamType::V) as f64);
            o.push(s.number_control_points(k, SurfParamType::U) as f64);
            o.push(s.number_control_points(k, SurfParamType::V) as f64);
            o.push(flag(s.is_bilinear(k)));
            o.push(s.type_code() as f64);
            for &t in types {
                o.push(flag(s.is_kind_of(t)?));
            }
            push_str(o, s.type_string());
            push_str(o, s.class_string());
            Ok(())
        }),
        OpIn::Defaults { v } => {
            let v = Vec3::new(v[0], v[1], v[2]);
            let mut o = vec![0.0];
            let r = (|| -> solidcore::Result<()> {
                o.push(st(s.knots(SurfParamType::U, None))?);
                o.push(flag(s.is_parallel_to_vector(k, v)?));
                push_dom(&mut o, &s.max_analytic_domain(k)?);
                o.push(st(s.copy(k))?);
                o.push(st(s.copy_and_add_analytics(k))?);
                o.push(st(s.split_at(k, 0.5, SurfParamType::U))?);
                o.push(st(s.reverse(&Kernel::default(), SurfParamType::U))?);
                o.push(st(s.swap_uv(&Kernel::default()))?);
                dump_state(k, &mut o, &s);
                Ok(())
            })();
            r.map(|()| o)
        }
        OpIn::EqSelf => record(|o| {
            o.push(flag(the_cbs(&s)?.approx_eq(k, &s)?));
            Ok(())
        }),
        OpIn::EqOther { other } => {
            let other = cbs_of(other)?;
            record(|o| {
                o.push(flag(the_cbs(&s)?.approx_eq(k, &other)?));
                Ok(())
            })
        }
        OpIn::Normal { uv, u_left, v_left } => record(|o| {
            push3(
                o,
                the_cbs(&s)?.evaluate_normal(k, p2(*uv), side(*u_left), side(*v_left))?,
            );
            Ok(())
        }),
        OpIn::Simple {
            uv,
            hu,
            hv,
            u_left,
            v_left,
            upper,
        } => record(|o| {
            let d = the_cbs(&s)?.evaluate_simple(
                k, p2(*uv),
                *hu,
                *hv,
                side(*u_left),
                side(*v_left),
                *upper,
            )?;
            push_matrix(o, &d, *hu, *hv, *upper)
        }),
        OpIn::Step {
            uv,
            hu,
            hv,
            u_left,
            v_left,
            upper,
        } => record(|o| {
            let d = the_cbs(&s)?.evaluate_step(
                k, p2(*uv),
                *hu,
                *hv,
                side(*u_left),
                side(*v_left),
                *upper,
            )?;
            push_matrix(o, &d, *hu, *hv, *upper)
        }),
        OpIn::Singular { uv, tol } => record(|o| {
            push3(
                o,
                the_cbs(&s)?.evaluate_normal_at_singularity(&Kernel::default(), p2(*uv), *tol)?,
            );
            Ok(())
        }),
        OpIn::Geometric { uv, u_left, v_left } => record(|o| {
            let g = the_cbs(&s)?.evaluate_geometric(k, p2(*uv), side(*u_left), side(*v_left))?;
            o.extend([
                g.gaussian_curvature,
                g.normal_curvature,
                g.principle_curvature1,
                g.principle_curvature2,
            ]);
            push3(o, g.efg_of_first_fund_form);
            push3(o, g.lmn_of_second_fund_form);
            push3(o, g.principle_curvature_vector1);
            push3(o, g.principle_curvature_vector2);
            Ok(())
        }),
        OpIn::NormalSection {
            uv,
            u_left,
            v_left,
            dir,
        } => record(|o| {
            let n = the_cbs(&s)?.evaluate_normal_section(
                k, p2(*uv),
                side(*u_left),
                side(*v_left),
                Vec3::new(dir[0], dir[1], dir[2]),
            )?;
            push3(o, n.tangent_plane_direction);
            o.push(n.curvature);
            push3(o, n.normal);
            Ok(())
        }),
        OpIn::StepPt { uv } => record(|o| {
            push3(o, the_cbs(&s)?.evaluate_step_point(k, p2(*uv))?);
            Ok(())
        }),
        OpIn::SetContext => record(|o| {
            the_cbs(&s)?.set_context();
            dump_state(k, o, &s);
            Ok(())
        }),
        OpIn::ReadDb { .. } => return Err(harness("read_db is static")),
    };
    Ok(run)
}

fn rust_read(op: &OpIn) -> Result<Run, HarnessError> {
    let OpIn::ReadDb { version, .. } = op else {
        return Err(harness("not a read op"));
    };
    let text = cbs_record(&record_of(op)?);
    let mut db = DatabaseReader::new();
    db.open_for_read(text.into_bytes(), FileType::Ascii);
    let k = Kernel::default();
    Ok(record(|o| {
        let s = Surface::read_from_db(&k, cbs::TYPE, &mut db, *version)?;
        dump_state(&k, o, &s);
        Ok(())
    }))
}

fn rust(k: &Kernel, i: &Inputs) -> Result<Output, HarnessError> {
    let run = match (&i.op, &i.this) {
        (OpIn::ReadDb { .. }, _) => rust_read(&i.op)?,
        (op, Some(t)) => rust_surface_op(k, op, t)?,
        (_, None) => return Err(harness("surface op without this")),
    };
    Ok(match run {
        Ok(o) => to_output(&o),
        Err(e) => Output::unported(&e).unwrap_or_else(|| to_output(&[status(&e)])),
    })
}

// ---- input contract -----------------------------------------------------------------

/// The size bounds of the basis and the boundaries.
const LIMITS: Limits = Limits {
    max_index: 32,
    max_degree: 7,
    max_coord: 1e6,
};
/// The most boundaries of each kind.
const MAX_CURVES: usize = 6;

fn fin(v: f64) -> bool {
    contract::finite(v, LIMITS.max_coord)
}

/// The domain of a [`contract::surface_block`] basis.
fn basis(s: &InlineSrf) -> Option<[f64; 4]> {
    contract::surface_block(&s.net, s.p, s.q, &s.u, &s.v, &LIMITS).map(|b| b.dom)
}

/// Whether a boundary is a [`contract::curve_block`].
fn boundary(c: &CrvIn) -> bool {
    crv(c).is_ok_and(|c| contract::curve_block(c.dim, &c.cpts, c.p, &c.u, &LIMITS))
}

fn boundaries(cs: &[CrvIn]) -> bool {
    cs.len() <= MAX_CURVES && cs.iter().all(boundary)
}

/// The basis domain of a curve bounded surface that keeps the contract: a form up to 11,
/// a [`basis`] and [`boundaries`].
fn surface_block(b: &CbsIn) -> Option<[f64; 4]> {
    let dom = basis(&srf(&b.srf).ok()?)?;
    (b.form <= 11 && boundaries(&b.c3d) && boundaries(&b.cuv)).then_some(dom)
}

/// Whether `uv` is finite and inside `dom`.
fn uv_in(uv: [f64; 2], dom: [f64; 4]) -> bool {
    let [u, v] = uv;
    fin(u) && fin(v) && (dom[0]..=dom[2]).contains(&u) && (dom[1]..=dom[3]).contains(&v)
}

/// Derivative orders up to 4, equal when `upper`.
fn orders(hu: usize, hv: usize, upper: bool) -> bool {
    hu <= 4 && hv <= 4 && (!upper || hu == hv)
}

/// Whether a case keeps the input contract ported from the reference's wrapper: a
/// [`surface_block`] and the op's parameters (points inside the basis domain, bounded
/// orders and type lists, a positive tolerance, a non-zero direction, `eq_other` only for
/// at least as many UV as 3D boundaries), or a `read_db` record of a B-spline basis (or a
/// type that is not a surface), [`boundaries`], a UV header type in `[1, 2^20]` and a
/// version up to 32.
fn keeps_contract(i: &Inputs) -> bool {
    if let OpIn::ReadDb {
        version,
        basis_type,
        srf: s,
        c3d,
        uv_header_type,
        cuv,
        ..
    } = &i.op
    {
        return !((15000..=15500).contains(basis_type) && *basis_type != B_SPLINE_SURFACE_TYPE)
            && srf(s).ok().as_ref().and_then(basis).is_some()
            && boundaries(c3d)
            && boundaries(cuv)
            && (1..=1 << 20).contains(uv_header_type)
            && *version <= 32;
    }
    let Some(this) = &i.this else {
        return false;
    };
    let Some(dom) = surface_block(this) else {
        return false;
    };
    match &i.op {
        OpIn::State | OpIn::EqSelf | OpIn::SetContext => true,
        OpIn::Eval {
            uv, hu, hv, upper, ..
        }
        | OpIn::Simple {
            uv, hu, hv, upper, ..
        }
        | OpIn::Step {
            uv, hu, hv, upper, ..
        } => uv_in(*uv, dom) && orders(*hu, *hv, *upper),
        OpIn::EvalPt { uv }
        | OpIn::StepPt { uv }
        | OpIn::Normal { uv, .. }
        | OpIn::Geometric { uv, .. } => uv_in(*uv, dom),
        OpIn::Queries { types } => {
            types.len() <= 16 && types.iter().all(|t| (0..=1 << 20).contains(t))
        }
        OpIn::Defaults { v } => contract::vec3(v, LIMITS.max_coord),
        OpIn::EqOther { other } => {
            this.c3d.len() <= this.cuv.len() && surface_block(other).is_some()
        }
        OpIn::Singular { uv, tol } => uv_in(*uv, dom) && fin(*tol) && *tol > 0.0,
        OpIn::NormalSection { uv, dir, .. } => {
            uv_in(*uv, dom) && contract::vec3(dir, LIMITS.max_coord) && contract::len_sq(*dir) >= 1e-12
        }
        OpIn::ReadDb { .. } => false,
    }
}

// ---- generated cases ----------------------------------------------------------------

fn gen_knots(rng: &mut Rng, p: usize, n: usize) -> Vec<f64> {
    let interior = n - p;
    let mut inner: Vec<f64> = (0..interior).map(|_| rng.uniform(0.05, 0.95)).collect();
    if rng.chance(0.2) && interior >= 2 {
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

fn gen_srf(rng: &mut Rng) -> InlineSrf {
    let p = 1 + rng.below(3) as usize;
    let q = 1 + rng.below(3) as usize;
    let n = p + rng.below(3) as usize;
    let m = q + rng.below(3) as usize;
    let amp = rng.uniform(0.0, 1.0);
    let rational = rng.chance(0.2);
    let net = (0..=n)
        .map(|i| {
            (0..=m)
                .map(|j| {
                    let x = i as f64 + rng.uniform(-0.2, 0.2);
                    let y = j as f64 + rng.uniform(-0.2, 0.2);
                    let z = amp * rng.uniform(-1.0, 1.0);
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
    InlineSrf {
        net,
        p,
        q,
        u: gen_knots(rng, p, n),
        v: gen_knots(rng, q, m),
    }
}

fn gen_curve(rng: &mut Rng, dim: u64) -> CrvIn {
    let p = 1 + rng.below(3) as usize;
    let n = p + rng.below(4) as usize;
    let rational = rng.chance(0.15);
    let cpts = (0..=n)
        .map(|i| {
            let x = i as f64 + rng.uniform(-0.3, 0.3);
            let y = rng.uniform(-1.0, 1.0);
            let z = if dim == 2 {
                0.0
            } else {
                rng.uniform(-1.0, 1.0)
            };
            if rational {
                let w = rng.uniform(0.5, 2.0);
                [x * w, y * w, z * w, w]
            } else {
                [x, y, z, NOW]
            }
        })
        .collect();
    CrvIn::Inline(InlineCrv {
        dim,
        cpts,
        p,
        u: gen_knots(rng, p, n),
    })
}

fn gen_curves(rng: &mut Rng, dim: u64) -> Vec<CrvIn> {
    let k = rng.below(4) as usize;
    (0..k).map(|_| gen_curve(rng, dim)).collect()
}

fn gen_cbs(rng: &mut Rng) -> CbsIn {
    CbsIn {
        oob: rng.chance(0.1),
        form: if rng.chance(0.85) {
            11
        } else {
            rng.below(10) as u8
        },
        srf: SrfIn::Inline(gen_srf(rng)),
        implicit: rng.chance(0.5),
        c3d: gen_curves(rng, 3),
        cuv: gen_curves(rng, 2),
    }
}

fn domain_of(b: &CbsIn) -> [f64; 4] {
    let s = srf(&b.srf).ok();
    let r = |k: Option<&Vec<f64>>| {
        k.map_or((0.0, 1.0), |k| {
            (
                k.first().copied().unwrap_or(0.0),
                k.last().copied().unwrap_or(1.0),
            )
        })
    };
    let (u0, u1) = r(s.as_ref().map(|s| &s.u));
    let (v0, v1) = r(s.as_ref().map(|s| &s.v));
    [u0, v0, u1, v1]
}

fn gen_uv(rng: &mut Rng, d: [f64; 4]) -> [f64; 2] {
    let pick = |rng: &mut Rng, a: f64, b: f64| {
        if rng.chance(0.15) {
            if rng.chance(0.5) {
                a
            } else {
                b
            }
        } else {
            rng.uniform(a, b)
        }
    };
    [pick(rng, d[0], d[2]), pick(rng, d[1], d[3])]
}

fn gen_case(rng: &mut Rng) -> Inputs {
    if rng.chance(0.2) {
        let c = gen_cbs(rng);
        let c3d = if rng.chance(0.15) { Vec::new() } else { c.c3d };
        return Inputs {
            this: None,
            op: OpIn::ReadDb {
                version: 30,
                implicit: c.implicit,
                basis_type: if rng.chance(0.1) {
                    B_SPLINE_CURVE_TYPE
                } else {
                    B_SPLINE_SURFACE_TYPE
                },
                srf: c.srf,
                c3d,
                uv_header_type: if rng.chance(0.3) {
                    14010
                } else {
                    B_SPLINE_CURVE_TYPE
                },
                cuv: c.cuv,
            },
        };
    }
    let this = gen_cbs(rng);
    let d = domain_of(&this);
    let uv = gen_uv(rng, d);
    let hu = rng.below(3) as usize;
    let upper = rng.chance(0.3);
    let hv = if upper { hu } else { rng.below(3) as usize };
    let (ul, vl) = (rng.chance(0.5), rng.chance(0.5));
    let op = match rng.below(16) {
        0 => OpIn::State,
        1..=3 => OpIn::Eval {
            uv,
            hu,
            hv,
            u_left: ul,
            v_left: vl,
            upper,
            nzt: rng.chance(0.7),
        },
        4 | 5 => OpIn::EvalPt { uv },
        6 => OpIn::Queries {
            types: vec![
                cbs::TYPE,
                solidcore::surface::surface::p2::TYPE,
                BSplineSurface::TYPE,
                rng.below(20000) as i64,
            ],
        },
        7 => OpIn::Defaults {
            v: rng.point3(-1.0, 1.0),
        },
        8 => OpIn::EqSelf,
        9 => OpIn::EqOther {
            other: if rng.chance(0.5) {
                this.clone()
            } else {
                gen_cbs(rng)
            },
        },
        10 => OpIn::Normal {
            uv,
            u_left: ul,
            v_left: vl,
        },
        11 => OpIn::Simple {
            uv,
            hu,
            hv,
            u_left: ul,
            v_left: vl,
            upper,
        },
        12 => OpIn::Geometric {
            uv,
            u_left: ul,
            v_left: vl,
        },
        13 => OpIn::NormalSection {
            uv,
            u_left: ul,
            v_left: vl,
            dir: rng.point3(-1.0, 1.0),
        },
        14 => OpIn::StepPt { uv },
        _ => OpIn::SetContext,
    };
    Inputs {
        this: Some(this),
        op,
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "surface.curve_bounded_surface"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        for _ in 0..64 {
            let i = gen_case(rng);
            if keeps_contract(&i) {
                return serde_json::to_value(i).ok();
            }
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
        let k = &Kernel::default();
        rust(k, &case.parse()?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    /// The generators reach the ops with successful outcomes on the Rust side.
    #[test]
    fn generated_cases_cover_ops() {
        let k = &Kernel::default();
        let mut tally: BTreeMap<(String, String), usize> = BTreeMap::new();
        for seed in 0..1000u64 {
            let mut rng = Rng::new(0x5eed_0000 + seed);
            let i = gen_case(&mut rng);
            if !keeps_contract(&i) {
                continue;
            }
            let name = serde_json::to_value(&i.op).unwrap()["op"].as_str().unwrap().to_string();
            let out = rust(k, &i).expect("harness");
            let kind = if let Some(d) = &out.deferred {
                format!("deferred:{}", d.unit)
            } else {
                let st = out.values.get("status").and_then(|v| v.first()).copied();
                format!("status:{}", st.unwrap_or(f64::NAN))
            };
            *tally.entry((name, kind)).or_default() += 1;
        }
        for (k, v) in &tally {
            println!("{k:?}: {v}");
        }
        for op in [
            "state",
            "eval",
            "eval_pt",
            "queries",
            "defaults",
            "eq_self",
            "set_context",
            "read_db",
        ] {
            assert!(
                tally.keys().any(|(n, k)| n == op && k == "status:0"),
                "{op} never succeeds"
            );
        }
    }
}

#[cfg(test)]
mod wr43_tests {
    use super::*;

    /// `SmLine_TYPE`: the generator's mislabelled UV header (a line header over a
    /// B-spline body).
    const LINE_TYPE: i64 = 14010;

    /// Rows that moved when `ReadFromDB` started reading each UV boundary with its own
    /// type header and keeping the implicit-outer flag (WR-43).
    const MOVED: [&str; 36] = [
        "gen0000", "gen0014", "gen0042", "gen0047", "gen0048", "gen0052", "gen0073", "gen0079",
        "gen0085", "gen0094", "gen0101", "gen0109", "gen0154", "gen0170", "gen0182", "gen0185",
        "gen0186", "gen0188", "gen0198", "gen0206", "gen0222", "gen0231", "gen0245", "gen0266",
        "gen0267", "gen0296", "gen0297", "gen0308", "gen0314", "gen0319", "gen0320", "gen0328",
        "gen0331", "gen0390", "read_db_uv_header_type_ignored", "read_db_uv_without_3d_type_zero",
    ];

    /// Replays every `read_db` case and accounts for each outcome from the record alone.
    ///
    /// - A basis header that is not a surface type is refused (upstream reads no further).
    /// - Otherwise a record whose UV headers say B-spline curve reads, whatever its 3D
    ///   boundaries (upstream read it with the last 3D type, 0 without any, and failed),
    ///   and gives back the implicit-outer flag written and each UV boundary as the
    ///   B-spline written: degree, knots, and every control point's coordinates and weight.
    /// - A record whose UV headers say line has its B-spline bodies read as line data: each
    ///   boundary that reads is a line whose point starts with the body's first two values
    ///   (the last control-point index and the degree). Such a record is refused only when
    ///   a later UV boundary follows (two or more), whose header the misaligned read then
    ///   misses: a header that is not read, or a type no reader knows.
    #[test]
    fn read_records_are_read_as_their_headers_say() {
        let ctx = CaseContext {
            root: crate::case::repo_root(),
            seeds: 0,
        };
        let k = Kernel::default();
        let mut seen = Vec::new();
        let (mut bspline_reads, mut without_3d_reads, mut line_reads, mut line_refusals) =
            (0, 0, 0, 0);
        for c in Runner.cases(&ctx).unwrap() {
            let i: Inputs = c.parse().unwrap();
            let OpIn::ReadDb {
                version,
                uv_header_type,
                basis_type,
                ..
            } = &i.op
            else {
                continue;
            };
            let rec = record_of(&i.op).unwrap();
            let mut db = DatabaseReader::new();
            db.open_for_read(cbs_record(&rec).into_bytes(), FileType::Ascii);
            let read = Surface::read_from_db(&k, cbs::TYPE, &mut db, *version);
            seen.push(c.name.clone());
            if *basis_type != B_SPLINE_SURFACE_TYPE {
                let e = read.err().unwrap_or_else(|| panic!("{}: a non-surface basis read", c.name));
                assert!(e.to_string().contains("surface type"), "{}: {e}", c.name);
                continue;
            }
            if *uv_header_type == B_SPLINE_CURVE_TYPE {
                let s = read.unwrap_or_else(|e| panic!("{}: a B-spline record refused: {e}", c.name));
                let SurfaceKind::CurveBounded(b) = s.kind() else {
                    panic!("{}: not a curve bounded surface", c.name);
                };
                assert_eq!(b.implicit_outer(), rec.implicit, "{}", c.name);
                assert_eq!(b.boundaries_uv().len(), rec.curves_uv.len(), "{}", c.name);
                for (got, want) in b.boundaries_uv().iter().zip(&rec.curves_uv) {
                    let CurveKind::BSpline(bc) = got.kind() else {
                        panic!("{}: a B-spline header read as {}", c.name, got.type_code());
                    };
                    let cur = bc.gw_nurb().unwrap();
                    assert_eq!(cur.degree(), want.p, "{}", c.name);
                    assert_eq!(cur.knots(), &want.knots[..], "{}", c.name);
                    assert_eq!(cur.cpts().len(), want.cpts.len(), "{}", c.name);
                    for (g, w) in cur.cpts().iter().zip(&want.cpts) {
                        assert_eq!([g.x, g.y, g.w], [w[0], w[1], w[3]], "{}", c.name);
                        if want.dim == 3 {
                            assert_eq!(g.z, w[2], "{}", c.name);
                        }
                    }
                }
                bspline_reads += 1;
                if rec.curves_3d.is_empty() && !rec.curves_uv.is_empty() {
                    without_3d_reads += 1;
                }
                continue;
            }
            assert_eq!(*uv_header_type, LINE_TYPE, "{}: an unexpected UV header", c.name);
            match read {
                Ok(s) => {
                    let SurfaceKind::CurveBounded(b) = s.kind() else {
                        panic!("{}: not a curve bounded surface", c.name);
                    };
                    assert_eq!(b.implicit_outer(), rec.implicit, "{}", c.name);
                    assert_eq!(b.boundaries_uv().len(), rec.curves_uv.len(), "{}", c.name);
                    for (got, want) in b.boundaries_uv().iter().zip(&rec.curves_uv) {
                        let CurveKind::Line(l) = got.kind() else {
                            panic!("{}: a line header read as {}", c.name, got.type_code());
                        };
                        let p = l.canonical_unit().point;
                        let first = want.cpts.len().checked_sub(1).unwrap() as f64;
                        assert_eq!([p.x, p.y], [first, want.p as f64], "{}", c.name);
                    }
                    line_reads += 1;
                }
                Err(e) => {
                    assert!(rec.curves_uv.len() >= 2, "{}: one line boundary refused: {e}", c.name);
                    let m = e.to_string();
                    assert!(
                        m.contains("curve type not read")
                            || m.contains("curve dimension not read")
                            || (m.contains("the curve type ") && m.contains(" is unknown")),
                        "{}: {m}",
                        c.name
                    );
                    line_refusals += 1;
                }
            }
        }
        for m in MOVED {
            assert!(seen.iter().any(|n| n == m), "{m} is not a read_db case");
        }
        assert!(bspline_reads > 0 && without_3d_reads > 0 && line_reads > 0 && line_refusals > 0);
    }
}
