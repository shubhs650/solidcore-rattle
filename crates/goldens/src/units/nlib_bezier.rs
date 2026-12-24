// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `nlib.bezier`: NLib Bezier routines (degree elevation and
//! product matrices, elevation of curves and surface rows, function/curve products,
//! one Bernstein polynomial, degree reduction, splitting, arc length, extension of
//! curves and surface strips).
//!
//! Ported from upstream `source/SMLib/src/NL_Bezier.cpp`; checked against its golden.
//! Rust: `solidcore::nurbs::bezier`.
//!
//! Each case runs one *op* (`inputs.op`). Both sides produce the same flat record of
//! doubles, split into keys by [`to_output`]: `status` first (`0` ok, else the
//! `NL_*_ERR` number; `1000` for an error flag without a number, which upstream
//! returns when `ST_BezCalcArcLength` passes `NL_RECURSELIM`; `-1` on the Rust side
//! for any other error, which never matches), then the op's outputs on success.
//! Control points are `[x, y, z, w]` (`w = NOW` non-rational, `z = NOZ` 2D); a
//! fixture may give `[x, y, z]` triples (non-rational), e.g. from a `$pts` file.
//! Surfaces are inline or an upstream `.sms` file (`{"sms": {"$upstream_file": ..}}`).
//! A surface the Rust constructors refuse (its control points in use mix rational and
//! non-rational ones) makes the case `rejected` with the constructor's reason.
//! Every run has at least [`MIN_GENERATED`] generated cases.

use serde::{Deserialize, Serialize};
use serde_json::Value;

use solidcore::error::nurbs::nlib_number;
use solidcore::nurbs::bezier::{
    calc_arc_length, calc_length, crv_extend, degree_reduce_coefs, elevate_degree,
    elevation_matrix, eval_one_basis, func_multiply_crv, func_multiply_crv_4d,
    func_multiply_func, product_matrix, reduce_degree, split, srf_elevate_degree,
    srf_extend_4d, ExtendAt,
};
use solidcore::nurbs::math::{CPoint, RealMatrix, NOW, NOZ};
use solidcore::nurbs::srf_basic::{Direction, Surface, SurfaceIndices};
use solidcore::{Result as SolidResult, SolidError};

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 2000;

/// `nlib.bezier` runner.
pub struct Runner;

/// A control point list: `[x, y, z, w]` quadruples or `[x, y, z]` triples.
#[derive(Debug, Clone)]
enum Cpts {
    Four(Vec<[f64; 4]>),
    Three(Vec<[f64; 3]>),
}

impl ::serde::Serialize for Cpts {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Cpts::Four(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
            Cpts::Three(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Cpts {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __four(__content: ::serde::de::Content) -> ::std::result::Result<Cpts, ::serde::de::ContentError> {
            Ok(Cpts::Four(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __four(__content.clone()) {
            return Ok(__value);
        }
        fn __three(__content: ::serde::de::Content) -> ::std::result::Result<Cpts, ::serde::de::ContentError> {
            Ok(Cpts::Three(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __three(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("Cpts"))
    }
}

impl Cpts {
    /// The first `k` points as quadruples.
    fn first(&self, k: usize) -> Result<Vec<[f64; 4]>, HarnessError> {
        let all: Vec<[f64; 4]> = match self {
            Cpts::Four(v) => v.clone(),
            Cpts::Three(v) => v.iter().map(|p| [p[0], p[1], p[2], NOW]).collect(),
        };
        all.get(..k)
            .map(<[[f64; 4]]>::to_vec)
            .ok_or_else(|| harness(format!("need {k} control points, have {}", all.len())))
    }
}

/// An inline surface: storage plus optional indices in use (default: all).
#[derive(Debug, Clone)]
struct InlineSrf {
    net: Vec<Vec<[f64; 4]>>,
    p: usize,
    q: usize,
    u: Vec<f64>,
    v: Vec<f64>,
    used: Option<[usize; 4]>,
}

impl ::serde::Serialize for InlineSrf {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("InlineSrf", 5 + usize::from(!Option::is_none(&self.used)))?;
        __state.serialize_field("net", &self.net)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("q", &self.q)?;
        __state.serialize_field("u", &self.u)?;
        __state.serialize_field("v", &self.v)?;
        if !Option::is_none(&self.used) {
            __state.serialize_field("used", &self.used)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for InlineSrf {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["net", "p", "q", "u", "v", "used"];
        let mut net = None;
        let mut p = None;
        let mut q = None;
        let mut u = None;
        let mut v = None;
        let mut used = None;
        for __entry in ::serde::de::fields(__content, "struct InlineSrf", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "q" => ::serde::de::set(&mut q, "q", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                "used" => ::serde::de::set(&mut used, "used", __value)?,
                _ => {}
            }
        }
        Ok(InlineSrf {
            net: ::serde::de::required(net, "net")?,
            p: ::serde::de::required(p, "p")?,
            q: ::serde::de::required(q, "q")?,
            u: ::serde::de::required(u, "u")?,
            v: ::serde::de::required(v, "v")?,
            used: used.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["net", "p", "q", "u", "v", "used"]))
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

/// Serde for scalars that may be non-finite: JSON numbers, or `"NaN"` / `"inf"` /
/// `"-inf"` (JSON has no non-finite numbers).
mod nf {
    use serde::de::Error as _;
    use serde::{Deserialize, Deserializer, Serializer};
    use serde_json::Value;

    #[allow(clippy::trivially_copy_pass_by_ref)] // serde's `with` signature
    pub fn serialize<S: Serializer>(x: &f64, s: S) -> Result<S::Ok, S::Error> {
        if x.is_nan() {
            s.serialize_str("NaN")
        } else if x.is_infinite() {
            s.serialize_str(if *x > 0.0 { "inf" } else { "-inf" })
        } else {
            s.serialize_f64(*x)
        }
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<f64, D::Error> {
        match Value::deserialize(d)? {
            Value::Number(n) => n.as_f64().ok_or_else(|| D::Error::custom("bad number")),
            Value::String(s) if s == "NaN" => Ok(f64::NAN),
            Value::String(s) if s == "inf" => Ok(f64::INFINITY),
            Value::String(s) if s == "-inf" => Ok(f64::NEG_INFINITY),
            other => Err(D::Error::custom(format!("bad float {other}"))),
        }
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    ElevMatrix {
        p: usize,
        t: usize,
    },
    ProdMatrix {
        p: usize,
        q: usize,
    },
    Elevate {
        p: usize,
        t: usize,
        f: usize,
        l: usize,
        pre: bool,
        pw: Cpts,
    },
    FuncFunc {
        p: usize,
        q: usize,
        s: usize,
        e: usize,
        pre: bool,
        f: Vec<f64>,
        g: Vec<f64>,
    },
    FuncCrv {
        p: usize,
        q: usize,
        s: usize,
        e: usize,
        pre: bool,
        four_d: bool,
        f: Vec<f64>,
        pw: Cpts,
    },
    SrfElevate {
        r: usize,
        t: usize,
        dir: i32,
        f: usize,
        l: usize,
        roc: usize,
        pre: bool,
        net: Vec<Vec<[f64; 4]>>,
    },
    OneBasis {
        p: usize,
        i: usize,
        u: f64,
    },
    ReduceCoefs {
        p: usize,
    },
    Reduce {
        p: usize,
        pw: Cpts,
    },
    Split {
        p: usize,
        u: f64,
        pw: Cpts,
    },
    ArcLength {
        p: usize,
        eps: f64,
        len: f64,
        pw: Cpts,
    },
    Length {
        p: usize,
        tol: f64,
        pw: Cpts,
    },
    CrvExtend {
        p: usize,
        whr: i32,
        rev: bool,
        pw: Cpts,
    },
    SrfExtend {
        dir: i32,
        whr: i32,
        rev: bool,
        in_place: bool,
        sur: SrfIn,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::ElevMatrix { p, t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"elev_matrix")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            Inputs::ProdMatrix { p, q } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"prod_matrix")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("q", q)?;
                __state.end()
            }
            Inputs::Elevate { p, t, f, l, pre, pw } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 7)?;
                __state.serialize_field("op", &"elevate")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("f", f)?;
                __state.serialize_field("l", l)?;
                __state.serialize_field("pre", pre)?;
                __state.serialize_field("pw", pw)?;
                __state.end()
            }
            Inputs::FuncFunc { p, q, s, e, pre, f, g } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 8)?;
                __state.serialize_field("op", &"func_func")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("q", q)?;
                __state.serialize_field("s", s)?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("pre", pre)?;
                __state.serialize_field("f", f)?;
                __state.serialize_field("g", g)?;
                __state.end()
            }
            Inputs::FuncCrv { p, q, s, e, pre, four_d, f, pw } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 9)?;
                __state.serialize_field("op", &"func_crv")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("q", q)?;
                __state.serialize_field("s", s)?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("pre", pre)?;
                __state.serialize_field("four_d", four_d)?;
                __state.serialize_field("f", f)?;
                __state.serialize_field("pw", pw)?;
                __state.end()
            }
            Inputs::SrfElevate { r, t, dir, f, l, roc, pre, net } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 9)?;
                __state.serialize_field("op", &"srf_elevate")?;
                __state.serialize_field("r", r)?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("dir", dir)?;
                __state.serialize_field("f", f)?;
                __state.serialize_field("l", l)?;
                __state.serialize_field("roc", roc)?;
                __state.serialize_field("pre", pre)?;
                __state.serialize_field("net", net)?;
                __state.end()
            }
            Inputs::OneBasis { p, i, u } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"one_basis")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("i", i)?;
                {
                    struct __With<'a>(&'a f64);
                    impl ::serde::Serialize for __With<'_> {
                        fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
                            nf::serialize(self.0, __serializer)
                        }
                    }
                    __state.serialize_field("u", &__With(u))?;
                }
                __state.end()
            }
            Inputs::ReduceCoefs { p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"reduce_coefs")?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::Reduce { p, pw } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"reduce")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("pw", pw)?;
                __state.end()
            }
            Inputs::Split { p, u, pw } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"split")?;
                __state.serialize_field("p", p)?;
                {
                    struct __With<'a>(&'a f64);
                    impl ::serde::Serialize for __With<'_> {
                        fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
                            nf::serialize(self.0, __serializer)
                        }
                    }
                    __state.serialize_field("u", &__With(u))?;
                }
                __state.serialize_field("pw", pw)?;
                __state.end()
            }
            Inputs::ArcLength { p, eps, len, pw } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"arc_length")?;
                __state.serialize_field("p", p)?;
                {
                    struct __With<'a>(&'a f64);
                    impl ::serde::Serialize for __With<'_> {
                        fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
                            nf::serialize(self.0, __serializer)
                        }
                    }
                    __state.serialize_field("eps", &__With(eps))?;
                }
                {
                    struct __With<'a>(&'a f64);
                    impl ::serde::Serialize for __With<'_> {
                        fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
                            nf::serialize(self.0, __serializer)
                        }
                    }
                    __state.serialize_field("len", &__With(len))?;
                }
                __state.serialize_field("pw", pw)?;
                __state.end()
            }
            Inputs::Length { p, tol, pw } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"length")?;
                __state.serialize_field("p", p)?;
                {
                    struct __With<'a>(&'a f64);
                    impl ::serde::Serialize for __With<'_> {
                        fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
                            nf::serialize(self.0, __serializer)
                        }
                    }
                    __state.serialize_field("tol", &__With(tol))?;
                }
                __state.serialize_field("pw", pw)?;
                __state.end()
            }
            Inputs::CrvExtend { p, whr, rev, pw } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"crv_extend")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("whr", whr)?;
                __state.serialize_field("rev", rev)?;
                __state.serialize_field("pw", pw)?;
                __state.end()
            }
            Inputs::SrfExtend { dir, whr, rev, in_place, sur } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"srf_extend")?;
                __state.serialize_field("dir", dir)?;
                __state.serialize_field("whr", whr)?;
                __state.serialize_field("rev", rev)?;
                __state.serialize_field("in_place", in_place)?;
                __state.serialize_field("sur", sur)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["elev_matrix", "prod_matrix", "elevate", "func_func", "func_crv", "srf_elevate", "one_basis", "reduce_coefs", "reduce", "split", "arc_length", "length", "crv_extend", "srf_extend"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "elev_matrix" => {
                const __FIELDS: &[&str] = &["p", "t"];
                let mut p = None;
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ElevMatrix", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ElevMatrix {
                    p: ::serde::de::required(p, "p")?,
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "prod_matrix" => {
                const __FIELDS: &[&str] = &["p", "q"];
                let mut p = None;
                let mut q = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ProdMatrix", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "q" => ::serde::de::set(&mut q, "q", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ProdMatrix {
                    p: ::serde::de::required(p, "p")?,
                    q: ::serde::de::required(q, "q")?,
                })
            }
            "elevate" => {
                const __FIELDS: &[&str] = &["p", "t", "f", "l", "pre", "pw"];
                let mut p = None;
                let mut t = None;
                let mut f = None;
                let mut l = None;
                let mut pre = None;
                let mut pw = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Elevate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        "l" => ::serde::de::set(&mut l, "l", __value)?,
                        "pre" => ::serde::de::set(&mut pre, "pre", __value)?,
                        "pw" => ::serde::de::set(&mut pw, "pw", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Elevate {
                    p: ::serde::de::required(p, "p")?,
                    t: ::serde::de::required(t, "t")?,
                    f: ::serde::de::required(f, "f")?,
                    l: ::serde::de::required(l, "l")?,
                    pre: ::serde::de::required(pre, "pre")?,
                    pw: ::serde::de::required(pw, "pw")?,
                })
            }
            "func_func" => {
                const __FIELDS: &[&str] = &["p", "q", "s", "e", "pre", "f", "g"];
                let mut p = None;
                let mut q = None;
                let mut s = None;
                let mut e = None;
                let mut pre = None;
                let mut f = None;
                let mut g = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::FuncFunc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "q" => ::serde::de::set(&mut q, "q", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "pre" => ::serde::de::set(&mut pre, "pre", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        "g" => ::serde::de::set(&mut g, "g", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::FuncFunc {
                    p: ::serde::de::required(p, "p")?,
                    q: ::serde::de::required(q, "q")?,
                    s: ::serde::de::required(s, "s")?,
                    e: ::serde::de::required(e, "e")?,
                    pre: ::serde::de::required(pre, "pre")?,
                    f: ::serde::de::required(f, "f")?,
                    g: ::serde::de::required(g, "g")?,
                })
            }
            "func_crv" => {
                const __FIELDS: &[&str] = &["p", "q", "s", "e", "pre", "four_d", "f", "pw"];
                let mut p = None;
                let mut q = None;
                let mut s = None;
                let mut e = None;
                let mut pre = None;
                let mut four_d = None;
                let mut f = None;
                let mut pw = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::FuncCrv", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "q" => ::serde::de::set(&mut q, "q", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "pre" => ::serde::de::set(&mut pre, "pre", __value)?,
                        "four_d" => ::serde::de::set(&mut four_d, "four_d", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        "pw" => ::serde::de::set(&mut pw, "pw", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::FuncCrv {
                    p: ::serde::de::required(p, "p")?,
                    q: ::serde::de::required(q, "q")?,
                    s: ::serde::de::required(s, "s")?,
                    e: ::serde::de::required(e, "e")?,
                    pre: ::serde::de::required(pre, "pre")?,
                    four_d: ::serde::de::required(four_d, "four_d")?,
                    f: ::serde::de::required(f, "f")?,
                    pw: ::serde::de::required(pw, "pw")?,
                })
            }
            "srf_elevate" => {
                const __FIELDS: &[&str] = &["r", "t", "dir", "f", "l", "roc", "pre", "net"];
                let mut r = None;
                let mut t = None;
                let mut dir = None;
                let mut f = None;
                let mut l = None;
                let mut roc = None;
                let mut pre = None;
                let mut net = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SrfElevate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "r" => ::serde::de::set(&mut r, "r", __value)?,
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "dir" => ::serde::de::set(&mut dir, "dir", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        "l" => ::serde::de::set(&mut l, "l", __value)?,
                        "roc" => ::serde::de::set(&mut roc, "roc", __value)?,
                        "pre" => ::serde::de::set(&mut pre, "pre", __value)?,
                        "net" => ::serde::de::set(&mut net, "net", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SrfElevate {
                    r: ::serde::de::required(r, "r")?,
                    t: ::serde::de::required(t, "t")?,
                    dir: ::serde::de::required(dir, "dir")?,
                    f: ::serde::de::required(f, "f")?,
                    l: ::serde::de::required(l, "l")?,
                    roc: ::serde::de::required(roc, "roc")?,
                    pre: ::serde::de::required(pre, "pre")?,
                    net: ::serde::de::required(net, "net")?,
                })
            }
            "one_basis" => {
                const __FIELDS: &[&str] = &["p", "i", "u"];
                let mut p = None;
                let mut i = None;
                let mut u = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::OneBasis", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "i" => ::serde::de::set(&mut i, "i", __value)?,
                        "u" => ::serde::de::set_with(&mut u, "u", __value, |it| nf::deserialize(it))?,
                        _ => {}
                    }
                }
                Ok(Inputs::OneBasis {
                    p: ::serde::de::required(p, "p")?,
                    i: ::serde::de::required(i, "i")?,
                    u: u.ok_or_else(|| ::serde::de::missing_field("u"))?,
                })
            }
            "reduce_coefs" => {
                const __FIELDS: &[&str] = &["p"];
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ReduceCoefs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ReduceCoefs {
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "reduce" => {
                const __FIELDS: &[&str] = &["p", "pw"];
                let mut p = None;
                let mut pw = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Reduce", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "pw" => ::serde::de::set(&mut pw, "pw", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Reduce {
                    p: ::serde::de::required(p, "p")?,
                    pw: ::serde::de::required(pw, "pw")?,
                })
            }
            "split" => {
                const __FIELDS: &[&str] = &["p", "u", "pw"];
                let mut p = None;
                let mut u = None;
                let mut pw = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Split", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "u" => ::serde::de::set_with(&mut u, "u", __value, |it| nf::deserialize(it))?,
                        "pw" => ::serde::de::set(&mut pw, "pw", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Split {
                    p: ::serde::de::required(p, "p")?,
                    u: u.ok_or_else(|| ::serde::de::missing_field("u"))?,
                    pw: ::serde::de::required(pw, "pw")?,
                })
            }
            "arc_length" => {
                const __FIELDS: &[&str] = &["p", "eps", "len", "pw"];
                let mut p = None;
                let mut eps = None;
                let mut len = None;
                let mut pw = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ArcLength", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "eps" => ::serde::de::set_with(&mut eps, "eps", __value, |it| nf::deserialize(it))?,
                        "len" => ::serde::de::set_with(&mut len, "len", __value, |it| nf::deserialize(it))?,
                        "pw" => ::serde::de::set(&mut pw, "pw", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ArcLength {
                    p: ::serde::de::required(p, "p")?,
                    eps: eps.ok_or_else(|| ::serde::de::missing_field("eps"))?,
                    len: len.ok_or_else(|| ::serde::de::missing_field("len"))?,
                    pw: ::serde::de::required(pw, "pw")?,
                })
            }
            "length" => {
                const __FIELDS: &[&str] = &["p", "tol", "pw"];
                let mut p = None;
                let mut tol = None;
                let mut pw = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Length", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set_with(&mut tol, "tol", __value, |it| nf::deserialize(it))?,
                        "pw" => ::serde::de::set(&mut pw, "pw", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Length {
                    p: ::serde::de::required(p, "p")?,
                    tol: tol.ok_or_else(|| ::serde::de::missing_field("tol"))?,
                    pw: ::serde::de::required(pw, "pw")?,
                })
            }
            "crv_extend" => {
                const __FIELDS: &[&str] = &["p", "whr", "rev", "pw"];
                let mut p = None;
                let mut whr = None;
                let mut rev = None;
                let mut pw = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CrvExtend", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "whr" => ::serde::de::set(&mut whr, "whr", __value)?,
                        "rev" => ::serde::de::set(&mut rev, "rev", __value)?,
                        "pw" => ::serde::de::set(&mut pw, "pw", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CrvExtend {
                    p: ::serde::de::required(p, "p")?,
                    whr: ::serde::de::required(whr, "whr")?,
                    rev: ::serde::de::required(rev, "rev")?,
                    pw: ::serde::de::required(pw, "pw")?,
                })
            }
            "srf_extend" => {
                const __FIELDS: &[&str] = &["dir", "whr", "rev", "in_place", "sur"];
                let mut dir = None;
                let mut whr = None;
                let mut rev = None;
                let mut in_place = None;
                let mut sur = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SrfExtend", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dir" => ::serde::de::set(&mut dir, "dir", __value)?,
                        "whr" => ::serde::de::set(&mut whr, "whr", __value)?,
                        "rev" => ::serde::de::set(&mut rev, "rev", __value)?,
                        "in_place" => ::serde::de::set(&mut in_place, "in_place", __value)?,
                        "sur" => ::serde::de::set(&mut sur, "sur", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SrfExtend {
                    dir: ::serde::de::required(dir, "dir")?,
                    whr: ::serde::de::required(whr, "whr")?,
                    rev: ::serde::de::required(rev, "rev")?,
                    in_place: ::serde::de::required(in_place, "in_place")?,
                    sur: ::serde::de::required(sur, "sur")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- surface inputs ---------------------------------------------------------------

/// Reads an upstream `.sms` text file: `n m`, `p q`, rational flag, `(n+1)(m+1)`
/// points (`x y z`, or `wx wy wz w` when rational, v index fastest), `n+p+2` u knots,
/// `m+q+2` v knots.
fn read_sms(path: &str) -> Result<InlineSrf, HarnessError> {
    let text = std::fs::read_to_string(path).map_err(|e| harness(format!("{path}: {e}")))?;
    let mut it = text.split_whitespace();
    let mut num = || -> Result<f64, HarnessError> {
        it.next()
            .ok_or_else(|| harness(format!("{path}: truncated")))?
            .parse::<f64>()
            .map_err(|e| harness(format!("{path}: {e}")))
    };
    let int = |v: f64| -> Result<usize, HarnessError> {
        if v.fract() != 0.0 || v < 0.0 {
            return Err(harness(format!("{path}: bad count {v}")));
        }
        Ok(v as usize)
    };
    let n = int(num()?)?;
    let m = int(num()?)?;
    let p = int(num()?)?;
    let q = int(num()?)?;
    let rat = num()? != 0.0;
    let mut net = Vec::with_capacity(n + 1);
    for _ in 0..=n {
        let mut row = Vec::with_capacity(m + 1);
        for _ in 0..=m {
            let (x, y, z) = (num()?, num()?, num()?);
            let w = if rat { num()? } else { NOW };
            row.push([x, y, z, w]);
        }
        net.push(row);
    }
    let u = (0..n + p + 2).map(|_| num()).collect::<Result<Vec<_>, _>>()?;
    let v = (0..m + q + 2).map(|_| num()).collect::<Result<Vec<_>, _>>()?;
    Ok(InlineSrf {
        net,
        p,
        q,
        u,
        v,
        used: None,
    })
}

fn resolve(s: &SrfIn) -> Result<InlineSrf, HarnessError> {
    match s {
        SrfIn::File { sms } => read_sms(sms),
        SrfIn::Inline(i) => Ok(i.clone()),
    }
}

/// Storage sizes `(N, M, R, S)` and indices in use `(n, m, r, s)`.
fn shape(s: &InlineSrf) -> Result<([usize; 4], [usize; 4]), HarnessError> {
    let big_n = s.net.len().checked_sub(1).ok_or_else(|| harness("empty net"))?;
    let cols = s.net.first().map_or(0, Vec::len);
    let big_m = cols.checked_sub(1).ok_or_else(|| harness("empty net row"))?;
    if s.net.iter().any(|r| r.len() != cols) {
        return Err(harness("net rows differ in length"));
    }
    let big_r = s.u.len().checked_sub(1).ok_or_else(|| harness("empty u"))?;
    let big_s = s.v.len().checked_sub(1).ok_or_else(|| harness("empty v"))?;
    let big = [big_n, big_m, big_r, big_s];
    let used = s.used.unwrap_or(big);
    if used.iter().zip(&big).any(|(a, b)| a > b) {
        return Err(harness("indices in use above the storage"));
    }
    Ok((big, used))
}

/// Why a case's record was not produced.
enum Fail {
    Harness(HarnessError),
    /// A surface constructor refused an input surface (the reason).
    Refused(String),
}

impl From<HarnessError> for Fail {
    fn from(e: HarnessError) -> Self {
        Self::Harness(e)
    }
}

fn build_srf(s: &InlineSrf) -> Result<Surface, Fail> {
    let (_, used) = shape(s)?;
    let idx = SurfaceIndices {
        n: used[0],
        m: used[1],
        p: s.p,
        q: s.q,
        r: used[2],
        s: used[3],
    };
    Surface::with_indices(to_net(&s.net), s.u.clone(), s.v.clone(), idx)
        .map_err(|e| Fail::Refused(format!("rust surface: {e}")))
}

fn to_cpts(v: &[[f64; 4]]) -> Vec<CPoint> {
    v.iter().map(|c| CPoint::new(c[0], c[1], c[2], c[3])).collect()
}

fn to_net(net: &[Vec<[f64; 4]>]) -> Vec<Vec<CPoint>> {
    net.iter().map(|row| to_cpts(row)).collect()
}

// ---- output layout ----------------------------------------------------------------

fn take<'a>(flat: &'a [f64], at: &mut usize, k: usize) -> Result<&'a [f64], HarnessError> {
    let part = flat
        .get(*at..*at + k)
        .ok_or_else(|| harness(format!("record too short ({} values)", flat.len())))?;
    *at += k;
    Ok(part)
}

fn count(x: f64) -> Result<usize, HarnessError> {
    if x.fract() != 0.0 || !(0.0..=1e7).contains(&x) {
        return Err(harness(format!("bad count {x} in record")));
    }
    Ok(x as usize)
}

/// `r = (p - 1) / 2` with C integer division.
fn mid(p: usize) -> usize {
    p.saturating_sub(1) / 2
}

fn to_output(i: &Inputs, flat: &[f64]) -> Result<Output, HarnessError> {
    let mut at = 0usize;
    let status = take(flat, &mut at, 1)?.to_vec();
    let ok = status.first() == Some(&0.0);
    let mut out = Output::new().values("status", status);
    let rest = |at: &mut usize| -> Result<Vec<f64>, HarnessError> {
        let k = flat.len() - *at;
        Ok(take(flat, at, k)?.to_vec())
    };
    if ok {
        match i {
            Inputs::ElevMatrix { .. } | Inputs::ProdMatrix { .. } => {
                out = out.values("band", rest(&mut at)?);
            }
            Inputs::Elevate { .. }
            | Inputs::FuncCrv { .. }
            | Inputs::SrfElevate { .. }
            | Inputs::CrvExtend { .. } => {
                out = out.values("qw", rest(&mut at)?);
            }
            Inputs::FuncFunc { .. } => out = out.values("fg", rest(&mut at)?),
            Inputs::OneBasis { .. } => out = out.values("b", take(flat, &mut at, 1)?.to_vec()),
            Inputs::ReduceCoefs { p } => {
                let r = mid(*p);
                let nb = if *p >= 2 { p - 1 - r } else { 0 };
                for (key, k) in [("alf", r), ("oma", r), ("bet", nb), ("omb", nb)] {
                    out = out.values(key, take(flat, &mut at, k)?.to_vec());
                }
            }
            Inputs::Reduce { p, .. } => {
                out = out.values("qw", take(flat, &mut at, 4 * p)?.to_vec());
                out = out.values("err", take(flat, &mut at, 1)?.to_vec());
            }
            Inputs::Split { p, .. } => {
                out = out.values("qw", take(flat, &mut at, 4 * (p + 1))?.to_vec());
                out = out.values("rw", take(flat, &mut at, 4 * (p + 1))?.to_vec());
            }
            Inputs::ArcLength { .. } => {
                out = out.values("eps", take(flat, &mut at, 1)?.to_vec());
                out = out.values("len", take(flat, &mut at, 1)?.to_vec());
            }
            Inputs::Length { .. } => out = out.values("len", take(flat, &mut at, 1)?.to_vec()),
            Inputs::SrfExtend { .. } => {
                let dims = take(flat, &mut at, 6)?;
                let dim = |k: usize| count(dims.get(k).copied().unwrap_or(f64::NAN));
                let (n, m, r, s) = (dim(0)?, dim(1)?, dim(4)?, dim(5)?);
                out = out.values("dims", dims.to_vec());
                out = out.values("net", take(flat, &mut at, 4 * (n + 1) * (m + 1))?.to_vec());
                out = out.values("u", take(flat, &mut at, r + 1)?.to_vec());
                out = out.values("v", take(flat, &mut at, s + 1)?.to_vec());
            }
        }
    }
    if at != flat.len() {
        return Err(harness(format!(
            "record has {} values, layout used {at}",
            flat.len()
        )));
    }
    Ok(out)
}

// ---- Rust side --------------------------------------------------------------------

/// `0` ok, the `NL_*_ERR` number, `1000` for the arc-length recursion limit, `-1`
/// otherwise.
fn status<T>(r: &SolidResult<T>) -> f64 {
    match r {
        Ok(_) => 0.0,
        Err(e) if nlib_number(e).is_some() => f64::from(nlib_number(e).unwrap_or_default()),
        Err(SolidError::NotConverged { .. }) => 1000.0,
        Err(_) => -1.0,
    }
}

fn push_cpt(o: &mut Vec<f64>, c: CPoint) {
    o.extend_from_slice(&c.to_array());
}

fn push_band(o: &mut Vec<f64>, a: &RealMatrix, rows: usize, shift: usize, hi: usize) {
    for i in 0..=rows {
        for j in i.saturating_sub(shift)..=i.min(hi) {
            o.push(a.get(i, j).unwrap_or(f64::NAN));
        }
    }
}

/// Runs `r`, pushing its status and, on success, what `put` writes.
fn emit<T>(o: &mut Vec<f64>, r: SolidResult<T>, put: impl FnOnce(&mut Vec<f64>, T)) {
    o.push(status(&r));
    if let Ok(v) = r {
        put(o, v);
    }
}

/// Largest output buffer the runner allocates for a caller index.
const MAX_BUF: usize = 1 << 16;

/// Length `n + 1` of an output buffer indexed up to `n`, capped at [`MAX_BUF`] so absurd
/// fuzzed indices (which the FFI guard rejects) cannot exhaust memory in the runner;
/// the library then reports the out-of-range write itself.
fn buf_len(n: usize) -> usize {
    n.saturating_add(1).min(MAX_BUF)
}

fn pre_matrix(pre: bool, build: impl FnOnce() -> SolidResult<RealMatrix>) -> SolidResult<RealMatrix> {
    if pre {
        build()
    } else {
        Ok(RealMatrix::null())
    }
}

fn rust_flat(i: &Inputs) -> Result<Vec<f64>, Fail> {
    let mut o = Vec::new();
    match i {
        Inputs::ElevMatrix { p, t } => {
            emit(&mut o, elevation_matrix(*p, *t), |o, m| push_band(o, &m, p + t, *t, *p));
        }
        Inputs::ProdMatrix { p, q } => {
            emit(&mut o, product_matrix(*p, *q), |o, m| push_band(o, &m, p + q, *q, *p));
        }
        Inputs::Elevate { p, t, f, l, pre, pw } => {
            let pw = to_cpts(&pw.first(p + 1)?);
            let mut qw = vec![CPoint::ZERO; buf_len(*l)];
            let r = pre_matrix(*pre, || elevation_matrix(*p, *t))
                .and_then(|dm| elevate_degree(&pw, *p, *t, &dm, *f, *l, &mut qw));
            emit(&mut o, r, |o, ()| {
                for c in qw.iter().skip(*f) {
                    push_cpt(o, *c);
                }
            });
        }
        Inputs::FuncFunc {
            p,
            q,
            s,
            e,
            pre,
            f,
            g,
        } => {
            let mut fg = vec![0.0; buf_len((*e).max(p + q))];
            let r = pre_matrix(*pre, || product_matrix(*p, *q)).and_then(|pm| {
                func_multiply_func(
                    f.get(..=*p).unwrap_or(&[]),
                    *p,
                    g.get(..=*q).unwrap_or(&[]),
                    *q,
                    &pm,
                    *s,
                    *e,
                    &mut fg,
                )
            });
            emit(&mut o, r, |o, ()| {
                o.extend(fg.iter().skip(*s).take(e + 1 - s));
            });
        }
        Inputs::FuncCrv {
            p,
            q,
            s,
            e,
            pre,
            four_d,
            f,
            pw,
        } => {
            let pw = to_cpts(&pw.first(q + 1)?);
            let mut qw = vec![CPoint::ZERO; buf_len((*e).max(p + q))];
            let fv = f.get(..=*p).unwrap_or(&[]);
            let r = pre_matrix(*pre, || product_matrix(*p, *q)).and_then(|pm| {
                if *four_d {
                    func_multiply_crv_4d(fv, *p, &pw, *q, &pm, *s, *e, &mut qw)
                } else {
                    func_multiply_crv(fv, *p, &pw, *q, &pm, *s, *e, &mut qw)
                }
            });
            emit(&mut o, r, |o, ()| {
                for c in qw.iter().skip(*s).take(e + 1 - s) {
                    push_cpt(o, *c);
                }
            });
        }
        Inputs::SrfElevate {
            r,
            t,
            dir,
            f,
            l,
            roc,
            pre,
            net,
        } => {
            let d = Direction::from_flag(*dir).ok_or_else(|| harness("bad direction"))?;
            let pw = to_net(net);
            let rows = net.len();
            let cols = net.first().map_or(0, Vec::len);
            let qr = if d == Direction::U { buf_len(*l) } else { rows };
            let qc = if d == Direction::V { buf_len(*l) } else { cols };
            let mut qw = vec![vec![CPoint::ZERO; qc]; qr];
            let res = pre_matrix(*pre, || elevation_matrix(*r, *t))
                .and_then(|dm| srf_elevate_degree(&pw, *r, *t, &dm, d, *f, *l, *roc, &mut qw));
            emit(&mut o, res, |o, ()| {
                for k in *f..=*l {
                    let c = if d == Direction::U {
                        qw.get(k).and_then(|row| row.get(*roc))
                    } else {
                        qw.get(*roc).and_then(|row| row.get(k))
                    };
                    push_cpt(o, c.copied().unwrap_or(CPoint::new(f64::NAN, f64::NAN, f64::NAN, f64::NAN)));
                }
            });
        }
        Inputs::OneBasis { p, i, u } => {
            emit(&mut o, eval_one_basis(*p, *i, *u), Vec::push);
        }
        Inputs::ReduceCoefs { p } => {
            emit(&mut o, degree_reduce_coefs(*p), |o, c| {
                let r = mid(*p);
                o.extend(c.alf.iter().take(r + 1).skip(1));
                o.extend(c.oma.iter().take(r + 1).skip(1));
                if *p >= 2 {
                    o.extend(c.bet.iter().take(p - 1).skip(r));
                    o.extend(c.omb.iter().take(p - 1).skip(r));
                }
            });
        }
        Inputs::Reduce { p, pw } => {
            let pw = to_cpts(&pw.first(p + 1)?);
            let r = degree_reduce_coefs(*p).and_then(|c| reduce_degree(&pw, *p, &c));
            emit(&mut o, r, |o, red| {
                for c in red.qw {
                    push_cpt(o, c);
                }
                o.push(red.err);
            });
        }
        Inputs::Split { p, u, pw } => {
            let pw = to_cpts(&pw.first(p + 1)?);
            emit(&mut o, split(&pw, *p, *u), |o, (q, r)| {
                for c in q.into_iter().chain(r) {
                    push_cpt(o, c);
                }
            });
        }
        Inputs::ArcLength { p, eps, len, pw } => {
            let pw = to_cpts(&pw.first(p + 1)?);
            emit(&mut o, calc_arc_length(&pw, *p, *eps, *len), |o, a| {
                o.extend([a.eps, a.len]);
            });
        }
        Inputs::Length { p, tol, pw } => {
            let pw = to_cpts(&pw.first(p + 1)?);
            emit(&mut o, calc_length(&pw, *p, *tol), Vec::push);
        }
        Inputs::CrvExtend { p, whr, rev, pw } => {
            let whr = ExtendAt::from_flag(*whr).ok_or_else(|| harness("bad whr flag"))?;
            let pw = to_cpts(&pw.first(p + 1)?);
            emit(&mut o, crv_extend(&pw, *p, whr, *rev), |o, q| {
                for c in q {
                    push_cpt(o, c);
                }
            });
        }
        Inputs::SrfExtend {
            dir, whr, rev, sur, ..
        } => {
            let d = Direction::from_flag(*dir).ok_or_else(|| harness("bad direction"))?;
            let whr = ExtendAt::from_flag(*whr).ok_or_else(|| harness("bad whr flag"))?;
            let s = build_srf(&resolve(sur)?)?;
            emit(&mut o, srf_extend_4d(&s, d, whr, *rev), |o, q| {
                let (n, m, r, ss) = q.array_sizes();
                let (p, qq) = q.degrees();
                o.extend([n, m, p, qq, r, ss].map(|k| k as f64));
                for row in q.rows() {
                    for c in row {
                        push_cpt(o, *c);
                    }
                }
                o.extend_from_slice(q.u_knots());
                o.extend_from_slice(q.v_knots());
            });
        }
    }
    Ok(o)
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    match rust_flat(i) {
        Ok(flat) => to_output(i, &flat),
        Err(Fail::Refused(why)) => Ok(Output::rejected(why)),
        Err(Fail::Harness(e)) => Err(e),
    }
}

// ---- generation -------------------------------------------------------------------

fn coord(rng: &mut Rng) -> f64 {
    match rng.below(12) {
        0 => 0.0,
        1 => rng.uniform(-1e4, 1e4),
        2 => rng.uniform(-1.0, 1.0) * 1e-6,
        _ => rng.uniform(-10.0, 10.0),
    }
}

fn weight(rng: &mut Rng) -> f64 {
    match rng.below(10) {
        0 => 1.0,
        1 => *rng.choose(&[1e-3, 100.0, 0.0, -0.5]).unwrap_or(&1.0),
        _ => rng.uniform(0.3, 3.0),
    }
}

/// `k` random control points: non-rational, rational, 2D, or mixed.
fn gen_cpts(rng: &mut Rng, k: usize) -> Vec<[f64; 4]> {
    let rational = rng.chance(0.5);
    let two_d = rng.chance(0.1);
    let mixed = rng.chance(0.05);
    let collinear = rng.chance(0.08);
    let (a, b) = ([coord(rng), coord(rng), coord(rng)], [coord(rng), coord(rng), coord(rng)]);
    (0..k)
        .map(|i| {
            let (x, y, z) = if collinear {
                let s = if k > 1 { i as f64 / (k - 1) as f64 } else { 0.0 };
                (
                    a[0] + s * (b[0] - a[0]),
                    a[1] + s * (b[1] - a[1]),
                    a[2] + s * (b[2] - a[2]),
                )
            } else {
                (coord(rng), coord(rng), coord(rng))
            };
            let z = if two_d || (mixed && rng.chance(0.3)) { NOZ } else { z };
            let rat = if mixed { rng.chance(0.5) } else { rational };
            if rat {
                let w = weight(rng);
                let zw = if z == NOZ { NOZ } else { z * w };
                [x * w, y * w, zw, w]
            } else {
                [x, y, z, NOW]
            }
        })
        .collect()
}

fn small(rng: &mut Rng, hi: u64) -> usize {
    rng.below(hi + 1) as usize
}

/// A degree pair with sum at most 17 (mostly small).
fn pair(rng: &mut Rng) -> (usize, usize) {
    if rng.chance(0.15) {
        let a = small(rng, 17);
        (a, small(rng, (17 - a) as u64))
    } else {
        let a = small(rng, 6);
        (a, small(rng, 5))
    }
}

/// A parameter: mostly in (0, 1), sometimes an end, outside, or NaN.
fn param(rng: &mut Rng) -> f64 {
    match rng.below(20) {
        0 => 0.0,
        1 => 1.0,
        2 => rng.uniform(-0.5, 0.0),
        3 => rng.uniform(1.0, 1.5),
        4 => *rng.choose(&[f64::NAN, 0.5, 1e-300, 1.0 - 1e-16]).unwrap_or(&0.5),
        _ => rng.unit(),
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    match rng.below(15) {
        0 => {
            let (p, t) = pair(rng);
            Inputs::ElevMatrix { p, t }
        }
        1 => {
            let (p, q) = pair(rng);
            Inputs::ProdMatrix { p, q }
        }
        2 => {
            let (p, t) = pair(rng);
            let q = p + t;
            let (f, l) = if rng.chance(0.7) {
                (0, q)
            } else {
                let l = small(rng, q as u64);
                (small(rng, l as u64 + 1), l)
            };
            Inputs::Elevate {
                p,
                t,
                f,
                l,
                pre: rng.chance(0.3),
                pw: Cpts::Four(gen_cpts(rng, p + 1)),
            }
        }
        3 | 4 => {
            let (p, q) = pair(rng);
            let n = p + q;
            let (s, e) = if rng.chance(0.7) {
                (0, n)
            } else if rng.chance(0.8) {
                let e = small(rng, n as u64);
                (small(rng, e as u64), e)
            } else {
                // NL_INP_ERR: s > e or e > p + q.
                (small(rng, n as u64 + 3), small(rng, n as u64 + 3))
            };
            let f: Vec<f64> = (0..=p).map(|_| coord(rng)).collect();
            let pre = rng.chance(0.3);
            if rng.below(3) == 0 {
                Inputs::FuncFunc {
                    p,
                    q,
                    s,
                    e,
                    pre,
                    f,
                    g: (0..=q).map(|_| coord(rng)).collect(),
                }
            } else {
                Inputs::FuncCrv {
                    p,
                    q,
                    s,
                    e,
                    pre,
                    four_d: rng.chance(0.5),
                    f,
                    pw: Cpts::Four(gen_cpts(rng, q + 1)),
                }
            }
        }
        5 => {
            let (r, t) = pair(rng);
            let dir = if rng.chance(0.05) { 3 } else { 1 + rng.below(2) as i32 };
            let roc = small(rng, 3);
            let (rows, cols) = match dir {
                1 => (r + 1 + small(rng, 1), roc + 1 + small(rng, 1)),
                2 => (roc + 1 + small(rng, 1), r + 1 + small(rng, 1)),
                _ => (1 + small(rng, 3), 1 + small(rng, 3)),
            };
            let q = r + t;
            let (f, l) = if rng.chance(0.7) {
                (0, q)
            } else {
                let l = small(rng, q as u64);
                (small(rng, l as u64 + 1), l)
            };
            let flat = gen_cpts(rng, rows * cols);
            let net = flat.chunks(cols).map(<[[f64; 4]]>::to_vec).collect();
            Inputs::SrfElevate {
                r,
                t,
                dir,
                f,
                l,
                roc,
                pre: rng.chance(0.3),
                net,
            }
        }
        6 => {
            let p = if rng.chance(0.9) { small(rng, 10) } else { small(rng, 40) };
            let i = if rng.chance(0.9) { small(rng, p as u64) } else { small(rng, p as u64 + 3) };
            Inputs::OneBasis { p, i, u: param(rng) }
        }
        7 => Inputs::ReduceCoefs { p: small(rng, 25) },
        8 => {
            let p = 2 + if rng.chance(0.9) { small(rng, 8) } else { small(rng, 25) };
            Inputs::Reduce {
                p,
                pw: Cpts::Four(gen_cpts(rng, p + 1)),
            }
        }
        9 => {
            let p = if rng.chance(0.9) { small(rng, 8) } else { small(rng, 25) };
            Inputs::Split {
                p,
                u: param(rng),
                pw: Cpts::Four(gen_cpts(rng, p + 1)),
            }
        }
        10 | 11 => {
            let p = small(rng, 5);
            let pw = gen_cpts(rng, p + 1);
            // Relative tolerances keep the subdivision shallow (<= ~2^14 leaves).
            let scale = pw
                .iter()
                .flat_map(|c| c.iter().take(2).copied())
                .fold(0.0f64, |a, x| a.max(x.abs()))
                .max(1e-3);
            let tol = match rng.below(10) {
                0 => 0.0,
                1 => *rng.choose(&[1e300, f64::NAN, -1.0]).unwrap_or(&1.0),
                _ => scale * *rng.choose(&[1e-1, 1e-2, 1e-3, 5e-4]).unwrap_or(&1e-2),
            };
            if rng.chance(0.5) {
                Inputs::Length {
                    p,
                    tol,
                    pw: Cpts::Four(pw),
                }
            } else {
                Inputs::ArcLength {
                    p,
                    eps: tol,
                    len: if rng.chance(0.5) { 0.0 } else { rng.uniform(0.0, 100.0) },
                    pw: Cpts::Four(pw),
                }
            }
        }
        12 => {
            let p = if rng.chance(0.85) { small(rng, 6) } else { small(rng, 17) };
            Inputs::CrvExtend {
                p,
                whr: 1 + rng.below(2) as i32,
                rev: rng.chance(0.5),
                pw: Cpts::Four(gen_cpts(rng, p + 1)),
            }
        }
        _ => {
            let dir = 1 + rng.below(2) as i32;
            let (p, q) = (small(rng, 5), small(rng, 5));
            let bez = rng.chance(0.9);
            let n = if dir == 1 && bez { p } else { small(rng, 6) };
            let m = if dir == 2 && bez { q } else { small(rng, 6) };
            let flat = gen_cpts(rng, (n + 1) * (m + 1));
            let net = flat.chunks(m + 1).map(<[[f64; 4]]>::to_vec).collect();
            let u: Vec<f64> = (0..n + p + 2).map(|k| k as f64).collect();
            let v: Vec<f64> = (0..m + q + 2).map(|k| rng.uniform(0.0, 1.0) + k as f64).collect();
            Inputs::SrfExtend {
                dir,
                whr: 1 + rng.below(2) as i32,
                rev: rng.chance(0.5),
                in_place: rng.chance(0.3),
                sur: SrfIn::Inline(InlineSrf {
                    net,
                    p,
                    q,
                    u,
                    v,
                    used: None,
                }),
            }
        }
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "nlib.bezier"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        serde_json::to_value(gen_case(rng)).ok()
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
