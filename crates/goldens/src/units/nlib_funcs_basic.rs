// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `nlib.funcs_basic`: scalar B-spline curve and surface functions
//! (`NL_CFUN`, `NL_SFUN`): accessors, storage sizing, compaction, curve evaluation
//! and derivatives, surface evaluation.
//!
//! Ported from upstream
//! `source/SMLib/src/NL_FuncsBasic.cpp`; checked against its golden. Rust: `solidcore::nurbs::funcs_basic`.
//!
//! Each case runs one *op* (`inputs.op`, a group of upstream calls). Both sides
//! produce the same flat record of doubles, split into keys by [`to_output`].
//! Statuses are inlined: `0` ok, else the `NL_*_ERR` number (`-1` on the Rust side
//! for a non-NLib error, which never matches). Outputs upstream leaves unwritten are
//! NaN on both sides. A curve function is dumped as `dims = [n, p, m]`, the values
//! in use and the knots in use; a surface function as `dims = [n, m, p, q, r, s]`,
//! the values in use (row-major), `u` and `v`.
//!
//! A function input holds its storage (`values`, knot arrays), degree(s) and
//! optional indices in use below the storage (`used`). Every run has at least
//! [`MIN_GENERATED`] generated cases.

use serde_json::Value;

use solidcore::error::nurbs::nlib_number;
use solidcore::nurbs::funcs_basic::{CurveFunction, SurfaceFunction};
use solidcore::nurbs::knots::Side;
use solidcore::{Result as SolidResult};

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::util::flag;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 3000;

/// `nlib.funcs_basic` runner.
pub struct Runner;

/// `NL_LEFT` / `NL_RIGHT`.
#[derive(Debug, Clone, Copy)]
enum Flag {
    Left,
    Right,
}

impl ::serde::Serialize for Flag {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Flag::Left => __serializer.serialize_unit_variant("Flag", 0, "left"),
            Flag::Right => __serializer.serialize_unit_variant("Flag", 1, "right"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Flag {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["left", "right"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "left" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Flag::Left)
            }
            "right" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Flag::Right)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

impl Flag {
    fn side(self) -> Side {
        match self {
            Flag::Left => Side::Left,
            Flag::Right => Side::Right,
        }
    }

}

/// A curve function: storage plus optional indices in use `[n, m]`.
#[derive(Debug, Clone)]
struct CrvIn {
    values: Vec<f64>,
    p: usize,
    knots: Vec<f64>,
    used: Option<[usize; 2]>,
}

impl ::serde::Serialize for CrvIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CrvIn", 3 + usize::from(!Option::is_none(&self.used)))?;
        __state.serialize_field("values", &self.values)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("knots", &self.knots)?;
        if !Option::is_none(&self.used) {
            __state.serialize_field("used", &self.used)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CrvIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["values", "p", "knots", "used"];
        let mut values = None;
        let mut p = None;
        let mut knots = None;
        let mut used = None;
        for __entry in ::serde::de::fields(__content, "struct CrvIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "values" => ::serde::de::set(&mut values, "values", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                "used" => ::serde::de::set(&mut used, "used", __value)?,
                _ => {}
            }
        }
        Ok(CrvIn {
            values: ::serde::de::required(values, "values")?,
            p: ::serde::de::required(p, "p")?,
            knots: ::serde::de::required(knots, "knots")?,
            used: used.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["values", "p", "knots", "used"]))
    }
}

/// A surface function: storage plus optional indices in use `[n, m, r, s]`.
#[derive(Debug, Clone)]
struct SrfIn {
    values: Vec<Vec<f64>>,
    p: usize,
    q: usize,
    u: Vec<f64>,
    v: Vec<f64>,
    used: Option<[usize; 4]>,
}

impl ::serde::Serialize for SrfIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SrfIn", 5 + usize::from(!Option::is_none(&self.used)))?;
        __state.serialize_field("values", &self.values)?;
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

impl<'de> ::serde::Deserialize<'de> for SrfIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["values", "p", "q", "u", "v", "used"];
        let mut values = None;
        let mut p = None;
        let mut q = None;
        let mut u = None;
        let mut v = None;
        let mut used = None;
        for __entry in ::serde::de::fields(__content, "struct SrfIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "values" => ::serde::de::set(&mut values, "values", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "q" => ::serde::de::set(&mut q, "q", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                "used" => ::serde::de::set(&mut used, "used", __value)?,
                _ => {}
            }
        }
        Ok(SrfIn {
            values: ::serde::de::required(values, "values")?,
            p: ::serde::de::required(p, "p")?,
            q: ::serde::de::required(q, "q")?,
            u: ::serde::de::required(u, "u")?,
            v: ::serde::de::required(v, "v")?,
            used: used.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["values", "p", "q", "u", "v", "used"]))
    }
}

#[derive(Debug, Clone)]
struct CrvPt {
    u: f64,
    flag: Flag,
}

impl ::serde::Serialize for CrvPt {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CrvPt", 2)?;
        __state.serialize_field("u", &self.u)?;
        __state.serialize_field("flag", &self.flag)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CrvPt {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["u", "flag"];
        let mut u = None;
        let mut flag = None;
        for __entry in ::serde::de::fields(__content, "struct CrvPt", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "flag" => ::serde::de::set(&mut flag, "flag", __value)?,
                _ => {}
            }
        }
        Ok(CrvPt {
            u: ::serde::de::required(u, "u")?,
            flag: ::serde::de::required(flag, "flag")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["u", "flag"]))
    }
}

#[derive(Debug, Clone)]
struct SrfPt {
    u: f64,
    v: f64,
    ufl: Flag,
    vfl: Flag,
}

impl ::serde::Serialize for SrfPt {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SrfPt", 4)?;
        __state.serialize_field("u", &self.u)?;
        __state.serialize_field("v", &self.v)?;
        __state.serialize_field("ufl", &self.ufl)?;
        __state.serialize_field("vfl", &self.vfl)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SrfPt {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["u", "v", "ufl", "vfl"];
        let mut u = None;
        let mut v = None;
        let mut ufl = None;
        let mut vfl = None;
        for __entry in ::serde::de::fields(__content, "struct SrfPt", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                "ufl" => ::serde::de::set(&mut ufl, "ufl", __value)?,
                "vfl" => ::serde::de::set(&mut vfl, "vfl", __value)?,
                _ => {}
            }
        }
        Ok(SrfPt {
            u: ::serde::de::required(u, "u")?,
            v: ::serde::de::required(v, "v")?,
            ufl: ::serde::de::required(ufl, "ufl")?,
            vfl: ::serde::de::required(vfl, "vfl")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["u", "v", "ufl", "vfl"]))
    }
}

/// Curve modifications; `idx` is `[n, p, m]`.
#[derive(Debug, Clone)]
enum CrvKind {
    Compact,
    SetSize { idx: [usize; 3] },
    SetPtrs { values: Vec<f64>, knots: Vec<f64> },
    SizeArrays { idx: [usize; 3] },
    SizeArraysNull { idx: [usize; 3] },
}

impl ::serde::Serialize for CrvKind {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CrvKind::Compact => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvKind", 1)?;
                __state.serialize_field("kind", &"compact")?;
                __state.end()
            }
            CrvKind::SetSize { idx } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvKind", 2)?;
                __state.serialize_field("kind", &"set_size")?;
                __state.serialize_field("idx", idx)?;
                __state.end()
            }
            CrvKind::SetPtrs { values, knots } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvKind", 3)?;
                __state.serialize_field("kind", &"set_ptrs")?;
                __state.serialize_field("values", values)?;
                __state.serialize_field("knots", knots)?;
                __state.end()
            }
            CrvKind::SizeArrays { idx } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvKind", 2)?;
                __state.serialize_field("kind", &"size_arrays")?;
                __state.serialize_field("idx", idx)?;
                __state.end()
            }
            CrvKind::SizeArraysNull { idx } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvKind", 2)?;
                __state.serialize_field("kind", &"size_arrays_null")?;
                __state.serialize_field("idx", idx)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CrvKind {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["compact", "set_size", "set_ptrs", "size_arrays", "size_arrays_null"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum CrvKind", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "compact" => Ok(CrvKind::Compact),
            "set_size" => {
                const __FIELDS: &[&str] = &["idx"];
                let mut idx = None;
                for __entry in ::serde::de::fields(__content, "struct variant CrvKind::SetSize", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        _ => {}
                    }
                }
                Ok(CrvKind::SetSize {
                    idx: ::serde::de::required(idx, "idx")?,
                })
            }
            "set_ptrs" => {
                const __FIELDS: &[&str] = &["values", "knots"];
                let mut values = None;
                let mut knots = None;
                for __entry in ::serde::de::fields(__content, "struct variant CrvKind::SetPtrs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "values" => ::serde::de::set(&mut values, "values", __value)?,
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        _ => {}
                    }
                }
                Ok(CrvKind::SetPtrs {
                    values: ::serde::de::required(values, "values")?,
                    knots: ::serde::de::required(knots, "knots")?,
                })
            }
            "size_arrays" => {
                const __FIELDS: &[&str] = &["idx"];
                let mut idx = None;
                for __entry in ::serde::de::fields(__content, "struct variant CrvKind::SizeArrays", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        _ => {}
                    }
                }
                Ok(CrvKind::SizeArrays {
                    idx: ::serde::de::required(idx, "idx")?,
                })
            }
            "size_arrays_null" => {
                const __FIELDS: &[&str] = &["idx"];
                let mut idx = None;
                for __entry in ::serde::de::fields(__content, "struct variant CrvKind::SizeArraysNull", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        _ => {}
                    }
                }
                Ok(CrvKind::SizeArraysNull {
                    idx: ::serde::de::required(idx, "idx")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// Surface modifications; `idx` is `[n, m, p, q, r, s]`.
#[derive(Debug, Clone)]
enum SrfKind {
    SetSize { idx: [usize; 6] },
    SizeArrays { idx: [usize; 6] },
    SizeArraysNull { idx: [usize; 6] },
}

impl ::serde::Serialize for SrfKind {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SrfKind::SetSize { idx } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("SrfKind", 2)?;
                __state.serialize_field("kind", &"set_size")?;
                __state.serialize_field("idx", idx)?;
                __state.end()
            }
            SrfKind::SizeArrays { idx } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("SrfKind", 2)?;
                __state.serialize_field("kind", &"size_arrays")?;
                __state.serialize_field("idx", idx)?;
                __state.end()
            }
            SrfKind::SizeArraysNull { idx } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("SrfKind", 2)?;
                __state.serialize_field("kind", &"size_arrays_null")?;
                __state.serialize_field("idx", idx)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SrfKind {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["set_size", "size_arrays", "size_arrays_null"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum SrfKind", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "set_size" => {
                const __FIELDS: &[&str] = &["idx"];
                let mut idx = None;
                for __entry in ::serde::de::fields(__content, "struct variant SrfKind::SetSize", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        _ => {}
                    }
                }
                Ok(SrfKind::SetSize {
                    idx: ::serde::de::required(idx, "idx")?,
                })
            }
            "size_arrays" => {
                const __FIELDS: &[&str] = &["idx"];
                let mut idx = None;
                for __entry in ::serde::de::fields(__content, "struct variant SrfKind::SizeArrays", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        _ => {}
                    }
                }
                Ok(SrfKind::SizeArrays {
                    idx: ::serde::de::required(idx, "idx")?,
                })
            }
            "size_arrays_null" => {
                const __FIELDS: &[&str] = &["idx"];
                let mut idx = None;
                for __entry in ::serde::de::fields(__content, "struct variant SrfKind::SizeArraysNull", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "idx" => ::serde::de::set(&mut idx, "idx", __value)?,
                        _ => {}
                    }
                }
                Ok(SrfKind::SizeArraysNull {
                    idx: ::serde::de::required(idx, "idx")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    CrvEval {
        crv: CrvIn,
        der: usize,
        params: Vec<CrvPt>,
    },
    CrvInspect {
        crv: CrvIn,
        sized: [usize; 2],
    },
    CrvModify {
        crv: CrvIn,
        kind: CrvKind,
    },
    SrfEval {
        srf: SrfIn,
        params: Vec<SrfPt>,
    },
    SrfInspect {
        srf: SrfIn,
        sized: [usize; 4],
    },
    SrfModify {
        srf: SrfIn,
        kind: SrfKind,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::CrvEval { crv, der, params } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"crv_eval")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("der", der)?;
                __state.serialize_field("params", params)?;
                __state.end()
            }
            Inputs::CrvInspect { crv, sized } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"crv_inspect")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("sized", sized)?;
                __state.end()
            }
            Inputs::CrvModify { crv, kind } => {
                use ::serde::ser::SerializeMap as _;
                let mut __state = __serializer.serialize_map(None)?;
                __state.serialize_entry(&"op", &"crv_modify")?;
                __state.serialize_entry(&"crv", crv)?;
                {
                    ::serde::Serialize::serialize(kind, ::serde::__private::FlatSerializer(&mut __state))?;
                }
                __state.end()
            }
            Inputs::SrfEval { srf, params } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"srf_eval")?;
                __state.serialize_field("srf", srf)?;
                __state.serialize_field("params", params)?;
                __state.end()
            }
            Inputs::SrfInspect { srf, sized } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"srf_inspect")?;
                __state.serialize_field("srf", srf)?;
                __state.serialize_field("sized", sized)?;
                __state.end()
            }
            Inputs::SrfModify { srf, kind } => {
                use ::serde::ser::SerializeMap as _;
                let mut __state = __serializer.serialize_map(None)?;
                __state.serialize_entry(&"op", &"srf_modify")?;
                __state.serialize_entry(&"srf", srf)?;
                {
                    ::serde::Serialize::serialize(kind, ::serde::__private::FlatSerializer(&mut __state))?;
                }
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["crv_eval", "crv_inspect", "crv_modify", "srf_eval", "srf_inspect", "srf_modify"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "crv_eval" => {
                const __FIELDS: &[&str] = &["crv", "der", "params"];
                let mut crv = None;
                let mut der = None;
                let mut params = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CrvEval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "der" => ::serde::de::set(&mut der, "der", __value)?,
                        "params" => ::serde::de::set(&mut params, "params", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CrvEval {
                    crv: ::serde::de::required(crv, "crv")?,
                    der: ::serde::de::required(der, "der")?,
                    params: ::serde::de::required(params, "params")?,
                })
            }
            "crv_inspect" => {
                const __FIELDS: &[&str] = &["crv", "sized"];
                let mut crv = None;
                let mut sized = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CrvInspect", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "sized" => ::serde::de::set(&mut sized, "sized", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CrvInspect {
                    crv: ::serde::de::required(crv, "crv")?,
                    sized: ::serde::de::required(sized, "sized")?,
                })
            }
            "crv_modify" => {
                const __FIELDS: &[&str] = &["crv"];
                let mut crv = None;
                let mut __rest: Vec<(String, ::serde::de::Content)> = Vec::new();
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CrvModify", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        _ => __rest.push((__key, __value.held())),
                    }
                }
                let kind = ::serde::Deserialize::from_flat(&mut __rest).map_err(::serde::de::ContentError::buffered)?;
                Ok(Inputs::CrvModify {
                    crv: ::serde::de::required(crv, "crv")?,
                    kind,
                })
            }
            "srf_eval" => {
                const __FIELDS: &[&str] = &["srf", "params"];
                let mut srf = None;
                let mut params = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SrfEval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "srf" => ::serde::de::set(&mut srf, "srf", __value)?,
                        "params" => ::serde::de::set(&mut params, "params", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SrfEval {
                    srf: ::serde::de::required(srf, "srf")?,
                    params: ::serde::de::required(params, "params")?,
                })
            }
            "srf_inspect" => {
                const __FIELDS: &[&str] = &["srf", "sized"];
                let mut srf = None;
                let mut sized = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SrfInspect", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "srf" => ::serde::de::set(&mut srf, "srf", __value)?,
                        "sized" => ::serde::de::set(&mut sized, "sized", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SrfInspect {
                    srf: ::serde::de::required(srf, "srf")?,
                    sized: ::serde::de::required(sized, "sized")?,
                })
            }
            "srf_modify" => {
                const __FIELDS: &[&str] = &["srf"];
                let mut srf = None;
                let mut __rest: Vec<(String, ::serde::de::Content)> = Vec::new();
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SrfModify", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "srf" => ::serde::de::set(&mut srf, "srf", __value)?,
                        _ => __rest.push((__key, __value.held())),
                    }
                }
                let kind = ::serde::Deserialize::from_flat(&mut __rest).map_err(::serde::de::ContentError::buffered)?;
                Ok(Inputs::SrfModify {
                    srf: ::serde::de::required(srf, "srf")?,
                    kind,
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

// ---- function inputs --------------------------------------------------------------

/// Storage `[N, M]` and indices in use `[n, m]` of a curve function.
fn crv_shape(c: &CrvIn) -> Result<([usize; 2], [usize; 2]), HarnessError> {
    let big_n = c.values.len().checked_sub(1).ok_or_else(|| harness("empty values"))?;
    let big_m = c.knots.len().checked_sub(1).ok_or_else(|| harness("empty knots"))?;
    let big = [big_n, big_m];
    let used = c.used.unwrap_or(big);
    if used.iter().zip(&big).any(|(a, b)| a > b) {
        return Err(harness("indices in use above the storage"));
    }
    Ok((big, used))
}

/// Storage `[N, M, R, S]` and indices in use `[n, m, r, s]` of a surface function.
fn srf_shape(s: &SrfIn) -> Result<([usize; 4], [usize; 4]), HarnessError> {
    let big_n = s.values.len().checked_sub(1).ok_or_else(|| harness("empty values"))?;
    let cols = s.values.first().map_or(0, Vec::len);
    let big_m = cols.checked_sub(1).ok_or_else(|| harness("empty value row"))?;
    if s.values.iter().any(|r| r.len() != cols) {
        return Err(harness("value rows differ in length"));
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

fn build_crv(c: &CrvIn) -> Result<CurveFunction, HarnessError> {
    let (_, used) = crv_shape(c)?;
    CurveFunction::with_indices(c.values.clone(), used[0], c.p, c.knots.clone(), used[1])
        .map_err(|e| harness(format!("rust curve function: {e}")))
}

fn build_srf(s: &SrfIn) -> Result<SurfaceFunction, HarnessError> {
    let (_, used) = srf_shape(s)?;
    SurfaceFunction::with_indices(
        s.values.clone(),
        used[0],
        used[1],
        s.p,
        s.q,
        s.u.clone(),
        used[2],
        s.v.clone(),
        used[3],
    )
    .map_err(|e| harness(format!("rust surface function: {e}")))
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

fn split_crv_dump(flat: &[f64], at: &mut usize, mut out: Output) -> Result<Output, HarnessError> {
    let dims = take(flat, at, 3)?;
    let n = count(dims.first().copied().unwrap_or(f64::NAN))?;
    let m = count(dims.get(2).copied().unwrap_or(f64::NAN))?;
    out = out.values("dims", dims.to_vec());
    out = out.values("values", take(flat, at, n + 1)?.to_vec());
    Ok(out.values("knots", take(flat, at, m + 1)?.to_vec()))
}

fn split_srf_dump(flat: &[f64], at: &mut usize, mut out: Output) -> Result<Output, HarnessError> {
    let dims = take(flat, at, 6)?;
    let dim = |k: usize| count(dims.get(k).copied().unwrap_or(f64::NAN));
    let (n, m, r, s) = (dim(0)?, dim(1)?, dim(4)?, dim(5)?);
    out = out.values("dims", dims.to_vec());
    out = out.values("values", take(flat, at, (n + 1) * (m + 1))?.to_vec());
    out = out.values("u", take(flat, at, r + 1)?.to_vec());
    Ok(out.values("v", take(flat, at, s + 1)?.to_vec()))
}

fn to_output(i: &Inputs, flat: &[f64]) -> Result<Output, HarnessError> {
    let mut out = Output::new();
    let mut at = 0usize;
    match i {
        Inputs::CrvEval { der, params, .. } => {
            let (mut st_f, mut f, mut st_d, mut fd) = (vec![], vec![], vec![], vec![]);
            for _ in params {
                st_f.extend_from_slice(take(flat, &mut at, 1)?);
                f.extend_from_slice(take(flat, &mut at, 1)?);
                st_d.extend_from_slice(take(flat, &mut at, 1)?);
                fd.extend_from_slice(take(flat, &mut at, der + 1)?);
            }
            out = out
                .values("eval_status", st_f)
                .values("f", f)
                .values("derivs_status", st_d)
                .values("fd", fd);
        }
        Inputs::CrvInspect { .. } | Inputs::SrfInspect { .. } => {
            out = out
                .values("is_sized", take(flat, &mut at, 1)?.to_vec())
                .values("null_flags", take(flat, &mut at, 2)?.to_vec())
                .values("accessors", take(flat, &mut at, 10)?.to_vec());
            out = if matches!(i, Inputs::CrvInspect { .. }) {
                split_crv_dump(flat, &mut at, out)?
            } else {
                split_srf_dump(flat, &mut at, out)?
            };
        }
        Inputs::CrvModify { kind, .. } => {
            out = out.values("status", take(flat, &mut at, 1)?.to_vec());
            if let CrvKind::SizeArraysNull { .. } = kind {
                out = out
                    .values("dims", take(flat, &mut at, 3)?.to_vec())
                    .values("null", take(flat, &mut at, 1)?.to_vec());
            } else {
                out = split_crv_dump(flat, &mut at, out)?;
            }
        }
        Inputs::SrfEval { params, .. } => {
            let (mut st, mut f) = (vec![], vec![]);
            for _ in params {
                st.extend_from_slice(take(flat, &mut at, 1)?);
                f.extend_from_slice(take(flat, &mut at, 1)?);
            }
            out = out.values("status", st).values("f", f);
        }
        Inputs::SrfModify { kind, .. } => {
            out = out.values("status", take(flat, &mut at, 1)?.to_vec());
            if let SrfKind::SizeArraysNull { .. } = kind {
                out = out
                    .values("dims", take(flat, &mut at, 6)?.to_vec())
                    .values("null", take(flat, &mut at, 1)?.to_vec());
            } else {
                out = split_srf_dump(flat, &mut at, out)?;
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

/// `0` for `Ok`, the `NL_*_ERR` number for an NLib error, `-1` otherwise.
fn status<T>(r: &SolidResult<T>) -> f64 {
    match r {
        Ok(_) => 0.0,
        Err(e) if nlib_number(e).is_some() => f64::from(nlib_number(e).unwrap_or_default()),
        Err(_) => -1.0,
    }
}

fn dump_crv(o: &mut Vec<f64>, c: &CurveFunction) {
    let (n, m) = c.array_sizes();
    o.extend([n, c.degree(), m].map(|k| k as f64));
    o.extend_from_slice(c.values());
    o.extend_from_slice(c.knots());
}

fn dump_srf(o: &mut Vec<f64>, s: &SurfaceFunction) -> Result<(), HarnessError> {
    let (n, m, _, _) = s.array_sizes();
    let (p, q) = s.degrees();
    let (knu, knv) = s
        .knot_vectors()
        .map_err(|e| harness(format!("knot vectors: {e}")))?;
    o.extend([n, m, p, q, knu.last_index(), knv.last_index()].map(|k| k as f64));
    for row in s.rows() {
        o.extend_from_slice(row);
    }
    o.extend_from_slice(s.u_knots());
    o.extend_from_slice(s.v_knots());
    Ok(())
}

#[allow(clippy::too_many_lines)] // one arm per op, mirroring the shim
fn rust_flat(i: &Inputs) -> Result<Vec<f64>, HarnessError> {
    let mut o = Vec::new();
    match i {
        Inputs::CrvEval { crv, der, params } => {
            let c = build_crv(crv)?;
            for pt in params {
                let f = c.eval(pt.u, pt.flag.side());
                o.push(status(&f));
                o.push(f.unwrap_or(f64::NAN));
                let d = c.derivs(pt.u, pt.flag.side(), *der);
                o.push(status(&d));
                match d {
                    Ok(v) => {
                        if v.len() != der + 1 {
                            return Err(harness("derivs: wrong length"));
                        }
                        o.extend(v);
                    }
                    Err(_) => o.extend(std::iter::repeat_n(f64::NAN, der + 1)),
                }
            }
        }
        Inputs::CrvInspect { crv, sized } => {
            let c = build_crv(crv)?;
            o.push(status(&c.is_sized(sized[0], sized[1])));
            let none: Option<CurveFunction> = None;
            o.push(flag(false)); // a built function is never NULL
            o.push(flag(none.is_none()));
            let (n, m) = c.array_sizes();
            let knt = c
                .knot_vector()
                .map_err(|e| harness(format!("knot vector: {e}")))?;
            o.extend([n, m, c.degree(), c.n(), c.degree(), knt.last_index(), c.m(), knt.last_index()].map(|k| k as f64));
            o.push(c.values().first().copied().unwrap_or(f64::NAN));
            o.push(knt.knots().first().copied().unwrap_or(f64::NAN));
            dump_crv(&mut o, &c);
        }
        Inputs::CrvModify { crv, kind } => {
            let mut c = build_crv(crv)?;
            let st = match kind {
                CrvKind::Compact => {
                    c.compact();
                    0.0
                }
                CrvKind::SetSize { idx } => status(&c.set_size_indices(idx[0], idx[1], idx[2])),
                CrvKind::SetPtrs { values, knots } => status(&c.set_arrays(values.clone(), knots.clone())),
                CrvKind::SizeArrays { idx } => {
                    let mut slot = Some(c);
                    let st = status(&CurveFunction::size_arrays(&mut slot, idx[0], idx[1], idx[2]));
                    c = slot.ok_or_else(|| harness("size_arrays left None"))?;
                    st
                }
                CrvKind::SizeArraysNull { idx } => {
                    let mut slot = None;
                    let r = CurveFunction::size_arrays(&mut slot, idx[0], idx[1], idx[2]);
                    o.push(status(&r));
                    let c = slot.as_ref().ok_or_else(|| harness("size_arrays left None"))?;
                    let (n, m) = c.array_sizes();
                    o.extend([n, c.degree(), m].map(|k| k as f64));
                    o.push(flag(slot.is_none()));
                    return Ok(o);
                }
            };
            o.push(st);
            dump_crv(&mut o, &c);
        }
        Inputs::SrfEval { srf, params } => {
            let s = build_srf(srf)?;
            for pt in params {
                let f = s.eval(pt.u, pt.v, pt.ufl.side(), pt.vfl.side());
                o.push(status(&f));
                o.push(f.unwrap_or(f64::NAN));
            }
        }
        Inputs::SrfInspect { srf, sized } => {
            let s = build_srf(srf)?;
            o.push(status(&s.is_sized(sized[0], sized[1], sized[2], sized[3])));
            let none: Option<SurfaceFunction> = None;
            o.push(flag(false)); // a built function is never NULL
            o.push(flag(none.is_none()));
            let (n, m, r, ss) = s.array_sizes();
            let (p, q) = s.degrees();
            let rows = s.rows().count().saturating_sub(1);
            let cols = s.rows().next().map_or(0, <[f64]>::len).saturating_sub(1);
            let (knu, knv) = s
                .knot_vectors()
                .map_err(|e| harness(format!("knot vectors: {e}")))?;
            o.extend([n, m, r, ss, rows, cols, p, q, knu.last_index(), knv.last_index()].map(|k| k as f64));
            dump_srf(&mut o, &s)?;
        }
        Inputs::SrfModify { srf, kind } => {
            let mut s = build_srf(srf)?;
            let st = match kind {
                SrfKind::SetSize { idx } => {
                    status(&s.set_size_indices(idx[0], idx[1], idx[2], idx[3], idx[4], idx[5]))
                }
                SrfKind::SizeArrays { idx } => {
                    let mut slot = Some(s);
                    let st = status(&SurfaceFunction::size_arrays(
                        &mut slot, idx[0], idx[1], idx[2], idx[3], idx[4], idx[5],
                    ));
                    s = slot.ok_or_else(|| harness("size_arrays left None"))?;
                    st
                }
                SrfKind::SizeArraysNull { idx } => {
                    let mut slot = None;
                    let r = SurfaceFunction::size_arrays(&mut slot, idx[0], idx[1], idx[2], idx[3], idx[4], idx[5]);
                    o.push(status(&r));
                    let s = slot.as_ref().ok_or_else(|| harness("size_arrays left None"))?;
                    let (n, m, r, ss) = s.array_sizes();
                    let (p, q) = s.degrees();
                    o.extend([n, m, p, q, r, ss].map(|k| k as f64));
                    o.push(flag(slot.is_none()));
                    return Ok(o);
                }
            };
            o.push(st);
            dump_srf(&mut o, &s)?;
        }
    }
    Ok(o)
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    to_output(i, &rust_flat(i)?)
}

// ---- generation -------------------------------------------------------------------

fn value(rng: &mut Rng) -> f64 {
    match rng.below(10) {
        0 => 0.0,
        1 => rng.uniform(-1e4, 1e4),
        2 => rng.uniform(-1.0, 1.0) * 1e-6,
        3 => 1.0,
        _ => rng.uniform(-10.0, 10.0),
    }
}

/// `cnt` knots for degree `p`: clamped with sorted interior knots (sometimes with
/// repeated knots, of multiplicity up to `p + 2`), unclamped sorted, or (rarely)
/// unsorted.
fn knots(rng: &mut Rng, cnt: usize, p: usize) -> Vec<f64> {
    let (a, b) = match rng.below(5) {
        0 => (0.0, 1.0),
        1 => (rng.uniform(-5.0, 0.0), rng.uniform(0.5, 5.0)),
        2 => (rng.uniform(-100.0, 100.0), rng.uniform(100.0, 300.0)),
        3 => (0.0, rng.uniform(1e-6, 1e-3)),
        _ => (0.0, rng.uniform(0.1, 10.0)),
    };
    let style = rng.below(20);
    if style == 0 {
        return (0..cnt).map(|_| rng.uniform(a, b)).collect();
    }
    if style <= 2 {
        let mut k: Vec<f64> = (0..cnt).map(|_| rng.uniform(a, b)).collect();
        k.sort_by(f64::total_cmp);
        return k;
    }
    let mut k: Vec<f64> = (0..cnt)
        .map(|i| {
            if i <= p {
                a
            } else if i + p + 1 >= cnt {
                b
            } else if rng.chance(0.3) {
                // A "round" knot (repeats likely).
                a + (b - a) * (rng.below(4) as f64 + 1.0) / 5.0
            } else {
                rng.uniform(a, b)
            }
        })
        .collect();
    let lo = (p + 1).min(cnt);
    let hi = cnt.saturating_sub(p + 1).max(lo);
    if let Some(mid) = k.get_mut(lo..hi) {
        mid.sort_by(f64::total_cmp);
        if rng.chance(0.15) && !mid.is_empty() {
            // A run of equal knots (multiplicity up to p + 2, can exceed the degree).
            let at = rng.below(mid.len() as u64) as usize;
            let run = 1 + rng.below(p as u64 + 2) as usize;
            let x = mid.get(at).copied().unwrap_or(a);
            for y in mid.iter_mut().skip(at).take(run) {
                *y = x;
            }
            mid.sort_by(f64::total_cmp);
        }
    }
    k
}

/// Parameters for knots `k`: random inside, knots themselves, ends, just outside.
fn param(rng: &mut Rng, k: &[f64]) -> f64 {
    let a = k.first().copied().unwrap_or(0.0);
    let b = k.last().copied().unwrap_or(1.0);
    let lo = a.min(b);
    let hi = a.max(b);
    let w = (hi - lo).max(1e-9);
    match rng.below(10) {
        0..=3 => rng.uniform(lo, hi),
        4 | 5 => *rng.choose(k).unwrap_or(&a),
        6 => *rng.choose(&[a, b]).unwrap_or(&a),
        7 => {
            let x = *rng.choose(k).unwrap_or(&a);
            x + rng.uniform(-1.0, 1.0) * w * 1e-12
        }
        8 => *rng.choose(&[lo - w * 0.1, hi + w * 0.1, lo - 1e-14, hi + 1e-14]).unwrap_or(&lo),
        _ => rng.uniform(lo - 0.05 * w, hi + 0.05 * w),
    }
}

fn flag_of(rng: &mut Rng) -> Flag {
    if rng.chance(0.5) {
        Flag::Left
    } else {
        Flag::Right
    }
}

/// A curve function inside the evaluator domain (`m >= 2p+1`, storage covers
/// `m - p - 1`), with optional extra storage.
fn gen_crv(rng: &mut Rng, evaluable: bool) -> CrvIn {
    let p = match rng.below(10) {
        0 => 0,
        1..=6 => 1 + rng.below(3) as usize,
        _ => 4 + rng.below(if evaluable { 9 } else { 30 }) as usize,
    };
    let n = p + rng.below(8) as usize;
    let m = if rng.chance(0.85) {
        n + p + 1
    } else {
        // Knot count off the curve definition, within the evaluator domain.
        let lo = 2 * p + 1;
        let hi = n + p + 1 + 2;
        lo + rng.below((hi - lo) as u64 + 1) as usize
    };
    let mut values: Vec<f64> = (0..=n).map(|_| value(rng)).collect();
    let mut kn = knots(rng, m + 1, p);
    let mut used = None;
    // Value storage must reach m - p - 1 for evaluation.
    let need = (m + 1).saturating_sub(p + 1);
    while values.len() < need {
        values.push(value(rng));
    }
    let n = values.len() - 1;
    if rng.chance(0.25) {
        for _ in 0..rng.below(4) {
            values.push(value(rng));
        }
        for _ in 0..rng.below(4) {
            kn.push(rng.uniform(-9.0, 9.0));
        }
        used = Some([n, m]);
    }
    CrvIn {
        values,
        p,
        knots: kn,
        used,
    }
}

fn gen_srf(rng: &mut Rng, evaluable: bool) -> SrfIn {
    let deg = |rng: &mut Rng| match rng.below(10) {
        0 => 0,
        1..=7 => 1 + rng.below(3) as usize,
        _ => 4 + rng.below(if evaluable { 5 } else { 20 }) as usize,
    };
    let p = deg(rng);
    let q = deg(rng);
    let n = p + rng.below(5) as usize;
    let m = q + rng.below(5) as usize;
    let r = if rng.chance(0.9) { n + p + 1 } else { 2 * p + 1 + rng.below(n as u64 + 2) as usize };
    let s = if rng.chance(0.9) { m + q + 1 } else { 2 * q + 1 + rng.below(m as u64 + 2) as usize };
    let n = n.max(r.saturating_sub(p + 1));
    let m = m.max(s.saturating_sub(q + 1));
    let mut values: Vec<Vec<f64>> = (0..=n).map(|_| (0..=m).map(|_| value(rng)).collect()).collect();
    let mut u = knots(rng, r + 1, p);
    let mut v = knots(rng, s + 1, q);
    let mut used = None;
    if rng.chance(0.2) {
        let (en, em) = (rng.below(3) as usize, rng.below(3) as usize);
        for row in &mut values {
            for _ in 0..em {
                row.push(value(rng));
            }
        }
        for _ in 0..en {
            values.push((0..=m + em).map(|_| value(rng)).collect());
        }
        for _ in 0..rng.below(3) {
            u.push(rng.uniform(-9.0, 9.0));
        }
        for _ in 0..rng.below(3) {
            v.push(rng.uniform(-9.0, 9.0));
        }
        used = Some([n, m, r, s]);
    }
    SrfIn {
        values,
        p,
        q,
        u,
        v,
        used,
    }
}

fn crv_used(c: &CrvIn) -> [usize; 2] {
    c.used
        .unwrap_or_else(|| [c.values.len().saturating_sub(1), c.knots.len().saturating_sub(1)])
}

fn srf_storage(s: &SrfIn) -> [usize; 4] {
    [
        s.values.len().saturating_sub(1),
        s.values.first().map_or(0, Vec::len).saturating_sub(1),
        s.u.len().saturating_sub(1),
        s.v.len().saturating_sub(1),
    ]
}

fn srf_used(s: &SrfIn) -> [usize; 4] {
    s.used.unwrap_or_else(|| srf_storage(s))
}

/// An index near `k`: equal, below, or a little above.
fn near(rng: &mut Rng, k: usize) -> usize {
    match rng.below(3) {
        0 => k,
        1 => rng.below(k as u64 + 1) as usize,
        _ => rng.below(k as u64 + 4) as usize,
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    match rng.below(10) {
        0..=3 => {
            let crv = gen_crv(rng, true);
            let used = crv_used(&crv);
            let k_used = crv.knots.get(..=used[1]).unwrap_or(&crv.knots).to_vec();
            let der = rng.below(crv.p as u64 + 3) as usize;
            let params = (0..=rng.below(12))
                .map(|_| CrvPt {
                    u: param(rng, &k_used),
                    flag: flag_of(rng),
                })
                .collect();
            Inputs::CrvEval { crv, der, params }
        }
        4 => {
            let crv = gen_crv(rng, false);
            let used = crv_used(&crv);
            Inputs::CrvInspect {
                sized: [near(rng, used[0]), near(rng, used[1])],
                crv,
            }
        }
        5 => {
            let crv = gen_crv(rng, false);
            let used = crv_used(&crv);
            let big = [crv.values.len() - 1, crv.knots.len() - 1];
            let kind = match rng.below(5) {
                0 => CrvKind::Compact,
                1 => CrvKind::SetSize {
                    idx: [
                        rng.below(big[0] as u64 + 1) as usize,
                        rng.below(8) as usize,
                        rng.below(big[1] as u64 + 1) as usize,
                    ],
                },
                2 => {
                    let lf = used[0] + 1 + rng.below(3) as usize;
                    let lu = used[1] + 1 + rng.below(3) as usize;
                    CrvKind::SetPtrs {
                        values: (0..lf).map(|_| value(rng)).collect(),
                        knots: (0..lu).map(|_| rng.uniform(-5.0, 5.0)).collect(),
                    }
                }
                3 => CrvKind::SizeArrays {
                    idx: [near(rng, used[0]), rng.below(8) as usize, near(rng, used[1])],
                },
                _ => CrvKind::SizeArraysNull {
                    idx: [rng.below(40) as usize, rng.below(8) as usize, rng.below(40) as usize],
                },
            };
            Inputs::CrvModify { crv, kind }
        }
        6 | 7 => {
            let srf = gen_srf(rng, true);
            let used = srf_used(&srf);
            let u_used = srf.u.get(..=used[2]).unwrap_or(&srf.u).to_vec();
            let v_used = srf.v.get(..=used[3]).unwrap_or(&srf.v).to_vec();
            let params = (0..=rng.below(12))
                .map(|_| SrfPt {
                    u: param(rng, &u_used),
                    v: param(rng, &v_used),
                    ufl: flag_of(rng),
                    vfl: flag_of(rng),
                })
                .collect();
            Inputs::SrfEval { srf, params }
        }
        8 => {
            let srf = gen_srf(rng, false);
            let used = srf_used(&srf);
            Inputs::SrfInspect {
                sized: [
                    near(rng, used[0]),
                    near(rng, used[1]),
                    near(rng, used[2]),
                    near(rng, used[3]),
                ],
                srf,
            }
        }
        _ => {
            let srf = gen_srf(rng, false);
            let used = srf_used(&srf);
            let big = srf_storage(&srf);
            let kind = match rng.below(3) {
                0 => SrfKind::SetSize {
                    idx: [
                        rng.below(big[0] as u64 + 1) as usize,
                        rng.below(big[1] as u64 + 1) as usize,
                        rng.below(6) as usize,
                        rng.below(6) as usize,
                        rng.below(big[2] as u64 + 1) as usize,
                        rng.below(big[3] as u64 + 1) as usize,
                    ],
                },
                1 => SrfKind::SizeArrays {
                    idx: [
                        near(rng, used[0]),
                        near(rng, used[1]),
                        rng.below(6) as usize,
                        rng.below(6) as usize,
                        near(rng, used[2]),
                        near(rng, used[3]),
                    ],
                },
                _ => SrfKind::SizeArraysNull {
                    idx: [
                        rng.below(12) as usize,
                        rng.below(12) as usize,
                        rng.below(6) as usize,
                        rng.below(6) as usize,
                        rng.below(20) as usize,
                        rng.below(20) as usize,
                    ],
                },
            };
            Inputs::SrfModify { srf, kind }
        }
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "nlib.funcs_basic"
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
