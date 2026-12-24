// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `nlib.crv_tool_p1`: NLib curve tools (knot insertion, refinement
//! and removal, removal error bound, splitting, segment extraction, Bezier
//! decomposition, degree elevation).
//!
//! Ported from upstream
//! `source/SMLib/src/NL_CrvTool.cpp`; checked against its golden. Rust: `solidcore::nurbs::crv_tool::p1`
//! (methods on `solidcore::nurbs::crv_basic::Curve`).
//!
//! Each case runs one routine (`inputs.op`) on one curve. Both sides produce the same
//! flat record of doubles, split into keys by [`to_output`]: `status` (`0` ok, else
//! the `NL_*_ERR` number; `-1` on the Rust side for a non-NLib error, which never
//! matches), then on success the outputs: a curve is `dims = [n, p, m]`, the control
//! points in use (`cpts`, x y z w) and the knots in use (`u`). The C++ side may run
//! the routine in place (`inplace`, output curve == input curve); the Rust side has a
//! single form.
//!
//! A curve input is inline (`cpts` `[x, y, z, w]`, degree `p`, knots `u`) or an
//! upstream `.smc` file (`{"smc": {"$upstream_file": "curve0.smc"}}`, read here as
//! `N_CrvReadFromFilePtr` does). Every run has at least [`MIN_GENERATED`] generated cases.

use serde::{Deserialize, Serialize};
use serde_json::Value;

use solidcore::error::nurbs::nlib_number;
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::math::{CPoint, NOW, NOZ};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

#[path = "fixtures/nlib_crv_tool_p1_smc.rs"]
mod smc;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 2000;

/// `nlib.crv_tool_p1` runner.
pub struct Runner;

/// An inline curve.
#[derive(Debug, Clone)]
struct InlineCrv {
    cpts: Vec<[f64; 4]>,
    p: usize,
    u: Vec<f64>,
}

impl ::serde::Serialize for InlineCrv {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("InlineCrv", 3)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("u", &self.u)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for InlineCrv {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["cpts", "p", "u"];
        let mut cpts = None;
        let mut p = None;
        let mut u = None;
        for __entry in ::serde::de::fields(__content, "struct InlineCrv", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                _ => {}
            }
        }
        Ok(InlineCrv {
            cpts: ::serde::de::required(cpts, "cpts")?,
            p: ::serde::de::required(p, "p")?,
            u: ::serde::de::required(u, "u")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["cpts", "p", "u"]))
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

/// A parameter: a value, or `{"knot": i}` for the curve's knot `U[i]` (lets
/// fixtures name knots of `.smc` files exactly; JSON text need not round-trip).
#[derive(Debug, Clone, Copy)]
enum Param {
    /// The parameter value.
    Value(f64),
    /// Knot `U[knot]` of the case's curve.
    Knot { knot: usize },
}

impl ::serde::Serialize for Param {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Param::Value(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
            Param::Knot { knot } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Param", 1)?;
                __state.serialize_field("knot", knot)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Param {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __value(__content: ::serde::de::Content) -> ::std::result::Result<Param, ::serde::de::ContentError> {
            Ok(Param::Value(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __value(__content.clone()) {
            return Ok(__value);
        }
        fn __knot(__content: ::serde::de::Content) -> ::std::result::Result<Param, ::serde::de::ContentError> {
            const __FIELDS: &[&str] = &["knot"];
            let mut knot = None;
            for __entry in ::serde::de::fields(__content, "struct variant Param::Knot", __FIELDS)? {
                let (__key, __value) = __entry?;
                match __key.as_str() {
                    "knot" => ::serde::de::set(&mut knot, "knot", __value)?,
                    _ => {}
                }
            }
            Ok(Param::Knot {
                knot: ::serde::de::required(knot, "knot")?,
            })
        }
        if let Ok(__value) = __knot(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("Param"))
    }
}

impl Param {
    fn get(self, c: &InlineCrv) -> Result<f64, HarnessError> {
        match self {
            Param::Value(v) => Ok(v),
            Param::Knot { knot } => c
                .u
                .get(knot)
                .copied()
                .ok_or_else(|| harness(format!("no knot {knot}"))),
        }
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    InsertKnot {
        crv: CrvIn,
        u: Param,
        r: usize,
        inplace: bool,
    },
    Split {
        crv: CrvIn,
        u: Param,
    },
    DecomposeBez {
        crv: CrvIn,
    },
    Refine {
        crv: CrvIn,
        x: Vec<Param>,
        inplace: bool,
    },
    ExtractSeg {
        crv: CrvIn,
        ul: Param,
        ur: Param,
        inplace: bool,
    },
    RemoveKnot {
        crv: CrvIn,
        u: Param,
        nu: usize,
        tol: f64,
        inplace: bool,
    },
    MaxErr {
        crv: CrvIn,
        r: usize,
        s: usize,
    },
    Elevate {
        crv: CrvIn,
        t: usize,
        inplace: bool,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::InsertKnot { crv, u, r, inplace } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"insert_knot")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("r", r)?;
                __state.serialize_field("inplace", inplace)?;
                __state.end()
            }
            Inputs::Split { crv, u } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"split")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.end()
            }
            Inputs::DecomposeBez { crv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"decompose_bez")?;
                __state.serialize_field("crv", crv)?;
                __state.end()
            }
            Inputs::Refine { crv, x, inplace } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"refine")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("inplace", inplace)?;
                __state.end()
            }
            Inputs::ExtractSeg { crv, ul, ur, inplace } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"extract_seg")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("ul", ul)?;
                __state.serialize_field("ur", ur)?;
                __state.serialize_field("inplace", inplace)?;
                __state.end()
            }
            Inputs::RemoveKnot { crv, u, nu, tol, inplace } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"remove_knot")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("nu", nu)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("inplace", inplace)?;
                __state.end()
            }
            Inputs::MaxErr { crv, r, s } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"max_err")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("r", r)?;
                __state.serialize_field("s", s)?;
                __state.end()
            }
            Inputs::Elevate { crv, t, inplace } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"elevate")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("inplace", inplace)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["insert_knot", "split", "decompose_bez", "refine", "extract_seg", "remove_knot", "max_err", "elevate"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "insert_knot" => {
                const __FIELDS: &[&str] = &["crv", "u", "r", "inplace"];
                let mut crv = None;
                let mut u = None;
                let mut r = None;
                let mut inplace = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::InsertKnot", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "r" => ::serde::de::set(&mut r, "r", __value)?,
                        "inplace" => ::serde::de::set(&mut inplace, "inplace", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::InsertKnot {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    r: ::serde::de::required(r, "r")?,
                    inplace: inplace.unwrap_or_default(),
                })
            }
            "split" => {
                const __FIELDS: &[&str] = &["crv", "u"];
                let mut crv = None;
                let mut u = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Split", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Split {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                })
            }
            "decompose_bez" => {
                const __FIELDS: &[&str] = &["crv"];
                let mut crv = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::DecomposeBez", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::DecomposeBez {
                    crv: ::serde::de::required(crv, "crv")?,
                })
            }
            "refine" => {
                const __FIELDS: &[&str] = &["crv", "x", "inplace"];
                let mut crv = None;
                let mut x = None;
                let mut inplace = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Refine", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "inplace" => ::serde::de::set(&mut inplace, "inplace", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Refine {
                    crv: ::serde::de::required(crv, "crv")?,
                    x: ::serde::de::required(x, "x")?,
                    inplace: inplace.unwrap_or_default(),
                })
            }
            "extract_seg" => {
                const __FIELDS: &[&str] = &["crv", "ul", "ur", "inplace"];
                let mut crv = None;
                let mut ul = None;
                let mut ur = None;
                let mut inplace = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ExtractSeg", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "ul" => ::serde::de::set(&mut ul, "ul", __value)?,
                        "ur" => ::serde::de::set(&mut ur, "ur", __value)?,
                        "inplace" => ::serde::de::set(&mut inplace, "inplace", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ExtractSeg {
                    crv: ::serde::de::required(crv, "crv")?,
                    ul: ::serde::de::required(ul, "ul")?,
                    ur: ::serde::de::required(ur, "ur")?,
                    inplace: inplace.unwrap_or_default(),
                })
            }
            "remove_knot" => {
                const __FIELDS: &[&str] = &["crv", "u", "nu", "tol", "inplace"];
                let mut crv = None;
                let mut u = None;
                let mut nu = None;
                let mut tol = None;
                let mut inplace = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::RemoveKnot", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "nu" => ::serde::de::set(&mut nu, "nu", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "inplace" => ::serde::de::set(&mut inplace, "inplace", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::RemoveKnot {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    nu: ::serde::de::required(nu, "nu")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    inplace: inplace.unwrap_or_default(),
                })
            }
            "max_err" => {
                const __FIELDS: &[&str] = &["crv", "r", "s"];
                let mut crv = None;
                let mut r = None;
                let mut s = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::MaxErr", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "r" => ::serde::de::set(&mut r, "r", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::MaxErr {
                    crv: ::serde::de::required(crv, "crv")?,
                    r: ::serde::de::required(r, "r")?,
                    s: ::serde::de::required(s, "s")?,
                })
            }
            "elevate" => {
                const __FIELDS: &[&str] = &["crv", "t", "inplace"];
                let mut crv = None;
                let mut t = None;
                let mut inplace = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Elevate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "inplace" => ::serde::de::set(&mut inplace, "inplace", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Elevate {
                    crv: ::serde::de::required(crv, "crv")?,
                    t: ::serde::de::required(t, "t")?,
                    inplace: inplace.unwrap_or_default(),
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

impl Inputs {
    fn crv(&self) -> &CrvIn {
        match self {
            Inputs::InsertKnot { crv, .. }
            | Inputs::Split { crv, .. }
            | Inputs::DecomposeBez { crv }
            | Inputs::Refine { crv, .. }
            | Inputs::ExtractSeg { crv, .. }
            | Inputs::RemoveKnot { crv, .. }
            | Inputs::MaxErr { crv, .. }
            | Inputs::Elevate { crv, .. } => crv,
        }
    }
}

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -----------------------------------------------------------------------

/// Reads an upstream `.smc` text file (as `N_CrvReadFromFilePtr`, without its
/// validity check and pruning): `n`, `p`, rational flag, dimension, `n+1` points
/// (`x y [z]`, or `wx wy [wz] w` when rational), `n+p+2` knots.
fn read_smc(path: &str) -> Result<InlineCrv, HarnessError> {
    let text = std::fs::read_to_string(path).map_err(|e| harness(format!("{path}: {e}")))?;
    let c = smc::decode(&text, path)?;
    Ok(InlineCrv {
        cpts: c.cpts,
        p: c.p,
        u: c.u,
    })
}

fn resolve(c: &CrvIn) -> Result<InlineCrv, HarnessError> {
    match c {
        CrvIn::File { smc } => read_smc(smc),
        CrvIn::Inline(c) => Ok(c.clone()),
    }
}

fn to_curve(c: &InlineCrv) -> Result<Curve, HarnessError> {
    let pw = c
        .cpts
        .iter()
        .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
        .collect();
    Curve::new(pw, c.p, c.u.clone()).map_err(|e| harness(format!("curve: {e}")))
}

// ---- records ----------------------------------------------------------------------

fn take<'a>(flat: &'a [f64], at: &mut usize, k: usize) -> Result<&'a [f64], HarnessError> {
    let part = at
        .checked_add(k)
        .and_then(|end| flat.get(*at..end))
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

/// Splits a curve dump starting at `at` into `<pfx>dims`, `<pfx>cpts`, `<pfx>u`.
fn split_dump(flat: &[f64], at: &mut usize, pfx: &str, mut out: Output) -> Result<Output, HarnessError> {
    let dims = take(flat, at, 3)?;
    let n = count(dims.first().copied().unwrap_or(f64::NAN))?;
    let m = count(dims.get(2).copied().unwrap_or(f64::NAN))?;
    out = out.values(&format!("{pfx}dims"), dims.to_vec());
    let c = take(flat, at, 4 * (n + 1))?;
    out = out.values(&format!("{pfx}cpts"), c.to_vec());
    let u = take(flat, at, m + 1)?;
    Ok(out.values(&format!("{pfx}u"), u.to_vec()))
}

fn to_output(i: &Inputs, flat: &[f64]) -> Result<Output, HarnessError> {
    let mut at = 0usize;
    let status = take(flat, &mut at, 1)?.to_vec();
    let ok = status == [0.0];
    let mut out = Output::new().values("status", status);
    if ok {
        match i {
            Inputs::InsertKnot { .. }
            | Inputs::Refine { .. }
            | Inputs::ExtractSeg { .. }
            | Inputs::Elevate { .. } => {
                out = split_dump(flat, &mut at, "", out)?;
            }
            Inputs::Split { .. } => {
                out = split_dump(flat, &mut at, "l_", out)?;
                out = split_dump(flat, &mut at, "r_", out)?;
            }
            Inputs::DecomposeBez { .. } => {
                let k = take(flat, &mut at, 1)?.to_vec();
                let n = count(k.first().copied().unwrap_or(f64::NAN))?;
                out = out.values("count", k);
                for s in 0..n {
                    out = split_dump(flat, &mut at, &format!("s{s}_"), out)?;
                }
            }
            Inputs::RemoveKnot { .. } => {
                out = out.values("removed", take(flat, &mut at, 1)?.to_vec());
                out = split_dump(flat, &mut at, "", out)?;
            }
            Inputs::MaxErr { .. } => {
                out = out.values("br", take(flat, &mut at, 1)?.to_vec());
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

fn dump(o: &mut Vec<f64>, c: &Curve) {
    o.extend([c.n() as f64, c.degree() as f64, c.m() as f64]);
    for pw in c.cpts() {
        o.extend(pw.to_array());
    }
    o.extend_from_slice(c.knots());
}

/// Status of a Rust error: the NLib number, `-1` for anything else.
fn status(e: &SolidError) -> f64 {
    match e {
        e if nlib_number(e).is_some() => f64::from(nlib_number(e).unwrap_or_default()),
        _ => -1.0,
    }
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let c = resolve(i.crv())?;
    let cur = to_curve(&c)?;
    let pv = |v: &Param| v.get(&c);
    // Parameters first, so a bad knot index is a harness error on both sides.
    let (u, ul, ur, x) = match i {
        Inputs::InsertKnot { u, .. } | Inputs::Split { u, .. } | Inputs::RemoveKnot { u, .. } => {
            (pv(u)?, 0.0, 0.0, Vec::new())
        }
        Inputs::ExtractSeg { ul, ur, .. } => (0.0, pv(ul)?, pv(ur)?, Vec::new()),
        Inputs::Refine { x, .. } => (0.0, 0.0, 0.0, x.iter().map(pv).collect::<Result<Vec<_>, _>>()?),
        _ => (0.0, 0.0, 0.0, Vec::new()),
    };
    let mut o = vec![0.0];
    let res: Result<(), SolidError> = (|| {
        match i {
            Inputs::InsertKnot { r, .. } => dump(&mut o, &cur.insert_knot(u, *r)?),
            Inputs::Split { .. } => {
                let (l, r) = cur.split(u)?;
                dump(&mut o, &l);
                dump(&mut o, &r);
            }
            Inputs::DecomposeBez { .. } => {
                let segs = cur.decompose_bez()?;
                o.push(segs.len() as f64);
                for s in &segs {
                    dump(&mut o, s);
                }
            }
            Inputs::Refine { .. } => dump(&mut o, &cur.refine(&x)?),
            Inputs::ExtractSeg { .. } => dump(&mut o, &cur.extract_seg(ul, ur)?),
            Inputs::RemoveKnot { nu, tol, .. } => {
                let r = cur.remove_knot(u, *nu, *tol)?;
                o.push(r.removed as f64);
                dump(&mut o, &r.curve);
            }
            Inputs::MaxErr { r, s, .. } => o.push(cur.remove_knot_max_err(*r, *s)?),
            Inputs::Elevate { t, .. } => dump(&mut o, &cur.elevate_degree(*t)?),
        }
        Ok(())
    })();
    match res {
        Ok(()) => to_output(i, &o),
        Err(e) => match Output::unported(&e) {
            Some(d) => Ok(d),
            None => to_output(i, &[status(&e)]),
        },
    }
}

// ---- generated cases --------------------------------------------------------------

/// A random clamped curve: degree 1..=5 (rarely up to 8), `n - p` interior knots
/// with multiplicities up to `p`, 2D or 3D, rational or not.
fn gen_crv(rng: &mut Rng) -> InlineCrv {
    let p = if rng.chance(0.1) {
        6 + rng.below(3) as usize
    } else {
        1 + rng.below(5) as usize
    };
    let n = p + rng.below(9) as usize;
    let (a, len) = if rng.chance(0.3) {
        (rng.below(5) as f64 - 2.0, 1.0 + rng.below(6) as f64)
    } else {
        (rng.uniform(-5.0, 5.0), rng.uniform(0.25, 10.0))
    };
    let b = a + len;
    let integral = rng.chance(0.3);
    // Distinct values strictly inside (a, b), each with multiplicity 1..=p.
    let mut inner: Vec<f64> = Vec::new();
    let mut used: Vec<f64> = Vec::new();
    let mut remaining = n - p;
    while remaining > 0 {
        let mut v = a + 0.5 * len;
        for attempt in 0..32 {
            v = if integral && attempt < 16 {
                a + len * (1.0 + rng.below(15) as f64) / 16.0
            } else {
                rng.uniform(a, b)
            };
            if v > a && v < b && !used.contains(&v) {
                break;
            }
        }
        if v <= a || v >= b || used.contains(&v) {
            break;
        }
        used.push(v);
        let mult = if rng.chance(0.25) {
            1 + rng.below(p.min(remaining) as u64) as usize
        } else {
            1
        };
        inner.extend(std::iter::repeat_n(v, mult));
        remaining -= mult;
    }
    inner.sort_by(f64::total_cmp);
    // Fewer interior knots than asked for (no distinct value found): fewer points.
    let n = p + inner.len();
    let mut u = vec![a; p + 1];
    u.extend(inner);
    u.extend(std::iter::repeat_n(b, p + 1));

    let three_d = rng.chance(0.8);
    let rational = rng.chance(0.3);
    let cpts = (0..=n)
        .map(|_| {
            let [x, y, z] = rng.point3(-10.0, 10.0);
            let w = if rational { rng.uniform(0.3, 3.0) } else { 1.0 };
            let z = if three_d { z * w } else { NOZ };
            [x * w, y * w, z, if rational { w } else { NOW }]
        })
        .collect();
    InlineCrv { cpts, p, u }
}

/// Distinct interior knots of `u` (degree `p`).
fn interior(c: &InlineCrv) -> Vec<f64> {
    let p = c.p;
    let mut v: Vec<f64> = c
        .u
        .get(p + 1..c.u.len() - p - 1)
        .unwrap_or(&[])
        .to_vec();
    v.dedup();
    v
}

/// A parameter for `c`: random interior, an interior knot, near a knot, or an end.
fn gen_param(rng: &mut Rng, c: &InlineCrv, ends: f64) -> f64 {
    let a = c.u.first().copied().unwrap_or(0.0);
    let b = c.u.last().copied().unwrap_or(1.0);
    let knots = interior(c);
    let roll = rng.unit();
    if roll < ends {
        if rng.chance(0.5) {
            a
        } else {
            b
        }
    } else if roll < ends + 0.25 && !knots.is_empty() {
        knots.get(rng.below(knots.len() as u64) as usize).copied().unwrap_or(a)
    } else if roll < ends + 0.35 {
        // Within (or just outside) the split snapping tolerance of a knot.
        let k = if knots.is_empty() {
            a
        } else {
            knots.get(rng.below(knots.len() as u64) as usize).copied().unwrap_or(a)
        };
        let d = (b - a) * rng.choose(&[1e-9, 5e-7, 2e-6]).copied().unwrap_or(1e-9);
        let v = if rng.chance(0.5) { k + d } else { k - d };
        v.clamp(a, b)
    } else {
        rng.uniform(a, b)
    }
}

/// `(r, s)`: last index and multiplicity of a random interior knot run of `c`.
fn knot_run(rng: &mut Rng, c: &InlineCrv) -> Option<(usize, usize)> {
    let p = c.p;
    let m = c.u.len() - 1;
    let mut runs = Vec::new();
    let mut r = p + 1;
    while r < m - p {
        let mut e = r;
        while e + 1 < m - p && c.u.get(e + 1) == c.u.get(r) {
            e += 1;
        }
        runs.push((e, e - r + 1));
        r = e + 1;
    }
    rng.choose(&runs).copied()
}

fn gen_case(rng: &mut Rng) -> Inputs {
    let crv = gen_crv(rng);
    let inplace = rng.chance(0.3);
    match rng.below(8) {
        0 => {
            let u = gen_param(rng, &crv, 0.05);
            let r = rng.below(crv.p as u64 + 2) as usize;
            Inputs::InsertKnot {
                crv: CrvIn::Inline(crv),
                u: Param::Value(u),
                r,
                inplace,
            }
        }
        1 => {
            let u = gen_param(rng, &crv, 0.05);
            Inputs::Split {
                crv: CrvIn::Inline(crv),
                u: Param::Value(u),
            }
        }
        2 => Inputs::DecomposeBez {
            crv: CrvIn::Inline(crv),
        },
        3 => {
            let k = 1 + rng.below(6) as usize;
            let mut x: Vec<f64> = (0..k).map(|_| gen_param(rng, &crv, 0.0)).collect();
            if rng.chance(0.05) {
                x.push(crv.u.last().copied().unwrap_or(1.0));
            }
            x.sort_by(f64::total_cmp);
            // Keep the first and last knot interior unless an end was asked for.
            let a = crv.u.first().copied().unwrap_or(0.0);
            if x.first() == Some(&a) && rng.chance(0.9) {
                x.remove(0);
            }
            if x.is_empty() {
                x.push(rng.uniform(a, crv.u.last().copied().unwrap_or(1.0)));
            }
            Inputs::Refine {
                crv: CrvIn::Inline(crv),
                x: x.into_iter().map(Param::Value).collect(),
                inplace,
            }
        }
        4 => {
            let mut ul = gen_param(rng, &crv, 0.2);
            let mut ur = gen_param(rng, &crv, 0.2);
            if ul > ur && rng.chance(0.9) {
                std::mem::swap(&mut ul, &mut ur);
            }
            Inputs::ExtractSeg {
                crv: CrvIn::Inline(crv),
                ul: Param::Value(ul),
                ur: Param::Value(ur),
                inplace,
            }
        }
        5 => {
            let tol = rng
                .choose(&[1e-12, 1e-9, 1e-6, 1e-3, 1.0, 1e3])
                .copied()
                .unwrap_or(1.0);
            let (crv, u, nu) = if rng.chance(0.5) {
                // Make a removable knot by inserting one first.
                let u0 = gen_param(rng, &crv, 0.0);
                let a = crv.u.first().copied().unwrap_or(0.0);
                let b = crv.u.last().copied().unwrap_or(1.0);
                let r = 1 + rng.below(crv.p as u64) as usize;
                let inserted = to_curve(&crv)
                    .ok()
                    .filter(|_| u0 > a && u0 < b)
                    .and_then(|c| c.insert_knot(u0, r).ok());
                if let Some(c) = inserted {
                    let ic = InlineCrv {
                        cpts: c.cpts().iter().map(|pw| pw.to_array()).collect(),
                        p: c.degree(),
                        u: c.knots().to_vec(),
                    };
                    let nu = rng.below(r as u64 + 2) as usize;
                    (ic, u0, nu)
                } else {
                    let nu = rng.below(crv.p as u64 + 1) as usize;
                    (crv, u0, nu)
                }
            } else {
                let u = gen_param(rng, &crv, 0.05);
                let nu = rng.below(crv.p as u64 + 1) as usize;
                (crv, u, nu)
            };
            Inputs::RemoveKnot {
                crv: CrvIn::Inline(crv),
                u: Param::Value(u),
                nu,
                tol,
                inplace,
            }
        }
        6 => match knot_run(rng, &crv) {
            Some((r, s)) => Inputs::MaxErr {
                crv: CrvIn::Inline(crv),
                r,
                s,
            },
            None => Inputs::DecomposeBez {
                crv: CrvIn::Inline(crv),
            },
        },
        _ => {
            let t = if rng.chance(0.05) {
                18 - crv.p.min(17) + rng.below(2) as usize
            } else {
                rng.below(4) as usize
            };
            Inputs::Elevate {
                crv: CrvIn::Inline(crv),
                t,
                inplace,
            }
        }
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "nlib.crv_tool_p1"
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
