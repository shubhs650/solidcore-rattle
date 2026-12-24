// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `nlib.crv_fit_p1`: curve fitting part 1 (parameter values, knot
//! vectors for interpolation and approximation, global interpolation with given
//! parameters and knots, with end derivatives or first derivatives, least-squares
//! approximation with given knots, and solves with a given LU-decomposed matrix).
//!
//! Ported from upstream
//! `source/SMLib/src/NL_CrvFit.cpp`; checked against its golden. Rust: `solidcore::nurbs::crv_fit::p1`.
//!
//! Each case runs one *op* (`inputs.op`). Both sides produce the same flat record
//! (see the ffi module), split into keys: `status` (`0` ok, else the `NL_*_ERR`
//! number; `-1` on the Rust side for a non-NLib error, which never matches), for
//! the matrix ops first `lu_status`, then the result: `values` (knot or parameter
//! vectors), or `dims = [n, p, m]`, `cpts` (x y z w) and `knots` (curves), or
//! `cpts` (control point arrays).
//!
//! Points are `[x, y, z]` or `[x, y, z, w]` (a missing `w` is 1); `ptp` 1 uses
//! `Vec3` data (`w` ignored), 2 homogeneous [`CPoint`]s. A fitting case may leave
//! out `u` (then chord-length parameters of the points, computed once by the
//! runner and given to both sides) and `knots` (then the knot vector the matching
//! upstream knot routine builds from `u`), as the upstream drivers
//! (`N_FitCrvInterp`, `N_FitCrvDerivs`, `N_FitCrvFirstDeriv`, ...) do. Every run
//! has at least [`MIN_GENERATED`] generated cases.

// Harness code: the input builders index their own freshly sized arrays; a panic
// would fail the case (runner panics are caught).
#![allow(clippy::indexing_slicing)]

use serde_json::Value;

use solidcore::error::nurbs::nlib_number;
use solidcore::math::Vec3;
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::crv_fit::p1::{self as fit, DataDir, DerivEnd, ParamMethod};
use solidcore::nurbs::knots::KnotVector;
use solidcore::nurbs::math::{CPoint, MatrixType, RealMatrix};
use solidcore::{Result as SolidResult, SolidError};

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 2000;

/// `nlib.crv_fit_p1` runner.
pub struct Runner;

/// A square matrix by storage (LU-decomposed by both sides before use).
#[derive(Debug, Clone)]
struct MatrixIn {
    n: usize,
    mtp: i32,
    bw: usize,
    storage: Vec<f64>,
}

impl ::serde::Serialize for MatrixIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("MatrixIn", 4)?;
        __state.serialize_field("n", &self.n)?;
        __state.serialize_field("mtp", &self.mtp)?;
        __state.serialize_field("bw", &self.bw)?;
        __state.serialize_field("storage", &self.storage)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for MatrixIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["n", "mtp", "bw", "storage"];
        let mut n = None;
        let mut mtp = None;
        let mut bw = None;
        let mut storage = None;
        for __entry in ::serde::de::fields(__content, "struct MatrixIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "n" => ::serde::de::set(&mut n, "n", __value)?,
                "mtp" => ::serde::de::set(&mut mtp, "mtp", __value)?,
                "bw" => ::serde::de::set(&mut bw, "bw", __value)?,
                "storage" => ::serde::de::set(&mut storage, "storage", __value)?,
                _ => {}
            }
        }
        Ok(MatrixIn {
            n: ::serde::de::required(n, "n")?,
            mtp: ::serde::de::required(mtp, "mtp")?,
            bw: ::serde::de::required(bw, "bw")?,
            storage: ::serde::de::required(storage, "storage")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["n", "mtp", "bw", "storage"]))
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    ParamValues {
        ptp: i32,
        pts: Vec<Vec<f64>>,
        par: i32,
    },
    InterpKnots {
        u: Vec<f64>,
        p: usize,
    },
    EndDerivsKnots {
        u: Vec<f64>,
        p: usize,
    },
    DerivKnots {
        u: Vec<f64>,
        p: usize,
        whr: i32,
    },
    ApproxKnotVector {
        u: Vec<f64>,
        n: usize,
        p: usize,
    },
    Interp {
        ptp: i32,
        pts: Vec<Vec<f64>>,
        u: Option<Vec<f64>>,
        knots: Option<Vec<f64>>,
        p: usize,
    },
    Derivs {
        ptp: i32,
        pts: Vec<Vec<f64>>,
        u: Option<Vec<f64>>,
        knots: Option<Vec<f64>>,
        p: usize,
        ds: Vec<f64>,
        de: Vec<f64>,
    },
    Deriv {
        ptp: i32,
        pts: Vec<Vec<f64>>,
        u: Option<Vec<f64>>,
        knots: Option<Vec<f64>>,
        p: usize,
        t: Vec<f64>,
        whr: i32,
    },
    FirstDerivs {
        ptp: i32,
        pts: Vec<Vec<f64>>,
        d: Vec<Vec<f64>>,
        u: Option<Vec<f64>>,
        knots: Option<Vec<f64>>,
        p: usize,
    },
    Approx {
        ptp: i32,
        pts: Vec<Vec<f64>>,
        u: Option<Vec<f64>>,
        knots: Option<Vec<f64>>,
        n: usize,
        p: usize,
    },
    SrfData {
        ptp: i32,
        grid: Vec<Vec<Vec<f64>>>,
        k: usize,
        dir: i32,
        matrix: MatrixIn,
    },
    DerivsMatrix {
        ptp: i32,
        pts: Vec<Vec<f64>>,
        p: usize,
        knots: Vec<f64>,
        ds: Vec<f64>,
        de: Vec<f64>,
        matrix: MatrixIn,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::ParamValues { ptp, pts, par } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"param_values")?;
                __state.serialize_field("ptp", ptp)?;
                __state.serialize_field("pts", pts)?;
                __state.serialize_field("par", par)?;
                __state.end()
            }
            Inputs::InterpKnots { u, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"interp_knots")?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::EndDerivsKnots { u, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"end_derivs_knots")?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::DerivKnots { u, p, whr } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"deriv_knots")?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("whr", whr)?;
                __state.end()
            }
            Inputs::ApproxKnotVector { u, n, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"approx_knot_vector")?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::Interp { ptp, pts, u, knots, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4 + usize::from(!Option::is_none(u)) + usize::from(!Option::is_none(knots)))?;
                __state.serialize_field("op", &"interp")?;
                __state.serialize_field("ptp", ptp)?;
                __state.serialize_field("pts", pts)?;
                if !Option::is_none(u) {
                    __state.serialize_field("u", u)?;
                }
                if !Option::is_none(knots) {
                    __state.serialize_field("knots", knots)?;
                }
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::Derivs { ptp, pts, u, knots, p, ds, de } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6 + usize::from(!Option::is_none(u)) + usize::from(!Option::is_none(knots)))?;
                __state.serialize_field("op", &"derivs")?;
                __state.serialize_field("ptp", ptp)?;
                __state.serialize_field("pts", pts)?;
                if !Option::is_none(u) {
                    __state.serialize_field("u", u)?;
                }
                if !Option::is_none(knots) {
                    __state.serialize_field("knots", knots)?;
                }
                __state.serialize_field("p", p)?;
                __state.serialize_field("ds", ds)?;
                __state.serialize_field("de", de)?;
                __state.end()
            }
            Inputs::Deriv { ptp, pts, u, knots, p, t, whr } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6 + usize::from(!Option::is_none(u)) + usize::from(!Option::is_none(knots)))?;
                __state.serialize_field("op", &"deriv")?;
                __state.serialize_field("ptp", ptp)?;
                __state.serialize_field("pts", pts)?;
                if !Option::is_none(u) {
                    __state.serialize_field("u", u)?;
                }
                if !Option::is_none(knots) {
                    __state.serialize_field("knots", knots)?;
                }
                __state.serialize_field("p", p)?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("whr", whr)?;
                __state.end()
            }
            Inputs::FirstDerivs { ptp, pts, d, u, knots, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5 + usize::from(!Option::is_none(u)) + usize::from(!Option::is_none(knots)))?;
                __state.serialize_field("op", &"first_derivs")?;
                __state.serialize_field("ptp", ptp)?;
                __state.serialize_field("pts", pts)?;
                __state.serialize_field("d", d)?;
                if !Option::is_none(u) {
                    __state.serialize_field("u", u)?;
                }
                if !Option::is_none(knots) {
                    __state.serialize_field("knots", knots)?;
                }
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::Approx { ptp, pts, u, knots, n, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5 + usize::from(!Option::is_none(u)) + usize::from(!Option::is_none(knots)))?;
                __state.serialize_field("op", &"approx")?;
                __state.serialize_field("ptp", ptp)?;
                __state.serialize_field("pts", pts)?;
                if !Option::is_none(u) {
                    __state.serialize_field("u", u)?;
                }
                if !Option::is_none(knots) {
                    __state.serialize_field("knots", knots)?;
                }
                __state.serialize_field("n", n)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::SrfData { ptp, grid, k, dir, matrix } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"srf_data")?;
                __state.serialize_field("ptp", ptp)?;
                __state.serialize_field("grid", grid)?;
                __state.serialize_field("k", k)?;
                __state.serialize_field("dir", dir)?;
                __state.serialize_field("matrix", matrix)?;
                __state.end()
            }
            Inputs::DerivsMatrix { ptp, pts, p, knots, ds, de, matrix } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 8)?;
                __state.serialize_field("op", &"derivs_matrix")?;
                __state.serialize_field("ptp", ptp)?;
                __state.serialize_field("pts", pts)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("ds", ds)?;
                __state.serialize_field("de", de)?;
                __state.serialize_field("matrix", matrix)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["param_values", "interp_knots", "end_derivs_knots", "deriv_knots", "approx_knot_vector", "interp", "derivs", "deriv", "first_derivs", "approx", "srf_data", "derivs_matrix"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "param_values" => {
                const __FIELDS: &[&str] = &["ptp", "pts", "par"];
                let mut ptp = None;
                let mut pts = None;
                let mut par = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ParamValues", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ptp" => ::serde::de::set(&mut ptp, "ptp", __value)?,
                        "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                        "par" => ::serde::de::set(&mut par, "par", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ParamValues {
                    ptp: ::serde::de::required(ptp, "ptp")?,
                    pts: ::serde::de::required(pts, "pts")?,
                    par: ::serde::de::required(par, "par")?,
                })
            }
            "interp_knots" => {
                const __FIELDS: &[&str] = &["u", "p"];
                let mut u = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::InterpKnots", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::InterpKnots {
                    u: ::serde::de::required(u, "u")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "end_derivs_knots" => {
                const __FIELDS: &[&str] = &["u", "p"];
                let mut u = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::EndDerivsKnots", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::EndDerivsKnots {
                    u: ::serde::de::required(u, "u")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "deriv_knots" => {
                const __FIELDS: &[&str] = &["u", "p", "whr"];
                let mut u = None;
                let mut p = None;
                let mut whr = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::DerivKnots", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "whr" => ::serde::de::set(&mut whr, "whr", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::DerivKnots {
                    u: ::serde::de::required(u, "u")?,
                    p: ::serde::de::required(p, "p")?,
                    whr: ::serde::de::required(whr, "whr")?,
                })
            }
            "approx_knot_vector" => {
                const __FIELDS: &[&str] = &["u", "n", "p"];
                let mut u = None;
                let mut n = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ApproxKnotVector", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ApproxKnotVector {
                    u: ::serde::de::required(u, "u")?,
                    n: ::serde::de::required(n, "n")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "interp" => {
                const __FIELDS: &[&str] = &["ptp", "pts", "u", "knots", "p"];
                let mut ptp = None;
                let mut pts = None;
                let mut u = None;
                let mut knots = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Interp", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ptp" => ::serde::de::set(&mut ptp, "ptp", __value)?,
                        "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Interp {
                    ptp: ::serde::de::required(ptp, "ptp")?,
                    pts: ::serde::de::required(pts, "pts")?,
                    u: u.unwrap_or_default(),
                    knots: knots.unwrap_or_default(),
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "derivs" => {
                const __FIELDS: &[&str] = &["ptp", "pts", "u", "knots", "p", "ds", "de"];
                let mut ptp = None;
                let mut pts = None;
                let mut u = None;
                let mut knots = None;
                let mut p = None;
                let mut ds = None;
                let mut de = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Derivs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ptp" => ::serde::de::set(&mut ptp, "ptp", __value)?,
                        "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "ds" => ::serde::de::set(&mut ds, "ds", __value)?,
                        "de" => ::serde::de::set(&mut de, "de", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Derivs {
                    ptp: ::serde::de::required(ptp, "ptp")?,
                    pts: ::serde::de::required(pts, "pts")?,
                    u: u.unwrap_or_default(),
                    knots: knots.unwrap_or_default(),
                    p: ::serde::de::required(p, "p")?,
                    ds: ::serde::de::required(ds, "ds")?,
                    de: ::serde::de::required(de, "de")?,
                })
            }
            "deriv" => {
                const __FIELDS: &[&str] = &["ptp", "pts", "u", "knots", "p", "t", "whr"];
                let mut ptp = None;
                let mut pts = None;
                let mut u = None;
                let mut knots = None;
                let mut p = None;
                let mut t = None;
                let mut whr = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Deriv", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ptp" => ::serde::de::set(&mut ptp, "ptp", __value)?,
                        "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "whr" => ::serde::de::set(&mut whr, "whr", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Deriv {
                    ptp: ::serde::de::required(ptp, "ptp")?,
                    pts: ::serde::de::required(pts, "pts")?,
                    u: u.unwrap_or_default(),
                    knots: knots.unwrap_or_default(),
                    p: ::serde::de::required(p, "p")?,
                    t: ::serde::de::required(t, "t")?,
                    whr: ::serde::de::required(whr, "whr")?,
                })
            }
            "first_derivs" => {
                const __FIELDS: &[&str] = &["ptp", "pts", "d", "u", "knots", "p"];
                let mut ptp = None;
                let mut pts = None;
                let mut d = None;
                let mut u = None;
                let mut knots = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::FirstDerivs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ptp" => ::serde::de::set(&mut ptp, "ptp", __value)?,
                        "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                        "d" => ::serde::de::set(&mut d, "d", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::FirstDerivs {
                    ptp: ::serde::de::required(ptp, "ptp")?,
                    pts: ::serde::de::required(pts, "pts")?,
                    d: ::serde::de::required(d, "d")?,
                    u: u.unwrap_or_default(),
                    knots: knots.unwrap_or_default(),
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "approx" => {
                const __FIELDS: &[&str] = &["ptp", "pts", "u", "knots", "n", "p"];
                let mut ptp = None;
                let mut pts = None;
                let mut u = None;
                let mut knots = None;
                let mut n = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Approx", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ptp" => ::serde::de::set(&mut ptp, "ptp", __value)?,
                        "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Approx {
                    ptp: ::serde::de::required(ptp, "ptp")?,
                    pts: ::serde::de::required(pts, "pts")?,
                    u: u.unwrap_or_default(),
                    knots: knots.unwrap_or_default(),
                    n: ::serde::de::required(n, "n")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "srf_data" => {
                const __FIELDS: &[&str] = &["ptp", "grid", "k", "dir", "matrix"];
                let mut ptp = None;
                let mut grid = None;
                let mut k = None;
                let mut dir = None;
                let mut matrix = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SrfData", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ptp" => ::serde::de::set(&mut ptp, "ptp", __value)?,
                        "grid" => ::serde::de::set(&mut grid, "grid", __value)?,
                        "k" => ::serde::de::set(&mut k, "k", __value)?,
                        "dir" => ::serde::de::set(&mut dir, "dir", __value)?,
                        "matrix" => ::serde::de::set(&mut matrix, "matrix", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SrfData {
                    ptp: ::serde::de::required(ptp, "ptp")?,
                    grid: ::serde::de::required(grid, "grid")?,
                    k: ::serde::de::required(k, "k")?,
                    dir: ::serde::de::required(dir, "dir")?,
                    matrix: ::serde::de::required(matrix, "matrix")?,
                })
            }
            "derivs_matrix" => {
                const __FIELDS: &[&str] = &["ptp", "pts", "p", "knots", "ds", "de", "matrix"];
                let mut ptp = None;
                let mut pts = None;
                let mut p = None;
                let mut knots = None;
                let mut ds = None;
                let mut de = None;
                let mut matrix = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::DerivsMatrix", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ptp" => ::serde::de::set(&mut ptp, "ptp", __value)?,
                        "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "ds" => ::serde::de::set(&mut ds, "ds", __value)?,
                        "de" => ::serde::de::set(&mut de, "de", __value)?,
                        "matrix" => ::serde::de::set(&mut matrix, "matrix", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::DerivsMatrix {
                    ptp: ::serde::de::required(ptp, "ptp")?,
                    pts: ::serde::de::required(pts, "pts")?,
                    p: ::serde::de::required(p, "p")?,
                    knots: ::serde::de::required(knots, "knots")?,
                    ds: ::serde::de::required(ds, "ds")?,
                    de: ::serde::de::required(de, "de")?,
                    matrix: ::serde::de::required(matrix, "matrix")?,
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

// ---- inputs -----------------------------------------------------------------------

fn pt4(v: &[f64]) -> Result<[f64; 4], HarnessError> {
    match *v {
        [x, y, z] => Ok([x, y, z, 1.0]),
        [x, y, z, w] => Ok([x, y, z, w]),
        _ => Err(harness(format!("point with {} coordinates", v.len()))),
    }
}

fn pts4(v: &[Vec<f64>]) -> Result<Vec<[f64; 4]>, HarnessError> {
    v.iter().map(|p| pt4(p)).collect()
}

fn ptp_ok(ptp: i32) -> Result<(), HarnessError> {
    if ptp == 1 || ptp == 2 {
        Ok(())
    } else {
        Err(harness(format!("ptp {ptp}")))
    }
}

fn euclid(p: [f64; 4]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn homo(p: [f64; 4]) -> CPoint {
    CPoint::new(p[0], p[1], p[2], p[3])
}

fn harness_err(e: &SolidError) -> HarnessError {
    harness(format!("input preparation failed: {e}"))
}

/// Chord-length parameters of the points (Euclidean or homogeneous by `ptp`).
fn chord_params(ptp: i32, pts: &[[f64; 4]]) -> Result<Vec<f64>, HarnessError> {
    let r = if ptp == 1 {
        let e: Vec<Vec3> = pts.iter().copied().map(euclid).collect();
        fit::param_values(&e, ParamMethod::ChordLength)
    } else {
        let h: Vec<CPoint> = pts.iter().copied().map(homo).collect();
        fit::param_values(&h, ParamMethod::ChordLength)
    };
    r.map_err(|e| harness_err(&e))
}

/// Knot vector of `N_FitCalcKnotsDerivs` (upstream driver of
/// `N_FitCrvFirstDerivAndKnots`), re-expressed here to build inputs.
/// A degree above [`MAX_DERIVED_DEGREE`] is a harness error (the knot vector would
/// not fit in memory; upstream rejects every degree but 2 and 3 anyway).
fn first_deriv_knots(u: &[f64], p: usize) -> Result<Vec<f64>, HarnessError> {
    if p > MAX_DERIVED_DEGREE {
        return Err(harness("first_derivs: degree too large to derive knots"));
    }
    let k = u.len() - 1;
    let n = 2 * k + 1;
    let mut uk = vec![0.0; n + p + 2];
    for i in 0..=p {
        uk[i] = u[0];
        uk[n + i + 1] = u[k];
    }
    let mut j = p + 1;
    match p {
        2 => {
            uk[p + 1] = 0.5 * (u[1] + u[0]);
            for i in 1..k {
                j += 1;
                uk[j] = u[i];
                j += 1;
                uk[j] = 0.5 * (u[i] + u[i + 1]);
            }
        }
        3 => {
            if k > 1 {
                uk[p + 1] = 0.5 * (u[1] + u[0]);
                uk[n] = 0.5 * (u[k] + u[k - 1]);
            }
            let alf = 1.0 / 3.0;
            let bet = 2.0 / 3.0;
            for i in 1..k.saturating_sub(1) {
                j += 1;
                uk[j] = bet * u[i] + alf * u[i + 1];
                j += 1;
                uk[j] = alf * u[i] + bet * u[i + 1];
            }
        }
        _ => {}
    }
    Ok(monotone(uk))
}

/// Largest degree for which the runner derives a knot vector itself.
const MAX_DERIVED_DEGREE: usize = 1 << 16;

/// Chord-length parameters may overshoot `u[n]` by an ulp before the last one, and
/// knots derived from them with it; keeps derived knots non-decreasing (the ffi
/// wrapper requires it).
fn monotone(mut uk: Vec<f64>) -> Vec<f64> {
    for i in 1..uk.len() {
        uk[i] = uk[i].max(uk[i - 1]);
    }
    uk
}

/// Fills in left-out `u` and `knots`.
fn resolve(i: &Inputs) -> Result<Inputs, HarnessError> {
    let params =
        |ptp: i32, pts: &[Vec<f64>], u: &Option<Vec<f64>>| -> Result<Vec<f64>, HarnessError> {
            match u {
                Some(u) => Ok(u.clone()),
                None => chord_params(ptp, &pts4(pts)?),
            }
        };
    let out = match i.clone() {
        Inputs::Interp {
            ptp,
            pts,
            u,
            knots,
            p,
        } => {
            let u = params(ptp, &pts, &u)?;
            let knots = match knots {
                Some(k) => k,
                None if p == 1 => {
                    // N_FitCrvInterp: degree 1 uses the parameters with doubled ends.
                    let (Some(&u0), Some(&un)) = (u.first(), u.last()) else {
                        return Err(harness("interp: no parameters for knots"));
                    };
                    let mut k = vec![u0];
                    k.extend_from_slice(&u);
                    k.push(un);
                    monotone(k)
                }
                None => monotone(fit::interp_knot_vector(&u, p).map_err(|e| harness_err(&e))?),
            };
            Inputs::Interp {
                ptp,
                pts,
                u: Some(u),
                knots: Some(knots),
                p,
            }
        }
        Inputs::Derivs {
            ptp,
            pts,
            u,
            knots,
            p,
            ds,
            de,
        } => {
            let u = params(ptp, &pts, &u)?;
            let knots = match knots {
                Some(k) => k,
                None => monotone(fit::knot_vector_end_derivs(&u, p).map_err(|e| harness_err(&e))?),
            };
            Inputs::Derivs {
                ptp,
                pts,
                u: Some(u),
                knots: Some(knots),
                p,
                ds,
                de,
            }
        }
        Inputs::Deriv {
            ptp,
            pts,
            u,
            knots,
            p,
            t,
            whr,
        } => {
            let u = params(ptp, &pts, &u)?;
            let knots = if let Some(k) = knots {
                k
            } else {
                let w = if whr == 1 {
                    DerivEnd::Start
                } else {
                    DerivEnd::End
                };
                monotone(fit::knot_vector_deriv(&u, p, w).map_err(|e| harness_err(&e))?)
            };
            Inputs::Deriv {
                ptp,
                pts,
                u: Some(u),
                knots: Some(knots),
                p,
                t,
                whr,
            }
        }
        Inputs::FirstDerivs {
            ptp,
            pts,
            d,
            u,
            knots,
            p,
        } => {
            let u = params(ptp, &pts, &u)?;
            let knots = match knots {
                Some(k) => k,
                None if u.len() >= 2 => first_deriv_knots(&u, p)?,
                None => return Err(harness("first_derivs: need two points for knots")),
            };
            Inputs::FirstDerivs {
                ptp,
                pts,
                d,
                u: Some(u),
                knots: Some(knots),
                p,
            }
        }
        Inputs::Approx {
            ptp,
            pts,
            u,
            knots,
            n,
            p,
        } => {
            let u = params(ptp, &pts, &u)?;
            let knots = match knots {
                Some(k) => k,
                None => monotone(fit::knot_vector_approx(&u, n, p).map_err(|e| harness_err(&e))?),
            };
            Inputs::Approx {
                ptp,
                pts,
                u: Some(u),
                knots: Some(knots),
                n,
                p,
            }
        }
        other => other,
    };
    Ok(out)
}

fn need<'a, T>(v: Option<&'a T>, what: &str) -> Result<&'a T, HarnessError> {
    v.ok_or_else(|| harness(format!("{what} not resolved")))
}

// ---- output -----------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
enum Shape {
    Values,
    Curve,
    CPoints,
}

fn shape_of(i: &Inputs) -> (bool, Shape) {
    match i {
        Inputs::ParamValues { .. }
        | Inputs::InterpKnots { .. }
        | Inputs::EndDerivsKnots { .. }
        | Inputs::DerivKnots { .. }
        | Inputs::ApproxKnotVector { .. } => (false, Shape::Values),
        Inputs::SrfData { .. } | Inputs::DerivsMatrix { .. } => (true, Shape::CPoints),
        _ => (false, Shape::Curve),
    }
}

fn count(x: f64) -> Result<usize, HarnessError> {
    if x >= 0.0 && x.fract() == 0.0 && x < 1e9 {
        Ok(x as usize)
    } else {
        Err(harness(format!("bad count {x}")))
    }
}

fn take<'a>(flat: &'a [f64], at: &mut usize, k: usize) -> Result<&'a [f64], HarnessError> {
    let s = flat
        .get(*at..*at + k)
        .ok_or_else(|| harness("record too short"))?;
    *at += k;
    Ok(s)
}

fn int(x: f64) -> i64 {
    x as i64
}

fn to_output(i: &Inputs, flat: &[f64]) -> Result<Output, HarnessError> {
    let (has_lu, shape) = shape_of(i);
    let mut at = 0;
    let mut out = Output::new();
    if has_lu {
        let lu = take(flat, &mut at, 1)?[0];
        out = out.int("lu_status", int(lu));
        if lu != 0.0 {
            return finish(out, flat, at);
        }
    }
    let st = take(flat, &mut at, 1)?[0];
    out = out.int("status", int(st));
    if st != 0.0 {
        return finish(out, flat, at);
    }
    match shape {
        Shape::Values => {
            let c = count(take(flat, &mut at, 1)?[0])?;
            out = out.values("values", take(flat, &mut at, c)?.to_vec());
        }
        Shape::Curve => {
            let d = take(flat, &mut at, 3)?;
            let (n, m) = (count(d[0])?, count(d[2])?);
            out = out.ints("dims", d.iter().map(|x| int(*x)).collect::<Vec<_>>());
            out = out.values("cpts", take(flat, &mut at, 4 * (n + 1))?.to_vec());
            out = out.values("knots", take(flat, &mut at, m + 1)?.to_vec());
        }
        Shape::CPoints => {
            let c = count(take(flat, &mut at, 1)?[0])?;
            out = out.int("count", c as i64);
            out = out.values("cpts", take(flat, &mut at, 4 * c)?.to_vec());
        }
    }
    finish(out, flat, at)
}

fn finish(out: Output, flat: &[f64], at: usize) -> Result<Output, HarnessError> {
    if at == flat.len() {
        Ok(out)
    } else {
        Err(harness(format!(
            "record has {} extra values",
            flat.len() - at
        )))
    }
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

fn push_values(o: &mut Vec<f64>, r: SolidResult<Vec<f64>>) {
    o.push(status(&r));
    if let Ok(v) = r {
        o.push(v.len() as f64);
        o.extend(v);
    }
}

fn push_curve(o: &mut Vec<f64>, r: SolidResult<Curve>) {
    o.push(status(&r));
    if let Ok(c) = r {
        let (n, m) = c.array_sizes();
        o.extend([n as f64, c.degree() as f64, m as f64]);
        for pw in c.cpts().iter().take(n + 1) {
            o.extend_from_slice(&pw.to_array());
        }
        o.extend(c.knots().iter().take(m + 1));
    }
}

fn push_cpts(o: &mut Vec<f64>, r: SolidResult<Vec<CPoint>>) {
    o.push(status(&r));
    if let Ok(v) = r {
        o.push(v.len() as f64);
        for pw in v {
            o.extend_from_slice(&pw.to_array());
        }
    }
}

fn par_method(par: i32) -> Result<ParamMethod, HarnessError> {
    match par {
        1 => Ok(ParamMethod::Uniform),
        2 => Ok(ParamMethod::ChordLength),
        3 => Ok(ParamMethod::Centripetal),
        _ => Err(harness(format!("par {par}"))),
    }
}

fn deriv_end(whr: i32) -> Result<DerivEnd, HarnessError> {
    match whr {
        1 => Ok(DerivEnd::Start),
        2 => Ok(DerivEnd::End),
        _ => Err(harness(format!("whr {whr}"))),
    }
}

fn knot_vector(k: &[f64]) -> Result<KnotVector<'_>, HarnessError> {
    KnotVector::from_slice(k).map_err(|e| harness_err(&e))
}

/// Builds and LU-decomposes the matrix; `Err(status)` when the decomposition fails.
fn rust_matrix(m: &MatrixIn) -> Result<Result<RealMatrix, f64>, HarnessError> {
    let mtp = MatrixType::from_code(m.mtp).ok_or_else(|| harness("matrix type"))?;
    let mut cm = RealMatrix::new(m.n, m.n, mtp, m.bw).map_err(|e| harness_err(&e))?;
    let (_, cols) = cm
        .storage_shape()
        .filter(|&(_, cols)| cols > 0)
        .ok_or_else(|| harness("matrix storage"))?;
    for (k, v) in m.storage.iter().enumerate() {
        cm.set(k / cols, k % cols, *v)
            .map_err(|e| harness_err(&e))?;
    }
    let r = cm.lu_decompose();
    Ok(match r {
        Ok(()) => Ok(cm),
        Err(_) => Err(status(&r)),
    })
}

/// Runs a fitting routine on Euclidean or homogeneous data by `ptp`.
macro_rules! by_ptp {
    ($ptp:expr, $pts:expr, |$a:ident, $conv:ident| $body:expr) => {{
        ptp_ok($ptp)?;
        let raw = pts4($pts)?;
        if $ptp == 1 {
            let $conv = euclid;
            let $a: Vec<Vec3> = raw.iter().copied().map(euclid).collect();
            $body
        } else {
            let $conv = homo;
            let $a: Vec<CPoint> = raw.iter().copied().map(homo).collect();
            $body
        }
    }};
}

fn rust_flat(i: &Inputs) -> Result<Vec<f64>, HarnessError> {
    let mut o = Vec::new();
    match i {
        Inputs::ParamValues { ptp, pts, par } => {
            let par = par_method(*par)?;
            by_ptp!(*ptp, pts, |a, _c| push_values(
                &mut o,
                fit::param_values(&a, par)
            ));
        }
        Inputs::InterpKnots { u, p } => push_values(&mut o, fit::interp_knot_vector(u, *p)),
        Inputs::EndDerivsKnots { u, p } => {
            push_values(&mut o, fit::knot_vector_end_derivs(u, *p));
        }
        Inputs::DerivKnots { u, p, whr } => {
            push_values(&mut o, fit::knot_vector_deriv(u, *p, deriv_end(*whr)?));
        }
        Inputs::ApproxKnotVector { u, n, p } => {
            push_values(&mut o, fit::knot_vector_approx(u, *n, *p));
        }
        Inputs::Interp {
            ptp,
            pts,
            u,
            knots,
            p,
        } => {
            let knt = knot_vector(need(knots.as_ref(), "knots")?)?;
            let u = need(u.as_ref(), "u")?;
            by_ptp!(*ptp, pts, |a, _c| push_curve(
                &mut o,
                fit::interp_given_params(&a, u, &knt, *p)
            ));
        }
        Inputs::Derivs {
            ptp,
            pts,
            u,
            knots,
            p,
            ds,
            de,
        } => {
            let knt = knot_vector(need(knots.as_ref(), "knots")?)?;
            let u = need(u.as_ref(), "u")?;
            let (ds, de) = (pt4(ds)?, pt4(de)?);
            by_ptp!(*ptp, pts, |a, c| push_curve(
                &mut o,
                fit::interp_knots_and_derivs(&a, u, &knt, *p, c(ds), c(de))
            ));
        }
        Inputs::Deriv {
            ptp,
            pts,
            u,
            knots,
            p,
            t,
            whr,
        } => {
            let knt = knot_vector(need(knots.as_ref(), "knots")?)?;
            let u = need(u.as_ref(), "u")?;
            let t = pt4(t)?;
            let whr = deriv_end(*whr)?;
            by_ptp!(*ptp, pts, |a, c| push_curve(
                &mut o,
                fit::interp_knots_and_deriv(&a, u, &knt, *p, c(t), whr)
            ));
        }
        Inputs::FirstDerivs {
            ptp,
            pts,
            d,
            u,
            knots,
            p,
        } => {
            let knt = knot_vector(need(knots.as_ref(), "knots")?)?;
            let u = need(u.as_ref(), "u")?;
            let dd = pts4(d)?;
            by_ptp!(*ptp, pts, |a, c| {
                let dv: Vec<_> = dd.iter().copied().map(c).collect();
                push_curve(
                    &mut o,
                    fit::interp_first_derivs_and_knots(&a, &dv, u, &knt, *p),
                );
            });
        }
        Inputs::Approx {
            ptp,
            pts,
            u,
            knots,
            n,
            p,
        } => {
            let knt = knot_vector(need(knots.as_ref(), "knots")?)?;
            let u = need(u.as_ref(), "u")?;
            by_ptp!(*ptp, pts, |a, _c| push_curve(
                &mut o,
                fit::approx_knots(&a, u, &knt, *n, *p)
            ));
        }
        Inputs::SrfData {
            ptp,
            grid,
            k,
            dir,
            matrix: m,
        } => {
            ptp_ok(*ptp)?;
            let cm = match rust_matrix(m)? {
                Ok(cm) => cm,
                Err(st) => return Ok(vec![st]),
            };
            o.push(0.0);
            let dir = match dir {
                1 => DataDir::U,
                2 => DataDir::V,
                d => return Err(harness(format!("dir {d}"))),
            };
            let g: Vec<Vec<[f64; 4]>> = grid.iter().map(|r| pts4(r)).collect::<Result<_, _>>()?;
            if *ptp == 1 {
                let a: Vec<Vec<Vec3>> = g
                    .iter()
                    .map(|r| r.iter().copied().map(euclid).collect())
                    .collect();
                push_cpts(&mut o, fit::cpts_from_srf_data(&a, *k, dir, &cm));
            } else {
                let a: Vec<Vec<CPoint>> = g
                    .iter()
                    .map(|r| r.iter().copied().map(homo).collect())
                    .collect();
                push_cpts(&mut o, fit::cpts_from_srf_data(&a, *k, dir, &cm));
            }
        }
        Inputs::DerivsMatrix {
            ptp,
            pts,
            p,
            knots,
            ds,
            de,
            matrix: m,
        } => {
            ptp_ok(*ptp)?;
            let cm = match rust_matrix(m)? {
                Ok(cm) => cm,
                Err(st) => return Ok(vec![st]),
            };
            o.push(0.0);
            let knt = knot_vector(knots)?;
            let (ds, de) = (pt4(ds)?, pt4(de)?);
            by_ptp!(*ptp, pts, |a, c| push_cpts(
                &mut o,
                fit::derivs_matrix(&a, *p, &knt, c(ds), c(de), &cm)
            ));
        }
    }
    Ok(o)
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    to_output(i, &rust_flat(i)?)
}

// ---- generation -------------------------------------------------------------------

fn coord(rng: &mut Rng) -> f64 {
    let c = rng.uniform(-10.0, 10.0);
    if rng.chance(0.1) {
        c.round()
    } else {
        c
    }
}

fn gen_pts(rng: &mut Rng, ptp: i32, cnt: usize) -> Vec<Vec<f64>> {
    let mut pts: Vec<Vec<f64>> = Vec::with_capacity(cnt);
    // A random walk keeps the data curve-like.
    let mut cur = [coord(rng), coord(rng), coord(rng)];
    let flat = rng.chance(0.2);
    for _ in 0..cnt {
        if !pts.is_empty() && rng.chance(0.05) {
            // Repeated point (zero chord).
            let last = pts[pts.len() - 1].clone();
            pts.push(last);
            continue;
        }
        for c in &mut cur {
            *c += rng.uniform(-3.0, 3.0);
        }
        if flat {
            cur[2] = 0.0;
        }
        let mut p = cur.to_vec();
        if ptp == 2 {
            let w = if rng.chance(0.1) {
                1.0
            } else {
                rng.uniform(0.3, 3.0)
            };
            for c in &mut p {
                *c *= w;
            }
            p.push(w);
        }
        pts.push(p);
    }
    pts
}

fn gen_vec(rng: &mut Rng, ptp: i32) -> Vec<f64> {
    let mut v = vec![coord(rng), coord(rng), coord(rng)];
    if ptp == 2 {
        v.push(rng.uniform(-1.0, 1.0));
    }
    v
}

fn gen_ptp(rng: &mut Rng) -> i32 {
    if rng.chance(0.6) {
        1
    } else {
        2
    }
}

fn below(rng: &mut Rng, n: usize) -> usize {
    rng.below(n as u64) as usize
}

/// Sorted parameters in `[0, 1]` with `u[0] = 0`, `u[last] = 1`.
fn gen_params(rng: &mut Rng, cnt: usize) -> Vec<f64> {
    let mut u: Vec<f64> = (0..cnt).map(|_| rng.unit()).collect();
    u.sort_by(f64::total_cmp);
    if let Some(f) = u.first_mut() {
        *f = 0.0;
    }
    if cnt > 1 {
        if let Some(l) = u.last_mut() {
            *l = 1.0;
        }
    }
    if rng.chance(0.2) && cnt > 3 {
        // A repeated interior parameter.
        let i = 1 + below(rng, cnt - 2);
        u[i] = u[i - 1];
    }
    u
}

/// A diagonally dominant matrix (full or banded) by storage.
fn gen_matrix(rng: &mut Rng, n: usize) -> MatrixIn {
    if rng.chance(0.3) {
        let mut storage = Vec::with_capacity((n + 1) * (n + 1));
        for i in 0..=n {
            for j in 0..=n {
                storage.push(if i == j {
                    rng.uniform(3.0, 6.0) * (n as f64 + 1.0)
                } else {
                    rng.uniform(-1.0, 1.0)
                });
            }
        }
        if rng.chance(0.05) {
            storage[0] = 0.0;
        }
        return MatrixIn {
            n,
            mtp: 0,
            bw: n + 1,
            storage,
        };
    }
    let sbw = below(rng, n.min(3) + 1);
    let bw = 2 * sbw + 1;
    let cols = if bw == 1 { 2 } else { bw };
    let mut storage = Vec::with_capacity((n + 1) * cols);
    for _ in 0..=n {
        for c in 0..cols {
            storage.push(if c == sbw {
                rng.uniform(3.0, 6.0) * bw as f64
            } else {
                rng.uniform(-1.0, 1.0)
            });
        }
    }
    MatrixIn {
        n,
        mtp: 3,
        bw,
        storage,
    }
}

/// Random non-decreasing knots for a degree-`p` curve with `cnt` knots, clamped
/// over `[0, 1]`.
fn gen_knots(rng: &mut Rng, cnt: usize, p: usize) -> Vec<f64> {
    let mut k: Vec<f64> = (0..cnt).map(|_| rng.unit()).collect();
    k.sort_by(f64::total_cmp);
    for (i, v) in k.iter_mut().enumerate() {
        if i <= p {
            *v = 0.0;
        } else if i + p + 1 >= cnt {
            *v = 1.0;
        }
    }
    k
}

fn gen_case(rng: &mut Rng) -> Inputs {
    let ptp = gen_ptp(rng);
    match below(rng, 12) {
        0 => {
            let cnt = if rng.chance(0.05) {
                1
            } else {
                2 + below(rng, 14)
            };
            Inputs::ParamValues {
                ptp,
                pts: gen_pts(rng, ptp, cnt),
                par: 1 + below(rng, 3) as i32,
            }
        }
        1 => {
            let cnt = 1 + below(rng, 14);
            Inputs::InterpKnots {
                u: gen_params(rng, cnt),
                p: below(rng, 7),
            }
        }
        2 => {
            let cnt = 1 + below(rng, 14);
            let mut p = below(rng, 7);
            if p == 1 && cnt < 2 {
                p = 2;
            }
            Inputs::EndDerivsKnots {
                u: gen_params(rng, cnt),
                p,
            }
        }
        3 => {
            let cnt = 1 + below(rng, 14);
            let mut p = below(rng, cnt + 3);
            if p == 1 && cnt < 2 {
                p = 0;
            }
            Inputs::DerivKnots {
                u: gen_params(rng, cnt),
                p,
                whr: 1 + below(rng, 2) as i32,
            }
        }
        4 => {
            let cnt = 1 + below(rng, 30);
            Inputs::ApproxKnotVector {
                u: gen_params(rng, cnt),
                n: below(rng, cnt + 2),
                p: below(rng, 6),
            }
        }
        5 => {
            let cnt = 2 + below(rng, 14);
            let n = cnt - 1;
            let p = if rng.chance(0.1) {
                0
            } else {
                1 + below(rng, n.min(6))
            };
            let knots = if rng.chance(0.1) || p == 0 {
                {
                    let extra = below(rng, 2);
                    Some(gen_knots(rng, n + p + 2 + extra, p))
                }
            } else {
                None
            };
            let u = if rng.chance(0.2) {
                Some(gen_params(rng, cnt))
            } else {
                None
            };
            Inputs::Interp {
                ptp,
                pts: gen_pts(rng, ptp, cnt),
                u,
                knots,
                p,
            }
        }
        6 => {
            let cnt = 1 + below(rng, 12);
            let kk = cnt - 1;
            let p = if rng.chance(0.05) {
                1
            } else {
                2 + below(rng, (kk + 1).min(5))
            };
            let knots = if rng.chance(0.1) || p == 1 {
                Some(gen_knots(rng, kk + p + 4, p))
            } else {
                None
            };
            Inputs::Derivs {
                ptp,
                pts: gen_pts(rng, ptp, cnt),
                u: None,
                knots,
                p,
                ds: gen_vec(rng, ptp),
                de: gen_vec(rng, ptp),
            }
        }
        7 => {
            let cnt = 2 + below(rng, 12);
            let kk = cnt - 1;
            let p = if rng.chance(0.05) {
                kk + 2
            } else {
                2 + below(rng, kk.min(5))
            };
            let knots = if rng.chance(0.1) || p > kk + 1 {
                Some(gen_knots(rng, kk + p + 3, p))
            } else {
                None
            };
            Inputs::Deriv {
                ptp,
                pts: gen_pts(rng, ptp, cnt),
                u: None,
                knots,
                p,
                t: gen_vec(rng, ptp),
                whr: 1 + below(rng, 2) as i32,
            }
        }
        8 => {
            let cnt = 2 + below(rng, 10);
            let kk = cnt - 1;
            let p = if rng.chance(0.05) {
                4
            } else {
                2 + below(rng, 2)
            };
            let knots = if rng.chance(0.15) {
                Some(gen_knots(rng, 2 * kk + p + 3, p))
            } else {
                None
            };
            let d: Vec<Vec<f64>> = (0..cnt).map(|_| gen_vec(rng, ptp)).collect();
            Inputs::FirstDerivs {
                ptp,
                pts: gen_pts(rng, ptp, cnt),
                d,
                u: None,
                knots,
                p,
            }
        }
        9 => {
            let cnt = 2 + below(rng, 30);
            let m = cnt - 1;
            // n > m (an input error) needs explicit knots.
            let n = if rng.chance(0.05) {
                m + 1
            } else {
                1 + below(rng, m)
            };
            let p = 1 + below(rng, n.min(5));
            let u = if rng.chance(0.2) {
                Some(gen_params(rng, cnt))
            } else {
                None
            };
            let knots = if n > m || rng.chance(0.1) {
                Some(gen_knots(rng, n + p + 2, p))
            } else {
                None
            };
            Inputs::Approx {
                ptp,
                pts: gen_pts(rng, ptp, cnt),
                u,
                knots,
                n,
                p,
            }
        }
        10 => {
            let rows = 1 + below(rng, 8);
            let cols = 1 + below(rng, 8);
            let grid: Vec<Vec<Vec<f64>>> = (0..rows).map(|_| gen_pts(rng, ptp, cols)).collect();
            let dir = 1 + below(rng, 2) as i32;
            let (len, other) = if dir == 1 { (rows, cols) } else { (cols, rows) };
            let n = if rng.chance(0.8) {
                len - 1
            } else {
                below(rng, len)
            };
            Inputs::SrfData {
                ptp,
                grid,
                k: below(rng, other),
                dir,
                matrix: gen_matrix(rng, n),
            }
        }
        _ => {
            let cnt = 1 + below(rng, 9);
            let k = cnt - 1;
            let p = 2 + below(rng, 3);
            let u = gen_params(rng, cnt.max(2));
            let knots = if u.len() == cnt {
                fit::knot_vector_end_derivs(&u, p).unwrap_or_else(|_| gen_knots(rng, k + p + 4, p))
            } else {
                gen_knots(rng, k + p + 4, p)
            };
            let n = if rng.chance(0.8) {
                k + 2
            } else {
                below(rng, k + 3)
            };
            Inputs::DerivsMatrix {
                ptp,
                pts: gen_pts(rng, ptp, cnt),
                p,
                knots,
                ds: gen_vec(rng, ptp),
                de: gen_vec(rng, ptp),
                matrix: gen_matrix(rng, n),
            }
        }
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "nlib.crv_fit_p1"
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
        rust(&resolve(&case.parse()?)?)
    }
}
