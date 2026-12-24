// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `nurbs.nurbs_crv`: SMLib's local copies of NLib curve routines
//! (unique knots, knot spreading, Bezier extraction, split, trim, basis functions
//! and derivatives, point / derivative evaluation, knot removal, basis maxima,
//! degenerate-curve test, frame extraction).
//!
//! Ported from upstream
//! `source/SMLib/src/SmNurbsCrv.cpp`; checked against its golden. Rust: `solidcore::nurbs::nurbs_crv`.
//!
//! Each case runs one routine (`inputs.op`). Both sides produce the same flat record
//! of doubles, split into keys by [`to_output`]: `status` (the routine's returned flag:
//! `0` ok, `1` error, `14` for `sm_CrvTrim`'s `NL_INP_ERR`; `-1` on the Rust side for
//! a port-only error, which never matches), then on success the outputs
//! (`remove_knots` always has its curve). A curve output is `dims = [n, p, m]`, the
//! control points in use (`cpts`, x y z w) and the knots in use (`u`).
//!
//! A curve input is inline (`cpts` `[x, y, z, w]`, degree `p`, knots `u`) or an
//! upstream `.smc` file (`{"smc": {"$upstream_file": "curve0.smc"}}`, read as
//! `N_CrvReadFromFilePtr` does). Parameters may name a knot of the case's curve
//! (`{"knot": i}`). Every run has at least [`MIN_GENERATED`] generated cases.

use serde_json::Value;

use solidcore::error::nurbs::nlib_number;
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent1d::Extent1d;
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::knots::{KnotVector, Side};
use solidcore::nurbs::math::{CPoint, NOW, NOZ};
use solidcore::nurbs::nurbs_crv as nc;
use solidcore::{SolidError, Vec3};

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::util::v3;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 3000;

/// `nurbs.nurbs_crv` runner.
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

/// A parameter: a value, or `{"knot": i}` for the curve's knot `U[i]`.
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

/// Evaluation side (`NL_LEFT` / `NL_RIGHT`).
#[derive(Debug, Clone, Copy, Default)]
enum SideIn {
    #[default]
    Left,
    Right,
}

impl ::serde::Serialize for SideIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SideIn::Left => __serializer.serialize_unit_variant("SideIn", 0, "left"),
            SideIn::Right => __serializer.serialize_unit_variant("SideIn", 1, "right"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SideIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["left", "right"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "left" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SideIn::Left)
            }
            "right" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SideIn::Right)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

impl SideIn {

    fn side(self) -> Side {
        match self {
            SideIn::Left => Side::Left,
            SideIn::Right => Side::Right,
        }
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    Knots {
        u: Vec<f64>,
        ivl: Option<[f64; 2]>,
    },
    Copy {
        crv: CrvIn,
    },
    Fixup {
        u: Vec<f64>,
        tol: f64,
    },
    Bez {
        crv: CrvIn,
    },
    Split {
        crv: CrvIn,
        u: Param,
    },
    Trim {
        crv: CrvIn,
        ul: Param,
        ur: Param,
    },
    Epolygon {
        crv: CrvIn,
        k: usize,
        l: usize,
    },
    BasisDerivs {
        crv: CrvIn,
        u: Param,
        side: SideIn,
        der: usize,
    },
    RatDerivs {
        crv: CrvIn,
        u: Param,
        side: SideIn,
        der: usize,
    },
    CrvDerivs {
        crv: CrvIn,
        u: Param,
        side: SideIn,
        der: usize,
    },
    BasisEval {
        crv: CrvIn,
        u: Param,
        side: SideIn,
    },
    CrvEval {
        crv: CrvIn,
        u: Param,
        side: SideIn,
    },
    RemoveKnots {
        crv: CrvIn,
        tol: f64,
    },
    SpanMaxima {
        crv: CrvIn,
        i: usize,
        tol: f64,
    },
    BasisIEval {
        crv: CrvIn,
        i: usize,
        u: Param,
        side: SideIn,
    },
    MaxErr {
        crv: CrvIn,
        r: usize,
        s: usize,
    },
    BasisIDerivs {
        crv: CrvIn,
        i: usize,
        u: Param,
        side: SideIn,
        der: usize,
    },
    GlobalMax {
        crv: CrvIn,
        i: usize,
        tol: f64,
    },
    Degenerate {
        crv: CrvIn,
        tol: f64,
    },
    Frame {
        o: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::Knots { u, ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"knots")?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            Inputs::Copy { crv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"copy")?;
                __state.serialize_field("crv", crv)?;
                __state.end()
            }
            Inputs::Fixup { u, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"fixup")?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::Bez { crv } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"bez")?;
                __state.serialize_field("crv", crv)?;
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
            Inputs::Trim { crv, ul, ur } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"trim")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("ul", ul)?;
                __state.serialize_field("ur", ur)?;
                __state.end()
            }
            Inputs::Epolygon { crv, k, l } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"epolygon")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("k", k)?;
                __state.serialize_field("l", l)?;
                __state.end()
            }
            Inputs::BasisDerivs { crv, u, side, der } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"basis_derivs")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.serialize_field("der", der)?;
                __state.end()
            }
            Inputs::RatDerivs { crv, u, side, der } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"rat_derivs")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.serialize_field("der", der)?;
                __state.end()
            }
            Inputs::CrvDerivs { crv, u, side, der } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"crv_derivs")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.serialize_field("der", der)?;
                __state.end()
            }
            Inputs::BasisEval { crv, u, side } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"basis_eval")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.end()
            }
            Inputs::CrvEval { crv, u, side } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"crv_eval")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.end()
            }
            Inputs::RemoveKnots { crv, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"remove_knots")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::SpanMaxima { crv, i, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"span_maxima")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("i", i)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::BasisIEval { crv, i, u, side } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"basis_i_eval")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("i", i)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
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
            Inputs::BasisIDerivs { crv, i, u, side, der } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"basis_i_derivs")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("i", i)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("side", side)?;
                __state.serialize_field("der", der)?;
                __state.end()
            }
            Inputs::GlobalMax { crv, i, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"global_max")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("i", i)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::Degenerate { crv, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"degenerate")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::Frame { o, x, y } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"frame")?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["knots", "copy", "fixup", "bez", "split", "trim", "epolygon", "basis_derivs", "rat_derivs", "crv_derivs", "basis_eval", "crv_eval", "remove_knots", "span_maxima", "basis_i_eval", "max_err", "basis_i_derivs", "global_max", "degenerate", "frame"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "knots" => {
                const __FIELDS: &[&str] = &["u", "ivl"];
                let mut u = None;
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Knots", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Knots {
                    u: ::serde::de::required(u, "u")?,
                    ivl: ivl.unwrap_or_default(),
                })
            }
            "copy" => {
                const __FIELDS: &[&str] = &["crv"];
                let mut crv = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Copy", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Copy {
                    crv: ::serde::de::required(crv, "crv")?,
                })
            }
            "fixup" => {
                const __FIELDS: &[&str] = &["u", "tol"];
                let mut u = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Fixup", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Fixup {
                    u: ::serde::de::required(u, "u")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "bez" => {
                const __FIELDS: &[&str] = &["crv"];
                let mut crv = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Bez", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Bez {
                    crv: ::serde::de::required(crv, "crv")?,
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
            "trim" => {
                const __FIELDS: &[&str] = &["crv", "ul", "ur"];
                let mut crv = None;
                let mut ul = None;
                let mut ur = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Trim", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "ul" => ::serde::de::set(&mut ul, "ul", __value)?,
                        "ur" => ::serde::de::set(&mut ur, "ur", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Trim {
                    crv: ::serde::de::required(crv, "crv")?,
                    ul: ::serde::de::required(ul, "ul")?,
                    ur: ::serde::de::required(ur, "ur")?,
                })
            }
            "epolygon" => {
                const __FIELDS: &[&str] = &["crv", "k", "l"];
                let mut crv = None;
                let mut k = None;
                let mut l = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Epolygon", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "k" => ::serde::de::set(&mut k, "k", __value)?,
                        "l" => ::serde::de::set(&mut l, "l", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Epolygon {
                    crv: ::serde::de::required(crv, "crv")?,
                    k: ::serde::de::required(k, "k")?,
                    l: ::serde::de::required(l, "l")?,
                })
            }
            "basis_derivs" => {
                const __FIELDS: &[&str] = &["crv", "u", "side", "der"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                let mut der = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::BasisDerivs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        "der" => ::serde::de::set(&mut der, "der", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::BasisDerivs {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                    der: ::serde::de::required(der, "der")?,
                })
            }
            "rat_derivs" => {
                const __FIELDS: &[&str] = &["crv", "u", "side", "der"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                let mut der = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::RatDerivs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        "der" => ::serde::de::set(&mut der, "der", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::RatDerivs {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                    der: ::serde::de::required(der, "der")?,
                })
            }
            "crv_derivs" => {
                const __FIELDS: &[&str] = &["crv", "u", "side", "der"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                let mut der = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CrvDerivs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        "der" => ::serde::de::set(&mut der, "der", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CrvDerivs {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                    der: ::serde::de::required(der, "der")?,
                })
            }
            "basis_eval" => {
                const __FIELDS: &[&str] = &["crv", "u", "side"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::BasisEval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::BasisEval {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                })
            }
            "crv_eval" => {
                const __FIELDS: &[&str] = &["crv", "u", "side"];
                let mut crv = None;
                let mut u = None;
                let mut side = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CrvEval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CrvEval {
                    crv: ::serde::de::required(crv, "crv")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                })
            }
            "remove_knots" => {
                const __FIELDS: &[&str] = &["crv", "tol"];
                let mut crv = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::RemoveKnots", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::RemoveKnots {
                    crv: ::serde::de::required(crv, "crv")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "span_maxima" => {
                const __FIELDS: &[&str] = &["crv", "i", "tol"];
                let mut crv = None;
                let mut i = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SpanMaxima", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "i" => ::serde::de::set(&mut i, "i", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SpanMaxima {
                    crv: ::serde::de::required(crv, "crv")?,
                    i: ::serde::de::required(i, "i")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "basis_i_eval" => {
                const __FIELDS: &[&str] = &["crv", "i", "u", "side"];
                let mut crv = None;
                let mut i = None;
                let mut u = None;
                let mut side = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::BasisIEval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "i" => ::serde::de::set(&mut i, "i", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::BasisIEval {
                    crv: ::serde::de::required(crv, "crv")?,
                    i: ::serde::de::required(i, "i")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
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
            "basis_i_derivs" => {
                const __FIELDS: &[&str] = &["crv", "i", "u", "side", "der"];
                let mut crv = None;
                let mut i = None;
                let mut u = None;
                let mut side = None;
                let mut der = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::BasisIDerivs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "i" => ::serde::de::set(&mut i, "i", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "side" => ::serde::de::set(&mut side, "side", __value)?,
                        "der" => ::serde::de::set(&mut der, "der", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::BasisIDerivs {
                    crv: ::serde::de::required(crv, "crv")?,
                    i: ::serde::de::required(i, "i")?,
                    u: ::serde::de::required(u, "u")?,
                    side: side.unwrap_or_default(),
                    der: ::serde::de::required(der, "der")?,
                })
            }
            "global_max" => {
                const __FIELDS: &[&str] = &["crv", "i", "tol"];
                let mut crv = None;
                let mut i = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::GlobalMax", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "i" => ::serde::de::set(&mut i, "i", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::GlobalMax {
                    crv: ::serde::de::required(crv, "crv")?,
                    i: ::serde::de::required(i, "i")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "degenerate" => {
                const __FIELDS: &[&str] = &["crv", "tol"];
                let mut crv = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Degenerate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Degenerate {
                    crv: ::serde::de::required(crv, "crv")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "frame" => {
                const __FIELDS: &[&str] = &["o", "x", "y"];
                let mut o = None;
                let mut x = None;
                let mut y = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Frame", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Frame {
                    o: ::serde::de::required(o, "o")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

impl Inputs {
    fn crv(&self) -> Option<&CrvIn> {
        match self {
            Inputs::Knots { .. } | Inputs::Fixup { .. } | Inputs::Frame { .. } => None,
            Inputs::Copy { crv }
            | Inputs::Bez { crv }
            | Inputs::Split { crv, .. }
            | Inputs::Trim { crv, .. }
            | Inputs::Epolygon { crv, .. }
            | Inputs::BasisDerivs { crv, .. }
            | Inputs::RatDerivs { crv, .. }
            | Inputs::CrvDerivs { crv, .. }
            | Inputs::BasisEval { crv, .. }
            | Inputs::CrvEval { crv, .. }
            | Inputs::RemoveKnots { crv, .. }
            | Inputs::SpanMaxima { crv, .. }
            | Inputs::BasisIEval { crv, .. }
            | Inputs::MaxErr { crv, .. }
            | Inputs::BasisIDerivs { crv, .. }
            | Inputs::GlobalMax { crv, .. }
            | Inputs::Degenerate { crv, .. } => Some(crv),
        }
    }

    /// The case's parameters `(u, side)` resolved against its curve.
    fn params(&self, c: Option<&InlineCrv>) -> Result<(f64, f64, SideIn), HarnessError> {
        let need = || harness("parameter needs a curve");
        let g = |p: Param| c.ok_or_else(need).and_then(|c| p.get(c));
        Ok(match self {
            Inputs::Split { u, .. } => (g(*u)?, 0.0, SideIn::Left),
            Inputs::Trim { ul, ur, .. } => (g(*ul)?, g(*ur)?, SideIn::Left),
            Inputs::BasisDerivs { u, side, .. }
            | Inputs::RatDerivs { u, side, .. }
            | Inputs::CrvDerivs { u, side, .. }
            | Inputs::BasisEval { u, side, .. }
            | Inputs::CrvEval { u, side, .. }
            | Inputs::BasisIEval { u, side, .. }
            | Inputs::BasisIDerivs { u, side, .. } => (g(*u)?, 0.0, *side),
            _ => (0.0, 0.0, SideIn::Left),
        })
    }
}

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -----------------------------------------------------------------------

fn read_smc(path: &str) -> Result<InlineCrv, HarnessError> {
    let c = crate::fixtures::text_curve::read(path)?;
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

/// Splits `k` values at `at` into `key`.
fn vals(flat: &[f64], at: &mut usize, key: &str, k: usize, out: Output) -> Result<Output, HarnessError> {
    Ok(out.values(key, take(flat, at, k)?.to_vec()))
}

/// Splits a flat record into keys; `p` is the input curve's degree (0 without one).
fn to_output(i: &Inputs, p: usize, flat: &[f64]) -> Result<Output, HarnessError> {
    let mut at = 0usize;
    let status = take(flat, &mut at, 1)?.to_vec();
    let ok = status == [0.0];
    let mut out = Output::new().values("status", status);
    let a = &mut at;
    if let Inputs::RemoveKnots { .. } = i {
        out = split_dump(flat, a, "", out)?;
    } else if ok {
        out = match i {
            Inputs::Knots { .. } => {
                let k = take(flat, a, 1)?.to_vec();
                let n = count(k.first().copied().unwrap_or(f64::NAN))?;
                out = out.values("count", k);
                out = vals(flat, a, "knots", n, out)?;
                vals(flat, a, "mults", n, out)?
            }
            Inputs::Fixup { u, .. } => vals(flat, a, "u", u.len(), out)?,
            Inputs::Copy { .. } | Inputs::Trim { .. } => split_dump(flat, a, "", out)?,
            Inputs::Bez { .. } => {
                let k = take(flat, a, 1)?.to_vec();
                let n = count(k.first().copied().unwrap_or(f64::NAN))?;
                out = out.values("count", k);
                for s in 0..n {
                    out = split_dump(flat, a, &format!("seg{s}_"), out)?;
                }
                out
            }
            Inputs::Split { .. } => {
                out = split_dump(flat, a, "l_", out)?;
                split_dump(flat, a, "r_", out)?
            }
            Inputs::Epolygon { .. } => {
                let k = take(flat, a, 1)?.to_vec();
                let n = count(k.first().copied().unwrap_or(f64::NAN))?;
                out = out.values("count", k);
                vals(flat, a, "pts", 3 * n, out)?
            }
            Inputs::BasisDerivs { der, .. } | Inputs::RatDerivs { der, .. } => {
                out = vals(flat, a, "span", 1, out)?;
                vals(flat, a, "nd", (der + 1) * (p + 1), out)?
            }
            Inputs::CrvDerivs { der, .. } => vals(flat, a, "cd", 3 * (der + 1), out)?,
            Inputs::BasisEval { .. } => {
                out = vals(flat, a, "span", 1, out)?;
                vals(flat, a, "n", p + 1, out)?
            }
            Inputs::CrvEval { .. } => vals(flat, a, "c", 3, out)?,
            Inputs::RemoveKnots { .. } => out,
            Inputs::SpanMaxima { .. } => {
                out = vals(flat, a, "min", p + 1, out)?;
                out = vals(flat, a, "max", p + 1, out)?;
                vals(flat, a, "u", 1, out)?
            }
            Inputs::BasisIEval { .. } => vals(flat, a, "n", 1, out)?,
            Inputs::MaxErr { .. } => vals(flat, a, "br", 1, out)?,
            Inputs::BasisIDerivs { der, .. } => vals(flat, a, "nd", der + 1, out)?,
            Inputs::GlobalMax { .. } => vals(flat, a, "max", 2, out)?,
            Inputs::Degenerate { .. } => vals(flat, a, "degenerate", 1, out)?,
            Inputs::Frame { .. } => vals(flat, a, "frame", 9, out)?,
        };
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

/// The returned flag of a Rust error: `14` for `NL_INP_ERR` (only `sm_CrvTrim`
/// returns that number), `1` for any other upstream error (including `sm_BasisEval`'s
/// domain-end flag, `Unsupported`), `-1` for a port-only one.
fn status(e: &SolidError) -> f64 {
    match e {
        e if nlib_number(e) == Some(14) => 14.0,
        e if nlib_number(e).is_some() => 1.0,
        SolidError::Degenerate { .. }
        | SolidError::NotConverged { .. }
        | SolidError::Unsupported { .. } => 1.0,
        _ => -1.0,
    }
}

fn push3(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn knot_vec(u: &[f64]) -> Result<KnotVector<'_>, SolidError> {
    KnotVector::from_slice(u)
}

fn rust_body(i: &Inputs, cur: Option<Curve>, prm: (f64, f64, SideIn), o: &mut Vec<f64>) -> Result<(), SolidError> {
    let (u, v, side) = (prm.0, prm.1, prm.2.side());
    let need = || SolidError::InvalidInput {
        operation: "difftest::nurbs_nurbs_crv",
        reason: "case needs a curve",
    };
    match i {
        Inputs::Knots { u: k, ivl } => {
            let e = ivl.map(|[a, b]| Extent1d::from_min_max(a, b));
            let (knots, mults) = nc::get_knots(&knot_vec(k)?, e.as_ref());
            o.push(knots.len() as f64);
            o.extend_from_slice(&knots);
            o.extend(mults.iter().map(|&m| m as f64));
            return Ok(());
        }
        Inputs::Fixup { u: k, tol } => {
            let mut k = k.clone();
            nc::fixup_knot_vector(&mut k, *tol);
            o.extend_from_slice(&k);
            return Ok(());
        }
        Inputs::Frame { o: po, x, y } => {
            let f = Axis2Placement::new(v3(*po), v3(*x), v3(*y));
            let (a, b, c) = nc::extract_frame(&f);
            push3(o, a);
            push3(o, b);
            push3(o, c);
            return Ok(());
        }
        _ => {}
    }
    let mut cur = cur.ok_or_else(need)?;
    let p = cur.degree();
    match i {
        Inputs::Knots { .. } | Inputs::Fixup { .. } | Inputs::Frame { .. } => {}
        Inputs::Copy { .. } => dump(o, &nc::copy_nurb_curve(&nc::copy_nurb_curve(&cur))),
        Inputs::Bez { .. } => {
            let segs = nc::create_bez_segments(&cur)?;
            o.push(segs.len() as f64);
            for s in &segs {
                dump(o, s);
            }
        }
        Inputs::Split { .. } => {
            let (l, r) = nc::crv_split(&cur, u)?;
            dump(o, &l);
            dump(o, &r);
        }
        Inputs::Trim { .. } => dump(o, &nc::crv_trim(&cur, u, v)?),
        Inputs::Epolygon { k, l, .. } => {
            let pts = nc::crv_get_epolygon(&cur, *k, *l)?;
            o.push(pts.len() as f64);
            for q in pts {
                push3(o, q);
            }
        }
        Inputs::BasisDerivs { der, .. } | Inputs::RatDerivs { der, .. } => {
            let bd = if let Inputs::BasisDerivs { .. } = i {
                nc::basis_derivs(&cur.knot_vector()?, p, u, side, *der)?
            } else {
                nc::crv_rational_basis_derivs(&cur, u, side, *der)?
            };
            o.push(bd.span as f64);
            for row in &bd.values {
                o.extend_from_slice(row);
            }
        }
        Inputs::CrvDerivs { der, .. } => {
            for d in nc::crv_derivs(&cur, u, side, *der)? {
                push3(o, d);
            }
        }
        Inputs::BasisEval { .. } => {
            let b = nc::basis_eval(&cur.knot_vector()?, p, u, side)?;
            o.push(b.span as f64);
            o.extend_from_slice(&b.values);
        }
        Inputs::CrvEval { .. } => push3(o, nc::crv_eval(&cur, u, side)?),
        Inputs::RemoveKnots { tol, .. } => {
            // The flag replaces the leading status; the curve always follows.
            let flag = nc::crv_remove_knots(&mut cur, *tol)?;
            if let Some(s) = o.first_mut() {
                *s = if flag { 1.0 } else { 0.0 };
            }
            dump(o, &cur);
        }
        Inputs::SpanMaxima { i, tol, .. } => {
            let sm = nc::basis_find_all_span_maxima(&cur.knot_vector()?, *i, p, *tol)?;
            o.extend_from_slice(&sm.min);
            o.extend_from_slice(&sm.max);
            o.push(sm.u);
        }
        Inputs::BasisIEval { i, .. } => o.push(nc::basis_i_eval(&cur.knot_vector()?, *i, p, u, side)?),
        Inputs::MaxErr { r, s, .. } => o.push(nc::crv_remove_knot_max_err(&cur, *r, *s)?),
        Inputs::BasisIDerivs { i, der, .. } => {
            o.extend(nc::basis_i_derivs(&cur.knot_vector()?, *i, p, u, side, *der)?);
        }
        Inputs::GlobalMax { i, tol, .. } => {
            let (mx, at) = nc::basis_find_global_max(&cur.knot_vector()?, *i, p, *tol)?;
            o.extend([mx, at]);
        }
        Inputs::Degenerate { tol, .. } => {
            o.push(if nc::is_ncrv_degenerate(&cur, *tol)? { 1.0 } else { 0.0 });
        }
    }
    Ok(())
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let c = i.crv().map(resolve).transpose()?;
    let cur = c.as_ref().map(to_curve).transpose()?;
    // Parameters first, so a bad knot index is a harness error on both sides.
    let prm = i.params(c.as_ref())?;
    let p = c.as_ref().map_or(0, |c| c.p);
    let mut o = vec![0.0];
    match rust_body(i, cur, prm, &mut o) {
        Ok(()) => to_output(i, p, &o),
        Err(e) => match Output::unported(&e) {
            Some(d) => Ok(d),
            None => to_output(i, p, &[status(&e)]).or_else(|_| Ok(Output::err(e.to_string()))),
        },
    }
}

// ---- generated cases --------------------------------------------------------------

/// A random clamped curve: degree 1..=5 (rarely up to 8), interior knots with
/// multiplicities up to `p`, 2D or 3D, rational or not.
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
    let n = p + inner.len();
    let mut u = vec![a; p + 1];
    u.extend(inner);
    u.extend(std::iter::repeat_n(b, p + 1));
    let three_d = rng.chance(0.8);
    let rational = rng.chance(0.3);
    let degenerate = rng.chance(0.03);
    let base = rng.point3(-10.0, 10.0);
    let cpts = (0..=n)
        .map(|_| {
            let [x, y, z] = if degenerate { base } else { rng.point3(-10.0, 10.0) };
            let w = if rational { rng.uniform(0.3, 3.0) } else { 1.0 };
            let z = if three_d { z * w } else { NOZ };
            [x * w, y * w, z, if rational { w } else { NOW }]
        })
        .collect();
    InlineCrv { cpts, p, u }
}

/// `v[i]`, or the default when out of range (generator inputs only).
fn at<T: Copy + Default>(v: &[T], i: usize) -> T {
    v.get(i).copied().unwrap_or_default()
}

/// A uniformly chosen entry of `v`.
fn pick<T: Copy + Default>(rng: &mut Rng, v: &[T]) -> T {
    at(v, rng.below(v.len() as u64) as usize)
}

/// The first and last knot.
fn ends(c: &InlineCrv) -> (f64, f64) {
    (
        c.u.first().copied().unwrap_or(0.0),
        c.u.last().copied().unwrap_or(1.0),
    )
}

/// `alpha * a + beta * b` on homogeneous points, keeping the 2D / non-rational markers.
fn mix(alpha: f64, a: [f64; 4], beta: f64, b: [f64; 4]) -> [f64; 4] {
    let z = if a[2] == NOZ { NOZ } else { alpha * a[2] + beta * b[2] };
    let w = if a[3] == NOW { NOW } else { alpha * a[3] + beta * b[3] };
    [alpha * a[0] + beta * b[0], alpha * a[1] + beta * b[1], z, w]
}

/// Inserts `v` once (Boehm); unchanged when `v` is outside the interior or already
/// has multiplicity `p`.
fn insert_knot(c: &InlineCrv, v: f64) -> InlineCrv {
    let p = c.p;
    let m = c.u.len() - 1;
    let (Some(&a), Some(&b)) = (c.u.get(p), c.u.get(m - p)) else {
        return c.clone();
    };
    if v <= a || v >= b {
        return c.clone();
    }
    let k = (p..m - p).rfind(|&j| at(&c.u, j) <= v).unwrap_or(p);
    let s = c.u.iter().filter(|&&x| x == v).count();
    if s >= p {
        return c.clone();
    }
    let n = c.cpts.len() - 1;
    let mut q = Vec::with_capacity(n + 2);
    for i in 0..=n + 1 {
        let pt = if i + p <= k {
            at(&c.cpts, i)
        } else if i > k - s {
            at(&c.cpts, i - 1)
        } else {
            let al = (v - at(&c.u, i)) / (at(&c.u, i + p) - at(&c.u, i));
            mix(al, at(&c.cpts, i), 1.0 - al, at(&c.cpts, i - 1))
        };
        q.push(pt);
    }
    let mut u = c.u.clone();
    u.insert(k + 1, v);
    InlineCrv { cpts: q, p, u }
}

/// A parameter in or near the domain: random interior, a knot, an end, or outside.
fn gen_u(rng: &mut Rng, c: &InlineCrv) -> Param {
    let (a, b) = ends(c);
    match rng.below(10) {
        0..=4 => Param::Value(rng.uniform(a, b)),
        5..=7 => Param::Knot {
            knot: rng.below(c.u.len() as u64) as usize,
        },
        8 => Param::Value(if rng.chance(0.5) { a } else { b }),
        _ => Param::Value(rng.uniform(a - 0.1 * (b - a), b + 0.1 * (b - a))),
    }
}

fn gen_side(rng: &mut Rng) -> SideIn {
    if rng.chance(0.5) {
        SideIn::Left
    } else {
        SideIn::Right
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    let mut c = gen_crv(rng);
    let n = c.cpts.len() - 1;
    let p = c.p;
    let crv = |c: &InlineCrv| CrvIn::Inline(c.clone());
    match rng.below(20) {
        0 => {
            let mut u: Vec<f64> = (0..=rng.below(12)).map(|_| rng.uniform(-3.0, 3.0)).collect();
            u.sort_by(f64::total_cmp);
            if rng.chance(0.3) && u.len() > 1 {
                let u0 = at(&u, 0);
                if let Some(x) = u.get_mut(1) {
                    *x = u0 + rng.uniform(0.0, 2e-12);
                }
            }
            let ivl = if rng.chance(0.5) {
                Some([rng.uniform(-3.0, 3.0), rng.uniform(-3.0, 3.0)])
            } else {
                None
            };
            Inputs::Knots { u, ivl }
        }
        1 => Inputs::Copy { crv: crv(&c) },
        2 => {
            let tol = pick(rng, &[1e-8, 1.2e-8, 1e-4, 0.05, 0.3]);
            let mut u: Vec<f64> = Vec::new();
            let mut x = rng.uniform(-2.0, 2.0);
            for _ in 0..2 + rng.below(12) {
                u.push(x);
                x += match rng.below(4) {
                    0 => 0.0,
                    1 => rng.uniform(0.0, 1e-11),
                    2 => rng.uniform(0.0, 2.0 * tol),
                    _ => rng.uniform(0.0, 1.0),
                };
            }
            Inputs::Fixup { u, tol }
        }
        3 => Inputs::Bez { crv: crv(&c) },
        4 => Inputs::Split {
            u: gen_u(rng, &c),
            crv: crv(&c),
        },
        5 => {
            let (a, b) = ends(&c);
            let (ul, ur) = if rng.chance(0.1) {
                (gen_u(rng, &c), gen_u(rng, &c))
            } else {
                let mut x = rng.uniform(a, b);
                let mut y = rng.uniform(a, b);
                if x > y {
                    std::mem::swap(&mut x, &mut y);
                }
                let pick = |rng: &mut Rng, v: f64| {
                    if rng.chance(0.25) {
                        Param::Knot {
                            knot: rng.below(c.u.len() as u64) as usize,
                        }
                    } else {
                        Param::Value(v)
                    }
                };
                (pick(rng, x), pick(rng, y))
            };
            Inputs::Trim { crv: crv(&c), ul, ur }
        }
        6 => {
            let k = rng.below(n as u64 + 2) as usize;
            let l = (k + rng.below(4) as usize).min(n + 3);
            Inputs::Epolygon { crv: crv(&c), k, l }
        }
        7 | 8 => {
            let der = rng.below(5) as usize;
            let u = gen_u(rng, &c);
            let side = gen_side(rng);
            if rng.below(2) == 0 {
                Inputs::BasisDerivs { crv: crv(&c), u, side, der }
            } else {
                Inputs::RatDerivs { crv: crv(&c), u, side, der }
            }
        }
        9 => {
            let der = pick(rng, &[0, 1, 2, 3, 4, 4, 6, 8]);
            Inputs::CrvDerivs {
                u: gen_u(rng, &c),
                side: gen_side(rng),
                crv: crv(&c),
                der,
            }
        }
        10 => Inputs::BasisEval {
            u: gen_u(rng, &c),
            side: gen_side(rng),
            crv: crv(&c),
        },
        11 => Inputs::CrvEval {
            u: gen_u(rng, &c),
            side: gen_side(rng),
            crv: crv(&c),
        },
        12 | 13 => {
            // Insert knots so some are removable.
            for _ in 0..rng.below(6) {
                let (a, b) = ends(&c);
                let v = if rng.chance(0.4) {
                    pick(rng, &c.u)
                } else {
                    rng.uniform(a, b)
                };
                c = insert_knot(&c, v);
            }
            let tol = pick(rng, &[0.0, 1e-12, 1e-9, 1e-6, 1e-3, 0.1, 1.0, 1e3]);
            Inputs::RemoveKnots { crv: crv(&c), tol }
        }
        14 => Inputs::SpanMaxima {
            i: rng.below(n as u64 + 2) as usize,
            tol: pick(rng, &[1e-12, 1e-10, 1e-5 * (ends(&c).1 - ends(&c).0)]),
            crv: crv(&c),
        },
        15 => Inputs::BasisIEval {
            i: rng.below(n as u64 + 2) as usize,
            u: gen_u(rng, &c),
            side: gen_side(rng),
            crv: crv(&c),
        },
        16 => {
            let mut cands = Vec::new();
            for r in p + 1..=n {
                if at(&c.u, r) != at(&c.u, r + 1) {
                    let s = (0..=r).rev().take_while(|&k| at(&c.u, k) == at(&c.u, r)).count();
                    cands.push((r, s));
                }
            }
            if cands.is_empty() {
                Inputs::Bez { crv: crv(&c) }
            } else {
                let (r, s) = pick(rng, &cands);
                Inputs::MaxErr { crv: crv(&c), r, s }
            }
        }
        17 => Inputs::BasisIDerivs {
            i: rng.below(n as u64 + 2) as usize,
            u: gen_u(rng, &c),
            side: gen_side(rng),
            der: rng.below(7) as usize,
            crv: crv(&c),
        },
        18 => Inputs::GlobalMax {
            i: rng.below(n as u64 + 2) as usize,
            tol: pick(rng, &[1e-12, 1e-10, 1e-5 * (ends(&c).1 - ends(&c).0)]),
            crv: crv(&c),
        },
        _ => {
            if rng.chance(0.3) {
                Inputs::Frame {
                    o: rng.point3(-10.0, 10.0),
                    x: rng.point3(-1.0, 1.0),
                    y: rng.point3(-1.0, 1.0),
                }
            } else {
                Inputs::Degenerate {
                    tol: pick(rng, &[1e-12, 1e-6, 1e-3, 20.0]),
                    crv: crv(&c),
                }
            }
        }
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "nurbs.nurbs_crv"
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
