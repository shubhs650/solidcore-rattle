// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `nlib.knots`: knot vectors and B-spline basis functions.
//!
//! Ported from upstream `source/SMLib/src/NL_BasisBasic.cpp`; checked against its golden.
//! Rust: `solidcore::nurbs::knots`.
//!
//! | op (`inputs.op`)     | Rust                                   | upstream                         |
//! |----------------------|----------------------------------------|----------------------------------|
//! | `roundtrip`          | `KnotVector::new` + `set_last_index`   | `N_KnotVectorFromRealArray`, `N_SetKnotIndex`, `N_KnotVectorGetKnots` |
//! | `param_checks`       | `is_param_out_of_bounds`, `is_end_param` | `N_KnotVectorIsParamOutOfBounds`, `N_KnotVectorIsEndParam` |
//! | `is_valid`           | `validate`                             | `N_KnotVectorIsValid`            |
//! | `span_count`         | `span_count`                           | `N_BasisGetSpanCount`            |
//! | `find_span`          | `find_span`                            | `N_BasisFindSpan`                |
//! | `find_span_and_mult` | `find_span_and_mult`                   | `N_BasisFindSpanAndMult`         |
//! | `basis_eval`         | `basis_eval`                           | `N_BasisEval`                    |
//! | `basis_i_eval`       | `basis_i_eval`                         | `N_BasisIEval`                   |
//! | `basis_i_derivs`     | `basis_i_derivs`                       | `N_BasisIDerivs`                 |
//!
//! Errors are normalised to `nlib_<NL_*_ERR number>` on both sides. Every case runs
//! with at least [`MIN_GENERATED`] generated inputs (more with `--seeds`).

use serde_json::Value;

use solidcore::error::nurbs::nlib_number;
use solidcore::nurbs::knots::{KnotVector, Side};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 1200;

/// `nlib.knots` runner.
pub struct Runner;

/// `NL_LEFT` / `NL_RIGHT`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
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

#[derive(Debug, Clone)]
enum Inputs {
    Roundtrip {
        buf: Vec<f64>,
        m: usize,
        new_m: usize,
    },
    ParamChecks {
        knots: Vec<f64>,
        u: f64,
    },
    IsValid {
        knots: Vec<f64>,
        degree: usize,
    },
    SpanCount {
        knots: Vec<f64>,
        degree: usize,
    },
    FindSpan {
        knots: Vec<f64>,
        degree: usize,
        u: f64,
        flag: Flag,
    },
    FindSpanAndMult {
        knots: Vec<f64>,
        degree: usize,
        u: f64,
        flag: Flag,
    },
    BasisEval {
        knots: Vec<f64>,
        degree: usize,
        u: f64,
        flag: Flag,
    },
    BasisIEval {
        knots: Vec<f64>,
        index: usize,
        degree: usize,
        u: f64,
        flag: Flag,
    },
    BasisIDerivs {
        knots: Vec<f64>,
        index: usize,
        degree: usize,
        u: f64,
        flag: Flag,
        der: usize,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::Roundtrip { buf, m, new_m } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"roundtrip")?;
                __state.serialize_field("buf", buf)?;
                __state.serialize_field("m", m)?;
                __state.serialize_field("new_m", new_m)?;
                __state.end()
            }
            Inputs::ParamChecks { knots, u } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"param_checks")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("u", u)?;
                __state.end()
            }
            Inputs::IsValid { knots, degree } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"is_valid")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("degree", degree)?;
                __state.end()
            }
            Inputs::SpanCount { knots, degree } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"span_count")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("degree", degree)?;
                __state.end()
            }
            Inputs::FindSpan { knots, degree, u, flag } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"find_span")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("degree", degree)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("flag", flag)?;
                __state.end()
            }
            Inputs::FindSpanAndMult { knots, degree, u, flag } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"find_span_and_mult")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("degree", degree)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("flag", flag)?;
                __state.end()
            }
            Inputs::BasisEval { knots, degree, u, flag } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"basis_eval")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("degree", degree)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("flag", flag)?;
                __state.end()
            }
            Inputs::BasisIEval { knots, index, degree, u, flag } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"basis_i_eval")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("index", index)?;
                __state.serialize_field("degree", degree)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("flag", flag)?;
                __state.end()
            }
            Inputs::BasisIDerivs { knots, index, degree, u, flag, der } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 7)?;
                __state.serialize_field("op", &"basis_i_derivs")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("index", index)?;
                __state.serialize_field("degree", degree)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("flag", flag)?;
                __state.serialize_field("der", der)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["roundtrip", "param_checks", "is_valid", "span_count", "find_span", "find_span_and_mult", "basis_eval", "basis_i_eval", "basis_i_derivs"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "roundtrip" => {
                const __FIELDS: &[&str] = &["buf", "m", "new_m"];
                let mut buf = None;
                let mut m = None;
                let mut new_m = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Roundtrip", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "buf" => ::serde::de::set(&mut buf, "buf", __value)?,
                        "m" => ::serde::de::set(&mut m, "m", __value)?,
                        "new_m" => ::serde::de::set(&mut new_m, "new_m", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Roundtrip {
                    buf: ::serde::de::required(buf, "buf")?,
                    m: ::serde::de::required(m, "m")?,
                    new_m: ::serde::de::required(new_m, "new_m")?,
                })
            }
            "param_checks" => {
                const __FIELDS: &[&str] = &["knots", "u"];
                let mut knots = None;
                let mut u = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ParamChecks", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ParamChecks {
                    knots: ::serde::de::required(knots, "knots")?,
                    u: ::serde::de::required(u, "u")?,
                })
            }
            "is_valid" => {
                const __FIELDS: &[&str] = &["knots", "degree"];
                let mut knots = None;
                let mut degree = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::IsValid", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::IsValid {
                    knots: ::serde::de::required(knots, "knots")?,
                    degree: ::serde::de::required(degree, "degree")?,
                })
            }
            "span_count" => {
                const __FIELDS: &[&str] = &["knots", "degree"];
                let mut knots = None;
                let mut degree = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SpanCount", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SpanCount {
                    knots: ::serde::de::required(knots, "knots")?,
                    degree: ::serde::de::required(degree, "degree")?,
                })
            }
            "find_span" => {
                const __FIELDS: &[&str] = &["knots", "degree", "u", "flag"];
                let mut knots = None;
                let mut degree = None;
                let mut u = None;
                let mut flag = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::FindSpan", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "flag" => ::serde::de::set(&mut flag, "flag", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::FindSpan {
                    knots: ::serde::de::required(knots, "knots")?,
                    degree: ::serde::de::required(degree, "degree")?,
                    u: ::serde::de::required(u, "u")?,
                    flag: ::serde::de::required(flag, "flag")?,
                })
            }
            "find_span_and_mult" => {
                const __FIELDS: &[&str] = &["knots", "degree", "u", "flag"];
                let mut knots = None;
                let mut degree = None;
                let mut u = None;
                let mut flag = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::FindSpanAndMult", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "flag" => ::serde::de::set(&mut flag, "flag", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::FindSpanAndMult {
                    knots: ::serde::de::required(knots, "knots")?,
                    degree: ::serde::de::required(degree, "degree")?,
                    u: ::serde::de::required(u, "u")?,
                    flag: ::serde::de::required(flag, "flag")?,
                })
            }
            "basis_eval" => {
                const __FIELDS: &[&str] = &["knots", "degree", "u", "flag"];
                let mut knots = None;
                let mut degree = None;
                let mut u = None;
                let mut flag = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::BasisEval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "flag" => ::serde::de::set(&mut flag, "flag", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::BasisEval {
                    knots: ::serde::de::required(knots, "knots")?,
                    degree: ::serde::de::required(degree, "degree")?,
                    u: ::serde::de::required(u, "u")?,
                    flag: ::serde::de::required(flag, "flag")?,
                })
            }
            "basis_i_eval" => {
                const __FIELDS: &[&str] = &["knots", "index", "degree", "u", "flag"];
                let mut knots = None;
                let mut index = None;
                let mut degree = None;
                let mut u = None;
                let mut flag = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::BasisIEval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "index" => ::serde::de::set(&mut index, "index", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "flag" => ::serde::de::set(&mut flag, "flag", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::BasisIEval {
                    knots: ::serde::de::required(knots, "knots")?,
                    index: ::serde::de::required(index, "index")?,
                    degree: ::serde::de::required(degree, "degree")?,
                    u: ::serde::de::required(u, "u")?,
                    flag: ::serde::de::required(flag, "flag")?,
                })
            }
            "basis_i_derivs" => {
                const __FIELDS: &[&str] = &["knots", "index", "degree", "u", "flag", "der"];
                let mut knots = None;
                let mut index = None;
                let mut degree = None;
                let mut u = None;
                let mut flag = None;
                let mut der = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::BasisIDerivs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "index" => ::serde::de::set(&mut index, "index", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "flag" => ::serde::de::set(&mut flag, "flag", __value)?,
                        "der" => ::serde::de::set(&mut der, "der", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::BasisIDerivs {
                    knots: ::serde::de::required(knots, "knots")?,
                    index: ::serde::de::required(index, "index")?,
                    degree: ::serde::de::required(degree, "degree")?,
                    u: ::serde::de::required(u, "u")?,
                    flag: ::serde::de::required(flag, "flag")?,
                    der: ::serde::de::required(der, "der")?,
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

fn i64_of(v: usize) -> Result<i64, HarnessError> {
    i64::try_from(v).map_err(|_| harness(format!("{v} does not fit i64")))
}

/// Rust failure -> normalised output (`Unported` -> deferred case). Non-NLib errors (`InvalidInput`: an index
/// upstream would read out of bounds) cannot match any C++ output, so such a case
/// fails, as it should within the wrapper's domain.
fn rust_err(e: &SolidError) -> Output {
    if let Some(d) = Output::unported(e) {
        return d;
    }
    match e {
        e if nlib_number(e).is_some() => {
            Output::err(format!("nlib_{}", nlib_number(e).unwrap_or_default()))
        }
        other => Output::err(format!("rust: {other}")),
    }
}

fn kv(knots: &[f64]) -> Result<KnotVector<'_>, HarnessError> {
    KnotVector::from_slice(knots).map_err(|e| harness(e.to_string()))
}

fn usize_out(v: usize) -> Result<i64, HarnessError> {
    i64_of(v)
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let out: Result<Output, SolidError> = match i {
        Inputs::Roundtrip { buf, m, new_m } => {
            match KnotVector::new(buf, *m).and_then(|mut k| {
                k.set_last_index(*new_m)?;
                Ok(k)
            }) {
                Ok(k) => Ok(Output::new()
                    .int("m", usize_out(k.last_index())?)
                    .values("knots", k.knots().to_vec())),
                Err(e) => Err(e),
            }
        }
        Inputs::ParamChecks { knots, u } => {
            let k = kv(knots)?;
            Ok(Output::new()
                .int("out_of_bounds", i64::from(k.is_param_out_of_bounds(*u)))
                .int("end_param", i64::from(k.is_end_param(*u))))
        }
        Inputs::IsValid { knots, degree } => kv(knots)?
            .validate(*degree)
            .map(|()| Output::new().int("valid", 1)),
        Inputs::SpanCount { knots, degree } => {
            let n = kv(knots)?.span_count(*degree);
            Ok(Output::new().int("count", usize_out(n)?))
        }
        Inputs::FindSpan {
            knots,
            degree,
            u,
            flag,
        } => match kv(knots)?.find_span(*degree, *u, flag.side()) {
            Ok(s) => Ok(Output::new().int("span", usize_out(s)?)),
            Err(e) => Err(e),
        },
        Inputs::FindSpanAndMult {
            knots,
            degree,
            u,
            flag,
        } => match kv(knots)?.find_span_and_mult(*degree, *u, flag.side()) {
            Ok((s, m)) => Ok(Output::new()
                .int("span", usize_out(s)?)
                .int("mult", usize_out(m)?)),
            Err(e) => Err(e),
        },
        Inputs::BasisEval {
            knots,
            degree,
            u,
            flag,
        } => match kv(knots)?.basis_eval(*degree, *u, flag.side()) {
            Ok(b) => Ok(Output::new()
                .int("span", usize_out(b.span)?)
                .values("basis", b.values)),
            Err(e) => Err(e),
        },
        Inputs::BasisIEval {
            knots,
            index,
            degree,
            u,
            flag,
        } => kv(knots)?
            .basis_i_eval(*index, *degree, *u, flag.side())
            .map(|v| Output::new().scalar("value", v)),
        Inputs::BasisIDerivs {
            knots,
            index,
            degree,
            u,
            flag,
            der,
        } => kv(knots)?
            .basis_i_derivs(*index, *degree, *u, flag.side(), *der)
            .map(|d| Output::new().values("derivs", d)),
    };
    Ok(out.unwrap_or_else(|e| rust_err(&e)))
}

// ---- generator -------------------------------------------------------------------

/// Kind of knot vector to generate.
#[derive(Clone, Copy)]
enum Shape {
    /// End multiplicity p+1, interior multiplicity <= p.
    Clamped,
    /// Non-decreasing knots without clamped ends.
    Unclamped,
    /// Clamped with extra end knots (zero-length end spans, upstream's [B405] case).
    OverClamped,
    /// Clamped but with an interior knot of multiplicity p+1 or more.
    OverMultiple,
    /// Arbitrary (possibly decreasing) knots.
    Scrambled,
}

fn pick_shape(rng: &mut Rng) -> Shape {
    let r = rng.unit();
    if r < 0.55 {
        Shape::Clamped
    } else if r < 0.72 {
        Shape::Unclamped
    } else if r < 0.84 {
        Shape::OverClamped
    } else if r < 0.94 {
        Shape::OverMultiple
    } else {
        Shape::Scrambled
    }
}

fn pick_degree(rng: &mut Rng) -> usize {
    let r = rng.unit();
    if r < 0.08 {
        0
    } else if r < 0.85 {
        1 + rng.below(5) as usize
    } else if r < 0.97 {
        6 + rng.below(6) as usize
    } else {
        // NL_MAXDEG and NL_MAXDEG + 1 (the largest upstream N_BasisEval accepts).
        17 + rng.below(2) as usize
    }
}

/// A knot value: integer-valued (exact ties and dyadic arithmetic) or arbitrary.
fn knot_value(rng: &mut Rng, a: f64, b: f64, integral: bool) -> f64 {
    if integral {
        rng.range_i64(a as i64, b as i64) as f64
    } else {
        rng.uniform(a, b)
    }
}

fn gen_knots(rng: &mut Rng, p: usize, shape: Shape) -> Vec<f64> {
    let integral = rng.chance(0.3);
    let (a, b) = if integral {
        let a = rng.range_i64(-5, 5) as f64;
        (a, a + rng.range_i64(1, 12) as f64)
    } else {
        let scale = *rng
            .choose(&[1e-3, 1.0, 1.0, 1.0, 100.0, 1e6])
            .unwrap_or(&1.0);
        let a = rng.uniform(-10.0, 10.0) * scale;
        (a, a + rng.uniform(0.01, 20.0) * scale)
    };
    let n_interior = rng.below(12) as usize;
    let mut interior: Vec<f64> = (0..n_interior)
        .map(|_| knot_value(rng, a, b, integral))
        .filter(|&v| v > a && v < b)
        .collect();
    interior.sort_by(f64::total_cmp);
    // Repeat some interior knots up to multiplicity p (or beyond for OverMultiple).
    let max_mult = match shape {
        Shape::OverMultiple => p + 2,
        _ => p.max(1),
    };
    let mut with_mult = Vec::new();
    for v in interior {
        let mut run = with_mult.iter().rev().take_while(|&&w| w == v).count();
        if run < max_mult {
            with_mult.push(v);
            run += 1;
        }
        while run < max_mult && rng.chance(0.25) {
            with_mult.push(v);
            run += 1;
        }
    }
    if matches!(shape, Shape::OverMultiple) {
        let v = 0.5 * (a + b);
        let at = with_mult.partition_point(|&w| w < v);
        for _ in 0..=p {
            with_mult.insert(at, v);
        }
    }
    let mut knots = Vec::new();
    match shape {
        Shape::Clamped | Shape::OverMultiple => {
            knots.extend(std::iter::repeat_n(a, p + 1));
            knots.extend(with_mult);
            knots.extend(std::iter::repeat_n(b, p + 1));
        }
        Shape::OverClamped => {
            let extra_a = rng.below(p as u64 + 2) as usize;
            let extra_b = rng.below(p as u64 + 2) as usize;
            knots.extend(std::iter::repeat_n(a, p + 1 + extra_a));
            knots.extend(with_mult);
            knots.extend(std::iter::repeat_n(b, p + 1 + extra_b));
        }
        Shape::Unclamped => {
            let lead = rng.below(p as u64 + 1) as usize;
            let mut lo = a;
            let mut pre: Vec<f64> = (0..p + 1 - lead.min(p))
                .map(|_| {
                    lo -= rng.uniform(0.1, 2.0);
                    lo
                })
                .collect();
            pre.reverse();
            knots.extend(pre);
            knots.extend(std::iter::repeat_n(a, lead.max(1)));
            knots.extend(with_mult);
            let mut hi = b;
            knots.push(b);
            for _ in 0..p {
                if rng.chance(0.3) {
                    knots.push(hi);
                } else {
                    hi += rng.uniform(0.1, 2.0);
                    knots.push(hi);
                }
            }
        }
        Shape::Scrambled => {
            knots.extend(std::iter::repeat_n(a, p + 1));
            knots.extend(with_mult);
            knots.extend(std::iter::repeat_n(b, p + 1));
            if knots.len() >= 2 {
                let i = rng.below(knots.len() as u64) as usize;
                let j = rng.below(knots.len() as u64) as usize;
                knots.swap(i, j);
                if let Some(k) = knots.get_mut(i) {
                    *k += rng.uniform(-1.0, 1.0);
                }
            }
        }
    }
    // The span/basis routines need m >= 2p+1.
    while knots.len() < 2 * p + 2 {
        let last = knots.last().copied().unwrap_or(b);
        knots.push(last);
    }
    knots
}

/// A parameter: interior, exactly a knot, the domain or vector ends, outside, a
/// span midpoint, or one ulp away from a knot.
fn gen_param(rng: &mut Rng, knots: &[f64], p: usize) -> f64 {
    let first = knots.first().copied().unwrap_or(0.0);
    let last = knots.last().copied().unwrap_or(1.0);
    let m = knots.len().saturating_sub(1);
    let dom_lo = knots.get(p).copied().unwrap_or(first);
    let dom_hi = knots.get(m.saturating_sub(p)).copied().unwrap_or(last);
    let any_knot = |rng: &mut Rng| *rng.choose(knots).unwrap_or(&first);
    let r = rng.unit();
    if r < 0.35 {
        let (lo, hi) = if dom_lo < dom_hi {
            (dom_lo, dom_hi)
        } else {
            (first, last)
        };
        rng.uniform(lo, hi)
    } else if r < 0.55 {
        any_knot(rng)
    } else if r < 0.70 {
        *rng.choose(&[dom_lo, dom_hi, first, last]).unwrap_or(&first)
    } else if r < 0.80 {
        if rng.chance(0.5) {
            first - rng.uniform(0.0, 2.0)
        } else {
            last + rng.uniform(0.0, 2.0)
        }
    } else if r < 0.90 {
        let j = rng.below(m.max(1) as u64) as usize;
        let a = knots.get(j).copied().unwrap_or(first);
        let b = knots.get(j + 1).copied().unwrap_or(last);
        0.5 * (a + b)
    } else {
        let k = any_knot(rng);
        if rng.chance(0.5) {
            k.next_up()
        } else {
            k.next_down()
        }
    }
}

fn gen_flag(rng: &mut Rng) -> Flag {
    if rng.chance(0.5) {
        Flag::Left
    } else {
        Flag::Right
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    let p = pick_degree(rng);
    let shape = pick_shape(rng);
    let knots = gen_knots(rng, p, shape);
    let u = gen_param(rng, &knots, p);
    let flag = gen_flag(rng);
    // n = m - p - 1 >= p >= 0 by construction.
    let n = knots.len().saturating_sub(p + 2);
    let r = rng.unit();
    if r < 0.04 {
        let len = knots.len();
        let m = rng.below(len as u64) as usize;
        let new_m = rng.below(len as u64) as usize;
        Inputs::Roundtrip {
            buf: knots,
            m,
            new_m,
        }
    } else if r < 0.09 {
        Inputs::ParamChecks { knots, u }
    } else if r < 0.17 {
        // Sometimes the "wrong" degree.
        let degree = if rng.chance(0.7) {
            p
        } else {
            rng.below(p as u64 + 3) as usize
        };
        Inputs::IsValid { knots, degree }
    } else if r < 0.21 {
        Inputs::SpanCount { knots, degree: p }
    } else if r < 0.33 {
        Inputs::FindSpan {
            knots,
            degree: p,
            u,
            flag,
        }
    } else if r < 0.43 {
        Inputs::FindSpanAndMult {
            knots,
            degree: p,
            u,
            flag,
        }
    } else if r < 0.65 {
        Inputs::BasisEval {
            knots,
            degree: p,
            u,
            flag,
        }
    } else if r < 0.82 {
        Inputs::BasisIEval {
            index: rng.below(n as u64 + 2) as usize,
            knots,
            degree: p,
            u,
            flag,
        }
    } else {
        Inputs::BasisIDerivs {
            index: rng.below(n as u64 + 2) as usize,
            der: rng.below(p as u64 + 3) as usize,
            knots,
            degree: p,
            u,
            flag,
        }
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "nlib.knots"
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
