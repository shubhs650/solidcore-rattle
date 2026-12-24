// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `surface.bend_volume`: the bend volume `SmBendVolume`
//! (construction and repair, evaluation with and without compounding, bounding and
//! trimmed boxes, the exact inverse and point solves, domain predicates, copies,
//! equality, database reads).
//!
//! Ported from upstream
//! `source/SMLib/src/SmBendVolume.cpp`; checked against its golden. Rust: `solidcore::surface::bend_volume`
//! through the [`Volume`] dispatch of `solidcore::surface::volume`.
//!
//! A case is a bend (`bend`: optional component-constructor arguments `ctor`, the
//! default constructor without; optional `next` transform `[origin, X, Y, Z]`
//! appended as an owned next map) and an `op` with its parameters. The Rust side
//! produces a flat record; the runner reports its
//! first entry as the `status` int (`0` = `SM_SUCCESS`, else the `SmStatus`; `1007`
//! for a Rust `InvalidInput`, `-1` for a Rust error upstream cannot produce) and the
//! rest as `out`. `trim` and `inv_guess` report their outputs with any status, as
//! upstream writes them on failure too.
//!
//! Deferred cases: `curve_in`, whose `SmCurve::IsOnPositiveSideOfPlanes` belongs to
//! unit `curve.curve_p9`.

use serde_json::Value;

use solidcore::curve::curve::p2::Curve;
use solidcore::curve::line::Line;
use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::pseudo_box::PseudoBox;
use solidcore::geom::solution_array::{ObjectKind, Solution, SolutionArray, SolutionObject};
use solidcore::geom::transform::Transform;
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::surface::bend_volume::BendVolume;
use solidcore::surface::volume::{EvalOptions, Volume, VolumeKind};
use solidcore::topology::database_io::{DatabaseReader, FileType};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::util::v3;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// The runner.
pub struct Runner;

/// Generated cases per run (at least).
pub const MIN_GENERATED: usize = 1500;

/// The database version the stream reads use.
const DB_VERSION: u64 = 30;

/// `SM_INFINITE_PARAMETER`.
const INF: f64 = 1_234_567.0;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -------------------------------------------------------------------------

/// The component constructor's arguments.
#[derive(Debug, Clone)]
struct Ctor {
    c: [f64; 3],
    axis: [f64; 3],
    mid: [f64; 3],
    neutral: f64,
    tol: f64,
}

impl ::serde::Serialize for Ctor {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Ctor", 5)?;
        __state.serialize_field("c", &self.c)?;
        __state.serialize_field("axis", &self.axis)?;
        __state.serialize_field("mid", &self.mid)?;
        __state.serialize_field("neutral", &self.neutral)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Ctor {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["c", "axis", "mid", "neutral", "tol"];
        let mut c = None;
        let mut axis = None;
        let mut mid = None;
        let mut neutral = None;
        let mut tol = None;
        for __entry in ::serde::de::fields(__content, "struct Ctor", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "c" => ::serde::de::set(&mut c, "c", __value)?,
                "axis" => ::serde::de::set(&mut axis, "axis", __value)?,
                "mid" => ::serde::de::set(&mut mid, "mid", __value)?,
                "neutral" => ::serde::de::set(&mut neutral, "neutral", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                _ => {}
            }
        }
        Ok(Ctor {
            c: ::serde::de::required(c, "c")?,
            axis: ::serde::de::required(axis, "axis")?,
            mid: ::serde::de::required(mid, "mid")?,
            neutral: ::serde::de::required(neutral, "neutral")?,
            tol: ::serde::de::required(tol, "tol")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["c", "axis", "mid", "neutral", "tol"]))
    }
}

/// A bend volume: `ctor` (the default constructor when absent) and an optional next
/// transform `[origin, X, Y, Z]`.
#[derive(Debug, Clone)]
struct BendIn {
    ctor: Option<Ctor>,
    next: Option<[[f64; 3]; 4]>,
}

impl ::serde::Serialize for BendIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BendIn", 0 + usize::from(!Option::is_none(&self.ctor)) + usize::from(!Option::is_none(&self.next)))?;
        if !Option::is_none(&self.ctor) {
            __state.serialize_field("ctor", &self.ctor)?;
        }
        if !Option::is_none(&self.next) {
            __state.serialize_field("next", &self.next)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BendIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["ctor", "next"];
        let mut ctor = None;
        let mut next = None;
        for __entry in ::serde::de::fields(__content, "struct BendIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "ctor" => ::serde::de::set(&mut ctor, "ctor", __value)?,
                "next" => ::serde::de::set(&mut next, "next", __value)?,
                _ => {}
            }
        }
        Ok(BendIn {
            ctor: ctor.unwrap_or_default(),
            next: next.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["ctor", "next"]))
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    Info {
        bend: BendIn,
        types: Vec<i64>,
    },
    Eval {
        bend: BendIn,
        p: [f64; 3],
        n: usize,
        comp: bool,
    },
    EvalSimple {
        bend: BendIn,
        p: [f64; 3],
        n: usize,
    },
    BBox {
        bend: BendIn,
        a: [f64; 3],
        b: [f64; 3],
        want_box: bool,
        want_pseudo: bool,
    },
    Trim {
        bend: BendIn,
        a: [f64; 3],
        b: [f64; 3],
    },
    InvGuess {
        bend: BendIn,
        p: [f64; 3],
    },
    Global {
        bend: BendIn,
        p: [f64; 3],
        dom: Option<[[f64; 3]; 2]>,
    },
    Local {
        bend: BendIn,
        p: [f64; 3],
        g: [f64; 3],
        dom: Option<[[f64; 3]; 2]>,
    },
    Preds {
        bend: BendIn,
        p: [f64; 3],
        a: [f64; 3],
        b: [f64; 3],
    },
    CurveIn {
        bend: BendIn,
        a: [f64; 3],
        b: [f64; 3],
    },
    Copy {
        bend: BendIn,
        simple: bool,
    },
    Equal {
        bend: BendIn,
        other: BendIn,
        self_cmp: bool,
    },
    ReadDb {
        data: String,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::Info { bend, types } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"info")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("types", types)?;
                __state.end()
            }
            Inputs::Eval { bend, p, n, comp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"eval")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("comp", comp)?;
                __state.end()
            }
            Inputs::EvalSimple { bend, p, n } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"eval_simple")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            Inputs::BBox { bend, a, b, want_box, want_pseudo } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"b_box")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("want_box", want_box)?;
                __state.serialize_field("want_pseudo", want_pseudo)?;
                __state.end()
            }
            Inputs::Trim { bend, a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"trim")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Inputs::InvGuess { bend, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"inv_guess")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::Global { bend, p, dom } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3 + usize::from(!Option::is_none(dom)))?;
                __state.serialize_field("op", &"global")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("p", p)?;
                if !Option::is_none(dom) {
                    __state.serialize_field("dom", dom)?;
                }
                __state.end()
            }
            Inputs::Local { bend, p, g, dom } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4 + usize::from(!Option::is_none(dom)))?;
                __state.serialize_field("op", &"local")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("g", g)?;
                if !Option::is_none(dom) {
                    __state.serialize_field("dom", dom)?;
                }
                __state.end()
            }
            Inputs::Preds { bend, p, a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"preds")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Inputs::CurveIn { bend, a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"curve_in")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Inputs::Copy { bend, simple } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"copy")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("simple", simple)?;
                __state.end()
            }
            Inputs::Equal { bend, other, self_cmp } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"equal")?;
                __state.serialize_field("bend", bend)?;
                __state.serialize_field("other", other)?;
                __state.serialize_field("self_cmp", self_cmp)?;
                __state.end()
            }
            Inputs::ReadDb { data } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"read_db")?;
                __state.serialize_field("data", data)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["info", "eval", "eval_simple", "b_box", "trim", "inv_guess", "global", "local", "preds", "curve_in", "copy", "equal", "read_db"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "info" => {
                const __FIELDS: &[&str] = &["bend", "types"];
                let mut bend = None;
                let mut types = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Info", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "types" => ::serde::de::set(&mut types, "types", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Info {
                    bend: ::serde::de::required(bend, "bend")?,
                    types: ::serde::de::required(types, "types")?,
                })
            }
            "eval" => {
                const __FIELDS: &[&str] = &["bend", "p", "n", "comp"];
                let mut bend = None;
                let mut p = None;
                let mut n = None;
                let mut comp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Eval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "comp" => ::serde::de::set(&mut comp, "comp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Eval {
                    bend: ::serde::de::required(bend, "bend")?,
                    p: ::serde::de::required(p, "p")?,
                    n: ::serde::de::required(n, "n")?,
                    comp: ::serde::de::required(comp, "comp")?,
                })
            }
            "eval_simple" => {
                const __FIELDS: &[&str] = &["bend", "p", "n"];
                let mut bend = None;
                let mut p = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::EvalSimple", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::EvalSimple {
                    bend: ::serde::de::required(bend, "bend")?,
                    p: ::serde::de::required(p, "p")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "b_box" => {
                const __FIELDS: &[&str] = &["bend", "a", "b", "want_box", "want_pseudo"];
                let mut bend = None;
                let mut a = None;
                let mut b = None;
                let mut want_box = None;
                let mut want_pseudo = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::BBox", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "want_box" => ::serde::de::set(&mut want_box, "want_box", __value)?,
                        "want_pseudo" => ::serde::de::set(&mut want_pseudo, "want_pseudo", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::BBox {
                    bend: ::serde::de::required(bend, "bend")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    want_box: ::serde::de::required(want_box, "want_box")?,
                    want_pseudo: ::serde::de::required(want_pseudo, "want_pseudo")?,
                })
            }
            "trim" => {
                const __FIELDS: &[&str] = &["bend", "a", "b"];
                let mut bend = None;
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Trim", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Trim {
                    bend: ::serde::de::required(bend, "bend")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "inv_guess" => {
                const __FIELDS: &[&str] = &["bend", "p"];
                let mut bend = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::InvGuess", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::InvGuess {
                    bend: ::serde::de::required(bend, "bend")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "global" => {
                const __FIELDS: &[&str] = &["bend", "p", "dom"];
                let mut bend = None;
                let mut p = None;
                let mut dom = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Global", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Global {
                    bend: ::serde::de::required(bend, "bend")?,
                    p: ::serde::de::required(p, "p")?,
                    dom: dom.unwrap_or_default(),
                })
            }
            "local" => {
                const __FIELDS: &[&str] = &["bend", "p", "g", "dom"];
                let mut bend = None;
                let mut p = None;
                let mut g = None;
                let mut dom = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Local", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "g" => ::serde::de::set(&mut g, "g", __value)?,
                        "dom" => ::serde::de::set(&mut dom, "dom", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Local {
                    bend: ::serde::de::required(bend, "bend")?,
                    p: ::serde::de::required(p, "p")?,
                    g: ::serde::de::required(g, "g")?,
                    dom: dom.unwrap_or_default(),
                })
            }
            "preds" => {
                const __FIELDS: &[&str] = &["bend", "p", "a", "b"];
                let mut bend = None;
                let mut p = None;
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Preds", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Preds {
                    bend: ::serde::de::required(bend, "bend")?,
                    p: ::serde::de::required(p, "p")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "curve_in" => {
                const __FIELDS: &[&str] = &["bend", "a", "b"];
                let mut bend = None;
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CurveIn", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CurveIn {
                    bend: ::serde::de::required(bend, "bend")?,
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "copy" => {
                const __FIELDS: &[&str] = &["bend", "simple"];
                let mut bend = None;
                let mut simple = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Copy", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "simple" => ::serde::de::set(&mut simple, "simple", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Copy {
                    bend: ::serde::de::required(bend, "bend")?,
                    simple: ::serde::de::required(simple, "simple")?,
                })
            }
            "equal" => {
                const __FIELDS: &[&str] = &["bend", "other", "self_cmp"];
                let mut bend = None;
                let mut other = None;
                let mut self_cmp = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Equal", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        "self_cmp" => ::serde::de::set(&mut self_cmp, "self_cmp", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Equal {
                    bend: ::serde::de::required(bend, "bend")?,
                    other: ::serde::de::required(other, "other")?,
                    self_cmp: ::serde::de::required(self_cmp, "self_cmp")?,
                })
            }
            "read_db" => {
                const __FIELDS: &[&str] = &["data"];
                let mut data = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ReadDb", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "data" => ::serde::de::set(&mut data, "data", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ReadDb {
                    data: ::serde::de::required(data, "data")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

impl Inputs {
    /// The bend every op but `read_db` runs on.
    fn bend(&self) -> Option<&BendIn> {
        match self {
            Inputs::Info { bend, .. }
            | Inputs::Eval { bend, .. }
            | Inputs::EvalSimple { bend, .. }
            | Inputs::BBox { bend, .. }
            | Inputs::Trim { bend, .. }
            | Inputs::InvGuess { bend, .. }
            | Inputs::Global { bend, .. }
            | Inputs::Local { bend, .. }
            | Inputs::Preds { bend, .. }
            | Inputs::CurveIn { bend, .. }
            | Inputs::Copy { bend, .. }
            | Inputs::Equal { bend, .. } => Some(bend),
            Inputs::ReadDb { .. } => None,
        }
    }
}

// ---- records ------------------------------------------------------------------------

fn fl(b: bool) -> f64 {
    if b {
        1.0
    } else {
        0.0
    }
}

fn to_output(flat: &[f64]) -> Output {
    let status = flat.first().copied().unwrap_or(f64::NAN);
    let rest = flat.get(1..).unwrap_or(&[]).to_vec();
    Output::new()
        .ints("status", vec![status as i64])
        .values("out", rest)
}

// ---- Rust side ----------------------------------------------------------------------

fn transform_of(t: [[f64; 3]; 4]) -> Transform {
    let [o, x, y, z] = t;
    Transform::new(v3(o), v3(x), v3(y), Some(v3(z)))
}

fn build(u: &BendIn) -> Result<Volume, SolidError> {
    let mut vol = match &u.ctor {
        Some(c) => BendVolume::create(v3(c.c), v3(c.axis), v3(c.mid), c.neutral, c.tol),
        None => Volume::new(VolumeKind::Bend(BendVolume::new())),
    };
    if let Some(n) = u.next {
        vol.add_next_map(Volume::new(VolumeKind::Transform(transform_of(n))), 2)?;
    }
    Ok(vol)
}

fn bend_of(vol: &Volume) -> Result<&BendVolume, HarnessError> {
    match vol.kind() {
        VolumeKind::Bend(u) => Ok(u),
        _ => Err(harness("not a bend volume")),
    }
}

/// The volume's handle in solutions (`this`).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Me;

impl SolutionObject for Me {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Volume
    }
}

fn pv(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn put_mat(o: &mut Vec<f64>, t: &Transform) {
    for row in t.matrix() {
        o.extend(row);
    }
}

fn put_state(o: &mut Vec<f64>, v: &Volume) -> Result<(), HarnessError> {
    let u = bend_of(v)?;
    o.push(v.type_code() as f64);
    o.push(u.bend_neutral_dist());
    o.push(u.singularity_tol());
    for m in [v.orient_map(), v.inv_orient_map()] {
        match m {
            Some(m) => {
                o.push(1.0);
                put_mat(o, m);
            }
            None => o.push(0.0),
        }
    }
    match v.next_map() {
        Some(n) => {
            o.push(1.0);
            o.push(n.type_code() as f64);
        }
        None => o.push(0.0),
    }
    Ok(())
}

fn put_box(o: &mut Vec<f64>, b: &Extent3d) {
    o.extend([b.u_min(), b.v_min(), b.w_min(), b.u_max(), b.v_max(), b.w_max()]);
}

fn put_pseudo(o: &mut Vec<f64>, pb: &PseudoBox) {
    for b in pb.basis() {
        pv(o, *b);
    }
    for ivl in pb.intervals() {
        o.extend([ivl.min(), ivl.max()]);
    }
}

fn put_solution(o: &mut Vec<f64>, s: &Solution<Me>) {
    o.push(f64::from(s.solution_type.code()));
    o.push(s.num_variables as f64);
    o.push(s.start.solution_value);
    o.extend(s.start.parameters.iter().take(3));
    o.push(s.num_objects as f64);
    o.push(fl(s.objects.first().copied().flatten() == Some(Me)));
}

fn str_codes(o: &mut Vec<f64>, s: &str) {
    o.extend(s.chars().map(|c| f64::from(u32::from(c))));
    o.push(-1.0);
}

fn ext(d: &[[f64; 3]; 2]) -> Extent3d {
    let [a, b] = *d;
    Extent3d::from_bounds(a[0], a[1], a[2], b[0], b[1], b[2])
}

/// The `SmStatus` of a Rust error; `1007` for `InvalidInput`, `-1` for one upstream
/// cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        e if solidcore::error::upstream_status(e).is_some() => {
            f64::from(solidcore::error::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

/// Evaluates `r`: `Ok(v)`, or returns the deferral / status record.
macro_rules! tri {
    ($o:ident, $r:expr) => {
        match $r {
            Ok(v) => v,
            Err(e) => {
                if let Some(d) = Output::unported(&e) {
                    return Ok(d);
                }
                $o.push(status(&e));
                return Ok(to_output(&$o));
            }
        }
    };
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let mut o: Vec<f64> = Vec::new();
    let vol = match i.bend() {
        Some(u) => Some(tri!(o, build(u))),
        None => None,
    };
    let vol = vol.as_ref();
    let need = || vol.ok_or_else(|| harness("op needs a bend"));
    match i {
        Inputs::Info { types, .. } => {
            let v = need()?;
            let u = bend_of(v)?;
            o.push(0.0);
            put_state(&mut o, v)?;
            o.push(v.type_code() as f64);
            str_codes(&mut o, v.type_string());
            str_codes(&mut o, v.class_string());
            o.extend(types.iter().map(|&t| fl(v.is_kind_of(t))));
            pv(&mut o, v.bend_origin());
            pv(&mut o, v.bend_axis());
            pv(&mut o, v.bend_mid_dir());
            pv(&mut o, v.bend_binormal());
            let dom = tri!(o, v.natural_param_domain());
            let bounded = tri!(o, v.is_bounded_simple());
            put_box(&mut o, &dom);
            o.push(fl(bounded));
            o.push(u.legal_min_u());
        }
        Inputs::Eval { p, n, comp, .. } => {
            let opts = EvalOptions {
                with_compounding: *comp,
                ..EvalOptions::default()
            };
            let d = tri!(o, need()?.evaluate(v3(*p), *n, &opts));
            o.push(0.0);
            for x in d {
                pv(&mut o, x);
            }
        }
        Inputs::EvalSimple { p, n, .. } => {
            let d = tri!(
                o,
                need()?.evaluate_simple(v3(*p), *n, &EvalOptions::default())
            );
            o.push(0.0);
            for x in d {
                pv(&mut o, x);
            }
        }
        Inputs::BBox {
            a,
            b,
            want_box,
            want_pseudo,
            ..
        } => {
            let u = bend_of(need()?)?;
            let param_box = ext(&[*a, *b]);
            let mut proj = Extent3d::new();
            let mut pseudo = PseudoBox::new();
            u.evaluate_bounding_box_simple(
                &param_box,
                want_box.then_some(&mut proj),
                want_pseudo.then_some(&mut pseudo),
            );
            o.push(0.0);
            if *want_box {
                put_box(&mut o, &proj);
            }
            if *want_pseudo {
                put_pseudo(&mut o, &pseudo);
            }
        }
        Inputs::Trim { a, b, .. } => {
            let mut trim = Extent3d::new();
            match need()?.trim_param_bounding_box_simple(&ext(&[*a, *b]), &mut trim) {
                Ok(()) => o.push(0.0),
                Err(e) => {
                    if let Some(d) = Output::unported(&e) {
                        return Ok(d);
                    }
                    o.push(status(&e));
                }
            }
            put_box(&mut o, &trim);
        }
        Inputs::InvGuess { p, .. } => {
            let v = need()?;
            let (g, ok) = bend_of(v)?.inv_evaluate_guess_point_simple(v3(*p));
            // the dispatch reports the same status
            let st = match v.inv_evaluate_guess_point_simple(v3(*p)) {
                Ok(_) => 0.0,
                Err(e) => status(&e),
            };
            if ok != (st == 0.0) {
                return Err(harness("dispatch status disagrees with the bend"));
            }
            o.push(st);
            o.push(g.len() as f64);
            for x in g {
                pv(&mut o, x);
            }
        }
        Inputs::Global { p, .. } => {
            let u = bend_of(need()?)?;
            let mut sols = SolutionArray::new();
            let found = u.global_point_solve_simple(v3(*p), &mut sols, Me);
            o.push(0.0);
            o.push(fl(found));
            o.push(sols.len() as f64);
            for s in sols.as_slice() {
                put_solution(&mut o, s);
            }
        }
        Inputs::Local { p, g, .. } => {
            let u = bend_of(need()?)?;
            let mut sol = Solution::new();
            let found = u.local_point_solve_simple(v3(*p), v3(*g), &mut sol, Me);
            o.push(0.0);
            o.push(fl(found));
            put_solution(&mut o, &sol);
        }
        Inputs::Preds { p, a, b, .. } => {
            let v = need()?;
            let in_point = tri!(o, v.is_point_in_param_domain_simple(v3(*p)));
            let in_line = tri!(o, v.is_line_in_param_domain_simple(v3(*a), v3(*b)));
            let bounded = tri!(o, v.is_bounded_simple());
            o.push(0.0);
            o.extend([fl(in_point), fl(in_line), fl(bounded)]);
        }
        Inputs::CurveIn { a, b, .. } => {
            let line = Curve::from(Line::from_points(v3(*a), v3(*b), 3));
            let in_curve = tri!(o, need()?.is_curve_in_param_domain_simple(&Kernel::default(), &line));
            o.push(0.0);
            o.push(fl(in_curve));
        }
        Inputs::Copy { simple, .. } => {
            let c = tri!(o, need()?.copy(*simple));
            o.push(0.0);
            put_state(&mut o, &c)?;
        }
        Inputs::Equal {
            other, self_cmp, ..
        } => {
            let v = need()?;
            let other = tri!(o, build(other));
            let eq = if *self_cmp {
                tri!(o, v.approx_eq(v))
            } else {
                tri!(o, v.approx_eq(&other))
            };
            o.push(0.0);
            o.push(fl(eq));
        }
        Inputs::ReadDb { data } => {
            let mut db = DatabaseReader::new();
            db.open_for_read(data.clone().into_bytes(), FileType::Ascii);
            let v = tri!(o, BendVolume::read_from_db(&mut db, DB_VERSION));
            o.push(0.0);
            put_state(&mut o, &v)?;
        }
    }
    Ok(to_output(&o))
}

// ---- generation ---------------------------------------------------------------------

fn coord(rng: &mut Rng, r: f64) -> [f64; 3] {
    rng.point3(-r, r)
}

const AXES: [[f64; 3]; 6] = [
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
    [0.0, 0.0, -1.0],
];

fn gen_dir(rng: &mut Rng) -> [f64; 3] {
    match rng.below(10) {
        0 => [0.0; 3],
        1..=3 => rng.choose(&AXES).copied().unwrap_or([0.0, 0.0, 1.0]),
        _ => coord(rng, 3.0),
    }
}

fn gen_ctor(rng: &mut Rng) -> Ctor {
    let axis = gen_dir(rng);
    let mid = match rng.below(8) {
        // parallel / anti-parallel to the axis
        0 => axis.map(|c| c * rng.uniform(-2.0, 2.0)),
        // exactly perpendicular unit axes
        1 => {
            let a = rng.below(3) as usize;
            let mut m = [0.0; 3];
            if let Some(c) = m.get_mut((a + 1) % 3) {
                *c = 1.0;
            }
            m
        }
        _ => gen_dir(rng),
    };
    let neutral = match rng.below(10) {
        0 => 0.0,
        1 => rng.uniform(-1e-4, 1e-4),
        2 => rng.uniform(-1.0, -0.1),
        3 => rng.uniform(20.0, 200.0),
        4 => 1.0,
        5 => rng.uniform(1e3, 1e4),
        _ => rng.uniform(0.2, 5.0),
    };
    let tol = match rng.below(7) {
        0 => 0.0,
        1 => 1e-5,
        2 => -0.5,
        3 => rng.uniform(0.0, 0.5),
        4 => 1e-6,
        _ => 0.01,
    };
    Ctor {
        c: coord(rng, 5.0),
        axis,
        mid,
        neutral,
        tol,
    }
}

fn gen_bend(rng: &mut Rng) -> BendIn {
    let ctor = (!rng.chance(0.1)).then(|| gen_ctor(rng));
    let next = rng.chance(0.3).then(|| {
        [
            coord(rng, 5.0),
            coord(rng, 2.0),
            coord(rng, 2.0),
            coord(rng, 2.0),
        ]
    });
    BendIn { ctor, next }
}

/// The neutral distance the bend will have (`1` after repair, `0` by default), to
/// aim generated values at its period ends.
fn neutral_of(b: &BendIn) -> f64 {
    match &b.ctor {
        Some(c) => {
            let tol = if c.tol < 1e-5 { 1e-5 } else { c.tol };
            if c.neutral < tol {
                1.0
            } else {
                c.neutral
            }
        }
        None => 0.0,
    }
}

/// A parameter point: random, on or near the singular axis, at the singularity
/// tolerance, or on or near the period ends `v = +-pi d`.
fn gen_point(rng: &mut Rng, d: f64) -> [f64; 3] {
    let p = gen_point_unscaled(rng, d);
    scaled(rng, p)
}

/// `p` scaled by `1e4` or `1e-4` now and then (huge and tiny scales).
fn scaled(rng: &mut Rng, p: [f64; 3]) -> [f64; 3] {
    match rng.below(25) {
        0 => p.map(|c| c * 1e4),
        1 => p.map(|c| c * 1e-4),
        _ => p,
    }
}

fn gen_point_unscaled(rng: &mut Rng, d: f64) -> [f64; 3] {
    let pi = core::f64::consts::PI;
    let z = rng.uniform(-3.0, 3.0);
    match rng.below(12) {
        0 => [0.0; 3],
        1 => [0.0, 0.0, z],
        2 => [rng.uniform(-1e-2, 1e-2), rng.uniform(-1e-2, 1e-2), z],
        3 => [0.01, 0.0, z],
        4 => [rng.uniform(0.0, 0.02), rng.uniform(-3.0, 3.0), z],
        5 => [rng.uniform(0.1, 4.0), pi * d, z],
        6 => [rng.uniform(0.1, 4.0), -pi * d, z],
        7 => [
            rng.uniform(0.1, 4.0),
            pi * d * (1.0 + rng.uniform(-1e-9, 1e-9)),
            z,
        ],
        8 => [rng.uniform(0.1, 4.0), rng.uniform(-8.0, 8.0) * d, z],
        _ => coord(rng, 6.0),
    }
}

/// A projection-space point: random, near the axis, or on the seam `y = 0, x < 0`
/// (also with a signed zero).
fn gen_proj_point(rng: &mut Rng) -> [f64; 3] {
    let z = rng.uniform(-3.0, 3.0);
    let p = match rng.below(10) {
        0 => [0.0, 0.0, z],
        1 => [rng.uniform(-1e-2, 1e-2), rng.uniform(-1e-2, 1e-2), z],
        2 => [rng.uniform(-4.0, -0.1), 0.0, z],
        3 => [rng.uniform(-4.0, -0.1), -0.0, z],
        4 => [rng.uniform(-4.0, -0.1), rng.uniform(-1e-14, 1e-14), z],
        5 => [0.01, 0.0, z],
        _ => coord(rng, 6.0),
    };
    scaled(rng, p)
}

/// A parameter box: random, in the half space, spanning the angles `0`, `+-pi/2`,
/// `+-pi` (in units of `d`), reaching `u = SM_INFINITE_PARAMETER`, below the
/// singularity tolerance, beyond one period, or unbounded.
fn gen_box(rng: &mut Rng, d: f64) -> ([f64; 3], [f64; 3]) {
    let pi = core::f64::consts::PI;
    if rng.chance(0.05) {
        return ([-INF; 3], [INF; 3]);
    }
    let mut a = coord(rng, 4.0);
    let mut b = coord(rng, 4.0);
    for (x, y) in a.iter_mut().zip(b.iter_mut()) {
        if *x > *y && rng.chance(0.95) {
            core::mem::swap(x, y);
        }
    }
    let ang = |rng: &mut Rng| {
        let k = [-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5];
        let f = rng.choose(&k).copied().unwrap_or(0.0);
        (f * pi + rng.uniform(-0.3, 0.3)) * d
    };
    match rng.below(14) {
        // away from the axis, in the u > 0 half space
        0..=2 => {
            a[0] = rng.uniform(0.1, 2.0);
            b[0] = a[0] + rng.uniform(0.1, 3.0);
            let (lo, hi) = (ang(rng), ang(rng));
            a[1] = lo.min(hi);
            b[1] = lo.max(hi);
        }
        // reaching u = SM_INFINITE_PARAMETER
        3..=5 => {
            a[0] = rng.uniform(0.1, 2.0);
            b[0] = INF;
            let (lo, hi) = (ang(rng), ang(rng));
            a[1] = lo.min(hi);
            b[1] = lo.max(hi);
        }
        // below the singularity tolerance
        6 => {
            a[0] = rng.uniform(-2.0, -0.5);
            b[0] = rng.uniform(-0.4, 0.005);
        }
        // beyond or across one period
        7 => {
            a[1] = rng.uniform(1.0, 3.0) * pi * d;
            b[1] = a[1] + rng.uniform(0.0, 3.0) * d;
        }
        8 => {
            a[1] = rng.uniform(-3.0, -0.5) * pi * d;
            b[1] = rng.uniform(0.5, 3.0) * pi * d;
        }
        // exactly the period
        9 => {
            a[0] = rng.uniform(0.0, 1.0);
            b[0] = a[0] + 1.0;
            a[1] = -pi * d;
            b[1] = pi * d;
        }
        // a flat range
        10 => {
            let k = rng.below(3) as usize;
            if let (Some(x), Some(y)) = (a.get(k).copied(), b.get_mut(k)) {
                *y = x;
            }
        }
        // one unbounded direction
        11 => {
            let k = rng.below(3) as usize;
            if let (Some(x), Some(y)) = (a.get_mut(k), b.get_mut(k)) {
                *x = -INF;
                *y = INF;
            }
        }
        _ => {}
    }
    // huge and tiny scales (the unbounded markers stay)
    let factor = match rng.below(25) {
        0 => 1e4,
        1 => 1e-4,
        _ => 1.0,
    };
    for c in a.iter_mut().chain(b.iter_mut()) {
        if c.abs() != INF {
            *c *= factor;
        }
    }
    (a, b)
}

/// A parameter segment: random, both ends in the domain, one end beyond a period
/// end or below the tolerance, or degenerate.
fn gen_line(rng: &mut Rng, d: f64) -> ([f64; 3], [f64; 3]) {
    match rng.below(6) {
        0 => {
            let p = gen_point(rng, d);
            (p, p)
        }
        1 | 2 => (gen_point(rng, d), gen_point(rng, d)),
        _ => (coord(rng, 5.0), coord(rng, 5.0)),
    }
}

fn gen_n(rng: &mut Rng) -> usize {
    if rng.chance(0.05) {
        4 + rng.below(2) as usize
    } else {
        rng.below(4) as usize
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    let bend = gen_bend(rng);
    let d = neutral_of(&bend);
    let p = gen_point(rng, d);
    let dom = |rng: &mut Rng| {
        rng.chance(0.3).then(|| {
            let (a, b) = gen_box(rng, d);
            [a, b]
        })
    };
    match rng.below(24) {
        0 => Inputs::Info {
            bend,
            types: vec![22006, 22010, 22001, 22008, 22011, 1, 11001],
        },
        1..=4 => Inputs::Eval {
            bend,
            p,
            n: gen_n(rng),
            comp: rng.chance(0.8),
        },
        5..=7 => Inputs::EvalSimple {
            bend,
            p,
            n: gen_n(rng),
        },
        8..=11 => {
            let (a, b) = gen_box(rng, d);
            let want_box = rng.chance(0.8);
            Inputs::BBox {
                bend,
                a,
                b,
                want_box,
                want_pseudo: !want_box || rng.chance(0.5),
            }
        }
        12 | 13 => {
            let (a, b) = gen_box(rng, d);
            Inputs::Trim { bend, a, b }
        }
        14 | 15 => Inputs::InvGuess {
            bend,
            p: gen_proj_point(rng),
        },
        16 => Inputs::Global {
            bend,
            p: gen_proj_point(rng),
            dom: dom(rng),
        },
        17 => {
            let pp = gen_proj_point(rng);
            Inputs::Local {
                bend,
                p: pp,
                g: gen_point(rng, d),
                dom: dom(rng),
            }
        }
        18 | 19 => {
            let (a, b) = gen_line(rng, d);
            Inputs::Preds { bend, p, a, b }
        }
        20 => {
            let (a, b) = gen_line(rng, d);
            Inputs::CurveIn { bend, a, b }
        }
        21 => Inputs::Copy {
            bend,
            simple: rng.chance(0.5),
        },
        _ => {
            let other = if rng.chance(0.4) {
                bend.clone()
            } else if rng.chance(0.5) {
                // same frame, other neutral distance or tolerance
                let mut o = bend.clone();
                if let Some(c) = o.ctor.as_mut() {
                    if rng.chance(0.5) {
                        c.neutral += rng.uniform(-1.0, 1.0) * if rng.chance(0.3) { 1e-13 } else { 1.0 };
                    } else {
                        c.tol += rng.uniform(0.0, 0.1);
                    }
                }
                o
            } else {
                gen_bend(rng)
            };
            Inputs::Equal {
                bend,
                other,
                self_cmp: rng.chance(0.1),
            }
        }
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "surface.bend_volume"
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
