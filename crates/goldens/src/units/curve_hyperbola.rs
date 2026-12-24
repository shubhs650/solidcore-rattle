// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `curve.hyperbola`: hyperbolic arcs (`SmHyperbola`).
//!
//! Ported from upstream `source/SMLib/src/SmHyperbola.cpp`; checked against its golden.
//! Rust: `solidcore::curve::hyperbola`, reached through the [`Curve`] dispatch where
//! upstream calls a virtual.
//!
//! A case builds `this` with the constructor (which makes the NURB: `MakeNurb`) and runs
//! one `op` on it (`state`, `eval_step`, `step_inv`, `adjust`, `reverse`, `transform`,
//! `gps`, `eq`, `copy`), or reads a hyperbola from a database stream (`read_db`, of a
//! record written by [`record_bytes`]). The Rust side produces a flat record `r`: the
//! status (`0` = `SM_SUCCESS`, else the `SmStatus`; `-1` on the Rust side for an error
//! upstream cannot produce), the op's outputs, and the state of the curve (placement,
//! domain, axis lengths, the B-spline base's flags, control points as stored and knots).
//!
//! Deferred: `gps` (`SmCurve::GlobalPointSolve`, unit `curve.curve_p1`) and `step_inv`
//! with classification of a parameter inside the domain (`SmCurve::EvaluateSTEPPoint`,
//! unit `curve.curve_p5`). Every run has at least [`MIN_GENERATED`] generated cases.

use std::fmt::Write as _;

use serde_json::Value;

use solidcore::curve::curve::{Curve, CurveKind};
use solidcore::curve::hyperbola::Hyperbola;
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::global_solver::{SolutionRequested, SolverOperation};
use solidcore::geom::vector3d::Vec3;
use solidcore::topology::database_io::{DatabaseReader, FileType};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 2000;

/// Upstream `SM_ERR_INVALID_INPUT`.
const SM_ERR_INVALID_INPUT: f64 = 1007.0;

/// Types asked with `IsKindOf` by generated `state` cases: the curve types, the
/// object base types and some others.
const KIND_TYPES: [i64; 12] = [
    14024, 14033, 14001, 14010, 14020, 14021, 14022, 14023, 14034, 15001, 16016, 0,
];

/// `curve.hyperbola` runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -----------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
struct HypIn {
    center: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    domain: [f64; 2],
    a: f64,
    b: f64,
    dim: u64,
}

impl ::serde::Serialize for HypIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("HypIn", 7)?;
        __state.serialize_field("center", &self.center)?;
        __state.serialize_field("x", &self.x)?;
        __state.serialize_field("y", &self.y)?;
        __state.serialize_field("domain", &self.domain)?;
        __state.serialize_field("a", &self.a)?;
        __state.serialize_field("b", &self.b)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for HypIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["center", "x", "y", "domain", "a", "b", "dim"];
        let mut center = None;
        let mut x = None;
        let mut y = None;
        let mut domain = None;
        let mut a = None;
        let mut b = None;
        let mut dim = None;
        for __entry in ::serde::de::fields(__content, "struct HypIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "center" => ::serde::de::set(&mut center, "center", __value)?,
                "x" => ::serde::de::set(&mut x, "x", __value)?,
                "y" => ::serde::de::set(&mut y, "y", __value)?,
                "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                "a" => ::serde::de::set(&mut a, "a", __value)?,
                "b" => ::serde::de::set(&mut b, "b", __value)?,
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                _ => {}
            }
        }
        Ok(HypIn {
            center: ::serde::de::required(center, "center")?,
            x: ::serde::de::required(x, "x")?,
            y: ::serde::de::required(y, "y")?,
            domain: ::serde::de::required(domain, "domain")?,
            a: ::serde::de::required(a, "a")?,
            b: ::serde::de::required(b, "b")?,
            dim: dim.unwrap_or_else(three),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["center", "x", "y", "domain", "a", "b", "dim"]))
    }
}

fn three() -> u64 {
    3
}

#[derive(Debug, Clone)]
struct RecordIn {
    head: [f64; 13],
    n: i64,
    p: i16,
    rat: i16,
    dim: i16,
    kt: u64,
    form: u64,
    vals: Vec<f64>,
}

impl ::serde::Serialize for RecordIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("RecordIn", 8)?;
        __state.serialize_field("head", &self.head)?;
        __state.serialize_field("n", &self.n)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("rat", &self.rat)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("kt", &self.kt)?;
        __state.serialize_field("form", &self.form)?;
        __state.serialize_field("vals", &self.vals)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for RecordIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["head", "n", "p", "rat", "dim", "kt", "form", "vals"];
        let mut head = None;
        let mut n = None;
        let mut p = None;
        let mut rat = None;
        let mut dim = None;
        let mut kt = None;
        let mut form = None;
        let mut vals = None;
        for __entry in ::serde::de::fields(__content, "struct RecordIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "head" => ::serde::de::set(&mut head, "head", __value)?,
                "n" => ::serde::de::set(&mut n, "n", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "rat" => ::serde::de::set(&mut rat, "rat", __value)?,
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "kt" => ::serde::de::set(&mut kt, "kt", __value)?,
                "form" => ::serde::de::set(&mut form, "form", __value)?,
                "vals" => ::serde::de::set(&mut vals, "vals", __value)?,
                _ => {}
            }
        }
        Ok(RecordIn {
            head: ::serde::de::required(head, "head")?,
            n: ::serde::de::required(n, "n")?,
            p: ::serde::de::required(p, "p")?,
            rat: ::serde::de::required(rat, "rat")?,
            dim: ::serde::de::required(dim, "dim")?,
            kt: kt.unwrap_or_else(kt_default),
            form: form.unwrap_or_else(form_default),
            vals: ::serde::de::required(vals, "vals")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["head", "n", "p", "rat", "dim", "kt", "form", "vals"]))
    }
}

fn kt_default() -> u64 {
    1
}

fn form_default() -> u64 {
    4
}

#[derive(Debug, Clone)]
enum OpIn {
    State {
        types: Vec<i64>,
    },
    EvalStep {
        t: f64,
        nd: usize,
    },
    StepInv {
        p: [f64; 3],
        classify: bool,
    },
    Adjust {
        ivl: [f64; 2],
    },
    Reverse {
        ivl: [f64; 2],
    },
    Transform {
        o: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        scale: Option<[f64; 3]>,
    },
    Gps {
        ivl: [f64; 2],
        sop: i32,
        p: [f64; 3],
        tol: f64,
        target: Option<f64>,
        req: i32,
    },
    Eq {
        other: HypIn,
    },
    Copy,
    ReadDb {
        dim: u64,
        binary: bool,
        version: u64,
        record: RecordIn,
    },
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::State { types } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"state")?;
                __state.serialize_field("types", types)?;
                __state.end()
            }
            OpIn::EvalStep { t, nd } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"eval_step")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("nd", nd)?;
                __state.end()
            }
            OpIn::StepInv { p, classify } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"step_inv")?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("classify", classify)?;
                __state.end()
            }
            OpIn::Adjust { ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"adjust")?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            OpIn::Reverse { ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"reverse")?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            OpIn::Transform { o, x, y, scale } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4 + usize::from(!Option::is_none(scale)))?;
                __state.serialize_field("op", &"transform")?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                if !Option::is_none(scale) {
                    __state.serialize_field("scale", scale)?;
                }
                __state.end()
            }
            OpIn::Gps { ivl, sop, p, tol, target, req } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6 + usize::from(!Option::is_none(target)))?;
                __state.serialize_field("op", &"gps")?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("tol", tol)?;
                if !Option::is_none(target) {
                    __state.serialize_field("target", target)?;
                }
                __state.serialize_field("req", req)?;
                __state.end()
            }
            OpIn::Eq { other } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"eq")?;
                __state.serialize_field("other", other)?;
                __state.end()
            }
            OpIn::Copy => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"copy")?;
                __state.end()
            }
            OpIn::ReadDb { dim, binary, version, record } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"read_db")?;
                __state.serialize_field("dim", dim)?;
                __state.serialize_field("binary", binary)?;
                __state.serialize_field("version", version)?;
                __state.serialize_field("record", record)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["state", "eval_step", "step_inv", "adjust", "reverse", "transform", "gps", "eq", "copy", "read_db"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "state" => {
                const __FIELDS: &[&str] = &["types"];
                let mut types = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::State", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "types" => ::serde::de::set(&mut types, "types", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::State {
                    types: types.unwrap_or_default(),
                })
            }
            "eval_step" => {
                const __FIELDS: &[&str] = &["t", "nd"];
                let mut t = None;
                let mut nd = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EvalStep", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "nd" => ::serde::de::set(&mut nd, "nd", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EvalStep {
                    t: ::serde::de::required(t, "t")?,
                    nd: ::serde::de::required(nd, "nd")?,
                })
            }
            "step_inv" => {
                const __FIELDS: &[&str] = &["p", "classify"];
                let mut p = None;
                let mut classify = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::StepInv", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "classify" => ::serde::de::set(&mut classify, "classify", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::StepInv {
                    p: ::serde::de::required(p, "p")?,
                    classify: classify.unwrap_or_default(),
                })
            }
            "adjust" => {
                const __FIELDS: &[&str] = &["ivl"];
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Adjust", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Adjust {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                })
            }
            "reverse" => {
                const __FIELDS: &[&str] = &["ivl"];
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Reverse", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Reverse {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                })
            }
            "transform" => {
                const __FIELDS: &[&str] = &["o", "x", "y", "scale"];
                let mut o = None;
                let mut x = None;
                let mut y = None;
                let mut scale = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Transform", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "o" => ::serde::de::set(&mut o, "o", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Transform {
                    o: ::serde::de::required(o, "o")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                    scale: scale.unwrap_or_default(),
                })
            }
            "gps" => {
                const __FIELDS: &[&str] = &["ivl", "sop", "p", "tol", "target", "req"];
                let mut ivl = None;
                let mut sop = None;
                let mut p = None;
                let mut tol = None;
                let mut target = None;
                let mut req = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Gps", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "target" => ::serde::de::set(&mut target, "target", __value)?,
                        "req" => ::serde::de::set(&mut req, "req", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Gps {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    sop: ::serde::de::required(sop, "sop")?,
                    p: ::serde::de::required(p, "p")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    target: target.unwrap_or_default(),
                    req: req.unwrap_or_else(req_all),
                })
            }
            "eq" => {
                const __FIELDS: &[&str] = &["other"];
                let mut other = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Eq", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Eq {
                    other: ::serde::de::required(other, "other")?,
                })
            }
            "copy" => Ok(OpIn::Copy),
            "read_db" => {
                const __FIELDS: &[&str] = &["dim", "binary", "version", "record"];
                let mut dim = None;
                let mut binary = None;
                let mut version = None;
                let mut record = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::ReadDb", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                        "binary" => ::serde::de::set(&mut binary, "binary", __value)?,
                        "version" => ::serde::de::set(&mut version, "version", __value)?,
                        "record" => ::serde::de::set(&mut record, "record", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::ReadDb {
                    dim: ::serde::de::required(dim, "dim")?,
                    binary: ::serde::de::required(binary, "binary")?,
                    version: ::serde::de::required(version, "version")?,
                    record: ::serde::de::required(record, "record")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn req_all() -> i32 {
    1
}

/// The largest magnitude of a record value.
const MAX_COORD: f64 = 1e6;
/// The largest control point index of a database record.
const MAX_DB_INDEX: i64 = 64;

/// Whether a database record keeps the input contract ported from the reference's wrapper:
/// finite values within range, `1 ≤ p ≤ n ≤ MAX_DB_INDEX`, flags in range, the exact number
/// of values and positive weights.
fn record_ok(r: &RecordIn) -> bool {
    let fin = |x: f64| x.is_finite() && x.abs() <= MAX_COORD;
    let head = r.head.iter().all(|&x| fin(x))
        && (1..=MAX_DB_INDEX).contains(&r.n)
        && r.p >= 1
        && i64::from(r.p) <= r.n
        && (0..=1).contains(&r.rat)
        && (2..=3).contains(&r.dim)
        && r.kt <= 4
        && r.form <= 6;
    if !head {
        return false;
    }
    let per = 2 + usize::from(r.dim != 2) + usize::from(r.rat != 0);
    let (Ok(n_pts), Ok(n_knots)) = (
        usize::try_from(r.n + 1),
        usize::try_from(r.n + i64::from(r.p) + 2),
    ) else {
        return false;
    };
    r.vals.len() == n_pts * per + n_knots
        && r.vals.iter().all(|&x| fin(x))
        && (r.rat == 0
            || r.vals
                .chunks(per)
                .take(n_pts)
                .all(|c| c.last().is_some_and(|&w| w > 0.0)))
}

/// Whether a case keeps the input contract of the C++ reference wrapper: a record as
/// [`record_ok`] takes it for `read_db`, a hyperbola for every other op.
fn keeps_contract(i: &Inputs) -> bool {
    match &i.op {
        OpIn::ReadDb { record, .. } => record_ok(record),
        _ => i.this.is_some(),
    }
}

/// The stream bytes of `r` as `SmHyperbola::WriteToDB` writes them (ASCII: one group per
/// line with upstream's labels, values as `{:.17e}`; binary: native-endian doubles,
/// `long` / `short` header fields). The fields are written as they are, so a record
/// with inconsistent sizes reaches the reader as hostile input.
fn record_bytes(binary: bool, version: u64, r: &RecordIn) -> Vec<u8> {
    let per = 2 + usize::from(r.dim != 2) + usize::from(r.rat != 0);
    let n_pts = usize::try_from(r.n.saturating_add(1)).unwrap_or(0);
    let (pts, knots) = r.vals.split_at(n_pts.saturating_mul(per).min(r.vals.len()));
    if binary {
        let mut b = Vec::new();
        for x in &r.head {
            b.extend_from_slice(&x.to_ne_bytes());
        }
        b.extend_from_slice(&r.n.to_ne_bytes());
        b.extend_from_slice(&r.p.to_ne_bytes());
        b.extend_from_slice(&r.rat.to_ne_bytes());
        b.extend_from_slice(&r.dim.to_ne_bytes());
        if version > 32 {
            b.extend_from_slice(&r.kt.to_ne_bytes());
            b.extend_from_slice(&r.form.to_ne_bytes());
        }
        for x in &r.vals {
            b.extend_from_slice(&x.to_ne_bytes());
        }
        b
    } else {
        let f = |x: f64| format!("{x:.17e}");
        let [ox, oy, oz, xx, xy, xz, yx, yy, yz, d0, d1, a, b] = r.head;
        let mut t = String::new();
        let _ = writeln!(t, "{} {} {} SmHyperbola Axis Origin ", f(ox), f(oy), f(oz));
        let _ = writeln!(t, "{} {} {} SmHyperbola X Axis", f(xx), f(xy), f(xz));
        let _ = writeln!(t, "{} {} {} SmHyperbola Y Axis", f(yx), f(yy), f(yz));
        let _ = writeln!(
            t,
            "{} {} SmHyperbola anular arc domain in degrees ",
            f(d0),
            f(d1)
        );
        let _ = writeln!(t, "{} SmHyperbola Length of semi axis           ", f(a));
        let _ = writeln!(t, "{} SmHyperbola Length of semi imaginary axis ", f(b));
        let _ = write!(t, "{}\n{}\n{}\n{}\n", r.n, r.p, r.rat, r.dim);
        if version > 32 {
            let _ = write!(t, "{}\n{}\n", r.kt, r.form);
        }
        for c in pts.chunks(per) {
            let s: Vec<String> = c.iter().map(|&x| f(x)).collect();
            t.push_str(&s.join(" "));
            t.push('\n');
        }
        for &x in knots {
            t.push_str(&f(x));
            t.push('\n');
        }
        t.into_bytes()
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    this: Option<HypIn>,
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

// ---- Rust side --------------------------------------------------------------------

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn flag(b: bool) -> f64 {
    f64::from(u8::from(b))
}

fn pv(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn status_code(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => SM_ERR_INVALID_INPUT,
        err if solidcore::error::upstream_status(err).is_some() => f64::from(solidcore::error::upstream_status(err).unwrap_or(-1)),
        _ => -1.0,
    }
}

fn build(h: &HypIn) -> Hyperbola {
    Hyperbola::new(
        v3(h.center),
        v3(h.x),
        v3(h.y),
        Extent1d::from_min_max(h.domain[0], h.domain[1]),
        h.a,
        h.b,
        h.dim,
    )
}

fn hyp_of(c: &Curve) -> Result<&Hyperbola, HarnessError> {
    match c.kind() {
        CurveKind::Hyperbola(h) => Ok(h),
        _ => Err(harness("curve is not a hyperbola")),
    }
}

fn state(o: &mut Vec<f64>, h: &Hyperbola) {
    let pos = h.position();
    pv(o, pos.origin());
    pv(o, pos.x_axis());
    pv(o, pos.y_axis());
    let d = h.step_interval();
    o.extend([d.min(), d.max(), h.semi_axis(), h.semi_image_axis()]);
    let b = h.base();
    o.extend([
        b.dim() as f64,
        flag(b.is_out_of_bounds_enabled()),
        flag(b.is_nurb_borrowed()),
        b.knot_type() as i64 as f64,
        b.form() as i64 as f64,
    ]);
    match b.gw_nurb() {
        None => o.push(0.0),
        Some(cur) => {
            o.extend([1.0, cur.n() as f64, cur.degree() as f64, cur.m() as f64]);
            for p in cur.cpts() {
                o.extend([p.x, p.y, p.z, p.w]);
            }
            o.extend_from_slice(cur.knots());
        }
    }
}

fn chars(o: &mut Vec<f64>, s: &str) {
    o.extend(s.bytes().map(f64::from));
    o.push(-1.0);
}

/// `Ok(v)`, or the solid error out of the enclosing member op.
macro_rules! solid {
    ($e:expr) => {
        match $e {
            Ok(v) => v,
            Err(e) => return Ok(Err(e)),
        }
    };
}

/// The outputs of a member op after the status, or the op's error.
fn member(
    k: &solidcore::kernel::Kernel,
    curve: &mut Curve,
    op: &OpIn,
) -> Result<solidcore::Result<Vec<f64>>, HarnessError> {
    let mut o = Vec::new();
    match op {
        OpIn::State { types } => {
            let h = hyp_of(curve)?;
            o.extend([
                flag(curve.is_bounded()),
                flag(curve.is_analytic()),
                flag(h.is_arc()),
            ]);
            let md = h.max_analytic_domain();
            let sd = h.step_interval();
            o.extend([
                md.min(),
                md.max(),
                sd.min(),
                sd.max(),
                curve.type_code() as f64,
            ]);
            chars(&mut o, curve.type_string());
            chars(&mut o, curve.class_string());
            for &t in types {
                o.push(flag(curve.is_kind_of(t)));
            }
        }
        OpIn::EvalStep { t, nd } => {
            for x in solid!(hyp_of(curve)?.evaluate_step(*t, *nd)) {
                pv(&mut o, x);
            }
        }
        OpIn::StepInv { p, classify } => {
            let (t, loc) = solid!(hyp_of(curve)?.step_inversion(v3(*p), *classify));
            o.push(t);
            if let Some(l) = loc {
                o.push(l as i64 as f64);
            }
        }
        OpIn::Adjust { ivl } => {
            let CurveKind::Hyperbola(h) = curve.kind_mut() else {
                return Err(harness("not a hyperbola"));
            };
            solid!(h.adjust_step_interval(&Extent1d::from_min_max(ivl[0], ivl[1]), None));
        }
        OpIn::Reverse { ivl } => {
            let r = solid!(curve.reverse_parameterization(
                &solidcore::kernel::Kernel::default(),
                &Extent1d::from_min_max(ivl[0], ivl[1])
            ));
            o.extend([r.min(), r.max()]);
        }
        OpIn::Transform { o: po, x, y, scale } => {
            let mv = Axis2Placement::new(v3(*po), v3(*x), v3(*y));
            solid!(curve.transform(&solidcore::kernel::Kernel::default(), &mv, scale.map(v3)));
        }
        OpIn::Gps {
            ivl,
            sop,
            p,
            tol,
            target,
            req,
        } => {
            let sop = SolverOperation::from_code(*sop).ok_or_else(|| harness("bad sop"))?;
            let req = SolutionRequested::from_code(*req).ok_or_else(|| harness("bad req"))?;
            let CurveKind::Hyperbola(h) = curve.kind_mut() else {
                return Err(harness("not a hyperbola"));
            };
            let k = solidcore::kernel::Kernel::default();
            let sols = solid!(h.global_point_solve_step(
                &k,
                &Extent1d::from_min_max(ivl[0], ivl[1]),
                sop,
                v3(*p),
                *tol,
                *target,
                req,
                None,
            ));
            o.push(sols.len() as f64);
            for s in &sols {
                o.push(s.start.parameters[0]);
            }
        }
        OpIn::Eq { other } => {
            let other = Curve::from(build(other));
            o.push(flag(solid!(curve.approx_eq(k, &other))));
        }
        OpIn::Copy => {
            let c = solid!(curve.copy(&solidcore::kernel::Kernel::default()));
            o.push(flag(solid!(curve.approx_eq(k, &c))));
            state(&mut o, hyp_of(&c)?);
        }
        OpIn::ReadDb { .. } => return Err(harness("read_db is not a member op")),
    }
    Ok(Ok(o))
}

/// The Rust record, or `Err(output)` for a deferred case.
fn rust_record(
    k: &solidcore::kernel::Kernel,
    i: &Inputs,
) -> Result<Result<Vec<f64>, Output>, HarnessError> {
    let mut o = Vec::new();

    if let OpIn::ReadDb {
        dim,
        binary,
        version,
        record,
    } = &i.op
    {
        let bytes = record_bytes(*binary, *version, record);
        let mut db = DatabaseReader::new();
        db.open_for_read(
            bytes,
            if *binary {
                FileType::Binary
            } else {
                FileType::Ascii
            },
        );
        match Curve::read_from_db(
            &solidcore::kernel::Kernel::default(),
            Hyperbola::TYPE,
            &mut db,
            *dim,
            *version,
        ) {
            Ok(c) => {
                o.extend([0.0, 1.0]);
                state(&mut o, hyp_of(&c)?);
            }
            Err(e) => match Output::unported(&e) {
                Some(d) => return Ok(Err(d)),
                None => o.push(status_code(&e)),
            },
        }
        return Ok(Ok(o));
    }

    let this = i
        .this
        .as_ref()
        .ok_or_else(|| harness("member op without this"))?;
    let mut curve = Curve::from(build(this));
    match member(k, &mut curve, &i.op)? {
        Ok(out) => {
            o.push(0.0);
            o.extend(out);
        }
        Err(e) => match Output::unported(&e) {
            Some(d) => return Ok(Err(d)),
            None => o.push(status_code(&e)),
        },
    }
    state(&mut o, hyp_of(&curve)?);
    Ok(Ok(o))
}

// ---- generation -------------------------------------------------------------------

fn r3(rng: &mut Rng, lo: f64, hi: f64) -> [f64; 3] {
    rng.point3(lo, hi)
}

fn gen_axis(rng: &mut Rng) -> [f64; 3] {
    match rng.below(20) {
        0 => [0.0, 0.0, 0.0],
        1 => [1.0, 0.0, 0.0],
        2 => [0.0, 0.0, 1.0],
        3 => [0.0, -1.0, 0.0],
        _ => r3(rng, -2.0, 2.0),
    }
}

fn gen_domain(rng: &mut Rng) -> [f64; 2] {
    match rng.below(12) {
        0 => {
            let a = rng.uniform(-5.0, 5.0);
            [a, a]
        }
        1 => {
            let a = rng.uniform(-3.0, 3.0);
            [a, a + rng.uniform(1e-9, 1e-5)]
        }
        2 => [rng.uniform(-8.0, -5.0), rng.uniform(5.0, 8.0)],
        3 => [-1.0, 1.0],
        4 => [0.0, rng.uniform(0.1, 4.0)],
        5 => [rng.uniform(-4.0, 0.0), 0.0],
        _ => [rng.uniform(-5.0, 5.0), rng.uniform(-5.0, 5.0)],
    }
}

fn gen_len(rng: &mut Rng) -> f64 {
    match rng.below(25) {
        0 => 0.0,
        1 => -rng.uniform(0.1, 3.0),
        2 => rng.uniform(1e-6, 1e-3),
        3 => rng.uniform(100.0, 1e4),
        _ => rng.uniform(0.05, 10.0),
    }
}

fn gen_hyp(rng: &mut Rng) -> HypIn {
    let (x, y) = if rng.chance(0.6) {
        // orthonormal frame from a random rotation
        let a = rng.uniform(0.0, std::f64::consts::TAU);
        let b = rng.uniform(-1.5, 1.5);
        let (sa, ca) = det::sin_cos(a);
        let (sb, cb) = det::sin_cos(b);
        let x = [ca * cb, sa * cb, sb];
        let z0 = [-sa, ca, 0.0];
        (x, z0)
    } else {
        (gen_axis(rng), gen_axis(rng))
    };
    HypIn {
        center: if rng.chance(0.2) {
            [0.0; 3]
        } else {
            r3(rng, -20.0, 20.0)
        },
        x,
        y,
        domain: gen_domain(rng),
        a: gen_len(rng),
        b: gen_len(rng),
        dim: if rng.chance(0.2) { 2 } else { 3 },
    }
}

/// A point on the analytic curve of `h` at `s` (no clamping), computed like upstream.
fn curve_point(h: &HypIn, s: f64) -> [f64; 3] {
    let hy = build(h);
    let pos = hy.position();
    let p = pos.origin() + (h.a * det::cosh(s)) * pos.x_axis() + (h.b * det::sinh(s)) * pos.y_axis();
    [p.x, p.y, p.z]
}

fn gen_record(rng: &mut Rng, h: &HypIn) -> RecordIn {
    let mut head = [0.0; 13];
    head[..3].copy_from_slice(&h.center);
    head[3..6].copy_from_slice(&h.x);
    head[6..9].copy_from_slice(&h.y);
    head[9] = h.domain[0];
    head[10] = h.domain[1];
    head[11] = h.a;
    head[12] = h.b;
    if rng.chance(0.5) {
        // the hyperbola's own NURB as WriteToDB would write it
        if let Some(cur) = build(h).base().gw_nurb() {
            let rat = i16::from(cur.cpts().iter().any(|c| c.w != -f64::MAX));
            let three_d = cur.cpts().iter().all(|c| c.z != f64::MAX);
            let mut vals = Vec::new();
            for c in cur.cpts() {
                vals.extend([c.x, c.y]);
                if three_d {
                    vals.push(c.z);
                }
                if rat != 0 {
                    vals.push(c.w);
                }
            }
            vals.extend_from_slice(cur.knots());
            return RecordIn {
                head,
                n: cur.n() as i64,
                p: cur.degree() as i16,
                rat,
                dim: if three_d { 3 } else { 2 },
                kt: 1,
                form: 4,
                vals,
            };
        }
    }
    let n = 1 + rng.below(5) as i64;
    let p = 1 + rng.below(n as u64) as i16;
    let rat = i16::from(rng.chance(0.5));
    let dim: i16 = if rng.chance(0.3) { 2 } else { 3 };
    let per = 2 + usize::from(dim != 2) + usize::from(rat != 0);
    let mut vals = Vec::new();
    for _ in 0..=n {
        for k in 0..per {
            if rat != 0 && k == per - 1 {
                vals.push(rng.uniform(0.2, 3.0));
            } else {
                vals.push(rng.uniform(-10.0, 10.0));
            }
        }
    }
    let nk = (n + i64::from(p) + 2) as usize;
    let mut knots: Vec<f64> = (0..nk).map(|_| rng.uniform(-2.0, 2.0)).collect();
    knots.sort_by(f64::total_cmp);
    vals.extend(knots);
    RecordIn {
        head,
        n,
        p,
        rat,
        dim,
        kt: rng.below(5),
        form: rng.below(7),
        vals,
    }
}

fn gen_ivl(rng: &mut Rng, h: &HypIn) -> [f64; 2] {
    match rng.below(6) {
        0 => h.domain,
        1 => [h.domain[0] + 1e-12, h.domain[1] - 1e-12],
        2 => [h.domain[1], h.domain[0]],
        _ => gen_domain(rng),
    }
}

fn gen_inputs(rng: &mut Rng) -> Inputs {
    let h = gen_hyp(rng);
    let op = match rng.below(20) {
        0 | 1 => OpIn::State {
            types: KIND_TYPES.to_vec(),
        },
        2..=5 => OpIn::EvalStep {
            t: if rng.chance(0.8) {
                rng.uniform(-6.0, 6.0)
            } else {
                *rng.choose(&h.domain).unwrap_or(&0.0)
            },
            nd: if rng.chance(0.9) {
                rng.below(4) as usize
            } else {
                4 + rng.below(3) as usize
            },
        },
        6..=8 => {
            let p = if rng.chance(0.6) {
                curve_point(&h, rng.uniform(-6.0, 6.0))
            } else {
                r3(rng, -30.0, 30.0)
            };
            OpIn::StepInv {
                p,
                classify: rng.chance(0.4),
            }
        }
        9 | 10 => OpIn::Adjust {
            ivl: gen_ivl(rng, &h),
        },
        11 | 12 => OpIn::Reverse {
            ivl: if rng.chance(0.5) {
                h.domain
            } else {
                gen_domain(rng)
            },
        },
        13 | 14 => {
            let identity = rng.chance(0.15);
            let s = rng.uniform(0.2, 4.0);
            OpIn::Transform {
                o: if identity {
                    [0.0; 3]
                } else {
                    r3(rng, -10.0, 10.0)
                },
                x: if identity {
                    [1.0, 0.0, 0.0]
                } else {
                    gen_axis(rng)
                },
                y: if identity {
                    [0.0, 1.0, 0.0]
                } else {
                    gen_axis(rng)
                },
                scale: match rng.below(5) {
                    0 => None,
                    1 => Some([1.0, 1.0, 1.0]),
                    2 => Some([s, s * 1.5, s]),
                    3 => Some([s, s * (1.0 + 1e-13), s]),
                    _ => Some([s, s, s]),
                },
            }
        }
        15 => OpIn::Gps {
            ivl: gen_ivl(rng, &h),
            sop: *rng.choose(&[0, 3, 4, 5]).unwrap_or(&3),
            p: r3(rng, -10.0, 10.0),
            tol: 1e-6,
            target: None,
            req: 1,
        },
        16 | 17 => {
            let mut other = h;
            match rng.below(6) {
                0 => {}
                1 => other.a += rng.uniform(-1e-9, 1e-9),
                2 => other.b += 1e-3,
                3 => other.domain[1] += 1e-11,
                4 => other.center[0] += 1e-4,
                _ => other = gen_hyp(rng),
            }
            OpIn::Eq { other }
        }
        18 => OpIn::Copy,
        _ => OpIn::ReadDb {
            dim: if rng.chance(0.25) { 2 } else { 3 },
            binary: rng.chance(0.5),
            version: if rng.chance(0.8) { 33 } else { 32 },
            record: gen_record(rng, &h),
        },
    };
    let this = match op {
        OpIn::ReadDb { .. } => None,
        _ => Some(h),
    };
    Inputs { this, op }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "curve.hyperbola"
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        default_cases(self, &ctx)
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        let k = &solidcore::Kernel::default();
        let i: Inputs = case.parse()?;
        Ok(match rust_record(k, &i)? {
            Ok(r) => Output::new().values("r", r),
            Err(deferred) => deferred,
        })
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        let i = (0..64).map(|_| gen_inputs(rng)).find(keeps_contract)?;
        serde_json::to_value(i).ok()
    }
}
