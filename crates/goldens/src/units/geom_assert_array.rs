// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `geom.assert_array`: assert reports, their label tables and the
//! duplicate-free report array.
//!
//! Ported from upstream `SmAssertReport`, `SmAssertArray`, `SM_GetAssertLabelList`
//! (`source/SMLib/src/SmAssertArray.cpp`); checked against its golden.
//! Rust: `solidcore::geom::assert_array`.
//!
//! Two operations:
//! * `report`: construct one report (label lookup, optional message, tolerance
//!   conversion), optionally `SetValue` / `SetOwnerParam`, and compare every field.
//!   Strings are compared byte for byte as integer arrays (`[-1]` = `NULL`); `list_len`
//!   compares the label list length (C++: symbol size of the compiled array).
//! * `sequence`: `AddUniqueDeleteDuplicate` / `SetLastAdd` / `Contains` on one array,
//!   comparing every return value, `GetLastAdd` after each step, and the final array.
//!
//! Object pointers are integer keys (`0` = `NULL`). Every run uses at least
//! [`MIN_GENERATED`] generated inputs (more with `--seeds`); the generated inputs
//! also walk every entry of every label table.

use std::borrow::Cow;

use serde_json::Value;

use solidcore::geom::assert_array::{
    assert_label_list, labels, AssertArray, AssertReport, ObjectKey, ReportSpec,
};
use solidcore::geom::tol::{tol3d, USE_DEFAULT};
use solidcore::geom::vector2d::Point2;
use solidcore::math::UNDEF_DOUBLE;
use solidcore::SolidError;

use crate::case::{CaseContext, CaseSource};
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 3000;

/// `geom.assert_array` runner.
pub struct Runner;

/// Owner / other type strings selectable by index (`_T("NULL")` is what the
/// `SM_ASSERT_*` macros pass for a missing other object).
const TYPE_STRINGS: [&str; 6] = ["SmCircle", "SmBrep", "NULL", "", "SmFace", "Sm Edge use"];

/// Inputs of one report constructor call.
#[derive(Debug, Clone, Default)]
struct SpecIn {
    reporter: i64,
    test_index: u64,
    test_class: i64,
    owner: i64,
    owner_type: i64,
    other: i64,
    other_type: i64,
    list_index: u64,
    tol: f64,
    value: f64,
    /// Index into [`TYPE_STRINGS`]; `None` = NULL.
    owner_ts: Option<usize>,
    /// Index into [`TYPE_STRINGS`]; `None` = NULL.
    other_ts: Option<usize>,
    /// `pOptMessage`; `None` = NULL.
    message: Option<String>,
}

impl ::serde::Serialize for SpecIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SpecIn", 13)?;
        __state.serialize_field("reporter", &self.reporter)?;
        __state.serialize_field("test_index", &self.test_index)?;
        __state.serialize_field("test_class", &self.test_class)?;
        __state.serialize_field("owner", &self.owner)?;
        __state.serialize_field("owner_type", &self.owner_type)?;
        __state.serialize_field("other", &self.other)?;
        __state.serialize_field("other_type", &self.other_type)?;
        __state.serialize_field("list_index", &self.list_index)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("value", &self.value)?;
        __state.serialize_field("owner_ts", &self.owner_ts)?;
        __state.serialize_field("other_ts", &self.other_ts)?;
        __state.serialize_field("message", &self.message)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SpecIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["reporter", "test_index", "test_class", "owner", "owner_type", "other", "other_type", "list_index", "tol", "value", "owner_ts", "other_ts", "message"];
        let mut reporter = None;
        let mut test_index = None;
        let mut test_class = None;
        let mut owner = None;
        let mut owner_type = None;
        let mut other = None;
        let mut other_type = None;
        let mut list_index = None;
        let mut tol = None;
        let mut value = None;
        let mut owner_ts = None;
        let mut other_ts = None;
        let mut message = None;
        for __entry in ::serde::de::fields(__content, "struct SpecIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "reporter" => ::serde::de::set(&mut reporter, "reporter", __value)?,
                "test_index" => ::serde::de::set(&mut test_index, "test_index", __value)?,
                "test_class" => ::serde::de::set(&mut test_class, "test_class", __value)?,
                "owner" => ::serde::de::set(&mut owner, "owner", __value)?,
                "owner_type" => ::serde::de::set(&mut owner_type, "owner_type", __value)?,
                "other" => ::serde::de::set(&mut other, "other", __value)?,
                "other_type" => ::serde::de::set(&mut other_type, "other_type", __value)?,
                "list_index" => ::serde::de::set(&mut list_index, "list_index", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "value" => ::serde::de::set(&mut value, "value", __value)?,
                "owner_ts" => ::serde::de::set(&mut owner_ts, "owner_ts", __value)?,
                "other_ts" => ::serde::de::set(&mut other_ts, "other_ts", __value)?,
                "message" => ::serde::de::set(&mut message, "message", __value)?,
                _ => {}
            }
        }
        Ok(SpecIn {
            reporter: reporter.unwrap_or_default(),
            test_index: test_index.unwrap_or_default(),
            test_class: test_class.unwrap_or_default(),
            owner: owner.unwrap_or_default(),
            owner_type: owner_type.unwrap_or_default(),
            other: other.unwrap_or_default(),
            other_type: other_type.unwrap_or_default(),
            list_index: list_index.unwrap_or_default(),
            tol: tol.unwrap_or_else(undef),
            value: value.unwrap_or_else(undef),
            owner_ts: owner_ts.unwrap_or_default(),
            other_ts: other_ts.unwrap_or_default(),
            message: message.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["reporter", "test_index", "test_class", "owner", "owner_type", "other", "other_type", "list_index", "tol", "value", "owner_ts", "other_ts", "message"]))
    }
}

fn undef() -> f64 {
    UNDEF_DOUBLE
}

#[derive(Debug, Clone)]
enum SeqIn {
    Add(SpecIn),
    SetLastAdd(bool),
    Contains(SpecIn),
}

impl ::serde::Serialize for SeqIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SeqIn::Add(__field0) => __serializer.serialize_newtype_variant("SeqIn", 0, "add", __field0),
            SeqIn::SetLastAdd(__field0) => __serializer.serialize_newtype_variant("SeqIn", 1, "set_last_add", __field0),
            SeqIn::Contains(__field0) => __serializer.serialize_newtype_variant("SeqIn", 2, "contains", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SeqIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["add", "set_last_add", "contains"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "add" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(SeqIn::Add(::serde::Deserialize::from_content(__content)?))
            }
            "set_last_add" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(SeqIn::SetLastAdd(::serde::Deserialize::from_content(__content)?))
            }
            "contains" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(SeqIn::Contains(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    Report {
        spec: SpecIn,
        set_value: Option<f64>,
        owner_param: Option<[f64; 2]>,
    },
    Sequence {
        ops: Vec<SeqIn>,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::Report { spec, set_value, owner_param } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"report")?;
                __state.serialize_field("spec", spec)?;
                __state.serialize_field("set_value", set_value)?;
                __state.serialize_field("owner_param", owner_param)?;
                __state.end()
            }
            Inputs::Sequence { ops } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"sequence")?;
                __state.serialize_field("ops", ops)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["report", "sequence"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "report" => {
                const __FIELDS: &[&str] = &["spec", "set_value", "owner_param"];
                let mut spec = None;
                let mut set_value = None;
                let mut owner_param = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Report", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "spec" => ::serde::de::set(&mut spec, "spec", __value)?,
                        "set_value" => ::serde::de::set(&mut set_value, "set_value", __value)?,
                        "owner_param" => ::serde::de::set(&mut owner_param, "owner_param", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Report {
                    spec: ::serde::de::required(spec, "spec")?,
                    set_value: set_value.unwrap_or_default(),
                    owner_param: owner_param.unwrap_or_default(),
                })
            }
            "sequence" => {
                const __FIELDS: &[&str] = &["ops"];
                let mut ops = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Sequence", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ops" => ::serde::de::set(&mut ops, "ops", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Sequence {
                    ops: ::serde::de::required(ops, "ops")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn type_string(i: Option<usize>) -> Result<Option<&'static str>, HarnessError> {
    match i {
        None => Ok(None),
        Some(i) => TYPE_STRINGS
            .get(i)
            .copied()
            .map(Some)
            .ok_or_else(|| HarnessError::new(format!("type string index {i}"))),
    }
}

fn str_ints(s: Option<&[u8]>) -> Vec<i64> {
    match s {
        None => vec![-1],
        Some(b) => b.iter().map(|&c| i64::from(c)).collect(),
    }
}

fn key(k: i64) -> Option<ObjectKey> {
    (k != 0).then_some(ObjectKey(k as u64))
}

fn key_int(k: Option<ObjectKey>) -> i64 {
    k.map_or(0, |ObjectKey(k)| k as i64)
}

fn normalise(e: &SolidError) -> String {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => "invalid_input".into(),
        err if solidcore::error::upstream_status(err).is_some() => format!("status_{}", solidcore::error::upstream_status(err).unwrap_or(-1)),
        other => format!("rust_error: {other}"),
    }
}

// ---- C++ side -------------------------------------------------------------------

// ---- Rust side ------------------------------------------------------------------

fn rust_spec(s: &SpecIn) -> Result<ReportSpec, HarnessError> {
    Ok(ReportSpec {
        reporter: key(s.reporter),
        test_index: s.test_index,
        test_class: s.test_class,
        owner: key(s.owner),
        owner_type: s.owner_type,
        owner_type_string: type_string(s.owner_ts)?,
        other: key(s.other),
        other_type: s.other_type,
        other_type_string: type_string(s.other_ts)?,
        // the shim converts with SmTol3d(double)
        tol3d: tol3d(s.tol),
        value: s.value,
        list_index: s.list_index,
        message: s.message.clone().map(Cow::Owned),
    })
}

fn report_ints(r: &AssertReport) -> Vec<i64> {
    vec![
        i64::from(r.ok),
        key_int(r.reporter),
        r.reporting_type,
        r.list_index as i64,
        r.test_index as i64,
        i64::from(r.assert_type.code()),
        key_int(r.owner),
        r.owner_type,
        key_int(r.other),
        r.other_type,
    ]
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    match i {
        Inputs::Report {
            spec,
            set_value,
            owner_param,
        } => {
            let list_len = assert_label_list(spec.test_class, spec.list_index).len() as i64;
            let mut r = match AssertReport::new(rust_spec(spec)?) {
                Ok(r) => r,
                Err(e) => {
                    return Ok(Output::unported(&e).unwrap_or_else(|| Output::err(normalise(&e))))
                }
            };
            if let Some(v) = set_value {
                r.set_value(*v);
            }
            if let Some(p) = owner_param {
                r.set_owner_param(Point2::from_array(*p));
            }
            let d = vec![
                r.tol3d,
                r.value,
                r.owner_param.x,
                r.owner_param.y,
                r.other_param.x,
                r.other_param.y,
                r.dist3d,
            ];
            Ok(Output::new()
                .int("list_len", list_len)
                .ints("r", report_ints(&r))
                .values("d", d)
                .ints("name", str_ints(Some(r.name.as_bytes())))
                .ints("message", str_ints(r.message.as_deref().map(str::as_bytes)))
                .ints(
                    "message_for_file",
                    str_ints(r.message_for_file.map(str::as_bytes)),
                )
                .ints(
                    "owner_type_string",
                    str_ints(r.owner_type_string.map(str::as_bytes)),
                )
                .ints(
                    "other_type_string",
                    str_ints(r.other_type_string.map(str::as_bytes)),
                ))
        }
        Inputs::Sequence { ops } => {
            let mut arr = AssertArray::new();
            let mut results = Vec::with_capacity(ops.len());
            let mut last_add = Vec::with_capacity(ops.len());
            for op in ops {
                let res = match op {
                    SeqIn::Add(s) | SeqIn::Contains(s) => {
                        // the sequence shim passes NULL strings (so the type
                        // string indices are not looked up either)
                        let mut spec = rust_spec(&SpecIn {
                            owner_ts: None,
                            other_ts: None,
                            message: None,
                            ..s.clone()
                        })?;
                        spec.owner_type_string = None;
                        spec.other_type_string = None;
                        spec.message = None;
                        let r = match AssertReport::new(spec) {
                            Ok(r) => r,
                            Err(e) => {
                                return Ok(Output::unported(&e)
                                    .unwrap_or_else(|| Output::err(normalise(&e))))
                            }
                        };
                        if matches!(op, SeqIn::Add(_)) {
                            arr.add_unique_delete_duplicate(r)
                        } else {
                            arr.contains(&r)
                        }
                    }
                    SeqIn::SetLastAdd(f) => {
                        arr.set_last_add(*f);
                        false
                    }
                };
                results.push(i64::from(res));
                last_add.push(i64::from(arr.last_add()));
            }
            let elems: Vec<i64> = arr.reports().iter().flat_map(report_ints).collect();
            Ok(Output::new()
                .int("n_results", results.len() as i64)
                .ints("results", results)
                .ints("last_add", last_add)
                .ints("elems", elems))
        }
    }
}

// ---- generation -----------------------------------------------------------------

/// A `(type code, list index)`: mostly a labelled one, sometimes an unknown type or
/// an out-of-range list index (both give the default list).
fn label_key(rng: &mut Rng) -> (i64, u64) {
    let r = rng.unit();
    if r < 0.85 {
        rng.choose(labels::LABELLED).copied().unwrap_or((0, 0))
    } else if r < 0.92 {
        let ty = match rng.below(5) {
            0 => 0,
            1 => -1,
            2 => 11001, // SmObject_TYPE (no table)
            3 => rng.range_i64(10_000, 30_000),
            _ => i64::MAX,
        };
        (ty, rng.below(3))
    } else {
        let ty = *rng
            .choose(&[
                labels::BREP_TYPE,
                labels::POLAR_CONVERSION_TYPE,
                labels::TRIMMING_TOOLS_TYPE,
                labels::CIRCLE_TYPE,
            ])
            .unwrap_or(&0);
        let li = match rng.below(3) {
            0 => rng.range_i64(0, 8) as u64,
            1 => u64::from(u32::MAX),
            _ => i64::MAX as u64,
        };
        (ty, li)
    }
}

fn object_key(rng: &mut Rng, pool: i64) -> i64 {
    match rng.below(8) {
        0 => 0,
        1 => i64::MAX,
        2 => -1,
        _ => rng.range_i64(1, pool),
    }
}

fn number(rng: &mut Rng) -> f64 {
    match rng.below(8) {
        0 => UNDEF_DOUBLE,
        1 => USE_DEFAULT,
        2 => 0.0,
        3 => -0.0,
        4 => rng.uniform(-1.0, 1.0) * det::powi(10f64, -(rng.range_i64(3, 15) as i32)),
        5 => f64::from(rng.range_i64(-5, 5) as i32),
        _ => rng.uniform(-100.0, 100.0),
    }
}

fn message(rng: &mut Rng) -> Option<String> {
    match rng.below(5) {
        0 => Some(String::new()),
        1 => Some(format!("custom message {}", rng.below(100))),
        _ => None,
    }
}

fn type_string_idx(rng: &mut Rng) -> Option<usize> {
    if rng.chance(0.3) {
        None
    } else {
        Some(rng.below(TYPE_STRINGS.len() as u64) as usize)
    }
}

fn gen_spec(rng: &mut Rng, pool: i64) -> SpecIn {
    let (test_class, list_index) = label_key(rng);
    let len = assert_label_list(test_class, list_index).len() as u64;
    let owner = object_key(rng, pool);
    SpecIn {
        reporter: if rng.chance(0.6) {
            owner
        } else {
            object_key(rng, pool)
        },
        test_index: rng.below(len.max(1)),
        test_class,
        owner,
        owner_type: *rng
            .choose(&[test_class, 0, labels::FACE_TYPE, -7])
            .unwrap_or(&0),
        other: if rng.chance(0.5) {
            0
        } else {
            object_key(rng, pool)
        },
        other_type: rng.range_i64(0, 20_000),
        list_index,
        tol: number(rng),
        value: number(rng),
        owner_ts: type_string_idx(rng),
        other_ts: type_string_idx(rng),
        message: message(rng),
    }
}

/// A spec equal (by `SmAssertReport::operator==`) to `s`, or differing in one field.
fn variant(rng: &mut Rng, s: &SpecIn, pool: i64) -> SpecIn {
    let mut v = s.clone();
    match rng.below(9) {
        // fields operator== ignores
        0 => v.reporter = object_key(rng, pool),
        1 => v.tol = number(rng),
        2 => v.value = number(rng),
        3 => v.owner_type = rng.range_i64(0, 20_000),
        // fields it compares
        4 => v.owner = object_key(rng, pool),
        5 => v.other = object_key(rng, pool),
        6 => {
            let len = assert_label_list(v.test_class, v.list_index).len() as u64;
            v.test_index = rng.below(len.max(1));
        }
        7 => {
            let (c, l) = label_key(rng);
            let len = assert_label_list(c, l).len() as u64;
            v.test_class = c;
            v.list_index = l;
            v.test_index = rng.below(len.max(1));
        }
        _ => {}
    }
    v
}

fn gen_sequence(rng: &mut Rng) -> Inputs {
    let pool = rng.range_i64(2, 6);
    let base: Vec<SpecIn> = (0..rng.range_i64(1, 4))
        .map(|_| gen_spec(rng, pool))
        .collect();
    let n = rng.range_i64(1, 24);
    let mut ops = Vec::new();
    for _ in 0..n {
        let b = rng.choose(&base).cloned().unwrap_or_default();
        let s = variant(rng, &b, pool);
        ops.push(match rng.below(10) {
            0 | 1 => SeqIn::SetLastAdd(rng.chance(0.5)),
            2 | 3 => SeqIn::Contains(s),
            _ => SeqIn::Add(s),
        });
    }
    Inputs::Sequence { ops }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    if rng.chance(0.35) {
        return gen_sequence(rng);
    }
    Inputs::Report {
        spec: gen_spec(rng, 1000),
        set_value: rng.chance(0.3).then(|| number(rng)),
        owner_param: rng
            .chance(0.3)
            .then(|| [rng.uniform(-10.0, 10.0), number(rng)]),
    }
}

/// One `report` case per entry of every label table, plus the default table.
fn table_cases() -> Vec<Case> {
    let mut keys: Vec<(i64, u64)> = labels::LABELLED.to_vec();
    keys.push((0, 0));
    let mut out = Vec::new();
    for (class, li) in keys {
        let len = assert_label_list(class, li).len() as u64;
        for ti in 0..len {
            let inputs = Inputs::Report {
                spec: SpecIn {
                    reporter: 1,
                    test_index: ti,
                    test_class: class,
                    list_index: li,
                    owner: 1,
                    owner_type: class,
                    other_ts: Some(2),
                    ..SpecIn::default()
                },
                set_value: None,
                owner_param: None,
            };
            if let Ok(v) = serde_json::to_value(inputs) {
                out.push(Case {
                    unit: "geom.assert_array".into(),
                    name: format!("table_{class}_{li}_{ti}"),
                    source: CaseSource::Inline,
                    inputs: v,
                });
            }
        }
    }
    out
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "geom.assert_array"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        serde_json::to_value(gen_case(rng)).ok()
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        let mut v = default_cases(self, &ctx)?;
        v.extend(table_cases());
        Ok(v)
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        rust(&case.parse()?)
    }
}
