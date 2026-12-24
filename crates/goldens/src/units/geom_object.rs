// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `geom.object`: the `SmObject` / `SmShape` type system and
//! `AssertValid`, `SmObject::Notify` through the context callbacks,
//! `SmTemporaryChangeValue<TYPE>` scripts and `SmShape` construction.
//!
//! Ported from upstream `SmObject.h`, `SmObject.cpp`, `SmShape.h`, `SmShape.cpp`;
//! checked against its golden. Rust: `solidcore::geom::object`.
//!
//! Case kinds (`inputs.kind`):
//! - `types`: `IsKindOf` of an object and of an (empty) shape for each code in `ts`,
//!   then both `GetType`s, `AssertValid` and both type strings (as byte codes).
//! - `notify`: a script of `Notify` calls on a pool of objects whose context is the
//!   shared context (with the step's callbacks installed) or null; output is every
//!   `Execute` the callbacks received.
//! - `tcv`: a script of nested `SmTemporaryChangeValue` guards on one variable of
//!   type double (`ty` 0), `SmBoolean` (1) or `ULONG` (2); output is the variable
//!   after every step and after each remaining guard is destroyed.
//! - `shape`: `SmShape` from a B-rep (none, the `SmApiCreateBox` solid, or an ASCII
//!   `.smb` file; the runner builds the box with the Rust kernel and reads the file with
//!   the Rust reader, renumbered into the
//!   fixture walk's order, `query_face_p1::own_model`, its face, edge and vertex lists
//!   the build's own) and a selection of the whole B-rep / faces / edges / vertices, by
//!   index into the fixture walk's lists (the Rust B-rep's arena order).
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::sync::{Arc, Mutex};

use serde_json::{json, Value};

use solidcore::geom::attribute::ObjectKey;
use solidcore::geom::context::{Context, NotifyCallback};
use solidcore::geom::object::{
    self as obj, BrepStore, NoBreps, NotifyOperation, ObjectRef, Shape, ShapeMember, TemporaryChangeValue,
};
use solidcore::geom::tree::Tree;
use solidcore::kernel::Kernel;
use solidcore::topology::Brep;
use solidcore::{BrepId, EdgeId, FaceId, SolidError, VertexId};

use super::query_face_p1::own_model;
use crate::case::CaseContext;
use crate::json::num;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Number of objects in a notify script's object pool.
const NUM_OBJECTS: i64 = 6;

/// Largest `SmNotifyOperation` value (`SM_NO_UNKNOWN`).
const MAX_NOTIFY_OP: i64 = 16;

/// `SmTemporaryChangeValue` script operation codes.
mod tcv_op {
    /// Push `SmTemporaryChangeValue(var, x)`.
    pub(super) const OPEN: i64 = 0;
    /// Push `SmTemporaryChangeValue()` then `Set(var, x)`.
    pub(super) const OPEN_SET: i64 = 1;
    /// Pop the innermost guard (destructor).
    pub(super) const CLOSE: i64 = 2;
    /// `Clear()` on the innermost guard.
    pub(super) const CLEAR: i64 = 3;
    /// `UseOrigValue()` on the innermost guard.
    pub(super) const USE_ORIG: i64 = 4;
    /// `UseTempValue()` on the innermost guard.
    pub(super) const USE_TEMP: i64 = 5;
    /// `SetNewValue(x)` on the innermost guard.
    pub(super) const SET_NEW: i64 = 6;
    /// `var = x`.
    pub(super) const WRITE: i64 = 7;
}

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 600;

/// `geom.object` runner.
pub struct Runner;

#[derive(Debug, Clone, Copy)]
struct NotifyIn {
    has_context: bool,
    user: bool,
    sys: bool,
    op: i64,
    caller: i64,
    data: [i64; 3],
}

impl ::serde::Serialize for NotifyIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("NotifyIn", 6)?;
        __state.serialize_field("has_context", &self.has_context)?;
        __state.serialize_field("user", &self.user)?;
        __state.serialize_field("sys", &self.sys)?;
        __state.serialize_field("op", &self.op)?;
        __state.serialize_field("caller", &self.caller)?;
        __state.serialize_field("data", &self.data)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for NotifyIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["has_context", "user", "sys", "op", "caller", "data"];
        let mut has_context = None;
        let mut user = None;
        let mut sys = None;
        let mut op = None;
        let mut caller = None;
        let mut data = None;
        for __entry in ::serde::de::fields(__content, "struct NotifyIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "has_context" => ::serde::de::set(&mut has_context, "has_context", __value)?,
                "user" => ::serde::de::set(&mut user, "user", __value)?,
                "sys" => ::serde::de::set(&mut sys, "sys", __value)?,
                "op" => ::serde::de::set(&mut op, "op", __value)?,
                "caller" => ::serde::de::set(&mut caller, "caller", __value)?,
                "data" => ::serde::de::set(&mut data, "data", __value)?,
                _ => {}
            }
        }
        Ok(NotifyIn {
            has_context: has_context.unwrap_or_default(),
            user: user.unwrap_or_default(),
            sys: sys.unwrap_or_default(),
            op: ::serde::de::required(op, "op")?,
            caller: ::serde::de::required(caller, "caller")?,
            data: data.unwrap_or_else(no_data),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["has_context", "user", "sys", "op", "caller", "data"]))
    }
}

const fn no_data() -> [i64; 3] {
    [-1, -1, -1]
}

#[derive(Debug, Clone)]
enum SourceIn {
    None,
    Box([f64; 6]),
    /// Path and whether the file is ASCII.
    File(String, bool),
}

impl ::serde::Serialize for SourceIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SourceIn::None => __serializer.serialize_unit_variant("SourceIn", 0, "none"),
            SourceIn::Box(__field0) => __serializer.serialize_newtype_variant("SourceIn", 1, "box", __field0),
            SourceIn::File(__field0, __field1) => {
                use ::serde::ser::SerializeTupleVariant as _;
                let mut __state = __serializer.serialize_tuple_variant("SourceIn", 2, "file", 2)?;
                __state.serialize_field(__field0)?;
                __state.serialize_field(__field1)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SourceIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["none", "box", "file"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "none" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SourceIn::None)
            }
            "box" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(SourceIn::Box(::serde::Deserialize::from_content(__content)?))
            }
            "file" => {
                let __content = ::serde::de::payload(__payload, "tuple variant")?;
                let mut __items = ::serde::de::items(__content, "tuple variant SourceIn::File", 2)?;
                Ok(SourceIn::File(::serde::de::item(&mut __items)?, ::serde::de::item(&mut __items)?))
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
    Types {
        ts: Vec<i64>,
    },
    Notify {
        steps: Vec<NotifyIn>,
    },
    /// Floats are JSON numbers or `"NaN"` / `"inf"` / `"-inf"`.
    Tcv {
        ty: i32,
        init: Value,
        steps: Vec<(i64, Value)>,
    },
    Shape {
        source: SourceIn,
        whole_brep: bool,
        faces: Vec<i64>,
        edges: Vec<i64>,
        vertices: Vec<i64>,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::Types { ts } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("kind", &"types")?;
                __state.serialize_field("ts", ts)?;
                __state.end()
            }
            Inputs::Notify { steps } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("kind", &"notify")?;
                __state.serialize_field("steps", steps)?;
                __state.end()
            }
            Inputs::Tcv { ty, init, steps } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("kind", &"tcv")?;
                __state.serialize_field("ty", ty)?;
                __state.serialize_field("init", init)?;
                __state.serialize_field("steps", steps)?;
                __state.end()
            }
            Inputs::Shape { source, whole_brep, faces, edges, vertices } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("kind", &"shape")?;
                __state.serialize_field("source", source)?;
                __state.serialize_field("whole_brep", whole_brep)?;
                __state.serialize_field("faces", faces)?;
                __state.serialize_field("edges", edges)?;
                __state.serialize_field("vertices", vertices)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["types", "notify", "tcv", "shape"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "types" => {
                const __FIELDS: &[&str] = &["ts"];
                let mut ts = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Types", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ts" => ::serde::de::set(&mut ts, "ts", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Types {
                    ts: ::serde::de::required(ts, "ts")?,
                })
            }
            "notify" => {
                const __FIELDS: &[&str] = &["steps"];
                let mut steps = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Notify", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "steps" => ::serde::de::set(&mut steps, "steps", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Notify {
                    steps: ::serde::de::required(steps, "steps")?,
                })
            }
            "tcv" => {
                const __FIELDS: &[&str] = &["ty", "init", "steps"];
                let mut ty = None;
                let mut init = None;
                let mut steps = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Tcv", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ty" => ::serde::de::set(&mut ty, "ty", __value)?,
                        "init" => ::serde::de::set(&mut init, "init", __value)?,
                        "steps" => ::serde::de::set(&mut steps, "steps", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Tcv {
                    ty: ::serde::de::required(ty, "ty")?,
                    init: ::serde::de::required(init, "init")?,
                    steps: ::serde::de::required(steps, "steps")?,
                })
            }
            "shape" => {
                const __FIELDS: &[&str] = &["source", "whole_brep", "faces", "edges", "vertices"];
                let mut source = None;
                let mut whole_brep = None;
                let mut faces = None;
                let mut edges = None;
                let mut vertices = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Shape", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "source" => ::serde::de::set(&mut source, "source", __value)?,
                        "whole_brep" => ::serde::de::set(&mut whole_brep, "whole_brep", __value)?,
                        "faces" => ::serde::de::set(&mut faces, "faces", __value)?,
                        "edges" => ::serde::de::set(&mut edges, "edges", __value)?,
                        "vertices" => ::serde::de::set(&mut vertices, "vertices", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Shape {
                    source: ::serde::de::required(source, "source")?,
                    whole_brep: whole_brep.unwrap_or_default(),
                    faces: faces.unwrap_or_default(),
                    edges: edges.unwrap_or_default(),
                    vertices: vertices.unwrap_or_default(),
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn harness(e: impl std::fmt::Display) -> HarnessError {
    HarnessError::new(e.to_string())
}

/// A JSON number or `"NaN"` / `"inf"` / `"-inf"`.
fn float(v: &Value) -> Result<f64, HarnessError> {
    match v {
        Value::Number(n) => n.as_f64().ok_or_else(|| harness(format!("bad number {n}"))),
        Value::String(s) if s == "NaN" => Ok(f64::NAN),
        Value::String(s) if s == "inf" => Ok(f64::INFINITY),
        Value::String(s) if s == "-inf" => Ok(f64::NEG_INFINITY),
        other => Err(harness(format!("bad float {other}"))),
    }
}

fn tcv_inputs(
    init: &Value,
    steps: &[(i64, Value)],
) -> Result<(f64, Vec<(i64, f64)>), HarnessError> {
    let s = steps
        .iter()
        .map(|(op, x)| Ok((*op, float(x)?)))
        .collect::<Result<Vec<_>, HarnessError>>()?;
    Ok((float(init)?, s))
}

fn rust_err(e: &SolidError) -> Output {
    Output::unported(e).unwrap_or_else(|| Output::err(format!("rust_error: {e}")))
}

/// The shared topology fixture of a shape's B-rep (`None` without one).
fn fixture_brep(source: &SourceIn) -> Result<Option<Value>, HarnessError> {
    Ok(match source {
        SourceIn::None => None,
        SourceIn::Box([x, y, z, l, w, h]) => Some(json!({
            "kind": "box",
            "origin": [x, y, z],
            "size": [l, w, h],
        })),
        SourceIn::File(path, true) => Some(json!({"kind": "file", "file": path, "rebuild": false})),
        SourceIn::File(_, false) => return Err(harness("the shared fixture reads ASCII files only")),
    })
}

// ---- Rust side ---------------------------------------------------------------------

fn type_string_codes(out: &mut Vec<i64>, s: &str) {
    out.push(s.len() as i64);
    out.extend(s.bytes().map(i64::from));
}

fn rust_types(ts: &[i64]) -> Result<Vec<i64>, SolidError> {
    let shape = Shape::new(&mut Kernel::default(), &NoBreps, &[], &[], &[], &[])?;
    let mut o = Vec::new();
    for &t in ts {
        o.push(i64::from(obj::is_kind_of(t)));
        o.push(i64::from(shape.is_kind_of(t)));
    }
    o.push(obj::OBJECT_TYPE);
    o.push(shape.type_code());
    o.push(i64::from(obj::assert_valid()));
    type_string_codes(&mut o, obj::OBJECT_TYPE_STRING);
    type_string_codes(&mut o, shape.type_string());
    Ok(o)
}

/// Records `Execute` calls like the shim's `ScRecorder`.
#[derive(Debug)]
struct Recorder {
    tag: i64,
    out: Arc<Mutex<Vec<i64>>>,
}

fn pool_index(r: Option<ObjectRef>) -> i64 {
    r.map_or(-1, |r| r.key.0 as i64)
}

impl NotifyCallback for Recorder {
    fn execute(
        &mut self,
        operation: NotifyOperation,
        caller: ObjectRef,
        data1: Option<ObjectRef>,
        data2: Option<ObjectRef>,
        data3: Option<ObjectRef>,
    ) -> solidcore::Result<()> {
        if let Ok(mut v) = self.out.lock() {
            v.extend([
                self.tag,
                i64::from(operation.code()),
                caller.key.0 as i64,
                caller.type_code,
                pool_index(data1),
                pool_index(data2),
                pool_index(data3),
            ]);
        }
        // the status is ignored by Notify (the shim returns SM_ERR too)
        Err(SolidError::InvalidInput {
            operation: "difftest::geom_object::Recorder",
            reason: "ignored status",
        })
    }
}

fn pool_object(i: i64) -> ObjectRef {
    ObjectRef {
        type_code: obj::OBJECT_TYPE,
        key: ObjectKey(i as u64),
    }
}

fn rust_notify(steps: &[NotifyIn]) -> Result<Vec<i64>, HarnessError> {
    let rec = Arc::new(Mutex::new(Vec::new()));
    let mut ctx = Context::default();
    let mut res = Vec::new();
    for s in steps {
        if !(0..=MAX_NOTIFY_OP).contains(&s.op)
            || !(0..NUM_OBJECTS).contains(&s.caller)
            || s.data.iter().any(|d| !(-1..NUM_OBJECTS).contains(d))
        {
            return Err(harness("notify step"));
        }
        let op = NotifyOperation::from_code(s.op as i32).ok_or_else(|| harness("op"))?;
        ctx.set_user_notify_callback(s.user.then(|| {
            Box::new(Recorder {
                tag: 1,
                out: rec.clone(),
            }) as Box<dyn NotifyCallback>
        }));
        ctx.set_sys_notify_callback(s.sys.then(|| {
            Box::new(Recorder {
                tag: 2,
                out: rec.clone(),
            }) as Box<dyn NotifyCallback>
        }));
        rec.lock().map_err(harness)?.clear();
        let data = |k: i64| (k >= 0).then(|| pool_object(k));
        obj::notify(
            s.has_context.then_some(&mut ctx),
            op,
            pool_object(s.caller),
            data(s.data[0]),
            data(s.data[1]),
            data(s.data[2]),
        );
        let r = rec.lock().map_err(harness)?;
        res.push((r.len() / 7) as i64);
        res.extend(r.iter().copied());
    }
    Ok(res)
}

/// Conversions between script operands / outputs and the guarded type.
trait TcvValue: Copy + PartialEq {
    fn from_f64(x: f64) -> Self;
    fn to_f64(self) -> f64;
}

impl TcvValue for f64 {
    fn from_f64(x: f64) -> Self {
        x
    }
    fn to_f64(self) -> f64 {
        self
    }
}

impl TcvValue for i32 {
    fn from_f64(x: f64) -> Self {
        x as Self
    }
    fn to_f64(self) -> f64 {
        f64::from(self)
    }
}

impl TcvValue for u64 {
    fn from_f64(x: f64) -> Self {
        x as Self
    }
    fn to_f64(self) -> f64 {
        self as f64
    }
}

/// Runs steps at one nesting level: `guard` is this level's guard. Returns at the
/// level's `CLOSE` (true) or the end of the script (false). Nested guards borrow
/// the value from this guard.
fn tcv_level<T: TcvValue>(
    guard: &mut TemporaryChangeValue<'_, T>,
    steps: &[(i64, f64)],
    pos: &mut usize,
    out: &mut Vec<f64>,
) -> Result<bool, HarnessError> {
    let read = |g: &TemporaryChangeValue<'_, T>| g.get().map(|v| v.to_f64());
    while let Some(&(op, x)) = steps.get(*pos) {
        *pos += 1;
        let x = T::from_f64(x);
        match op {
            tcv_op::OPEN | tcv_op::OPEN_SET => {
                let target = guard.get_mut().ok_or_else(|| harness("no value"))?;
                let mut inner = if op == tcv_op::OPEN {
                    TemporaryChangeValue::new(target, x)
                } else {
                    let mut g = TemporaryChangeValue::empty();
                    g.set(target, x);
                    g
                };
                out.push(read(&inner).ok_or_else(|| harness("no value"))?);
                let closed = tcv_level(&mut inner, steps, pos, out)?;
                drop(inner);
                out.push(read(guard).ok_or_else(|| harness("no value"))?);
                if !closed {
                    return Ok(false);
                }
                continue;
            }
            tcv_op::CLOSE => return Ok(true),
            tcv_op::CLEAR => guard.clear(),
            tcv_op::USE_ORIG => guard.use_orig_value(),
            tcv_op::USE_TEMP => guard.use_temp_value(),
            tcv_op::SET_NEW => guard.set_new_value(x),
            tcv_op::WRITE => *guard.get_mut().ok_or_else(|| harness("no value"))? = x,
            _ => return Err(harness("op")),
        }
        out.push(read(guard).ok_or_else(|| harness("no value"))?);
    }
    Ok(false)
}

/// The top level of a script: the variable itself, no guard.
fn tcv_run<T: TcvValue>(init: T, steps: &[(i64, f64)]) -> Result<Vec<f64>, HarnessError> {
    let mut var = init;
    let mut out = vec![var.to_f64()];
    let mut pos = 0usize;
    while let Some(&(op, x)) = steps.get(pos) {
        pos += 1;
        let x = T::from_f64(x);
        match op {
            tcv_op::OPEN | tcv_op::OPEN_SET => {
                let mut g = if op == tcv_op::OPEN {
                    TemporaryChangeValue::new(&mut var, x)
                } else {
                    let mut g = TemporaryChangeValue::empty();
                    g.set(&mut var, x);
                    g
                };
                out.push(
                    g.get()
                        .map(|v| v.to_f64())
                        .ok_or_else(|| harness("no value"))?,
                );
                let closed = tcv_level(&mut g, steps, &mut pos, &mut out)?;
                drop(g);
                out.push(var.to_f64());
                if !closed {
                    break;
                }
            }
            tcv_op::WRITE => {
                var = x;
                out.push(var.to_f64());
            }
            _ => return Err(harness("op without guard")),
        }
    }
    Ok(out)
}

fn rust_tcv(ty: i32, init: f64, steps: &[(i64, f64)]) -> Result<Vec<f64>, HarnessError> {
    match ty {
        0 => tcv_run(init, steps),
        1 => tcv_run(i32::from_f64(init), steps),
        2 => tcv_run(u64::from_f64(init), steps),
        _ => Err(harness("type")),
    }
}

fn put_tree<O: Copy + PartialEq>(o: &mut Vec<f64>, t: &Tree<O>) -> Result<(), SolidError> {
    o.push(t.nodes().len() as f64);
    o.push(t.object_list()?.len() as f64);
    match t.top_node() {
        Some(top) => {
            o.push(1.0);
            let b = t.node(top)?.bbox;
            o.extend([
                b.min().x,
                b.min().y,
                b.min().z,
                b.max().x,
                b.max().y,
                b.max().z,
            ]);
        }
        None => o.push(0.0),
    }
    Ok(())
}

fn rust_shape(
    brep: Option<&Brep>,
    whole_brep: bool,
    faces: &[i64],
    edges: &[i64],
    vertices: &[i64],
) -> Result<Vec<f64>, SolidError> {
    let b = BrepId::from_index(0);
    let pair;
    let store: &dyn BrepStore = match brep {
        Some(brep) => {
            pair = (b, brep);
            &pair
        }
        None => &NoBreps,
    };
    let breps: Vec<BrepId> = if whole_brep { vec![b] } else { Vec::new() };
    let f: Vec<_> = faces
        .iter()
        .map(|&i| (b, FaceId::from_index(i as u32)))
        .collect();
    let e: Vec<_> = edges
        .iter()
        .map(|&i| (b, EdgeId::from_index(i as u32)))
        .collect();
    let v: Vec<_> = vertices
        .iter()
        .map(|&i| (b, VertexId::from_index(i as u32)))
        .collect();
    let shape = Shape::new(&mut Kernel::default(), store, &breps, &f, &e, &v)?;
    let mut o = vec![
        shape.faces().len() as f64,
        shape.edges().len() as f64,
        shape.vertices().len() as f64,
    ];
    // walk indices of the members (the Rust B-rep's arena ids)
    o.extend(shape.faces().iter().map(|k| f64::from(k.1.index())));
    o.extend(shape.edges().iter().map(|k| f64::from(k.1.index())));
    o.extend(shape.vertices().iter().map(|k| f64::from(k.1.index())));
    put_tree(&mut o, shape.vertex_tree())?;
    put_tree(&mut o, shape.curve_tree())?;
    put_tree(&mut o, shape.surface_tree())?;
    // IsInShape of every face, edge and vertex of the B-rep
    let flag = |member| if shape.is_in_shape(member) { 1.0 } else { 0.0 };
    if let Some(brep) = brep {
        o.extend(brep.faces().ids().map(|f| flag(ShapeMember::Face((b, f)))));
        o.extend(brep.edges().ids().map(|e| flag(ShapeMember::Edge((b, e)))));
        o.extend(brep.vertices().ids().map(|v| flag(ShapeMember::Vertex((b, v)))));
    }
    Ok(o)
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    match i {
        Inputs::Types { ts } => Ok(match rust_types(ts) {
            Ok(v) => Output::new().ints("i", v),
            Err(e) => rust_err(&e),
        }),
        Inputs::Notify { steps } => Ok(Output::new().ints("i", rust_notify(steps)?)),
        Inputs::Tcv { ty, init, steps } => {
            let (init, steps) = tcv_inputs(init, steps)?;
            Ok(Output::new().values("v", rust_tcv(*ty, init, &steps)?))
        }
        Inputs::Shape {
            source,
            whole_brep,
            faces,
            edges,
            vertices,
        } => {
            let empty = !*whole_brep && faces.is_empty() && edges.is_empty() && vertices.is_empty();
            let model = match fixture_brep(source)? {
                None if !empty => return Err(harness("selection without B-rep")),
                None => None,
                Some(brep) => match own_model(&brep)? {
                    Ok(m) => Some(m),
                    Err(o) => return Ok(o),
                },
            };
            let brep = model.as_ref().map(|m| &m.brep);
            Ok(match rust_shape(brep, *whole_brep, faces, edges, vertices) {
                Ok(v) => Output::new().values("v", v),
                Err(e) => rust_err(&e),
            })
        }
    }
}

// ---- generation --------------------------------------------------------------------

fn gen_types(rng: &mut Rng) -> Inputs {
    const CODES: [i64; 10] = [
        11001, 16500, 11000, 11002, 16000, 12150, 0, -1, 16501, 22001,
    ];
    let n = rng.range_i64(1, 12);
    let ts = (0..n)
        .map(|_| {
            if rng.chance(0.7) {
                CODES
                    .get(rng.below(CODES.len() as u64) as usize)
                    .copied()
                    .unwrap_or(0)
            } else {
                rng.range_i64(-100_000, 100_000)
            }
        })
        .collect();
    Inputs::Types { ts }
}

fn gen_notify(rng: &mut Rng) -> Inputs {
    let n = rng.range_i64(1, 20);
    let steps = (0..n)
        .map(|_| NotifyIn {
            has_context: rng.chance(0.75),
            user: rng.chance(0.6),
            sys: rng.chance(0.6),
            op: rng.range_i64(0, MAX_NOTIFY_OP),
            caller: rng.range_i64(0, NUM_OBJECTS - 1),
            data: [
                rng.range_i64(-1, NUM_OBJECTS - 1),
                rng.range_i64(-1, NUM_OBJECTS - 1),
                rng.range_i64(-1, NUM_OBJECTS - 1),
            ],
        })
        .collect();
    Inputs::Notify { steps }
}

fn gen_operand(rng: &mut Rng, ty: i32) -> f64 {
    if ty == 0 {
        match rng.below(10) {
            0 => f64::NAN,
            1 => 0.0,
            2 => -0.0,
            3 => 5.0,
            4 => f64::INFINITY,
            _ => rng.uniform(-100.0, 100.0),
        }
    } else if ty == 1 {
        rng.range_i64(0, 2) as f64
    } else {
        rng.range_i64(0, 6) as f64
    }
}

fn gen_tcv(rng: &mut Rng) -> Inputs {
    let ty = rng.range_i64(0, 2) as i32;
    let init = gen_operand(rng, ty);
    let n = rng.range_i64(1, 30);
    let mut depth = 0;
    let mut steps = Vec::new();
    for _ in 0..n {
        let x = gen_operand(rng, ty);
        let op = if depth == 0 {
            if rng.chance(0.8) {
                if rng.chance(0.7) {
                    tcv_op::OPEN
                } else {
                    tcv_op::OPEN_SET
                }
            } else {
                tcv_op::WRITE
            }
        } else {
            rng.range_i64(tcv_op::OPEN, tcv_op::WRITE)
        };
        match op {
            tcv_op::OPEN | tcv_op::OPEN_SET => depth += 1,
            tcv_op::CLOSE => depth -= 1,
            _ => {}
        }
        steps.push((op, num(x)));
    }
    Inputs::Tcv {
        ty,
        init: num(init),
        steps,
    }
}

fn gen_shape(rng: &mut Rng) -> Inputs {
    if rng.chance(0.3) {
        return Inputs::Shape {
            source: SourceIn::None,
            whole_brep: false,
            faces: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
        };
    }
    let o = rng.point3(-10.0, 10.0);
    let bx = [
        o[0],
        o[1],
        o[2],
        rng.uniform(0.1, 5.0),
        rng.uniform(0.1, 5.0),
        rng.uniform(0.1, 5.0),
    ];
    let pick = |rng: &mut Rng, n: i64, p: f64| -> Vec<i64> {
        if rng.chance(p) {
            (0..rng.range_i64(1, 4))
                .map(|_| rng.range_i64(0, n - 1))
                .collect()
        } else {
            Vec::new()
        }
    };
    let whole_brep = rng.chance(0.3);
    let mut faces = pick(rng, 6, 0.4);
    let edges = pick(rng, 12, 0.4);
    let vertices = pick(rng, 8, 0.4);
    if !whole_brep && faces.is_empty() && edges.is_empty() && vertices.is_empty() {
        faces.push(rng.range_i64(0, 5));
    }
    Inputs::Shape {
        source: SourceIn::Box(bx),
        whole_brep,
        faces,
        edges,
        vertices,
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "geom.object"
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

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        let i = match rng.below(20) {
            0..=2 => gen_types(rng),
            3..=8 => gen_notify(rng),
            9..=18 => gen_tcv(rng),
            _ => gen_shape(rng),
        };
        serde_json::to_value(i).ok()
    }
}
