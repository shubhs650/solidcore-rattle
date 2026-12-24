// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `query.face_p1`. Ported from upstream `SmFace`'s queries; checked
//! against its golden. Rust: `solidcore::query::face::p1`.
//!
//! **Curve API.** `SmApiEvaluateCurve` on a null curve, an `SmLine` or an
//! `SmHermiteCurve`, every optional-output mask; status and the (seeded) outputs.
//!
//! **B-rep ops.** Each case builds a B-rep from unit `topology.edgeuse_p1`'s B-rep block
//! (an upstream `.smb` file with or without rebuilt UV trim curves, a face on a B-spline
//! surface or an `SmPlane`, a wire edge, the wire network, isolated vertices, or faces
//! and networks mixed) with the Rust kernel ([`own_model`]: [`crate::own_builder`] for
//! the built sources, the Rust `.smb` reader for files) in upstream's traversal order,
//! and runs `SmFace` / `SmShell` / `SmRegion::CalculateBoundingBox` (explicit `bTight` or
//! the default argument), `SmFace::Point3DClassify` or `SmFace::EdgeCurveOnClassify` on
//! it. Entity selectors are taken modulo the entity count (`-2` when there is none).
//!
//! The classified 3D point is computed from the B-rep: the face surface at a fraction of
//! the face's UV domain plus an offset.
//!
//! **Outputs.** Boxes: status and the box (seeded with a sentinel box, so what a failing
//! call leaves is compared). `Point3DClassify`: status and the classification (class,
//! object kind and index, gap, source tolerance, pre-snap parameter, curve and surface
//! parameters, parameters-set flag, face kind and index). `EdgeCurveOnClassify`: status,
//! inside, possible problem and problem code (seeded, so a null edge leaves them).
#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use serde::Serialize;
use serde_json::Value;
use solidcore::curve::curve::Curve;
use solidcore::curve::hermite_curve::HermiteCurve;
use solidcore::curve::line::Line;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::tol::zone_tol3d;
use solidcore::geom::vector2d::Point2;
use solidcore::geom::vector3d::Vec3;
use solidcore::intersect::point_class::PointClassification;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::query::face::p1;
use solidcore::topology::{
    Brep, EdgeId, FaceId, LoopId, RegionId, ShellId,
};
use solidcore::{EntityRef, SolidError};

use super::topology_edgeuse_p1::{domain, fixture_input, gen_brep, gen_surface, BrepIn};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 1200;

/// The unit runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

fn flag(b: bool) -> f64 {
    f64::from(u8::from(b))
}

// ---- inputs -----------------------------------------------------------------------------

enum Parameter {
    Number(f64),
    Special(String),
}

impl ::serde::Serialize for Parameter {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Parameter::Number(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
            Parameter::Special(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Parameter {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __number(__content: ::serde::de::Content) -> ::std::result::Result<Parameter, ::serde::de::ContentError> {
            Ok(Parameter::Number(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __number(__content.clone()) {
            return Ok(__value);
        }
        fn __special(__content: ::serde::de::Content) -> ::std::result::Result<Parameter, ::serde::de::ContentError> {
            Ok(Parameter::Special(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __special(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("Parameter"))
    }
}

impl Parameter {
    fn value(&self) -> Result<f64, HarnessError> {
        match self {
            Self::Number(x) => Ok(*x),
            Self::Special(x) if x == "NaN" => Ok(f64::NAN),
            Self::Special(x) if x == "+inf" => Ok(f64::INFINITY),
            Self::Special(x) if x == "-inf" => Ok(f64::NEG_INFINITY),
            Self::Special(_) => Err(harness("unknown special parameter")),
        }
    }
}

/// A curve API case.
struct CurveInput {
    kind: i32,
    data: [f64; 12],
    parameter: Parameter,
    mask: i32,
}

impl ::serde::Serialize for CurveInput {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CurveInput", 4)?;
        __state.serialize_field("kind", &self.kind)?;
        __state.serialize_field("data", &self.data)?;
        __state.serialize_field("parameter", &self.parameter)?;
        __state.serialize_field("mask", &self.mask)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CurveInput {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["kind", "data", "parameter", "mask"];
        let mut kind = None;
        let mut data = None;
        let mut parameter = None;
        let mut mask = None;
        for __entry in ::serde::de::fields(__content, "struct CurveInput", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                "data" => ::serde::de::set(&mut data, "data", __value)?,
                "parameter" => ::serde::de::set(&mut parameter, "parameter", __value)?,
                "mask" => ::serde::de::set(&mut mask, "mask", __value)?,
                _ => {}
            }
        }
        Ok(CurveInput {
            kind: ::serde::de::required(kind, "kind")?,
            data: ::serde::de::required(data, "data")?,
            parameter: ::serde::de::required(parameter, "parameter")?,
            mask: ::serde::de::required(mask, "mask")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["kind", "data", "parameter", "mask"]))
    }
}

/// A box case: `target` 0 face, 1 shell, 2 region; `index` a selector.
struct BoxInput {
    brep: Value,
    target: u8,
    index: usize,
    tight: bool,
    use_default: bool,
}

impl ::serde::Serialize for BoxInput {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BoxInput", 5)?;
        __state.serialize_field("brep", &self.brep)?;
        __state.serialize_field("target", &self.target)?;
        __state.serialize_field("index", &self.index)?;
        __state.serialize_field("tight", &self.tight)?;
        __state.serialize_field("use_default", &self.use_default)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BoxInput {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["brep", "target", "index", "tight", "use_default"];
        let mut brep = None;
        let mut target = None;
        let mut index = None;
        let mut tight = None;
        let mut use_default = None;
        for __entry in ::serde::de::fields(__content, "struct BoxInput", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "brep" => ::serde::de::set(&mut brep, "brep", __value)?,
                "target" => ::serde::de::set(&mut target, "target", __value)?,
                "index" => ::serde::de::set(&mut index, "index", __value)?,
                "tight" => ::serde::de::set(&mut tight, "tight", __value)?,
                "use_default" => ::serde::de::set(&mut use_default, "use_default", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(BoxInput {
            brep: ::serde::de::required(brep, "brep")?,
            target: ::serde::de::required(target, "target")?,
            index: ::serde::de::required(index, "index")?,
            tight: ::serde::de::required(tight, "tight")?,
            use_default: ::serde::de::required(use_default, "use_default")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["brep", "target", "index", "tight", "use_default"]))
    }
}

/// The guess of a `Point3DClassify` case: none, or the classified UV point plus
/// `(du, dv)` (fractions of the UV domain size).
#[derive(Clone, Copy)]
struct Guess {
    du: f64,
    dv: f64,
}

impl ::serde::Serialize for Guess {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Guess", 2)?;
        __state.serialize_field("du", &self.du)?;
        __state.serialize_field("dv", &self.dv)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Guess {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["du", "dv"];
        let mut du = None;
        let mut dv = None;
        for __entry in ::serde::de::fields(__content, "struct Guess", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "du" => ::serde::de::set(&mut du, "du", __value)?,
                "dv" => ::serde::de::set(&mut dv, "dv", __value)?,
                _ => {}
            }
        }
        Ok(Guess {
            du: ::serde::de::required(du, "du")?,
            dv: ::serde::de::required(dv, "dv")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["du", "dv"]))
    }
}

/// A `Point3DClassify` case. The point is the face surface at the UV domain fraction
/// `(u, v)` plus `offset`.
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean arguments
struct PointInput {
    brep: Value,
    face: usize,
    u: f64,
    v: f64,
    offset: [f64; 3],
    src_tol: f64,
    do_bnd: bool,
    guess: Option<Guess>,
    tgt_only: bool,
    has_loops: bool,
    loops: Vec<usize>,
    uv_ok: bool,
    pc_tol: f64,
}

impl ::serde::Serialize for PointInput {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("PointInput", 13)?;
        __state.serialize_field("brep", &self.brep)?;
        __state.serialize_field("face", &self.face)?;
        __state.serialize_field("u", &self.u)?;
        __state.serialize_field("v", &self.v)?;
        __state.serialize_field("offset", &self.offset)?;
        __state.serialize_field("src_tol", &self.src_tol)?;
        __state.serialize_field("do_bnd", &self.do_bnd)?;
        __state.serialize_field("guess", &self.guess)?;
        __state.serialize_field("tgt_only", &self.tgt_only)?;
        __state.serialize_field("has_loops", &self.has_loops)?;
        __state.serialize_field("loops", &self.loops)?;
        __state.serialize_field("uv_ok", &self.uv_ok)?;
        __state.serialize_field("pc_tol", &self.pc_tol)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for PointInput {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["brep", "face", "u", "v", "offset", "src_tol", "do_bnd", "guess", "tgt_only", "has_loops", "loops", "uv_ok", "pc_tol"];
        let mut brep = None;
        let mut face = None;
        let mut u = None;
        let mut v = None;
        let mut offset = None;
        let mut src_tol = None;
        let mut do_bnd = None;
        let mut guess = None;
        let mut tgt_only = None;
        let mut has_loops = None;
        let mut loops = None;
        let mut uv_ok = None;
        let mut pc_tol = None;
        for __entry in ::serde::de::fields(__content, "struct PointInput", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "brep" => ::serde::de::set(&mut brep, "brep", __value)?,
                "face" => ::serde::de::set(&mut face, "face", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                "offset" => ::serde::de::set(&mut offset, "offset", __value)?,
                "src_tol" => ::serde::de::set(&mut src_tol, "src_tol", __value)?,
                "do_bnd" => ::serde::de::set(&mut do_bnd, "do_bnd", __value)?,
                "guess" => ::serde::de::set(&mut guess, "guess", __value)?,
                "tgt_only" => ::serde::de::set(&mut tgt_only, "tgt_only", __value)?,
                "has_loops" => ::serde::de::set(&mut has_loops, "has_loops", __value)?,
                "loops" => ::serde::de::set(&mut loops, "loops", __value)?,
                "uv_ok" => ::serde::de::set(&mut uv_ok, "uv_ok", __value)?,
                "pc_tol" => ::serde::de::set(&mut pc_tol, "pc_tol", __value)?,
                _ => {}
            }
        }
        Ok(PointInput {
            brep: ::serde::de::required(brep, "brep")?,
            face: ::serde::de::required(face, "face")?,
            u: ::serde::de::required(u, "u")?,
            v: ::serde::de::required(v, "v")?,
            offset: ::serde::de::required(offset, "offset")?,
            src_tol: ::serde::de::required(src_tol, "src_tol")?,
            do_bnd: ::serde::de::required(do_bnd, "do_bnd")?,
            guess: guess.unwrap_or_default(),
            tgt_only: tgt_only.unwrap_or_default(),
            has_loops: has_loops.unwrap_or_default(),
            loops: loops.unwrap_or_default(),
            uv_ok: uv_ok.unwrap_or_else(yes),
            pc_tol: ::serde::de::required(pc_tol, "pc_tol")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["brep", "face", "u", "v", "offset", "src_tol", "do_bnd", "guess", "tgt_only", "has_loops", "loops", "uv_ok", "pc_tol"]))
    }
}

const fn yes() -> bool {
    true
}

/// An `EdgeCurveOnClassify` case: the line segment `p -> q` (in the face's parameter
/// space for `dim` 2, z ignored) crossing edge `edge` (`-1`: NULL) at `edge_param`.
struct EdgeOnInput {
    brep: Value,
    face: usize,
    edge: i64,
    dim: u8,
    p: [f64; 3],
    q: [f64; 3],
    edge_param: f64,
    interval: [f64; 2],
    same: bool,
    tol: f64,
    uv_ok: bool,
}

impl ::serde::Serialize for EdgeOnInput {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("EdgeOnInput", 11)?;
        __state.serialize_field("brep", &self.brep)?;
        __state.serialize_field("face", &self.face)?;
        __state.serialize_field("edge", &self.edge)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("q", &self.q)?;
        __state.serialize_field("edge_param", &self.edge_param)?;
        __state.serialize_field("interval", &self.interval)?;
        __state.serialize_field("same", &self.same)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("uv_ok", &self.uv_ok)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for EdgeOnInput {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["brep", "face", "edge", "dim", "p", "q", "edge_param", "interval", "same", "tol", "uv_ok"];
        let mut brep = None;
        let mut face = None;
        let mut edge = None;
        let mut dim = None;
        let mut p = None;
        let mut q = None;
        let mut edge_param = None;
        let mut interval = None;
        let mut same = None;
        let mut tol = None;
        let mut uv_ok = None;
        for __entry in ::serde::de::fields(__content, "struct EdgeOnInput", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "brep" => ::serde::de::set(&mut brep, "brep", __value)?,
                "face" => ::serde::de::set(&mut face, "face", __value)?,
                "edge" => ::serde::de::set(&mut edge, "edge", __value)?,
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "q" => ::serde::de::set(&mut q, "q", __value)?,
                "edge_param" => ::serde::de::set(&mut edge_param, "edge_param", __value)?,
                "interval" => ::serde::de::set(&mut interval, "interval", __value)?,
                "same" => ::serde::de::set(&mut same, "same", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "uv_ok" => ::serde::de::set(&mut uv_ok, "uv_ok", __value)?,
                _ => {}
            }
        }
        Ok(EdgeOnInput {
            brep: ::serde::de::required(brep, "brep")?,
            face: ::serde::de::required(face, "face")?,
            edge: ::serde::de::required(edge, "edge")?,
            dim: ::serde::de::required(dim, "dim")?,
            p: ::serde::de::required(p, "p")?,
            q: ::serde::de::required(q, "q")?,
            edge_param: ::serde::de::required(edge_param, "edge_param")?,
            interval: ::serde::de::required(interval, "interval")?,
            same: ::serde::de::required(same, "same")?,
            tol: ::serde::de::required(tol, "tol")?,
            uv_ok: uv_ok.unwrap_or_else(yes),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["brep", "face", "edge", "dim", "p", "q", "edge_param", "interval", "same", "tol", "uv_ok"]))
    }
}

enum Input {
    Box(BoxInput),
    Point(PointInput),
    EdgeOn(EdgeOnInput),
    Curve(CurveInput),
}

impl ::serde::Serialize for Input {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Input::Box(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
            Input::Point(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
            Input::EdgeOn(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
            Input::Curve(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Input {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __box(__content: ::serde::de::Content) -> ::std::result::Result<Input, ::serde::de::ContentError> {
            Ok(Input::Box(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __box(__content.clone()) {
            return Ok(__value);
        }
        fn __point(__content: ::serde::de::Content) -> ::std::result::Result<Input, ::serde::de::ContentError> {
            Ok(Input::Point(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __point(__content.clone()) {
            return Ok(__value);
        }
        fn __edge_on(__content: ::serde::de::Content) -> ::std::result::Result<Input, ::serde::de::ContentError> {
            Ok(Input::EdgeOn(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __edge_on(__content.clone()) {
            return Ok(__value);
        }
        fn __curve(__content: ::serde::de::Content) -> ::std::result::Result<Input, ::serde::de::ContentError> {
            Ok(Input::Curve(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __curve(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("Input"))
    }
}

// ---- the B-rep ---------------------------------------------------------------------------

/// The case's B-rep (shared with the `query.brep` runner).
pub(crate) struct Model {
    pub(crate) brep: Brep,
}

/// The Rust side's model: the case's B-rep built by the Rust kernel as the shim's
/// `sc_topology_fixture::apply` builds it (unit `topology.edgeuse_p1`'s `build` and
/// `walk`: [`crate::own_builder`] for shim-built sources, the Rust `.smb` reader for
/// files), in that traversal order, its geometry owned under the arena identities.
/// Shared with the `query.brep` runner's Rust side.
pub(crate) fn own_model(brep: &Value) -> Result<Result<Model, Output>, HarnessError> {
    use crate::own_builder::{build, failed_output, read_as, Built, Conventions};
    let (path, _) = fixture_input(brep.clone())?;
    let src: BrepIn = serde_json::from_value(brep.clone())
        .map_err(|e| harness(format!("topology fixture: {e}")))?;
    let mut k = crate::runner_kernel();
    let built = match &src {
        BrepIn::File { rebuild, .. } => {
            read_as(&mut k, &path, *rebuild, false, false, &Conventions::EDGEUSE_GRAPH)?
        }
        other => build(&mut k, other, false, false)?
            .ok_or_else(|| harness("B-rep source not built"))?,
    };
    let mut b = match built {
        Built::Brep(b) => *b,
        Built::Failed(e) => return Ok(Err(failed_output(&e))),
    };
    let faces: Vec<FaceId> = b.faces().ids().collect();
    for f in faces {
        // the face's tolerance, as the face upstream answers GetTolerance with
        b.sync_face_surface_tolerance(f)
            .map_err(|e| harness(e.to_string()))?;
    }
    Ok(Ok(Model { brep: b }))
}

fn pick(sel: usize, n: usize) -> Option<u32> {
    (n > 0).then(|| (sel % n) as u32)
}

fn none_output() -> Output {
    Output::new().int("status", -2)
}

/// The status of a Rust result: `0`, or the `SmStatus` code; `None` for an error with no
/// upstream status.
fn status_of(r: &Result<(), SolidError>) -> Option<i64> {
    match r {
        Ok(()) => Some(0),
        Err(e) => solidcore::error::upstream_status(e).map(i64::from),
    }
}

fn rust_err(e: &SolidError) -> Output {
    Output::unported(e).unwrap_or_else(|| Output::err(format!("rust_error: {e}")))
}

// ---- boxes --------------------------------------------------------------------------------

const SEED_MIN: [f64; 3] = [-17., -19., -23.];
const SEED_MAX: [f64; 3] = [29., 31., 37.];

fn box_output(status: i64, values: &[f64]) -> Output {
    Output::new()
        .int("status", status)
        .values("box", values.to_vec())
}

fn run_box(input: &BoxInput) -> Result<Output, HarnessError> {
    let m = match own_model(&input.brep)? {
        Ok(m) => m,
        Err(o) => return Ok(o),
    };
    let b = &m.brep;
    let n = match input.target {
        0 => b.faces().len(),
        1 => b.shells().len(),
        2 => b.regions().len(),
        _ => return Err(harness("unknown box target")),
    };
    let Some(id) = pick(input.index, n) else {
        return Ok(none_output());
    };
    let mut k = crate::runner_kernel();
    let tight = input.tight && !input.use_default;
    let mut bx = Extent3d::from_points(
        Vec3::new(SEED_MIN[0], SEED_MIN[1], SEED_MIN[2]),
        Vec3::new(SEED_MAX[0], SEED_MAX[1], SEED_MAX[2]),
    );
    if tight {
        // the body boxed, kept when a test captures it (`dump::capture`)
        crate::dump::body(&k, "tight", b);
    }
    let r = match input.target {
        0 => p1::calculate_bounding_box(&k, b, FaceId::from_index(id), tight).map(|x| bx = x),
        1 => p1::calculate_shell_bounding_box_into(
            &mut k,
            b,
            ShellId::from_index(id),
            tight,
            &mut bx,
        ),
        _ => p1::calculate_region_bounding_box_into(
            &mut k,
            b,
            RegionId::from_index(id),
            tight,
            &mut bx,
        ),
    };
    let Some(status) = status_of(&r) else {
        return Ok(r.map_or_else(|e| rust_err(&e), |()| Output::new()));
    };
    let (lo, hi) = (bx.min(), bx.max());
    Ok(box_output(status, &[lo.x, lo.y, lo.z, hi.x, hi.y, hi.z]))
}

// ---- Point3DClassify ------------------------------------------------------------------

/// The resolved arguments of a point case: face, point, guess UV, loops.
struct PointArgs {
    face: FaceId,
    point: Vec3,
    guess: Option<Point2>,
    loops: Vec<LoopId>,
}

fn point_args(k: &Kernel, m: &Model, i: &PointInput) -> Result<Option<PointArgs>, HarnessError> {
    let b = &m.brep;
    let Some(f) = pick(i.face, b.faces().len()) else {
        return Ok(None);
    };
    let face = FaceId::from_index(f);
    let rec = b.face(face).map_err(|e| harness(e.to_string()))?;
    let dom = rec.uv_domain;
    let surface = rec
        .surface
        .as_ref()
        .ok_or_else(|| harness("face without surface"))?;
    let size = dom.size();
    let uv = Point2::new(dom.min().x + i.u * size.x, dom.min().y + i.v * size.y);
    let s = surface
        .evaluate_point(k, uv)
        .map_err(|e| harness(format!("surface point: {e}")))?;
    let point = Vec3::new(s.x + i.offset[0], s.y + i.offset[1], s.z + i.offset[2]);
    let guess = i
        .guess
        .map(|g| Point2::new(uv.x + g.du * size.x, uv.y + g.dv * size.y));
    let n_loops = b.loops().len();
    let loops = i
        .loops
        .iter()
        .filter_map(|&l| pick(l, n_loops).map(LoopId::from_index))
        .collect();
    Ok(Some(PointArgs {
        face,
        point,
        guess,
        loops,
    }))
}

fn pc_block(pc: &PointClassification<EntityRef>) -> Vec<f64> {
    let object = |o: Option<EntityRef>| match o {
        None => (0.0, -1.0),
        Some(EntityRef::Face(f)) => (1.0, f64::from(f.index())),
        Some(EntityRef::Edge(e)) => (2.0, f64::from(e.index())),
        Some(EntityRef::Vertex(v)) => (3.0, f64::from(v.index())),
        Some(_) => (-3.0, -1.0),
    };
    let (kind, index) = object(pc.object());
    let (face_kind, face_index) = object(pc.face());
    let uv = pc.uv_param();
    vec![
        f64::from(pc.point_class().code()),
        kind,
        index,
        pc.gap_3d(&crate::runner_kernel(), &NoGeometry, None)
            .unwrap_or(f64::NAN),
        pc.src_zone_tol_3d(),
        pc.pre_snap_param(),
        pc.t_param(),
        uv.x,
        uv.y,
        flag(pc.are_parameters_set()),
        face_kind,
        face_index,
    ]
}

/// No geometry behind the B-rep handles (only the stored gap is read; shared with the
/// `query.brep` runner).
pub(crate) struct NoGeometry;

impl solidcore::intersect::point_class::ClassGeometry<EntityRef> for NoGeometry {
    fn curve(&self, _o: EntityRef) -> Option<&Curve> {
        None
    }
    fn surface(&self, _o: EntityRef) -> Option<&solidcore::surface::surface::Surface> {
        None
    }
    fn volume(&self, _o: EntityRef) -> Option<&solidcore::surface::volume::Volume> {
        None
    }
    fn point(&self, _o: EntityRef) -> Option<Vec3> {
        None
    }
}

/// The reference shim's `drop_trim_cache(f)` (before `Point3DClassify`):
/// `SmCacheMgr::DeleteObjectsCache(SM_OC_TRIMSRF, srf)`: the next lookup makes a cache
/// whose tree is built.
pub(crate) fn drop_trim_cache(b: &Brep, f: FaceId) -> Result<(), HarnessError> {
    if let Some(surface) = b
        .face(f)
        .map_err(|e| harness(e.to_string()))?
        .surface
        .as_ref()
    {
        surface.delete_trim_cache();
    }
    Ok(())
}

fn run_point(k: &Kernel, i: &PointInput) -> Result<Output, HarnessError> {
    let m = match own_model(&i.brep)? {
        Ok(m) => m,
        Err(o) => return Ok(o),
    };
    let Some(a) = point_args(k, &m, i)? else {
        return Ok(none_output());
    };
    let k = crate::runner_kernel();
    let mut b = m.brep;
    drop_trim_cache(&b, a.face)?;
    let mut pc = PointClassification::new(zone_tol3d(&k, i.pc_tol));
    let opts = p1::Point3dClassifyOptions {
        guess_uv: a.guess,
        tgt_loops_only: i.tgt_only,
        tgt_loops: i.has_loops.then_some(a.loops.as_slice()),
        uv_space_okay: i.uv_ok,
    };
    let r = p1::point_3d_classify(
        &k,
        &mut b,
        a.face,
        a.point,
        zone_tol3d(&k, i.src_tol),
        i.do_bnd,
        &mut pc,
        opts,
    );
    let Some(status) = status_of(&r) else {
        return Ok(r.map_or_else(|e| rust_err(&e), |()| Output::new()));
    };
    Ok(Output::new()
        .int("status", status)
        .values("pc", pc_block(&pc)))
}

// ---- EdgeCurveOnClassify --------------------------------------------------------------

fn edge_on_output(status: i64, inside: bool, problem: bool, why: i64) -> Output {
    Output::new()
        .int("status", status)
        .ints("answer", vec![i64::from(inside), i64::from(problem), why])
}

fn run_edge_on(i: &EdgeOnInput) -> Result<Output, HarnessError> {
    let m = match own_model(&i.brep)? {
        Ok(m) => m,
        Err(o) => return Ok(o),
    };
    let b = &m.brep;
    let n_edges = b.edges().len();
    let Some(f) = pick(i.face, b.faces().len()) else {
        return Ok(none_output());
    };
    if i.edge >= 0 && n_edges == 0 {
        return Ok(none_output());
    }
    let face = FaceId::from_index(f);
    let edge = (i.edge >= 0)
        .then(|| pick(i.edge as usize, n_edges).map(EdgeId::from_index))
        .flatten();
    let k = crate::runner_kernel();
    let [px, py, pz] = i.p;
    let [qx, qy, qz] = i.q;
    let line = match BSplineCurve::create_line_segment(
        u64::from(i.dim),
        Vec3::new(px, py, pz),
        Vec3::new(qx, qy, qz),
    ) {
        Ok(c) => Curve::from(c),
        Err(e) if solidcore::error::upstream_status(&e).is_some() => {
            return Ok(Output::err(format!(
                "line_segment_status_{}",
                f64::from(solidcore::error::upstream_status(&e).unwrap_or_default())
            )))
        }
        Err(e) => return Ok(rust_err(&e)),
    };
    let opts = p1::EdgeCurveOnOptions {
        uv_space_okay: i.uv_ok,
        ..p1::EdgeCurveOnOptions::new(
            i.edge_param,
            Extent1d::from_min_max(i.interval[0], i.interval[1]),
            if i.same {
                OrientType::Same
            } else {
                OrientType::Opposite
            },
            i.tol,
        )
    };
    let mut b = m.brep;
    let r = p1::edge_curve_on_classify(&k, &mut b, face, edge, &line, &opts);
    Ok(match r {
        Ok(c) => edge_on_output(0, c.inside, c.possible_problem, c.problem as i64),
        // the seeded outputs survive a failure
        Err(e) if solidcore::error::upstream_status(&e).is_some() => {
            edge_on_output(i64::from(solidcore::error::upstream_status(&e).unwrap_or_default()), true, true, 7)
        }
        Err(e) => rust_err(&e),
    })
}

// ---- curve API ------------------------------------------------------------------------------

fn curve_output(status: i32, values: [f64; 9]) -> Output {
    Output::new()
        .int("status", i64::from(status))
        .values("out", values.to_vec())
}

fn run_curve(k: &Kernel, input: &CurveInput) -> Result<Output, HarnessError> {
    // a curve kind or output mask outside the case's protocol
    if !(0..=2).contains(&input.kind) || !(0..=7).contains(&input.mask) {
        return Ok(Output::rejected("curve kind or output mask outside the case's inputs"));
    }
    let [px, py, pz, dx, dy, dz, qx, qy, qz, ex, ey, ez] = input.data;
    let p = Vec3::new(px, py, pz);
    let d = Vec3::new(dx, dy, dz);
    let q = Vec3::new(qx, qy, qz);
    let e = Vec3::new(ex, ey, ez);
    let curve: Option<Curve> = match input.kind {
        0 => None,
        1 => Some(Line::from_points(p, q, 3).into()),
        2 => Some(HermiteCurve::new(p, d, q, e, 3).into()),
        _ => return Err(harness("unknown curve kind")),
    };
    let mut values = [11., 13., 17., 19., 23., 29., 31., 37., 41.];
    match p1::evaluate_curve(k, curve.as_ref(), input.parameter.value()?) {
        Ok(result) => {
            for ((i, vector), destination) in
                result.iter().enumerate().zip(values.as_chunks_mut::<3>().0)
            {
                if input.mask & (1 << i) != 0 {
                    *destination = [vector.x, vector.y, vector.z];
                }
            }
            Ok(curve_output(0, values))
        }
        Err(SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. }) => Ok(curve_output(1007, values)),
        Err(e) if solidcore::error::upstream_status(&e).is_some() => Ok(curve_output(solidcore::error::upstream_status(&e).unwrap_or_default(), values)),
        Err(e) => Ok(rust_err(&e)),
    }
}

fn run(k: &Kernel, case: &Case) -> Result<Output, HarnessError> {
    let input = case.parse::<Input>()?;
    match input {
        Input::Box(i) => run_box(&i),
        Input::Point(i) => run_point(k, &i),
        Input::EdgeOn(i) => run_edge_on(&i),
        Input::Curve(i) => run_curve(k, &i),
    }
}

// ---- generation -------------------------------------------------------------------------------

/// The upstream `.smb` files whose faces the export carries exactly (see the
/// `query.face_p2` runner).
const EXACT_FILES: [&str; 7] = [
    "Endcap.smb",
    "Mouse.smb",
    "box_with_large_fillet.smb",
    "disk.smb",
    "ellips_ts2.smb",
    "plane_circ.smb",
    "plane_square.smb",
];

pub(crate) fn gen_face_brep(rng: &mut Rng) -> BrepIn {
    if rng.chance(0.7) {
        BrepIn::File {
            file: (*rng.choose(&EXACT_FILES).unwrap_or(&"plane_square.smb")).to_string(),
            rebuild: rng.chance(0.7),
        }
    } else {
        let s = gen_surface(rng);
        let [u0, v0, u1, v1] = domain(&s);
        let (du, dv) = (u1 - u0, v1 - v0);
        let dom = if rng.chance(0.5) {
            [u0, v0, u1, v1]
        } else {
            [
                u0 + du * rng.uniform(0.0, 0.3),
                v0 + dv * rng.uniform(0.0, 0.3),
                u1 - du * rng.uniform(0.0, 0.3),
                v1 - dv * rng.uniform(0.0, 0.3),
            ]
        };
        BrepIn::Face { surface: s, dom }
    }
}

fn to_value<T: Serialize>(x: &T) -> Option<Value> {
    serde_json::to_value(x).ok()
}

fn gen_tol(rng: &mut Rng) -> f64 {
    *rng.choose(&[1e-10, 1e-8, 1e-6, 1e-5, 1e-4, 1e-3, 1e-2])
        .unwrap_or(&1e-6)
}

fn gen_frac(rng: &mut Rng) -> f64 {
    match rng.below(8) {
        0 => 0.0,
        1 => 1.0,
        2 => 0.5,
        3 => rng.uniform(-0.3, 0.0),
        4 => rng.uniform(1.0, 1.3),
        _ => rng.unit(),
    }
}

fn gen_offset(rng: &mut Rng) -> [f64; 3] {
    let scale = *rng
        .choose(&[0.0, 0.0, 1e-12, 1e-9, 1e-7, 1e-5, 1e-3, 0.1, 10.0])
        .unwrap_or(&0.0);
    [
        rng.uniform(-1.0, 1.0) * scale,
        rng.uniform(-1.0, 1.0) * scale,
        rng.uniform(-1.0, 1.0) * scale,
    ]
}

fn gen_box(rng: &mut Rng) -> Option<Value> {
    let brep = if rng.chance(0.6) {
        gen_face_brep(rng)
    } else {
        gen_brep(rng)
    };
    let tight = rng.chance(0.15);
    to_value(&BoxInput {
        brep: to_value(&brep)?,
        target: rng.below(3) as u8,
        index: rng.below(1 << 20) as usize,
        tight,
        use_default: rng.chance(0.3),
    })
}

fn gen_point(rng: &mut Rng) -> Option<Value> {
    let brep = gen_face_brep(rng);
    let guess = match rng.below(4) {
        0 => Some(Guess { du: 0.0, dv: 0.0 }),
        1 => Some(Guess {
            du: rng.uniform(-0.1, 0.1),
            dv: rng.uniform(-0.1, 0.1),
        }),
        _ => None,
    };
    let has_loops = rng.chance(0.2);
    to_value(&PointInput {
        brep: to_value(&brep)?,
        face: rng.below(1 << 20) as usize,
        u: gen_frac(rng),
        v: gen_frac(rng),
        offset: gen_offset(rng),
        src_tol: gen_tol(rng),
        do_bnd: rng.chance(0.5),
        guess,
        tgt_only: rng.chance(0.2),
        has_loops,
        loops: (0..rng.below(3))
            .map(|_| rng.below(1 << 20) as usize)
            .collect(),
        uv_ok: rng.chance(0.8),
        pc_tol: gen_tol(rng),
    })
}

fn gen_edge_on(rng: &mut Rng) -> Option<Value> {
    let brep = if rng.chance(0.8) {
        gen_face_brep(rng)
    } else {
        gen_brep(rng)
    };
    let dim = if rng.chance(0.5) { 2 } else { 3 };
    let pt = |rng: &mut Rng| {
        [
            rng.uniform(-2.0, 2.0),
            rng.uniform(-2.0, 2.0),
            rng.uniform(-2.0, 2.0),
        ]
    };
    let (p, q) = (pt(rng), pt(rng));
    to_value(&EdgeOnInput {
        brep: to_value(&brep)?,
        face: rng.below(1 << 20) as usize,
        edge: if rng.chance(0.1) {
            -1
        } else {
            rng.below(1 << 20) as i64
        },
        dim,
        p,
        q,
        edge_param: rng.uniform(0.0, 1.0),
        interval: [0.0, 1.0],
        same: rng.chance(0.5),
        tol: gen_tol(rng),
        uv_ok: rng.chance(0.8),
    })
}

fn gen_curve(rng: &mut Rng) -> Option<Value> {
    let scale = match rng.below(5) {
        0 => 1e-200,
        1 => 1e-6,
        2 => 1.0,
        3 => 1e6,
        _ => 1e100,
    };
    let mut data = [0.0; 12];
    for item in &mut data {
        *item = rng.uniform(-100.0, 100.0) * scale;
    }
    to_value(&CurveInput {
        kind: 1 + rng.below(2) as i32,
        data,
        parameter: Parameter::Number(rng.unit()),
        mask: 1 + rng.below(7) as i32,
    })
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "query.face_p1"
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        default_cases(
            self,
            &CaseContext {
                seeds: ctx.seeds.max(MIN_GENERATED),
                ..ctx.clone()
            },
        )
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        let k = &crate::runner_kernel();
        run(k, case)
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        match rng.below(10) {
            0 | 1 => gen_curve(rng),
            2..=4 => gen_box(rng),
            5..=8 => gen_point(rng),
            _ => gen_edge_on(rng),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The nightly fuzz00201 input (`tests/fuzz_corpus/query.face_p1.json`): a tight face
    /// box on a B-spline face with a control point of 1e300.
    fn fuzz00201() -> BoxInput {
        let corpus: Value = serde_json::from_str(include_str!("../included/fuzz_corpus/query.face_p1.json"))
        .expect("corpus parses");
        let inputs = corpus["cases"][0]["inputs"].clone();
        serde_json::from_value(inputs).expect("a box input")
    }

    /// HANG-29: the upstream tight box does not return on this face (from 1e155; the
    /// classifications from 1e153); the Rust kernel refuses the face at the query's
    /// entry. Without the kernel guard the Rust side returns a box after an 18-31 s run
    /// instead.
    #[test]
    fn fuzz00201_huge_control_point_is_refused() {
        let input = fuzz00201();
        assert!(input.tight);
        let rust = run_box(&input).expect("the Rust side runs");
        let text = format!("{rust:?}");
        assert!(text.contains("HANG-29") && text.contains("invalid input"), "rust: {text}");
    }
}
