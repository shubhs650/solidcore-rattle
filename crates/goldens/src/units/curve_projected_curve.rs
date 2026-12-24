// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `curve.projected_curve`: `SmProjectedCurve`, a parallel,
//! perspective or rotation projection of a B-spline or Hermite base curve.
//!
//! Ported from upstream `source/SMLib/src/SmProjectedCurve.cpp`; checked against its
//! golden. Rust: `solidcore::curve::projected_curve` (through
//! `solidcore::curve::curve::Curve` for the same methods).
//!
//! A case is a projected curve `pc` (`curve`: `{"bspline": {dim, oob, cpts, p, u}}` with
//! control points as stored `[x, y, z, w]`, or `{"hermite": {dim, p1, d1, p2, d2}}`; `ctor`
//! 0 = constructor, 1 = `SetCanonical`; optional `point`, `vec`, `aux`; `ptype` the
//! `SmProjectionType`; `owns` the ownership `SmBoolean`) and an `op`. `read_db` has no
//! `pc`: its stream is written by the runner from the projection data and a base curve, in
//! ASCII or binary, for a database version. The Rust side produces a flat record; the
//! runner reports its first entry as the `status` int (`0` = `SM_SUCCESS`, else the
//! `SmStatus`; `1007` for a Rust `InvalidInput`, `-1` for a Rust error upstream cannot
//! produce) and the rest as the `out` values.
//!
//! `Copy` reports whether the copy shares the base curve (upstream: the pointer is
//! shared exactly when it is not owned; the port always copies it, so the Rust side
//! reports "not owned").
//!
//! `clone_ctor` is the copy constructor itself, not the virtual `Copy`: the projected
//! curve is built with the constructor (only `ctor` 0: `SetCanonical` would copy the
//! base curve first), moved into a [`Curve`] and cloned, then the copy and the
//! original are read through the curve object. It reports the copy's state, whether
//! the base curve is borrowed (upstream: the shared pointer), `copy == original`, the
//! copy's `EvaluatePoint` at the middle of the original's natural interval and the
//! copy's unique knots and multiplicities: a borrowed copy keeps a base curve's raw
//! near-coincident knots distinct, an owned copy's knot fix-up merges them. An owned
//! or unsure Hermite base (no `Copy`: upstream leaves a null base curve) is outside
//! the operation's defined domain and is rejected by the native side, so the case is
//! never compared; a borrowed Hermite base is valid.

use std::fmt::Write as _;

use serde_json::Value;

use solidcore::curve::curve::p2::{Curve, CurveKind};
use solidcore::curve::hermite_curve::HermiteCurve;
use solidcore::curve::projected_curve::{OwnsCurve, ProjectedCurve};
use solidcore::geom::assert_array::{AssertArray, ObjectKey};
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, ProjectionType};
use solidcore::nurbs::b_spline_curve_n_lib::TrimMode;
use solidcore::nurbs::math::{NOW, NOZ};
use solidcore::nurbs::nurbs_crv::allocate_nurb_curve;
use solidcore::topology::brep::validation::curve_assert_valid;
use solidcore::topology::database_io::{DatabaseReader, FileType};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::cases::contract::{self as contract, Limits};
use crate::runner::default_cases;
use crate::util::assert_reports::put_assert_reports;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 2500;

/// `curve.projected_curve` runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

/// `SmCurve_TYPE`, `SmProjectedCurve_TYPE`, `SmBSplineCurve_TYPE`,
/// `SmOffsetCurve_TYPE`, two base types and an unrelated one (`IsKindOf` probes).
const KINDS: [i64; 7] = [14001, 14037, 14033, 14036, 12060, 12000, 1];

// ---- inputs -----------------------------------------------------------------------

#[derive(Debug, Clone)]
struct BSplineIn {
    dim: u64,
    oob: bool,
    cpts: Vec<[f64; 4]>,
    p: usize,
    u: Vec<f64>,
    /// Knots written back over the curve's own NURB after construction, undoing the
    /// constructor's knot fix-up (curve block kind `2`). Omitted when false, so
    /// existing case identities are unchanged.
    raw_knots: bool,
}

impl ::serde::Serialize for BSplineIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BSplineIn", 5 + usize::from(!std::ops::Not::not(&self.raw_knots)))?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("oob", &self.oob)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("u", &self.u)?;
        if !std::ops::Not::not(&self.raw_knots) {
            __state.serialize_field("raw_knots", &self.raw_knots)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BSplineIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "oob", "cpts", "p", "u", "raw_knots"];
        let mut dim = None;
        let mut oob = None;
        let mut cpts = None;
        let mut p = None;
        let mut u = None;
        let mut raw_knots = None;
        for __entry in ::serde::de::fields(__content, "struct BSplineIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "oob" => ::serde::de::set(&mut oob, "oob", __value)?,
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                "raw_knots" => ::serde::de::set(&mut raw_knots, "raw_knots", __value)?,
                _ => {}
            }
        }
        Ok(BSplineIn {
            dim: ::serde::de::required(dim, "dim")?,
            oob: oob.unwrap_or_default(),
            cpts: ::serde::de::required(cpts, "cpts")?,
            p: ::serde::de::required(p, "p")?,
            u: ::serde::de::required(u, "u")?,
            raw_knots: raw_knots.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "oob", "cpts", "p", "u", "raw_knots"]))
    }
}

#[derive(Debug, Clone)]
struct HermiteIn {
    dim: u64,
    p1: [f64; 3],
    d1: [f64; 3],
    p2: [f64; 3],
    d2: [f64; 3],
}

impl ::serde::Serialize for HermiteIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("HermiteIn", 5)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("p1", &self.p1)?;
        __state.serialize_field("d1", &self.d1)?;
        __state.serialize_field("p2", &self.p2)?;
        __state.serialize_field("d2", &self.d2)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for HermiteIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "p1", "d1", "p2", "d2"];
        let mut dim = None;
        let mut p1 = None;
        let mut d1 = None;
        let mut p2 = None;
        let mut d2 = None;
        for __entry in ::serde::de::fields(__content, "struct HermiteIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "p1" => ::serde::de::set(&mut p1, "p1", __value)?,
                "d1" => ::serde::de::set(&mut d1, "d1", __value)?,
                "p2" => ::serde::de::set(&mut p2, "p2", __value)?,
                "d2" => ::serde::de::set(&mut d2, "d2", __value)?,
                _ => {}
            }
        }
        Ok(HermiteIn {
            dim: ::serde::de::required(dim, "dim")?,
            p1: ::serde::de::required(p1, "p1")?,
            d1: ::serde::de::required(d1, "d1")?,
            p2: ::serde::de::required(p2, "p2")?,
            d2: ::serde::de::required(d2, "d2")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "p1", "d1", "p2", "d2"]))
    }
}

#[derive(Debug, Clone)]
enum CurveIn {
    Bspline(BSplineIn),
    Hermite(HermiteIn),
}

impl ::serde::Serialize for CurveIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CurveIn::Bspline(__field0) => __serializer.serialize_newtype_variant("CurveIn", 0, "bspline", __field0),
            CurveIn::Hermite(__field0) => __serializer.serialize_newtype_variant("CurveIn", 1, "hermite", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CurveIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["bspline", "hermite"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "bspline" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Bspline(::serde::Deserialize::from_content(__content)?))
            }
            "hermite" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Hermite(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

#[derive(Debug, Clone)]
struct PcIn {
    curve: CurveIn,
    ctor: u8,
    point: Option<[f64; 3]>,
    vec: Option<[f64; 3]>,
    aux: Option<[f64; 3]>,
    ptype: u8,
    owns: u8,
}

impl ::serde::Serialize for PcIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("PcIn", 7)?;
        __state.serialize_field("curve", &self.curve)?;
        __state.serialize_field("ctor", &self.ctor)?;
        __state.serialize_field("point", &self.point)?;
        __state.serialize_field("vec", &self.vec)?;
        __state.serialize_field("aux", &self.aux)?;
        __state.serialize_field("ptype", &self.ptype)?;
        __state.serialize_field("owns", &self.owns)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for PcIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["curve", "ctor", "point", "vec", "aux", "ptype", "owns"];
        let mut curve = None;
        let mut ctor = None;
        let mut point = None;
        let mut vec = None;
        let mut aux = None;
        let mut ptype = None;
        let mut owns = None;
        for __entry in ::serde::de::fields(__content, "struct PcIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                "ctor" => ::serde::de::set(&mut ctor, "ctor", __value)?,
                "point" => ::serde::de::set(&mut point, "point", __value)?,
                "vec" => ::serde::de::set(&mut vec, "vec", __value)?,
                "aux" => ::serde::de::set(&mut aux, "aux", __value)?,
                "ptype" => ::serde::de::set(&mut ptype, "ptype", __value)?,
                "owns" => ::serde::de::set(&mut owns, "owns", __value)?,
                _ => {}
            }
        }
        Ok(PcIn {
            curve: ::serde::de::required(curve, "curve")?,
            ctor: ctor.unwrap_or_default(),
            point: point.unwrap_or_default(),
            vec: vec.unwrap_or_default(),
            aux: aux.unwrap_or_default(),
            ptype: ::serde::de::required(ptype, "ptype")?,
            owns: owns.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["curve", "ctor", "point", "vec", "aux", "ptype", "owns"]))
    }
}

#[derive(Debug, Clone)]
struct DbIn {
    version: u64,
    binary: bool,
    point: [f64; 3],
    vec: [f64; 3],
    aux: [f64; 3],
    ptype: u64,
    /// Type code written for the base curve (default: its own).
    base_type: Option<i64>,
    curve: CurveIn,
}

impl ::serde::Serialize for DbIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("DbIn", 8)?;
        __state.serialize_field("version", &self.version)?;
        __state.serialize_field("binary", &self.binary)?;
        __state.serialize_field("point", &self.point)?;
        __state.serialize_field("vec", &self.vec)?;
        __state.serialize_field("aux", &self.aux)?;
        __state.serialize_field("ptype", &self.ptype)?;
        __state.serialize_field("base_type", &self.base_type)?;
        __state.serialize_field("curve", &self.curve)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for DbIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["version", "binary", "point", "vec", "aux", "ptype", "base_type", "curve"];
        let mut version = None;
        let mut binary = None;
        let mut point = None;
        let mut vec = None;
        let mut aux = None;
        let mut ptype = None;
        let mut base_type = None;
        let mut curve = None;
        for __entry in ::serde::de::fields(__content, "struct DbIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "version" => ::serde::de::set(&mut version, "version", __value)?,
                "binary" => ::serde::de::set(&mut binary, "binary", __value)?,
                "point" => ::serde::de::set(&mut point, "point", __value)?,
                "vec" => ::serde::de::set(&mut vec, "vec", __value)?,
                "aux" => ::serde::de::set(&mut aux, "aux", __value)?,
                "ptype" => ::serde::de::set(&mut ptype, "ptype", __value)?,
                "base_type" => ::serde::de::set(&mut base_type, "base_type", __value)?,
                "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                _ => {}
            }
        }
        Ok(DbIn {
            version: ::serde::de::required(version, "version")?,
            binary: ::serde::de::required(binary, "binary")?,
            point: ::serde::de::required(point, "point")?,
            vec: ::serde::de::required(vec, "vec")?,
            aux: ::serde::de::required(aux, "aux")?,
            ptype: ::serde::de::required(ptype, "ptype")?,
            base_type: base_type.unwrap_or_default(),
            curve: ::serde::de::required(curve, "curve")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["version", "binary", "point", "vec", "aux", "ptype", "base_type", "curve"]))
    }
}

#[derive(Debug, Clone)]
enum OpIn {
    State,
    MakeOrtho,
    Eval {
        t: f64,
        n: usize,
        left: bool,
        nonzero: bool,
    },
    EvalPoint {
        t: f64,
    },
    Knots {
        ivl: Option<[f64; 2]>,
    },
    Continuities {
        angle: f64,
    },
    EditParam {
        a: f64,
        b: f64,
    },
    Reverse {
        a: f64,
        b: f64,
    },
    Trim {
        a: f64,
        b: f64,
        mode: u8,
    },
    Transform {
        o: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        scale: Option<[f64; 3]>,
    },
    Copy,
    /// The copy constructor (`Clone`), not the virtual `Copy`: the input curve moves
    /// into a `Curve` and the `Curve`'s `Clone` is the operation under test, so no
    /// step before it copies the base curve.
    CloneCtor,
    Equal {
        other: Option<PcIn>,
    },
    Ends,
    /// `AssertValid` at `level` (0..2, 4 = `SM_LEVEL_GIVEN`), with or without a
    /// report list; the reports as `crate::util::assert_reports` writes them.
    AssertValid {
        level: u8,
        list: bool,
    },
    ReadDb(DbIn),
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::State => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"state")?;
                __state.end()
            }
            OpIn::MakeOrtho => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"make_ortho")?;
                __state.end()
            }
            OpIn::Eval { t, n, left, nonzero } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"eval")?;
                __state.serialize_field("t", t)?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("left", left)?;
                __state.serialize_field("nonzero", nonzero)?;
                __state.end()
            }
            OpIn::EvalPoint { t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"eval_point")?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            OpIn::Knots { ivl } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"knots")?;
                __state.serialize_field("ivl", ivl)?;
                __state.end()
            }
            OpIn::Continuities { angle } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"continuities")?;
                __state.serialize_field("angle", angle)?;
                __state.end()
            }
            OpIn::EditParam { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"edit_param")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::Reverse { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"reverse")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            OpIn::Trim { a, b, mode } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"trim")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("mode", mode)?;
                __state.end()
            }
            OpIn::Transform { o, x, y, scale } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 5)?;
                __state.serialize_field("op", &"transform")?;
                __state.serialize_field("o", o)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.serialize_field("scale", scale)?;
                __state.end()
            }
            OpIn::Copy => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"copy")?;
                __state.end()
            }
            OpIn::CloneCtor => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"clone_ctor")?;
                __state.end()
            }
            OpIn::Equal { other } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 2)?;
                __state.serialize_field("op", &"equal")?;
                __state.serialize_field("other", other)?;
                __state.end()
            }
            OpIn::Ends => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 1)?;
                __state.serialize_field("op", &"ends")?;
                __state.end()
            }
            OpIn::AssertValid { level, list } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 3)?;
                __state.serialize_field("op", &"assert_valid")?;
                __state.serialize_field("level", level)?;
                __state.serialize_field("list", list)?;
                __state.end()
            }
            OpIn::ReadDb(__field0) => ::serde::__private::serialize_tagged_newtype(__serializer, "OpIn", "ReadDb", "op", "read_db", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["state", "make_ortho", "eval", "eval_point", "knots", "continuities", "edit_param", "reverse", "trim", "transform", "copy", "clone_ctor", "equal", "ends", "assert_valid", "read_db"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "state" => Ok(OpIn::State),
            "make_ortho" => Ok(OpIn::MakeOrtho),
            "eval" => {
                const __FIELDS: &[&str] = &["t", "n", "left", "nonzero"];
                let mut t = None;
                let mut n = None;
                let mut left = None;
                let mut nonzero = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Eval", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "left" => ::serde::de::set(&mut left, "left", __value)?,
                        "nonzero" => ::serde::de::set(&mut nonzero, "nonzero", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Eval {
                    t: ::serde::de::required(t, "t")?,
                    n: ::serde::de::required(n, "n")?,
                    left: ::serde::de::required(left, "left")?,
                    nonzero: ::serde::de::required(nonzero, "nonzero")?,
                })
            }
            "eval_point" => {
                const __FIELDS: &[&str] = &["t"];
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EvalPoint", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EvalPoint {
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "knots" => {
                const __FIELDS: &[&str] = &["ivl"];
                let mut ivl = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Knots", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Knots {
                    ivl: ::serde::de::required(ivl, "ivl")?,
                })
            }
            "continuities" => {
                const __FIELDS: &[&str] = &["angle"];
                let mut angle = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Continuities", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "angle" => ::serde::de::set(&mut angle, "angle", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Continuities {
                    angle: ::serde::de::required(angle, "angle")?,
                })
            }
            "edit_param" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::EditParam", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::EditParam {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "reverse" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Reverse", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Reverse {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "trim" => {
                const __FIELDS: &[&str] = &["a", "b", "mode"];
                let mut a = None;
                let mut b = None;
                let mut mode = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Trim", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "mode" => ::serde::de::set(&mut mode, "mode", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Trim {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                    mode: ::serde::de::required(mode, "mode")?,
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
                    scale: ::serde::de::required(scale, "scale")?,
                })
            }
            "copy" => Ok(OpIn::Copy),
            "clone_ctor" => Ok(OpIn::CloneCtor),
            "equal" => {
                const __FIELDS: &[&str] = &["other"];
                let mut other = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Equal", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "other" => ::serde::de::set(&mut other, "other", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Equal {
                    other: ::serde::de::required(other, "other")?,
                })
            }
            "ends" => Ok(OpIn::Ends),
            "assert_valid" => {
                const __FIELDS: &[&str] = &["level", "list"];
                let mut level = None;
                let mut list = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::AssertValid", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "level" => ::serde::de::set(&mut level, "level", __value)?,
                        "list" => ::serde::de::set(&mut list, "list", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::AssertValid {
                    level: ::serde::de::required(level, "level")?,
                    list: ::serde::de::required(list, "list")?,
                })
            }
            "read_db" => {
                Ok(OpIn::ReadDb(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    pc: Option<PcIn>,
    op: OpIn,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeMap as _;
        let mut __state = __serializer.serialize_map(None)?;
        __state.serialize_entry(&"pc", &self.pc)?;
        {
            ::serde::Serialize::serialize(&self.op, ::serde::__private::FlatSerializer(&mut __state))?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["pc"];
        let mut pc = None;
        let mut __rest: Vec<(String, ::serde::de::Content)> = Vec::new();
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "pc" => ::serde::de::set(&mut pc, "pc", __value)?,
                _ => __rest.push((__key, __value.held())),
            }
        }
        let op = ::serde::Deserialize::from_flat(&mut __rest).map_err(::serde::de::ContentError::buffered)?;
        Ok(Inputs {
            pc: pc.unwrap_or_default(),
            op,
        })
    }
}

// ---- database streams -------------------------------------------------------------

fn bspline_text(b: &BSplineIn) -> String {
    let n = b.cpts.len().saturating_sub(1);
    let rat = b.cpts.first().is_some_and(|c| c[3] != NOW);
    let two_d = b.cpts.first().is_some_and(|c| c[2] == NOZ);
    let mut s = format!(
        "{}\n{}\n{}\n{}\n1\n6\n",
        n,
        b.p,
        i32::from(rat),
        if two_d { 2 } else { 3 }
    );
    for c in &b.cpts {
        let mut vals = vec![c[0], c[1]];
        if !two_d {
            vals.push(c[2]);
        }
        if rat {
            vals.push(c[3]);
        }
        let t: Vec<String> = vals.iter().map(|x| format!("{x:.17e}")).collect();
        s.push_str(&t.join(" "));
        s.push('\n');
    }
    for k in &b.u {
        let _ = writeln!(s, "{k:.17e}");
    }
    s
}

fn bspline_bin(o: &mut Vec<u8>, b: &BSplineIn) {
    let n = b.cpts.len().saturating_sub(1) as i64;
    let rat = b.cpts.first().is_some_and(|c| c[3] != NOW);
    let two_d = b.cpts.first().is_some_and(|c| c[2] == NOZ);
    o.extend(n.to_ne_bytes());
    o.extend((b.p as i16).to_ne_bytes());
    o.extend(i16::from(rat).to_ne_bytes());
    o.extend((if two_d { 2i16 } else { 3 }).to_ne_bytes());
    o.extend(1i64.to_ne_bytes());
    o.extend(6i64.to_ne_bytes());
    for c in &b.cpts {
        let mut vals = vec![c[0], c[1]];
        if !two_d {
            vals.push(c[2]);
        }
        if rat {
            vals.push(c[3]);
        }
        for v in vals {
            o.extend(v.to_ne_bytes());
        }
    }
    for k in &b.u {
        o.extend(k.to_ne_bytes());
    }
}

/// `SmHermiteCurve::WriteToDB` data: P1 D1 P2 D2 and the power basis C D.
fn hermite_vectors(h: &HermiteIn) -> [Vec3; 6] {
    let c = HermiteCurve::new(v3(h.p1), v3(h.d1), v3(h.p2), v3(h.d2), 3);
    let (pc, pd) = c.power_basis();
    [v3(h.p1), v3(h.d1), v3(h.p2), v3(h.d2), pc, pd]
}

/// The stream `SmProjectedCurve::WriteToDB` writes for `d` (the base curve as written
/// by its own writer).
fn db_bytes(d: &DbIn) -> Vec<u8> {
    let with_aux = d.version > 34;
    let (own_type, dim) = match &d.curve {
        CurveIn::Bspline(b) => (14033, b.dim),
        CurveIn::Hermite(h) => (14034, h.dim),
    };
    let base_type = d.base_type.unwrap_or(own_type);
    if d.binary {
        let mut o = Vec::new();
        let mut vs = vec![d.point, d.vec];
        if with_aux {
            vs.push(d.aux);
        }
        for v in vs {
            for x in v {
                o.extend(x.to_ne_bytes());
            }
        }
        o.extend(d.ptype.to_ne_bytes());
        o.extend(base_type.to_ne_bytes());
        o.extend(dim.to_ne_bytes());
        match &d.curve {
            CurveIn::Bspline(b) => bspline_bin(&mut o, b),
            CurveIn::Hermite(h) => {
                for v in hermite_vectors(h) {
                    for x in [v.x, v.y, v.z] {
                        o.extend(x.to_ne_bytes());
                    }
                }
            }
        }
        o
    } else {
        let mut s = String::new();
        let mut vs = vec![d.point, d.vec];
        if with_aux {
            vs.push(d.aux);
        }
        for v in vs {
            let _ = writeln!(
                s,
                "{:.17e} {:.17e} {:.17e} SmProjectedCurve data",
                v[0], v[1], v[2]
            );
        }
        let _ = writeln!(s, "{} SmProjectedCurve Projection Type", d.ptype);
        s.push_str(" ProjectedCurve->ProjectedCurve \n");
        let _ = writeln!(s, "Object Type {base_type}");
        let _ = writeln!(s, "Curve Dim {dim}");
        match &d.curve {
            CurveIn::Bspline(b) => s.push_str(&bspline_text(b)),
            CurveIn::Hermite(h) => {
                for v in hermite_vectors(h) {
                    let _ = writeln!(s, "{:.17e} {:.17e} {:.17e}", v.x, v.y, v.z);
                }
            }
        }
        s.into_bytes()
    }
}

// ---- C++ input --------------------------------------------------------------------

fn b(x: bool) -> f64 {
    f64::from(u8::from(x))
}

fn to_output(flat: &[f64]) -> Output {
    let status = flat.first().copied().unwrap_or(f64::NAN);
    let rest = flat.get(1..).unwrap_or(&[]).to_vec();
    Output::new()
        .ints("status", vec![status as i64])
        .values("out", rest)
}

// ---- input contract ---------------------------------------------------------------

/// The curve block bounds of the C++ reference wrapper.
const LIMITS: Limits = Limits {
    max_index: 512,
    max_degree: 9,
    max_coord: 1e6,
};
/// How far outside its domain, in domain lengths, a curve is evaluated.
const MAX_REL_DIST: f64 = 4.0;
/// The longest database record.
const MAX_DB_BYTES: usize = 1 << 16;
/// The highest derivative order evaluated.
const MAX_DERIVS: usize = 3;

fn vec3(v: &[f64; 3]) -> bool {
    contract::vec3(v, LIMITS.max_coord)
}

/// A projected curve that keeps the contract: its base curve's domain, whether the base is
/// a Hermite curve with a 3D component above `1e16`, its projection type and owner flag.
#[derive(Debug, Clone, Copy)]
struct Block {
    a: f64,
    b: f64,
    hermite: bool,
    hermite_big: bool,
    ptype: u8,
    owns: u8,
}

/// The base curve as the shared curve contract takes it, a constructor 0 or 1, finite
/// optional vectors, a projection type up to 3 and an owner flag up to 2.
fn block(pc: &PcIn) -> Option<Block> {
    let max = LIMITS.max_coord;
    let (a, b, hermite, hermite_big) = match &pc.curve {
        CurveIn::Bspline(bs) => {
            let s = contract::bspline(&bs.cpts, bs.p, &bs.u, &LIMITS)?;
            ((2..=3).contains(&bs.dim)).then_some((s.a, s.b, false, false))?
        }
        CurveIn::Hermite(h) => {
            let vs = [h.p1, h.d1, h.p2, h.d2];
            let big = h.dim == 3 && vs.iter().flatten().any(|c| c.abs() > 1e16);
            ((2..=3).contains(&h.dim) && contract::hermite([&h.p1, &h.d1, &h.p2, &h.d2], max))
                .then_some((0.0, 1.0, true, big))?
        }
    };
    let vectors = [pc.point, pc.vec, pc.aux]
        .iter()
        .all(|v| vec3(&v.unwrap_or([0.0; 3])));
    (pc.ctor <= 1 && vectors && pc.ptype <= 3 && pc.owns <= 2).then_some(Block {
        a,
        b,
        hermite,
        hermite_big,
        ptype: pc.ptype,
        owns: pc.owns,
    })
}

/// Whether a case keeps the input contract ported from the reference's wrapper (and the
/// runner's encoder): a record of a projection type in `SmProjectionType` (a larger one is
/// undefined upstream), a version up to 1000 and at most [`MAX_DB_BYTES`] bytes; a
/// projected curve for every other op as [`block`] takes it, parameters within
/// [`MAX_REL_DIST`] domain lengths, derivative orders up to [`MAX_DERIVS`], a positive
/// continuity angle, the copy constructor only on constructor 0 and never on an owned or
/// unsure Hermite base, no `AssertValid` test level 3, and no report list for a Hermite
/// base above `1e16` outside projection type 3.
fn keeps_contract(i: &Inputs) -> bool {
    if let OpIn::ReadDb(d) = &i.op {
        return d.ptype <= 3 && d.version <= 1000 && db_bytes(d).len() <= MAX_DB_BYTES;
    }
    let Some(pc) = i.pc.as_ref() else {
        return false;
    };
    let Some(c) = block(pc) else {
        return false;
    };
    let param = |t: f64| {
        let far = MAX_REL_DIST * (c.b - c.a);
        contract::finite(t, LIMITS.max_coord) && t >= c.a - far && t <= c.b + far
    };
    match &i.op {
        OpIn::State | OpIn::MakeOrtho | OpIn::Copy | OpIn::Ends | OpIn::ReadDb(_) => true,
        OpIn::CloneCtor => pc.ctor == 0 && !(c.owns != 0 && c.hermite),
        OpIn::Eval { t, n, .. } => param(*t) && *n <= MAX_DERIVS,
        OpIn::EvalPoint { t } => param(*t),
        OpIn::Knots { ivl } => ivl.unwrap_or([0.0, 0.0]).iter().all(|&t| param(t)),
        OpIn::Continuities { angle } => contract::finite(*angle, LIMITS.max_coord) && *angle > 0.0,
        OpIn::EditParam { a, b } | OpIn::Reverse { a, b } => param(*a) && param(*b),
        OpIn::Trim { a, b, mode } => param(*a) && param(*b) && *mode <= 2,
        OpIn::Transform { o, x, y, scale } => [o, x, y, &scale.unwrap_or([0.0; 3])]
            .iter()
            .all(|v| vec3(v)),
        OpIn::Equal { other } => other.as_ref().is_none_or(|o| block(o).is_some()),
        OpIn::AssertValid { level, list } => {
            *level <= 4 && *level != 3 && !(*list && c.ptype != 3 && c.hermite_big)
        }
    }
}

// ---- Rust side --------------------------------------------------------------------

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::from_array(p)
}

fn build_curve(c: &CurveIn) -> Result<Curve, HarnessError> {
    match c {
        CurveIn::Bspline(bs) => {
            let n = bs
                .cpts
                .len()
                .checked_sub(1)
                .ok_or_else(|| harness("no points"))?;
            let m =
                bs.u.len()
                    .checked_sub(1)
                    .ok_or_else(|| harness("no knots"))?;
            let mut cur =
                allocate_nurb_curve(n, bs.p, m).map_err(|e| harness(format!("curve: {e}")))?;
            for (d, s) in cur.cpts_mut().iter_mut().zip(&bs.cpts) {
                d.x = s[0];
                d.y = s[1];
                d.z = s[2];
                d.w = s[3];
            }
            cur.knots_mut().copy_from_slice(&bs.u);
            let mut c = BSplineCurve::from_nurb(cur, bs.dim, false);
            if bs.raw_knots {
                // undo the constructor's fix-up, as the shim does
                c.get_or_create_gw_nurb()
                    .map_err(|e| harness(format!("curve: {e}")))?
                    .knots_mut()
                    .copy_from_slice(&bs.u);
            }
            c.set_out_of_bounds_enabled(bs.oob);
            Ok(Curve::from(c))
        }
        CurveIn::Hermite(h) => Ok(Curve::from(HermiteCurve::new(
            v3(h.p1),
            v3(h.d1),
            v3(h.p2),
            v3(h.d2),
            h.dim,
        ))),
    }
}

fn ptype_of(t: u64) -> ProjectionType {
    match t {
        0 => ProjectionType::Parallel,
        1 => ProjectionType::Perspective,
        2 => ProjectionType::Rotation,
        _ => ProjectionType::Unknown,
    }
}

fn owns_of(o: u8) -> OwnsCurve {
    match o {
        1 => OwnsCurve::Yes,
        2 => OwnsCurve::Unsure,
        _ => OwnsCurve::No,
    }
}

/// `CloneCtor` builds the projected curve with the constructor only: `build`'s
/// `SetCanonical` path copies the base curve first, which would fix up raw knots
/// before the operation under test.
fn clone_ctor_ctor0(pc: &PcIn) -> Result<(), HarnessError> {
    if pc.ctor != 0 {
        return Err(harness(
            "clone_ctor: ctor 1 copies the base curve before the clone",
        ));
    }
    Ok(())
}

/// The projected curve of `pc` and the status of its construction.
fn build(pc: &PcIn) -> Result<(ProjectedCurve, f64), HarnessError> {
    let base = build_curve(&pc.curve)?;
    let ptype = ptype_of(u64::from(pc.ptype));
    let owns = owns_of(pc.owns);
    if pc.ctor == 0 {
        Ok((
            ProjectedCurve::new(
                base,
                pc.point.map(v3),
                pc.vec.map(v3),
                pc.aux.map(v3),
                ptype,
                owns,
            )
            .map_err(|e| HarnessError::new(e.to_string()))?,
            0.0,
        ))
    } else {
        // an empty curve (`SmProjectedCurve()`), then SetCanonical
        let mut c = ProjectedCurve::new(
            base.clone(),
            None,
            None,
            None,
            ProjectionType::Unknown,
            OwnsCurve::No,
        )
        .map_err(|e| HarnessError::new(e.to_string()))?;
        let undef = Vec3::UNDEF;
        let st = match c.set_canonical(
            base,
            pc.point.map_or(undef, v3),
            pc.vec.map_or(undef, v3),
            pc.aux.map_or(undef, v3),
            ptype,
            owns,
        ) {
            Ok(()) => 0.0,
            Err(e) => status(&e),
        };
        Ok((c, st))
    }
}

fn pv(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn base_state(o: &mut Vec<f64>, c: &Curve) -> Result<(), HarnessError> {
    match c.kind() {
        CurveKind::BSpline(bs) => {
            o.extend([0.0, bs.dim() as f64]);
            match bs.gw_nurb() {
                None => o.push(-1.0),
                Some(cur) => {
                    o.extend([cur.n() as f64, cur.degree() as f64, cur.m() as f64]);
                    for p in cur.cpts() {
                        o.extend([p.x, p.y, p.z, p.w]);
                    }
                    o.extend_from_slice(cur.knots());
                }
            }
        }
        CurveKind::Hermite(h) => {
            o.extend([1.0, h.dim() as f64]);
            let a = h
                .evaluate(0.0, 1, false)
                .map_err(|e| harness(e.to_string()))?;
            let e = h
                .evaluate(1.0, 1, false)
                .map_err(|e| harness(e.to_string()))?;
            for v in a.iter().take(2).chain(e.iter().take(2)) {
                pv(o, *v);
            }
        }
        _ => o.push(-1.0),
    }
    Ok(())
}

fn state(o: &mut Vec<f64>, c: &ProjectedCurve) -> Result<(), HarnessError> {
    pv(o, c.proj_point());
    pv(o, c.proj_vec());
    pv(o, c.aux_data());
    o.push(f64::from(c.proj_type() as i32));
    o.push(f64::from(c.owns_curve() as i32));
    base_state(o, c.curve())
}

/// The `SmStatus` of a Rust error; `1007` for `InvalidInput`, `-1` for one upstream
/// cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        e if solidcore::error::nurbs::upstream_status(e).is_some() => {
            f64::from(solidcore::error::nurbs::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

/// Evaluates `r`: `Ok(v)`, or records the status (or returns the deferral).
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

/// The status of `r` (`0` on success), or the deferral.
fn st_of(r: solidcore::Result<()>) -> Result<f64, Box<Output>> {
    match r {
        Ok(()) => Ok(0.0),
        Err(e) => match Output::unported(&e) {
            Some(d) => Err(Box::new(d)),
            None => Ok(status(&e)),
        },
    }
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let mut o: Vec<f64> = Vec::new();
    if let OpIn::ReadDb(d) = &i.op {
        let mut db = DatabaseReader::new();
        db.open_for_read(
            db_bytes(d),
            if d.binary {
                FileType::Binary
            } else {
                FileType::Ascii
            },
        );
        let c = tri!(
            o,
            ProjectedCurve::read_from_db(&Kernel::default(), &mut db, d.version)
        );
        o.push(0.0);
        state(&mut o, &c)?;
        o.push(c.type_code() as f64);
        return Ok(to_output(&o));
    }
    let pc_in =
        i.pc.as_ref()
            .ok_or_else(|| harness("curve op without pc"))?;
    let (mut pc, ctor_status) = build(pc_in)?;
    let k = Kernel::default();
    match &i.op {
        OpIn::ReadDb(_) => {}
        OpIn::State => {
            // through the curve object, as upstream's virtual calls (the curve itself:
            // a Rust clone would fix the base curve's knots up)
            let c = Curve::from(pc);
            let CurveKind::Projected(pc) = c.kind() else {
                return Err(harness("not a projected curve"));
            };
            let ivl = c.natural_interval();
            o.push(ctor_status);
            state(&mut o, pc)?;
            o.push(c.type_code() as f64);
            o.push(c.dim() as f64);
            let deg = tri!(o, c.degree());
            let nnk = tri!(o, c.number_natural_knots(&k));
            let ncp = tri!(o, c.number_control_points());
            let rational = tri!(o, c.is_rational());
            o.extend([deg as f64, nnk as f64, ncp as f64, ivl.min(), ivl.max()]);
            o.extend([b(c.is_analytic()), b(pc.is_bounded()), b(rational)]);
            for t in KINDS {
                o.push(b(c.is_kind_of(t)));
            }
        }
        OpIn::MakeOrtho => {
            let s = match st_of(pc.make_ortho_normal()) {
                Ok(s) => s,
                Err(d) => return Ok(*d),
            };
            o.push(s);
            state(&mut o, &pc)?;
        }
        OpIn::Eval {
            t,
            n,
            left,
            nonzero,
        } => {
            let c = Curve::from(pc);
            let v = tri!(o, c.evaluate(&k, *t, *n, *left, *nonzero));
            o.push(0.0);
            for x in v {
                pv(&mut o, x);
            }
        }
        OpIn::EvalPoint { t } => {
            let c = Curve::from(pc);
            let p = tri!(o, c.evaluate_point(&k, *t));
            o.push(0.0);
            pv(&mut o, p);
        }
        OpIn::Knots { ivl } => {
            let e = ivl.map(|[a, bb]| Extent1d::from_min_max(a, bb));
            let c = Curve::from(pc);
            let (kn, m) = tri!(o, c.knots(&k, e.as_ref()));
            o.push(0.0);
            o.push(kn.len() as f64);
            o.extend_from_slice(&kn);
            o.push(m.len() as f64);
            o.extend(m.iter().map(|&x| x as f64));
        }
        OpIn::Continuities { angle } => {
            let c = Curve::from(pc);
            let (mn, all) = tri!(o, c.calculate_continuities(&k, *angle));
            o.push(0.0);
            o.push(f64::from(mn as i32));
            o.push(all.len() as f64);
            o.extend(all.iter().map(|&x| f64::from(x as i32)));
        }
        OpIn::EditParam { a, b: bb } => {
            let mut c = Curve::from(pc);
            let s = match st_of(
                c.edit_parameterization(&Kernel::default(), &Extent1d::from_min_max(*a, *bb)),
            ) {
                Ok(s) => s,
                Err(d) => return Ok(*d),
            };
            o.push(s);
            projected_state(&mut o, &c)?;
        }
        OpIn::Reverse { a, b: bb } => {
            let mut c = Curve::from(pc);
            match c.reverse_parameterization(&Kernel::default(), &Extent1d::from_min_max(*a, *bb)) {
                Ok(nv) => o.extend([0.0, nv.min(), nv.max()]),
                Err(e) => {
                    if let Some(d) = Output::unported(&e) {
                        return Ok(d);
                    }
                    o.push(status(&e));
                }
            }
            projected_state(&mut o, &c)?;
        }
        OpIn::Trim { a, b: bb, mode } => {
            let mut c = Curve::from(pc);
            let mut ivl = Extent1d::from_min_max(*a, *bb);
            let m = match mode {
                0 => TrimMode::Notify,
                1 => TrimMode::Silent,
                _ => TrimMode::IntervalOnly,
            };
            let s = match st_of(c.trim(&k, &mut ivl, m)) {
                Ok(s) => s,
                Err(d) => return Ok(*d),
            };
            o.extend([s, ivl.min(), ivl.max()]);
            projected_state(&mut o, &c)?;
        }
        OpIn::Transform {
            o: org,
            x,
            y,
            scale,
        } => {
            let ax = Axis2Placement::new(v3(*org), v3(*x), v3(*y));
            let mut c = Curve::from(pc);
            let s = match st_of(c.transform(&Kernel::default(), &ax, scale.map(v3))) {
                Ok(s) => s,
                Err(d) => return Ok(*d),
            };
            o.push(s);
            projected_state(&mut o, &c)?;
        }
        OpIn::Copy => {
            // the curve itself (a Rust clone would fix the base curve's knots up)
            let shared = pc.owns_curve() == OwnsCurve::No;
            let c = Curve::from(pc);
            let nc = tri!(o, c.copy(&Kernel::default()));
            o.push(0.0);
            projected_state(&mut o, &nc)?;
            o.push(b(shared));
            let eq = tri!(o, nc.approx_eq(&k, &c));
            o.push(b(eq));
        }
        OpIn::CloneCtor => {
            clone_ctor_ctor0(pc_in)?;
            let shared = pc.owns_curve() == OwnsCurve::No;
            // the operation under test: no clone of the input before this point
            let c = Curve::from(pc);
            let nc = c.clone();
            let CurveKind::Projected(copy) = nc.kind() else {
                return Err(harness("not a projected curve"));
            };
            o.push(ctor_status);
            state(&mut o, copy)?;
            o.push(b(shared));
            let CurveKind::Projected(orig) = c.kind() else {
                return Err(harness("not a projected curve"));
            };
            let eq = tri!(o, copy.approx_eq(&k, orig));
            o.push(b(eq));
            let t = c.natural_interval().mid();
            match nc.evaluate_point(&k, t) {
                Ok(p) => {
                    o.push(0.0);
                    pv(&mut o, p);
                }
                Err(e) => {
                    if let Some(d) = Output::unported(&e) {
                        return Ok(d);
                    }
                    o.push(status(&e));
                }
            }
            // the copy's unique knots (the state above holds the raw knot vector): a
            // borrowed copy keeps the base's raw knots, an owned copy's knot fix-up
            // merges them
            match nc.knots(&k, None) {
                Ok((kn, mult)) => {
                    o.push(0.0);
                    o.push(kn.len() as f64);
                    o.extend_from_slice(&kn);
                    o.push(mult.len() as f64);
                    o.extend(mult.iter().map(|&x| x as f64));
                }
                Err(e) => {
                    if let Some(d) = Output::unported(&e) {
                        return Ok(d);
                    }
                    o.push(status(&e));
                }
            }
        }
        OpIn::Equal { other } => {
            let c = Curve::from(pc);
            o.push(0.0);
            match other {
                None => {
                    let eq = tri!(o, c.approx_eq(&k, &c));
                    o.push(b(eq));
                }
                Some(oi) => {
                    let (p2, _) = build(oi)?;
                    let eq = tri!(o, c.approx_eq(&k, &Curve::from(p2)));
                    o.push(b(eq));
                }
            }
        }
        OpIn::AssertValid { level, list } => {
            let mut c = Curve::from(pc);
            let mut reports = AssertArray::new();
            let key = ObjectKey(1);
            let ok = tri!(
                o,
                curve_assert_valid(&k, &mut c, list.then_some(&mut reports), *level, key)
            );
            o.push(0.0);
            put_assert_reports(&mut o, ok, &reports, key);
        }
        OpIn::Ends => {
            let c = Curve::from(pc);
            let e = tri!(o, c.ends(&k,));
            o.push(0.0);
            pv(&mut o, e.start);
            pv(&mut o, e.end);
            o.extend([e.start_weight, e.end_weight]);
        }
    }
    Ok(to_output(&o))
}

fn projected_state(o: &mut Vec<f64>, c: &Curve) -> Result<(), HarnessError> {
    match c.kind() {
        CurveKind::Projected(p) => state(o, p),
        _ => Err(harness("not a projected curve")),
    }
}

// ---- generation -------------------------------------------------------------------

fn rp(rng: &mut Rng, s: f64) -> [f64; 3] {
    rng.point3(-s, s)
}

/// A random clamped B-spline (sometimes rational, 2D or with a repeated interior knot).
fn gen_bspline(rng: &mut Rng) -> BSplineIn {
    let p = 1 + rng.below(4) as usize;
    let n = p + rng.below(6) as usize;
    let rational = rng.chance(0.25);
    let two_d = rng.chance(0.1);
    let a = if rng.chance(0.5) {
        0.0
    } else {
        rng.uniform(-5.0, 5.0)
    };
    let len = if rng.chance(0.5) {
        1.0
    } else {
        rng.uniform(0.1, 10.0)
    };
    let mut u = vec![a; p + 1];
    let inner = n - p;
    let mut ks: Vec<f64> = (0..inner)
        .map(|_| a + len * rng.uniform(0.05, 0.95))
        .collect();
    ks.sort_by(f64::total_cmp);
    if inner >= 2 && p >= 2 && rng.chance(0.3) {
        if let Some(&v) = ks.first() {
            if let Some(x) = ks.get_mut(1) {
                *x = v;
            }
        }
    }
    u.extend(ks);
    u.extend(vec![a + len; p + 1]);
    let scale = if rng.chance(0.5) { 5.0 } else { 100.0 };
    let cpts = (0..=n)
        .map(|i| {
            let [x, y, z] = rp(rng, scale);
            let x = x + i as f64 * scale * 0.2;
            let w = if rational { rng.uniform(0.3, 3.0) } else { NOW };
            let z = if two_d { NOZ } else { z };
            if rational {
                [x * w, y * w, if two_d { z } else { z * w }, w]
            } else {
                [x, y, z, w]
            }
        })
        .collect();
    let dim = if two_d || rng.chance(0.1) { 2 } else { 3 };
    BSplineIn {
        dim,
        oob: rng.chance(0.15),
        cpts,
        p,
        u,
        raw_knots: false,
    }
}

fn gen_hermite(rng: &mut Rng) -> HermiteIn {
    let s = if rng.chance(0.5) { 3.0 } else { 50.0 };
    let mut d1 = rp(rng, s);
    if rng.chance(0.1) {
        d1 = [0.0; 3];
    }
    HermiteIn {
        dim: 3,
        p1: rp(rng, s),
        d1,
        p2: rp(rng, s),
        d2: rp(rng, s),
    }
}

fn gen_curve(rng: &mut Rng) -> CurveIn {
    if rng.chance(0.7) {
        CurveIn::Bspline(gen_bspline(rng))
    } else {
        CurveIn::Hermite(gen_hermite(rng))
    }
}

fn range_of(c: &CurveIn) -> (f64, f64) {
    match c {
        CurveIn::Bspline(bs) => (
            bs.u.first().copied().unwrap_or(0.0),
            bs.u.last().copied().unwrap_or(1.0),
        ),
        CurveIn::Hermite(_) => (0.0, 1.0),
    }
}

/// A parameter of `c`: interior, at a knot, at an end, or slightly outside.
fn gen_t(rng: &mut Rng, c: &CurveIn) -> f64 {
    let (a, bb) = range_of(c);
    match rng.below(10) {
        0 => a,
        1 => bb,
        2 => {
            if let CurveIn::Bspline(bs) = c {
                *rng.choose(&bs.u).unwrap_or(&a)
            } else {
                0.5
            }
        }
        3 => a + (bb - a) * rng.uniform(-0.3, 1.3),
        _ => a + (bb - a) * rng.unit(),
    }
}

fn gen_ivl(rng: &mut Rng, c: &CurveIn) -> (f64, f64) {
    let (a, bb) = range_of(c);
    if rng.chance(0.3) {
        return (a, bb);
    }
    let x = a + (bb - a) * rng.uniform(-0.2, 1.2);
    let y = a + (bb - a) * rng.uniform(-0.2, 1.2);
    (x.min(y), x.max(y))
}

/// A projection vector: unit, arbitrary, tiny (counts as zero) or exactly zero.
fn gen_vec(rng: &mut Rng) -> [f64; 3] {
    match rng.below(8) {
        0 => [0.0; 3],
        1 => {
            let [x, y, z] = rp(rng, 1.0);
            [x * 1e-13, y * 1e-13, z * 1e-13]
        }
        2 => *rng
            .choose(&[[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
            .unwrap_or(&[0.0, 0.0, 1.0]),
        3 | 4 => {
            let v = v3(rp(rng, 1.0)).unitize_or_z();
            [v.x, v.y, v.z]
        }
        _ => rp(rng, 3.0),
    }
}

fn gen_pc(rng: &mut Rng) -> PcIn {
    let curve = gen_curve(rng);
    let ptype = if rng.chance(0.05) {
        3
    } else {
        rng.below(3) as u8
    };
    let point = if rng.chance(0.9) {
        Some(rp(rng, 10.0))
    } else {
        None
    };
    let vec = if rng.chance(0.92) {
        Some(gen_vec(rng))
    } else {
        None
    };
    let aux = if rng.chance(0.85) {
        Some(if ptype == 1 {
            // an eye point off the plane, usually
            let [x, y, z] = rp(rng, 20.0);
            [x, y, z + 30.0]
        } else {
            gen_vec(rng)
        })
    } else {
        None
    };
    let owns = match rng.below(10) {
        0..=3 => 0,
        4..=6 => 1,
        _ => 2,
    };
    PcIn {
        curve,
        ctor: u8::from(rng.chance(0.3)),
        point,
        vec,
        aux,
        ptype,
        owns,
    }
}

/// A unit-ish frame for `Transform` (identity sometimes).
fn gen_transform(rng: &mut Rng) -> OpIn {
    if rng.chance(0.15) {
        return OpIn::Transform {
            o: [0.0; 3],
            x: [1.0, 0.0, 0.0],
            y: [0.0, 1.0, 0.0],
            scale: if rng.chance(0.5) {
                Some([1.0, 1.0, 1.0])
            } else {
                None
            },
        };
    }
    let ang = rng.uniform(0.0, 6.0);
    let (s, c) = det::sin_cos(ang);
    let scale = if rng.chance(0.4) {
        if rng.chance(0.5) {
            let f = rng.uniform(0.5, 2.0);
            Some([f, f, f])
        } else {
            Some([
                rng.uniform(0.5, 2.0),
                rng.uniform(0.5, 2.0),
                rng.uniform(0.5, 2.0),
            ])
        }
    } else {
        None
    };
    OpIn::Transform {
        o: rp(rng, 5.0),
        x: [c, s, 0.0],
        y: [-s, c, 0.0],
        scale,
    }
}

fn gen_db(rng: &mut Rng) -> DbIn {
    let mut curve = gen_curve(rng);
    if let CurveIn::Bspline(bs) = &mut curve {
        // the B-spline reader keeps the written rationality and dimension
        bs.oob = false;
    }
    DbIn {
        version: if rng.chance(0.3) { 34 } else { 36 },
        binary: rng.chance(0.5),
        point: rp(rng, 10.0),
        vec: gen_vec(rng),
        aux: gen_vec(rng),
        // 0..=3 only: casting a larger value to `SmProjectionType` is undefined
        ptype: rng.below(4),
        base_type: if rng.chance(0.05) { Some(14099) } else { None },
        curve,
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    if rng.chance(0.08) {
        return Inputs {
            pc: None,
            op: OpIn::ReadDb(gen_db(rng)),
        };
    }
    let pc = gen_pc(rng);
    let c = pc.curve.clone();
    let op = match rng.below(15) {
        0 => OpIn::State,
        1 => OpIn::MakeOrtho,
        2..=4 => OpIn::Eval {
            t: gen_t(rng, &c),
            n: rng.below(4) as usize,
            left: rng.chance(0.5),
            nonzero: rng.chance(0.5),
        },
        5 => OpIn::EvalPoint { t: gen_t(rng, &c) },
        6 => OpIn::Knots {
            ivl: if rng.chance(0.5) {
                let (a, bb) = gen_ivl(rng, &c);
                Some([a, bb])
            } else {
                None
            },
        },
        7 => OpIn::Continuities {
            angle: rng.uniform(0.01, 0.2),
        },
        8 => {
            let (a, bb) = gen_ivl(rng, &c);
            OpIn::EditParam { a, b: bb }
        }
        9 => {
            let (a, bb) = range_of(&c);
            OpIn::Reverse { a, b: bb }
        }
        10 => {
            let (a, bb) = gen_ivl(rng, &c);
            OpIn::Trim {
                a,
                b: bb,
                mode: rng.below(3) as u8,
            }
        }
        11 => gen_transform(rng),
        12 => OpIn::Copy,
        13 => OpIn::Equal {
            other: if rng.chance(0.3) {
                None
            } else if rng.chance(0.5) {
                Some(pc.clone())
            } else {
                let mut o = pc.clone();
                match rng.below(4) {
                    0 => o.ptype = (o.ptype + 1) % 3,
                    1 => o.point = Some(rp(rng, 10.0)),
                    2 => o = gen_pc(rng),
                    _ => {
                        if let Some(p) = &mut o.point {
                            p[0] += 1e-14;
                        }
                    }
                }
                Some(o)
            },
        },
        _ => OpIn::Ends,
    };
    Inputs { pc: Some(pc), op }
}

/// Generated `assert_valid` cases (their own seed stream, `<unit>:assert_valid`).
pub const ASSERT_VALID_CASES: usize = 300;

/// An `assert_valid` case: a generated projected curve (any projection type, given
/// or missing vectors, either constructor, B-spline or Hermite base), any test
/// level, with or without a report list.
fn gen_assert_valid(rng: &mut Rng) -> Inputs {
    Inputs {
        pc: Some(gen_pc(rng)),
        op: OpIn::AssertValid {
            level: *rng.choose(&[0u8, 1, 2, 4]).unwrap_or(&0),
            list: rng.chance(0.8),
        },
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "curve.projected_curve"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        let i = (0..64).map(|_| gen_case(rng)).find(keeps_contract)?;
        serde_json::to_value(i).ok()
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let main = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        let mut v = default_cases(self, &main)?;
        // AssertValid report records: their own seed stream (the other
        // generated cases are unchanged); named `avNNNN`
        let av = CaseContext {
            seeds: ctx.seeds.max(ASSERT_VALID_CASES),
            ..ctx.clone()
        };
        for mut c in av.generated_cases("curve.projected_curve:assert_valid", |rng| {
            let i = (0..64)
                .map(|_| gen_assert_valid(rng))
                .find(keeps_contract)?;
            serde_json::to_value(i).ok()
        }) {
            c.name = c.name.replacen("gen", "av", 1);
            c.unit = self.id().to_string();
            v.push(c);
        }
        Ok(v)
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        rust(&case.parse()?)
    }
}
